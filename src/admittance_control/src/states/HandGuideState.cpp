#include <mc_control/fsm/Controller.h>
#include <mc_control/fsm/State.h>
#include <mc_rtc/logging.h>
#include <mc_tasks/PostureTask.h>
#include <mc_rtc/gui.h>
#include <RBDyn/FD.h>
#include <RBDyn/FK.h>
#include <RBDyn/FV.h>
#include <Eigen/Core>
#include <algorithm>
#include <memory>
#include <cmath>
#include <map>
#include <string>
#include <vector>

// Joint-space admittance. The bridge publishes a per-joint, gravity/inertia-
// compensated external torque estimate under "KHG::tau_ext" (refJointOrder()
// order). Each tick we turn it into a desired joint velocity and ask the QP
// to track that velocity: target = q_ctl + qdot*dt AND refVel = qdot. With
// Tasks' PostureTask law  qddot = K*(q_t - q) + D*(refVel - qdot)  this makes
// the control robot's velocity converge to qdot with time constant 1/D.
//
// The target is anchored to the CONTROL robot (the QP's own state), not the
// measured one: the real arm is position-controlled and always lags the
// command by its tracking error, so anchoring to the measured pose meant the
// target sat ~one tracking-error behind the model and the QP never moved.
//
// Stability: tau_ext contains whatever inertial/tracking torque the bridge's
// slow acceleration filter didn't cancel, delayed ~60 ms. Feeding that
// straight back as velocity is a loop whose gain scales with the joint's
// reflected inertia H_ii(q) - largest with the arm fully extended, where a
// 6-7 Hz bang-bang limit cycle on joint_2 was observed. Two mitigations:
//   * velocityTau: first-order lag on the commanded velocity (a virtual
//     inertia), rolling the loop gain off above ~1 Hz;
//   * inertiaScaling: per-joint gain scaled by H_ii(stance)/H_ii(q) so the
//     loop gain stays roughly constant across the workspace.
//
// A second, slower mode (1-2 Hz on joint_2/3/5, seen at low arm poses) comes
// from the operator's grip, not the arm: a hand holding the end effector is a
// spring K, so tau_ext ~ -K*q and the admittance integrates it back into
// motion. With the lags above (~0.15 s + 0.05 s torque filter + ~40 ms
// command latency) that loop goes unstable once admittance*scale*K exceeds
// ~13 1/s; in logged episodes K reached 250-1300 Nm/rad (loop gain 10-40 1/s),
// largest at low poses where the grip has the longest lever arm about the
// shoulder/elbow. Grip stiffness is unknowable in advance, so:
//   * oscDamping: per joint, watch the oscBandLo-oscBandHi band (default
//     1-8 Hz) of the PRE-LAG commanded velocity admittance*scale*w*tau (the
//     instability index of Dimeas & Aspragathos / Ferraguti et al.: energy
//     above the band of intended human motion). Pre-lag so that raising the
//     virtual inertia below cannot hide the oscillation from its own
//     detector. A joint counts as oscillating when that level exceeds
//     oscOnset AND the band signal has reversed sign twice (outside
//     +-oscReversalBand) within oscWindow - a real oscillation, not the
//     single lobe of a push or a deliberate change of direction.
//     oscMode "inertia" (default): raise that joint's velocityTau (virtual
//     inertia) towards oscMaxTau, keeping admittance, i.e. the speed per Nm
//     of steady push, unchanged - the literature finds inertia adaptation
//     costs the operator far less effort than added damping, which is what
//     cutting admittance amounts to. oscMode "gain": the previous behaviour,
//     scale admittance down to oscMinScale. Both act immediately and recover
//     with a first-order release (oscRelease); the slow release also limits
//     the energy a falling virtual inertia can inject.
//     Thresholds tuned on the 2026-12-17 logs: ~1% false triggers in normal
//     guiding, ~80% of a 4.4 Hz grip/zero-lag shake detected.
//
// Hold/guide: instead of a hard HOLD<->GUIDE switch (which chattered at
// 0.4-1 Hz when max|tau| sat between the thresholds), the torque input is
// multiplied by a smooth gate w = 0.5*(1 + tanh((max|tau| - c) / s)) with
// c = (holdTorque + guideTorque)/2 and s = (guideTorque - holdTorque)/6, so
// w ~= 0.0025 at holdTorque and ~= 0.9975 at guideTorque with no jump in
// between. "HOLD" (freeze at the coasted-to pose) latches once w < 0.05 and
// the commanded velocity has settled.
struct HandGuideState : mc_control::fsm::State
{
  void configure(const mc_rtc::Configuration & config) override
  {
    config("stiffness", stiffness_);
    config("damping", damping_);
    config("weight", weight_);
    config("maxJointVel", maxJointVel_);
    config("holdTorque", hold_torque_);
    config("guideTorque", guide_torque_);
    config("velocityTau", velocityTau_);
    config("inertiaScaling", inertiaScaling_);
    config("inertiaScaleMin", inertiaScaleMin_);
    config("inertiaScaleMax", inertiaScaleMax_);
    config("oscDamping", oscDamping_);
    config("oscOnset", oscOnset_);
    config("oscFull", oscFull_);
    config("oscMinScale", oscMinScale_);
    config("oscRelease", oscRelease_);
    config("oscReversalBand", oscReversalBand_);
    config("oscWindow", oscWindow_);
    config("oscBandLo", oscBandLo_);
    config("oscBandHi", oscBandHi_);
    config("oscMaxTau", oscMaxTau_);
    if(config.has("oscMode"))
    {
      const std::string m = config("oscMode");
      if(m == "inertia") { oscInertia_ = true; }
      else if(m == "gain") { oscInertia_ = false; }
      else { mc_rtc::log::error("[HandGuideState] oscMode must be 'inertia' or 'gain', got '{}'", m); }
    }
    if(config.has("admittance"))
    {
      std::vector<double> a = config("admittance");
      if(a.size() == 6) { for(int i = 0; i < 6; ++i) { admittance_[i] = a[static_cast<size_t>(i)]; } }
      else { mc_rtc::log::error("[HandGuideState] admittance must have 6 entries, got {}", a.size()); }
    }
  }

  void start(mc_control::fsm::Controller & ctl) override
  {
    postureTask_ = std::make_shared<mc_tasks::PostureTask>(
        ctl.solver(), ctl.robot().robotIndex(), stiffness_, weight_);
    postureTask_->damping(damping_);
    ctl.solver().addTask(postureTask_);

    jointNames_ = ctl.robot().refJointOrder();
    const auto & mb = ctl.robot().mb();
    nrDof_ = mb.nrDof();
    dofIdx_.clear();
    for(const auto & jn : jointNames_)
    {
      dofIdx_.push_back(mb.jointPosInDof(static_cast<int>(mb.jointIndexByName(jn))));
    }
    qdot_des_ = Eigen::VectorXd::Zero(nrDof_);
    tau_ = Eigen::VectorXd::Zero(static_cast<int>(jointNames_.size()));
    qdot_f_.setZero();
    inertiaScale_.setOnes();
    hDiag_.setZero();
    oscBp_.setZero();
    oscLo_.setZero();
    oscPow_.setZero();
    oscLevel_.setZero();
    oscScale_.setOnes();
    oscSign_.setZero();
    oscCross_.setConstant(-1e9);
    oscTau_.setConstant(velocityTau_);
    blendW_ = 0.0;
    elapsed_ = 0.0;

    fd_ = std::make_unique<rbd::ForwardDynamics>(mb);
    {
      rbd::MultiBodyConfig mbc = ctl.robot().mbc();
      for(const auto & [jn, qv] : ctl.robot().module().stance())
      {
        if(mb.jointIndexByName().count(jn)) { mbc.q[static_cast<size_t>(mb.jointIndexByName(jn))] = qv; }
      }
      rbd::forwardKinematics(mb, mbc);
      rbd::forwardVelocity(mb, mbc);
      fd_->computeH(mb, mbc);
      for(size_t i = 0; i < jointNames_.size(); ++i) { hRef_[static_cast<int>(i)] = fd_->H()(dofIdx_[i], dofIdx_[i]); }
    }

    holding_ = true;
    hold_q_  = ctl.robot().mbc().q;
    postureTask_->posture(hold_q_);

    ctl.gui()->addElement({"Control"},
        mc_rtc::gui::Button("Stop Hand-Guiding", [this]() { stopRequested_ = true; }),
        mc_rtc::gui::Label("Guide state", [this]() {
          if(wasSettled_) { return std::string("HOLD (latched)"); }
          return fmt::format("{} (w={:.2f})", holding_ ? "SETTLING" : "GUIDING", blendW_);
        }),
        mc_rtc::gui::NumberInput("max |tau_ext| (Nm)",
            [this]() { return tauNorm_; }, [](double) {}),
        mc_rtc::gui::NumberInput("blend: w~0 at max|tau| (Nm)",
            [this]() { return hold_torque_; }, [this](double v) { hold_torque_ = std::max(0.0, v); }),
        mc_rtc::gui::NumberInput("blend: w~1 at max|tau| (Nm)",
            [this]() { return guide_torque_; }, [this](double v) { guide_torque_ = std::max(0.0, v); }),
        mc_rtc::gui::ArrayInput("joint admittance (rad/s per Nm)", jointNames_,
            [this]() -> const Eigen::Matrix<double, 6, 1> & { return admittance_; },
            [this](const Eigen::Matrix<double, 6, 1> & v) { admittance_ = v; }),
        mc_rtc::gui::NumberInput("max joint vel (rad/s)",
            [this]() { return maxJointVel_; }, [this](double v) { maxJointVel_ = v; }),
        mc_rtc::gui::NumberInput("velocity lag tau (s)",
            [this]() { return velocityTau_; }, [this](double v) { velocityTau_ = std::max(0.0, v); }),
        mc_rtc::gui::Checkbox("inertia scaling", [this]() { return inertiaScaling_; },
            [this]() { inertiaScaling_ = !inertiaScaling_; }),
        mc_rtc::gui::ArrayInput("inertia scale (applied)", jointNames_,
            [this]() -> const Eigen::Matrix<double, 6, 1> & { return inertiaScale_; },
            [](const Eigen::Matrix<double, 6, 1> &) {}),
        mc_rtc::gui::Checkbox("oscillation damping", [this]() { return oscDamping_; },
            [this]() { oscDamping_ = !oscDamping_; }),
        mc_rtc::gui::Checkbox("osc: add inertia (off = cut gain)", [this]() { return oscInertia_; },
            [this]() { oscInertia_ = !oscInertia_; }),
        mc_rtc::gui::NumberInput("osc: max velocity lag tau (s)",
            [this]() { return oscMaxTau_; }, [this](double v) { oscMaxTau_ = std::max(0.0, v); }),
        mc_rtc::gui::ArrayInput("osc level (rad/s, band)", jointNames_,
            [this]() -> const Eigen::Matrix<double, 6, 1> & { return oscLevel_; },
            [](const Eigen::Matrix<double, 6, 1> &) {}),
        mc_rtc::gui::ArrayInput("osc admittance scale (applied)", jointNames_,
            [this]() -> const Eigen::Matrix<double, 6, 1> & { return oscScale_; },
            [](const Eigen::Matrix<double, 6, 1> &) {}),
        mc_rtc::gui::ArrayInput("velocity lag tau (applied, s)", jointNames_,
            [this]() -> const Eigen::Matrix<double, 6, 1> & { return oscTau_; },
            [](const Eigen::Matrix<double, 6, 1> &) {}),
        mc_rtc::gui::NumberInput("posture stiffness",
            [this]() { return stiffness_; },
            [this](double v) { stiffness_ = v; postureTask_->stiffness(v); postureTask_->damping(damping_); }),
        mc_rtc::gui::NumberInput("posture damping",
            [this]() { return damping_; },
            [this](double v) { damping_ = v; postureTask_->damping(v); }));

    ctl.logger().addLogEntry("HandGuide_tau_ext", this, [this]() -> const Eigen::VectorXd & { return tau_; });
    ctl.logger().addLogEntry("HandGuide_qdot_des", this, [this]() -> const Eigen::VectorXd & { return qdot_des_; });
    ctl.logger().addLogEntry("HandGuide_holding", this, [this]() { return holding_; });
    ctl.logger().addLogEntry("HandGuide_inertia_scale", this, [this]() -> const Eigen::Matrix<double, 6, 1> & { return inertiaScale_; });
    ctl.logger().addLogEntry("HandGuide_H_diag", this, [this]() -> const Eigen::Matrix<double, 6, 1> & { return hDiag_; });
    ctl.logger().addLogEntry("HandGuide_osc_level", this, [this]() -> const Eigen::Matrix<double, 6, 1> & { return oscLevel_; });
    ctl.logger().addLogEntry("HandGuide_osc_scale", this, [this]() -> const Eigen::Matrix<double, 6, 1> & { return oscScale_; });
    ctl.logger().addLogEntry("HandGuide_osc_tau", this, [this]() -> const Eigen::Matrix<double, 6, 1> & { return oscTau_; });
    ctl.logger().addLogEntry("HandGuide_blend", this, [this]() { return blendW_; });

    mc_rtc::log::success("[HandGuideState] Active (K={}, D={}, w={}, maxVel={} rad/s, velTau={} s, inertiaScaling={}, oscDamping={} mode={} band={}-{} Hz maxTau={} s, blend {}..{} Nm) - push the arm!",
                         stiffness_, damping_, weight_, maxJointVel_, velocityTau_, inertiaScaling_, oscDamping_,
                         oscInertia_ ? "inertia" : "gain", oscBandLo_, oscBandHi_, oscMaxTau_, hold_torque_, guide_torque_);
    mc_rtc::log::info("[HandGuideState] H_ref diag at stance: [{:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}, {:.3f}]",
                      hRef_[0], hRef_[1], hRef_[2], hRef_[3], hRef_[4], hRef_[5]);
  }

  bool run(mc_control::fsm::Controller & ctl) override
  {
    const Eigen::VectorXd zero = Eigen::VectorXd::Zero(static_cast<int>(jointNames_.size()));
    tau_ = ctl.datastore().get<Eigen::VectorXd>("KHG::tau_ext", zero);
    tauNorm_ = tau_.size() > 0 ? tau_.cwiseAbs().maxCoeff() : 0.0;

    // Smooth hold/guide gate (see header): no hard switch, so nothing to chatter.
    {
      const double lo = std::min(hold_torque_, guide_torque_), hi = std::max(hold_torque_, guide_torque_);
      const double c = 0.5 * (lo + hi), s = std::max((hi - lo) / 6.0, 1e-3);
      blendW_ = 0.5 * (1.0 + std::tanh((tauNorm_ - c) / s));
      const bool wasHolding = holding_;
      holding_ = blendW_ < 0.05;
      if(wasHolding != holding_)
      {
        mc_rtc::log::info("[HandGuideState] {} (max|tau|={:.2f} Nm, w={:.3f})", holding_ ? "releasing" : "GUIDING", tauNorm_, blendW_);
      }
    }

    const auto & mb = ctl.robot().mb();
    const auto & q_ctl = ctl.robot().mbc().q;
    const double dt = ctl.solver().dt();

    if(inertiaScaling_)
    {
      fd_->computeH(mb, ctl.robot().mbc());
      for(size_t i = 0; i < jointNames_.size(); ++i)
      {
        const int ii = static_cast<int>(i);
        hDiag_[ii] = fd_->H()(dofIdx_[i], dofIdx_[i]);
        inertiaScale_[ii] = std::clamp(hRef_[ii] / std::max(hDiag_[ii], 1e-6), inertiaScaleMin_, inertiaScaleMax_);
      }
    }
    else { inertiaScale_.setOnes(); }

    // Pre-lag commanded velocity (no oscillation adaptation applied): the
    // signal the detector watches and, in inertia mode, the lag's input.
    Eigen::Matrix<double, 6, 1> qdIn;
    for(int j = 0; j < 6; ++j)
    {
      qdIn[j] = std::clamp(admittance_[j] * inertiaScale_[j] * blendW_ * tau_[j], -maxJointVel_, maxJointVel_);
    }

    // Oscillation detector, per joint: band-pass oscBandLo-oscBandHi
    // (LP 1/(2 pi hi) minus LP 1/(2 pi lo)), mean power over ~0.5 s. The start
    // of a push also crosses the threshold but only as one lobe, so a joint
    // only counts as oscillating once its band signal has flipped sign
    // (outside +-oscReversalBand) twice within oscWindow.
    {
      elapsed_ += dt;
      const double tF = 1.0 / (2.0 * M_PI * std::max(oscBandHi_, 0.1));
      const double tS = 1.0 / (2.0 * M_PI * std::max(std::min(oscBandLo_, oscBandHi_), 0.05));
      const double aFast = dt / (tF + dt), aSlow = dt / (tS + dt), aPow = dt / (0.5 + dt);
      oscBp_ += aFast * (qdIn - oscBp_);
      oscLo_ += aSlow * (qdIn - oscLo_);
      const Eigen::Matrix<double, 6, 1> band = oscBp_ - oscLo_;
      oscPow_ += aPow * (band.cwiseAbs2() - oscPow_);
      oscLevel_ = oscPow_.cwiseSqrt();
      const double rel = dt / (std::max(oscRelease_, dt) + dt);
      for(int j = 0; j < 6; ++j)
      {
        const int s = band[j] > oscReversalBand_ ? 1 : (band[j] < -oscReversalBand_ ? -1 : 0);
        if(s != 0 && s != oscSign_[j])
        {
          if(oscSign_[j] != 0) { oscCross_(j, 0) = oscCross_(j, 1); oscCross_(j, 1) = elapsed_; }
          oscSign_[j] = s;
        }
        const bool oscillating = elapsed_ - oscCross_(j, 0) < oscWindow_;
        double x = 0.0;  // 0 = calm, 1 = full adaptation
        if(oscDamping_ && oscillating && oscFull_ > oscOnset_)
        {
          x = std::clamp((oscLevel_[j] - oscOnset_) / (oscFull_ - oscOnset_), 0.0, 1.0);
        }
        // Gain mode: scale admittance down (immediate drop, slow recovery).
        const double scaleTarget = oscInertia_ ? 1.0 : 1.0 - x * (1.0 - oscMinScale_);
        if(scaleTarget < oscScale_[j]) { oscScale_[j] = scaleTarget; }
        else { oscScale_[j] += rel * (scaleTarget - oscScale_[j]); }
        // Inertia mode: raise the virtual inertia (immediate rise, slow decay).
        const double tauBase = std::max(velocityTau_, 0.0);
        const double tauTarget = oscInertia_ ? tauBase + x * std::max(oscMaxTau_ - tauBase, 0.0) : tauBase;
        if(tauTarget > oscTau_[j]) { oscTau_[j] = tauTarget; }
        else { oscTau_[j] += rel * (tauTarget - oscTau_[j]); }
      }
    }

    // Same law in both modes: below the gate the torque input fades to zero
    // so the commanded velocity decays through the lag instead of stopping dead.
    for(size_t i = 0; i < jointNames_.size(); ++i)
    {
      const int ii = static_cast<int>(i);
      const double lag = oscTau_[ii] > 0.0 ? dt / (oscTau_[ii] + dt) : 1.0;
      const double qd_raw = std::clamp(qdIn[ii] * oscScale_[ii], -maxJointVel_, maxJointVel_);
      qdot_f_[ii] += lag * (qd_raw - qdot_f_[ii]);
      qdot_des_[dofIdx_[i]] = qdot_f_[ii];
    }

    const bool settled = holding_ && qdot_f_.cwiseAbs().maxCoeff() < 1e-3;
    if(settled)
    {
      if(!wasSettled_) { hold_q_ = q_ctl; }
      qdot_f_.setZero();
      qdot_des_.setZero();
      postureTask_->refVel(qdot_des_);
      postureTask_->posture(hold_q_);
    }
    else
    {
      std::map<std::string, std::vector<double>> targets;
      for(size_t i = 0; i < jointNames_.size(); ++i)
      {
        auto idx = ctl.robot().jointIndexByName(jointNames_[i]);
        targets[jointNames_[i]] = {q_ctl[idx][0] + qdot_f_[static_cast<int>(i)] * dt};
      }
      postureTask_->refVel(qdot_des_);
      postureTask_->target(targets);
    }
    wasSettled_ = settled;

    if(stopRequested_)
    {
      output("stopGuiding");
      return true;
    }
    return false;
  }

  void teardown(mc_control::fsm::Controller & ctl) override
  {
    ctl.logger().removeLogEntries(this);
    ctl.solver().removeTask(postureTask_);
    ctl.gui()->removeCategory({"Control"});
    mc_rtc::log::info("[HandGuideState] Torn down.");
  }

private:
  std::shared_ptr<mc_tasks::PostureTask> postureTask_;
  std::vector<std::string> jointNames_;
  std::vector<int> dofIdx_;
  int nrDof_ = 0;
  bool stopRequested_ = false;

  bool holding_ = true;
  bool wasSettled_ = false;
  std::vector<std::vector<double>> hold_q_;
  double tauNorm_ = 0.0;
  Eigen::VectorXd tau_;
  Eigen::VectorXd qdot_des_;
  Eigen::Matrix<double, 6, 1> qdot_f_ = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 1> inertiaScale_ = Eigen::Matrix<double, 6, 1>::Ones();
  Eigen::Matrix<double, 6, 1> hDiag_ = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 1> hRef_ = Eigen::Matrix<double, 6, 1>::Ones();
  std::unique_ptr<rbd::ForwardDynamics> fd_;

  double velocityTau_     = 0.15;  // s; virtual-inertia lag on commanded velocity
  bool   inertiaScaling_  = true;
  double inertiaScaleMin_ = 0.15;
  double inertiaScaleMax_ = 1.0;

  bool   oscDamping_  = true;
  double oscOnset_    = 0.025; // rad/s band RMS where admittance starts dropping
  double oscFull_     = 0.05;  // rad/s band RMS where it reaches oscMinScale
  double oscMinScale_ = 0.25;
  double oscRelease_  = 2.0;   // s; recovery time constant back to full admittance
  double oscReversalBand_ = 0.015; // rad/s; band signal must leave +-this to count a sign flip
  double oscWindow_   = 0.5;   // s; two sign flips within this = oscillating
  double oscBandLo_   = 1.0;   // Hz; detector band (pre-lag commanded velocity)
  double oscBandHi_   = 8.0;   // Hz
  bool   oscInertia_  = true;  // true: raise velocityTau (virtual inertia); false: cut admittance
  double oscMaxTau_   = 0.5;   // s; velocityTau reached at full oscillation (inertia mode)
  double blendW_      = 0.0;   // smooth hold/guide gate, 0..1
  double elapsed_     = 0.0;
  Eigen::Matrix<double, 6, 1> oscTau_ = Eigen::Matrix<double, 6, 1>::Constant(0.15); // applied velocityTau per joint
  Eigen::Matrix<double, 6, 1> oscLevel_ = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 1> oscScale_ = Eigen::Matrix<double, 6, 1>::Ones();
  Eigen::Matrix<double, 6, 1> oscSign_  = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 2> oscCross_ = Eigen::Matrix<double, 6, 2>::Constant(-1e9); // last two flip times
  Eigen::Matrix<double, 6, 1> oscBp_  = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 1> oscLo_  = Eigen::Matrix<double, 6, 1>::Zero();
  Eigen::Matrix<double, 6, 1> oscPow_ = Eigen::Matrix<double, 6, 1>::Zero();

  // Defaults; override per-controller in KinovaHandGuiding.yaml (HandGuide state block).
  Eigen::Matrix<double, 6, 1> admittance_ = Eigen::Matrix<double, 6, 1>::Constant(0.05); // rad/s per Nm
  double maxJointVel_  = 0.5;    // rad/s
  double hold_torque_  = 0.5;    // Nm - enter HOLD below this (max over joints)
  double guide_torque_ = 1.0;    // Nm - leave HOLD above this
  double stiffness_    = 100.0;
  double damping_      = 20.0;   // velocity tracks refVel with tau = 1/D = 50 ms
  double weight_       = 100.0;
};

EXPORT_SINGLE_STATE("KHG::HandGuideState", HandGuideState)
