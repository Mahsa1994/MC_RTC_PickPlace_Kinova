# MC_RTC_PickPlace_Kinova

Master's project: a Kinova Gen3 (6DOF)
runs a collaborative pick-and-place task under mc_rtc, and will adapt its
motion to the participant's inferred emotional state and comfort.
The robot side runs real trials across distance and speed conditions, and
yields to contact on the legs where the participant is close.

This file is the running reference: how to run it, how it works, what is
still open, and a short history of what was fixed. Keep it up to date.

*Last updated: 2026-12-07*

---

## Contents

1. [Repo layout](#repo-layout)
2. [Quick start](#quick-start)
3. [How the pick-and-place works](#how-the-pick-and-place-works)
4. [Wrench estimate and safety gates](#wrench-estimate-and-safety-gates)
5. [Known issues and open items](#known-issues-and-open-items)
6. [Debugging tips](#debugging-tips)
7. [History of fixes](#history-of-fixes)
8. [Research side](#research-side)

---

## Repo layout

| Path | What it is |
|---|---|
| `src/pick_and_place` | The pick-and-place controller (`PickPlaceController`): FSM states, `etc/PickPlaceController.yaml`, launch files. **Main robot code.** |
| `src/impedance_control` | The bridge `kortex_mc_rtc_bridge_impedance` (estimates the external wrench, streams commands to the arm), shared with the standalone `KinovaImpedance` hold demo. URDF copies are in `backup_urdf_files/` and `robot_module_overrides/`. |
| `src/kinova_6dof.urdf` | URDF copy used for offline forward kinematics. |
| `snapshots/` | Raw pose captures (mc_rtc log lines and Kinova web-app JSON). |
| `src/admittance_control`, `src/gripper_control`, `src/my_kinova_controller`, `src/kinova_pick_place` | Earlier experiments. Not used by the pick-and-place. |
| `research/multiphysio_poc` | Emotion-recognition proof of concept on the MultiPhysio-HRC dataset. |

**Other branches kept on purpose**

- `real_robot_impedance`: standalone impedance demo with a two-threshold
  deadband (hysteresis) and its own launch tuning. Not merged here.
- `real_robot_admittance`, `holder_admittance`, `joint_hold_admittance`:
  admittance / hand-guiding experiments.
- `research`: latest research scripts and results (KD classification, EDA).

---

## Quick start

Run inside the container, from the workspace root (`/home/vscode/workspace`).

```bash
# 1. Build (the YAML is installed, so rebuild after YAML-only changes too)
colcon build --packages-select impedance_control pick_and_place

# 2. mc_rtc reads this copy, not the repo file - refresh it if mc_rtc.yaml changed
cp src/pick_and_place/etc/mc_rtc.yaml ~/.config/mc_rtc/mc_rtc.yaml

# 3. Only after a URDF change: deploy the URDFs
cp src/impedance_control/backup_urdf_files/kinova_6dof.urdf \
   src/impedance_control/backup_urdf_files/kinova_6dof_PHYSICALROBOT.urdf \
   /home/vscode/workspace/install/share/mc_kinova/urdf/
cp src/impedance_control/backup_urdf_files/kinova_6dof.urdf /usr/local/share/mc_kinova/urdf/

# 4. Launch (starts the Kortex driver, then the bridge after 12 s)
ros2 launch pick_and_place pick_place_real.launch.py

# 5. Wait for this line, then start a trial:
#    [TrialGate] waiting - publish a trial name to /trial_config to run one
ros2 topic pub --once /trial_config std_msgs/msg/String "data: 'far1_base'"
```

**Before every live run (`dry_run: False`)**

- An operator must be at the E-stop. No exceptions.
- Jog the arm to the start pose before launching. `joint_4` and `joint_6` must
  not be near ±π (180°) - see the startup QP failure below.
- Don't launch the Kortex driver separately - the launch file already does.

**Other launch files** (not used in recent testing)

```bash
ros2 launch impedance_control impedance_real.launch.py    # standalone compliant hold
ros2 launch impedance_control impedance_gazebo.launch.py
ros2 launch pick_and_place pick_place_gazebo.launch.py
```

---

## How the pick-and-place works

### Trials

The controller starts at `TrialGate` and **moves nothing until a trial is
published** on `/trial_config`. A trial name is `<chain>_<speed>`, so every
log line states both conditions.

| Chain | Entry pose | Trials |
|---|---|---|
| near | `start_1` | `near_slow`, `near_base`, `near_fast`, `near_fast_2` |
| far1 | `start_2` | `far1_slow` ... `far1_fast_2` |
| far2 | `start_3` | `far2_slow` ... `far2_fast_2` |
| far3 | `start_4` | `far3_slow` ... `far3_fast_2` |

| Speed | `speed_scale` far1 / far2 / far3 | `speed_scale` near |
|---|---|---|
| slow | 4.0 | 2.34 |
| base | 7.0 | 3.75 |
| fast | 12.0 | 6.0 |
| fast_2 | 22.0 | 23.8 |

- `speed_scale` multiplies every `v_max*` and divides every `duration`.
  Trial values are **not clamped** - a typo goes to the arm as written.
- An unknown trial name logs `is not defined - staying idle` and the gate stays open.
- A trial published mid-cycle is `IGNORED` - wait for `TrialGate` and publish again.
- Each chain starts at and returns to its own start pose, so conditions can
  run in any order.

### One cycle

```
TrialGate -> start_N -> step_1* -> step_2* -> unload* -> step_2*_return -> step_1*_return -> start_N_end -> TrialGate
             joint      COMPLIANT  joint      joint       joint             joint              COMPLIANT
```

- **`step_1*` / `start_N_end`** (start <-> step_1, the legs that pass closest
  to the participant): `ComplianceCartesianMove` with `joint_target:`. It
  follows the same joint-space arc and timing as a joint move, tracked with
  an `ImpedanceTask`. Since 2026-12-07; before that the compliant legs were
  `step_2*` / `step_1*_return`, which false-paused at fast speeds.
- **All other legs**: `DirectJointMove`. The whole trajectory is planned up
  front and sent to the joint trajectory controller in one go. They are
  rigid (no compliance), though the wrench estimate keeps running.
  `step_2*` / `step_1*_return` keep their old planned durations
  (`min_duration`); at fast / fast_2 the 1.0 rad/s cap stretches most of
  them and logs a `capped at 1.0` error line (expected).
- **Unload** is a wrist roll that tips the container, at a fixed 0.5 rad/s
  in every trial. The carry wrist angle is `joint_6 = -1.4534` everywhere.
- `HoldCurrent` (not in the cycle): holds the current pose under compliance,
  for push tests.

### Speeds and timing (for reporting)

**Design (2026-12-18): equal end-effector speed across proximity, where
reachable.** In each speed mode the participant-facing leg (start <-> step_1)
reaches the same peak tool speed (m/s) on every chain that can reach it, so
leg time scales with path length (`v = d / t`). The speed factor is
*end-effector linear speed*.

Why some cells cannot match: the leg is mostly a base turn, so
**peak tool speed ~= joint speed x distance from the base**. The joints are
capped at 1.2 rad/s, which gives each chain a top speed:

| Chain | Distance from base | Top speed at 1.2 rad/s |
|---|---|---|
| near | ~0.22 m | 0.26 m/s |
| far1 | ~0.38 m | 0.455 m/s |
| far2 | ~0.54 m | 0.647 m/s |
| far3 | ~0.61 m | 0.73 m/s |

**Speed modes.** On far1/far2/far3 the modes are matched:
0.109 / 0.190 / 0.326 / 0.598 m/s (`speed_scale` 4 / 7 / 12 / 22; far1's fast_2
is capped). One scale per mode is enough: each chain's `v_max` makes 1 unit of
`speed_scale` = 0.0272 m/s on every far chain. near cannot reach the shared
speeds at fast/fast_2, so it has **its own ladder**, anchored at its maximum
(fast_2 at the 1.2 rad/s cap) with 1.6x steps down:
0.064 / 0.102 / 0.163 / 0.26 m/s. near is therefore not speed-matched in any
mode: analyse it separately, or compare it by mode rather than by m/s.

Compliant leg start <-> step_1 (each direction, plus a 0.3 s still start).
Cells are peak tool speed (m/s) · leg time; *italic* = unmatched:

| Mode | far1-3 peak / mean | near (0.33 m path) | far1 (0.59 m) | far2 (0.88 m) | far3 (0.88 m) |
|---|---|---|---|---|---|
| slow | 0.109 / 0.058 | *0.064 · 9.7 s* | 0.109 · 10.2 s | 0.109 · 15.1 s | 0.109 · 15.3 s |
| base | 0.190 / 0.101 | *0.102 · 6.0 s* | 0.190 · 5.8 s | 0.190 · 8.7 s | 0.190 · 8.7 s |
| fast | 0.326 / 0.174 | *0.163 · 3.8 s* | 0.326 · 3.4 s | 0.326 · 5.1 s | 0.326 · 5.1 s |
| fast_2 | 0.598 / 0.319 | *0.260 · 2.4 s* | *0.455 · 2.4 s* | 0.598 · 2.8 s | 0.598 · 2.8 s |

- `far1_fast_2` is capped at 0.455 m/s (76% of 0.598), 1.4x above `far1_fast`.
- fast_2 ceiling on far2/far3 is ~0.65 m/s (`speed_scale` 23.8, far2 at 1.2 rad/s).
- far2 and far3 have the same path length by coincidence, not the same
  proximity: far3 sits 6.4 cm farther out (mean reach 0.610 vs 0.546 m) but
  turns 9 deg less (83 vs 92 deg). Mean reach from the base: near 0.22, far1
  0.38, far2 0.55, far3 0.61 m - the far2 -> far3 step is the smallest.

Peak joint speed (rad/s) and the share of the leg where touch sensing is
**off** (joint speed above the 0.65 rad/s velocity gate - the impedance
controller still runs, but a push there is only sensed once the arm slows):

| Mode | near | far1 | far2 | far3 |
|---|---|---|---|---|
| slow | 0.29 · 0% | 0.29 · 0% | 0.20 · 0% | 0.18 · 0% |
| base | 0.47 · 0% | 0.50 · 0% | 0.35 · 0% | 0.31 · 0% |
| fast | 0.75 · 27% | 0.86 · 36% | 0.61 · 0% | 0.53 · 0% |
| fast_2 | 1.20 · 51% | 1.20 · 51% | 1.11 · 48% | 0.98 · 43% |

**Limits and how they are set**

| Limit | Value | Where |
|---|---|---|
| Compliant-leg joint cap | 1.2 rad/s (1.0 until 2026-12-18) | `PickPlaceStates.cpp`, `ComplianceCartesianMove` |
| Rigid-leg joint cap | 1.0 rad/s | `PickPlaceStates.cpp`, `DirectJointMove` |
| QP joint-speed cap | 95% of URDF: 1.326 rad/s joints 1-3, 1.161 joints 4-6 (75% until 2026-12-18) | `velocityPercent` in the YAML |
| Bridge lead clamp | `delta_max` 0.052 rad (needs ~speed x 34 ms, kept 1.28x above it) | launch file |
| Divergence pause | `divergence_pause` x `speed_scale`, ceiling 0.16 rad so `model_real_gate` (0.32) stays 2x above it | `PickPlaceStates.cpp` |
| Hardware | 1.396 rad/s joints 1-3, 1.222 joints 4-6 (URDF, Kinova actuators) | cannot be raised |

- **Per-chain `v_max`** on the compliant legs sets the matched speeds: near
  0.1254, far1 0.0717, far2 0.0504, far3 0.0445 rad/s (x `speed_scale`).
  near's lower ladder comes from its own trial `speed_scale` values.
- **Touch sensing at mid-leg** (force reading kept: 100% below 0.05 rad/s,
  0% above 0.65): slow 59-79%, base 25-56%, fast 0-19%, fast_2 0%.
- **Leg time**: `T = max(duration / speed_scale, 1.875 x biggest joint move / min(v_max x speed_scale, 1.2))`.
  1.875 is the peak/average ratio of the smooth (quintic) profile. Each leg
  logs this as `effective duration`.
- **Tool speeds (m/s)** are not computed by the controller. They come from
  forward kinematics (`src/kinova_6dof.urdf`, `tool_frame` = the arm's flange,
  not the fingertips) along each planned leg: path length / T = mean, fastest
  step = peak (about 1.9x mean). These are **planned** values - confirm with
  recorded `/joint_states` before publishing.
- **1.2 rad/s is untested.** 1.0 rad/s ran fine on near/far1 fast_2
  (2026-12-17). Before going live, check the arm's own joint-speed limits in
  the Kinova Web App. Test fast_2 untouched one chain at a time; on
  `QP failed` or a Joint Fault, stop and lower the cap.
- `speed_scale` also drives the rigid legs and entry move, so they speed up
  with each mode; at fast_2 most of them hit the 1.0 rad/s cap
  (`capped at 1.0` log lines are expected).
- Unload roll: 7.7-8.0 s in every mode.
- Full cycle (start to start, no pauses), slow / base / fast / fast_2:
  near 58 / 43 / 33 / 25 s, far1 51 / 36 / 28 / 24 s,
  far2 58 / 40 / 30 / 24 s, far3 52 / 37 / 28 / 24 s.
- History: 2026-12-16 equal *time* per mode (m/s rose with distance), and
  fast 13 -> 10 (felt the same as fast_2); 2026-12-17 equal m/s at 1.0 rad/s
  (fast 0.272, fast_2 0.434); 2026-12-18 caps raised, near given its own
  ladder, far modes raised step by step to 0.109 / 0.190 / 0.326 / 0.598 m/s.

### Contact handling (compliant legs)

| Step | What happens | Log line |
|---|---|---|
| Start | The arm holds still for `start_dwell` (0.3 s) with contact checks off, then the clock starts. Stops the force ringing left by a fast rigid leg from reading as contact | `start dwell over` |
| Pause | Force > `contact_force_threshold` (2.0 N), moment > `contact_moment_threshold` (2.0 Nm), or model-vs-real divergence > `divergence_pause` | `CLOCK PAUSED` |
| Hold | The trajectory clock stops; the model is resynced to the encoders every tick, so the arm **holds** (moves only a few mm) rather than yields | `PAUSED - contact` |
| Clear | Wrench stays below threshold for `clear_hold_time` (0.3 s) | `CONTACT CLEARED - returning ...` |
| Resume | The arm returns to where it was when the pause started (its nearest point on the path), then continues | `Back at the hold point ... CLOCK RESUMED` |

The bridge deadband (4.5 N) is above the 2.0 N threshold, so in practice
**a push must read over 4.5 N** to pause the arm. A firm 10 N push reads
about 5-6 N.

---

## Wrench estimate and safety gates

There is no F/T sensor reading yet. The wrench is estimated from joint
torques in `kortex_mc_rtc_bridge_impedance.cpp`:

1. `tau_ext = tau_bias - torque_sign * tau_measured` (bias includes `M(q)·q̈`
   from a filtered acceleration estimate)
2. Damped least squares: `F = J (JᵀJ + λ²I)⁻¹ tau_ext`, clamped to 60 N / 15 Nm
3. World-frame tare: averaged over 0.5 s, after a 3 s startup delay
4. 50 ms low-pass filter (the unfiltered value is logged as RAW)
5. Deadband on the force and moment norms
6. Velocity gate: full wrench below `qd_gate_low`, zero above `qd_gate_high`

**Bridge parameters** (`src/pick_and_place/launch/pick_place_real.launch.py`)

| Parameter | Value | Note |
|---|---|---|
| `dry_run` | `False` | `True` = nothing is published (validate in RViz with `dry_run_validation: true` in the YAML) |
| `torque_sign` | -1.0 | |
| `wrench_dls_lambda2` | 0.05 | Was 4.0, which shrank pushes 10-30x |
| `deadband_force` | 4.5 N | Untouched residual reaches ~3.4 N on far3 + fast_2 |
| `deadband_moment` | 1.5 Nm | Untouched residual is 0.1-0.65 Nm since the tool mass fix |
| `qd_gate_low` / `qd_gate_high` | 0.05 / 0.65 rad/s | |
| `delta_max` | 0.052 rad | Max lead of a streamed command over the real arm (0.040 until 2026-12-18) |
| `model_real_gate` | 0.32 rad | |

**Safety gates**

- **`model_real_gate`** (bridge): if the model gets ahead of the real arm by
  more than this on any joint, nothing is published (`SAFETY GATE ...`).
- **`FIRST CMD MISMATCH`** (bridge): a large first command is refused.
- **`track_tolerance`** (`DirectJointMove`, 0.15 rad): if the arm drifts off the
  plan, the move stops and holds (`ABORTED`). Moves the arm can't safely
  start are `REFUSED`.
- **Stall guard** (streamed legs): pauses the clock when the model outruns
  the arm, and resumes once the arm catches up.
- **Return timeout** (compliant legs, `return_timeout`, 10 s): if the arm
  can't get back to its hold point within 10 s of the clear, re-pauses
  included, it carries on from where it is (`Could NOT return to the hold
  point`). Before 2026-12-07 the timer restarted on every re-pause, so the
  arm could stay stuck until freed by hand.
- **`FORCED ADVANCE`**: a compliant leg that times out still moves on, but
  logs this tag so the trial can be found and checked afterwards.

---

## Known issues and open items

**Compliance**

- [ ] **Speed-dependent compliance.** The velocity gate scales the wrench
  down as joints speed up. At fast and fast_2 it removes most or all of it
  around each compliant leg's peak speed, so a push mid-leg may go
  undetected. This confounds the speed factor with compliance. Options:
  read the Bota sensor, widen `qd_gate_high`, or scale the threshold with
  speed. Seen 2026-12-07 (far3_fast_2, `start_4_end`): an accidental touch
  on the upper arm (not the wrist) read 24 N before the gate and 0.00 after
  it at 0.82 rad/s; the arm went on ~25 cm and paused only ~0.7 s later as
  it slowed. A wrist touch at full fast_2 speed is not yet tested.
- [ ] **Stuck after a false pause at fast_2** (seen 2026-12-07, `near_fast_2`,
  `step_1_return`, untouched). The arm lagged its reference by ~8 cm, the
  force channel fired on the arm's own acceleration, and the "hold point"
  it returns to is the reference, not where the arm was. Each attempt to
  catch up re-triggered the pause (18 times in ~15 s). The hold point is now
  the arm's own pose when the pause starts (tested 2026-12-07: no more
  catch-up jumps), but the leg still crawled: 30 false pauses in ~20 s,
  because the near chain reads 3.2-4.4 N with the arm standing still. Each
  hold also let the arm sag a few mm; once it was over 2 cm off the path,
  the lift back re-triggered the pause and it stayed stuck until pushed.
  A 10 s return timeout now ends each stuck episode (tested: it fired after
  10.4 s), but on near_fast_2 the arm fell straight back into the loop:
  51 pauses, `step_1_return` took ~39 s instead of 1.66 s and still needed a
  hand. near_fast: 2-3 short false stops per run. **near_fast_2 is not
  usable with the joint-torque estimate.** The real fix is the Bota.
- [ ] **Hold vs yield.** While paused the arm holds still (~7 mm under a
  17 N push). Decide whether it should visibly give way instead.
- [ ] **Joint legs are rigid.** Contact is only acted on during the two
  compliant legs.
- [ ] **Bota SensONE T15 is mounted but not read.** Reading it directly
  would remove the Jacobian inversion and the arm-dynamics noise, and allow
  a looser velocity gate. Bota ships a ROS 2 driver.
- Contact is only meaningful at the gripper. Pushing on the arm's links
  gives an inconsistent response, so the protocol limits contact to the
  end-effector.
- The moment sign was never checked (pausing uses magnitudes only).

**Testing with the compliant start <-> step_1 legs (since 2026-12-07)**

Tested: near at base (push), near_fast_2 untouched (clean), near_fast and
far2_fast (push in `step_1*`), far3_fast (push in both compliant legs),
far3_fast_2 (push in `step_1_far3`). Every push paused, cleared, returned
and resumed; pushes were firm (10-38 N).

- [ ] far1 at any speed.
- [ ] A light (~10 N or less) push at fast_2: the lightest push that still
  stops the arm at speed is unknown.
- [x] `start_dwell` (0.3 s): far3_fast_2 no longer pauses at t = 0 of
  `start_4_end` (2026-12-07).

**Other**

- **Startup QP failure.** A single `QP failed to run()` right after launch
  stops the controller for good. The `[TrialGate] waiting` line never
  appears and `/trial_config` does nothing. Seen every time `joint_4` or
  `joint_6` was near ±π at launch (`joint_6` at 3.04-3.06, `joint_4` at
  3.132). Recovery: Ctrl-C, jog the arm to the start pose, relaunch.
- **`waypoints:` stop the arm** at every via-point (each segment has its own
  quintic). Use `targets:` only until the profile is reworked.

---

## Debugging tips

- **Check what is installed, not just the source.** The YAML is installed
  by `colcon build`; `mc_rtc.yaml` and the URDFs are read from copies.
  Stale copies caused several false leads.
- **No `[TrialGate] waiting` line = the controller is not running.**
- **To check push direction, compare the world-frame EE position** (the
  `SIGN CHECK world_dev` log), not the wrench against the compliance pose:
  they are in different frames.
- **Capture poses from mc_rtc logs, not the Kinova web app.** The web app
  reports the tool pose at a different reference point.
- **Grep the session log for:** `CLOCK PAUSED`, `CONTACT CLEARED`,
  `CLOCK RESUMED`, `Could NOT return`, `FORCED ADVANCE`, `SAFETY GATE`,
  `ABORTED`, `REFUSED`, `QP failed`.
- When tuning a threshold, check it against **far3 + fast_2** (largest
  untouched residual) and **near + fast_2** (fastest compliant leg), not one
  slow log.

---

## History of fixes

Short summary only. Details are in the commit messages and YAML comments.

**2026-07-27: impedance bridge review**
- Arm jerked with no contact → inertial torque was read as contact; added a filtered acceleration estimate (`accel_filter_tau`).
- Arm "went crazy" near singularities → plain Jacobian inverse replaced with damped least squares, plus force/moment clamps.
- Compliance was off during any real motion → velocity gate made a parameter.
- Timestep mismatch across configs and dead config removed.

**2026-08-19 to 08-26: first hardware sessions**
- RT overruns / `WRONG_SERVOING_MODE` → Kortex driver was launched twice; `ros2_control_node` now runs with `chrt -f 80`.
- Wrong controller loaded → `pick_and_place` got its own `mc_rtc.yaml`.
- JTC rejected every command → `allow_nonzero_velocity_at_trajectory_end: true`.
- Confusing sign check → compared vectors in different frames; now uses world-frame EE position.
- Compliance too stiff → gains set to mass 3/2, stiffness 100/10, damping 60/15 (linear/angular).
- Wrong home pose → web-app coordinates don't match mc_rtc's `tool_frame`; poses re-captured from mc_rtc.
- Three E-stops: the model raced ahead of the real arm → added `model_real_gate`; states resync to the real robot and check arrival on the real arm.
- Joint moves too fast → explicit quintic profile capped by `v_max`.
- Every timed state ran 5x fast → `Timestep` 0.005 vs the bridge's 1 kHz loop; set to 0.001.

**2026-08-31 to 09-07: full cycle**
- Cartesian legs that stalled switched to joint moves; poses re-captured.
- `ComplianceCartesianMove` deadlocked on contact → fixed; added clock-pause logging.
- Place side rewritten as carry-and-tip (container unload).

**2026-09-23 to 09-30: speed and trials**
- One global `speed_scale` knob; tracking ceiling measured.
- Stall guard added to joint moves.
- Runtime trial selection on `/trial_config`; arm parks at `TrialGate` between trials.
- `dry_run_validation` flag for RViz checks.
- Mid-path stop on via-points → replaced with a shifted hover point.

**2026-10-07 to 10-14: new workspace and distance chains**
- New workspace poses; both traverse directions made compliant.
- Shaky motion, lag and mid-leg stalls fixed; the stall guard now exits only once the arm has caught up.
- near / far1 / far2 chains, each with its own start pose; trial names became `<chain>_<speed>`.
- Speed oscillation and drift in joint moves fixed; contact pause fixed.

**2026-10-21 to 10-28: faster joint legs, F/T sensor mounted**
- Carry wrist angle unified; unload roll speed fixed in every trial.
- All joint legs sent straight to the JTC (`DirectJointMove`); bridge limits resized for faster compliant legs.
- Bota F/T sensor mounted; deadbands raised as a stopgap for a phantom moment.
- Startup QP failure identified (see Known issues).

**2026-11-04 to 11-13: far3 and fast_2**
- far3 chain and fast_2 speed added.
- Speeds raised to 2.6 / 4.2 / 13 / 16; QP joint-speed cap raised to 75%; `delta_max` / `model_real_gate` resized.

**2026-11-23: impedance at higher speed**
- Phantom ~2 Nm moment → gripper + Bota mass (1.156 kg) were missing from the URDF; added to all four copies.
- Pushes read 10-30x too small → `wrench_dls_lambda2` 4.0 → 0.05.
- Deadbands set to 4.5 N / 1.5 Nm; verified untouched on far3 + fast_2 and with a push on far3 + base.

**2026-12-16 to 12-18: speed conditions for reporting**
- Speed factor defined as end-effector speed (m/s), matched across chains where reachable; per-chain `v_max` on the compliant legs.
- Compliant-leg joint cap 1.0 -> 1.2 rad/s, QP cap 75% -> 95%, `delta_max` 0.040 -> 0.052, divergence pause capped at 0.16 rad.
- Modes: 0.109 / 0.190 / 0.326 / 0.598 m/s on far1-3 (`speed_scale` 4 / 7 / 12 / 22); near on its own ladder 0.064 / 0.102 / 0.163 / 0.26 m/s.

---

## Research side

**Direction:** personalization via teacher/student distillation, with a
contactless student.
- A multimodal teacher (physio + visual) trains a contactless student, and
  gives a population prior adapted by quick per-participant calibration.
- Contactless options: camera rPPG (HR/HRV), thermal imaging for arousal.
  CAST-Phys is a related dataset.
- rPPG needs a stable, well-lit view of the face, which constrains camera
  placement.

**MultiPhysio-HRC proof of concept** (`research/multiphysio_poc`; the latest
scripts and results are on the `research` branch):
- Distillation does not help yet: the teacher barely beats the student on
  anything the student can represent.
- Features mostly encode participant identity, which supports
  per-participant calibration.
- NASA-TLX (cognitive load) is the most learnable target; SAM ratings are
  noisy; STAI is trait-like.
- The HR channel is unusable as released (beat-detection artifacts).
- The dataset paper can't be reproduced exactly (its data version was
  deleted).

**Data strategy:** MultiPhysio-HRC de-risks the perception pipeline but can't
replace our own trials. It is an open-loop task with no adaptive robot and
no controlled trajectory/speed manipulation.

```bash
cd research/multiphysio_poc
pip install -r requirements.txt
python prepare_dataset.py --data-dir ./data
python train_distill.py --data-dir ./data
```
