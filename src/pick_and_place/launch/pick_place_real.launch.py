from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():


    cleanup = ExecuteProcess(
        cmd=['bash', '-c',
             'pkill -9 -f kortex_mc_rtc_bridge 2>/dev/null || true; '
             'pkill -9 -f mc_rtc_ticker 2>/dev/null || true; '
             'fuser -k 4242/tcp 4343/tcp 2>/dev/null || true; '
             'rm -f /tmp/mc_rtc*.ipc /tmp/mc_rtc*.sock; '
             'sleep 1'
        ],
        output='screen'
    )

    # ── 1. Kortex driver (real robot) ─────────────────────────────────────
    # Launched under chrt -f 80 (SCHED_FIFO) so ros2_control_node inherits
    # real-time priority on fork/exec - without this the 1kHz control loop
    # intermittently overruns its budget under SCHED_OTHER (verified on
    # real hardware: manually elevating a running ros2_control_node PID via
    # `chrt -f -p 80 <pid>` eliminated "Overrun detected!" warnings).
    kortex = ExecuteProcess(
        cmd=[
            'chrt', '-f', '80',
            'ros2', 'launch', 'kortex_bringup', 'gen3.launch.py',
            'robot_ip:=192.168.1.10',
            'dof:=6',
            'use_fake_hardware:=false',
            'launch_rviz:=false',
            'use_internal_bus_gripper_comm:=true',
            'gripper:=robotiq_2f_85',
            'gripper_joint_name:=robotiq_85_left_knuckle_joint',
            'robot_type:=gen3',
#            'robot_controller:=joint_group_position_controller',
            'controllers_file:=' + os.path.join(get_package_share_directory('pick_and_place'), 'config', 'ros2_controllers.yaml'),
        ],
        output='screen'
    )

#    mc_rtc_bridge = TimerAction(
#        period=12.0,
#        actions=[
#            ExecuteProcess(
#                cmd=[
#                    'ros2', 'launch', 'mc_rtc_ros_control', 'control.launch.py',
#                    'publish_to:=/joint_trajectory_controller/joint_trajectory',
#                    'subscribe_to:=/joint_states',
#                ],
#                output='screen'
#            )
#        ]
#    )

    # ── 2. Closed-Loop Bridge ──────────────────────────────────────────────
    # Uses impedance_control's wrench-aware bridge (not this package's own
    # kortex_mc_rtc_bridge, see the note at the top of that file) so
    # ComplianceCartesianMove has a real measuredWrench() to react to.
    mc_rtc_bridge = TimerAction(
        period=12.0, # Wait 8 seconds for kortex driver to load
        actions=[
            Node(
                package='impedance_control',
                executable='kortex_mc_rtc_bridge_impedance',
                output='screen',
                parameters=[{
                    'use_sim_time': False,
                    # SAFETY DEFAULT - still True (2026-08-19, updated
                    # 2026-08-24). Three E-stops happened testing MoveHome,
                    # each initially chased as a symptom (pose error, then
                    # delta_max) before the real root cause was found: the
                    # bridge's internal QP-solved robot model (gc_->robot())
                    # integrates open-loop and is NEVER resynced to the real
                    # encoder-observed arm - it can race arbitrarily far
                    # ahead of reality. Fixed in
                    # kortex_mc_rtc_bridge_impedance.cpp: divergence is now
                    # computed every tick and used as a hard publish gate
                    # (model_real_gate below) - if the model has drifted
                    # past that threshold, the bridge refuses to publish and
                    # logs loudly instead of continuing to command a
                    # fictional position. MoveHome also switched to
                    # joint-space (2026-08-24) with a lowered stiffness, to
                    # route around a stall found in the Cartesian version -
                    # see README problems 12-13.
                    #
                    # delta_max cut further (0.005 -> 0.002) for the FIRST
                    # live test of the new joint-space MoveHome specifically
                    # (2026-08-24): this is a HARD cap on real robot speed
                    # (~0.5 rad/s -> ~0.2 rad/s, i.e. ~28.6 deg/s ->
                    # ~11.5 deg/s sustained max) independent of whatever
                    # MoveHome's new stiffness:0.05 does internally - that
                    # value is an untested estimate (dry-run can't validate
                    # real tracking pace at all), so this gives a second,
                    # unconditional layer of caution: even if the estimate
                    # is wrong and ctl.robot() moves faster than expected,
                    # the real arm still cannot exceed this rate, and the
                    # model_real_gate above will halt publishing well before
                    # any dangerous divergence accumulates either way. Loosen
                    # back toward 0.005 once this specific test is confirmed
                    # safe.
                    #
                    # LIVE TEST 2026-08-26 RESULT: MoveHome converged
                    # correctly, but MoveToPick did not (ComplianceCartesian-
                    # Move's target had no v_max-style speed bound, so real
                    # joint_5 chronically lagged the model - up to 0.04 rad,
                    # never closing - ending 0.245 m / 0.95 rad short of
                    # pick_pose after settle_timeout, correctly FORCED
                    # ADVANCE-tagged). ReturnHome then had to cover more
                    # distance than usual in its fixed 4.0s duration,
                    # requested a peak velocity past what delta_max lets the
                    # real arm track, tripped model_real_gate almost
                    # immediately, and stalled: the real arm froze safely
                    # (gate correctly refused to publish - confirmed no
                    # dangerous motion, E-stop was not needed), but nothing
                    # resyncs ctl.robot() mid-run, so it could never recover
                    # on its own. This is the SAME missing-speed-bound bug
                    # already found and fixed for MoveHome/JointMove on
                    # 2026-08-24 (see above) - just never migrated onto
                    # CartesianMove/ComplianceCartesianMove, which ReturnHome
                    # and MoveToPick use. FIXED 2026-08-26 in
                    # PickPlaceStates.cpp: both states now compute an
                    # effective_duration_ the same way JointMove does
                    # (duration becomes a MINIMUM, stretched so peak
                    # linear/angular velocity stays under new v_max_lin_/
                    # v_max_ang_ config, default 0.05 m/s / 0.05 rad/s).
                    #
                    # DRY-RUN VALIDATED 2026-08-26 (bypass: init=MoveToPick):
                    # ReturnHome's duration correctly auto-stretched
                    # 4.00s -> 9.03s (matches 1.875*ori_delta/v_max_ang
                    # exactly), no QP failure, model-vs-real deviation
                    # plateaued instead of climbing unbounded, MoveToPick
                    # FORCED ADVANCE-tagged and ReturnHome held instead of
                    # advancing - both per design. init reverted to MoveHome.
                    # E-stop operator reconfirmed physically present
                    # immediately before this live test, per protocol. Same
                    # watch-items as before: delta_max/model_real_gate still
                    # apply regardless of state; revert to True immediately
                    # on anything genuinely unexpected (fast/jerky/wrong-
                    # direction motion, or a gate-trip that doesn't clear).
                    'dry_run': False,
                    'torque_sign': -1.0,
                    # 1.0 -> 4.5 on 2026-11-23, for the new wrench_dls_lambda2
                    # below. Measured untouched at 0.05 (far3, speed_scale 16,
                    # the farthest/fastest condition): RAW force 1.3-2.2 N
                    # stopped, 1.6-2.6 N moving, and the filtered value
                    # reached 3.41 N - a 3.0 deadband let that through and
                    # paused step_2_far3 with nobody touching it. 4.5 is
                    # ~30% over that. contact_force_threshold (2.0 in the
                    # YAML) is now below this, so the deadband decides: a
                    # force contact pauses as soon as it passes 4.5 (unless
                    # the velocity gate scales it under 2.0). Cost: a 10 N
                    # push reads ~5-6 N, so only firm pushes register.
                    'deadband_force': 4.5,
                    # 4.0 (default, never set here) -> 0.05 on 2026-11-23.
                    # At 4.0 the damped solve shrank real forces ~10-30x and
                    # leaked them into the moment: a firm push in
                    # step_1_far1_return read 0.83 N force / 1.93 Nm, so only
                    # the moment channel ever detected contact. Offline model
                    # along step_2_far1 <-> step_1_far1: a true 10 N push
                    # reads 0.35-0.86 N at 4.0, 4.7-6.2 N at 0.05. Cost: noise
                    # gain is at most 1/(2*sqrt(0.05)) = 2.2 N per Nm of
                    # joint-torque error, even at the near-singular wrist
                    # (joint_5 ~0.12) in step_2_far1.
                    'wrench_dls_lambda2': 0.05,
                    # Back to 1.5 on 2026-11-23. It was raised to 3.0 on
                    # 2026-10-28 to hide a phantom moment (1.98 Nm untouched
                    # in step_2_far1) that appeared once the Bota sensor was
                    # fitted. Cause: the URDF had no gripper/Bota mass, so
                    # their weight leaked into the estimate as the arm moved
                    # away from the tare pose. With tool_payload_link added
                    # to the URDF, the untouched RAW moment is 0.1-0.35 Nm
                    # (it was 1.7-2.0), so 1.5 has a ~4x margin.
                    'deadband_moment': 1.5,
                    # RAISED 0.003 -> 0.004 (2026-09-23) to lift the tracking
                    # ceiling from ~0.12 to ~0.16 rad/s, which is what
                    # speed_scale 2.5-3.0 needs. This does NOT itself make the
                    # arm move faster - speed_scale does - it only stops the
                    # per-cycle clamp from being the binding limit. Measured:
                    # at 0.003 the arm tracked a commanded 0.089 rad/s at 99%.
                    # 0.004 -> 0.006 on 2026-10-12. delta_max clamps each
                    # published command to within this of the MEASURED
                    # position, so it is what actually caps real joint speed.
                    # At 0.004 the arm topped out near 0.153 rad/s while
                    # speed_scale 2.5 commanded ~0.166, and the 7% shortfall
                    # accumulated into the 0.03 stall guard every ~70 ms
                    # (live, start_1). More headroom is needed for the 'fast'
                    # trial condition to track.
                    # THIS IS A SAFETY CLAMP - it bounds how far a command may
                    # lead the arm. Raise one step at a time, watch
                    # model-vs-real in the per-state logs, and keep it well
                    # under model_real_gate below, past which the
                    # bridge stops publishing and needs a restart.
                    # 0.006 -> 0.016 on 2026-10-21, ONE 2.7x step, for fast at
                    # speed_scale 5.0. Only the six compliant legs still stream
                    # (every joint leg is a direct JTC trajectory now), and
                    # their fastest joint is joint_5: 0.369 rad/s on near at
                    # 5.0 (IK on the validated FK, which matches the measured
                    # peaks at 2.5 within 3-5%). With joint_5 answering ~34 ms
                    # late that needs a 0.0125 lead - 1.28x under 0.016. At
                    # slow/base the most any leg needs is ~0.004, so this
                    # changes nothing there; what it does loosen is how hard a
                    # runaway model can push before model_real_gate stops it.
                    # Watch for: model-vs-real on the compliant legs at fast
                    # (expect ~0.0125 at peak), and any Joint Fault.
                    # 0.016 -> 0.026 on 2026-11-04, ONE 1.6x step, for fast_2 at
                    # speed_scale 8.0. joint_5 on the compliant legs reaches
                    # 0.590 rad/s on near and far3 (0.461 far1, 0.428 far2),
                    # which needs a 0.0201 lead - 0.80x of 0.016, so the arm
                    # would have fallen behind into the divergence pause on
                    # every near/far3 fast_2 run. 0.026 gives 1.29x, the same
                    # margin fast has at 0.016. slow/base/fast need no more
                    # than 0.0125, so they are unaffected; as before, what
                    # this loosens is how hard a runaway model can push before
                    # model_real_gate stops it.
                    # 0.026 -> 0.032 on 2026-11-11, for fast doubled 5.0 -> 10.0.
                    # joint_5 on the near/far3 compliant legs reaches 0.738
                    # rad/s there (0.577 far1, 0.535 far2), a 0.0251 lead -
                    # 1.04x of 0.026, no margin. 0.032 gives 1.28x, as before.
                    # slow 2.0 / base 3.2 / fast_2 8.0 need <= 0.0201.
                    # 0.032 -> 0.040 on 2026-11-11 for fast_2 at 16, with the
                    # QP joint-speed cap raised to 75% (velocityPercent in the
                    # YAML). The compliant legs then run AT the cap on near and
                    # far3: joint_5 0.916 rad/s (lead 0.0311, 1.28x of 0.040)
                    # and joint_2 1.047 (lead 0.0356, 1.12x).
                    # 0.040 -> 0.052 on 2026-12-18: the compliant legs now run
                    # joint_1 at up to 1.2 rad/s (lead ~0.041), 1.28x as before.
                    'delta_max': 0.052,
                    # 0.05 -> 0.10 on 2026-10-21. The compliant legs pause at
                    # divergence_pause x speed_scale = 0.010 x 5.0 = 0.050 at
                    # fast; this gate must sit above that or the bridge stops
                    # publishing at the same moment the state pauses. 0.10
                    # keeps today's 2x ratio (0.05 vs 0.025 at 2.5).
                    # 0.10 -> 0.16 on 2026-11-04 for fast_2: the pause is
                    # 0.010 x 8.0 = 0.080 there, 0.10 would be only 1.25x
                    # above it. 0.16 keeps the 2x ratio.
                    # 0.16 -> 0.20 on 2026-11-11: fast is now 10.0, pause at
                    # 0.010 x 10.0 = 0.100; 0.20 keeps the 2x ratio.
                    # 0.20 -> 0.32 on 2026-11-11: fast_2 is now 16.0, pause at
                    # 0.010 x 16.0 = 0.160; 0.32 keeps the 2x ratio.
                    'model_real_gate': 0.32,
                    # Velocity gate on the estimated wrench: full below low,
                    # zero above high. Was the bridge default (0.05 / 0.3)
                    # until 2026-10-21. At fast 5.0 the compliant legs reach
                    # 0.369 rad/s, past 0.3, where NO contact force would get
                    # through - the arm would not notice a touch at all.
                    # 0.65 keeps fast's peak at ~47% (today ~46% at 2.5), and
                    # raises base to ~89% (was ~73%) and slow to ~96% (~90%):
                    # compliance is no less sensitive anywhere. If slow/base
                    # start pausing on the compliant legs with nobody touching
                    # them, that is motion-induced wrench error getting
                    # through - raise contact_force_threshold, not this.
                    # NOT changed on 2026-11-11 when slow/base/fast doubled
                    # (2.0 / 3.2 / 10.0): now ~84% slow, ~69% base, and 0% at
                    # fast's peak on near/far3 (0.738 rad/s > 0.65). ~1.35
                    # would put fast back at ~47%, but it also raises every
                    # other mode's sensitivity - a decision, not a fix.
                    'qd_gate_low': 0.05,
                    'qd_gate_high': 0.65,
                }]
            )
        ]
    )

    return LaunchDescription([
        cleanup,
        kortex,
        mc_rtc_bridge,
    ])
