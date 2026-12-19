# UR5 PD-Only Tracking

The single-UR5 inverse-dynamics example uses planned torque plus joint PD, with `useFeedbackPolicy: false`.
MPC still replans from measured state; disabling its feedback-gain matrix does not make the controller open-loop.
The identified URDF, drivetrain and fixed identification-session MuJoCo plant are unchanged by this tuning.
The FD controller, dual-UR5 configuration and TurboMPC repository are unchanged.

## Feedback and Costs

At the MRT update rate, the controller computes

\[
\tau_{\mathrm{raw}}=\tau_{\mathrm{MPC}}
  +K_p(q_{\mathrm{policy}}-q)
  +K_d(v_{\mathrm{policy}}-v).
\]

The existing torque filter and effort clamp follow this sum.
PD follows the interpolated MPC policy, not the upstream target directly.
It therefore cannot remove a lag that the optimizer deliberately puts in its policy.

| Setting | Previous | Selected | Reason |
| --- | --- | --- | --- |
| MPC feedback policy | Enabled alongside PD | Disabled | No feedback matrix required at execution |
| Joint Kp | `[25,25,25,16,16,16]` | `[75,100,60,25,25,16]` | Moderate policy-position correction |
| Joint Kd | `[10,10,10,8,8,8]` | `[12,15,12,8,8,8]` | Retain wrist damping |
| Acceleration R scaling | `0.1` | `0.0001` | Reduce optimizer-generated target lag |
| Torque R scaling | `0.0001` | `0.000001` | Avoid excessive effort regularization, including gravity torque |
| SQP limit mu / delta | Ineffective settings | `0.01 / 0.01`, explicitly applied | Real soft costs on enabled input/position/velocity limits |
| Planned velocity envelope | `3.15/3.2 rad/s` | `2 rad/s` | Reserve margin for soft-bound and PD transients |
| Torque-filter alpha | `1.0` | `0.5` | Light filtering, about 1 ms low-frequency delay at 1 kHz MRT |
| SQP iterations, dt, horizon | `1`, `0.02 s`, `1 s` | Unchanged | Preserve approximately 100 Hz operation |

Tracking weights, position/acceleration/torque bounds and collision settings are unchanged.
The original filter `g_min=1e-6`, `g_max=1.0` is retained to preserve recovery after measured-state disturbances.
The example target publishers send their own tracking weights, overriding the YAML defaults for those targets.
Changing only the YAML tracking scaling would therefore not retune these example commands.

### SQP Limit Fix

The previous ID interface registered linear limit inequalities, but the default SQP QP path did not enforce or penalize those rows.
The global SQP barrier settings alone were ineffective in that path.
The ID interface now explicitly wraps each enabled box constraint in OCS2's `StateInputSoftConstraint` and `RelaxedBarrierPenalty` when SQP is selected.
It retains the inequality rows for diagnostics.
The existing `sqp.inequalityConstraintMu/Delta` now control these explicit soft costs; `inputLimits.mu/delta` do not control this SQP path.
No OCS2-stack change or new optimizer is needed; this wrapper does not require regenerating existing dynamics libraries.
The costs have analytic box-constraint derivatives.

These are still soft limits, not hard guarantees.
Predicted and measured values can exceed the planning bounds; the lower planned velocity envelope reserves margin below the unchanged URDF velocity ratings.
Some optimized horizon inputs still violate the soft acceleration bounds; the tests do not certify full-policy feasibility.
The existing final effort clamp remains active.
Large disturbances outside the tested envelope require separate validation.

## Validation

Tests run sequentially in `ros_jazzy`, with a 100 Hz MPC request and 1 kHz MRT.
The baseline is commit `31ce6b6`, before this tuning and the explicit SQP limit costs.
Free-space fixtures remove the wall/box, disable collision costs/hard stops and make the floor visual-only.
The production scene is not replaced.
Commands are the existing 50 Hz zero-order-held sine publishers, with no added preview or target-weight changes.
Each motion excludes its first 3 seconds from steady statistics; transition peaks are reported separately.
Measurements are `/joint_states`, with EE pose computed by FK and independently checked against MuJoCo geometry.
RMSE is not phase-corrected.
The plot uses whole-period simulation-time origins to compare the same command phase, not fitted output shifts.

| Check | Original MPC feedback + PD | PD only, original costs | Tuned PD + MPC |
| --- | --- | --- | --- |
| Worst-joint RMSE, 0.5 Hz | 0.206 rad | 0.206 rad | 0.063 rad |
| Joint sine lag, 0.5 Hz | 440-450 ms | 440-450 ms | 89-114 ms |
| EE position-norm RMSE, 0.5 Hz | 44.8 mm | 44.7 mm | 13.7 mm |
| EE orientation RMSE, 0.5 Hz | 5.35 deg | 5.34 deg | 1.28 deg |
| Actual MPC updates | 97.8 Hz | 97.4 Hz | 97.7 Hz |
| Average advance | 2.06 ms | 1.95 ms | 2.32 ms |

The two final 0.5 Hz repeats give 0.0628-0.0630 rad worst-joint RMSE and 13.64-13.69 mm EE RMSE.
At 0.2 Hz the final result is 0.0244 rad worst-joint RMSE and 5.22 mm EE position RMSE, with 0.50 deg orientation RMSE.
The 1 Hz check uses reduced amplitudes (0.1 rad per joint, 40% of the EE motion amplitudes) and gives 0.0499 rad / 10.69 mm / 1.01 deg.
The standard 0.2/0.5 Hz amplitudes are `[0.25,0.25,0.25,0.2,0.2,0.2]` rad for joints and `[0.05,0.05,0.03]` m / `[0.1,0.1,0]` rad for EE position/RPY.
Neither result is a claim that every full-amplitude target can be tracked at 1 Hz.

Both +5 N and -5 N world-x pushes last 2 s and stay inside the 5 mm EE-error band throughout.
Peak displacement is 1.66/1.68 mm and mean final error is 0.029/0.036 mm; the original feedback-policy push reaches 20.2 mm before recovering.
Across seven final trials, including target switches and the default obstacle-enabled scene, sampled effort remains below 83.5 Nm and sampled speed below 2.97 rad/s, with no MPC-loop failure.
The default scene runs at 97.3 Hz; its 0.2 Hz joint/EE RMSE is 0.0845 rad / 5.29 mm, reported separately because avoidance can change the joint path.
No moving-obstacle publisher was running in these checks.
All recorded final policy messages have feedforward controller type 1.

Independent replay checks 14,755 free-space measured configurations, including transitions, with no contacts and FK position differences below `1.4e-10 m`.
The numerical record is [tracking metrics](./assets/ur5_pd_tracking.json); the reproduction script uses explicit runtime/tracking/recovery gates in addition to the exploratory logger's looser motion gates.

![Published targets versus measured motion](./assets/ur5_pd_tracking.png)

![Measured configurations in MuJoCo](./assets/ur5_pd_replay.png)

Lower input regularization improves tracking but increases sampled torque slew compared with the slower baseline.
Smooth measured position/velocity and bounded transient effort must be checked alongside RMSE; a faster policy is not automatically a smoother torque signal.
Aggressive lower-R, heavily filtered, and two-iteration candidates were rejected when transition speed, wrist ripple or torque clipping worsened.
A loose `g_min=1.0` cost-focused filter improved sine tracking but left about 26 mm error after the push, so it was rejected too.
No hardware robustness or TurboMPC solve-rate claim follows from these OCS2 simulation measurements.

The pre-existing SIGINT shutdown problem remains open: the simulator reports heap corruption or SIGSEGV after controller deactivation.
The saved metrics include simulator error exit codes as well as the heap-message flag; a false heap flag alone does not mean clean exit.
The tracking pass flag does not certify clean shutdown.

## Repeat

From the repository root in a sourced workspace, run one test at a time:

```bash
export ROS_DOMAIN_ID=46
export OMP_WAIT_POLICY=PASSIVE
python3 tests/model_validation/ur5_tracking.py \
  --prefix "$PWD/demo_videos/ur5_pd_tuning/final_05" \
  --frequency 0.5 --duration 10
python3 tests/model_validation/ur5_tracking.py \
  --prefix "$PWD/demo_videos/ur5_pd_tuning/final_02" \
  --frequency 0.2 --duration 15 --reuse-libraries
python3 tests/model_validation/ur5_tracking.py \
  --prefix "$PWD/demo_videos/ur5_pd_tuning/final_1" \
  --frequency 1.0 --duration 10 --joint-amplitude 0.1 \
  --ee-amplitude-scale 0.4 --reuse-libraries
python3 tests/model_validation/ur5_tracking.py \
  --prefix "$PWD/demo_videos/ur5_pd_tuning/final_push" \
  --motions ee --ee-amplitude-scale 0.0 --push-force 5 \
  --duration 10 --reuse-libraries
```

Reuse generated libraries only after generating the matching identified model.
The push test applies 5 N along world x at `ur_arm_tool0` for 2 simulation seconds, starting 2 seconds into the steady EE phase, then publishes zero force.
The model is unchanged during the test.
Recordings include target/measured positions, velocity, effort, sampled published policy, force command, frequency-response estimates, torque slew, policy residuals and loop timing.
Joint effort peaks are peaks of the recorded samples, not a guarantee of unsampled motor peaks.
`--baseline-revision` changes model/config fixtures only, not the compiled controller binary.

For visual and independent geometry checks in an environment with MuJoCo, NumPy, PyYAML, Pillow and ffmpeg:

```bash
python3 tests/model_validation/check_ur5_replay.py \
  demo_videos/ur5_pd_tuning/final_05 --render --video
```

The PNG and MP4 show recorded measured configurations, including transitions, not a second physics simulation.
The ignored `demo_videos/ur5_pd_tuning/` directory contains raw evidence and candidate configurations.
The handoff at [UR5 tuning notes](./testing/ur5_pd_tuning_handoff.md) records unsuccessful candidates and remaining limits.

Check the recorded results and regenerate the plot/metrics (the comparison plot also needs the saved baseline and PD-only recordings):

```bash
python3 tests/model_validation/check_ur5_tuning.py demo_videos/ur5_pd_tuning
python3 docs/assets/plot_ur5_pd_tracking.py demo_videos/ur5_pd_tuning
```
