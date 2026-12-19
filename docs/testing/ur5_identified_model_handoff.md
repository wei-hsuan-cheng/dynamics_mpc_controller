# UR5 Identified-Model Checkpoint

Date: December 19, 2026.
Both repositories were on `jazzy` and clean before work; no commit or push was requested or performed.
The identification repository is unchanged.

## Changes

- Six moving-link inertial blocks in the single-UR5 URDF now exactly match `full_20261217/final/identified.urdf`.
- Both ID and FD model-setting arrays now match that session's fitted `drivetrain.yaml`.
- The single-UR5 MuJoCo body module now matches the after-values of that session's `model_error_report.json`.
- Shared MuJoCo defaults, dual-UR5, kinematics, collision geometry, limits, costs, solver settings and control gains are unchanged.
- FD keeps its existing Coulomb epsilon of 0.05; ID keeps the fitted 0.01.
- Provenance, test results, limitations and runnable target examples are in `docs/ur5_identified_model.md`.

The user was asked whether to use the actual ID plant or a fitted-model copy as the plant, but no answer arrived during execution.
The implemented choice is the actual ID-session plant against the fitted MPC model, avoiding circular validation.
The old identification scene includes this repository's scene, so applying its 10% model-error file to the new default plant would perturb twice.
No historical ID result was regenerated or changed.

## Build and Tests

VM: `parallels@10.211.55.17`; container: `ros_jazzy`; workspace: `/root/ocs2_ros2_ws`.
A clean Release build of `dynamics_mpc_controller` completed in 6 min 27 s with two build jobs.
Tests used `ROS_DOMAIN_ID=46` and `OMP_WAIT_POLICY=PASSIVE`, one simulation at a time.
Generated code went to `/root/ocs2_ros2_ws/auto_generated/codex_ur5_identified`, never the source tree.
All test launches and their child processes were stopped.

The scripts remain at `/tmp/codex_ur5_identified_smoke.py` and `/tmp/codex_ur5_identified_audit.py` on the Mac, VM and in the container.
The smoke script launches MuJoCo, waits for MPC observations, settles for 3 s, then runs joint/EE publishers in sequence and records measured joint positions, velocities, efforts and FK errors.
The default 0.2 Hz test used a 0.10 rad per-joint RMSE gate and 0.05 m/0.15 rad EE gates.
Both nominal and fitted models failed the strict 0.2 Hz joint gate; the fitted model improved joints 3/4 and the EE errors substantially.
The gentle fitted ID check (`--frequency 0.05 --duration 20`) passed those gates.
Full per-joint numbers and raw records are in the ignored `demo_videos/ur5_identified_validation/` directory.
`docs/assets/plot_ur5_identified.py` regenerates the nominal-versus-fitted 0.2 Hz chart from those recordings.
`ur5_identified_replay.png` visually replays measured positions, not a separate physics rollout.

The audit checks XML/YAML against the source files and compares Pinocchio RNEA at 100 sampled states.
RNEA difference was zero; the armature-augmented joint mass matrix stayed positive definite, minimum eigenvalue 0.0219947.
The source fit has wrist tensors on the semidefinite boundary with roughly 1e-10 rounding residuals; these values were preserved, not silently projected.

## Open Issues

1. ID joint-position tracking retains lag, especially at 0.2 Hz; this task did not retune costs or gains.
2. Optional FD joint motion completed, but FD EE control crossed the test's 15 rad/s speed abort threshold, both after joint motion and from a fresh launch.
   A nominal-model FD EE-only comparison on the same ID plant failed the same threshold; do not describe FD EE as validated.
3. SIGINT shutdown reports a heap-corruption diagnostic after deactivation in both nominal and fitted ID runs.
   All measurements precede shutdown; they do not establish a clean-exit result or identify the source of the heap issue.

Next work, if requested: isolate the shutdown issue and FD EE instability independently of model transfer, then assess joint tracking without changing the plant between comparisons.

## Free-Space Follow-Up

The user requested a repeat without the wall/box interfering and an explicit end-to-end target-versus-measurement figure.
The original plot did use measured `/joint_states` and FK, not optimized/predicted states, but retained static obstacle costs and MuJoCo wall/box geoms.
The old data and plot are preserved in `demo_videos/ur5_identified_validation/`.
New recordings and generated test-only fixtures are in `demo_videos/ur5_identified_free_space/`.
`tests/model_validation/ur5_tracking.py` removes wall/box links and geoms, disables MPC collision costs/hard-stop and collision visualization, and makes the floor visual-only.
The production scene/config are not changed by these fixtures.
Both MPC variants are tested against the same current ID-session plant; the nominal MPC snapshot is commit `8bab8078fc701597b887e1c249b5e637ffad9f8e`.
Command-to-measurement matching uses simulation timestamps and rejects future commands; no phase shift is fitted.
Each motion's first 3 seconds are excluded, with 15 seconds at 0.2 Hz measured afterward.
The fitted model's worst joint RMSE is now 0.09095 rad versus 0.20470 rad for the nominal model.
EE position-norm RMSE is 17.88 mm fitted versus 23.31 mm nominal; orientation RMSE is 0.03701 versus 0.07595 rad.
Both fitted tracking gates pass in free space; the nominal model still misses the joint gate.
`check_ur5_replay.py` checked all 3,221 steady-motion fitted states: no replay contacts, FK position difference to MuJoCo below 1.4e-10 m, rotation-matrix difference below 2.1e-10.
The shutdown heap error still occurs after the free-space measurements.
The gentle 0.05 Hz fitted ID run also passes in free space: worst joint RMSE 0.02241 rad, EE position RMSE 4.588 mm, orientation RMSE 0.01116 rad.
Configuration replay checks all 4,296 gentle steady states with zero contacts and the same approximately 1e-10 FK agreement.
The 0.2 Hz mean MPC rates/advance times are nominal 97.94 Hz/2.092 ms and fitted 97.76 Hz/2.030 ms.
The canonical figure now shows target-versus-measured x/y/z EE curves as well as the six joint curves and orientation error.
An extra fitted FD free-space 0.05 Hz joint-to-EE test gives worst joint RMSE 0.00314 rad, but still aborts in the EE transient above 15 rad/s.
No controller tuning or production C++ changes were made in this follow-up.
All follow-up launch processes were stopped; nothing was committed or pushed.

## Publication

The user confirmed that the MuJoCo plant should match the plant used to collect the identification data, not the fitted controller estimates.
The XML-only plant update was published separately as `c6dea04` on `jazzy`.
The user then authorized publishing the remaining URDF/drivetrain updates, validation scripts, plot and documentation on `jazzy`.
Raw recordings and replay images remain in the ignored `demo_videos/` directory.
The FD EE instability and shutdown heap issue remain open; publication does not imply those issues are resolved.
