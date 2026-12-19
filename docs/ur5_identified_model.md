# UR5 Identified Model

The model-transfer measurements below precede the subsequent [PD-only tracking retune](./ur5_pd_tracking.md), which documents the current ID gains, costs and SQP limit handling.

## Parameter Sources

The single-UR5 example uses the `dynamics_identification` session `robots/ur5/ur5_arm/runs/full_20261217/`.
The identification repository and its archived results are unchanged.

| File here | Source in that session | Purpose |
| --- | --- | --- |
| `description/ur5/urdf/ur5.urdf` | `final/identified.urdf` | Six fitted moving-link masses, COM positions and full inertia tensors |
| `config/ur5/ros2_controllers.yaml` | `final/drivetrain.yaml` | Per-joint armature, Coulomb friction and viscous friction for ID and FD MPC |
| `description/ur5/mujoco/components/ur5_body.xml` | `model_error_report.json`, after-values | The actual synthetic plant used during identification |

The fitted URDF inertias are about each link's COM, expressed in that link's axes; the inertial `rpy` is zero.
The MuJoCo plant retains its original principal-inertia frame rotations.
The model transfer itself preserved joint transforms, visual/collision geometry, limits, control gains, costs and solver settings.
The shared MuJoCo defaults and dual-UR5 example are unchanged.

The MuJoCo plant uses armature `0.022`, damping `0.18` and friction loss `0.055` on each joint.
The fitted parameters differ by joint and must be used together with the fitted link inertias, not interpreted as individually measured ground truth.
Stage-3 static-breakaway measurements are not added as a torque at rest.
ID MPC retains the fitted Coulomb smoothing speed `0.01 rad/s`; FD MPC retains its existing `0.05 rad/s` numerical smoothing.
MuJoCo's static friction law is not identical to the MPC's smoothed sliding-friction law.

This plant already contains the identification session's 10% perturbation.
Do not apply `model_error_10pct.yaml` to it again.
The identification example's older scene includes this repository's scene; reproducing its original perturbation workflow requires restoring a nominal plant first.

`recompileLibraries: true` is retained so the next launch regenerates the model-dependent CppAD libraries.
Link-inertia and armature changes require regeneration, not just a YAML reload.

## Validation

Measured on December 19, 2026, in the `ros_jazzy` container after a clean Release build.
The figure and table below are end-to-end free-space tests: published `/mpc_targets` commands, MPC, effort control, MuJoCo dynamics, and measured `/joint_states`.
They do not use optimized states as measurements.
Tests used the `31ce6b6` configuration, a 100 Hz MPC request and unchanged controller gains and non-collision costs at that checkpoint.
Test-only fixtures remove the wall and box from both the URDF and MuJoCo scene, disable MPC collision costs and their hard-stop checks, and make the floor visual-only.
No moving-obstacle publisher was running.
The production scene and controller YAML are unchanged by the free-space fixtures.
Each motion's first 3 seconds were excluded from the tracking statistics.
Each 0.2 Hz motion was measured for 15 simulation seconds; each gentle 0.05 Hz motion for 20 seconds.
EE poses were calculated from measured joint positions using forward kinematics, with position in world axes and orientation error measured by the rotation-log norm.
Commands and measurements are paired using simulation timestamps; future commands are excluded and no phase shift is fitted.
The EE panels plot commanded versus measured x/y/z and the orientation-error angle, whose ideal value is zero.
Independent MuJoCo configuration replay agreed with the FK measurements within `1.4e-10 m` and `2.1e-10` in rotation-matrix entries.
No contacts were detected in the replay of all recorded steady-motion configurations in either 0.2 Hz comparison run or the gentle fitted run.

| ID-MPC check | Previous nominal MPC, same ID plant | Identified MPC, same ID plant |
| --- | --- | --- |
| Joint motion, 0.2 Hz, joint 3 RMSE | 0.205 rad | 0.091 rad |
| Joint motion, 0.2 Hz, joint 4 RMSE | 0.142 rad | 0.074 rad |
| Joint motion, 0.2 Hz, worst joint RMSE | 0.205 rad | 0.091 rad |
| EE motion, 0.2 Hz, position-norm RMSE | 23.3 mm | 17.9 mm |
| EE motion, 0.2 Hz, orientation RMSE | 4.35 deg | 2.12 deg |
| Actual MPC frequency, whole run | 97.9 Hz | 97.8 Hz |
| Average solver advance, whole run | 2.09 ms | 2.03 ms |
| Gentle joint motion, 0.05 Hz, worst joint RMSE | Not repeated | 0.022 rad |
| Gentle EE motion, 0.05 Hz, position-norm RMSE | Not repeated | 4.6 mm |
| Gentle EE motion, 0.05 Hz, orientation RMSE | Not repeated | 0.64 deg |

The identified ID-MPC motions remained bounded, with no MPC-loop failure during the measurements.
The fitted controller passes the exploratory 0.10 rad per-joint RMSE gate in free space, although the 0.2 Hz joint-position commands still have visible lag.
The earlier obstacle-enabled test had a worst-joint RMSE of 0.130 rad; it must not be confused with this free-space measurement.
Peak measured torque in the identified 0.2 Hz steady-motion windows was 31.3 Nm, on shoulder lift; all six joints stayed below their effort limits in those windows.
This is a model-transfer validation, not a tracking-gain retune or a hardware validation.

![Joint and EE tracking on the same plant](./assets/ur5_identified_tracking.png)

The transfer audit matched all six fitted inertial blocks and both controllers' drivetrain arrays to their source files.
RNEA outputs matched the exported fitted URDF exactly over 100 sampled states.
The minimum joint mass-matrix eigenvalue over those states was `0.02199`, with fitted armature included.
Some exported wrist principal moments and triangle-inequality residuals are approximately `1e-10 kg m^2` because the fitted tensors lie near the semidefinite boundary; the source values were preserved.

### Remaining Limits

The optional FD-MPC gentle joint-motion check completed, but switching to EE control produced joint speed above the test's 15 rad/s abort threshold.
A fresh FD-MPC EE-only test failed that threshold as well, with either the nominal or fitted MPC model on the same ID plant.
Repeating the fitted FD joint-to-EE test in free space improved gentle joint RMSE to a worst-joint `0.00314 rad`, but the EE transition still exceeded the same speed threshold.
Removing the environmental obstacles therefore did not resolve that FD transition failure.
The current FD-MPC EE behavior is therefore not validated by this change.
The default ID-MPC path is the validated path.

Shutdown after SIGINT reported `malloc_consolidate(): unaligned fastbin chunk detected` in both nominal and identified ID-MPC runs, after controller deactivation.
This shutdown issue remains unresolved and was not counted as a successful clean exit.
No production C++ changes were made in this parameter update.

## Repeat Free-Space Measurements

In a sourced workspace, from this repository's root, run the tests sequentially:

```bash
export ROS_DOMAIN_ID=46
export OMP_WAIT_POLICY=PASSIVE
python3 tests/model_validation/ur5_tracking.py \
  --prefix "$PWD/demo_videos/ur5_identified_free_space/id_fixed"
python3 tests/model_validation/ur5_tracking.py \
  --prefix "$PWD/demo_videos/ur5_identified_free_space/nominal" \
  --baseline-revision 8bab8078fc701597b887e1c249b5e637ffad9f8e
python3 tests/model_validation/ur5_tracking.py \
  --prefix "$PWD/demo_videos/ur5_identified_free_space/id_gentle" \
  --frequency 0.05 --duration 20
```

Each command launches and stops its own MuJoCo/MPC process and writes generated fixtures, raw samples, launch logs and summary metrics beside its prefix.
The nominal baseline returns a nonzero status because it misses the joint RMSE gate; its recordings are still written.
The tracking gates do not certify clean shutdown; the shutdown issue described above remains open.

Regenerate the canonical figure:

```bash
python3 docs/assets/plot_ur5_identified.py demo_videos/ur5_identified_free_space
```

In a Python environment with MuJoCo, NumPy, PyYAML and Pillow, independently check the recorded FK and render sample states:

```bash
python3 tests/model_validation/check_ur5_replay.py \
  demo_videos/ur5_identified_free_space/id_fixed --render
```

The original obstacle-enabled recordings and plot are preserved in `demo_videos/ur5_identified_validation/`.
The new free-space records, fixtures and replay screenshot are in `demo_videos/ur5_identified_free_space/`.
Replay only visualizes the measured configurations; it is not another closed-loop simulation.

## Manual Default-Scene Motions

The following commands use the unchanged default scene, including its wall and box, not the free-space fixtures above.
Launch the ID controller in a sourced workspace:

```bash
ros2 launch dynamics_mpc_controller ur5.launch.py \
  mpcControllerName:=inverse_dynamics_mpc_controller \
  mujoco_headless:=false rviz:=true mpcFreq:=100
```

In another sourced terminal at this repository's root, choose one target publisher at a time:

```bash
ARM_SRC="$PWD"
python3 "$ARM_SRC/example/command/mpc_targets/joint_tracking_target.py" --ros-args \
  -p use_sim_time:=true -p sine_frequency:=0.05 \
  -p 'position_amplitude:=[0.25, 0.25, 0.25, 0.2, 0.2, 0.2]'
```

Stop that publisher before starting the EE target:

```bash
python3 "$ARM_SRC/example/command/mpc_targets/ee_motion_tracking_target.py" --ros-args \
  -p use_sim_time:=true -p sine_frequency:=0.05 \
  -p 'translation_amplitude:=[0.05, 0.05, 0.03]' \
  -p 'orientation_rpy_amplitude:=[0.1, 0.1, 0.0]'
```
