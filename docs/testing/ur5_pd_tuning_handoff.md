# UR5 PD-Only Tracking Tuning

Status: completed replacement validation; see the final section for accepted settings and results.
Earlier provisional `selected`/loose-filter settings below were rejected and are not the final configuration.

December 19-20, 2026.
The user requested two stages: disable MPC feedback-policy gains and tune joint PD, then improve MPC joint/EE tracking bandwidth and smoothness.
Only `dynamics_mpc_controller` is to be committed and pushed; any TurboMPC changes must stay local.

## Frozen Comparison

The starting controller/model is commit `31ce6b6` on `jazzy`.
All candidate configurations are generated from that snapshot, against the unchanged ID-session MuJoCo plant.
Free-space fixtures remove environmental obstacles without replacing the production scene.
Container: `ros_jazzy`, workspace `/root/ocs2_ros2_ws`, domain 46, one closed-loop trial at a time.
Raw data and candidate YAML files: ignored `demo_videos/ur5_pd_tuning/`.
The temporary study runner is `/tmp/codex_ur5_pd_study.py` on the Mac, VM and in the container.

## Implementation Observations

The initial YAML enables both SQP feedback policy and additional joint PD.
The existing controller only logs a warning about that combination; it does not force feedback policy off.
`/mpc_policy.controller_type` distinguishes actual linear feedback (2) from feedforward (1).
PD adds `Kp(q_policy-q_measured)+Kd(v_policy-v_measured)` to the planned torque, followed by the existing clamp.
It tracks the policy, not the upstream motion target directly.
The example publishers override YAML tracking weights through each target message.
Those message weights are frozen during the comparisons; lowering the input regularization remains effective.

The test logger now records policy type/equality residuals, measured sine gain and phase lag, torque slew and transient peaks.
Raw tracking RMSE is not phase-aligned; estimated phase lag is a separate diagnostic.
The existing shutdown heap diagnostic remains a separately reported issue, not a tracking success.

## First Sweep

At 0.5 Hz, baseline linear feedback and feedforward with unchanged PD both give about 0.206 rad worst-joint RMSE and 44.8 mm EE position RMSE.
Their actual MPC rates are 97.85 and 97.86 Hz respectively.
Three higher-PD candidates do not remove the approximately 0.44 s joint target lag.
This is not primarily low-level policy tracking error: PD tracks the policy, while the large acceleration regularization makes that policy lag the target.
A 5 N world-x tool push for 2 s at a fixed EE target recovers to within 5 mm with unchanged PD, with 19.6 mm peak position error and about 0.41 s recovery after force removal.
The first higher-gain candidate with lower wrist damping performs worse on the push (21.3 mm, 0.46 s), so it is not a justified gain replacement.
Next compare moderate shoulder gains while retaining wrist damping, then reduce acceleration/torque regularization with target-message weights held fixed.
The test now records a simulation-time force command and interpolated published-policy position alongside measured position; this sampled policy diagnostic is not the exact low-level 1 kHz policy sample.

## Bandwidth Versus Transients

The moderate PD candidate uses Kp `[75,100,60,25,25,16]` and Kd `[12,15,12,8,8,8]`.
Its fixed-EE push result is 18.8 mm peak, 0.93 mm final error and about 0.40 s recovery; baseline linear feedback is 20.2 mm, 0.97 mm and 0.40 s.
These small differences are not statistical proof of superiority; the useful result is comparable recovery without policy feedback gains.
Reducing acceleration R from 0.1 to 0.003 improves 0.5 Hz worst-joint RMSE from 0.206 to 0.104 rad and EE RMSE from 44.8 to 20.4 mm.
R=0.001 with torque R=1e-5 gives 0.078 rad and 16.2 mm, but the joint-to-EE switch reaches 5.83 rad/s on a wrist.
R=0.0003 with torque R=1e-6 gives 0.069 rad and 13.0 mm, but reaches 7.67 rad/s and steady equality SSE 0.566, so it is not an acceptable final candidate.
Inspection after that sweep found that neither the global SQP barrier fields nor the input-limit mu/delta were actually used by the running SQP bound path.
The OCP registers linear inequality rows, but SQP's default `enforceInequalityConstraints=false` path does not enforce them or automatically wrap them as soft costs.
Changing global delta from 5 to 0.1 alone consequently does not fix the excessive transition speed.
The initial statement that these were active soft bounds was incorrect.
A small fix in the ID interface explicitly adds OCS2 `StateInputSoftConstraint` + `RelaxedBarrierPenalty` for each enabled input/position/velocity bound when SQP is selected, using the existing SQP mu/delta settings.
The inequality rows remain available for diagnostics; DDP and FD paths are unchanged.
This changes bounds from ineffective SQP rows into real soft costs, not hard guarantees.
The wrapper uses analytic linear-box derivatives and does not require CppAD model regeneration.
The Release rebuild completed in 21 s, and the first bounded rerun (acceleration R=0.001, torque R=1e-5, mu=0.01, delta=0.01) completes both motions at 97.4 Hz.
The joint-to-EE switch peak wrist speed drops from 5.83 to approximately the configured 3.2 rad/s envelope.
Its 0.5 Hz joint/EE RMSE is 0.082 rad / 17.1 mm, so the next sweep checks lower R with these real limit costs present.

## Remaining Selection Tradeoff

Lower-R bounded candidates reduce 0.5 Hz worst-joint RMSE to 0.043--0.046 rad and EE position RMSE to about 11 mm, with approximately 97 Hz actual update rate.
However, a large joint-to-EE target switch can still exceed the intended velocity envelope (about 3.8 rad/s versus 3.2), and sampled torque slew increases.
The one-iteration filter may accept a constraint-improving step even when a soft-limit cost becomes much worse; soft bounds remain non-guaranteed.
Heavy torque smoothing (alpha=0.2) reduces shoulder torque slew but increases wrist ripple through the delayed derivative-feedback path, so it is not automatically preferable.
Two SQP iterations with alpha=0.5 do not improve steady tracking enough to justify selecting them yet.
Next compare a cost-prioritizing filter setting before accepting the final compromise; then repeat frequencies, push recovery, obstacle-enabled checks and measured-state rendering.

## Selected Configuration

The `selected` candidate keeps one SQP iteration and uses acceleration R=1e-4, torque R=1e-6, explicit limit mu/delta=0.001/0.001, g_min=g_max=1.0 and torque-filter alpha=0.5.
PD is the moderate gain set above; both ID solver feedback-policy switches are false.
The filter's cost-focused regime avoids accepting a much worse soft-limit cost solely because equality violation improves slightly.
It does not turn the limits into hard constraints or change the limit values.
The selected candidate gives 0.0515 rad worst-joint RMSE and 11.7 mm EE RMSE at 0.5 Hz, with 97.5 Hz updates, 1.89 rad/s peak measured velocity and 47.2 Nm peak effort including transitions.
The otherwise matching two-iteration candidate saturates shoulder effort at 150 Nm during a transition, predicts up to 309 Nm, and tracks EE worse, so it is rejected.
The production UR5 ID YAML now exactly matches `selected_candidate.yaml`, apart from retaining `recompileLibraries: true`.
The Release build succeeds; production-config frequency/push/default-scene regressions are running sequentially.
The first production-config 0.5 Hz run confirms 0.0514 rad / 11.66 mm, 97.7 Hz, 1.91 rad/s and 41.8 Nm sampled peaks, with feedforward controller type 1.
The expected shutdown heap diagnostic persists, but no runtime MPC-loop failure occurs in that run.
Only dynamics_mpc_controller is modified; no TurboMPC or OCS2-stack file is changed.

## Push Regression Rejects the Cost-Focused Filter

The first production-config push regression does NOT recover: 55 mm peak and 25.8 mm final EE error, with a 0.031 rad shoulder policy-versus-measured RMS mismatch.
The loose `g_min=1.0` cost-focused filter can leave the warm-start trajectory insufficiently aligned to disturbed measured state.
The earlier selected configuration is therefore rejected despite its good moving-target tracking; do not treat its sinusoidal pass as sufficient acceptance.
Next restore the original g_min=1e-6 constraint-recovery behavior, keep the actual SQP limit soft costs, and use a lower planned velocity envelope (2 rad/s) to reserve transient margin below the URDF velocities.
The production YAML is still the rejected candidate until the replacement passes both motion and push regressions.

## Recovery-Preserving Replacement

Restoring g_min=1e-6, applying mu/delta=0.01/0.01, and reserving planned velocity margin at +/-2 rad/s restores push recovery.
With the same PD, R=1e-4/1e-6 and alpha=0.5, the 5 N / 2 s push reaches only 1.65 mm peak EE error and 0.03 mm mean final error.
It stays within the 5 mm recovery band throughout the push.
The initial fixed-EE target switch reaches 2.77 rad/s and 73.9 Nm sampled peaks, below the unchanged physical URDF velocity and effort ratings.
The production YAML now has this replacement, and its moving-target regression is next.
The rejected loose-filter final-suite evidence was preserved in `demo_videos/ur5_pd_tuning/rejected_cost_filter/` before reusing the final prefixes.

## Final Validated Checkpoint

Accepted production settings exactly match `recovery_candidate.yaml`, except production retains model regeneration on launch.
Feedback flags are false; Kp `[75,100,60,25,25,16]`, Kd `[12,15,12,8,8,8]`, acceleration/torque R=1e-4/1e-6, SQP limit mu/delta=0.01/0.01, original g_min/g_max=1e-6/1.0, planned joint velocities +/-2 rad/s, torque alpha=0.5.
The original one-iteration, 20 ms grid, 1 s horizon and 100/1000 Hz MPC/MRT requests remain.
No target publisher, identification parameter, robot description or plant file changes.

| Trial | Worst-joint RMSE [rad] | EE position RMSE [mm] | Actual MPC [Hz] |
| --- | --- | --- | --- |
| Original feedback + PD, 0.5 Hz | 0.2063 | 44.77 | 97.85 |
| PD only, original costs, 0.5 Hz | 0.2063 | 44.67 | 97.43 |
| Final 0.5 Hz | 0.0630 | 13.69 | 97.67 |
| Final repeat 0.5 Hz | 0.0628 | 13.64 | 97.60 |
| Final 0.2 Hz | 0.0244 | 5.22 | 97.78 |
| Final 1 Hz, reduced amplitudes | 0.0499 | 10.69 | 97.56 |
| Final default scene, 0.2 Hz | 0.0845 | 5.29 | 97.28 |

The 1 Hz case uses 0.1 rad per joint and 40% of the EE amplitudes; other moving-target cases use the same amplitudes as the baseline.
Final +5/-5 N, 2 s tool pushes give 1.66/1.68 mm peak displacement and 0.029/0.036 mm final mean error, staying within the 5 mm band throughout.
All seven final trials pass the runtime/rate/tracking/recovery/sample-effort/sample-velocity checks in `tests/model_validation/check_ur5_tuning.py`.
All final policy messages have feedforward controller type 1; no runtime MPC-loop failure occurs.
The worst sampled effort across all final trials is 83.42 Nm and the worst sampled speed is 2.967 rad/s, below URDF effort/velocity ratings and with no observed effort clipping.
These are recorded-sample checks, not motor-rate peak guarantees.
Some optimized horizon inputs still exceed the soft acceleration bounds; full-policy feasibility is not certified.
Compared with the slower original controller, measured position tracking improves markedly but torque slew is higher; the plots show this tradeoff explicitly.

Independent MuJoCo replay checks 14,755 free-space states including transitions, with zero contacts and FK position mismatch below 1.4e-10 m.
The generated plot is `docs/assets/ur5_pd_tracking.png`, numerical evidence `docs/assets/ur5_pd_tracking.json`, screenshot `docs/assets/ur5_pd_replay.png`.
The ignored 26 s, 640x480, 30 fps video is `demo_videos/ur5_pd_tuning/final_05_replay.mp4`; it replays measured configurations, not a second closed-loop simulation.
The plot aligns only integer-period command origins, never fitted output lags.
Raw trials, frozen candidate YAML and logs remain in ignored `demo_videos/ur5_pd_tuning/`.
Temporary runners are `/tmp/codex_ur5_pd_study.py`, `/tmp/codex_ur5_final_suite.py` and `/tmp/codex_ur5_verify.py`.
Reproduction commands are in `docs/ur5_pd_tracking.md`; the baseline-revision fixture option does not switch the compiled controller binary.

The Release C++ build passes; the incremental configuration build and Python compilation/diff checks pass.
The pre-existing SIGINT teardown fault remains: six final runs report heap corruption (-6), and the repeat run reports SIGSEGV (-11), after deactivation.
Do not describe the tests as clean-exit passes.
All task-owned simulations and publishers are stopped.
Only dynamics_mpc_controller is to be committed/pushed; TurboMPC and OCS2 remain clean and unchanged.
