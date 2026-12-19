#!/usr/bin/env python3
"""Record end-to-end UR5 target tracking without environmental collision objects.

Run in a sourced ROS workspace; --baseline-revision optionally uses an earlier
MPC model/config against the same current MuJoCo plant. Generated fixtures and
recordings go next to --prefix and never replace the production scene/config.
"""
import argparse
from collections import deque
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin
import rclpy
import yaml
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from mujoco_ros2_control.msg import MujocoExternalWrench
from ocs2_msgs.msg import DynamicsMpcTargets, MpcObservation, MpcFlattenedController


def sine_response(times, actual, reference, frequency):
    basis = np.column_stack([np.ones(len(times)), np.sin(2 * np.pi * frequency * times),
                             np.cos(2 * np.pi * frequency * times)])
    measured = np.linalg.lstsq(basis, actual, rcond=None)[0]
    desired = np.linalg.lstsq(basis, reference, rcond=None)[0]
    amplitude = np.hypot(desired[1], desired[2])
    valid = amplitude > 1e-8
    gain = np.full_like(amplitude, np.nan)
    phase = np.full_like(amplitude, np.nan)
    np.divide(np.hypot(measured[1], measured[2]), amplitude, out=gain, where=valid)
    ratio = np.zeros_like(amplitude, dtype=complex)
    np.divide(measured[1] + 1j * measured[2], desired[1] + 1j * desired[2], out=ratio, where=valid)
    phase[valid] = np.angle(ratio[valid])
    return dict(gain=gain.tolist(), phase_lag_deg=np.rad2deg(-phase).tolist(),
                lag_s=(-phase / (2 * np.pi * frequency)).tolist())


def stop(process):
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=20)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def free_space_fixtures(root, prefix, args):
    def source(relative, override):
        if override:
            return Path(override).read_text()
        if args.baseline_revision:
            return subprocess.check_output(
                ['git', 'show', f'{args.baseline_revision}:{relative}'], cwd=root, text=True)
        return (root / relative).read_text()

    urdf = ET.fromstring(source('description/ur5/urdf/ur5.urdf', args.urdf))
    for element in list(urdf):
        if element.tag == 'link' and element.get('name') in ('wall', 'box'):
            urdf.remove(element)
        elif element.tag == 'joint' and element.find('child').get('link') in ('wall', 'box'):
            urdf.remove(element)
    urdf_path = Path(str(prefix) + '_model.urdf')
    ET.ElementTree(urdf).write(urdf_path, encoding='unicode')

    config = yaml.safe_load(source('config/ur5/ros2_controllers.yaml', args.controllers_file))
    for section in config.values():
        task = section.get('ros__parameters', {}).get('ocs2', {}).get('task')
        if task is not None:
            task.setdefault('selfCollision', {})['activate'] = False
            task.setdefault('dynamicObstacles', {})['activate'] = False
            task.setdefault('visualization', {}).setdefault('collision', {})['activate'] = False
            if args.reuse_libraries:
                task.setdefault('model_settings', {})['recompileLibraries'] = False
    config_path = Path(str(prefix) + '_controllers.yaml')
    config_path.write_text(yaml.safe_dump(config, sort_keys=False))

    scene = ET.parse(root / 'description/ur5/mujoco/scene.xml')
    for include in scene.getroot().findall('include'):
        include.set('file', str((root / 'description/ur5/mujoco' / include.get('file')).resolve()))
    world = scene.getroot().find('worldbody')
    for geom in list(world.findall('geom')):
        if geom.get('name') in ('wall', 'box'):
            world.remove(geom)
        elif geom.get('name') == 'floor':
            geom.set('contype', '0')
            geom.set('conaffinity', '0')
    scene_path = Path(str(prefix) + '_scene.xml')
    scene.write(scene_path, encoding='unicode')
    return urdf_path, config_path, scene_path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--prefix', required=True)
    parser.add_argument('--controller', default='inverse_dynamics_mpc_controller')
    parser.add_argument('--controllers-file')
    parser.add_argument('--urdf')
    parser.add_argument('--baseline-revision')
    parser.add_argument('--frequency', type=float, default=0.2)
    parser.add_argument('--duration', type=float, default=15.0)
    parser.add_argument('--motions', nargs='+', choices=['joint', 'ee'], default=['joint', 'ee'])
    parser.add_argument('--joint-amplitude', type=float)
    parser.add_argument('--ee-amplitude-scale', type=float, default=1.0)
    parser.add_argument('--keep-obstacles', action='store_true')
    parser.add_argument('--reuse-libraries', action='store_true', help='Reuse an already generated, matching MPC model')
    parser.add_argument('--push-force', type=float, default=0.0, help='World-x force [N] at tool0 during the EE phase')
    parser.add_argument('--push-delay', type=float, default=2.0)
    parser.add_argument('--push-duration', type=float, default=2.0)
    args = parser.parse_args()
    if args.frequency <= 0 or args.duration <= 0:
        parser.error('frequency and duration must be positive')
    if args.push_force and ('ee' not in args.motions or args.push_delay < 0 or args.push_duration <= 0
                            or args.duration < args.push_delay + args.push_duration + 1):
        parser.error('push tests require EE motion, a positive push duration and at least 1 s after release')
    root = Path(__file__).resolve().parents[2]
    prefix = Path(args.prefix).resolve()
    prefix.parent.mkdir(parents=True, exist_ok=True)
    if args.keep_obstacles:
        urdf_path = Path(args.urdf or root / 'description/ur5/urdf/ur5.urdf')
        config_path = Path(args.controllers_file or root / 'config/ur5/ros2_controllers.yaml')
        scene_path = root / 'description/ur5/mujoco/scene.xml'
    else:
        urdf_path, config_path, scene_path = free_space_fixtures(root, prefix, args)
    model = pin.buildModelFromUrdf(str(urdf_path))
    data = model.createData()
    frame = model.getFrameId('ur_arm_tool0')
    names = [model.names[i] for i in range(1, model.njoints)]
    rclpy.init()
    node = rclpy.create_node('codex_ur5_identified_smoke')
    latest = {'state': None, 'observation': None}
    targets = deque(maxlen=1000)
    rows = []
    policies = []
    phase = 'settle'
    last_sample = -1.0
    policy_trajectories = deque(maxlen=10)
    push_start = None
    push_end = None
    applied_force = 0.0
    wrench_publisher = node.create_publisher(MujocoExternalWrench,
        '/mujoco_ros2_control/external_wrench', qos_profile_sensor_data)

    def publish_force(force):
        msg = MujocoExternalWrench()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'global'
        msg.body_name = 'ur_arm_tool0'
        msg.wrench_frame = 'global'
        msg.wrench.force.x = float(force)
        wrench_publisher.publish(msg)

    def target_cb(msg):
        targets.append(msg)

    def observation_cb(msg):
        latest['observation'] = msg.time

    def policy_cb(msg):
        inputs = np.asarray([u.value for u in msg.input_trajectory])
        states = np.asarray([x.value for x in msg.state_trajectory])
        if not len(inputs):
            return
        policy_trajectories.append((np.asarray(msg.time_trajectory), states))
        policies.append(dict(t=msg.init_observation.time, phase=phase,
                             controller_type=int(msg.controller_type),
                             equality_sse=float(msg.performance_indices.equality_constraints_sse),
                             dynamics_sse=float(msg.performance_indices.dynamics_violation_sse),
                             input_initial=inputs[0].tolist(),
                             velocity_peak=np.max(np.abs(states[:, 6:12]), axis=0).tolist(),
                             input_peak=np.max(np.abs(inputs), axis=0).tolist()))

    def state_cb(msg):
        nonlocal last_sample
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        index = [msg.name.index(name) for name in names]
        q = np.asarray(msg.position)[index]
        v = np.asarray(msg.velocity)[index]
        tau = np.asarray(msg.effort)[index] if len(msg.effort) else np.full(6, np.nan)
        latest['state'] = (stamp, q, v, tau)
        if stamp - last_sample < 0.009:
            return
        last_sample = stamp
        pin.framesForwardKinematics(model, data, q)
        pose = data.oMf[frame]
        # Compare against a command already timestamped at this measurement,
        # never a later command whose callback happened to arrive first.
        target = next((msg for msg in reversed(targets)
                       if msg.time_trajectory and msg.time_trajectory[0] <= stamp + 1e-9), None)
        qref = np.full(6, np.nan)
        pref = np.full(3, np.nan)
        rerr = float('nan')
        quatref = np.full(4, np.nan)
        target_stamp = float('nan')
        if target and target.state_trajectory:
            value = np.asarray(target.state_trajectory[0].value)
            target_stamp = target.time_trajectory[0]
            if target.command_type == 'joint_position':
                qref = value
            elif target.command_type == 'ee_motion_pose':
                pref = value[:3]
                quatref = value[3:7]
                desired = pin.Quaternion(*[float(value[i]) for i in (6, 3, 4, 5)]).matrix()
                rerr = np.linalg.norm(pin.log3(desired.T @ pose.rotation))
        policy_state = np.full(12, np.nan)
        trajectory = next(((ts, xs) for ts, xs in reversed(policy_trajectories)
                           if len(ts) and ts[0] <= stamp <= ts[-1]), None)
        if trajectory is not None:
            ts, xs = trajectory
            policy_state = np.array([np.interp(stamp, ts, xs[:, j]) for j in range(12)])
        rows.append(dict(t=stamp, phase=phase, q=q.tolist(), v=v.tolist(), tau=tau.tolist(),
                         qpolicy=policy_state[:6].tolist(), vpolicy=policy_state[6:].tolist(),
                         applied_force_x=applied_force,
                         qref=qref.tolist(), p=pose.translation.tolist(), pref=pref.tolist(),
                         quat=pin.Quaternion(pose.rotation).coeffs().tolist(),
                         quatref=quatref.tolist(), rerr=float(rerr), target_stamp=target_stamp))

    node.create_subscription(JointState, '/joint_states', state_cb, qos_profile_sensor_data)
    node.create_subscription(DynamicsMpcTargets, '/mpc_targets', target_cb, qos_profile_sensor_data)
    node.create_subscription(MpcObservation, '/mpc_observation', observation_cb, qos_profile_sensor_data)
    node.create_subscription(MpcFlattenedController, '/mpc_policy', policy_cb, qos_profile_sensor_data)
    launch_log = open(str(prefix) + '_launch.log', 'w')
    command_log = open(str(prefix) + '_targets.log', 'w')
    launch_cmd = ['ros2', 'launch', 'dynamics_mpc_controller', 'ur5.launch.py',
                  'rviz:=false', 'mujoco_headless:=true', 'mpcFreq:=100',
                  f'libFolder:={Path.home() / "ocs2_ros2_ws/auto_generated/codex_ur5_free_space"}',
                  f'mpcControllerName:={args.controller}',
                  f'controllersFile:={config_path}', f'urdfFile:={urdf_path}',
                  f'mujocoModelFile:={scene_path}']
    launch = subprocess.Popen(launch_cmd, start_new_session=True, stdout=launch_log, stderr=subprocess.STDOUT)
    publisher = None
    summary = dict(controller=args.controller, frequency_hz=args.frequency,
                   measured_duration_s=args.duration, excluded_transient_s=3.0,
                   baseline_revision=args.baseline_revision, free_space=not args.keep_obstacles,
                   scene=str(scene_path), config=str(config_path), urdf=str(urdf_path),
                   joint_names=names, measurement_topic='/joint_states',
                   command_topic='/mpc_targets', ee_frame='ur_arm_tool0')
    try:
        deadline = time.monotonic() + 480
        while latest['observation'] is None or latest['state'] is None:
            rclpy.spin_once(node, timeout_sec=0.1)
            if launch.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError('MPC did not start; see launch log')

        def spin_for(duration):
            nonlocal applied_force
            end = latest['state'][0] + duration
            deadline = time.monotonic() + max(60, duration * 8)
            while latest['state'][0] < end:
                rclpy.spin_once(node, timeout_sec=0.05)
                if push_start is not None:
                    applied_force = args.push_force if push_start <= latest['state'][0] < push_end else 0.0
                    publish_force(applied_force)
                if launch.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError('Simulation stopped or timed out')
                if not all(np.isfinite(value).all() for value in latest['state'][1:]) or np.max(np.abs(latest['state'][2])) > 8:
                    raise RuntimeError('Nonfinite state or excessive joint speed')

        spin_for(3)
        for label, script, parameters in [
            ('joint', 'joint_tracking_target.py', ['position_amplitude:=[0.25, 0.25, 0.25, 0.2, 0.2, 0.2]']),
            ('ee', 'ee_motion_tracking_target.py', ['translation_amplitude:=[0.05, 0.05, 0.03]',
                                                    'orientation_rpy_amplitude:=[0.1, 0.1, 0.0]']),
        ]:
            if label not in args.motions:
                continue
            if label == 'joint' and args.joint_amplitude is not None:
                parameters = [f'position_amplitude:={[args.joint_amplitude] * 6}']
            if label == 'ee' and args.ee_amplitude_scale != 1.0:
                parameters = [f'translation_amplitude:={(np.array([0.05, 0.05, 0.03]) * args.ee_amplitude_scale).tolist()}',
                              f'orientation_rpy_amplitude:={(np.array([0.1, 0.1, 0.0]) * args.ee_amplitude_scale).tolist()}']
            phase = label + '_transient'
            cmd = ['python3', str(root / 'example/command/mpc_targets' / script), '--ros-args',
                   '-p', 'use_sim_time:=true', '-p', f'sine_frequency:={args.frequency}']
            for parameter in parameters:
                cmd += ['-p', parameter]
            publisher = subprocess.Popen(cmd, start_new_session=True, stdout=command_log, stderr=subprocess.STDOUT)
            spin_for(3)
            phase = label
            if label == 'ee' and args.push_force:
                push_start = latest['state'][0] + args.push_delay
                push_end = push_start + args.push_duration
                summary['push'] = dict(force_world_x_n=args.push_force, start_s=push_start, end_s=push_end)
            spin_for(args.duration)
            publish_force(0.0)
            if publisher.poll() is not None:
                raise RuntimeError(f'{label} publisher exited')
            stop(publisher)
            publisher = None
            subset = [row for row in rows if row['phase'] == label]
            q = np.asarray([row['q'] for row in subset])
            v = np.asarray([row['v'] for row in subset])
            tau = np.asarray([row['tau'] for row in subset])
            result = dict(samples=len(subset), peak_torque_nm=np.max(np.abs(tau), axis=0).tolist(),
                          peak_velocity_rad_s=np.max(np.abs(v), axis=0).tolist(),
                          max_command_age_s=max(row['t'] - row['target_stamp'] for row in subset))
            times = np.asarray([row['t'] for row in subset])
            dt = np.diff(times)[:, None]
            slew = np.diff(tau, axis=0) / dt
            result['torque_slew_rms_nm_s'] = np.sqrt(np.mean(slew ** 2, axis=0)).tolist()
            result['torque_slew_p99_nm_s'] = np.percentile(np.abs(slew), 99, axis=0).tolist()
            result['acceleration_rms_rad_s2'] = np.sqrt(np.mean((np.diff(v, axis=0) / dt) ** 2, axis=0)).tolist()
            basis = np.column_stack([np.ones(len(times)), np.sin(2 * np.pi * args.frequency * times),
                                     np.cos(2 * np.pi * args.frequency * times)])
            result['velocity_sine_fit_residual_rms_rad_s'] = np.sqrt(np.mean(
                (v - basis @ np.linalg.lstsq(basis, v, rcond=None)[0]) ** 2, axis=0)).tolist()
            policy_error = q - np.asarray([row['qpolicy'] for row in subset])
            valid = np.isfinite(policy_error).all(axis=1)
            if valid.any():
                result['policy_position_rmse_rad'] = np.sqrt(np.mean(policy_error[valid] ** 2, axis=0)).tolist()
                result['policy_position_peak_rad'] = np.max(np.abs(policy_error[valid]), axis=0).tolist()
            complete = [row for row in rows if row['phase'] in (label, label + '_transient')]
            result['including_transient_peak_torque_nm'] = np.max(np.abs([r['tau'] for r in complete]), axis=0).tolist()
            result['including_transient_peak_velocity_rad_s'] = np.max(np.abs([r['v'] for r in complete]), axis=0).tolist()
            if label == 'joint':
                error = q - np.asarray([row['qref'] for row in subset])
                result.update(rmse_rad=np.sqrt(np.mean(error ** 2, axis=0)).tolist(),
                              max_error_rad=float(np.max(np.abs(error))))
                result['frequency_response'] = sine_response(times, q, np.asarray([row['qref'] for row in subset]), args.frequency)
                result['pass'] = bool(np.isfinite(error).all() and np.max(np.sqrt(np.mean(error**2, axis=0))) < 0.1)
            else:
                error = np.asarray([row['p'] for row in subset]) - np.asarray([row['pref'] for row in subset])
                angle = np.asarray([row['rerr'] for row in subset])
                result.update(position_rmse_m=float(np.sqrt(np.mean(np.sum(error ** 2, axis=1)))),
                              position_max_m=float(np.max(np.linalg.norm(error, axis=1))),
                              orientation_rmse_rad=float(np.sqrt(np.mean(angle ** 2))))
                result['frequency_response'] = sine_response(times, np.asarray([row['p'] for row in subset]),
                                                             np.asarray([row['pref'] for row in subset]), args.frequency)
                result['pass'] = bool(np.isfinite(error).all() and result['position_rmse_m'] < 0.05
                                      and result['orientation_rmse_rad'] < 0.15)
                if args.push_force:
                    distance = np.linalg.norm(error, axis=1)
                    result['push_peak_error_m'] = float(np.max(distance[times >= push_start]))
                    result['push_final_error_m'] = float(np.mean(distance[times >= times[-1] - 1]))
                    outside = times[(times >= push_end) & (distance > 0.005)]
                    result['recovery_to_5mm_s'] = float(outside[-1] - push_end) if len(outside) else 0.0
                    result['recovered_to_5mm'] = bool(result['push_final_error_m'] < 0.005)
                    result['pass'] = result['pass'] and result['recovered_to_5mm']
            summary[label] = result
            print(label, json.dumps(result), flush=True)
        summary['pass'] = all(summary[label]['pass'] for label in args.motions)
    except Exception as exc:
        summary['error'] = str(exc)
        summary['pass'] = False
        raise
    finally:
        if rclpy.ok():
            publish_force(0.0)
        stop(publisher)
        stop(launch)
        launch_log.close()
        command_log.close()
        log_text = Path(str(prefix) + '_launch.log').read_text()
        rates = [float(v) for v in re.findall(r'actual=([\d.]+) Hz', log_text)]
        advances = [float(v) for v in re.findall(r'average advance=([\d.]+) ms', log_text)]
        summary['mpc_rate_mean_hz'] = float(np.mean(rates)) if rates else None
        summary['mpc_advance_mean_ms'] = float(np.mean(advances)) if advances else None
        summary['controller_types'] = sorted({p['controller_type'] for p in policies})
        summary['runtime_mpc_loop_failed'] = 'MPC loop failed:' in log_text
        summary['shutdown_heap_error'] = 'malloc_consolidate' in log_text
        summary['simulator_error_exit_codes'] = [int(code) for code in re.findall(
            r'\[ERROR\] \[mujoco_ros2_control-\d+\]: process has died.*?exit code (-?\d+)', log_text)]
        steady_policies = [p for p in policies if p['phase'] in args.motions]
        if steady_policies:
            summary['equality_sse_max'] = max(p['equality_sse'] for p in steady_policies)
        if policies:
            torque_offset = 6 if args.controller == 'inverse_dynamics_mpc_controller' else 0
            if torque_offset:
                summary['all_phases_peak_planned_acceleration_rad_s2'] = np.max(
                    [p['input_peak'][:6] for p in policies], axis=0).tolist()
            summary['all_phases_peak_planned_torque_nm'] = np.max(
                [p['input_peak'][torque_offset:torque_offset + 6] for p in policies], axis=0).tolist()
            summary['all_phases_peak_planned_velocity_rad_s'] = np.max(
                [p['velocity_peak'] for p in policies], axis=0).tolist()
        if rows:
            summary['all_phases_peak_measured_velocity_rad_s'] = np.max(
                np.abs([r['v'] for r in rows]), axis=0).tolist()
            summary['all_phases_peak_measured_torque_nm'] = np.max(
                np.abs([r['tau'] for r in rows]), axis=0).tolist()
        Path(str(prefix) + '_policies.json').write_text(json.dumps(policies))
        Path(str(prefix) + '_samples.json').write_text(json.dumps(rows))
        Path(str(prefix) + '_summary.json').write_text(json.dumps(summary, indent=2) + '\n')
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if summary.get('pass') else 1


if __name__ == '__main__':
    raise SystemExit(main())
