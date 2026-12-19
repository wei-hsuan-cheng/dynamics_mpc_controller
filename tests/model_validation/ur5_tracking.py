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
from ocs2_msgs.msg import DynamicsMpcTargets, MpcObservation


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
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    prefix = Path(args.prefix).resolve()
    prefix.parent.mkdir(parents=True, exist_ok=True)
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
    phase = 'settle'
    last_sample = -1.0

    def target_cb(msg):
        targets.append(msg)

    def observation_cb(msg):
        latest['observation'] = msg.time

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
        rows.append(dict(t=stamp, phase=phase, q=q.tolist(), v=v.tolist(), tau=tau.tolist(),
                         qref=qref.tolist(), p=pose.translation.tolist(), pref=pref.tolist(),
                         quat=pin.Quaternion(pose.rotation).coeffs().tolist(),
                         quatref=quatref.tolist(), rerr=float(rerr), target_stamp=target_stamp))

    node.create_subscription(JointState, '/joint_states', state_cb, qos_profile_sensor_data)
    node.create_subscription(DynamicsMpcTargets, '/mpc_targets', target_cb, qos_profile_sensor_data)
    node.create_subscription(MpcObservation, '/mpc_observation', observation_cb, qos_profile_sensor_data)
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
                   baseline_revision=args.baseline_revision, free_space=True,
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
            end = latest['state'][0] + duration
            deadline = time.monotonic() + max(60, duration * 8)
            while latest['state'][0] < end:
                rclpy.spin_once(node, timeout_sec=0.05)
                if launch.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError('Simulation stopped or timed out')
                if not np.isfinite(latest['state'][1]).all() or np.max(np.abs(latest['state'][2])) > 15:
                    raise RuntimeError('Nonfinite state or excessive joint speed')

        spin_for(3)
        for label, script, parameters in [
            ('joint', 'joint_tracking_target.py', ['position_amplitude:=[0.25, 0.25, 0.25, 0.2, 0.2, 0.2]']),
            ('ee', 'ee_motion_tracking_target.py', ['translation_amplitude:=[0.05, 0.05, 0.03]',
                                                    'orientation_rpy_amplitude:=[0.1, 0.1, 0.0]']),
        ]:
            if label not in args.motions:
                continue
            phase = label + '_transient'
            cmd = ['python3', str(root / 'example/command/mpc_targets' / script), '--ros-args',
                   '-p', 'use_sim_time:=true', '-p', f'sine_frequency:={args.frequency}']
            for parameter in parameters:
                cmd += ['-p', parameter]
            publisher = subprocess.Popen(cmd, start_new_session=True, stdout=command_log, stderr=subprocess.STDOUT)
            spin_for(3)
            phase = label
            spin_for(args.duration)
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
            if label == 'joint':
                error = q - np.asarray([row['qref'] for row in subset])
                result.update(rmse_rad=np.sqrt(np.mean(error ** 2, axis=0)).tolist(),
                              max_error_rad=float(np.max(np.abs(error))))
                result['pass'] = bool(np.isfinite(error).all() and np.max(np.sqrt(np.mean(error**2, axis=0))) < 0.1)
            else:
                error = np.asarray([row['p'] for row in subset]) - np.asarray([row['pref'] for row in subset])
                angle = np.asarray([row['rerr'] for row in subset])
                result.update(position_rmse_m=float(np.sqrt(np.mean(np.sum(error ** 2, axis=1)))),
                              position_max_m=float(np.max(np.linalg.norm(error, axis=1))),
                              orientation_rmse_rad=float(np.sqrt(np.mean(angle ** 2))))
                result['pass'] = bool(np.isfinite(error).all() and result['position_rmse_m'] < 0.05
                                      and result['orientation_rmse_rad'] < 0.15)
            summary[label] = result
            print(label, json.dumps(result), flush=True)
        summary['pass'] = all(summary[label]['pass'] for label in args.motions)
    finally:
        stop(publisher)
        stop(launch)
        launch_log.close()
        command_log.close()
        Path(str(prefix) + '_samples.json').write_text(json.dumps(rows))
        Path(str(prefix) + '_summary.json').write_text(json.dumps(summary, indent=2) + '\n')
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if summary.get('pass') else 1


if __name__ == '__main__':
    raise SystemExit(main())
