#!/usr/bin/env python3
"""Check recorded FK against MuJoCo geometry and render sampled measured states.

This is a configuration replay, not a second closed-loop physics simulation.
Requires MuJoCo, NumPy, PyYAML and Pillow; it does not require ROS.
"""
import argparse
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from PIL import Image, ImageDraw
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('prefix', type=Path)
    parser.add_argument('--render', action='store_true')
    parser.add_argument('--video', action='store_true', help='Save a measured-state replay MP4; requires ffmpeg')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[2]
    prefix = args.prefix
    scene = ET.parse(str(prefix) + '_scene.xml')
    scene.getroot().find('include').set('file', str(root / 'description/ur5/mujoco/ur5.xml'))
    model = mujoco.MjModel.from_xml_string(ET.tostring(scene.getroot(), encoding='unicode'))
    assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, 'wall') == -1
    assert mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, 'box') == -1
    floor = model.geom('floor')
    assert floor.contype[0] == 0 and floor.conaffinity[0] == 0
    config = yaml.safe_load(Path(str(prefix) + '_controllers.yaml').read_text())
    for section in config.values():
        task = section.get('ros__parameters', {}).get('ocs2', {}).get('task')
        if task is not None:
            assert not task['selfCollision']['activate']
            assert not task['dynamicObstacles']['activate']
    rows = json.loads(Path(str(prefix) + '_samples.json').read_text())
    data = mujoco.MjData(model)
    tool = model.body('ur_arm_tool0').id
    max_position_error = max_rotation_error = 0.0
    max_contacts = 0
    checked = 0
    for row in rows:
        if row['phase'] == 'settle':
            continue
        data.qpos[:] = row['q']
        data.qvel[:] = row['v']
        mujoco.mj_forward(model, data)
        max_position_error = max(max_position_error, float(np.linalg.norm(data.xpos[tool] - row['p'])))
        quat = np.asarray(row['quat'])[[3, 0, 1, 2]]
        matrix = np.empty(9)
        mujoco.mju_quat2Mat(matrix, quat)
        max_rotation_error = max(max_rotation_error, float(np.max(np.abs(matrix - data.xmat[tool]))))
        max_contacts = max(max_contacts, data.ncon)
        checked += 1
    assert checked > 0 and max_position_error < 1e-7 and max_rotation_error < 1e-7
    result = dict(checked_states=checked, max_fk_position_difference_m=max_position_error,
                  max_fk_rotation_matrix_difference=max_rotation_error,
                  max_replay_contacts=max_contacts, wall_and_box_absent=True,
                  floor_visual_only=True, mpc_collision_costs_disabled=True,
                  includes_transients=True)
    Path(str(prefix) + '_replay_check.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))
    if not args.render and not args.video:
        return
    renderer = mujoco.Renderer(model, height=480, width=640)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [0.12, 0, 0.44]
    camera.distance, camera.azimuth, camera.elevation = 1.9, 55, -22
    image = Image.new('RGB', (1280, 1010), 'white')
    draw = ImageDraw.Draw(image)
    draw.text((20, 10), 'Free-space measured-state replay: no wall or box (not a re-simulation)', fill='black')
    phases = [phase for phase in ('joint', 'ee') if any(r['phase'] == phase for r in rows)]
    summary = json.loads(Path(str(prefix) + '_summary.json').read_text())
    period = 1 / summary['frequency_hz']
    panels = [(phase, seconds) for phase in phases for seconds in (period / 4, 3 * period / 4)]
    for k, (phase, seconds) in enumerate(panels):
        subset = [row for row in rows if row['phase'] == phase]
        row = min(subset, key=lambda r: abs(r['t'] - subset[0]['t'] - seconds))
        data.qpos[:] = row['q']
        mujoco.mj_forward(model, data)
        renderer.update_scene(data, camera)
        x, y = (k % 2) * 640, 35 + (k // 2) * 485
        image.paste(Image.fromarray(renderer.render()), (x, y))
        draw.text((x + 15, y + 10), f'{phase.upper()} motion: +{row["t"] - subset[0]["t"]:.2f} s', fill='white')
    if args.render:
        image.save(str(prefix) + '_replay.png')
    if args.video:
        samples = [row for row in rows if row['phase'] != 'settle']
        times = np.asarray([row['t'] for row in samples])
        positions = np.asarray([row['q'] for row in samples])
        encoder = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo',
            '-pix_fmt', 'rgb24', '-s', '640x480', '-r', '30', '-i', '-', '-c:v', 'libx264',
            '-pix_fmt', 'yuv420p', '-crf', '20', str(prefix) + '_replay.mp4'], stdin=subprocess.PIPE)
        try:
            for stamp in np.arange(times[0], times[-1], 1 / 30):
                data.qpos[:] = [np.interp(stamp, times, positions[:, j]) for j in range(6)]
                mujoco.mj_forward(model, data)
                renderer.update_scene(data, camera)
                frame = Image.fromarray(renderer.render())
                label = samples[max(0, np.searchsorted(times, stamp) - 1)]['phase']
                overlay = ImageDraw.Draw(frame)
                overlay.rectangle((0, 0, 640, 24), fill='black')
                overlay.text((10, 6), f'Measured-state replay | {label} | +{stamp - times[0]:.2f} s', fill='white')
                encoder.stdin.write(frame.tobytes())
        finally:
            encoder.stdin.close()
            code = encoder.wait()
        if code:
            raise RuntimeError('ffmpeg failed')
    renderer.close()


if __name__ == '__main__':
    main()
