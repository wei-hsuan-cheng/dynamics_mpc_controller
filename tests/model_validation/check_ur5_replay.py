#!/usr/bin/env python3
"""Check recorded FK against MuJoCo geometry and render sampled measured states.

This is a configuration replay, not a second closed-loop physics simulation.
Requires MuJoCo, NumPy, PyYAML and Pillow; it does not require ROS.
"""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from PIL import Image, ImageDraw
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('prefix', type=Path)
    parser.add_argument('--render', action='store_true')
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
        if row['phase'] not in ('joint', 'ee'):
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
                  floor_visual_only=True, mpc_collision_costs_disabled=True)
    Path(str(prefix) + '_replay_check.json').write_text(json.dumps(result, indent=2) + '\n')
    print(json.dumps(result, indent=2))
    if not args.render:
        return
    renderer = mujoco.Renderer(model, height=480, width=640)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [0.12, 0, 0.44]
    camera.distance, camera.azimuth, camera.elevation = 1.9, 55, -22
    image = Image.new('RGB', (1280, 1010), 'white')
    draw = ImageDraw.Draw(image)
    draw.text((20, 10), 'Free-space measured-state replay: no wall or box (not a re-simulation)', fill='black')
    for k, (phase, seconds) in enumerate([('joint', 1), ('joint', 7), ('ee', 1), ('ee', 7)]):
        subset = [row for row in rows if row['phase'] == phase]
        row = min(subset, key=lambda r: abs(r['t'] - subset[0]['t'] - seconds))
        data.qpos[:] = row['q']
        mujoco.mj_forward(model, data)
        renderer.update_scene(data, camera)
        x, y = (k % 2) * 640, 35 + (k // 2) * 485
        image.paste(Image.fromarray(renderer.render()), (x, y))
        draw.text((x + 15, y + 10), f'{phase.upper()} motion: +{seconds} s', fill='white')
    image.save(str(prefix) + '_replay.png')
    renderer.close()


if __name__ == '__main__':
    main()
