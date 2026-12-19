#!/usr/bin/env python3
"""Check the documented UR5 tuning trials, independent of ROS."""
import argparse
import json
from pathlib import Path

import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('data', type=Path)
    args = parser.parse_args()
    required = ('final_05', 'final_02', 'final_1', 'final_push')
    for name in required:
        if not (args.data / f'{name}_summary.json').is_file():
            parser.error(f'missing trial: {name}')
    result = {}
    for path in sorted(args.data.glob('final*_summary.json')):
        name = path.name.removesuffix('_summary.json')
        summary = json.loads(path.read_text())
        rows = json.loads(path.with_name(name + '_samples.json').read_text())
        checks = {
            'tracking_gate': summary['pass'],
            'no_runtime_error': not summary.get('error') and not summary['runtime_mpc_loop_failed'],
            'feedforward_policy': summary['controller_types'] == [1],
            'rate_above_95_hz': summary['mpc_rate_mean_hz'] > 95,
            'finite_measured_state': bool(np.isfinite([[*r['q'], *r['v'], *r['tau']] for r in rows]).all()),
            'sampled_effort_below_95_percent': bool(np.all(
                np.array(summary['all_phases_peak_measured_torque_nm']) < .95 * np.array([150,150,150,28,28,28]))),
            'sampled_velocity_below_urdf_rating': bool(np.all(
                np.array(summary['all_phases_peak_measured_velocity_rad_s']) < np.array([3.15,3.15,3.15,3.2,3.2,3.2]))),
        }
        gates = {'final_05': (.07, .015), 'final_repeat05': (.07, .015),
                 'final_02': (.03, .007), 'final_1': (.06, .015)}
        if name in gates:
            q_gate, ee_gate = gates[name]
            checks['joint_rmse'] = max(summary['joint']['rmse_rad']) < q_gate
            checks['ee_rmse'] = summary['ee']['position_rmse_m'] < ee_gate
        if summary.get('push'):
            ee = summary['ee']
            checks['push_recovery'] = ee['recovered_to_5mm'] and ee['push_peak_error_m'] < .005 and ee['push_final_error_m'] < .001
        replay = path.with_name(name + '_replay_check.json')
        if replay.is_file():
            geometry = json.loads(replay.read_text())
            checks['replay_geometry'] = geometry['max_replay_contacts'] == 0 and geometry['max_fk_position_difference_m'] < 1e-7
        result[name] = dict(pass_checks=bool(all(checks.values())), checks=checks,
                            shutdown_heap_error=summary['shutdown_heap_error'])
    report = dict(pass_checks=all(value['pass_checks'] for value in result.values()), trials=result,
                  note='Recorded-sample simulation checks only; known SIGINT heap errors are separate, not certified clean exits.')
    (args.data / 'acceptance.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
    return 0 if report['pass_checks'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
