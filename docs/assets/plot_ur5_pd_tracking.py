#!/usr/bin/env python3
"""Plot published targets versus measured motion for the PD-only UR5 study."""
import argparse
import json
import math
from pathlib import Path
import re

import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('data', type=Path)
    parser.add_argument('--baseline', default='baseline')
    parser.add_argument('--pd', default='pd_balanced')
    parser.add_argument('--tuned', default='final_05')
    parser.add_argument('--out', type=Path, default=Path(__file__).with_name('ur5_pd_tracking.png'))
    args = parser.parse_args()
    fig, axes = plt.subplots(6, 2, figsize=(13, 15), constrained_layout=True)
    cases = [(args.baseline, 'Original: MPC feedback + PD', '#b45132'),
             (args.pd, 'PD only, original MPC costs', '#5689b5'),
             (args.tuned, 'PD only, tuned MPC costs', '#167d66')]
    for stem, label, color in cases:
        summary = json.loads((args.data / f'{stem}_summary.json').read_text())
        if not summary['free_space'] or summary['frequency_hz'] != 0.5:
            raise ValueError('Use matched 0.5 Hz free-space tests')
        rows = json.loads((args.data / f'{stem}_samples.json').read_text())
        for phase in ('joint', 'ee'):
            sample = [row for row in rows if row['phase'] == phase]
            # Publishers use absolute simulation time for the sine. Subtract
            # only whole periods, never a fitted output lag or arbitrary phase.
            period = 1 / summary['frequency_hz']
            origin = np.ceil(sample[0]['t'] / period) * period
            t = np.asarray([row['t'] - origin for row in sample])
            if phase == 'joint':
                for j, ax in enumerate(axes[:3].flat):
                    ax.plot(t, [r['q'][j] for r in sample], color=color, lw=1.2, label=label)
                    if stem == args.tuned:
                        ax.plot(t, [r['qref'][j] for r in sample], '--', color='#333333', lw=1,
                                label='Published target')
                    ax.set(title=f'Joint {j + 1}', ylabel='Position [rad]')
                axes[5, 0].plot(t, [r['tau'][1] for r in sample], color=color, lw=1, label=label)
            else:
                for j, ax in enumerate([axes[3, 0], axes[3, 1], axes[4, 0]]):
                    ax.plot(t, [r['p'][j] for r in sample], color=color, lw=1.2)
                    if stem == args.tuned:
                        ax.plot(t, [r['pref'][j] for r in sample], '--', color='#333333', lw=1)
                    ax.set(title=f'EE {"xyz"[j]}', ylabel='Position [m]')
                axes[4, 1].plot(t, np.rad2deg([r['rerr'] for r in sample]), color=color, lw=1.2)
                axes[5, 1].plot(t, 1000 * np.linalg.norm(
                    np.asarray([r['p'] for r in sample]) - np.asarray([r['pref'] for r in sample]), axis=1),
                    color=color, lw=1.2)
    for ax in axes.flat:
        ax.set(xlabel='Command-phase time [s]', xlim=(0, 6))
        ax.grid(alpha=0.2)
    axes[0, 0].legend(fontsize=8, loc='upper right')
    axes[4, 1].set(title='EE orientation error', ylabel='Angle [deg]')
    axes[5, 0].set(title='Shoulder-lift measured torque (joint motion)', ylabel='Torque [Nm]')
    axes[5, 1].set(title='EE position-norm error', ylabel='Error [mm]')
    fig.suptitle('UR5 end-to-end tracking with joint PD instead of MPC feedback gains\n'
                 '0.5 Hz zero-order-held targets; same identified model and fixed MuJoCo plant\n'
                 'Free space, first 3 s excluded; no time-shift correction; 100 Hz MPC requested')
    fig.savefig(args.out, dpi=150)
    plt.close(fig)
    summaries = {stem: json.loads((args.data / f'{stem}_summary.json').read_text())
                 for stem, _, _ in cases}
    for path in sorted(args.data.glob('final*_summary.json')):
        summaries[path.name.removesuffix('_summary.json')] = json.loads(path.read_text())
    for stem, summary in summaries.items():
        for key in ('scene', 'config', 'urdf'):
            summary.pop(key, None)
        replay = args.data / f'{stem}_replay_check.json'
        if replay.is_file():
            summary['geometry_replay'] = json.loads(replay.read_text())
        launch_log = args.data / f'{stem}_launch.log'
        if launch_log.is_file():
            summary['simulator_error_exit_codes'] = [int(code) for code in re.findall(
                r'\[ERROR\] \[mujoco_ros2_control-\d+\]: process has died.*?exit code (-?\d+)',
                launch_log.read_text())]

    def finite_json(value):
        if isinstance(value, dict):
            return {key: finite_json(item) for key, item in value.items()}
        if isinstance(value, list):
            return [finite_json(item) for item in value]
        if isinstance(value, float) and not math.isfinite(value):
            return None
        return value

    args.out.with_suffix('.json').write_text(json.dumps(finite_json(summaries), indent=2, allow_nan=False) + '\n')


if __name__ == '__main__':
    main()
