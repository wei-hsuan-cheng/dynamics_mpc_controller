#!/usr/bin/env python3
"""Plot recorded joint-state/FK tracking data from the UR5 identified-model check."""
import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def phase_samples(path, phase):
    rows = [r for r in json.loads(path.read_text()) if r['phase'] == phase]
    return np.asarray([r['t'] - rows[0]['t'] for r in rows]), rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('data', type=Path)
    parser.add_argument('--out', type=Path, default=Path(__file__).with_name('ur5_identified_tracking.png'))
    args = parser.parse_args()
    colors = {'nominal': '#b64e32', 'id_fixed': '#167d82'}
    fig, axes = plt.subplots(5, 2, figsize=(12, 13), constrained_layout=True)
    for stem, label in [('nominal', 'Measured: nominal MPC'), ('id_fixed', 'Measured: identified MPC')]:
        summary = json.loads((args.data / f'{stem}_summary.json').read_text())
        if not summary.get('free_space') or summary['frequency_hz'] != 0.2:
            raise ValueError('This figure requires the 0.2 Hz free-space recordings')
        t, rows = phase_samples(args.data / f'{stem}_samples.json', 'joint')
        q = np.asarray([r['q'] for r in rows])
        ref = np.asarray([r['qref'] for r in rows])
        for j, ax in enumerate(axes[:3].flat):
            ax.plot(t, q[:, j], color=colors[stem], label=label, linewidth=1.2)
            if stem == 'id_fixed':
                ax.plot(t, ref[:, j], color='#444444', linestyle='--', linewidth=1, label='Published target')
                ax.set_title(f'Joint {j + 1}')
                ax.set_ylabel('Position [rad]')
                ax.set_xlabel('Time in motion check [s]')
        t, rows = phase_samples(args.data / f'{stem}_samples.json', 'ee')
        for i, ax in enumerate([axes[3, 0], axes[3, 1], axes[4, 0]]):
            ax.plot(t, [r['p'][i] for r in rows], color=colors[stem], linewidth=1.2, label=label)
            if stem == 'id_fixed':
                ax.plot(t, [r['pref'][i] for r in rows], color='#444444', linestyle='--', linewidth=1)
            ax.set(title=f'EE {"xyz"[i]} position', ylabel='Position [m]', xlabel='Time in EE motion check [s]')
        axes[4, 1].plot(t, np.rad2deg([r['rerr'] for r in rows]), color=colors[stem], label=label)
    for ax in axes.flat:
        ax.grid(alpha=0.2)
    axes[0, 0].legend(fontsize=8, loc='upper right')
    axes[4, 1].axhline(0, color='#444444', linestyle='--', linewidth=1)
    axes[4, 1].set(title='EE orientation error to published target', ylabel='Angle [deg]',
                   xlabel='Time in EE motion check [s]')
    fig.suptitle('UR5 end-to-end tracking: published MPC targets to measured MuJoCo motion\n'
                 'Free space: wall/box removed, MPC collision costs off; same plant, gains and costs\n'
                 '0.2 Hz sine commands; first 3 s excluded; no phase-shift fitting')
    fig.savefig(args.out, dpi=160)
    plt.close(fig)


if __name__ == '__main__':
    main()
