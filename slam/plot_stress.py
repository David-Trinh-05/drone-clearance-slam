"""Summarize the fault grid and draw the recorded-odometry panels."""
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from slam.loop_stress import AMPLITUDES, METHODS

BIASES = (0., *AMPLITUDES)
COLORS = ('#536f85', '#c55225', '#007567')


def summary(rows, drift):
    block = [r for r in rows if r["drift"] == str(drift)]
    for size in BIASES:
        group = [r for r in block if float(r["bias_m"]) == size]
        values = [[100*float(r["ate_rmse_m"]) for r in group if r["method"] == m]
                  for m in METHODS]
        removed = sum(int(r["removed_target"]) for r in group)
        yield size, len(values[0]), removed, np.mean(values, axis=1), np.max(values, axis=1)


def main():
    fig, axes = plt.subplots(1, 2, figsize=(10.6, 4.6), sharey=True)
    for ax, seq in zip(axes, ('eee_02', 'eee_03')):
        with Path(f'results/slam/stress/{seq}.csv').open() as f:
            rows = list(csv.DictReader(f))
        for drift in (0, 1):
            for b, n, removed, avg, worst in summary(rows, drift):
                print(seq, drift, b, f'{removed}/{n}', 'mean', avg.round(2), 'max', worst.round(2))
        recorded = list(summary(rows, 0))
        x = np.arange(len(recorded))
        for i, label in enumerate(('Gaussian', 'Cauchy', 'Gate + Cauchy')):
            bars = ax.bar(x + .25*(i-1), [r[3][i] for r in recorded], width=.235,
                          color=COLORS[i], label=label, zorder=3)
            ax.bar_label(bars, labels=['']*4 + [f'{recorded[-1][3][i]:.1f}'], fontsize=8, padding=7 if i == 1 else 3)
        ax.set_xticks(x, ['Control', '0.25', '0.50', '1.00', '2.00'])
        ax.set_ylim(0, 76)
        ax.grid(axis='y', color='#d6e3e9', linewidth=.7)
        ax.spines[:].set_visible(False)
        ax.tick_params(length=0, pad=6)
        ax.set_title(f'{seq}    /    {recorded[-1][2]} of {recorded[-1][1]} rejected at 2 m',
                     fontsize=11, loc='left', color='#16364a', weight='bold', pad=10)
    axes[0].set_ylabel('Mean trajectory RMSE (cm)')
    fig.subplots_adjust(left=.08, right=.98, top=.77, bottom=.19, wspace=.11)
    fig.text(.08, .91, 'One biased loop on recorded odometry', size=14, color='#16364a', weight='bold')
    fig.legend(*axes[0].get_legend_handles_labels(), ncol=3, frameon=False, fontsize=9,
               loc='upper right', bbox_to_anchor=(.99, .97), columnspacing=1)
    fig.text(.53, .04, 'Injected translation bias (m)    /    8 directions per loop, no added drift',
             ha='center', size=10)
    fig.savefig('media/loop-stress.png', dpi=170)


if __name__ == '__main__':
    main()
