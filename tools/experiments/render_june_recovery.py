"""Plot the drive and recovery traces for the two June validation timeouts."""

import argparse
from itertools import groupby
from pathlib import Path

import matplotlib

from journal_results import read_json, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.patches import Patch


STATES = {
    'localization_hold': ('Localisation hold', '#f1e6c8'),
    'collision_lidar_hard_brake': ('LiDAR brake command', '#efd9d1'),
    'collision_recovery_reverse': ('Reverse command', '#dbe8f2'),
}


def render(outputs):
    verify_exports()
    study = read_json('june-recovery-traces.json')
    matplotlib.rcParams.update({'font.size': 10, 'svg.hashsalt': 'carltron-june-recovery'})
    fig, panels = plt.subplots(2, 1, figsize=(8.7, 4.5), sharex=True)
    fig.subplots_adjust(left=.125, right=.965, top=.84, bottom=.135, hspace=.4)
    for ax, run in zip(panels, study['runs'], strict=True):
        rows = [dict(zip(study['fields'], row, strict=True)) for row in run['samples']]
        end = rows[-1]['time_from_first_hold_s']
        time = [row['time_from_first_hold_s'] for row in rows]
        release = next(row['time_from_first_hold_s'] for row in rows if row['localization_hold_release_reason'])
        duty = [100 * row['db_motion_applied_duty'] for row in rows]
        episodes = [(reason, next(group)['time_from_first_hold_s'])
                    for reason, group in groupby(rows, key=lambda r: r['cmd_reason'])]
        starts = [t for _, t in episodes] + [end]
        for (reason, left), right in zip(episodes, starts[1:], strict=True):
            if reason in STATES:
                ax.axvspan(left, right, color=STATES[reason][1], linewidth=0)

        ax.step(time, duty, where='post', color='#1c4663', linewidth=1)
        ax.axvline(release, color='#644726', linestyle='--', linewidth=.9)
        ax.axvline(end, color='#7a8790', linestyle=':', linewidth=.9)
        ax.text(release - .15, 87, 'Hold timed out', ha='right', va='top', color='#594024', fontsize=9)
        ax.annotate('Log ends', (end, 96), xytext=(-3, -2), textcoords='offset points',
                    ha='right', va='top', color='#53616b', fontsize=9)
        ax.set_title(f'{run["run"][:10]}   |   {run["launch_profile"]}', loc='left', fontsize=10)
        ax.set(ylim=(-108, 110), yticks=(-100, -50, 0, 50, 100), ylabel='Signed drive\nduty (%)')
        ax.spines[['top', 'right']].set_visible(False)
        ax.set_axisbelow(True)
        ax.grid(axis='y', color='#e2e7ea', linewidth=.6)
    panels[-1].set(xlim=(0, 23), xlabel='Time from first recorded localisation hold (s)')
    fig.legend(handles=[Patch(facecolor=color, label=label) for label, color in STATES.values()],
               loc='upper center', frameon=False, ncols=3)
    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        fig.savefig(output, dpi=220, metadata=metadata)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/june-recovery-traces.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
