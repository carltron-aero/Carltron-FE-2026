"""Plot the logged parking stages from the physical six-sign rehearsals."""

import argparse
from pathlib import Path

import matplotlib

from journal_results import read_json, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt


STAGES = {
    'lap_stop': ('Brake / settle', '#6e7a84'),
    'parking_settling': ('Brake / settle', '#6e7a84'),
    'parking_entry': ('Reverse entry', '#267da1'),
    'parking_stage_adjust': ('Short trim', '#a75c28'),
    'parking_stage_pull_forward': ('Pull forward', '#8d4c82'),
    'parking_staging': ('Reverse to staging', '#c29130'),
    'parking_final': ('Final reverse', '#376f59'),
}


def render(output):
    verify_exports()
    runs = read_json('obstacle-physical-rehearsals-2026-11-24.json')['runs']
    matplotlib.rcParams.update({'font.size': 10, 'svg.hashsalt': 'carltron-parking-handoffs'})
    figure, chart = plt.subplots(figsize=(8.8, 3.0))
    figure.subplots_adjust(left=.13, right=.95, top=.95, bottom=.40)
    legend = {}
    for row, run in enumerate(runs):
        for name, start, end in run['stages_after_lane_stop_s']:
            label, color = STAGES[name]
            bar = chart.barh(row, end - start, left=start, color=color, height=.41, zorder=3)
            legend.setdefault(label, bar)
        finish = run['lane_stop_to_parked_s']
        chart.scatter(finish, row, color='#1a3f51', marker='D', s=18, zorder=4)
        chart.text(finish + .13, row, f'{finish:.2f} s', va='center', color='#1a3f51')
    chart.set(yticks=range(len(runs)), yticklabels=[run['run'] for run in runs],
              xlim=(0, 9.35), xticks=range(10), xlabel='Time from lane stop (s)')
    chart.invert_yaxis()
    chart.spines[['top', 'right', 'left']].set_visible(False)
    chart.tick_params(axis='y', length=0)
    chart.grid(axis='x', color='#d4dfe2', linewidth=.8)
    order = ('Brake / settle', 'Reverse entry', 'Short trim',
             'Pull forward', 'Reverse to staging', 'Final reverse')
    figure.legend([legend[label] for label in order], order, loc='lower center',
                  bbox_to_anchor=(.52, .025), frameon=False, ncols=3)
    figure.savefig(output, metadata={'Date': None} if output.suffix == '.svg' else None)
    if output.suffix == '.svg':
        lines = output.read_text(encoding='utf-8').splitlines()
        output.write_text(''.join(line.rstrip() + '\n' for line in lines), encoding='utf-8', newline='\n')
    plt.close(figure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/parking-handoff-rehearsals.svg'
    parser.add_argument('output', nargs='?', type=Path, default=default)
    render(parser.parse_args().output)
