"""Plot recorded Obstacle Challenge driving times by test phase."""

import argparse
from pathlib import Path
from statistics import median

import matplotlib

from journal_results import june_obstacle_phase_runs, obstacle_finished, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt


PLOT_LIMIT_S = 120


def render(outputs):
    verify_exports()
    matplotlib.rcParams.update({'font.size': 10, 'font.family': 'DejaVu Sans', 'svg.hashsalt': 'carltron-june'})
    figure, axes = plt.subplots(figsize=(9.0, 4.5))
    figure.subplots_adjust(left=.10, right=.98, top=.87, bottom=.21)
    axes.set_axisbelow(True)
    axes.grid(axis='y', color='#dce4e9', linewidth=.7)
    axes.spines[['top', 'right']].set_visible(False)
    axes.set_ylabel('Recorded driving time (s)')
    axes.set_ylim(20, PLOT_LIMIT_S + 3)
    axes.set_yticks(range(20, PLOT_LIMIT_S + 1, 20))
    axes.set_xlim(-.57, 2.55)

    phase_labels = []
    for index, (phase, runs) in enumerate(june_obstacle_phase_runs().items()):
        timed = [(float(row['ranking_time_s']), obstacle_finished(row))
                 for row in runs if row['ranking_time_s']]
        plotted = [(time, finished) for time, finished in timed if time <= PLOT_LIMIT_S]
        counts = f"{len(runs) - len(timed)} without a recorded time"
        above_limit = len(timed) - len(plotted)
        if above_limit:
            counts += f"\n{above_limit} times above {PLOT_LIMIT_S} s"
        phase_labels.append(f"{phase.title()} · {len(runs)} runs\n{counts}")
        for finished, marker, colour, label in (
            (True, 'o', '#146780', 'Three laps and confirmed parking'),
            (False, 'x', '#a9492e', 'No confirmed finish'),
        ):
            points = [(index + ((position * 37) % 101 - 50) * .0055, time)
                      for position, (time, complete) in enumerate(plotted) if complete == finished]
            if points:
                x, y = zip(*points)
                axes.scatter(x, y, s=18, marker=marker, color=colour, alpha=.72, linewidths=.9,
                             label=label if index == 0 else None)
        phase_median = median(time for time, _ in plotted)
        axes.hlines(phase_median, index - .28, index + .28, color='#193041', linewidth=1.3)
        axes.annotate(f'{phase_median:.1f} s', (index + .29, phase_median), xytext=(3, -2),
                      textcoords='offset points', va='center', color='#193041')

    axes.set_xticks(range(len(phase_labels)), phase_labels, linespacing=1.5)
    axes.tick_params(axis='x', length=0, pad=9)
    axes.legend(loc='lower left', bbox_to_anchor=(-.01, 1.025), ncols=2, borderaxespad=0, frameon=False)
    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        figure.savefig(output, dpi=220, metadata=metadata)
    plt.close(figure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/june-obstacle-validation.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
