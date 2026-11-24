"""Plot the stationary native LiDAR residuals by signed wall incidence."""

import argparse
from itertools import pairwise
from pathlib import Path

import matplotlib

from journal_results import read_json, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt


def plot_stop(axes, data, colour):
    labelled = False
    lines, dots = data['two_sweep_sets']
    for start, end in pairwise(lines):
        if end[0] - start[0] <= 4.01:
            label = f"{data['gap_mm']:.0f} mm gap" if not labelled else None
            labelled = True
            axes.plot([start[0], end[0]], [start[1], end[1]], color=colour, linewidth=1.5, label=label)
    axes.scatter(*zip(*dots), s=8, color=colour, zorder=3)


def render(outputs):
    verify_exports()
    study = read_json('lidar-wall-response.json')
    initial, shifted, intermediate, near = study['profiles']

    matplotlib.rcParams.update({'font.size': 10, 'svg.hashsalt': 'carltron-wall-response'})
    fig, (similar, closer) = plt.subplots(1, 2, figsize=(9.3, 3.65), sharey=True)
    fig.subplots_adjust(left=.12, right=.98, top=.84, bottom=.20, wspace=.17)
    for ax in (similar, closer):
        ax.set_axisbelow(True)
        ax.grid(axis='y', color='#d9e2e7', linewidth=.7)
        ax.axhline(0, color='#6b7d86', linewidth=.8)
        ax.axvspan(-6, 6, color='#e7eef2', zorder=-1)
        ax.axvspan(45, 55, color='#f5eee4', zorder=-1)
        ax.spines[['top', 'right']].set_visible(False)
        ax.set(xlim=(-75, 75), ylim=(-95, 35), xticks=range(-60, 61, 20),
               xlabel='Signed incidence (°)')

    similar.set(ylabel='Wall-normal residual (mm)')
    similar.set_title('Shifted along the wall', loc='left', fontsize=11)
    closer.set_title('Closer to the wall', loc='left', fontsize=11)
    plot_stop(similar, initial, '#22688a')
    plot_stop(similar, shifted, '#a14925')
    plot_stop(closer, intermediate, '#22688a')
    plot_stop(closer, near, '#a14925')
    for ax in (similar, closer):
        ax.legend(loc='lower left', frameon=False, fontsize=9)
    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        fig.savefig(output, dpi=240, metadata=metadata)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/lidar-wall-response.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
