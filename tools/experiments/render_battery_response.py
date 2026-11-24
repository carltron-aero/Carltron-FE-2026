"""Plot paired optical speed error and controller limit occupancy for v50."""

import argparse
from pathlib import Path

import matplotlib

from journal_results import battery_window_summary, read_json, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt


def render(outputs):
    verify_exports()
    study = read_json('battery-controller-windows.json')
    series = {(row['target_mps'], row['repeat'], row['packs']): row
              for row in battery_window_summary(study)}
    pairs = sorted({key[:2] for key in series})
    matplotlib.rcParams.update({'font.size': 10, 'svg.hashsalt': 'carltron-v50-battery'})
    figure, (speed, integral) = plt.subplots(1, 2, figsize=(8.6, 2.7), sharey=True)
    figure.subplots_adjust(left=.19, right=.97, top=.77, bottom=.24, wspace=.28)
    colours = ('#9f4825', '#206382')
    markers = ('o', 'D')
    panels = ((speed, 'speed_error_mps', 1000), (integral, 'integral_limit_percent', 1))
    for axis, field, scale in panels:
        axis.spines[['top', 'right', 'left']].set_visible(False)
        axis.set_axisbelow(True)
        axis.grid(axis='x', color='#d9e2e7', linewidth=.7)
        for index, pair in enumerate(pairs):
            values = [series[(*pair, packs)][field] * scale for packs in ('previous', 'fresh')]
            axis.plot(values, [index, index], color='#aab6bd', linewidth=1.1, zorder=1)
            for value, colour, marker in zip(values, colours, markers, strict=True):
                axis.scatter(value, index, color=colour, marker=marker, s=33, zorder=2)
        axis.tick_params(axis='y', length=0)
    speed.axvline(0, linestyle='--', color='#74858e', linewidth=.8, zorder=1)
    speed.set(xlabel='Measured speed minus request (mm/s)', xlim=(-109, 43),
              xticks=[-100, -75, -50, -25, 0, 25])
    integral.set(xlabel='Control samples at integral limit (%)', xlim=(-5, 105),
                 xticks=[0, 25, 50, 75, 100])
    speed.set_yticks(range(len(pairs)), [f'{target:.2f} m/s · run {run}' for target, run in pairs])
    speed.set_ylim(len(pairs) - .5, -.5)
    handles = [plt.Line2D([], [], linestyle='none', color=colour, marker=marker, label=label)
               for colour, marker, label in zip(colours, markers, ('Original packs', 'Fresh packs'), strict=True)]
    figure.legend(handles=handles, loc='upper center', bbox_to_anchor=(.57, .99), ncols=2, frameon=False)
    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        figure.savefig(output, dpi=220, metadata=metadata)
    plt.close(figure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/v50-battery-response.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
