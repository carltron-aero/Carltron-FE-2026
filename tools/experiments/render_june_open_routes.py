"""Plot the first two driven laps of two June Open Challenge runs."""

import argparse
from pathlib import Path

import matplotlib

from journal_results import read_csv, read_json, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.patches import Rectangle


def render(outputs):
    verify_exports()
    setup = read_json('june-open-configurations.json')
    samples = read_csv('june-open-trajectories.csv')
    wall = setup['outer_wall_coordinate_abs_m']
    matplotlib.rcParams.update({'font.size': 10, 'svg.hashsalt': 'carltron-june-open'})
    figure, panels = plt.subplots(1, 2, figsize=(8.5, 4.35), sharey=True)
    figure.subplots_adjust(left=.09, right=.97, top=.82, bottom=.16, wspace=.22)

    for axes, (layout, title) in zip(panels, (('mixed', 'Mixed-width layout'), ('narrow', 'All-narrow layout'))):
        axes.set_axisbelow(True)
        axes.grid(color='#e6edf0', linewidth=.7)
        axes.add_patch(Rectangle((-wall, -wall), 2 * wall, 2 * wall, fill=False,
                                 edgecolor='#92a4af', linewidth=1.1))
        for lap, colour, style in ((0, '#a14925', '--'), (1, '#22688a', '-')):
            points = [(float(row['x_m']), float(row['y_m'])) for row in samples
                      if row['layout'] == layout and int(row['lap_completed']) == lap]
            axes.plot(*zip(*points), color=colour, linestyle=style, linewidth=1.45, label=f'Lap {lap+1}')
        axes.set(xlim=(-1.60, 1.60), ylim=(-1.60, 1.60), title=title, xlabel='Field X (m)',
                 xticks=(-1.5, -1, -.5, 0, .5, 1, 1.5), yticks=(-1.5, -1, -.5, 0, .5, 1, 1.5))
        axes.set_aspect('equal')
        for spine in axes.spines.values():
            spine.set_visible(False)
    panels[0].set_ylabel('Field Y (m)')
    figure.legend(*panels[0].get_legend_handles_labels(), loc='upper center',
                  ncols=2, frameon=False, bbox_to_anchor=(.52, .975))

    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        figure.savefig(output, dpi=240, metadata=metadata)
    plt.close(figure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/june-open-routes.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
