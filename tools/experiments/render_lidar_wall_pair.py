"""Plot the same recorded wall returns projected with three beam-time models."""

import argparse
from pathlib import Path

import matplotlib

from journal_results import read_json, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt


MODES = (
    ('rigid', 'One pose', '#525f68', '--', 'o'),
    ('onboard', 'Beam-time correction', '#166681', '-', 'o'),
    ('reverse-time', 'Reversed beam times', '#a84926', ':', '^'),
)


def render(outputs):
    verify_exports()
    example = read_json('lidar-wall-pair-example.json')
    normal = ('X', 'Y')[example['wall_axis']]
    along = ('Y', 'X')[example['wall_axis']]
    anchor = example['anchor_along_m']
    matplotlib.rcParams.update({'font.size': 10, 'svg.hashsalt': 'carltron-wall-pair-example'})
    figure, axes = plt.subplots(2, 1, figsize=(8.5, 4.6), sharex=True, sharey=True)
    figure.subplots_adjust(left=.12, right=.97, bottom=.13, top=.83, hspace=.29)
    for wall_index, axis in enumerate(axes):
        axis.spines[['top', 'right']].set_visible(False)
        axis.set_axisbelow(True)
        axis.grid(axis='y', color='#d9e2e7', linewidth=.7)
        axis.axhline(0, color='#a3aeb5', linewidth=.9)
        for mode, label, colour, dash, marker in MODES:
            wall = example['modes'][mode]['walls'][wall_index]
            positions, residuals = zip(*wall['field_bin_medians'], strict=True)
            fit_x = wall['support_along_m']
            fit_y = [wall['fit_intercept_mm'] + wall['fit_slope_mm_per_m'] * (x - anchor) for x in fit_x]
            axis.scatter(positions, residuals, marker=marker, color=colour, alpha=.5, s=13, linewidths=0)
            axis.plot(fit_x, fit_y, color=colour, linestyle=dash, linewidth=1.8, label=label)
        coordinate = example['modes']['onboard']['walls'][wall_index]['wall_coordinate_m']
        axis.set_title(f'Wall at {normal} = {coordinate:g} m', loc='left', fontsize=10)
    axes[-1].set_xlabel(f'Position along the wall, field {along} (m)')
    figure.supylabel(f'Offset from nominal wall in field {normal} (mm)', x=.028, fontsize=10)
    handles, labels = axes[0].get_legend_handles_labels()
    figure.legend(handles, labels, loc='upper center', bbox_to_anchor=(.53, .988), frameon=False, ncols=3)
    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        figure.savefig(output, dpi=220, metadata=metadata)
    plt.close(figure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/lidar-wall-pair-example.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
