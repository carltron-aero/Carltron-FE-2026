"""Draw the settled footprint and edge-wise clearance comparisons."""

import argparse
from pathlib import Path

import matplotlib

from journal_results import PARKING_EDGES, parked_clearance, project_parking_outline, read_json, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.patches import Polygon, Rectangle


def plot_footprint(axis, campaign, example):
    left, right, wall, mouth = campaign['boundsM']
    width, depth = 1000 * (right - left), 1000 * (mouth - wall)
    axis.add_patch(Rectangle((0, 0), width, depth, fill=False, edgecolor='#495963', linewidth=1))
    for key, colour, label, dash, fill in (
            ('opticalPose', '#176e69', 'Optical pose', '-', '#e7f2ed'),
            ('onboardPose', '#566778', 'Onboard pose', '--', 'none')):
        projected = project_parking_outline(campaign['outlineM'], example['trial'][key])
        vertices = [(1000 * (x - left), 1000 * (y - wall)) for x, y in projected]
        axis.add_patch(Polygon(vertices, facecolor=fill, edgecolor=colour, linewidth=1.6,
                               linestyle=dash, label=label))
    axis.text(3, depth + 7, 'Virtual bay mouth', color='#495963', fontsize=9)
    lane = example['trial']['laneCm']
    axis.set(title=f"{campaign['version']} clockwise finish, {lane} cm lane", xlabel='Along the bay (mm)',
             ylabel='From outer wall (mm)', aspect='equal', xlim=(-8, width + 8), ylim=(-6, depth + 24))
    axis.legend(loc='upper center', bbox_to_anchor=(.5, -.22), frameon=False, ncols=2)


def plot_disagreement(axis, groups):
    allowance = groups[0][0]['previousScreenAllowanceMm']
    axis.axvline(0, color='#74828d', linewidth=.9)
    axis.axvline(allowance, color='#a25228', linewidth=1, linestyle='--')
    axis.text(allowance + .55, -.55, f'{allowance:g} mm allowance', color='#874521', fontsize=8.8)
    styles = (('#35658e', 'o', -.13, 'Clockwise'), ('#a25228', 'D', .13, 'Counterclockwise'))
    for (campaign, rows), (colour, marker, offset, direction) in zip(groups, styles, strict=True):
        scores, levels = [], []
        for i, edge in enumerate(PARKING_EDGES):
            scores.extend(row['difference'][edge] for row in rows)
            levels.extend([i + offset] * len(rows))
        axis.scatter(scores, levels, c=colour, marker=marker, s=22, alpha=.8,
                     edgecolors='white', linewidths=.3, label=f"{direction} ({campaign['version']})")
    axis.set(title='Clearance disagreement for the 15 paired poses', xlabel='Onboard minus optical (mm)',
             yticks=range(4), yticklabels=['Left end', 'Right end', 'Outer wall', 'Mouth'],
             xlim=(-17.5, 18), ylim=(3.55, -.75))
    axis.set_axisbelow(True)
    axis.grid(axis='y', color='#d9e2e7', linewidth=.7)
    axis.legend(loc='upper center', bbox_to_anchor=(.5, -.18), frameon=False, ncols=2)


def render(outputs):
    verify_exports()
    groups = list(parked_clearance(read_json('parking-settled-clearance.json')))
    campaign, example = max(((group, row) for group, rows in groups for row in rows),
                            key=lambda case: case[1]['difference']['mouth'])
    matplotlib.rcParams.update({'font.size': 10, 'axes.titlesize': 11, 'svg.hashsalt': 'carltron-parked-clearance'})
    figure, (footprint, disagreement) = plt.subplots(1, 2, figsize=(9.6, 4.1), layout='constrained')
    plot_footprint(footprint, campaign, example)
    plot_disagreement(disagreement, groups)
    for axis in (footprint, disagreement):
        axis.spines[['top', 'right']].set_visible(False)
    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        figure.savefig(output, dpi=220, metadata=metadata)
    plt.close(figure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/parking-clearance-disagreement.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
