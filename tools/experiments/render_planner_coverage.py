"""Draw the classes exercised in the 15 June obstacle planner export."""

import argparse
from pathlib import Path

import matplotlib

from journal_results import read_json, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Patch


PILLARS = [f'{colour}{band}{gate}' for colour in 'RG' for band in 'IO' for gate in '123']
INNER_PILLARS = [code for code in PILLARS if code[1] == 'I']
COLOURS = ('#ffffff', '#e2e9ed', '#287293')


def panel(ax, rows, make_key, title, row_label, targets, passed):
    keys = [[make_key(row, col, first, second) for col, second in enumerate(PILLARS)]
            for row, first in enumerate(rows)]
    image = [[1 + (key in passed) if key in targets else 0 for key in row] for row in keys]
    covered = sum(value == 2 for row in image for value in row)
    total = sum(value != 0 for row in image for value in row)
    ax.imshow(image, cmap=ListedColormap(COLOURS), vmin=0, vmax=2, interpolation='nearest')
    ax.set_title(f'{title}  ({covered}/{total})', loc='left', fontsize=11, pad=7)
    ax.set(xticks=range(len(PILLARS)), xticklabels=PILLARS, yticks=range(len(rows)), yticklabels=rows,
           ylabel=row_label)
    ax.tick_params(length=0, labelsize=7.2)
    ax.set_xticks([index - .5 for index in range(len(PILLARS) + 1)], minor=True)
    ax.set_yticks([index - .5 for index in range(len(rows) + 1)], minor=True)
    ax.grid(which='minor', color='white', linewidth=.75)
    ax.tick_params(which='minor', bottom=False, left=False)
    ax.spines[:].set_visible(False)


def render(outputs):
    verify_exports()
    study = read_json('june-planner-coverage.json')['coverage']['obstacle']
    targets, passed = set(study['targets']), set(study['pass_targets'])
    matplotlib.rcParams.update({'font.size': 9, 'svg.hashsalt': 'carltron-june-planner'})
    fig = plt.figure(figsize=(9.6, 6.1))
    grid = fig.add_gridspec(2, 2, height_ratios=(12, 5), left=.12, right=.97, top=.9, bottom=.1,
                           hspace=.34, wspace=.27)
    axes = [fig.add_subplot(grid[i, j], anchor='N') for i in range(2) for j in range(2)]

    def ordinary_pair(row, col, first, second):
        return 'P:N-N:' + '|'.join(sorted((first, second))) if col >= row else None

    panel(axes[0], PILLARS, ordinary_pair, 'Two ordinary straights', 'One pillar in the pair', targets, passed)
    panel(axes[1], INNER_PILLARS, lambda r, c, a, b: f'P:S-N:{a}|{b}',
          'Start straight and adjacent straight', 'Start-straight pillar', targets, passed)
    for ax, direction, next_section in zip(axes[2:], ('CW', 'CCW'), ('B', 'D'), strict=True):
        rows = [code for code in INNER_PILLARS if any(
            f'Z:{direction}:A{code}>{next_section}{other}' in targets for other in PILLARS)]
        panel(ax, rows, lambda r, c, a, b: f'Z:{direction}:A{a}>{next_section}{b}',
              f'Zone start, {direction}', 'Start-straight pillar', targets, passed)

    fig.legend(handles=[Patch(color=COLOURS[2], label='In a recorded passing setup'),
                        Patch(color=COLOURS[1], label='Without a recorded pass')],
               loc='upper center', bbox_to_anchor=(.51, .99), ncols=2, frameon=False)
    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        fig.savefig(output, dpi=240, metadata=metadata)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/june-planner-coverage.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
