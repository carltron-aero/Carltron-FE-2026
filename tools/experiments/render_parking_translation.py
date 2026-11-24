"""Compare parking translation disagreement and sensitivity to one biased scan."""

import argparse
from pathlib import Path

import matplotlib

from journal_results import parking_translation_faults, parking_translation_terminal, read_json, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt


LABELS = {
    'uncapped': 'Uncapped update',
    'fixed_55ms': '5 mm per scan',
    'require_two': 'Two scans required',
    'require_three': 'Three scans required',
    'soft_two_of_three': '2 to 5 mm with agreement',
}


def render(outputs):
    verify_exports()
    study = read_json('parking-translation-replay.json')
    terminals = list(parking_translation_terminal(study))
    faults = list(parking_translation_faults(study))
    matplotlib.rcParams.update({'font.size': 10, 'svg.hashsalt': 'carltron-parking-translation'})
    fig, (terminal, bias) = plt.subplots(1, 2, figsize=(9.6, 3.25), sharey=True)
    fig.subplots_adjust(left=.25, right=.98, top=.77, bottom=.23, wspace=.28)
    for ax in (terminal, bias):
        ax.set_axisbelow(True)
        ax.grid(axis='x', color='#d9e2e7', linewidth=.75)
        ax.tick_params(axis='y', length=0)
        ax.spines[['top', 'right', 'left']].set_visible(False)
    for index, policy in enumerate(study['policy_order']):
        prior = [scores[policy] for version, _, _, scores in terminals if version == 'v95']
        late, = [scores[policy] for version, _, _, scores in terminals if version == 'v96']
        terminal.scatter(prior, [index] * len(prior), facecolors='white', edgecolors='#22688a',
                         s=29, label='v95 approaches' if index == 0 else None)
        terminal.scatter(late, index, c='#22688a', marker='D', s=30,
                         label='v96 approach' if index == 0 else None)
        peaks = [scores[policy] for scores in faults]
        bias.scatter(peaks, [index] * len(peaks), c='#6a7f8a', s=19,
                     label='Injected scans' if index == 0 else None)
        bias.scatter(max(peaks), index, c='#a14925', marker='D', s=30,
                     label='Worst of eight' if index == 0 else None)
    labels = [LABELS[key] for key in study['policy_order']]
    terminal.set(xlim=(0, 73), yticks=range(len(labels)), yticklabels=labels,
                 xlabel='Terminal XY disagreement, P95 (mm)')
    terminal.invert_yaxis()
    bias.set(xlim=(-.8, 40), xticks=range(0, 41, 10), xlabel='Peak shift from biased scan (mm)')
    terminal.legend(loc='lower left', bbox_to_anchor=(0, 1.03), ncols=2,
                    frameon=False, fontsize=9, columnspacing=1.1)
    bias.legend(loc='lower left', bbox_to_anchor=(0, 1.03), ncols=2,
                frameon=False, fontsize=9, columnspacing=1.1)
    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        fig.savefig(output, dpi=240, metadata=metadata)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/parking-translation-replay.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
