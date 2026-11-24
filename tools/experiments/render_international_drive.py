"""Plot measured reverse rolling and forward feedforward for the current motor."""

import argparse
from io import StringIO
from pathlib import Path

import matplotlib

from journal_results import read_json, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt


def render(output):
    verify_exports()
    validation = read_json('international-drivetrain-validation.json')
    fit = read_json('competition-drivetrain-commissioning.json')['rolling_drive_brake_fit']
    model = fit['production_feedforward_coefficients']
    targets = validation['targets']
    trials = validation['reverse_fixed_effort']['trials']

    plt.rcParams.update({'font.size': 10.5, 'svg.hashsalt': 'carltron-international-drive'})
    figure, (reverse, forward) = plt.subplots(1, 2, figsize=(8.8, 3.2), layout='constrained')
    for axis in (reverse, forward):
        axis.set_axisbelow(True)
        axis.spines[['top', 'right']].set_visible(False)
        axis.grid(axis='y', color='#d9e2e7', linewidth=.7)

    for complete, label in ((True, '4 s recorded'), (False, 'Distance limit')):
        selected = [trial for trial in trials if trial['optical_speed_mps'] is not None
                    and trial['completed_four_second_window'] == complete]
        reverse.scatter([r['effort'] * 100 for r in selected],
                        [max(0.0, r['optical_speed_mps']) for r in selected],
                        facecolors='#22688a' if complete else 'white', edgecolors='#22688a', s=39, label=label)
    reverse.axhline(targets['parking_speed_mps'], color='#b66836', linestyle='--', label='0.15 m/s target')
    reverse.set(title='Reverse rolling measurements', xlabel='Fixed Drive/Brake effort (%)',
                ylabel='Optical speed (m/s)', xticks=range(7, 12), xlim=(6.7, 11.3), ylim=(-.006, .227))
    reverse.legend(loc='lower right', frameon=True, fontsize=9)

    speeds = [i / 100 for i in range(15, 141)]
    for acceleration, label, color in ((0, 'Steady request', '#22688a'), (1, 'Accelerating at 1.0 m/s²', '#368376')):
        duties = [100 * (acceleration - model['offset'] - model['speed_gain'] * speed) / model['duty_gain']
                  for speed in speeds]
        forward.plot(speeds, duties, color=color, linewidth=1.7, label=label)
    forward.axhline(40, color='#b66836', linewidth=1.1, linestyle='--', label='22 Nov test cap')
    forward.set(title='Forward feedforward model', xlabel='Requested speed (m/s)', ylabel='Model duty (%)',
                xlim=(.15, 1.4), ylim=(0, 90))
    forward.legend(loc='upper left', frameon=True, fontsize=9)

    if output.suffix.lower() == '.svg':
        svg = StringIO()
        figure.savefig(svg, format='svg', metadata={'Date': None})
        output.write_text('\n'.join(line.rstrip() for line in svg.getvalue().splitlines()) + '\n',
                          encoding='utf-8', newline='\n')
    else:
        figure.savefig(output)
    plt.close(figure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/international-drive-calibration.svg'
    parser.add_argument('output', metavar='FILE', type=Path, nargs='?', default=default)
    render(parser.parse_args().output)
