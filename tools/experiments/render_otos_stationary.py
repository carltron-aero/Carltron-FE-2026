"""Compare register displacement with the integral of the recorded OTOS velocity."""

import argparse
from pathlib import Path

import matplotlib

from journal_results import otos_stationary_trace, read_json, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt


def render(outputs):
    verify_exports()
    study = read_json('otos-stationary-registers.json')
    times, axes = otos_stationary_trace(study)
    times = [time - times[0] for time in times]
    matplotlib.rcParams.update({'font.size': 10, 'svg.hashsalt': 'carltron-otos-stationary'})
    figure, axis = plt.subplots(figsize=(8.5, 3.1))
    figure.subplots_adjust(left=.11, right=.94, top=.79, bottom=.20)
    axis.spines[['top', 'right']].set_visible(False)
    axis.set_axisbelow(True)
    axis.grid(axis='y', color='#d9e2e7', linewidth=.7)
    axis.plot(times, axes[0][0], color='#495b63', linestyle='--', linewidth=1.1,
              label='X and Y position registers')
    for name, (_, _, integrated), colour in zip(('X', 'Y'), axes, ('#206382', '#9f4825'), strict=True):
        axis.plot(times, integrated, color=colour, linewidth=1.4, label=f'Integrated {name} velocity')
        axis.annotate(f'{integrated[-1]:.1f} mm', (times[-1], integrated[-1]), xytext=(6, 0),
                      textcoords='offset points', va='center', color=colour)
    axis.set(xlabel='Time since first register sample (s)', ylabel='Change from first sample (mm)',
             xlim=(0, 1.13), ylim=(-9.5, .65), xticks=[0, .2, .4, .6, .8, 1.0])
    axis.legend(loc='lower center', bbox_to_anchor=(.5, 1.04), frameon=False, ncols=3)
    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        figure.savefig(output, dpi=220, metadata=metadata)
    plt.close(figure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/otos-stationary-registers.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
