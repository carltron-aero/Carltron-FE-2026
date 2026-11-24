"""Render the measured recording and actuation timing distributions."""

import argparse
from pathlib import Path

import matplotlib

from journal_results import control_timing_intervals, read_json, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt


def cumulative(axis, values, label, colour):
    ordered = sorted(values)
    shares = [100 * index / len(ordered) for index in range(1, len(ordered) + 1)]
    axis.step([0, *ordered], [0, *shares], where='post', label=label,
              color=colour, linewidth=1.7)


def render(outputs):
    verify_exports()
    study = read_json('control-timing.json')
    logging, _, motor_writes = control_timing_intervals(study)
    nominal_ms = 1000 / study['stationary_logging_v30']['scheduled_rate_hz']

    matplotlib.rcParams.update({'font.size': 10, 'axes.titlesize': 11,
                                'svg.hashsalt': 'carltron-control-timing'})
    fig, axes = plt.subplots(1, 3, figsize=(11.5, 3.45), sharey=True, layout='constrained')
    labels = ('Route preview intervals', 'Drive command intervals', 'Motor write completion')
    for axis, title in zip(axes, labels, strict=True):
        axis.set(title=title, ylim=(0, 102), yticks=(0, 25, 50, 75, 100))
        axis.spines[['top', 'right']].set_visible(False)
        axis.set_axisbelow(True)
        axis.grid(color='#dbe3e7', linewidth=.7)

    for axis, signal in zip(axes[:2], ('control_preview', 'drive_command'), strict=True):
        cumulative(axis, logging['legacy'][signal], 'Detailed CSV', '#a25b36')
        cumulative(axis, logging['compact'][signal], 'Compact log', '#176b70')
        axis.axvline(nominal_ms, color='#61717b', linewidth=1, linestyle='--', label='75 Hz schedule')
        axis.set(xlim=(0, 54), xlabel='Start to next start (ms)')

    cumulative(axes[2], motor_writes, 'Driven v96 approach', '#285c86')
    axes[2].set(xlim=(0, 9.6), xlabel='Control tick to write completion (ms)')
    axes[0].set_ylabel('Share of samples (%)')
    for axis in (axes[0], axes[2]):
        axis.legend(loc='lower right', fontsize=9, frameon=False)
    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        fig.savefig(output, dpi=220, metadata=metadata)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/control-timing.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
