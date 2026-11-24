"""Plot the logged protection intervals in two matched June Open runs."""

import argparse
from pathlib import Path

import matplotlib

from journal_results import june_open_interventions, read_json, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt


def render(outputs):
    verify_exports()
    study = read_json('june-open-protection.json')
    colors = {'LiDAR brake': '#f1d4c6', 'Reverse': '#eabda9',
              'Creep': '#f6ead8', 'Localisation hold': '#dbe7ef'}
    matplotlib.rcParams.update({'font.size': 10, 'svg.hashsalt': 'carltron-june-open-interventions'})
    figure, axes = plt.subplots(2, 1, figsize=(8.5, 4), sharex=True, sharey=True)
    figure.subplots_adjust(left=.10, right=.98, bottom=.13, top=.90, hspace=.36)
    trials = zip(axes, study['runs'], ('Counterclockwise', 'Clockwise'), strict=True)
    for axis, run, direction in trials:
        times, speeds, *_ = zip(*run['samples'])
        for label, start, end in june_open_interventions(run):
            axis.axvspan(start, end, facecolor=colors[label], zorder=0)
            axis.text((start + end) / 2, .89, label, ha='center', va='top',
                      fontsize=9, color='#314b59', transform=axis.get_xaxis_transform())
        axis.spines[['top', 'right']].set_visible(False)
        axis.axhline(0, color='#76858d', linestyle=':', linewidth=.9)
        axis.plot(times, speeds, color='#206382', linewidth=1.4)
        axis.set_title(f'{direction} · {run["logged_clock_s"][-1]:.2f} s run', loc='left', fontsize=11)
        axis.set(ylim=(-.25, 1.08), yticks=[0, .4, .8], xlim=(15.5, 23.5))
    figure.supylabel('OTOS forward speed (m/s)', x=.015)
    axes[-1].set_xlabel('Elapsed time from run start (s)')
    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        figure.savefig(output, dpi=220, metadata=metadata)
    plt.close(figure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/june-open-interventions.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
