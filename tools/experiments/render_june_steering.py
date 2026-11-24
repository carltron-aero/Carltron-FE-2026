"""Plot requested, queued and applied steering around the June gate lock."""

import argparse
from pathlib import Path

import matplotlib

from journal_results import read_json, steering_delivery, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt


def render(outputs):
    verify_exports()
    run = read_json('obstacle-decision-june.json')
    steering_delivery(run)
    delivery = run['steering_delivery']
    samples = delivery['samples']
    trim = delivery['config']['trim_norm']
    lock = run['gate_lock']['time_s']
    elapsed = [1000 * (row['time_s'] - lock) for row in samples]
    requested = [row['request_norm'] + trim for row in samples]

    matplotlib.rcParams.update({'font.size': 10, 'svg.hashsalt': 'carltron-june-steering'})
    figure, axes = plt.subplots(figsize=(8.7, 3.25))
    figure.subplots_adjust(left=.13, right=.97, top=.82, bottom=.20)
    axes.set_axisbelow(True)
    axes.grid(axis='y', color='#d9e2e7', linewidth=.75)
    axes.spines[['top', 'right']].set_visible(False)
    axes.axvline(0, color='#778892', linewidth=.9, linestyle=':', zorder=1)
    axes.text(2.5, -.0564, 'Gate lock', va='top', color='#465762', fontsize=9)
    axes.plot(elapsed, requested, drawstyle='steps-post', linestyle='--', color='#414d55', marker='o',
              markersize=3.5, mfc='white', linewidth=1.2, label='Request + trim (computed)')
    axes.step(elapsed, [row['queued_norm'] for row in samples], where='post',
              linewidth=1.4, color='#a14925', label='Queued target (logged)')
    axes.step(elapsed, [row['applied_norm'] for row in samples], where='post', linewidth=1.55,
              color='#23658c', linestyle='-.', label='Applied PWM target (logged)')
    axes.set(xlabel='Time relative to gate lock (ms)', ylabel='Normalised steering',
             xlim=(-54, 97), ylim=(-.081, -.055), yticks=(-.08, -.075, -.07, -.065, -.06, -.055))
    axes.legend(loc='lower left', bbox_to_anchor=(-.01, 1.025), ncols=3, frameon=False,
                fontsize=9.5, columnspacing=1.3, handlelength=2.4)
    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        figure.savefig(output, dpi=240, metadata=metadata)
    plt.close(figure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/june-steering-delivery.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
