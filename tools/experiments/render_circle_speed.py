"""Plot the measured speed and applied duty of the v100 circle pilot."""

import argparse
from pathlib import Path

import matplotlib

from journal_results import read_json, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt


def render(outputs):
    verify_exports()
    study = read_json('circle-v100.json')
    time, _, target, duty, _, _ = zip(*study['control_samples'])
    frame_time, _, speed, _ = zip(*study['optical_samples'])
    stop = study['stop']['time_s']
    lap_starts = [lap['window_start_s'] for lap in study['laps']]

    matplotlib.rcParams.update({'font.size': 10, 'svg.hashsalt': 'carltron-circle-v100'})
    figure, (motion, drive) = plt.subplots(2, 1, figsize=(8.8, 4.4), sharex=True)
    figure.subplots_adjust(left=.12, right=.98, top=.84, bottom=.14, hspace=.16)
    for axes in (motion, drive):
        axes.set_axisbelow(True)
        axes.spines[['top', 'right']].set_visible(False)
        axes.grid(axis='y', color='#d9e2e7', linewidth=.7)
        axes.axvspan(lap_starts[-1], stop, color='#f5eee4', zorder=0)
        for start in lap_starts[1:]:
            axes.axvline(start, color='#a8b5bc', linewidth=.8)
        axes.axvline(stop, color='#a14925', linestyle=':', linewidth=1.2)
    for i, (left, right) in enumerate(zip(lap_starts, lap_starts[1:] + [stop], strict=True), 1):
        label = f'Lap {i}' if i < len(lap_starts) else 'Finishing lap'
        motion.text((left + right) / 2, 1.03, label, ha='center', va='bottom',
                    fontsize=9, transform=motion.get_xaxis_transform())

    motion.plot(time, target, color='#526572', linestyle='--', linewidth=1.1, label='Ramped request')
    motion.scatter(frame_time, speed, color='#22688a', s=5, label='Camera, rolling 1 s')
    motion.set(ylabel='Speed (m/s)', ylim=(.5, 2.39))
    motion.legend(loc='lower center', bbox_to_anchor=(.5, 1.15), frameon=False, ncols=2)
    drive.step(time, [100 * value for value in duty], where='post', color='#22688a', linewidth=1.1)
    drive.annotate('Forecast stop', xy=(stop, 84), xytext=(-7, 0), textcoords='offset points',
                   ha='right', va='center', color='#9b4527', fontsize=9)
    drive.set(xlabel='Time from first measurement lap (s)', ylabel='Applied duty (%)',
              ylim=(50, 103), xlim=(0, stop + .14))
    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        figure.savefig(output, dpi=240, metadata=metadata)
    plt.close(figure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/circle-v100-speed.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
