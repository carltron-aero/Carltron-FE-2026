"""Compare four clockwise v90 rolling staging trials on the 80 cm lane."""

import argparse
from pathlib import Path

import matplotlib

from journal_results import clockwise_parking, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt


def render(outputs):
    verify_exports()
    cycles, _ = clockwise_parking()
    selected = [row for row in cycles if 'staging_samples' in row]
    colours = {0.3: '#466279', 0.4: '#22688a', 0.5: '#a14925'}
    matplotlib.rcParams.update({'font.size': 10, 'svg.hashsalt': 'carltron-v90-parking'})
    figure, (speed, duration) = plt.subplots(1, 2, figsize=(8.8, 3.3), width_ratios=(1.45, 1))
    figure.subplots_adjust(left=.10, right=.96, top=.78, bottom=.20, wspace=.44)

    for axes in (speed, duration):
        axes.set_axisbelow(True)
        axes.grid(axis='y', color='#d9e2e7', linewidth=.75)
        axes.spines[['top', 'right']].set_visible(False)
    for row in selected:
        target = row['staging_speed_mps']
        colour = colours[target]
        style = '--' if row['cycle'] == 11 else '-'
        readings = row['staging_samples']
        speed.plot([1000 * sample['remaining_m'] for sample in readings],
                   [sample['otos_mps'] for sample in readings], color=colour, linewidth=1.25,
                   linestyle=style, label=f"{target:.2f} m/s · trial {row['cycle']}")
        duration.scatter(target, row['time_from_lane_stop_to_stage_s'], color=colour,
                         marker='o' if row['cycle'] != 11 else 's', s=30, zorder=3)

    speed.axvline(60, color='#8496a1', linestyle=':', linewidth=1)
    speed.text(65, .04, '60 mm terminal zone', color='#465762', fontsize=9, ha='right')
    speed.set(xlim=(525, 0), ylim=(0, .52), xlabel='Distance remaining in staging (mm)',
              ylabel='OTOS speed (m/s)')
    duration.set(xlim=(.268, .532), ylim=(3.3, 4.3), xticks=(.3, .4, .5),
                 xlabel='Staging speed setting (m/s)', ylabel='Lane stop to staging (s)')
    speed.legend(loc='lower left', bbox_to_anchor=(-.015, 1.055), ncols=2, frameon=False,
                 fontsize=9.2, columnspacing=1.3)
    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        figure.savefig(output, dpi=240, metadata=metadata)
    plt.close(figure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/parking-staging-v90.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
