"""Plot the stored June feedforward curve and the duty-sweep segments behind it."""

import argparse
from pathlib import Path

import matplotlib

from journal_results import read_csv, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt


def render(outputs):
    verify_exports()
    curve = read_csv('june-duty-speed-curve.csv')
    segments = read_csv('june-duty-sweep-segments.csv')
    fitted = [(float(row['duty_cycle_percent']), float(row['measured_speed_cm_s']) / 100)
              for row in curve if float(row['duty_cycle_percent']) >= 57]
    matplotlib.rcParams.update({'font.size': 10, 'svg.hashsalt': 'carltron-june-duty'})
    figure, (full, detail) = plt.subplots(1, 2, figsize=(8.8, 3.05), width_ratios=(1.55, 1))
    figure.subplots_adjust(left=.09, right=.975, top=.79, bottom=.20, wspace=.30)

    for axes in (full, detail):
        axes.set_axisbelow(True)
        axes.grid(axis='y', color='#d9e2e7', linewidth=.75)
        axes.spines[['top', 'right']].set_visible(False)
        axes.plot(*zip(*fitted), color='#253746', linewidth=1.25, label='Stored feedforward curve')
        for source, marker, colour, label in (
            ('low_battery_scaled', 'o', '#23658c', 'Reduced charge, scaled'),
            ('full_battery', 'D', '#a14925', 'Full charge, direct'),
        ):
            points = [row for row in segments if row['source_class'].startswith(source)]
            x = [100 * float(row['duty']) for row in points]
            y = [float(row['speed_median_mps']) for row in points]
            low = [speed - float(row['speed_p10_mps']) for row, speed in zip(points, y)]
            high = [float(row['speed_p90_mps']) - speed for row, speed in zip(points, y)]
            axes.errorbar(x, y, yerr=(low, high), fmt=marker, markersize=3.4, mfc='white',
                          color=colour, elinewidth=.8, capsize=1.4, label=label)

    full.set(xlim=(51, 101), ylim=(-.025, 1.0), ylabel='Forward speed (m/s)',
             xticks=(52, 60, 70, 80, 90, 100))
    detail.set(xlim=(51.5, 62.5), ylim=(-.006, .172),
               xticks=(52, 54, 56, 58, 60, 62), yticks=(0, .04, .08, .12, .16))
    detail.set_title('Low-duty detail', loc='left', fontsize=10, pad=5)
    detail.annotate('57% · 9 samples', (57, .0528), (53, .102), fontsize=9,
                    arrowprops={'arrowstyle': '-', 'color': '#55646e', 'linewidth': .8})
    figure.supxlabel('PWM duty (%)', y=.045, fontsize=10)
    full.legend(loc='lower left', bbox_to_anchor=(-.015, 1.04), ncols=3,
                frameon=False, fontsize=9.5, columnspacing=1.65)
    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        figure.savefig(output, dpi=240, metadata=metadata)
    plt.close(figure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/june-duty-speed-curve.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
