"""Draw two recorded passages through the same speed-limited corner."""

import argparse
from pathlib import Path

import matplotlib

from journal_results import corner_transition_passes, read_json, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt


def render(outputs):
    verify_exports()
    study = read_json('june-corner-transition.json')
    matplotlib.rcParams.update({'font.size': 10, 'axes.titlesize': 11, 'svg.hashsalt': 'carltron-corner-speed'})
    figure = plt.figure(figsize=(9.6, 4.45), layout='constrained')
    grid = figure.add_gridspec(2, 2, width_ratios=(.9, 1.6), height_ratios=(1.3, 1))
    path = figure.add_subplot(grid[:, 0])
    speed = figure.add_subplot(grid[0, 1])
    steering = figure.add_subplot(grid[1, 1], sharex=speed)
    speed_fields = (
        ('nav_speed_ceiling_mps', 'Navigation ceiling', '#6b757c'),
        ('speed_request_mps', 'Speed request', '#236894'),
        ('otos_speed_mps', 'OTOS speed', '#9d542a'),
    )
    styles = (('#176e69', '-'), ('#795686', '--'))
    for (passage, samples, active, _, peak), (colour, dash) in zip(corner_transition_passes(study), styles, strict=True):
        path.plot([row['field_x_m'] for row in samples], [row['field_y_m'] for row in samples],
                  color=colour, alpha=.28, linewidth=1.25, linestyle=dash)
        path.plot([row['field_x_m'] for row in active], [row['field_y_m'] for row in active],
                  color=colour, linewidth=1.75, linestyle=dash, label=f"Lap {passage['lap']}")
        path.scatter(active[0]['field_x_m'], active[0]['field_y_m'], facecolors='white', edgecolors=colour,
                     linewidths=1.25, s=27, zorder=5)
        time = [row['relative_s'] for row in samples]
        for field, label, ink in speed_fields:
            speed.plot(time, [row[field] for row in samples], color=ink, linestyle=dash, linewidth=1.2,
                       drawstyle='steps-post', label=label if passage['lap'] == 2 else None)
        steering.plot(time, [row['steering_request_deg'] for row in samples], color=colour,
                      linestyle=dash, drawstyle='steps-post', linewidth=1.4)
        steering.scatter(peak['relative_s'], peak['steering_request_deg'], color=colour, s=16, zorder=5)
    path.plot([1.5, 1.5, .34], [.12, -1.5, -1.5], color='#9ca8ae', linewidth=1.0)
    path.set(title='Onboard rear-axle path', xlabel='Field X (m)', ylabel='Field Y (m)',
             xlim=(.34, 1.53), ylim=(-1.54, .14), aspect='equal')
    path.legend(frameon=False, loc='upper right')
    for axis in (path, speed, steering):
        axis.spines[['top', 'right']].set_visible(False)
        axis.set_axisbelow(True)
        axis.grid(color='#dbe3e7', linewidth=.7)
    for axis in (speed, steering):
        axis.axvline(0, color='#87939a', linewidth=.85)
        axis.set_xlim(-.36, 1.17)
    speed.set(ylabel='Speed (m/s)', ylim=(.62, 1.16))
    speed.tick_params(labelbottom=False)
    speed.legend(loc='lower center', bbox_to_anchor=(.5, 1), ncol=3, frameon=False, fontsize=9)
    steering.set(xlabel='Time from first active corner cap sample (s)', ylabel='Requested steering (°)')
    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        figure.savefig(output, dpi=220, metadata=metadata)
    plt.close(figure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/june-corner-transition.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
