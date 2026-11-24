"""Plot recorded optical lap trajectories and one matched straight from v67."""

import argparse
from pathlib import Path

import matplotlib

from journal_results import pursuit_yaw_residual, read_json, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.patches import Rectangle


def render(outputs):
    verify_exports()
    study = read_json('pursuit-feedback-lead.json')
    laps = [lap for lap in study['laps'] if lap['requested_speed_mps'] == 1.6]
    colors = {40: '#007e75', 100: '#ab5629'}
    matplotlib.rcParams.update({'font.size': 9, 'svg.hashsalt': 'carltron-pursuit-feedback-lead'})
    figure = plt.figure(figsize=(8.6, 3.55), layout='constrained')
    grid = figure.add_gridspec(2, 2, width_ratios=(1, 1.35))
    field = figure.add_subplot(grid[:, 0])
    steering = figure.add_subplot(grid[0, 1])
    yaw = figure.add_subplot(grid[1, 1], sharex=steering)

    field.add_patch(Rectangle((0, 0), 3, 3, fill=False, edgecolor='#829097', linewidth=.9))
    field.add_patch(Rectangle((1, 1), 1, 1, facecolor='#e7ecee', edgecolor='#829097', linewidth=.8))
    field.plot(*zip(*study['route_xy_m']), linestyle='--', color='#626c72', linewidth=1.1,
               label='Reference path', zorder=1)
    field.set(aspect='equal', xlim=(-.06, 3.06), ylim=(-.06, 3.06), xticks=range(4), yticks=range(4),
              xlabel='Field X (m)', ylabel='Field Y (m)', title='Measured rear-axle paths')

    for lap in sorted(laps, key=lambda record: -record['prediction_ms']):
        lead = lap['prediction_ms']
        label = f'{lead} ms'
        _, x, y, _, _, _ = zip(*lap['optical'])
        marker = 'o' if lead == 40 else 'x'
        field.scatter(x, y, s=5, linewidths=.7, color=colors[lead], marker=marker, label=label, zorder=2)

        samples = next(straight['samples'] for straight in lap['straights'] if straight['side'] == 4)
        time, commands, _ = zip(*samples)
        style = '-' if lead == 40 else '--'
        steering.step(time, commands, where='post', color=colors[lead], linestyle=style, linewidth=1.25)
        yaw.plot(time, pursuit_yaw_residual(samples), color=colors[lead], linestyle=style,
                 marker=marker, markersize=2.4, linewidth=1.1)

    field.legend(loc='center', frameon=False, fontsize=8, handlelength=2.0)
    steering.set(ylabel='Steering command\n(normalised)', title='Matched straight 4')
    steering.tick_params(labelbottom=False)
    yaw.set(xlabel='Time from straight window start (s)', ylabel='Detrended yaw rate\n(°/s)', xlim=(0, .51))
    for axes in (steering, yaw):
        axes.set_axisbelow(True)
        axes.spines[['top', 'right']].set_visible(False)
        axes.grid(axis='y', color='#dce4e8', linewidth=.65)
    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        figure.savefig(output, dpi=220, metadata=metadata)
    plt.close(figure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/pursuit-feedback-lead.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
