"""Show the v98 Open route and the planned pose with the smallest body-to-island clearance."""

import argparse
from pathlib import Path

import matplotlib

from journal_results import closest_body_island, open_route_clearances, project_parking_outline, read_json, verify_exports

matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.patches import Polygon, Rectangle


def render(outputs):
    verify_exports()
    study = read_json('v98-open-route.json')
    poses = study['directions']['CLOCK']
    gaps = list(open_route_clearances(study, poses))
    index = min(range(len(poses)), key=lambda i: gaps[i][0])
    inner = study['inner_half_width_m']
    outer = study['outer_half_width_m']
    outline = project_parking_outline(study['body_outline_m'], poses[index])
    route_x, route_y, _ = zip(*poses)
    body_point, island_point = closest_body_island(outline, inner)

    matplotlib.rcParams.update({'font.size': 10, 'svg.hashsalt': 'carltron-v98-open-clearance'})
    figure, (field, detail) = plt.subplots(1, 2, figsize=(8.6, 4.0))
    figure.subplots_adjust(left=.09, right=.96, top=.9, bottom=.15, wspace=.34)
    for axis in (field, detail):
        axis.set_aspect('equal')
        axis.add_patch(Rectangle((-inner, -inner), 2 * inner, 2 * inner,
                                 facecolor='#e2e8eb', edgecolor='#687984'))
        axis.plot(route_x, route_y, color='#206382', linewidth=1.3)
        axis.scatter(route_x[index], route_y[index], color='#9f4825', s=23, zorder=4)
        axis.set(xlabel='Field X (m)', ylabel='Field Y (m)')
    field.add_patch(Rectangle((-outer, -outer), 2 * outer, 2 * outer,
                              fill=False, edgecolor='#687984', linewidth=1.1))
    field.set(xlim=(-1.57, 1.57), ylim=(-1.57, 1.57), title='Clockwise rear-axle path')
    xs, ys = zip(*outline, body_point, island_point)
    detail.set(xlim=(min(xs) - .09, max(xs) + .07), ylim=(min(ys) - .09, max(ys) + .07),
               title='Closest body and island points')
    detail.add_patch(Polygon(outline, facecolor='#b9d6e4', edgecolor='#206382', linewidth=1.2, zorder=2))
    detail.plot(*zip(island_point, body_point), color='#9f4825', linewidth=1.6, marker='.', zorder=4)
    detail.annotate(f'{1000 * gaps[index][0]:.1f} mm', xy=body_point, xytext=(18, -28),
                    textcoords='offset points', color='#9f4825',
                    arrowprops={'arrowstyle': '-', 'color': '#9f4825', 'linewidth': .8})
    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        figure.savefig(output, dpi=220, metadata=metadata)
        if metadata is not None:
            lines = output.read_text(encoding='utf-8').splitlines()
            output.write_text(''.join(line.rstrip() + '\n' for line in lines), encoding='utf-8', newline='\n')
    plt.close(figure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/v98-open-clearance.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
