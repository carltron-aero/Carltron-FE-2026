"""Reconstruct the sampled pixels for the first logged query in the June pillar example."""

import argparse
from pathlib import Path

import matplotlib
import numpy as np

from journal_results import (
    JUNE_CAMERA_CENTRE, JUNE_CAMERA_CROP_PX, JUNE_CAMERA_RADII, pillar_camera_ring,
    pillar_camera_sector, read_json, verify_exports,
)

matplotlib.use('Agg')
from matplotlib import pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Circle, Rectangle


def render(outputs):
    verify_exports()
    query = read_json('obstacle-decision-june.json')['colour_queries'][0]
    ring = pillar_camera_ring()
    sector = pillar_camera_sector(ring, query['camera_ring_deg'], query['sector_width_deg'])
    if len(sector) != query['sector_pixels']:
        raise ValueError('Reconstructed mask differs from the logged pixel count')

    xs, ys = zip(*sector)
    x0, x1 = min(xs) - 4, max(xs) + 4
    y0, y1 = min(ys) - 4, max(ys) + 4
    mask = np.zeros((y1 - y0 + 1, x1 - x0 + 1), dtype=np.uint8)
    for x, y, _ in ring:
        if x0 <= x <= x1 and y0 <= y <= y1:
            mask[y - y0, x - x0] = 1
    for x, y in sector:
        mask[y - y0, x - x0] = 2

    matplotlib.rcParams.update({'font.size': 10, 'svg.hashsalt': 'carltron-june-camera'})
    figure, (full, detail) = plt.subplots(1, 2, figsize=(8.8, 3.15), width_ratios=(1, 1.15))
    figure.subplots_adjust(left=.075, right=.965, top=.82, bottom=.18, wspace=.26)
    colour = '#1a6485'
    centre_x, centre_y = JUNE_CAMERA_CENTRE
    radius = sum(JUNE_CAMERA_RADII) / 2
    full.add_patch(Circle((centre_x, centre_y), radius, fill=False, color='#a4b2bb', linewidth=1.15))
    full.plot((centre_x, sum(xs) / len(xs)), (centre_y, sum(ys) / len(ys)), color=colour, linewidth=1.35)
    full.scatter((centre_x,), (centre_y,), s=14, color='#1e3340')
    full.add_patch(Rectangle((x0 - .5, y0 - .5), x1 - x0 + 1, y1 - y0 + 1,
                             fill=False, color=colour, linewidth=1.4, zorder=3))
    for x, y, angle in ((centre_x, 993, '0°'), (133, centre_y, '90°'),
                        (centre_x, 100, '180°'), (977, centre_y, '270°')):
        full.text(x, y, angle, ha='center', va='center', color='#465762', fontsize=9)
    full.text(280, 624, f"{query['camera_ring_deg']:.2f}°", color=colour, ha='center')
    full.set(xlim=(0, JUNE_CAMERA_CROP_PX), ylim=(JUNE_CAMERA_CROP_PX, 0), xticks=(), yticks=())
    full.set_aspect('equal')
    full.set_title('1100 × 1100 camera crop')
    for spine in full.spines.values():
        spine.set_color('#b4c0c8')

    detail.imshow(mask, extent=(x0 - .5, x1 + .5, y1 + .5, y0 - .5), interpolation='none',
                  cmap=ListedColormap(('#ffffff', '#cbd5dd', colour)), vmin=0, vmax=2)
    detail.set(xlabel='Column (px)', ylabel='Row (px)')
    detail.set_title(f"{query['sector_width_deg']:.2f}° sector · {len(sector)} sampled pixels")
    detail.set_xticks(range((x0 + 4) // 5 * 5, x1 + 1, 5))
    detail.set_yticks(range((y0 + 4) // 5 * 5, y1 + 1, 5))
    for spine in detail.spines.values():
        spine.set_color('#b4c0c8')

    for output in outputs:
        metadata = {'Date': None} if output.suffix.lower() == '.svg' else None
        figure.savefig(output, dpi=240, metadata=metadata)
    plt.close(figure)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    default = Path(__file__).resolve().parents[2] / 'docs/figures/june-camera-sector.svg'
    parser.add_argument('outputs', metavar='FILE', type=Path, nargs='*', default=[default])
    render(parser.parse_args().outputs)
