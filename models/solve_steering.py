"""Calculate the second wheel angle from the archived steering geometry."""

import argparse
import json
import math
from pathlib import Path


def linked_angle(angle_a_deg, geometry):
    angle_a = math.radians(angle_a_deg)
    pivot_a, pivot_b = geometry['kingpins_mm']
    anchor_a, anchor_b = geometry['neutral_anchors_mm']
    arm_x, arm_y = (anchor_a[axis] - pivot_a[axis] for axis in range(2))
    cos_a, sin_a = math.cos(angle_a), math.sin(angle_a)
    dx = pivot_a[0] + cos_a * arm_x - sin_a * arm_y - pivot_b[0]
    dy = pivot_a[1] + sin_a * arm_x + cos_a * arm_y - pivot_b[1]

    arm_b = (anchor_b[0] - pivot_b[0], anchor_b[1] - pivot_b[1])
    arm_length = math.hypot(*arm_b)
    distance = math.hypot(dx, dy)
    rod_length = geometry['tie_rod_length_mm']
    offset = math.acos((distance**2 + arm_length**2 - rod_length**2) / (2 * distance * arm_length))
    centre = math.atan2(dy, dx) - math.atan2(arm_b[1], arm_b[0])
    roots = [math.remainder(centre + offset, math.tau), math.remainder(centre - offset, math.tau)]
    return math.degrees(min(roots, key=lambda angle_b: abs(angle_b - angle_a)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('angle_a_deg', type=float, help='Side A wheel angle between -30 and 30 degrees')
    args = parser.parse_args()
    if not -30 <= args.angle_a_deg <= 30:
        parser.error('angle_a_deg must be between -30 and 30 degrees')
    geometry = json.loads(Path(__file__).with_name('steering-geometry.json').read_text(encoding='utf-8'))
    print(f'Side B wheel angle {linked_angle(args.angle_a_deg, geometry):.2f} degrees')


if __name__ == '__main__':
    main()
