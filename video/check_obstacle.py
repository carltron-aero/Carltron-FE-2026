"""Recalculate the film's apparent sign heights and check the packaged passing rule."""

import json
import math
from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / 'src/competition/src/prod/robot_core'))
from international_rules import sign_passing_color


EXPECTED_PASS = {'A': 'left', 'B': 'right', 'C': 'left', 'D': 'right', 'E': 'right', 'F': 'left'}


def main():
    record = json.loads((ROOT / 'obstacle-observations.json').read_bytes())
    focal_rows = record['frame_rows'] / (2 * math.tan(math.radians(record['vertical_field_of_view_deg'] / 2)))
    print(f"Selected depth observations from run {record['run']}:")
    for example in record['examples']:
        sign = example['sign']
        span = example['rows'] * example['range_mm'] / focal_rows
        color = sign_passing_color(example['visible_color'], example['nominal_height_mm'],
                                   first_sign=sign == 'A')
        side = {'RED': 'right', 'GREEN': 'left'}[color]
        if side != EXPECTED_PASS[sign]:
            raise ValueError(f'Packaged passing rule differs from film at sign {sign}: {side}')
        print(f"  {sign}: {example['range_mm']:.0f} mm range, {example['rows']} rows, "
              f"{span:.0f} mm apparent height. Nominal setup height: {example['nominal_height_mm']} mm. "
              f"Visible {example['visible_color'].lower()}; rule {color.lower()}; pass {side}.")


if __name__ == '__main__':
    main()
