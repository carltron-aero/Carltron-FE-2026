"""Generate Obstacle Challenge layouts from the WRO 2026 section 8 draw."""
import argparse
import json
from pathlib import Path
import random

from makeSensorCases import comparisons


# Figure 8c, viewed from the outer wall towards the island. Each dot is
# left/middle/right on the card, distance from the outer wall in dm, colour.
# Duplicate cards intentionally occupy separate positions in the deck.
CARDS = (
    "L6G", "L6R", "M6G", "M6R", "R6G", "R6R",
    "L4G", "L4R", "M4G", "M4R", "R6G", "R6R",
    "L4G R6G", "L4G R6R", "L4R R6G", "L4G R6R", "L4R R6G", "L4R R6R",
    "L6G R4G", "L6G R4R", "L6R R4G", "L6G R4R", "L6R R4G", "L6R R4R",
    "L6G R6G", "L6G R6R", "L6R R6G", "L6G R6R", "L6R R6G", "L6R R6R",
    "L4G R4G", "L4G R4R", "L4R R4G", "L4G R4R", "L4R R4G", "L4R R4R",
)
SECTIONS = ("top", "right", "bottom", "left")
GATES = {"L": 0, "M": 50, "R": 100}
COLOURS = {"G": "GREEN", "R": "RED"}


def draw_layout(seed):
    rng = random.Random(seed)
    lone_section = rng.randrange(4)
    lone_colour = rng.choice(("G", "R"))
    excluded = 9 if lone_colour == "G" else 10
    cards = rng.sample([card for card in range(1, 37) if card != excluded], 3)
    parking_section = rng.randrange(4)
    direction = rng.choice(("CLOCK", "COUNTER"))

    # Rotate the entire field to the same bay-at-bottom frame used on the Pi.
    # In the top and left straights the card's right edge corresponds to
    # decreasing world X and Y, respectively.
    dots = [("M4" + lone_colour)] + [CARDS[number-1] for number in cards]
    pillars = []
    for relative, pattern in enumerate(dots):
        section = SECTIONS[(lone_section + relative - parking_section + 2) % 4]
        for along, row, colour in pattern.split():
            gate = GATES[along]
            if section in ("top", "left"):
                gate = 100-gate
            row_cm = 60 if section == "bottom" else 10*int(row)
            pillars.append({"id": f"{section}_{row_cm}_{gate}", "color": COLOURS[colour]})
    return direction, pillars, {
        "loneSignSection": SECTIONS[lone_section],
        "loneSignColour": COLOURS[lone_colour],
        "excludedCard": excluded,
        "cardsClockwise": cards,
        "parkingSection": SECTIONS[parking_section],
    }


def rule_cases(seed, count):
    base = next(comparisons())
    for case_seed in range(seed, seed+count):
        direction, pillars, draw = draw_layout(case_seed)
        witness = pillars[0]
        yield dict(base, id=f"rules-{case_seed}", seed=case_seed, direction=direction,
                   slot=witness["id"], color=witness["color"], pillars=pillars,
                   layoutDraw=draw, stopAtContact=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seed", type=int, default=26112400)
    parser.add_argument("--count", type=int, default=16)
    args = parser.parse_args()
    if args.count < 1:
        parser.error("--count must be positive")
    args.output.write_text(json.dumps(list(rule_cases(args.seed, args.count)), indent=2) + "\n",
                           encoding="utf-8")


if __name__ == "__main__":
    main()
