"""Section occupancy constraints from WRO 2026 Figure 8c.

Use explicit observed-empty evidence only after sensor coverage has been
qualified. A missing LiDAR return alone supplies no such observation.
"""

from dataclasses import dataclass
from itertools import product


SLOTS = tuple(product((40, 60), (0, 50, 100)))
LAYOUTS = tuple(frozenset((slot,)) for slot in SLOTS) + tuple(
    frozenset(((a, 0), (b, 100))) for a, b in product((40, 60), repeat=2))
START_LAYOUTS = tuple(layout for layout in LAYOUTS if all(row == 60 for row, _ in layout))
HEIGHTS = {50, 100, 150}


@dataclass(frozen=True)
class Sign:
    colour: str | None = None
    height_mm: int | None = None

    def passing_colour(self, *, surprise=False):
        if self.colour not in ('red','green'):
            return None
        if not surprise:
            return self.colour
        if self.height_mm not in HEIGHTS:
            return None
        if self.height_mm == 100:
            return self.colour
        return {'red':'green','green':'red'}[self.colour]


def assess(occupied, confirmed_empty=(), *, starting_section=False, surprise=False):
    """Return the layouts consistent with qualified observations and any unresolved decisions."""
    empty = frozenset(confirmed_empty)
    layouts = START_LAYOUTS if starting_section else LAYOUTS
    candidates = tuple(layout for layout in layouts if occupied.keys() <= layout and empty.isdisjoint(layout))
    modified = sum(sign.height_mm in (50,150) for sign in occupied.values())
    if not candidates or modified > int(surprise):
        return dict(state='conflict', layouts=(), unresolved_slots=(), passing_colours={})
    possible = frozenset.union(*candidates)
    colours = {slot: sign.passing_colour(surprise=surprise) for slot,sign in occupied.items()}
    unresolved = tuple(sorted(slot for slot in possible if not colours.get(slot)))
    complete = len(candidates)==1 and not unresolved
    return dict(state='ready' if complete else 'needs_view', layouts=candidates,
                unresolved_slots=unresolved, passing_colours=colours)
