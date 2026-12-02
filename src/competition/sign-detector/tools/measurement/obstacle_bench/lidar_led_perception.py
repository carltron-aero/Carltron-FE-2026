"""Experimental gate pruning and width-first, depth-only height inference."""

import numpy as np

from depth_height_templates import rectangle_entries
from score_survey_frames import depth_projection, rotation
from survey_floor_contrast import floor_contrast
from survey_perception_models import LENS_HEIGHT, U, V, decode, dynamic_floor


class GatePruning:
    def __init__(self, targets):
        self.sites = tuple((site.split('_')[0], int(site.rsplit('_', 1)[1])) for site in targets)

    def excluded(self, tracks):
        confirmed = {}
        for i, track in enumerate(tracks):
            if track.lidar_seen:
                section, gate = self.sites[i]
                confirmed.setdefault(section, []).append((gate, i))
        blocked = set()
        for i, (section, gate) in enumerate(self.sites):
            hits = confirmed.get(section, ())
            gates = dict(hits)
            # Reopen on inconsistent confirmations, including two in the same gate.
            if len(gates) != len(hits) or (50 in gates and len(gates) > 1):
                continue
            if (gate in gates and gates[gate] != i) or (50 in gates and gate != 50) or (hits and gate == 50 and 50 not in gates):
                blocked.add(i)
        return blocked


class BandFloor:
    def __init__(self, fixed):
        self.fixed = fixed
        self.planes = {}
        self.next_fit = {}

    def sample(self, run, side, index, now, metrics):
        codes = run.depth_codes(side, index)
        turn, nominal = run.floors[side]
        if not self.fixed and now >= self.next_fit.get(side, -np.inf):
            self.next_fit[side] = now+.50
            metrics['floor_fit_trials'] += 1
            if fit := dynamic_floor(codes, turn, nominal):
                current = np.asarray(self.planes.get(side, nominal['coefficients']))
                if np.max(abs(current-fit['coefficients'])) <= .009:
                    self.planes[side] = .75*current+.25*np.asarray(fit['coefficients'])
                    metrics['floor_fit_updates'] += 1
        return np.rot90(codes[0],turn), self.planes.get(side, nominal['coefficients']), 'band floor'


class WidthBandFrame:
    """Decode once, then index lower-face returns in a narrow physical band."""
    def __init__(self, codes, floor, pose, side, island):
        self.codes = codes
        pitch, roll = floor
        self.axial = decode(codes, axial=True)
        self.vertical = V-pitch-roll*U
        self.height = LENS_HEIGHT+self.axial*self.vertical
        self.valid = (codes > 0) & (codes < 255)
        self.lower_rows, self.lower_columns = np.nonzero(self.valid & (self.height >= .008) & (self.height <= .052))
        self.lower_axial = self.axial[self.lower_rows, self.lower_columns]
        self.lower_lateral = self.lower_axial*U[self.lower_rows, self.lower_columns]
        _, _, mount, yaw = depth_projection(pose, pose[0], side)
        self.origin = pose[0]+mount@rotation(pose[1])
        self.heading = pose[1]+yaw
        rays = np.column_stack((np.ones(100), U[0]))@rotation(self.heading)
        self.wall = rectangle_entries(self.origin, rays, np.asarray(island[:2])-.005, np.asarray(island[2:])+.005)

    def observe(self, forward, lateral, goal, slots):
        if not .42 <= forward <= 2.10 or abs(lateral) > .66*forward+.045:
            return None
        # Start the width search with measured 8–52 mm returns within 20 cm.
        local = (self.lower_axial-forward)**2+(self.lower_lateral-lateral)**2 <= .20**2
        columns = self.lower_columns[local]
        if columns.size < 5:
            return None
        counts = np.bincount(columns,minlength=100)
        supported = np.flatnonzero(counts)
        groups = np.split(supported, np.flatnonzero(np.diff(supported) > 1)+1)
        best = None
        for group in groups:
            if group.size < 2 or counts[group].sum() < 5:
                continue
            selected = local & (self.lower_columns >= group[0]) & (self.lower_columns <= group[-1])
            ranges = self.lower_axial[selected]
            depth = float(np.median(ranges))
            if not .018 <= group.size*depth/86.6 <= .098 or np.ptp(ranges) > .105:
                continue
            if np.ptp(self.lower_rows[selected]) < 1 or np.all(self.wall[group] < depth+.025):
                continue
            face_lateral = depth*float(np.median(U[0,group]))
            score = min(14,len(ranges))-.060*1000*abs(depth-forward)-.080*1000*abs(face_lateral-lateral)
            if best is None or score > best[0]:
                best = score, group, depth, face_lateral
        if best is None:
            return None
        _, group, depth, face_lateral = best
        face = self.origin+np.array([depth,face_lateral])@rotation(self.heading)
        offset = np.linalg.norm(face-goal)
        nearest = np.linalg.norm(slots-face,axis=1)
        if offset > .13 or nearest.min() < offset-.008:
            return None
        # Follow the measured width. Upper candidates get the full 25 cm ROI.
        x = slice(group[0],group[-1]+1)
        z = self.axial[:,x]
        h = self.height[:,x]
        valid = self.valid[:,x]
        local = ((z-forward)**2+(z*U[:,x]-lateral)**2 <= .25**2)
        usable = valid & local & (z >= depth-.075) & (z <= depth+.090) & (h >= .006) & (h <= .18)
        rows = np.flatnonzero(usable.sum(axis=1) >= max(2, int(np.ceil(.35*group.size))))
        if rows.size < 2:
            return face, bool(offset <= .095), None, False
        breaks = np.flatnonzero(np.diff(rows) > 2)
        rows = rows[breaks[-1]+1:] if breaks.size else rows
        edge_rows = rows[:2]
        edge = usable[edge_rows[0]]
        top = np.median(h[edge_rows[0],edge])+depth/(2*86.6)
        floor_height = LENS_HEIGHT+depth*self.vertical[:,x]
        label = None
        if rows.size >= 2 and top > .119 and (usable & (h >= .112)).sum() >= 4:
            label = 150
        elif rows.size >= 2:
            clears = (floor_height > top+.009) & (floor_height < top+.041)
            behind = (valid & (z >= depth+.10)) | (self.codes[:,x] == 255)
            separated = (clears & behind).any(axis=0).sum() >= 2
            if separated:
                if .032 <= top <= .067:
                    label = 50
                elif .083 <= top <= .116:
                    label = 100
        return face, bool(offset <= .095), label, label is not None


def lower_rgb_colour(run, index, pose, goal):
    report = floor_contrast(run.image(index)[0], run.lens, pose, goal, run.field_size, run.island,
                            local_white=run.rgb_alignment is not None, maximum_range_m=2.15, colour_only=True)
    if report.get('colour') and abs(report.get('offset_mm', np.inf)) <= 45:
        return report['colour']
