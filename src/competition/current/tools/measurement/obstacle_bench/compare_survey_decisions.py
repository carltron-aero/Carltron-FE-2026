"""Compare persistent sensor evidence per visible approach."""

import argparse
from collections import Counter, defaultdict, deque
import json
from pathlib import Path


HEIGHTS = {50:"short", 100:"standard", 150:"tall"}


def evidence(row):
    rgb = row["grounded_rgb_class"]
    colour = row["colour"]
    depth = {view["height_class"] for view in row.get("tof_dynamic", row["tof"]).values()
             if view.get("height_class")}
    plane = (row["lidar"] or {}).get("action")
    return rgb, colour, next(iter(depth)) if len(depth) == 1 else None, plane


def depth_sources(row, label, model):
    stamps = row.get("depth_received_s")
    if stamps is None:  # Older score files predate source timestamps.
        return {(None, row["robot_s"])}
    return {(side, stamps[side]) for side, view in model.items()
            if side in stamps and view.get("height_class") == label}


def candidate(rows):
    rgb, colours, depth, lidar = (Counter() for _ in range(4))
    seen_depth = set()
    seen_scans = set()
    for row in rows:
        rgb_class, colour, depth_class, plane = evidence(row)
        rgb[rgb_class] += 1
        colours[colour] += 1
        sources = ({(depth_class, source) for source in depth_sources(row, depth_class, row.get("tof_dynamic", row["tof"]))}
                   if depth_class else set())
        if sources - seen_depth:
            depth[depth_class] += 1
        seen_depth.update(sources)
        scan = row.get("sweep_midpoint_s", row["robot_s"])
        if plane and (scan, plane) not in seen_scans:
            lidar[plane] += 1
            seen_scans.add((scan, plane))
    colour = next((label for label in ("red","green") if colours[label]>=2 and
                   colours["green" if label=="red" else "red"]==0), None)
    if colour is None:
        return None
    short = depth["short"]>=2 and lidar["clear_plane"]>=2 and lidar["occupied_plane"]==0
    if short and rgb["standard"]+rgb["tall"]==0 and depth["standard"]+depth["tall"]==0:
        return colour,"short","depth_and_clearing_rays"
    for label in ("standard","tall"):
        other = "standard" if label=="tall" else "tall"
        if (rgb[label]>=2 and depth[label]>=2 and lidar["occupied_plane"]>=2
                and rgb[other]+depth[other]+rgb["short"]+depth["short"]==0):
            return colour,label,"rgb_depth_and_occupied_plane"
    return None


def approach(slot, rows):
    pending = deque()
    direct = None
    decision = None
    def ready(row):
        return row.get("inputs_ready_s", row["robot_s"])

    for row in sorted(rows, key=ready):
        at_s = ready(row)
        while pending and at_s-ready(pending[0])>.65:
            pending.popleft()
        pending.append(row)
        vote = (row["colour"],row["agreement"])
        if direct is None and all(vote):
            seen = set()
            count = 0
            for prior in pending:
                if (prior["colour"], prior["agreement"]) == vote:
                    sources = depth_sources(prior, vote[1], prior["tof"])
                    count += bool(sources - seen)
                    seen.update(sources)
            if count >= 2:
                direct = dict(colour=vote[0],height=vote[1], range_m=row["range_m"],
                              mode=row["mode"], at_s=at_s, frame_s=row["robot_s"])
        if decision is None and (match := candidate(pending)):
            decision = dict(colour=match[0],height=match[1],reason=match[2],range_m=row["range_m"],
                            mode=row["mode"],at_s=at_s,frame_s=row["robot_s"])
    end = rows[-1]
    return dict(slot=slot, sign=end["sign"], truth_colour=end["expected_colour"], truth_height=HEIGHTS.get(end["height_mm"]),
                opportunities=len(rows), direct=direct, candidate=decision)


def prepared_observations(path, full_face_fallback=False, depth_row_fallback=False, tall_face_floor_mm=None,
                          depth_profile=None):
    if depth_profile is not None:
        from compare_depth_profiles import profile_height
    data = json.loads(path.read_bytes())
    for row in data["observations"]:
        if full_face_fallback and not row["grounded_rgb_class"]:
            row["grounded_rgb_class"] = row["rgb_face"].get("height_class")
        if depth_row_fallback or tall_face_floor_mm is not None or depth_profile is not None:
            for side, view in row["tof_dynamic"].items():
                if not view or view.get("height_class"):
                    continue
                if depth_row_fallback:
                    view["height_class"] = view.get("row_height_class")
                if tall_face_floor_mm is not None and not view.get("height_class"):
                    top, projected = view["top_mm"], view["row_top_mm"]
                    if (min(top, projected) >= tall_face_floor_mm
                            and abs(top-projected) <= 18 and view["background_above"] >= .70):
                        view["height_class"] = "tall"
                if depth_profile is not None and not view.get("height_class"):
                    view["height_class"] = HEIGHTS.get(profile_height(row, side, view, depth_profile))
        yield row


def grouped_observations(observations):
    by_slot = defaultdict(list)
    for row in observations:
        group = by_slot[row["slot"]]
        if group and row["robot_s"]-group[-1]["robot_s"]>.85:
            yield group
            group = by_slot[row["slot"]] = []
        group.append(row)
    yield from by_slot.values()


def compare(path, full_face_fallback=False, depth_row_fallback=False, tall_face_floor_mm=None,
            depth_profile=None):
    rows = prepared_observations(path, full_face_fallback, depth_row_fallback, tall_face_floor_mm, depth_profile)
    encounters = [approach(group[-1]["slot"], group) for group in grouped_observations(rows)]
    counts = defaultdict(Counter)
    for item in encounters:
        for name in ("direct","candidate"):
            decision = item[name]
            outcome = ("unresolved" if not decision else "correct" if
                       (decision["colour"],decision["height"])==(item["truth_colour"],item["truth_height"]) else "wrong")
            counts["occupied" if item["sign"] else "empty"][f"{name}_{outcome}"]+=1
    return dict(data=path.name, counts=counts, encounters=encounters)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs",nargs="+",type=Path)
    parser.add_argument("--output",required=True,type=Path)
    parser.add_argument("--full-face-fallback", action="store_true",
                        help="Use the RGB full-face class when the projected strip abstains.")
    parser.add_argument("--depth-row-fallback", action="store_true",
                        help="Use the supported ToF top row when the full depth profile abstains.")
    parser.add_argument("--tall-face-floor-mm", type=float,
                        help="Replay a separate tall hypothesis using two depth top estimates and clear background above.")
    parser.add_argument("--depth-profile", type=Path,
                        help="Replay class-dependent depth evidence fitted on separate stationary takes.")
    args = parser.parse_args()
    profiles = ({int(key): value for key, value in json.loads(args.depth_profile.read_bytes())["profiles"].items()}
                if args.depth_profile else None)
    results = [compare(path, args.full_face_fallback, args.depth_row_fallback, args.tall_face_floor_mm, profiles)
               for path in args.inputs]
    args.output.write_text(json.dumps(results,indent=2)+"\n",encoding="utf-8")
