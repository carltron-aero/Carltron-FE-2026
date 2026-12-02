"""Verify and score a matched stationary obstacle-bench series from original bytes."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import sys
import tarfile

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from analyze_obstacle_height import fit_floor, lidar_slot_vote, rotation, target_read, LIDAR_OFFSET
from score_obstacle_holds import LENS, local_chroma, cv2, projected_columns, near_face
from sign_height_observation import estimate, HEIGHTS, height_class, sample_colours, top_edges
from laserscan_cdr import decode_laserscan
from native_colour import bgr_from_yuv420, planes_from_buffer

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "depth_bench"))
from sen0581 import Parser


BASE_HEIGHTS = np.arange(-.030, .0451, .0025)


def read_take(folder):
    request = json.loads((folder/"request.json").read_bytes())
    result = json.loads((folder/"result.json").read_bytes())
    optics = [json.loads(line) for line in (folder/"optical-poses.jsonl").read_bytes().splitlines()]
    clock_file = folder/"clock-events.jsonl"
    events = [json.loads(line) for line in clock_file.read_bytes().splitlines()] if clock_file.is_file() else []
    with tarfile.open(folder/"robot.tar") as archive:
        report = json.load(archive.extractfile("capture.json"))
        if report != result["robot"] or not report["motor_check_unchanged"]:
            raise ValueError(f"{folder.name} inconsistent Pi receipt")
        if report["start_ns"] is not None and not {"window","window_end"} <= {row["event"] for row in events}:
            raise ValueError(f"{folder.name} missing capture clock events")
        if sorted(archive.getnames()) != sorted(["capture.json", *report["files"]]):
            raise ValueError(f"{folder.name} unexpected member")
        for name, evidence in report["files"].items():
            with archive.extractfile(name) as stream:
                if (archive.getmember(name).size != evidence["bytes"]
                        or hashlib.file_digest(stream,"sha256").hexdigest() != evidence["sha256"]):
                    raise ValueError(f"{folder.name} verification failed for {name}")
        for stream_name, report_stream in report["streams"].items():
            rows = list(map(json.loads, archive.extractfile(stream_name+".jsonl")))
            ordered = all(a["received_monotonic_ns"] <= b["received_monotonic_ns"] for a,b in zip(rows,rows[1:]))
            if (len(rows) != report_stream["frames"] or not ordered
                    or (rows[0]["received_monotonic_ns"] if rows else None) != report_stream["first_ns"]
                    or (rows[-1]["received_monotonic_ns"] if rows else None) != report_stream["last_ns"]):
                raise ValueError(f"{folder.name} stream journal mismatch for {stream_name}")
            next_offset = 0
            for seq, row in enumerate(rows):
                if row["seq"] != seq or row["offset"] != next_offset or row["bytes"] <= 0:
                    raise ValueError(f"{folder.name} invalid journal index for {stream_name}")
                if not report["start_ns"] <= row["received_monotonic_ns"] < report["end_ns"]:
                    raise ValueError(f"{folder.name} timestamp is outside the capture window")
                next_offset += row["bytes"]
            if next_offset != archive.getmember(stream_name+".bin").size:
                raise ValueError(f"{folder.name} journal does not cover the recorded bytes")
    info = dict(id=folder.name, case=request["case"]["id"], group=request["case"]["group"],
                height_mm=request["case"]["height_mm"], start_ns=report["start_ns"],
                colour=request["case"]["colour"], target_mm=request["actual_target_mm"],
                lighting=request["lighting"], status=result["status"], reason=result["reasons"], pose=result.get("optical"),
                initial_pose_errors=request.get("initial_pose_errors"), pose_errors=result.get("pose_errors"),
                counts={k: stream["frames"] for k, stream in report["streams"].items()},
                spans_ms={k: (stream["last_ns"]-stream["first_ns"])/1e6 if stream["frames"] else None
                          for k, stream in report["streams"].items()},
                units={k: stream["details"].get("actual_unit") for k, stream in report["streams"].items() if k.startswith("depth")},
                optical_poll_rows=len(optics), calibration_files=len(list((folder/"optical-calibration").glob("calibration-*.json"))),
                raw_bytes=sum(entry["bytes"] for entry in report["files"].values()))
    if result["status"] != "complete":
        start = next((row["pc_receipt_ns"] for row in events if row["event"]=="window"),None)
        end = next((row["pc_receipt_ns"] for row in events if row["event"]=="window_end"),None)
        if start is not None and end is not None:
            info["optical_in_window"] = list({(row.get("camera"),row.get("frame_host_ns")):
                [row.get("camera"),round((row["frame_host_ns"]-start)/1e6),
                 row.get("valid"),row.get("stationary"),row.get("position_mm"),row.get("heading_deg")]
                for row in optics if row.get("frame_host_ns") and start-250e6 <= row["pc_poll_ns"] <= end+350e6}.values())
            info["pc_capture_receipt_span_ms"] = (end-start)/1e6
    return info


def stream_records(archive, stream):
    records = list(map(json.loads, archive.extractfile(stream+".jsonl")))
    with archive.extractfile(stream+".bin") as data:
        for row in records:
            yield row, data.read(row["bytes"])


def depth_frames(archive, side):
    parser = Parser()
    frames, stamps = [], []
    for row,payload in stream_records(archive,"depth-"+side):
        pieces = parser.feed(payload)
        if len(pieces)!=1 or pieces[0].frame_id != row["frame_id"]:
            raise ValueError("Malformed stored depth packet")
        frames.append(np.frombuffer(pieces[0].pixels,np.uint8).reshape(100,100))
        stamps.append(row["received_monotonic_ns"])
    return np.stack(frames), np.asarray(stamps)


def xy_pose(info):
    return np.asarray(info["pose"]["position_mm"])*.001, math.radians(info["pose"]["heading_deg"])


def depth_compare(frames, stamps, info, side, orientation, floor):
    centre = np.asarray(info["target_mm"])*.001
    pose = xy_pose(info)
    sign = 1 if side=="left" else -1
    offset = np.array([.1741, sign*.02275])
    yaw = math.radians(sign*29)
    geometry = dict(sensor_offset=offset, sensor_yaw=yaw, turn=orientation)
    def read(samples, bias, minimum_frames=3):
        return target_read(samples,pose,centre,floor, axial=True,early_bias=bias,minimum_frames=minimum_frames,**geometry)
    near = read(frames,.065)
    wide = read(frames,.14)
    singles = [read(frame[None,:,:], .065, 1) for frame in frames]
    values = [r["top_mm"] for r in singles if r]
    row_values = [r["projected_row_top_mm"] for r in singles if r]
    cats = Counter("missing" if row is None else nearest_height(row["top_mm"]) for row in singles)
    centre_from_sensor = (centre-pose[0]-offset@rotation(pose[1]))@rotation(-pose[1]-yaw)
    elapsed_ms = (stamps-info["start_ns"])/1e6
    blocks = [read(frames[(elapsed_ms>=start)&(elapsed_ms<start+500)],.065) for start in (0,500,1000,1500)]
    return dict(tight=near, wide=wide, singles=values, singles_projected=row_values, single_class=dict(cats),
                blocks_500ms=blocks,
                geometry=dict(range_m=float(np.linalg.norm(centre_from_sensor)),
                              bearing_deg=math.degrees(math.atan2(centre_from_sensor[1],centre_from_sensor[0]))))


def nearest_height(value):
    return "50" if value < 75 else "100" if value < 125 else "150"


def chroma_top(rgb, calibration, centre, yaw, colour):
    """Test the local-chroma red and green cues over the entire face."""
    if colour is None:
        return None
    distance = np.linalg.norm(centre)
    bearing = math.atan2(centre[1],centre[0])
    span = math.atan2(.025,distance)
    rays = bearing + span*np.r_[np.linspace(-.52,.52,9),-1.95,1.95]
    directions = np.column_stack((np.cos(rays),np.sin(rays)))
    ranges = near_face(directions[:9], centre, yaw)
    horizontal = directions*np.r_[ranges,np.median(ranges),np.median(ranges)][:,None]
    pixels = projected_columns(horizontal, HEIGHTS, calibration)
    _, valid = sample_colours(rgb, pixels, calibration["image_support"])
    values = cv2.remap(rgb,pixels[...,0].astype("float32"),pixels[...,1].astype("float32"),cv2.INTER_LINEAR)
    r,g,b = np.moveaxis(values.astype(float),-1,0)
    light = np.maximum(65.,np.max(values,axis=2))
    contrast = np.minimum(r-g,r-b)/light if colour=="red" else (g-r+.30*(b-r))/light
    relative = contrast[:,:9]-np.maximum(0,contrast[:,9:].max(axis=1))[:,None]
    if colour=="red":
        cue = np.minimum(contrast[:,:9]-.12,relative-.075)
    else:
        cue = np.minimum(contrast[:,:9]-.049,relative-.038)
        cue = np.where(((g[:,:9]-r[:,:9])>=3)&((g[:,:9]-b[:,:9])>=-23),cue,-1)
    support = valid[:,:9] & valid[:,9:].all(axis=1)[:,None] & (g[:,:9]>30)
    column_edges = [top_edges(cue[:,col]+.12, support[:,col]) for col in range(9)]
    edges = np.array([tops[0] for tops in column_edges if len(tops) == 1])
    if not len(edges):
        return None
    accepted = edges[abs(edges-np.median(edges))<=.012]
    if len(accepted)<5:
        return None
    top = np.median(accepted)
    spread_px = np.linalg.norm(np.diff(projected_columns(horizontal[:9],np.array([top-.005,top+.005]),calibration),
                                     axis=0),axis=2).min()
    uncertainty = 3*.010/spread_px + .030*abs(top-calibration["fixed_height_m"])/np.min(ranges) + .006 + .00125
    low,high = float(accepted.min()-uncertainty),float(accepted.max()+uncertainty)
    return dict(height_m=float(top), class_=height_class(low,high), interval_m=[low,high])


def rgb_from_record(row, payload):
    if row["width"] != 1100 or "sYCC" not in row["colour_space"]:
        raise ValueError("Unrecognized camera format")
    planes = planes_from_buffer(payload, row["width"], row["height"], row["stride"])
    return cv2.cvtColor(bgr_from_yuv420(planes), cv2.COLOR_BGR2RGB)


def face_geometry(info, calibration):
    axle, yaw = xy_pose(info)
    target = np.asarray(info["target_mm"])*.001
    centre = (target-axle)@rotation(-yaw)-[.19822-.10072+calibration["parameters"][7],0.]
    bearing = math.atan2(centre[1], centre[0])
    angles = bearing + math.atan2(.025, np.linalg.norm(centre))*np.linspace(-.6,.6,13)
    rays = np.column_stack((np.cos(angles),np.sin(angles)))
    face = rays * near_face(rays, centre, -yaw)[:,None]
    grid = projected_columns(face, BASE_HEIGHTS, calibration).astype("float32")
    return centre,grid


def base_pixels(image, grid):
    return cv2.remap(image, grid[...,0], grid[...,1], cv2.INTER_LINEAR).astype(float)


def base_height(img, grid, empty_reference):
    delta = np.median(np.linalg.norm(base_pixels(img,grid)-empty_reference,axis=2),axis=1)
    active = delta >= 60
    starts = np.flatnonzero(np.convolve(active, np.ones(6,dtype=int), "valid") == 6)
    if len(starts) != 0 and starts[0] > 0:
        first = starts[0]
        fraction = (60-delta[first-1])/(delta[first]-delta[first-1])
        return float(BASE_HEIGHTS[first-1]+.0025*fraction)
    return None


def camera_and_lidar(archive, info, calibration, output, empty_reference):
    axle, yaw = xy_pose(info)
    target = np.asarray(info["target_mm"])*.001
    centre, grid = face_geometry(info, calibration)
    measures, lidar = [], []
    for index,(row,payload) in enumerate(stream_records(archive,"rgb")):
        img = rgb_from_record(row,payload)
        baseline = estimate(img, calibration, centre, -yaw, maximum_range_m=1.75)
        colour = local_chroma(img,centre,-yaw,calibration)
        experimental = chroma_top(img,calibration,centre,-yaw,colour)
        base = base_height(img,grid,empty_reference)
        top = baseline.get("height_m")
        if top is None and experimental is not None:
            top = experimental["height_m"]
        extent = 1000*(top-base) if top is not None and base is not None and top > base else None
        controls = row["control_metadata"]
        measures.append(dict(baseline=baseline, local_colour=colour, experimental=experimental,
                             at_ms=(row["received_monotonic_ns"]-info["start_ns"])/1e6,
                             base_mm=1000*base if base is not None else None, extent_mm=extent,
                             extent_class=nearest_height(extent) if extent is not None else None,
                             exposure_us=controls.get("ExposureTime"), gain=controls.get("AnalogueGain"),
                             crop=controls.get("ScalerCrop")))
        if index==29:
            cv2.imwrite(str(output/(info["case"]+".jpg")), cv2.cvtColor(img,cv2.COLOR_RGB2BGR))
    for row,payload in stream_records(archive,"lidar"):
        scan = decode_laserscan(payload)
        ranges = np.asarray(scan.ranges)
        good = np.isfinite(ranges) & (ranges>=scan.range_min) & (ranges<=scan.range_max)
        angle = scan.angle_min + np.flatnonzero(good)*scan.angle_increment
        xy = LIDAR_OFFSET+np.column_stack((np.cos(angle),np.sin(angle)))*ranges[good,None]
        lidar.append(dict(lidar_slot_vote(xy,(axle,yaw),target),
                          at_ms=(row["received_monotonic_ns"]-info["start_ns"])/1e6))
    return dict(values=measures, range_m=float(np.linalg.norm(centre)), lidar=lidar)


def score_series(entries, output):
    output.mkdir(parents=True,exist_ok=True)
    controls = [p for p,info in entries if info['height_mm']==0 and info['status']=='complete']
    if len(controls)!=1:
        raise ValueError("Pass an isolated matched series with one verified empty placement")
    floors, rotation_scores = {}, {}
    calibration = json.loads(LENS.read_bytes())
    empty_info = next(info for path,info in entries if path==controls[0])
    _,empty_grid = face_geometry(empty_info,calibration)
    with tarfile.open(controls[0]/"robot.tar") as archive:
        empty_reference = np.median([base_pixels(rgb_from_record(row,payload),empty_grid)
            for index,(row,payload) in enumerate(stream_records(archive,"rgb")) if index<30],axis=0)
        for side in ("right","left"):
            frames,_ = depth_frames(archive,side)
            variants = [fit_floor(frames,angle,axial=True) for angle in range(4)]
            orientation = min((i for i,value in enumerate(variants) if value),key=lambda i: variants[i]["median_abs_error_mm"])
            floors[side] = orientation, variants[orientation]
            rotation_scores[side] = variants
    for folder, info in entries:
        if info["status"]!="complete":
            continue
        with tarfile.open(folder/"robot.tar") as archive:
            info["depth"] = {}
            for side,(orientation,floor) in floors.items():
                frames, stamps = depth_frames(archive,side)
                info["depth"][side] = depth_compare(frames,stamps,info,side,orientation,floor)
                info["depth"][side]["unique_packet_payloads"] = len({f.tobytes() for f in frames})
                np.save(output/(info["case"]+"-"+side+".npy"),np.median(np.rot90(frames,orientation,axes=(1,2)),axis=0))
            info["camera_and_lidar"] = camera_and_lidar(archive,info,calibration,output,empty_reference)
    result = dict(floors=floors, rotation_scores=rotation_scores, takes=[record for _,record in entries])
    (output/"comparison.json").write_text(json.dumps(result,indent=2,allow_nan=False),encoding="utf-8")


def run(source, output, *, first=None, last=None, campaign=False):
    paths = sorted(source.glob('take-*'))
    names = {p.name for p in paths}
    if any(bound is not None and bound not in names for bound in (first,last)):
        raise ValueError("Take boundary is absent from the source session")
    entries = [(p,read_take(p)) for p in paths if (first is None or p.name>=first) and (last is None or p.name<=last)]
    if not campaign:
        score_series(entries,output)
        return
    ordering = list(dict.fromkeys(row["group"] for _,row in entries))
    output.mkdir(parents=True,exist_ok=True)
    (output/"archive-audit.json").write_text(json.dumps([row for _,row in entries],indent=2,allow_nan=False),encoding="utf-8")
    for group in ordering:
        score_series([(p,row) for p,row in entries if row["group"]==group],output/group)
        print(f"{group} complete",flush=True)


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("source",type=Path)
    cli.add_argument("output",type=Path)
    cli.add_argument("--first", help="First take folder to include")
    cli.add_argument("--last", help="Last take folder to include")
    cli.add_argument("--campaign", action="store_true", help="Use a separate matched empty reference for each station")
    args=cli.parse_args()
    run(args.source,args.output,first=args.first,last=args.last,campaign=args.campaign)

