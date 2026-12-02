"""Read saved field-acquisition evidence, without hardware or archive extraction."""
from bisect import bisect_right
from collections import OrderedDict
from functools import lru_cache
import hashlib
import io
import json
import math
from pathlib import Path
import re
import sys
import tarfile
import threading

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/'tools/measurement'))
from session import HEADER, MAGIC, MAX_METADATA, MAX_PAYLOAD, read_records


def load(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


@lru_cache(maxsize=1)
def imaging():
    try:
        import cv2
    except ImportError:
        sys.path.insert(0, str(ROOT/'tmp/pdf-marker-deps'))
        import cv2
    import numpy as np
    cv2.setNumThreads(1)
    return cv2, np


def native_camera_bgr(info, payload):
    """Decode native I420 without a lossy intermediate image."""
    cv2, np = imaging()
    meta = info['metadata']
    w, h = meta['width'], meta['height']
    lengths = meta['plane_lengths']
    if (meta['pixel_format'] != 'YUV420' or len(lengths) != 3 or
            not 0 < w <= 4096 or not 0 < h <= 4096 or w % 2 or h % 2 or
            sum(lengths) != len(payload)):
        raise ValueError('Unsupported native camera geometry')
    planes, offset = [], 0
    for length, rows, cols in zip(lengths, (h, h//2, h//2), (w, w//2, w//2)):
        if length <= 0 or length % rows or length//rows < cols:
            raise ValueError('Invalid native camera plane padding')
        plane = np.frombuffer(payload, np.uint8, count=length, offset=offset)
        planes.append(plane.reshape(rows, length//rows)[:, :cols].ravel())
        offset += length
    i420 = np.concatenate(planes).reshape(h*3//2, w)
    return cv2.cvtColor(i420, cv2.COLOR_YUV2BGR_I420)


def display_jpeg(info, payload):
    """Convert padded native I420 planes to a display JPEG, not source evidence."""
    cv2, _ = imaging()
    image = native_camera_bgr(info, payload)
    ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 92])
    if not ok:
        raise ValueError('Could not convert saved native image')
    return jpeg.tobytes()


class NativeImages:
    """Header-only catalogue; validate CRC/decompression when an image is read.

    Each request has its own file handle. The small encoded-image LRU is locked;
    no shared seek position or multi-gigabyte decoded archive is kept in memory.
    """
    def __init__(self, archive, origin_ns):
        self.archive, self.entries, self.frames = Path(archive), {}, []
        self.cache, self.lock = OrderedDict(), threading.Lock()
        with tarfile.open(self.archive, 'r:') as tar, self.archive.open('rb') as source:
            members = sorted((m for m in tar.getmembers()
                if m.isfile() and re.fullmatch(r'field-acquisition-0[12]/camera-\d{4}\.ctr', m.name)),
                key=lambda m: m.name)
            if not members:
                raise ValueError('No native camera chunks in archive')
            for member in members:
                at, end = member.offset_data, member.offset_data+member.size
                while at < end:
                    source.seek(at)
                    header = source.read(HEADER.size)
                    if len(header) != HEADER.size:
                        raise ValueError('Truncated native camera header')
                    magic, ni, np, _ = HEADER.unpack(header)
                    size = HEADER.size+ni+np
                    if (magic != MAGIC or ni > MAX_METADATA or np > MAX_PAYLOAD or at+size > end):
                        raise ValueError('Invalid native camera record bounds')
                    info = json.loads(source.read(ni))
                    index = info['seq']
                    if info['stream'] != 'camera' or index in self.entries:
                        raise ValueError('Invalid or repeated native camera sequence')
                    self.entries[index] = (at, size, info['received_ns'])
                    meta = info['metadata']
                    self.frames.append({'index': index, 'time': (info['received_ns']-origin_ns)/1e9,
                        'robot_t': info['received_ns']/1e9, 'source_sequence': meta.get('frame_sequence'),
                        'exposure_us': meta.get('control_metadata', {}).get('ExposureTime'),
                        'width': meta['width'], 'height': meta['height']})
                    at += size
        self.frames.sort(key=lambda r: r['time'])
        if sorted(self.entries) != list(range(len(self.entries))):
            raise ValueError('Native camera storage sequence is not contiguous')

    def frame(self, index):
        # Serialize conversion too: rapid scrubbing cannot launch an unbounded
        # number of concurrent YUV decoders for the same frame.
        with self.lock:
            if index in self.cache:
                self.cache.move_to_end(index)
                return self.cache[index]
            at, length, received_ns = self.entries[index]
            with self.archive.open('rb') as source:
                source.seek(at)
                record = source.read(length)
            info, payload = next(read_records(io.BytesIO(record)))
            if info['seq'] != index or info['received_ns'] != received_ns:
                raise ValueError('Native image catalogue and record disagree')
            jpeg = display_jpeg(info, payload)
            self.cache[index] = jpeg
            while len(self.cache) > 24:
                self.cache.popitem(last=False)
            return jpeg


class AcquisitionReplay:
    def __init__(self, directory, run_id):
        self.directory = Path(directory)
        report = load(self.directory/'final-reports.json')['application-run.json']
        windows = report['capture']['image_selection']['windows']
        origin = windows[0]['trigger_ns']
        end = windows[-1]['ended_ns']
        duration = (end-origin)/1e9
        clock = load(self.directory/'clock-before.json')['best_sample']
        offset = clock['offset_midpoint_ns']
        self.frame_indexes, cameras = {}, []
        manifest = load(self.directory/'tracking/capture-manifest.json')
        identities = {v['physical_camera']: v.get('device', {}).get('Path', '').split('#')[2]
                      for v in manifest['records']}
        for c in (1, 2):
            journal = [json.loads(line) for line in
                (self.directory/f'tracking/camera-{c}-frames.jsonl').read_text().splitlines()]
            self.frame_indexes[c] = {v['recorded_frame_index']: v for v in journal}
            frames = []
            for row in load(self.directory/f'camera-{c}-sampled-tracking.json'):
                recorded = self.frame_indexes[c][row['frame']]
                t = (recorded['jpeg_arrival_monotonic_ns']+offset-origin)/1e9
                if abs(t-row['elapsed_s']) > 1e-6:
                    raise ValueError('Saved detection timing does not match recording journal')
                if not -.15 <= t <= duration+.15:
                    continue
                pose = row['pose'] if row['target_detected'] else None
                frames.append({'index': row['frame'], 'time': t, 'robot_t': origin/1e9+t,
                    'xy': pose['rear_axle_xy_mm'] if pose else None,
                    'marker': pose['marker_centre_xy_mm'] if pose else None,
                    'heading': pose['body_heading_degrees'] if pose else None,
                    'quad': row.get('corners_px', {}).get('9')})
            if not frames:
                raise ValueError('No saved Optical Motion Tracking observations')
            cameras.append({'id': c, 'identity': identities[c], 'frames': frames,
                            'sample_stride': 2, 'maximum_frame_distance_s': .12})
        compact = load(self.directory/'compact-diagnostics.json')
        states = compact['poses']
        anchor = next(v['anchor'] for v in states
                      if v['elapsed_s'] > 1.8 and v['initial_status'] == 'locked')
        theta = math.radians(anchor['h'])
        co, si = math.cos(theta), math.sin(theta)
        telemetry = sorted(compact['telemetry'], key=lambda v: v['t'])
        commands = sorted(compact['commands'], key=lambda v: v['t'])
        tt, ct = [v['t'] for v in telemetry], [v['t'] for v in commands]
        robot = []
        for row in sorted(states, key=lambda v: v['t']):
            t = row['t']
            elapsed = t-origin/1e9
            if not -.2 <= elapsed <= duration+.2:
                continue
            ti, ci = bisect_right(tt, t)-1, bisect_right(ct, t)-1
            tel = telemetry[ti] if ti >= 0 else {}
            command = commands[ci] if ci >= 0 else {}
            field, local = row['field_pose'], row['local_pose']
            entry = {'time': elapsed, 'robot_t': t, 'phase': command.get('reason', ''),
                'speed': math.hypot(local.get('vx', 0), local.get('vy', 0)),
                'command': command.get('speed'), 'motor_duty': tel.get('motion_applied_duty'),
                'command_age_ms': command.get('command_age_ms'),
                'fused': [field['x']*1000+1500, field['y']*1000+1500],
                'fused_heading': field['h'],
                'otos': [(co*local['x']-si*local['y']+anchor['x'])*1000+1500,
                         (si*local['x']+co*local['y']+anchor['y'])*1000+1500],
                'otos_heading': (local['h']+anchor['h']+180) % 360-180}
            if robot and t == robot[-1]['robot_t']:
                robot[-1] = entry
            else:
                robot.append(entry)
        if len(robot) < 2:
            raise ValueError('Too few logged positions')
        native = NativeImages(self.directory/'robot-native.tar', origin)
        self.native = native
        phases = load(self.directory/'run-diagnostics.json')['phases']
        self.data = {'format': 'carltron-local-run-replay-v2', 'run_id': run_id,
            'run_name': self.directory.name, 'duration': duration, 'start_robot_t': origin/1e9,
            'robot': robot, 'cameras': cameras,
            'onboard': {'frames': native.frames, 'maximum_frame_distance_s': .075},
            'phases': [{'start': max(0, p['start_s']), 'end': min(duration, p['end_s']),
                        'label': p['label'][0]} for p in phases
                       if p['end_s'] > 0 and p['start_s'] < duration],
            'reference': 'Rear axle midpoint; marker centre + 100.72 mm forward. ID 9, black square 85 mm.',
            'field_frame': 'Real lower-left field corner is (0,0); X right, Y up. Log coordinates shifted by +1500 mm on each axis.',
            'timing_label': 'Host-delivery alignment · exposure timing provisional',
            'timing_note': f't = 0 is the first W trigger. External JPEG arrival times use the saved SSH clock offset (clock-link half-width {clock["uncertainty_half_width_ns"]/1e6:.2f} ms). This does not include USB/camera/exposure latency. No estimated 110 ms latency correction or XY alignment has been applied.',
            'mapping_note': 'Independent fixed-tag spatial maps for this run. Camera 2 changed zoom/focus: its fresh radial-1 map remains provisional. Camera mounts and marker height are approximate. Displayed differences are not certified localization errors.',
            'interpolation_note': 'Log positions interpolate only across short, small steps. External positions are saved genuine detections, analyzed every second recorded frame (~15 Hz); missing detections stay empty. Each displayed external image is exactly that analyzed recorded frame.',
            'onboard_note': 'Onboard images are derived display JPEGs decoded on demand from CRC-checked, losslessly stored native YUV420. Their timeline uses robot callback receipt time, not later buffered storage availability or verified exposure time. Gaps over 75 ms show no image.',
            'otos_note': 'OTOS · initial anchor uses the initial locked LiDAR anchor without subsequent field-anchor corrections. It includes existing local-pose handling; it is not an independently surveyed odometry trajectory.'}
        self.json_bytes = json.dumps(self.data, separators=(',', ':'), allow_nan=False).encode()

    def frame(self, camera, index):
        row = self.frame_indexes[camera][index]
        offset, length = row['jpeg_offset_bytes'], row['jpeg_length_bytes']
        path = self.directory/f'tracking/camera-{camera}.mjpeg'
        if offset < 0 or length <= 0 or offset+length > path.stat().st_size:
            raise ValueError('Invalid archived JPEG bounds')
        with path.open('rb') as source:
            source.seek(offset)
            jpeg = source.read(length)
        if hashlib.sha256(jpeg).hexdigest() != row['jpeg_sha256']:
            raise ValueError('Archived JPEG hash mismatch')
        return jpeg

    def onboard_frame(self, index):
        return self.native.frame(index)
