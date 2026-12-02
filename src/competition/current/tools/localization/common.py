"""Offline acquisition readers. No devices, network, or actuator imports."""
from pathlib import Path
import hashlib
import io
import json
import sys
import tarfile

ROOT = Path(__file__).resolve().parents[2]
for relative in ('tmp/camera-localization-deps', 'tools/tracking/run-replay', 'tools/tracking', 'tools/measurement'):
    sys.path.insert(0, str(ROOT / relative))
from acquisition import imaging, NativeImages
from session import read_records
cv2, np = imaging()
BASE = ROOT / 'output/measurement/camera-localization-v1'
RUNS = {i: ROOT / f'output/measurement/field-acquisition-20261021-0{i}' for i in (1, 2)}


def load(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def lines(path):
    with Path(path).open(encoding='utf-8') as source:
        return [json.loads(line) for line in source if line.strip()]


def save_new(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('x', encoding='utf-8') as target:
        json.dump(value, target, indent=2, allow_nan=False)


def digest(path):
    with Path(path).open('rb') as source:
        return hashlib.file_digest(source, 'sha256').hexdigest()


def run_window(run):
    windows = load(RUNS[run] / 'final-reports.json')['application-run.json']['capture']['image_selection']['windows']
    return windows[0]['trigger_ns'], windows[-1]['ended_ns']


def native_records(run, stream):
    """CRC checked original records, including source metadata and payload."""
    with tarfile.open(RUNS[run] / 'robot-native.tar', 'r:') as archive:
        members = sorted((m for m in archive.getmembers()
                          if m.isfile() and Path(m.name).name.startswith(stream + '-')
                          and m.name.endswith('.ctr')), key=lambda m: m.name)
        for member in members:
            with archive.extractfile(member) as source:
                yield from read_records(source)


def native_image(catalogue, index):
    at, length, stamp = catalogue.entries[index]
    with catalogue.archive.open('rb') as source:
        source.seek(at)
        info, payload = next(read_records(io.BytesIO(source.read(length))))
    if info['seq'] != index or info['received_ns'] != stamp:
        raise ValueError('Native catalogue mismatch')
    meta = info['metadata']
    w, h = meta['width'], meta['height']
    if meta['pixel_format'] != 'YUV420' or sum(meta['plane_lengths']) != len(payload):
        raise ValueError('Unexpected native image')
    planes, offset = [], 0
    for length, rows, cols in zip(meta['plane_lengths'], (h, h // 2, h // 2), (w, w // 2, w // 2)):
        planes.append(np.frombuffer(payload, np.uint8, count=length, offset=offset)
                      .reshape(rows, length // rows)[:, :cols].copy())
        offset += length
    return info, planes


def body_point(marker_xy, heading_rad, forward_mm):
    return np.asarray(marker_xy) + forward_mm * np.stack((np.cos(heading_rad), np.sin(heading_rad)), axis=-1)


def split_at(run, t):
    if run == 2:
        return 'reserved-evaluation'
    if 2 <= t < 15:
        return 'calibration'
    if 16 <= t < 29:
        return 'development-validation'
    if 30 <= t <= (run_window(run)[1] - run_window(run)[0]) / 1e9:
        return 'held-out-temporal'
    return 'guard-or-initialization'
