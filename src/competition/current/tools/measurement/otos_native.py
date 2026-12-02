"""Decode the captured OTOS 18-byte PVA register report without device access.

Conversions follow installed sparkfun-qwiic-otos 2.0.0 getPosVelAcc and
_regsToPose, preserved in the 2026-10-20 system snapshot. Keep the driver's
3.14159 constant and operation order for baseline comparison. Firmware scalars
have already affected these registers; applying them again would be wrong.
"""
import math
import struct

from adapters import OtosObservation
from session import IntegrityError


def decode_pva(raw):
    if len(raw) != 18:
        raise IntegrityError("Expected one native 18-byte OTOS PVA burst")
    values = struct.unpack("<9h", raw)
    rad_to_degree = 180.0 / 3.14159
    scales = [(1.0 / (32768.0 / 10.0), 1.0 / (32768.0 / 3.14159)),
              (1.0 / (32768.0 / 5.0), 1.0 / (32768.0 / (2000.0 * (3.14159 / 180.0)))),
              (1.0 / (32768.0 / (16.0 * 9.80665)), 1.0 / (32768.0 / (3.14159 * 1000.0)))]
    return tuple((values[i*3] * linear, values[i*3+1] * linear,
                  values[i*3+2] * angular * rad_to_degree)
                 for i, (linear, angular) in enumerate(scales))


def observation_from_record(row, raw):
    """Check saved conversion against the native report, then use native values."""
    md = row["metadata"]
    pva = decode_pva(raw)
    for name, decoded in zip(("position_m_deg", "velocity_mps_dps", "acceleration_mps2_dps2"), pva):
        if name not in md and name == 'acceleration_mps2_dps2' and md.get('owner') in ('application.OTOSThread','classical_suite.OTOSTelemetry'):
            continue  # Original app discards acceleration; native bytes still preserve it.
        saved = md[name]
        if len(saved) != 3 or any(not math.isfinite(x) or abs(x-y) > 1e-12 for x, y in zip(saved, decoded)):
            raise IntegrityError("Saved OTOS conversion disagrees with native bytes: "+name)
    timestamp = md["read_completed_ns"] / 1e9
    if md.get('owner') in ('application.OTOSThread','classical_suite.OTOSTelemetry'):
        timestamp = md['pose_t']
        if not math.isfinite(timestamp) or not md['before_ns']-1 <= timestamp*1e9 <= md['read_completed_ns']+1:
            raise IntegrityError('Original application pose time is outside the observed read bracket')
    elif not math.isfinite(timestamp) or md["pose_t"] != timestamp:
        raise IntegrityError("OTOS pose timestamp disagrees with its read completion")
    return OtosObservation(timestamp, *pva)
