"""The optional native kernels used by one stationary trial arm."""

import ctypes
from functools import lru_cache
import os

import numpy as np

from analyze_obstacle_height import FX


@lru_cache(maxsize=1)
def library():
    path = os.environ.get('CARLTRON_SURVEY_NATIVE_SLOTS')
    if not path:
        return None
    handle = ctypes.CDLL(path)
    ptr = ctypes.c_void_p
    count = ctypes.c_int
    number = ctypes.c_double
    handle.lidar_slots.argtypes = (count,ptr,ptr,ptr,count,ptr,ptr,ptr,ptr,ptr,ptr)
    handle.lidar_slots.restype = None
    handle.lower_depth_face.argtypes = (ptr,ptr,ptr,number,number,ptr,ptr,ptr)
    handle.lower_depth_face.restype = count
    if hasattr(handle, "fit_depth_floor"):
        handle.fit_depth_floor.argtypes = (ptr,ptr,ptr,ptr,number,number,number,ptr,ptr)
        handle.fit_depth_floor.restype = count
    if hasattr(handle, "depth_face_bands"):
        handle.depth_face_bands.argtypes = (ptr,ptr,ptr,ptr,ptr,ptr,count,count,number,number,number,number,ptr)
        handle.depth_face_bands.restype = count
    if hasattr(handle, "sample_yuv420_rgb"):
        handle.sample_yuv420_rgb.argtypes = (count, ptr, ptr, ptr, ptr, ptr, count, count, count, count, count, count, ptr)
        handle.sample_yuv420_rgb.restype = None
    return handle


def sweep_evidence(handle, rays, goals, active):
    origins, directions, ranges = (np.ascontiguousarray(part, dtype=np.float64) for part in rays)
    goals = np.ascontiguousarray(goals, dtype=np.float64)
    distances = np.linalg.norm(goals-np.median(origins, axis=0), axis=1)
    needed = np.maximum(4, np.floor(.405*8.965440218414198*np.maximum(distances,1e-6)**(-.9158148274300266))).astype(np.intc)
    mask = np.zeros(len(goals), dtype=np.uint8)
    mask[active] = 1
    points = np.empty_like(goals)
    hits, clear = np.empty_like(mask), np.empty_like(mask)
    handle.lidar_slots(len(ranges), origins.ctypes.data, directions.ctypes.data, ranges.ctypes.data, len(goals),
                       goals.ctypes.data, needed.ctypes.data, mask.ctypes.data, points.ctypes.data,
                       hits.ctypes.data, clear.ctypes.data)
    return {int(i):points[i] for i in np.flatnonzero(hits)}, set(np.flatnonzero(clear))


def face(handle, axial, height, candidates, expected_range):
    axial = np.ascontiguousarray(axial, dtype=np.float64)
    height = np.ascontiguousarray(height, dtype=np.float64)
    candidates = np.ascontiguousarray(candidates, dtype=np.uint8)
    seed = np.zeros((100,100), dtype=bool)
    result, span = np.empty(2, dtype=np.float64), np.empty(2,dtype=np.intc)
    found = handle.lower_depth_face(axial.ctypes.data, height.ctypes.data, candidates.ctypes.data, expected_range, FX,
                                   result.ctypes.data, span.ctypes.data, seed.ctypes.data)
    return (*map(float,result), slice(*map(int,span)), seed) if found else None


def face_bands(frame, area, seed, span, distance, scale, lens_height, focal_y):
    area = np.ascontiguousarray(area)
    seed = np.ascontiguousarray(seed)
    values = np.empty(10)
    if not frame.native_kernels.depth_face_bands(
        frame.codes.ctypes.data, frame.axial.ctypes.data, frame.height.ctypes.data,
        frame.vertical.ctypes.data, area.ctypes.data, seed.ctypes.data,
        span.start, span.stop, distance, scale, lens_height, focal_y, values.ctypes.data
    ):
        return None
    return values
