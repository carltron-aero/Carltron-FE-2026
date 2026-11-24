"""Exercise the frozen onboard ring colour reader with an in-memory YUV420 frame."""
import importlib.util
import math
from pathlib import Path
import sys
from threading import Lock
from types import ModuleType
from unittest.mock import patch
import cv2
import numpy as np


def load_reader():
    path=Path(__file__).resolve().parents[2]/"runtime/src/prod/robot_core/cammanager.py"
    spec=importlib.util.spec_from_file_location("mission_ring_reader",path)
    reader=importlib.util.module_from_spec(spec)
    # CamManager imports its device binding at module load. Frame lookup and
    # classification use only memory; do not construct or start a camera.
    with patch.dict(sys.modules,{"libcamera":ModuleType("libcamera")}):
        spec.loader.exec_module(reader)
    return reader


class RingObserver:
    def __init__(self):
        mod=load_reader()
        self.reader=object.__new__(mod.CamManager)
        self.reader._mask_cache=mod._MaskCache()
        self.reader._buf_lock=Lock()

    def classify(self, rgb, xy_from_scanner, native_planes=None):
        x,y=xy_from_scanner; distance=math.hypot(x,y)
        angle=math.degrees(math.atan2(y,x))
        if distance>1.70 or abs(angle)>=150: return "OTHER",0.
        width=float(np.clip(2.22/max(distance,.05),1.2,10.))
        if native_planes is None:
            height,width_px=rgb.shape[:2];n=height*width_px
            i420=cv2.cvtColor(rgb,cv2.COLOR_RGB2YUV_I420).reshape(-1)
            native_planes=[i420[:n].reshape(height,width_px),i420[n:n+n//4].reshape(height//2,width_px//2),
                           i420[n+n//4:].reshape(height//2,width_px//2)]
        self.reader.frame_buffer=[(0,*native_planes)]
        out=self.reader.analyze_patch_at_time(0,(178.4+angle)%360.,width)
        confidence=float(out[6]) if len(out)>=7 else 0.
        label=out[0].upper()
        return (label if confidence>=.45 and label in ("GREEN","RED") else "OTHER"),confidence
