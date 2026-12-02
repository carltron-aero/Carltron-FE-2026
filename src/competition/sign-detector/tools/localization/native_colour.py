"""Explicit recorded colour-space conversion, keeping native luminance intact.

libcamera sYCC is Rec601 YCbCr with Full range. OpenCV's I420 conversion
instead assumes limited Y16..235. Do not silently interchange those ranges.
"""
import cv2
import numpy as np


def bgr_from_yuv420(planes,colour_space='sYCC'):
    if colour_space!='sYCC':raise ValueError('Unsupported/unverified colour space: '+str(colour_space))
    y,u,v=map(np.asarray,planes);h,w=y.shape
    if h%2 or w%2 or u.shape!=(h//2,w//2) or v.shape!=u.shape:raise ValueError('Invalid planar420 dimensions')
    # Nearest chroma expansion isolates colour-range changes from a new chroma
    # interpolation policy when compared with the previous I420 decoder.
    cb=np.repeat(np.repeat(u,2,axis=0),2,axis=1);cr=np.repeat(np.repeat(v,2,axis=0),2,axis=1)
    return cv2.cvtColor(np.stack((y,cr,cb),axis=-1),cv2.COLOR_YCrCb2BGR)


def planes_from_buffer(buffer,width,height,stride):
    if width%2 or height%2 or stride<width or stride%2:raise ValueError('Invalid planar420 stride')
    flat=np.frombuffer(buffer,np.uint8);yn=stride*height;un=yn//4
    if len(flat)!=yn+2*un:raise ValueError('Native frame byte count differs from layout')
    return (flat[:yn].reshape(height,stride)[:,:width],
        flat[yn:yn+un].reshape(height//2,stride//2)[:,:width//2],
        flat[yn+un:].reshape(height//2,stride//2)[:,:width//2])
