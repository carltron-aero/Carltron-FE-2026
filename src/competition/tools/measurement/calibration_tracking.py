"""Small robot-side tracking client and stationary lane-reference correction."""
from __future__ import annotations

import http.client
import json
import math
from pathlib import Path
import threading
import time
import urllib.request
import urllib.error
import uuid


def corrected_origin(origin,current,global_home,global_pose,*,mode='along',maximum_m=.15):
    """Return a corrected SOFTWARE origin, not a reset or another drive command."""
    if mode not in ('along','xy','off'):raise ValueError('Unknown correction mode')
    for pose in (global_home,global_pose):
        if not pose.get('valid') or not pose.get('stationary') or pose.get('age_ms',math.inf)>500:
            raise ValueError('Fresh stationary tracking measurement required')
        if pose.get('reference')!='rear_axle_midpoint':raise ValueError('Wrong reference point')
    h=math.radians(global_home['heading_deg']);local_h=math.radians(origin.h)
    delta=[(b-a)/1000 for a,b in zip(global_home['position_mm'],global_pose['position_mm'])]
    measured_along=delta[0]*math.cos(h)+delta[1]*math.sin(h)
    measured_lateral=-delta[0]*math.sin(h)+delta[1]*math.cos(h)
    dx,dy=current.x-origin.x,current.y-origin.y
    local_along=dx*math.cos(local_h)+dy*math.sin(local_h)
    local_lateral=-dx*math.sin(local_h)+dy*math.cos(local_h)
    da=measured_along-local_along;dl=measured_lateral-local_lateral if mode=='xy' else 0.
    if any(not math.isfinite(v) for v in (da,dl,measured_along,measured_lateral)) or math.hypot(da,dl)>maximum_m:
        raise ValueError('Optical correction exceeds configured bound')
    x=origin.x-da*math.cos(local_h)+dl*math.sin(local_h)
    y=origin.y-da*math.sin(local_h)-dl*math.cos(local_h)
    if mode=='off':x,y=origin.x,origin.y
    return dict(x=x,y=y,along_delta_m=da,lateral_delta_m=dl,measured_along_m=measured_along,
        measured_lateral_m=measured_lateral,mode=mode,applied=mode!='off')


class TrackingClient:
    def __init__(self,url,token_file,event,*,timeout=2.):
        from urllib.parse import urlsplit
        parsed=urlsplit(url)
        if parsed.scheme!='http' or parsed.hostname not in ('127.0.0.1','localhost') or parsed.username or parsed.password:
            raise ValueError('Use loopback HTTP via SSH reverse forwarding, not an exposed LAN control API')
        self.url=url.rstrip('/');self.key=Path(token_file).read_text().strip();self.event=event
        self.timeout=timeout;self.session_id=None;self.stop_event=threading.Event();self.thread=None
        self.opener=urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def request(self,path,body=None,*,timeout=None):
        raw=None if body is None else json.dumps(body).encode()
        request=urllib.request.Request(self.url+path,data=raw,
            headers={'X-Carltron-Tracking-Key':self.key,'Content-Type':'application/json'})
        before=time.monotonic_ns()
        try:
            with self.opener.open(request,timeout=self.timeout if timeout is None else timeout) as response:result=json.load(response)
        except urllib.error.HTTPError as exc:
            try:
                detail=json.loads(exc.read(65536))
            except (ValueError,OSError):detail={}
            message=detail.get('error') if isinstance(detail,dict) else None
            if message:exc.msg=str(exc.msg)+': '+str(message)
            self.event('tracking_http_error',path=path,status=exc.code,response=detail)
            raise
        after=time.monotonic_ns()
        self.event('tracking_http',path=path,robot_send_ns=before,robot_receive_ns=after,response=result)
        return result

    def start(self,label):
        result=self.request('/sessions/start',dict(label=label,client_id=uuid.uuid4().hex),timeout=20)
        self.session_id=result['session_id']
        def heartbeat():
            while not self.stop_event.wait(2):
                try:
                    health=self.request('/sessions/heartbeat',dict(session_id=self.session_id))
                    if health.get('recording_healthy') is False:self.event('tracking_recording_warning',health=health)
                except Exception as exc:self.event('tracking_heartbeat_warning',error=str(exc))
        self.thread=threading.Thread(target=heartbeat,name='TrackingRecordingLease',daemon=True);self.thread.start()
        return result

    def stationary_pose(self,timeout=3.):
        deadline=time.monotonic()+timeout;last=None
        while time.monotonic()<deadline:
            last=self.request('/pose')
            if last.get('valid') and last.get('stationary') and last.get('age_ms',math.inf)<=500:return last
            time.sleep(.15)
        raise TimeoutError('No fresh stationary optical pose: '+str(None if last is None else last.get('reason')))

    def checkpoint(self,reserve_s):
        return self.request('/sessions/checkpoint',dict(session_id=self.session_id,stationary=True,
            reserve_s=min(120,max(45,reserve_s))),timeout=140)

    def close(self, *, retry_for_s=0.0):
        self.stop_event.set()
        if self.thread:self.thread.join(timeout=3)
        if self.session_id:
            # Cameras may still flush their final frames. The original suite
            # has already stopped its DriveBase before this cleanup runs.
            deadline = time.monotonic() + retry_for_s
            session = dict(session_id=self.session_id)
            try:
                while True:
                    remaining = deadline - time.monotonic()
                    timeout = max(.1, min(8.0, remaining)) if retry_for_s else 100.0
                    try:
                        result = self.request('/sessions/stop', session, timeout=timeout)
                        if result.get('recording_finalized') is False:
                            raise RuntimeError('Tracking recording did not finalize: ' + str(result.get('error')))
                        if retry_for_s and not result.get('recording_finalized'):
                            raise RuntimeError('Recorder returned no final receipt for this session')
                        return result
                    except (OSError, http.client.HTTPException, RuntimeError, ValueError) as exc:
                        remaining = deadline - time.monotonic()
                        if not retry_for_s or remaining <= 0:
                            raise
                        # The owner returns the same final receipt for repeated
                        # stop requests with this session ID.
                        self.event('tracking_finalization_retry', error=str(exc))
                        time.sleep(min(.4, remaining))
            finally:
                self.session_id = None
