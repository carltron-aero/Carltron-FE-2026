"""Bounded in-memory runtime diagnostics, opt-in before a future pilot.

No I/O, profiling injection, GC policy changes or device access. Records actual
GC intervals so wall-time stalls need not be mislabelled as numeric CPU work.
"""
from collections import deque
import gc,threading,time


class RuntimeTiming:
    def __init__(self,capacity=400):
        self.intervals=deque(maxlen=capacity);self.started={};self.callback=self._gc;self.active=False

    def _gc(self,phase,info):
        key=(threading.get_ident(),info['generation'])
        if phase=='start':self.started[key]=(time.monotonic(),time.thread_time())
        elif phase=='stop':
            start=self.started.pop(key,None)
            if start is not None:
                self.intervals.append(dict(kind='python_gc',generation=info['generation'],thread_id=key[0],
                    started_s=start[0],completed_s=time.monotonic(),cpu_s=time.thread_time()-start[1],
                    collected=info.get('collected'),uncollectable=info.get('uncollectable')))

    def start(self):
        if not self.active:gc.callbacks.append(self.callback);self.active=True

    def close(self):
        if self.active:
            gc.callbacks.remove(self.callback);self.active=False
        return dict(gc_thresholds=list(gc.get_threshold()),gc_enabled=gc.isenabled(),gc_intervals=list(self.intervals))
