"""Replay alternate to the map worker's two multiprocessing queue feeders."""
from functools import partial
import multiprocessing as mp
import os
import time

from process_parent_lifetime import owned_child
from robot_core.motion_process import LatestPacket


def fit_loop(requests, results, request_ready, result_ready, solver):
    result_ready.send_bytes(b"R")
    generation = 0
    try:
        while request_ready.recv_bytes() == b"F":
            generation, packet = requests.take(generation)
            if packet is None:
                raise RuntimeError("Map request not committed before notification")
            start, cpu = time.monotonic(), time.process_time()
            try:
                result = solver(packet)
            except Exception as exc:
                result = dict(error=f"{type(exc).__name__}: {exc}")
            end = time.monotonic()
            result.update(fit_started_s=start,fit_completed_s=end,fit_wall_s=end-start,
                          fit_cpu_s=time.process_time()-cpu)
            if not results.put(result):
                raise RuntimeError("Map result contention with one job in flight")
            result_ready.send_bytes(b"F")
    except (EOFError, BrokenPipeError):
        pass
    finally:
        request_ready.close()
        result_ready.close()


class NotifiedMapWorker:
    """A bounded job slot and one-byte wake-up in each direction."""
    def __init__(self, *, solver):
        ctx = mp.get_context("spawn")
        self.requests = LatestPacket(ctx, 128 * 1024)
        self.results = LatestPacket(ctx, 64 * 1024)
        self.request_reader, self.request_writer = ctx.Pipe(duplex=False)
        self.result_reader, self.result_writer = ctx.Pipe(duplex=False)
        target = partial(fit_loop,solver=solver)
        self.process = ctx.Process(target=owned_child,
            args=(os.getpid(),target,self.requests,self.results,self.request_reader,self.result_writer),
            name="NotifiedMapFit",daemon=True)
        self.started = self.closed = self.pending = False
        self.result_generation = 0

    @property
    def ready_handle(self):
        return self.result_reader if self.pending else None

    def start(self):
        if self.closed:
            raise RuntimeError("Closed notified map worker cannot be restarted")
        if self.started:
            if self.process.is_alive():
                return
            raise RuntimeError("Notified map worker exited before filter startup")
        self.process.start()
        self.started = True
        self.request_reader.close()
        self.result_writer.close()
        if not self.result_reader.poll(10.) or self.result_reader.recv_bytes() != b"R":
            self.close()
            raise RuntimeError("Notified map worker failed to initialize")

    def submit(self, packet):
        if self.pending:
            return False
        if not self.process.is_alive() or not self.requests.put(packet):
            raise RuntimeError("Notified map worker unavailable")
        self.request_writer.send_bytes(b"F")
        self.pending = True
        return True

    def poll(self):
        if not self.pending or not self.result_reader.poll():
            if self.pending and not self.process.is_alive():
                raise RuntimeError("Notified map worker exited while fitting")
            return None
        if self.result_reader.recv_bytes() != b"F":
            raise RuntimeError("Unexpected map result notification")
        self.result_generation, result = self.results.take(self.result_generation)
        self.pending = False
        if result is None:
            raise RuntimeError("Map result not committed before notification")
        if result.get("error"):
            raise RuntimeError(result["error"])
        return result

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.request_writer.close()
        if self.started:
            self.process.join(1.)
            if self.process.is_alive():
                self.process.terminate()
                self.process.join(1.)
        else:
            self.request_reader.close()
            self.result_writer.close()
        self.result_reader.close()
