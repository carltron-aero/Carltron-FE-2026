"""Bounded native-image writer in a spawned process; no devices or actuators.

The producer copies each plane directly into an exclusively owned shared slot.
Only small descriptors/metadata cross the queue. Slots cannot be reused until
the child acknowledges the synchronous file write. CRC, indexing and fsync use
the same NativeChunkSink as the existing thread backend.
"""
from collections import Counter, deque
import json
import multiprocessing as mp
from multiprocessing.shared_memory import SharedMemory
import os
from pathlib import Path
import queue
import shutil
import sys
import threading
import time
import zlib

from session import HEADER, MAX_METADATA, MAX_PAYLOAD, NativeChunkSink, encode_metadata


def _write_process(directory, stream, shm_name, slot_bytes, slot_count, commands, responses, settings):
    from safety import install_guard
    install_guard()
    memory = sink = None
    error = None
    parent_missing = False
    parent = mp.parent_process()
    if stream == "camera":
        try:
            Path("/proc/thread-self/comm").write_text("camera-writer")
        except OSError:
            pass
    started_cpu = time.process_time()
    codec_version=None
    affinity = None
    try:
        recorder_cpu = os.getenv("CARLTRON_RECORDER_CPU") if stream == "camera" else None
        if recorder_cpu is not None:
            os.sched_setaffinity(0, {int(recorder_cpu)})
        if hasattr(os, "sched_getaffinity"):
            affinity = sorted(os.sched_getaffinity(0))
        memory = SharedMemory(name=shm_name)
        if settings['compression'] in ('zstd-1','zstd-delta-1'):
            from native_zstd import version
            codec_version=version() # Fail before readiness if the installed codec is missing.
        sink = NativeChunkSink(directory, stream, **{key: settings[key]
            for key in ("chunk_bytes", "quota_bytes", "min_free_bytes", "overlap_sync")})
        responses.send({"kind": "ready", "pid": os.getpid(),'codec_library_version':codec_version})
        while True:
            try:
                descriptor = commands.get(timeout=.25)
            except queue.Empty:
                if parent is not None and not parent.is_alive():
                    parent_missing = True
                    raise RuntimeError("Native writer owner exited without closing the session")
                continue
            if descriptor is None:
                break
            slot, seq, info, length = descriptor
            if not 0 <= slot < slot_count or not 0 <= length <= slot_bytes or len(info) > MAX_METADATA:
                raise ValueError("Shared native descriptor exceeds bounds")
            row = json.loads(info)
            if row["stream"] != stream or row["seq"] != seq:
                raise ValueError("Shared native descriptor identity differs")
            if settings["write_delay_s"]:
                time.sleep(settings["write_delay_s"])  # local synthetic test only
            queued_bytes=HEADER.size+len(info)+length
            with memory.buf[slot*slot_bytes:slot*slot_bytes+length] as payload:
                stored=payload
                if settings['compression']!='none':
                    predictor=None;candidate=payload
                    if settings['compression']=='zstd-delta-1':
                        from frame_predictor import predict
                        lag=row['metadata']['stride']
                        candidate=predict(payload,lag)
                        predictor=dict(kind='modulo8_previous_row',lag_bytes=lag)
                    if settings['compression'] in ('zstd-1','zstd-delta-1'):
                        from native_zstd import compress
                        compressed=compress(candidate)
                    else:compressed=zlib.compress(payload,level=1)
                    if len(compressed)<length:
                        row.update(storage_codec='zstd' if settings['compression'] in ('zstd-1','zstd-delta-1') else 'zlib',uncompressed_payload_bytes=length)
                        if predictor:row['payload_predictor']=predictor
                        info=encode_metadata(row);stored=compressed
                size = sink.write(info, stored)
            responses.send({"kind": "written", "slot": slot, "seq": seq,
                "bytes": queued_bytes, "stored_bytes":size})
    except Exception as exc:
        error = f"{type(exc).__name__}: {exc}"
    finally:
        if sink:
            try:
                sink.close_chunk()
            except Exception as exc:
                error = error or f"{type(exc).__name__}: {exc}"
        if memory:
            memory.close()  # The creating parent alone owns unlink.
            if parent_missing:
                # The creator is confirmed dead, so it cannot perform cleanup.
                try:
                    memory.unlink()
                except FileNotFoundError:
                    pass
        try:
            responses.send({"kind": "final", "error": error,
                "written": sink.records_written if sink else 0, "bytes": sink.bytes_written if sink else 0,
                "maximum_chunk_sync_ms": sink.max_sync_ns/1e6 if sink else 0,
                "chunk_sync_calls": sink.sync_calls if sink else 0,
                "writer_cpu_affinity": affinity,
                "chunk_sync_intervals_ns": sink.sync_intervals if sink else None,
                "chunks": sink.chunks if sink else [], "worker_cpu_s": time.process_time()-started_cpu})
        except (BrokenPipeError, EOFError, OSError):
            pass  # A dead owner cannot receive a final result; no completion is created.
        responses.close()


class SharedMemoryWriter:
    def __init__(self, directory, stream, *, queue_bytes=32*1024**2, slot_bytes=2*1024**2,
                 chunk_bytes=128*1024**2, quota_bytes=2*1024**3,
                 min_free_bytes=1024**3, write_delay_s=0, compression='none', overlap_sync=False):
        if min(queue_bytes, slot_bytes, chunk_bytes, quota_bytes) <= 0 or min_free_bytes < 0 or write_delay_s < 0:
            raise ValueError("Invalid shared native writer budget")
        if slot_bytes > MAX_PAYLOAD or queue_bytes < slot_bytes:
            raise ValueError("Shared native queue must contain at least one bounded slot")
        if compression not in ('none','zlib-1','zstd-1','zstd-delta-1'):
            raise ValueError('Only explicit lossless native payload codecs are allowed')
        self.compression=compression
        self.overlap_sync = overlap_sync
        self.directory, self.stream = Path(directory), stream
        self.queue_bytes, self.slot_bytes = queue_bytes, slot_bytes
        self.slot_count = queue_bytes//slot_bytes
        self.shared_bytes = self.slot_count*slot_bytes
        if sys.platform == "linux" and shutil.disk_usage("/dev/shm").free < self.shared_bytes+16*1024**2:
            raise OSError("Shared-memory capacity safety reserve reached")
        self.lock = threading.RLock()
        self.free = deque(range(self.slot_count))
        self.inflight = {}
        self.stats = Counter(attempted=0, accepted=0, written=0, overflow=0,
            rejected=0, pending_bytes=0, peak_pending_bytes=0, bytes=0)
        self.closed, self.error, self.final = False, None, None
        self.pipe_finished = False
        self.next_seq, self.last_available = 0, -1
        self.chunks = []
        self.memory = SharedMemory(create=True, size=self.shared_bytes)
        context = mp.get_context("spawn")  # Never fork already running sensor threads.
        self.commands = context.Queue(maxsize=self.slot_count)
        self.responses, sender = context.Pipe(duplex=False)
        self.process = context.Process(target=_write_process, name="NativeCameraWriter",
            args=(str(directory), stream, self.memory.name, slot_bytes, self.slot_count,
                self.commands, sender, {"chunk_bytes": chunk_bytes, "quota_bytes": quota_bytes,
                    "min_free_bytes": min_free_bytes, "write_delay_s": write_delay_s,
                    'compression':compression, 'overlap_sync':overlap_sync}))
        self.process.daemon = True
        try:
            self.process.start()
            sender.close()
            if not self.responses.poll(10):
                raise TimeoutError("Native writer process did not become ready")
            ready = self.responses.recv()
            if ready.get("kind") != "ready" or ready.get("pid") != self.process.pid:
                raise RuntimeError("Native writer initialization failed: "+str(ready))
            self.codec_library_version=ready.get('codec_library_version')
        except BaseException:
            if self.process.pid and self.process.is_alive():
                self.process.terminate()
                self.process.join(2)
            sender.close()
            self._release()
            raise

    @property
    def pid(self):
        return self.process.pid

    def _release(self):
        self.commands.cancel_join_thread()
        self.commands.close()
        self.responses.close()
        self.memory.close()
        self.memory.unlink()

    def _drain(self):
        while not self.pipe_finished:
            try:
                if not self.responses.poll():
                    break
                message = self.responses.recv()
            except (EOFError, OSError):
                self.pipe_finished = True
                break
            if message["kind"] == "written":
                slot, seq = message["slot"], message["seq"]
                expected = self.inflight.pop(slot, None)
                if expected != (seq, message["bytes"]):
                    self.error = "Native writer acknowledged an unexpected slot/sequence/size"
                    continue
                self.free.appendleft(slot)  # Reuse resident pages before faulting new slots.
                self.stats["pending_bytes"] -= message["bytes"]
                self.stats["written"] += 1
                self.stats["native_bytes"] += message["bytes"]
                self.stats["bytes"] += message["stored_bytes"]
            elif message["kind"] == "final":
                self.final = message
                self.chunks = message["chunks"]
                self.error = self.error or message["error"]
            else:
                self.error = "Unexpected native writer response"
        if not self.closed and not self.process.is_alive() and self.final is None:
            self.error = self.error or "Native writer process exited without a final result"

    def submit(self, *, payload, **fields):
        if not isinstance(payload, bytes):
            raise TypeError("Supply an owned immutable bytes snapshot")
        return self.submit_planes(planes=(payload,), **fields)

    def submit_planes(self, *, source_ns, source_clock, received_ns, available_ns, planes, metadata=None,
                      copy_timestamp_field=None):
        if source_ns is not None and (not isinstance(source_ns, int) or source_ns < 0):
            raise ValueError("Invalid native timestamp")
        if not source_clock or not isinstance(received_ns, int) or not isinstance(available_ns, int):
            raise ValueError("Clock domain and integer receive/availability times required")
        if received_ns < 0 or available_ns < received_ns:
            raise ValueError("Availability precedes receipt")
        views = []
        try:
            for plane in planes:
                views.append(memoryview(plane).cast("B"))
            length = sum(view.nbytes for view in views)
            if length > self.slot_bytes or length > MAX_PAYLOAD:
                raise ValueError("Native image exceeds shared slot size")
            extra = encode_metadata(metadata or {})
            if len(extra) > MAX_METADATA//2:
                raise ValueError("Native metadata exceeds schema bounds")
            with self.lock:
                if available_ns < self.last_available:
                    raise ValueError("Availability must be nondecreasing within each stream")
                self.last_available = available_ns
                seq = self.next_seq
                self.next_seq += 1
                self.stats["attempted"] += 1
                if not self.closed:
                    self._drain()
                if self.closed or self.error or self.final is not None:
                    self.stats["rejected"] += 1
                    return False
                info = encode_metadata({"stream": self.stream, "seq": seq, "source_ns": source_ns,
                    "source_clock": source_clock, "received_ns": received_ns,
                    "available_ns": available_ns, "metadata": json.loads(extra)})
                size = HEADER.size+len(info)+length
                if not self.free or self.stats["pending_bytes"]+size+(32 if copy_timestamp_field else 0) > self.queue_bytes:
                    self.stats["overflow"] += 1
                    return False
                slot = self.free.popleft()
                cursor = slot*self.slot_bytes
                for view in views:
                    self.memory.buf[cursor:cursor+view.nbytes] = view
                    cursor += view.nbytes
                if copy_timestamp_field:
                    fields = json.loads(extra)
                    fields[copy_timestamp_field] = time.monotonic_ns()
                    info = encode_metadata({"stream": self.stream, "seq": seq, "source_ns": source_ns,
                        "source_clock": source_clock, "received_ns": received_ns,
                        "available_ns": available_ns, "metadata": fields})
                    size = HEADER.size+len(info)+length
                    if self.stats["pending_bytes"]+size > self.queue_bytes:
                        self.free.appendleft(slot)
                        self.stats["overflow"] += 1
                        return False
                self.inflight[slot] = (seq, size)
                try:
                    self.commands.put_nowait((slot, seq, info, length))
                except queue.Full:
                    self.inflight.pop(slot)
                    self.free.appendleft(slot)
                    self.stats["overflow"] += 1
                    return False
                self.stats["accepted"] += 1
                self.stats["pending_bytes"] += size
                self.stats["peak_pending_bytes"] = max(self.stats["peak_pending_bytes"], self.stats["pending_bytes"])
                return True
        finally:
            for view in views:
                view.release()

    def status(self):
        """Drain only completed-write acknowledgements; never wait for storage."""
        with self.lock:
            if not self.closed:
                self._drain()
            return {**self.stats, 'error': self.error, 'queue_bytes': self.queue_bytes}

    def stop(self, timeout_s=10):
        if hasattr(self, "result"):
            return self.result
        deadline = time.monotonic()+max(0, timeout_s)
        with self.lock:
            self.closed = True
            self._drain()
        sent_stop = False
        while time.monotonic() < deadline:
            with self.lock:
                self._drain()
            if not self.process.is_alive():
                break
            if not sent_stop:
                try:
                    self.commands.put_nowait(None)
                    sent_stop = True
                except queue.Full:
                    pass
            self.process.join(min(.01, max(0, deadline-time.monotonic())))
        with self.lock:
            self._drain()
            if self.process.is_alive():
                self.error = self.error or "Native writer process did not drain before deadline"
                self.process.terminate()  # Only our own writer, never any robot service.
                self.process.join(2)
                if self.process.is_alive():
                    self.process.kill()
                    self.process.join(2)
            if self.final is None:
                self.error = self.error or "Native writer has no synchronized final result"
            elif self.final["written"] != self.stats["written"] or self.final["bytes"] != self.stats["bytes"]:
                self.error = self.error or "Native writer final counts disagree with acknowledgements"
            if self.process.exitcode not in (None, 0):
                self.error = self.error or f"Native writer exited with code {self.process.exitcode}"
            alive = self.process.is_alive()
            self.result = {**self.stats, "error": self.error, "writer_alive": alive,
                "complete": not alive and not self.error and self.stats["attempted"] == self.stats["written"],
                "chunks": list(self.chunks), "backend": "shared_memory_process", "worker_pid": self.pid,
                "worker_exitcode": self.process.exitcode, "shared_bytes": self.shared_bytes,
                'compression':self.compression, 'overlap_sync':self.overlap_sync,
                'codec_library_version':self.codec_library_version,
                "slot_bytes": self.slot_bytes, "slot_count": self.slot_count,
                "worker_cpu_s": self.final.get("worker_cpu_s") if self.final else None}
            if self.final:
                self.result.update(maximum_chunk_sync_ms=self.final.get('maximum_chunk_sync_ms'),
                    chunk_sync_calls=self.final.get('chunk_sync_calls'),
                    chunk_sync_intervals_ns=self.final.get('chunk_sync_intervals_ns'),
                    writer_cpu_affinity=self.final.get('writer_cpu_affinity'))
            self._release()
            return self.result
