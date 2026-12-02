"""Hardware-independent recorder/replay prototype. Standard library only.

No robot module imports, device access, service control or actuator interface.
Payloads are immutable native bytes; sensor adapters remain a separate task.
"""
from __future__ import annotations

from collections import Counter, deque
import hashlib
import json
import os
from pathlib import Path
import shutil
import struct
import threading
import time
import zlib

MAGIC = b"CTRLOG1\n"
HEADER = struct.Struct("<8sIII")
MAX_METADATA = 1024 * 1024
MAX_PAYLOAD = 16 * 1024 * 1024


class IntegrityError(ValueError):
    pass


def encode_metadata(value):
    return json.dumps(value, ensure_ascii=True, separators=(",", ":"), allow_nan=False).encode()


def save_json_new(path, value):
    """Exclusive, flushed report plus Linux directory-entry sync at finalization."""
    path = Path(path)
    raw = json.dumps(value, indent=2, allow_nan=False, default=str)+"\n"
    with path.open("x", encoding="utf-8") as handle:
        handle.write(raw)
        handle.flush()
        os.fsync(handle.fileno())
    if os.name == "posix":
        descriptor = os.open(str(path.parent), os.O_RDONLY | os.O_DIRECTORY)
        try: os.fsync(descriptor)
        finally: os.close(descriptor)


class NativeChunkSink:
    """Synchronous format writer, shared by thread and process backends."""
    def __init__(self, directory, stream, *, chunk_bytes, quota_bytes, min_free_bytes, overlap_sync=False):
        self.directory, self.stream = Path(directory), stream
        self.chunk_bytes, self.quota_bytes, self.min_free_bytes = chunk_bytes, quota_bytes, min_free_bytes
        self.file = self.index = None
        self.offset = self.bytes_written = self.records_written = 0
        self.chunks = []
        self.max_sync_ns=self.sync_calls=0
        self.sync_intervals = [] if stream == "camera" else None
        self.sync_executor = self.pending_sync = None
        if overlap_sync:
            from concurrent.futures import ThreadPoolExecutor
            self.sync_executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix="camera-chunk-sync")

    def _sync_handles(self, handles):
        # Close both handles even when flush/fsync fails; the caller retains the
        # failure and never marks such a session complete.
        error = None
        for handle in handles:
            if handle:
                started=time.monotonic_ns()
                try:
                    handle.flush()
                    os.fsync(handle.fileno())
                    if self.stream == "camera" and Path(handle.name).suffix == ".ctr" and hasattr(os, "POSIX_FADV_DONTNEED"):
                        # Once durable, these large frames are only read back after the mission.
                        try:
                            os.posix_fadvise(handle.fileno(), 0, 0, os.POSIX_FADV_DONTNEED)
                        except OSError:
                            pass
                except Exception as exc:
                    error = error or exc
                finally:
                    try:
                        handle.close()
                    except OSError as exc:
                        error = error or exc
                    end = time.monotonic_ns()
                    self.max_sync_ns=max(self.max_sync_ns,end-started)
                    if self.sync_intervals is not None:
                        self.sync_intervals.append((Path(handle.name).name, started, end))
                    self.sync_calls+=1
        if error:
            raise error

    def _wait_for_sync(self):
        if self.pending_sync is not None:
            pending, self.pending_sync = self.pending_sync, None
            pending.result()

    def _rotate_chunk(self):
        # At most one previous data/index pair can still be flushing. Bound
        # outstanding dirty data even if sustained storage throughput drops.
        self._wait_for_sync()
        if self.file is None:
            return
        handles = self.file, self.index
        if self.sync_executor is None:
            self.file = self.index = None
            self._sync_handles(handles)
        else:
            self.pending_sync = self.sync_executor.submit(self._sync_handles, handles)
            self.file = self.index = None

    def close_chunk(self):
        try:
            self._wait_for_sync()
        finally:
            handles = self.file, self.index
            self.file = self.index = None
            try:
                self._sync_handles(handles)
            finally:
                if self.sync_executor is not None:
                    self.sync_executor.shutdown()
                    self.sync_executor = None

    def _reserve(self, size):
        if self.bytes_written+size > self.quota_bytes:
            raise OSError("Stream byte quota exhausted")
        if shutil.disk_usage(self.directory).free < self.min_free_bytes+size:
            raise OSError("Free-space reserve reached")

    def write(self, info, payload):
        self._reserve(HEADER.size+len(info)+len(payload))
        return self._write_reserved(info,payload)

    def write_batch(self, records):
        """One reserve check for a bounded batch; retain every native record."""
        self._reserve(sum(HEADER.size+len(info)+len(payload) for info,payload in records))
        return [self._write_reserved(info,payload) for info,payload in records]

    def _write_reserved(self, info, payload):
        size = HEADER.size+len(info)+len(payload)
        if self.file is None or (self.offset and self.offset+size > self.chunk_bytes):
            self._rotate_chunk()
            name = f"{self.stream}-{len(self.chunks):04d}.ctr"
            self.file = (self.directory/name).open("xb")
            self.index = (self.directory/(name+".index.jsonl")).open("x", encoding="utf-8")
            self.chunks.append(name)
            self.offset = 0
        crc = zlib.crc32(payload, zlib.crc32(info))
        self.file.write(HEADER.pack(MAGIC, len(info), len(payload), crc))
        self.file.write(info)
        self.file.write(payload)
        row = json.loads(info)
        self.index.write(json.dumps({"offset": self.offset, "bytes": size,
            "seq": row["seq"], "available_ns": row["available_ns"]})+"\n")
        self.offset += size
        self.bytes_written += size
        self.records_written += 1
        return size


class StreamWriter:
    """One bounded writer queue per stream; a full camera queue cannot fill OTOS's.

    submit never waits for disk/queue space. It still takes a short Python lock;
    this is not a hard-real-time guarantee. Count limits include in-flight data.
    """

    def __init__(self, directory, stream, *, queue_bytes=8*1024*1024,
                 chunk_bytes=64*1024*1024, quota_bytes=512*1024*1024,
                 min_free_bytes=1024*1024*1024, write_delay_s=0):
        if min(queue_bytes, chunk_bytes, quota_bytes) <= 0 or min_free_bytes < 0:
            raise ValueError("Invalid recorder budget")
        self.directory, self.stream = Path(directory), stream
        self.queue_bytes, self.chunk_bytes = queue_bytes, chunk_bytes
        self.quota_bytes, self.min_free_bytes = quota_bytes, min_free_bytes
        self.write_delay_s = write_delay_s  # mock-only injected storage delay
        self.cv = threading.Condition()
        self.queue = deque()
        self.stats = Counter(attempted=0, accepted=0, written=0, overflow=0,
                             rejected=0, pending_bytes=0, peak_pending_bytes=0, bytes=0)
        self.error = None
        self.closed = False
        self.sink = NativeChunkSink(directory, stream, chunk_bytes=chunk_bytes,
            quota_bytes=quota_bytes, min_free_bytes=min_free_bytes)
        self.chunks = self.sink.chunks
        self.next_seq = 0
        self.last_available = -1
        self.thread = threading.Thread(target=self._run, name="record-"+stream, daemon=True)
        self.thread.start()

    def submit(self, *, source_ns, source_clock, received_ns, available_ns, payload,
               metadata=None):
        if not isinstance(payload, bytes):
            raise TypeError("Supply an owned immutable bytes snapshot, not a reused device buffer")
        if source_ns is not None and (not isinstance(source_ns, int) or source_ns < 0):
            raise ValueError("Invalid native timestamp")
        if not source_clock or not isinstance(received_ns, int) or not isinstance(available_ns, int):
            raise ValueError("Clock domain and integer receive/availability times required")
        if received_ns < 0 or available_ns < received_ns:
            raise ValueError("Availability precedes receipt")
        extra = encode_metadata(metadata or {})  # also copies caller-owned metadata
        if len(extra) > MAX_METADATA//2 or len(payload) > MAX_PAYLOAD:
            raise ValueError("Record exceeds schema bounds")
        with self.cv:
            if available_ns < self.last_available:
                raise ValueError("Availability must be nondecreasing within each stream")
            self.last_available = available_ns
            seq = self.next_seq
            self.next_seq += 1
            self.stats["attempted"] += 1
            if self.closed or self.error:
                self.stats["rejected"] += 1
                return False
            info = encode_metadata({"stream": self.stream, "seq": seq, "source_ns": source_ns,
                "source_clock": source_clock, "received_ns": received_ns,
                "available_ns": available_ns, "metadata": json.loads(extra)})
            size = HEADER.size + len(info) + len(payload)
            if self.stats["pending_bytes"] + size > self.queue_bytes:
                self.stats["overflow"] += 1
                return False
            self.queue.append((info, payload, size))
            self.stats["pending_bytes"] += size
            self.stats["peak_pending_bytes"] = max(self.stats["peak_pending_bytes"], self.stats["pending_bytes"])
            self.stats["accepted"] += 1
            self.cv.notify()
            return True

    def _finish_chunk(self):
        self.sink.close_chunk()

    def _write(self, info, payload, size):
        written = self.sink.write(info, payload)
        self.stats["bytes"] += written
        self.stats["written"] += 1

    def _run(self):
        try:
            while True:
                with self.cv:
                    self.cv.wait_for(lambda: self.queue or self.closed)
                    if not self.queue:
                        break
                    batch=[self.queue.popleft()]
                    size=batch[0][2]
                    while self.queue and len(batch)<256 and size+self.queue[0][2]<=256*1024:
                        batch.append(self.queue.popleft());size+=batch[-1][2]
                if self.write_delay_s or len(batch)==1:
                    for info,payload,item_size in batch:
                        if self.write_delay_s:time.sleep(self.write_delay_s)
                        self._write(info,payload,item_size)
                else:
                    try:
                        self.sink.write_batch([(info,payload) for info,payload,_ in batch])
                    finally:
                        # Retain an accurate written prefix even if a later
                        # file/index write in the batch fails. No false success.
                        self.stats['bytes']=self.sink.bytes_written
                        self.stats['written']=self.sink.records_written
                with self.cv:
                    self.stats["pending_bytes"] -= size
        except Exception as e:
            with self.cv:
                self.error = f"{type(e).__name__}: {e}"
                self.queue.clear()
        finally:
            try:
                self._finish_chunk()
            except Exception as e:
                self.error = f"{type(e).__name__}: {e}"

    def status(self):
        """Nonwaiting health snapshot, with no storage synchronization."""
        with self.cv:
            return {**self.stats, 'error': self.error, 'queue_bytes': self.queue_bytes,
                'writer_alive': self.thread.is_alive(),
                'maximum_chunk_sync_ms': self.sink.max_sync_ns/1e6}

    def stop(self, timeout_s=10):
        with self.cv:
            self.closed = True
            self.cv.notify_all()
        self.thread.join(timeout_s)
        alive = self.thread.is_alive()
        stats = dict(self.stats)
        return {**stats, "error": self.error, "writer_alive": alive,
                'maximum_chunk_sync_ms':self.sink.max_sync_ns/1e6,'chunk_sync_calls':self.sink.sync_calls,
                "complete": not alive and not self.error and stats["attempted"] == stats["written"],
                "chunks": list(self.chunks)}


class Session:
    """New directory only; interrupted recordings retain an unfinished manifest."""

    def __init__(self, directory, *, streams, context, clock_domain="recorder_host:CLOCK_MONOTONIC"):
        if not streams or any(not name.replace("_", "").isalnum() for name in streams):
            raise ValueError("Use nonempty alphanumeric stream identifiers")
        if any(row.get("role") not in {"sensor", "reference", "diagnostic", "actuation"} for row in streams.values()):
            raise ValueError("Declare stream roles")
        if any(row.get("backend", "thread") not in {"thread", "shared_memory_process"} for row in streams.values()):
            raise ValueError("Unknown native writer backend")
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=False)
        self.manifest = {"schema": "carltron-sensor-session-prototype-1", "closed": False,
            "complete": False, "clock": clock_domain, "streams": streams,
            "context": context, "created_monotonic_ns": time.monotonic_ns()}
        # Reject unserializable context before starting writer threads.
        self._save("manifest.json", self.manifest)
        self.writers = {}
        try:
            for name, row in streams.items():
                factory = StreamWriter
                if row.get("backend") == "shared_memory_process":
                    from process_writer import SharedMemoryWriter
                    factory = SharedMemoryWriter
                self.writers[name] = factory(self.directory, name, **row.get("writer", {}))
        except Exception:
            for writer in self.writers.values():
                writer.stop()
            raise

    def _save(self, name, value):
        save_json_new(self.directory/name, value)

    def close(self, timeout_s=10):
        if hasattr(self, "result"):
            return self.result
        deadline = time.monotonic()+timeout_s
        results = {name: writer.stop(max(0, deadline-time.monotonic())) for name, writer in self.writers.items()}
        self.result = {**self.manifest, "closed": True, "results": results,
            "complete": all(row["complete"] and (row["attempted"] > 0 or
                self.manifest["streams"][name].get("required", True) is False)
                for name, row in results.items())}
        self._save("completion.json", self.result)
        return self.result


def read_chunk(path, *, recover_tail=False):
    """Validate sequential records; the optional recovery stops only at a torn tail.

    CRC mismatch always fails. Recovery does not guess across corrupt bytes.
    The index is an acceleration hint, not the authority for valid data.
    """
    with Path(path).open("rb") as f:
        yield from read_records(f, recover_tail=recover_tail)


def read_records(f, *, recover_tail=False):
    """Same strict record parser for an open binary stream, including tar members.

    The caller owns the stream. No extraction, seeking or hardware is needed.
    """
    while True:
        header = f.read(HEADER.size)
        if not header:
            return
        if len(header) != HEADER.size:
            if recover_tail:
                return
            raise IntegrityError("Truncated record header")
        magic, n_info, n_payload, crc = HEADER.unpack(header)
        if magic != MAGIC or n_info > MAX_METADATA or n_payload > MAX_PAYLOAD:
            raise IntegrityError("Invalid record bounds or signature")
        info, payload = f.read(n_info), f.read(n_payload)
        if len(info) != n_info or len(payload) != n_payload:
            if recover_tail:
                return
            raise IntegrityError("Truncated record payload")
        if zlib.crc32(payload, zlib.crc32(info)) != crc:
            raise IntegrityError("Record CRC mismatch")
        row=json.loads(info)
        if 'storage_codec' in row:
            length=row.get('uncompressed_payload_bytes')
            if row['storage_codec'] not in ('zlib','zstd') or type(length) is not int or not 0<=length<=MAX_PAYLOAD:
                raise IntegrityError('Invalid native payload codec or decoded length')
            if row['storage_codec']=='zstd':
                from native_zstd import decompress
                try:payload=decompress(payload,length)
                except ValueError as error:raise IntegrityError('Invalid compressed native payload: '+str(error)) from error
                if 'payload_predictor' in row:
                    predictor=row['payload_predictor']
                    if not isinstance(predictor,dict) or set(predictor)!={'kind','lag_bytes'} or predictor['kind']!='modulo8_previous_row':
                        raise IntegrityError('Unsupported native payload predictor')
                    from frame_predictor import restore
                    try:payload=restore(payload,predictor['lag_bytes'])
                    except ValueError as error:raise IntegrityError('Invalid native payload predictor: '+str(error)) from error
                yield row,payload
                continue
            try:
                decoder=zlib.decompressobj()
                payload=decoder.decompress(payload,length+1)
                if (len(payload)!=length or not decoder.eof or decoder.unconsumed_tail or decoder.unused_data):
                    raise IntegrityError('Lossless native payload length/termination mismatch')
            except zlib.error as error:
                raise IntegrityError('Invalid compressed native payload') from error
        yield row, payload


def replay(directory, *, include_reference=False):
    """Merge stream heads by original availability, without future sensor leakage.

    This returns a virtual time, not a wall-clock guarantee. Source times remain
    native and must not be compared across clocks without a recorded mapping.
    """
    import heapq
    directory = Path(directory)
    manifest = json.loads((directory/"completion.json").read_text())
    if not manifest["complete"]:
        raise IntegrityError("Incomplete session; inspect losses before using a complete replay")
    def stream_events(name):
        previous_seq, previous_t = -1, -1
        for chunk in manifest["results"][name]["chunks"]:
            if Path(chunk).name != chunk:
                raise IntegrityError("Invalid chunk path")
            for row, payload in read_chunk(directory/chunk):
                if row["stream"] != name or row["seq"] != previous_seq+1 or row["available_ns"] < previous_t:
                    raise IntegrityError("Stream sequence or clock discontinuity")
                previous_seq, previous_t = row["seq"], row["available_ns"]
                yield row, payload
        if previous_seq+1 != manifest["results"][name]["written"]:
            raise IntegrityError("Missing recorded messages")
    heads = []
    for name, row in manifest["streams"].items():
        if row["role"] != "sensor" and not include_reference:
            continue
        it = iter(stream_events(name))
        first = next(it, None)
        if first:
            heapq.heappush(heads, (first[0]["available_ns"], name, first[0]["seq"], first, it))
    while heads:
        at, name, seq, event, it = heapq.heappop(heads)
        yield at, event[0], event[1]
        following = next(it, None)
        if following:
            heapq.heappush(heads, (following[0]["available_ns"], name, following[0]["seq"], following, it))


def replay_digest(directory):
    h = hashlib.sha256()
    count = 0
    for at, row, payload in replay(directory):
        h.update(encode_metadata(row))
        h.update(payload)
        count += 1
    return {"events": count, "sha256": h.hexdigest()}
