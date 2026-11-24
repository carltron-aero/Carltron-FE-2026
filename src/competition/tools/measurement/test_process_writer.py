"""Spawned-writer tests use small local synthetic buffers, never cameras."""
from pathlib import Path
from multiprocessing.shared_memory import SharedMemory
import multiprocessing as mp
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from session import NativeChunkSink, Session, encode_metadata, read_chunk


def owner_fixture(directory, response):
    session = Session(directory, context={"mock": True}, streams={"camera": {"role": "sensor",
        "backend": "shared_memory_process", "writer": {"queue_bytes": 65536, "slot_bytes": 4096, "min_free_bytes": 0}}})
    writer = session.writers["camera"]
    response.send(writer.memory.name)
    response.close()
    while True:
        time.sleep(.1)  # The test terminates only this synthetic owner process.


class ProcessWriterTests(unittest.TestCase):
    def setUp(self):
        base = Path(__file__).resolve().parents[2]/"output/measurement_tests"
        base.mkdir(parents=True, exist_ok=True)
        self.temp = tempfile.TemporaryDirectory(dir=base)
        self.root = Path(self.temp.name)
        self.sessions = []

    def tearDown(self):
        for session in self.sessions:
            session.close(timeout_s=3)
        self.temp.cleanup()

    def create(self, **options):
        writer = {"queue_bytes": 65536, "slot_bytes": 4096, "min_free_bytes": 0, **options}
        session = Session(self.root/f"session-{len(self.sessions)}", context={"mock": True},
            streams={"camera": {"role": "sensor", "backend": "shared_memory_process", "writer": writer}})
        self.sessions.append(session)
        return session, session.writers["camera"]

    def send(self, writer, n=0, payload=b"native"):
        return writer.submit(payload=payload, source_ns=100+n, source_clock="mock",
            received_ns=n+1, available_ns=n+2, metadata={"sequence": n})

    def test_compression_writer_rotates_while_previous_chunk_syncs(self):
        sink = NativeChunkSink(self.root, "camera", chunk_bytes=1, quota_bytes=4096,
                               min_free_bytes=0, overlap_sync=True)
        entered, release = threading.Event(), threading.Event()
        original = sink._sync_handles
        def delayed(handles):
            entered.set()
            if not release.wait(2):
                raise TimeoutError("rotation blocked the next frame")
            original(handles)
        try:
            with patch.object(sink, "_sync_handles", side_effect=delayed):
                for seq in range(2):
                    sink.write(encode_metadata(dict(seq=seq,available_ns=seq)), b"abc")
                self.assertTrue(entered.wait(1))
                self.assertEqual(sink.records_written, 2)
        finally:
            release.set()
            sink.close_chunk()
        self.assertEqual(sink.sync_calls, 4)

    def test_failed_previous_chunk_fails_finalization_and_closes_current(self):
        sink = NativeChunkSink(self.root, "camera", chunk_bytes=1, quota_bytes=4096,
                               min_free_bytes=0, overlap_sync=True)
        sink.write(encode_metadata(dict(seq=0,available_ns=0)), b"abc")
        with patch("session.os.fsync", side_effect=OSError("injected storage error")):
            sink.write(encode_metadata(dict(seq=1,available_ns=1)), b"abc")
            with self.assertRaisesRegex(OSError, "injected storage error"):
                sink.close_chunk()
        self.assertIsNone(sink.file)
        self.assertIsNone(sink.index)
        self.assertEqual(sink.sync_calls, 4)

    def test_overlapped_camera_chunks_round_trip(self):
        session, writer = self.create(chunk_bytes=200, compression="zlib-1", overlap_sync=True)
        for n in range(6):
            self.assertTrue(self.send(writer, n, bytes([n])*200))
        result = session.close()
        self.assertTrue(result["complete"])
        row = result["results"]["camera"]
        self.assertTrue(row["overlap_sync"])
        self.assertGreater(len(row["chunks"]), 1)
        events = [r for chunk in row["chunks"] for r in read_chunk(session.directory/chunk)]
        self.assertEqual([payload for md,payload in events], [bytes([n])*200 for n in range(6)])

    def test_process_round_trip_exact_bytes_and_shared_memory_released(self):
        session, writer = self.create()
        name = writer.memory.name
        for n in range(6):
            self.assertTrue(self.send(writer, n, bytes([n])*200))
        result = session.close()
        self.assertTrue(result["complete"])
        row = result["results"]["camera"]
        self.assertEqual(row["written"], 6)
        self.assertEqual(row["worker_exitcode"], 0)
        events = [r for chunk in row["chunks"] for r in read_chunk(session.directory/chunk)]
        self.assertEqual([payload for md, payload in events], [bytes([n])*200 for n in range(6)])
        with self.assertRaises(FileNotFoundError):
            SharedMemory(name=name)

    def test_lossless_compression_retains_original_payload_and_tracks_physical_bytes(self):
        session,writer=self.create(compression='zlib-1')
        payload=b'YUV420-native-padding'*100
        for n in range(6):self.assertTrue(self.send(writer,n,payload))
        result=session.close();self.assertTrue(result['complete'])
        r=result['results']['camera']
        self.assertLess(r['bytes'],r['native_bytes'])
        rows=[row for chunk in r['chunks'] for row in read_chunk(session.directory/chunk)]
        self.assertEqual([raw for md,raw in rows],[payload]*6)
        self.assertTrue(all(md['storage_codec']=='zlib' and md['uncompressed_payload_bytes']==len(payload) for md,raw in rows))

    def test_lossless_codec_leaves_small_uncompressible_records_in_native_form(self):
        session,writer=self.create(compression='zlib-1')
        self.assertTrue(self.send(writer,payload=b'x'))
        result=session.close();self.assertTrue(result['complete'])
        md,raw=next(read_chunk(session.directory/result['results']['camera']['chunks'][0]))
        self.assertEqual(raw,b'x');self.assertNotIn('storage_codec',md)

    def test_native_zstd_round_trip_and_bounded_decode(self):
        from native_zstd import compress,decompress,version
        payload=bytearray(b'native camera planes including padding'*100)
        compressed=compress(payload)
        self.assertEqual(decompress(compressed,len(payload)),payload)
        self.assertTrue(version())
        with self.assertRaises(ValueError):decompress(compressed,len(payload)-1)
        with self.assertRaises(ValueError):decompress(compressed,17*1024**2)
        session,writer=self.create(compression='zstd-1')
        self.assertTrue(self.send(writer,payload=bytes(payload)))
        result=session.close();self.assertTrue(result['complete'])
        md,raw=next(read_chunk(session.directory/result['results']['camera']['chunks'][0]))
        self.assertEqual(raw,payload);self.assertEqual(md['storage_codec'],'zstd')

    def test_planes_and_metadata_are_copied_before_source_reuse(self):
        session, writer = self.create(write_delay_s=.05)
        planes = [bytearray(b"123456"), bytearray(b"uv")]
        md = {"gain": 2}
        before = time.monotonic_ns()
        self.assertTrue(writer.submit_planes(planes=planes, source_ns=None, source_clock="mock",
            received_ns=1, available_ns=2, metadata=md, copy_timestamp_field="copy_completed_ns"))
        planes[0][:] = b"XXXXXX"; md["gain"] = 99
        self.assertTrue(session.close()["complete"])
        row, raw = next(read_chunk(session.directory/"camera-0000.ctr"))
        self.assertEqual(raw, b"123456uv")
        self.assertEqual(row["metadata"]["gain"], 2)
        self.assertGreaterEqual(row["metadata"]["copy_completed_ns"], before)

    def test_binary_format_is_identical_to_thread_backend(self):
        session, writer = self.create()
        thread = Session(self.root/"thread", context={"mock": True},
            streams={"camera": {"role": "sensor", "writer": {"min_free_bytes": 0}}})
        self.sessions.append(thread)
        for n in range(5):
            for output in (writer, thread.writers["camera"]):
                self.assertTrue(self.send(output, n, bytes(range(200))*10))
        self.assertTrue(session.close()["complete"])
        self.assertTrue(thread.close()["complete"])
        self.assertEqual((session.directory/"camera-0000.ctr").read_bytes(),
                         (thread.directory/"camera-0000.ctr").read_bytes())

    def test_full_slots_do_not_overwrite_pending_frames(self):
        session, writer = self.create(queue_bytes=8192, slot_bytes=4096, write_delay_s=.2)
        self.assertTrue(self.send(writer, 0, b"first"))
        self.assertTrue(self.send(writer, 1, b"second"))
        self.assertFalse(self.send(writer, 2, b"would overwrite"))
        result = session.close()
        self.assertFalse(result["complete"])
        self.assertEqual(result["results"]["camera"]["overflow"], 1)
        self.assertEqual([p for r, p in read_chunk(session.directory/"camera-0000.ctr")], [b"first", b"second"])

    def test_child_quota_failure_is_preserved(self):
        session, writer = self.create(quota_bytes=1)
        self.send(writer)
        result = session.close()
        self.assertFalse(result["complete"])
        self.assertIn("quota", result["results"]["camera"]["error"])

    def test_child_exit_and_stop_deadline_never_report_success(self):
        session, writer = self.create()
        self.send(writer)
        writer.process.terminate()
        writer.process.join(2)
        result = session.close()
        self.assertFalse(result["complete"])
        self.assertIsNotNone(result["results"]["camera"]["error"])

    def test_hung_writer_deadline_releases_slots_and_reports_incomplete(self):
        session, writer = self.create(write_delay_s=3)
        name = writer.memory.name
        self.send(writer)
        result = session.close(timeout_s=.05)
        self.assertFalse(result["complete"])
        self.assertFalse(result["results"]["camera"]["writer_alive"])
        with self.assertRaises(FileNotFoundError):
            SharedMemory(name=name)

    def test_mutable_generic_payload_and_oversize_planes_rejected(self):
        session, writer = self.create()
        with self.assertRaises(TypeError):
            self.send(writer, payload=bytearray(b"mutable"))
        with self.assertRaises(ValueError):
            self.send(writer, payload=b"x"*5000)
        self.assertFalse(session.close()["complete"])

    def test_noncontiguous_plane_is_rejected(self):
        session, writer = self.create()
        with self.assertRaises(TypeError):
            writer.submit_planes(planes=[memoryview(b"1234")[::2]], source_ns=None,
                source_clock="mock", received_ns=1, available_ns=2)

    def test_dead_owner_does_not_leave_a_waiting_writer_or_shared_region(self):
        context = mp.get_context("spawn")
        receive, send = context.Pipe(duplex=False)
        owner = context.Process(target=owner_fixture, args=(str(self.root/"orphan-test"), send))
        owner.start(); send.close()
        try:
            self.assertTrue(receive.poll(10))
            name = receive.recv()
        finally:
            owner.terminate(); owner.join(2); receive.close()
        deadline = time.monotonic()+4
        released = False
        while time.monotonic() < deadline:
            try:
                region = SharedMemory(name=name)
            except FileNotFoundError:
                released = True
                break
            region.close()
            time.sleep(.05)
        self.assertTrue(released)
        self.assertFalse((self.root/"orphan-test/completion.json").exists())


if __name__ == "__main__":
    unittest.main(verbosity=2)
