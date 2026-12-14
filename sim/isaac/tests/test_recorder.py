"""tests/test_recorder.py -- the recorder's writer part and its frame checks, with fake arrays, a
fake sensor, pipes and FIFOs (build group F4).

Pass criteria: a (720, 1280, 3) uint8 frame is accepted and a wrong shape or dtype exits 6;
(None, info) from the sensor is counted and repeated; a full queue drops and counts and never
blocks the caller; BrokenPipeError (and a FIFO without a reader) marks the video failed and the
loop goes on; discard mode (no FIFO) numbers and logs the frames; holds and repeats show the
previous image with its sim time, and before the first grab the checked warm-up image (sim time
nan), so a first slot without data still gets a frame; per-segment counters; frames.csv is never
overwritten; close() is bounded and idempotent; the PNG stills decode to the frame. No Isaac
module is needed: the sensor API is faked. Every writer thread a test starts has ended when the
test ends, and no test's result depends on how the threads are scheduled.
"""
import contextlib
import csv
import errno
import os
import struct
import sys
import threading
import time
import types
import unittest
import zlib
from unittest import mock

import support  # noqa: F401  (sys.path)

from rgisaac import recorder, wire  # noqa: E402

SMALL = (4, 6)                  # (H, W) of the frames most tests use
LIVE = wire.LIVE_RES_HW         # (720, 1280)


class FakeFrame:
    """A duck-typed frame (.shape, .dtype, .tobytes()) of one fill byte."""

    def __init__(self, res_hw=SMALL, fill=0, shape=None, dtype="uint8", data=None):
        h, w = res_hw
        self.shape = (h, w, 3) if shape is None else shape
        self.dtype = dtype
        n = 1
        for d in self.shape:
            n *= d
        self._data = data if data is not None else bytes([fill % 256]) * n

    def tobytes(self):
        return bytes(self._data)


class MutableFrame(FakeFrame):
    """A frame whose buffer the 'sensor' reuses: tobytes() copies the buffer as it is now."""

    def __init__(self, res_hw=SMALL, fill=0):
        super().__init__(res_hw, fill)
        self.buf = bytearray(self._data)

    def tobytes(self):
        return bytes(self.buf)


def image(fill, res_hw=SMALL):
    return bytes([fill]) * wire.frame_bytes(res_hw)


class ListSink:
    """A video sink that keeps every write."""

    def __init__(self):
        self.chunks = []
        self.closed = False

    def write(self, data):
        self.chunks.append(bytes(data))
        return len(data)

    def close(self):
        self.closed = True

    def data(self):
        return b"".join(self.chunks)


class GateSink(ListSink):
    """A sink whose write waits until the test releases it (entered is set at each write)."""

    def __init__(self, wait_s=20.0):
        super().__init__()
        self.entered = threading.Event()
        self.release = threading.Event()
        self.wait_s = wait_s

    def write(self, data):
        self.entered.set()
        if not self.release.wait(self.wait_s):
            raise OSError(errno.ETIMEDOUT, "test gate never released")
        return super().write(data)


class BreakingSink(ListSink):
    """A sink that accepts `ok` writes and then raises `exc` (an OSError subclass). With `gate`
    (a threading.Event) the first failing write waits for it (at most wait_s) before raising, so
    the test, not the thread scheduler, decides when the video fails."""

    def __init__(self, ok, exc=BrokenPipeError, gate=None, wait_s=20.0):
        super().__init__()
        self.ok = ok
        self.exc = exc
        self.gate = gate
        self.wait_s = wait_s

    def write(self, data):
        if len(self.chunks) >= self.ok:
            if self.gate is not None:
                self.gate.wait(self.wait_s)
            raise self.exc(errno.EPIPE, "Broken pipe")
        return super().write(data)


def read_frames_csv(path):
    with open(path, newline="") as f:
        rows = list(csv.reader(f))
    return rows[0], rows[1:]


def wait_until(pred, timeout=10.0):
    ev = threading.Event()
    for _ in range(int(timeout / 0.005)):
        if pred():
            return True
        ev.wait(0.005)
    return pred()


class WriterThreadHygiene(unittest.TestCase):
    """Fails a test that leaves a writer thread running."""

    def tearDown(self):
        left = [t for t in threading.enumerate() if t.name == "recorder-writer" and t.is_alive()]
        for t in left:
            t.join(5.0)
        left = [t for t in left if t.is_alive()]
        self.assertEqual(left, [], "writer threads left running")


# =============================================================================== frame checks
class CheckFrameTests(unittest.TestCase):
    def test_live_and_offline_resolutions_are_accepted(self):
        recorder.check_frame(FakeFrame(LIVE), LIVE)
        recorder.check_frame(FakeFrame(wire.OFFLINE_RES_HW), wire.OFFLINE_RES_HW)
        self.assertEqual(wire.frame_shape(LIVE), (720, 1280, 3))

    @support.needs_numpy
    def test_a_numpy_frame_is_accepted(self):
        import numpy as np
        recorder.check_frame(np.zeros((720, 1280, 3), dtype=np.uint8), LIVE)
        with self.assertRaises(wire.ExitError) as cm:
            recorder.check_frame(np.zeros((720, 1280, 4), dtype=np.uint8), LIVE)
        self.assertEqual(cm.exception.code, wire.EXIT_FIRST_FRAME)

    def test_a_wrong_shape_or_dtype_exits_6(self):
        cases = [((720, 1280, 4), "uint8"), ((1280, 720, 3), "uint8"), ((720, 1280), "uint8"),
                 ((720, 1280, 3), "float32"), ((720, 1280, 3), "uint16"),
                 ((1080, 1920, 3), "uint8")]
        for shape, dtype in cases:
            with self.subTest(shape=shape, dtype=dtype):
                frame = FakeFrame(LIVE, shape=shape, dtype=dtype, data=b"")
                with self.assertRaises(wire.ExitError) as cm:
                    recorder.check_frame(frame, LIVE)
                self.assertEqual(cm.exception.code, wire.EXIT_FIRST_FRAME)
                self.assertIn(str(shape), str(cm.exception))
                self.assertIn(dtype, str(cm.exception))
        with self.assertRaises(wire.ExitError) as cm:
            recorder.check_frame(object(), LIVE)
        self.assertEqual(cm.exception.code, wire.EXIT_FIRST_FRAME)


# =============================================================================== the writer
class FrameWriterTests(WriterThreadHygiene):
    def writer(self, sink, tmp=None, **kw):
        frame_log = None if tmp is None else os.path.join(tmp, wire.FILE_FRAMES)
        w = recorder.FrameWriter("video.raw", SMALL, frame_log=frame_log,
                                 opener=lambda _path: sink, log=self.notes.append, **kw)
        self.addCleanup(w.close)
        return w

    def setUp(self):
        self.notes = []

    def test_bytes_reach_the_stream_in_order_with_holds_and_repeats(self):
        sink = ListSink()
        with support.temp_dir() as tmp:
            w = self.writer(sink, tmp)
            self.assertEqual(w.put(FakeFrame(fill=1), sim_t=0.01), 0)
            self.assertEqual(w.put_hold(), 1)
            self.assertEqual(w.put_hold(), 2)
            self.assertEqual(w.put(FakeFrame(fill=2), sim_t=0.09), 3)
            self.assertEqual(w.put_repeat(), 4)
            w.close()
            header, rows = read_frames_csv(os.path.join(tmp, wire.FILE_FRAMES))
        self.assertEqual(tuple(header), wire.FRAMES_COLUMNS)
        self.assertEqual(rows, [["0", "grab", "0.010", "-"], ["1", "hold", "0.010", "-"],
                                ["2", "hold", "0.010", "-"], ["3", "grab", "0.090", "-"],
                                ["4", "repeat", "0.090", "-"]])
        self.assertEqual(sink.data(), image(1) * 3 + image(2) * 2)
        self.assertTrue(sink.closed)
        self.assertEqual(w.counters(), {"frames_written": 5, "frames_repeated": 1,
                                        "frames_held": 2, "frames_dropped": 0,
                                        "frames_discarded": 0, "video_failed": False,
                                        "write_errors": 0, "frames_queued": 0})
        self.assertEqual(tuple(w.counters()), recorder.WRITER_COUNTER_KEYS)

    def test_the_frame_is_copied_at_put(self):
        sink = GateSink()
        w = self.writer(sink)
        frame = MutableFrame(fill=7)
        self.assertEqual(w.put(frame, sim_t=1.0), 0)
        self.assertTrue(sink.entered.wait(10))      # the writer holds the bytes now
        frame.buf[:] = image(9)                     # the sensor reuses its array
        self.assertEqual(w.put(frame, sim_t=1.04), 1)
        sink.release.set()
        w.close()
        self.assertEqual(sink.data(), image(7) + image(9))

    def test_a_full_queue_drops_and_counts_and_never_blocks(self):
        sink = GateSink()
        with support.temp_dir() as tmp:
            w = self.writer(sink, tmp)
            w.segment("b01.1.none")
            self.assertEqual(w.put(FakeFrame(fill=0), sim_t=0.0), 0)
            self.assertTrue(sink.entered.wait(10))  # frame 0 is in the writer, the queue empty
            got = [w.put(FakeFrame(fill=i), sim_t=i * 0.04) for i in range(1, 9)]
            self.assertEqual(got, list(range(1, 9)))           # the queue holds 8
            self.assertIsNone(w.put(FakeFrame(fill=9), sim_t=0.36))   # full: dropped
            self.assertIsNone(w.put_repeat())
            self.assertIsNone(w.put_hold())
            c = w.counters()                        # counted when the index was given
            self.assertEqual((c["frames_dropped"], c["frames_written"], c["frames_queued"]),
                             (3, 9, 9))
            sink.release.set()
            w.close()
            _header, rows = read_frames_csv(os.path.join(tmp, wire.FILE_FRAMES))
        self.assertEqual([r[0] for r in rows], [str(i) for i in range(9)])
        self.assertEqual(sink.data(), b"".join(image(i) for i in range(9)))
        c = w.counters()
        self.assertEqual((c["frames_written"], c["frames_dropped"], c["frames_discarded"],
                          c["video_failed"], c["frames_queued"]), (9, 3, 0, False, 0))
        seg = w.segments()[0]
        self.assertEqual((seg["segment"], seg["frames_written"], seg["frames_dropped"],
                          seg["first_frame"], seg["last_frame"]), ("b01.1.none", 9, 3, 0, 8))

    def test_broken_pipe_marks_the_video_failed_and_the_loop_goes_on(self):
        gate = threading.Event()
        sink = BreakingSink(ok=2, gate=gate)        # frame 2's write breaks once the gate opens
        with support.temp_dir() as tmp:
            w = self.writer(sink, tmp)
            self.addCleanup(gate.set)               # runs before w.close (cleanups are LIFO)
            for i in range(5):                      # all five are queued before the pipe breaks
                self.assertEqual(w.put(FakeFrame(fill=i), sim_t=i * 0.04), i)
            self.assertFalse(w.failed)
            gate.set()
            self.assertTrue(wait_until(lambda: w.failed and w.counters()["frames_queued"] == 0))
            self.assertIsNone(w.put(FakeFrame(fill=5), sim_t=0.2))      # refused, counted
            self.assertIsNone(w.put_repeat())
            self.assertIsNone(w.put_hold())
            w.close()
            _header, rows = read_frames_csv(os.path.join(tmp, wire.FILE_FRAMES))
        self.assertEqual(sink.data(), image(0) + image(1))
        self.assertEqual(w.counters(), {"frames_written": 5, "frames_repeated": 0,
                                        "frames_held": 0, "frames_dropped": 0,
                                        "frames_discarded": 3, "video_failed": True,
                                        "write_errors": 1, "frames_queued": 0})
        self.assertEqual(len(rows), 5)              # rows for every frame given an index
        self.assertTrue(any("broken pipe" in n for n in self.notes), self.notes)

    def test_another_write_error_also_fails_the_video(self):
        sink = BreakingSink(ok=1, exc=OSError)
        w = self.writer(sink)
        w.put(FakeFrame(fill=1), sim_t=0.0)
        w.put(FakeFrame(fill=2), sim_t=0.04)
        self.assertTrue(wait_until(lambda: w.failed))
        w.close()
        c = w.counters()
        self.assertEqual((c["frames_written"], c["frames_discarded"], c["write_errors"],
                          c["frames_queued"]), (2, 0, 1, 0))
        self.assertEqual(sink.data(), image(1))     # the video ends at the failure

    def test_a_real_pipe_whose_reader_goes_away(self):
        r, wfd = os.pipe()
        got = bytearray()
        size = wire.frame_bytes(SMALL)

        def reader():
            with os.fdopen(r, "rb", buffering=0) as f:
                while len(got) < size:
                    chunk = f.read(size - len(got))
                    if not chunk:
                        break
                    got.extend(chunk)
            # the read end is closed here: the next write raises BrokenPipeError

        t = threading.Thread(target=reader)
        t.start()
        w = recorder.FrameWriter("pipe", SMALL, opener=lambda _p: os.fdopen(wfd, "wb", buffering=0),
                                 log=self.notes.append)
        self.addCleanup(w.close)
        self.assertEqual(w.put(FakeFrame(fill=3), sim_t=0.0), 0)
        t.join(10)
        self.assertFalse(t.is_alive())
        n = 1
        while not w.failed and n < 200:             # a pipe buffer may take some frames first
            w.put(FakeFrame(fill=4), sim_t=n * 0.04)
            n += 1
            wait_until(lambda: w.failed, timeout=0.05)
        self.assertTrue(w.failed)
        w.close()
        self.assertEqual(bytes(got), image(3))
        self.assertEqual(w.counters()["write_errors"], 1)

    def test_a_fifo_without_a_reader_fails_at_once(self):
        with support.temp_dir() as tmp:
            fifo = os.path.join(tmp, wire.LIVE_VIDEO["fifo"])
            os.mkfifo(fifo)
            w = recorder.FrameWriter(fifo, SMALL, log=self.notes.append)
            self.addCleanup(w.close)
            self.assertTrue(w.failed)
            self.assertIsNone(w.put(FakeFrame(fill=1), sim_t=0.0))
            w.close()
        c = w.counters()
        self.assertEqual((c["video_failed"], c["write_errors"], c["frames_discarded"],
                          c["frames_written"]), (True, 1, 1, 0))
        self.assertTrue(any("no reader" in n for n in self.notes), self.notes)

    def test_a_fifo_with_a_reader_gets_every_frame(self):
        with support.temp_dir() as tmp:
            fifo = os.path.join(tmp, wire.OFFLINE_VIDEO["fifo"])
            os.mkfifo(fifo)
            rfd = os.open(fifo, os.O_RDONLY | os.O_NONBLOCK)    # the reader (ffmpeg) is there
            got = bytearray()
            w = recorder.FrameWriter(fifo, SMALL, frame_log=os.path.join(tmp, wire.FILE_FRAMES),
                                     log=self.notes.append)
            self.addCleanup(w.close)
            self.assertFalse(w.failed)
            os.set_blocking(rfd, True)

            def reader():
                with os.fdopen(rfd, "rb", buffering=0) as f:
                    while True:
                        chunk = f.read(65536)
                        if not chunk:
                            return              # end of file: the writer closed the FIFO
                        got.extend(chunk)

            t = threading.Thread(target=reader)
            t.start()
            for i in range(6):
                w.put(FakeFrame(fill=10 + i), sim_t=0.01 + 0.04 * i)
            w.put_hold()
            w.close()
            t.join(10)
            self.assertFalse(t.is_alive())
            _header, rows = read_frames_csv(os.path.join(tmp, wire.FILE_FRAMES))
        self.assertEqual(bytes(got), b"".join(image(10 + i) for i in range(6)) + image(15))
        self.assertEqual(len(rows), 7)
        self.assertEqual(w.counters()["frames_written"], 7)

    def test_a_path_that_is_not_a_fifo_is_never_written_or_created(self):
        with support.temp_dir() as tmp:
            plain = os.path.join(tmp, "video.raw")
            with open(plain, "wb") as f:
                f.write(b"keep")
            w = recorder.FrameWriter(plain, SMALL, log=self.notes.append)
            self.assertTrue(w.failed)
            w.put(FakeFrame(fill=1))
            w.close()
            with open(plain, "rb") as f:
                self.assertEqual(f.read(), b"keep")
            missing = os.path.join(tmp, "missing.fifo")
            w2 = recorder.FrameWriter(missing, SMALL, log=self.notes.append)
            self.assertTrue(w2.failed)
            w2.close()
            self.assertFalse(os.path.exists(missing))

    def test_discard_mode_numbers_and_logs_the_frames(self):
        before = threading.active_count()
        with support.temp_dir() as tmp:
            w = recorder.FrameWriter(None, SMALL, frame_log=os.path.join(tmp, wire.FILE_FRAMES))
            self.assertEqual(threading.active_count(), before)      # no writer thread
            self.assertEqual(w.put(FakeFrame(fill=1), sim_t=0.01), 0)
            self.assertEqual(w.put_hold(), 1)
            self.assertEqual(w.put_repeat(), 2)
            self.assertEqual(w.put(FakeFrame(fill=2), sim_t=0.09), 3)
            w.close()
            _header, rows = read_frames_csv(os.path.join(tmp, wire.FILE_FRAMES))
        self.assertEqual([r[:3] for r in rows], [["0", "grab", "0.010"], ["1", "hold", "0.010"],
                                                 ["2", "repeat", "0.010"], ["3", "grab", "0.090"]])
        self.assertFalse(w.failed)
        self.assertEqual(w.counters(), {"frames_written": 4, "frames_repeated": 1,
                                        "frames_held": 1, "frames_dropped": 0,
                                        "frames_discarded": 0, "video_failed": False,
                                        "write_errors": 0, "frames_queued": 0})

    def test_per_segment_counters(self):
        sink = ListSink()
        w = self.writer(sink)
        self.assertIsNone(w.put_hold())             # no image yet: dropped in segment "-"
        w.put(FakeFrame(fill=1), sim_t=0.0)
        w.segment("b01.1.none")
        w.put(FakeFrame(fill=2), sim_t=0.01)
        w.put_hold()
        w.put_repeat()
        w.segment("b01.1.none")                     # the current label again: continues
        w.put_hold()
        w.segment("b01.2.slowdown")
        w.segment("b01.3.geofence")                 # declared, never given a frame
        w.segment("b01.2.slowdown")                 # a label used before: a new entry
        w.put(FakeFrame(fill=3), sim_t=45.123456)
        w.close()
        segs = w.segments()
        for seg in segs:
            self.assertEqual(tuple(seg), wire.SEGMENT_KEYS)
        self.assertEqual([s["segment"] for s in segs],
                         ["-", "b01.1.none", "b01.2.slowdown", "b01.3.geofence",
                          "b01.2.slowdown"])
        self.assertEqual(segs[0], {"segment": "-", "first_frame": 0, "last_frame": 0,
                                   "sim_t_first": 0.0, "sim_t_last": 0.0, "frames_written": 1,
                                   "frames_repeated": 0, "frames_held": 0, "frames_dropped": 1})
        self.assertEqual(segs[1], {"segment": "b01.1.none", "first_frame": 1, "last_frame": 4,
                                   "sim_t_first": 0.01, "sim_t_last": 0.01, "frames_written": 4,
                                   "frames_repeated": 1, "frames_held": 2, "frames_dropped": 0})
        self.assertEqual(segs[2]["first_frame"], None)
        self.assertEqual(segs[2]["frames_written"], 0)
        self.assertEqual(segs[3]["frames_written"], 0)
        self.assertEqual((segs[4]["first_frame"], segs[4]["sim_t_first"]), (5, 45.123))
        total = w.counters()
        self.assertEqual(sum(s["frames_written"] for s in segs), total["frames_written"])
        self.assertEqual(sum(s["frames_dropped"] for s in segs), total["frames_dropped"])

    def test_bad_segment_labels_are_refused(self):
        w = recorder.FrameWriter(None, SMALL)
        for bad in ("", "-", "a\nb", None, 3):
            with self.subTest(label=bad), self.assertRaises(ValueError):
                w.segment(bad)

    def test_a_repeat_or_hold_before_the_first_image_is_dropped(self):
        w = recorder.FrameWriter(None, SMALL, log=self.notes.append)
        self.assertIsNone(w.put_repeat())
        self.assertIsNone(w.put_hold())
        self.assertEqual(w.counters()["frames_dropped"], 2)
        self.assertEqual(w.put(FakeFrame(fill=1)), 0)
        self.assertTrue(any("no image yet" in n for n in self.notes))

    def test_a_bad_frame_is_never_written_and_the_slot_repeats(self):
        class Unreadable:
            @property
            def shape(self):
                raise RuntimeError("device lost")

        sink = ListSink()
        with support.temp_dir() as tmp:
            w = self.writer(sink, tmp)
            w.put(FakeFrame(fill=1), sim_t=0.0)
            bad = [Unreadable(), FakeFrame(fill=2, shape=(4, 6, 4)),      # notes: 3 per kind
                   FakeFrame(fill=2, dtype="float32"), FakeFrame(fill=2, data=b"\x02" * 10)]
            for frame in bad:
                w.put(frame, sim_t=0.04)
            w.close()
            _header, rows = read_frames_csv(os.path.join(tmp, wire.FILE_FRAMES))
        self.assertEqual(sink.data(), image(1) * 5)             # the stream stays aligned
        self.assertEqual([r[1] for r in rows], ["grab"] + ["repeat"] * 4)
        self.assertEqual([r[2] for r in rows], ["0.000"] * 5)
        c = w.counters()
        self.assertEqual((c["write_errors"], c["frames_repeated"], c["video_failed"]),
                         (4, 4, False))
        self.assertTrue(any("device lost" in n for n in self.notes), self.notes)

    def test_frames_csv_is_never_overwritten(self):
        opened = []
        with support.temp_dir() as tmp:
            path = os.path.join(tmp, wire.FILE_FRAMES)
            with open(path, "w") as f:
                f.write("keep\n")
            with self.assertRaises(wire.ExitError) as cm:
                recorder.FrameWriter("video", SMALL, frame_log=path,
                                     opener=lambda p: opened.append(p) or ListSink())
            self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
            with open(path) as f:
                self.assertEqual(f.read(), "keep\n")
        self.assertEqual(opened, [])                # the video was never opened

    def test_close_is_bounded_and_idempotent(self):
        sink = GateSink(wait_s=20.0)
        w = self.writer(sink)
        w.put(FakeFrame(fill=1), sim_t=0.0)
        self.assertTrue(sink.entered.wait(10))
        w.put(FakeFrame(fill=2), sim_t=0.04)
        w.put_hold()
        w.close(timeout=0.2)                        # ffmpeg 'stuck': close gives up in time
        c = w.counters()
        self.assertEqual((c["video_failed"], c["frames_written"], c["frames_discarded"],
                          c["frames_queued"]), (True, 3, 0, 0))
        self.assertTrue(any("3 frames were not written" in n for n in self.notes), self.notes)
        self.assertIsNone(w.put(FakeFrame(fill=3)))     # after close: counted, not queued
        self.assertEqual(w.counters()["frames_discarded"], 1)
        w.close()                                   # idempotent
        sink.release.set()                          # let the left-behind thread end
        self.assertTrue(wait_until(lambda: not any(
            t.name == "recorder-writer" and t.is_alive() for t in threading.enumerate())))
        self.assertEqual(sink.data(), image(1))     # the stuck write ended; nothing after it
        self.assertEqual(w.counters()["frames_queued"], 0)

    def test_a_signal_while_closing_still_closes_frames_csv(self):
        sink = GateSink()
        with support.temp_dir() as tmp:
            w = self.writer(sink, tmp)
            for i in range(3):
                w.put(FakeFrame(fill=i), sim_t=i * 0.04)
            self.assertTrue(sink.entered.wait(10))
            with mock.patch.object(w._thread, "join", side_effect=KeyboardInterrupt):
                with self.assertRaises(KeyboardInterrupt):      # not swallowed: run_main's
                    w.close()                                   # exit path relies on it
            _header, rows = read_frames_csv(os.path.join(tmp, wire.FILE_FRAMES))
            self.assertEqual(len(rows), 3)          # flushed and closed all the same
            sink.release.set()                      # the thread ends after the queued frames
            self.assertTrue(wait_until(lambda: w.counters()["frames_queued"] == 0))
            self.assertEqual(sink.data(), image(0) + image(1) + image(2))

    def test_close_writes_the_queued_frames_first(self):
        sink = GateSink()
        w = self.writer(sink)
        for i in range(5):
            w.put(FakeFrame(fill=i), sim_t=i * 0.04)
        threading.Timer(0.05, sink.release.set).start()
        w.close()
        self.assertEqual(sink.data(), b"".join(image(i) for i in range(5)))
        self.assertEqual(w.counters()["frames_written"], 5)

    def test_sim_time_none_or_not_finite_is_logged_as_nan(self):
        with support.temp_dir() as tmp:
            w = recorder.FrameWriter(None, SMALL, frame_log=os.path.join(tmp, wire.FILE_FRAMES))
            w.put(FakeFrame(), sim_t=None)
            w.put(FakeFrame(), sim_t=float("nan"))
            w.put(FakeFrame(), sim_t=True)
            w.close()
            _header, rows = read_frames_csv(os.path.join(tmp, wire.FILE_FRAMES))
        self.assertEqual([r[2] for r in rows], ["nan", "nan", "nan"])
        self.assertIsNone(w.segments()[0]["sim_t_first"])

    def test_bad_arguments(self):
        for res in ((0, 4), (4,), (4.0, 6), "46", None):
            with self.subTest(res=res), self.assertRaises(ValueError):
                recorder.FrameWriter(None, res)
        for depth in (0, -1, 1.5, True):
            with self.subTest(depth=depth), self.assertRaises(ValueError):
                recorder.FrameWriter(None, SMALL, depth=depth)


@support.wallclock_test
class WallClockTests(WriterThreadHygiene):
    """Timing of our own writer only (skipped unless RG_WALLCLOCK_TESTS=1; idle host)."""

    PUT_LIMIT_S = 0.05

    def test_a_stalled_writer_never_stalls_the_caller(self):
        sink = GateSink()
        w = recorder.FrameWriter("video", LIVE, opener=lambda _p: sink, log=lambda _m: None)
        self.addCleanup(w.close)
        frame = FakeFrame(LIVE, fill=1)
        worst = 0.0
        for i in range(200):
            t0 = time.monotonic()
            w.put(frame, sim_t=i * 0.04)
            w.put_hold()
            worst = max(worst, time.monotonic() - t0)
        sink.release.set()
        w.close()
        c = w.counters()
        self.assertEqual(c["frames_written"] + c["frames_dropped"], 400)
        # the queue's 8, plus the one the writer had taken when the queue filled (if it had)
        self.assertIn(c["frames_written"], (wire.QUEUE_DEPTH, wire.QUEUE_DEPTH + 1))
        self.assertLess(worst, self.PUT_LIMIT_S, "a put and a hold took %.1f ms" % (worst * 1e3))


# =============================================================================== the recorder
class FakeArray:
    """Like the warp array get_data returns: .numpy() gives the host frame."""

    def __init__(self, frame):
        self.frame = frame
        self.numpy_calls = 0

    def numpy(self):
        self.numpy_calls += 1
        return self.frame


class FakeSensor:
    """A CameraSensor stand-in: get_data(annotator) -> (FakeArray | None, info) from a script
    (None entries mean 'no data yet'), then `then` forever."""

    def __init__(self, script=(), then=None):
        self.script = list(script)
        self.then = then
        self.calls = []
        self.detached = []

    def get_data(self, annotator):
        self.calls.append(annotator)
        item = self.script.pop(0) if self.script else self.then
        return (None if item is None else FakeArray(item)), {"call": len(self.calls)}

    def detach_annotators(self, names):
        self.detached.append(list(names))


class Pump:
    def __init__(self):
        self.calls = 0

    def __call__(self):
        self.calls += 1


class RecorderTests(WriterThreadHygiene):
    def setUp(self):
        self.notes = []

    def make(self, sensor, sink=None, **kw):
        """A Recorder on a fake sensor; with `sink`, its video FIFO is that sink (the FIFO open
        is patched), so the test sees the bytes."""
        kw.setdefault("log", self.notes.append)
        with contextlib.ExitStack() as stack:
            ms = stack.enter_context(mock.patch.object(recorder, "make_sensor",
                                                       return_value=sensor))
            if sink is not None:
                kw.setdefault("fifo", "video.fifo")
                stack.enter_context(mock.patch.object(recorder, "_open_fifo", return_value=sink))
            rec = recorder.Recorder(wire.CAMERA_PRIM, width=LIVE[1], height=LIVE[0], **kw)
        self.addCleanup(rec.close)
        ms.assert_called_once_with(wire.CAMERA_PRIM, LIVE, tick_rate=wire.CAMERA_TICK_RATE,
                                   annotator=wire.CAMERA_ANNOTATOR)
        return rec

    def test_warm_up_renders_then_checks_the_first_frame(self):
        sensor = FakeSensor(script=[None, None, None], then=FakeFrame(LIVE, fill=5))
        with support.temp_dir() as tmp:
            frames_csv = os.path.join(tmp, wire.FILE_FRAMES)
            rec = self.make(sensor, frame_log=frames_csv)
            pump = Pump()
            rec.warm_up(pump, frames=wire.WARMUP_FRAMES)
            self.assertEqual(pump.calls, wire.WARMUP_FRAMES + 3)
            c = rec.counters()
            self.assertEqual(c["first_frame"], [720, 1280, 3])
            self.assertEqual((c["frames_written"], c["grabs"]), (0, 0))    # nothing written
            rec.close()
            _header, rows = read_frames_csv(frames_csv)
        self.assertEqual(rows, [])
        self.assertEqual(tuple(c), recorder.RECORDER_COUNTER_KEYS)

    def test_a_wrong_first_frame_exits_6(self):
        for shape, dtype in (((720, 1280, 4), "uint8"), ((720, 1280, 3), "float32")):
            with self.subTest(shape=shape, dtype=dtype):
                rec = self.make(FakeSensor(then=FakeFrame(LIVE, shape=shape, dtype=dtype,
                                                          data=b"")))
                with self.assertRaises(wire.ExitError) as cm:
                    rec.warm_up(Pump())
                self.assertEqual(cm.exception.code, wire.EXIT_FIRST_FRAME)
                rec.close()

    def test_no_frame_after_the_warm_up_exits_6(self):
        rec = self.make(FakeSensor(then=None))
        pump = Pump()
        with self.assertRaises(wire.ExitError) as cm:
            rec.warm_up(pump, frames=wire.WARMUP_FRAMES)
        self.assertEqual(cm.exception.code, wire.EXIT_FIRST_FRAME)
        self.assertEqual(pump.calls, wire.WARMUP_FRAMES + wire.WARMUP_EXTRA_MAX)

    def test_no_data_is_counted_and_repeats_the_previous_image(self):
        a, b = FakeFrame(LIVE, fill=1), FakeFrame(LIVE, fill=2)
        sensor = FakeSensor(script=[a, a, None, b])
        with support.temp_dir() as tmp:
            frames_csv = os.path.join(tmp, wire.FILE_FRAMES)
            rec = self.make(sensor, frame_log=frames_csv)
            rec.warm_up(Pump(), frames=0)
            self.assertEqual(rec.grab(sim_t=0.01), 0)
            self.assertEqual(rec.grab(sim_t=0.05), 1)       # (None, info): a repeat
            self.assertEqual(rec.grab(sim_t=0.09), 2)
            self.assertEqual(rec.hold(), 3)
            self.assertEqual(rec.repeat(), 4)
            rec.close()
            _header, rows = read_frames_csv(frames_csv)
        self.assertEqual([r[:3] for r in rows], [["0", "grab", "0.010"], ["1", "repeat", "0.010"],
                                                 ["2", "grab", "0.090"], ["3", "hold", "0.090"],
                                                 ["4", "repeat", "0.090"]])
        c = rec.counters()
        self.assertEqual((c["grabs"], c["none_data"], c["repeats"], c["holds"]), (3, 1, 1, 1))
        self.assertEqual((c["frames_written"], c["frames_repeated"], c["frames_held"]), (5, 2, 1))
        self.assertIsNone(c["video"])

    def test_no_data_right_after_the_warm_up_repeats_the_warm_up_image(self):
        # The first frame slot after the warm-up finds no data: it repeats the checked warm-up
        # image (a copy taken at the check: the sensor reuses its buffer), and the stream keeps
        # one frame per slot; the recorder does not know that image's sim time (nan).
        warm = MutableFrame(LIVE, fill=5)
        sensor = FakeSensor(script=[warm, None], then=FakeFrame(LIVE, fill=6))
        sink = ListSink()
        with support.temp_dir() as tmp:
            frames_csv = os.path.join(tmp, wire.FILE_FRAMES)
            rec = self.make(sensor, sink=sink, frame_log=frames_csv)
            rec.warm_up(Pump(), frames=0)
            warm.buf[:] = image(9, LIVE)
            self.assertEqual(rec.grab(sim_t=0.0), 0)        # (None, info): a repeat
            self.assertEqual(rec.grab(sim_t=0.04), 1)
            rec.close()
            _header, rows = read_frames_csv(frames_csv)
        self.assertEqual(rows, [["0", "repeat", "nan", "-"], ["1", "grab", "0.040", "-"]])
        self.assertEqual(sink.data(), image(5, LIVE) + image(6, LIVE))
        c = rec.counters()
        self.assertEqual((c["none_data"], c["frames_written"], c["frames_repeated"],
                          c["frames_dropped"], c["write_errors"]), (1, 2, 1, 0, 0))
        self.assertEqual(rec.segments()[0]["sim_t_first"], None)
        self.assertEqual(rec.segments()[0]["sim_t_last"], 0.04)

    def test_a_repeat_or_hold_right_after_the_warm_up_shows_the_warm_up_image(self):
        sensor = FakeSensor(then=FakeFrame(LIVE, fill=4))
        sink = ListSink()
        rec = self.make(sensor, sink=sink)
        rec.warm_up(Pump(), frames=1)
        self.assertEqual(rec.repeat(), 0)
        self.assertEqual(rec.hold(), 1)
        rec.close()
        self.assertEqual(sink.data(), image(4, LIVE) * 2)
        c = rec.counters()
        self.assertEqual((c["frames_written"], c["frames_repeated"], c["frames_held"],
                          c["frames_dropped"]), (2, 1, 1, 0))

    def test_before_the_warm_up_a_repeat_has_no_image(self):
        rec = self.make(FakeSensor(then=FakeFrame(LIVE)))
        self.assertIsNone(rec.repeat())             # nothing to show yet: dropped, counted
        self.assertIsNone(rec.hold())
        self.assertEqual(rec.counters()["frames_dropped"], 2)

    def test_a_first_frame_whose_bytes_cannot_be_used_exits_6(self):
        class Unreadable(FakeFrame):
            def tobytes(self):
                raise RuntimeError("array still on the device")

        for frame, why in ((FakeFrame(LIVE, data=b"\x00" * 10), "10 bytes"),
                           (Unreadable(LIVE), "array still on the device")):
            with self.subTest(why=why):
                rec = self.make(FakeSensor(then=frame))
                with self.assertRaises(wire.ExitError) as cm:
                    rec.warm_up(Pump(), frames=0)
                self.assertEqual(cm.exception.code, wire.EXIT_FIRST_FRAME)
                self.assertIn(why, str(cm.exception))
                self.assertIsNone(rec.counters()["first_frame"])
                rec.close()

    def test_without_a_video_the_camera_still_renders_and_grabs(self):
        sensor = FakeSensor(then=FakeFrame(LIVE, fill=3))
        rec = self.make(sensor)
        rec.warm_up(Pump(), frames=2)
        reads = len(sensor.calls)
        for i in range(4):
            self.assertEqual(rec.grab(sim_t=0.01 + 0.04 * i), i)
        self.assertEqual(len(sensor.calls), reads + 4)      # the same grab load as with a video
        self.assertEqual(rec.counters()["frames_written"], 4)

    def test_a_video_that_cannot_be_opened_never_stops_the_grabs(self):
        sensor = FakeSensor(then=FakeFrame(LIVE, fill=3))
        with support.temp_dir() as tmp:
            fifo = os.path.join(tmp, wire.LIVE_VIDEO["fifo"])
            os.mkfifo(fifo)                         # no reader: ENXIO
            rec = self.make(sensor, fifo=fifo, log=lambda _m: None)
            rec.warm_up(Pump(), frames=1)
            self.assertIsNone(rec.grab(sim_t=0.01))
            self.assertIsNone(rec.repeat())
            c = rec.counters()
        self.assertEqual((c["video_failed"], c["frames_discarded"], c["grabs"], c["video"]),
                         (True, 2, 1, fifo))
        self.assertEqual(len(sensor.calls), 2)      # warm-up read + the grab's read

    def test_a_fifo_recording(self):
        frames = [FakeFrame(LIVE, fill=i) for i in (1, 2)]
        sensor = FakeSensor(script=[frames[0], frames[0], frames[1]], then=frames[1])
        with support.temp_dir() as tmp:
            fifo = os.path.join(tmp, wire.LIVE_VIDEO["fifo"])
            os.mkfifo(fifo)
            rfd = os.open(fifo, os.O_RDONLY | os.O_NONBLOCK)
            got = bytearray()
            rec = self.make(sensor, fifo=fifo)
            os.set_blocking(rfd, True)

            def reader():
                with os.fdopen(rfd, "rb", buffering=0) as f:
                    for chunk in iter(lambda: f.read(1 << 20), b""):
                        got.extend(chunk)

            t = threading.Thread(target=reader)
            t.start()
            rec.warm_up(Pump(), frames=0)
            rec.grab(sim_t=0.01)
            rec.hold()
            rec.grab(sim_t=0.09)
            rec.close()
            t.join(20)
            self.assertFalse(t.is_alive())
        self.assertEqual(bytes(got), image(1, LIVE) * 2 + image(2, LIVE))
        c = rec.counters()
        self.assertEqual((c["frames_written"], c["frames_held"], c["video"]), (3, 1, fifo))

    def test_close_releases_the_sensor_once(self):
        sensor = FakeSensor(then=FakeFrame(LIVE))
        rec = self.make(sensor)
        rec.close()
        rec.close()
        self.assertEqual(sensor.detached, [[wire.CAMERA_ANNOTATOR]])
        self.assertIsNone(rec.grab())               # after close: nothing read, counted
        self.assertEqual(rec.counters()["frames_discarded"], 1)
        self.assertEqual(len(sensor.calls), 0)

    def test_a_frames_csv_error_releases_the_sensor(self):
        sensor = FakeSensor()
        with support.temp_dir() as tmp:
            path = os.path.join(tmp, wire.FILE_FRAMES)
            open(path, "w").close()
            with mock.patch.object(recorder, "make_sensor", return_value=sensor):
                with self.assertRaises(wire.ExitError) as cm:
                    recorder.Recorder(wire.CAMERA_PRIM, width=1280, height=720, frame_log=path)
        self.assertEqual(cm.exception.code, wire.EXIT_SETUP)
        self.assertEqual(sensor.detached, [[wire.CAMERA_ANNOTATOR]])

    def test_a_sensor_error_is_not_hidden(self):
        class Broken(FakeSensor):
            def get_data(self, annotator):
                raise RuntimeError("render product gone")
        rec = self.make(Broken())
        with self.assertRaises(RuntimeError):
            rec.grab(sim_t=0.0)


class NullRecorderTests(unittest.TestCase):
    def test_the_null_recorder(self):
        rec = recorder.NullRecorder()
        pump = Pump()
        rec.warm_up(pump, frames=60)
        self.assertEqual(pump.calls, 0)
        self.assertIsNone(rec.grab(sim_t=1.0))
        self.assertIsNone(rec.repeat())
        self.assertIsNone(rec.hold())
        rec.segment("b01.1.none")
        self.assertEqual(rec.segments(), [])
        c = rec.counters()
        self.assertEqual(tuple(c), recorder.RECORDER_COUNTER_KEYS)
        self.assertEqual(c["video"], None)
        self.assertIs(c["video_failed"], False)
        self.assertTrue(all(c[k] == 0 for k in c if k not in ("video", "video_failed",
                                                              "first_frame")))
        rec.close()


# =============================================================================== sensor API
class FakeRtx:
    """A fake isaacsim.sensors.experimental.rtx module recording the 6.2 call shapes."""

    def __init__(self):
        self.calls = []
        fake = self

        class RtxCamera:
            def __init__(self, path, *, tick_rate=None, **kw):
                fake.calls.append(("RtxCamera", path, tick_rate, kw))
                self.path = path

        class CameraSensor:
            def __init__(self, path, *, resolution=None, annotators=None, **kw):
                fake.calls.append(("CameraSensor", path, resolution, annotators, kw))
                self.camera = path

        self.module = types.ModuleType("isaacsim.sensors.experimental.rtx")
        self.module.RtxCamera = RtxCamera
        self.module.CameraSensor = CameraSensor

    def install(self, test):
        names = ("isaacsim", "isaacsim.sensors", "isaacsim.sensors.experimental",
                 "isaacsim.sensors.experimental.rtx")
        mods = {n: types.ModuleType(n) for n in names[:-1]}
        mods[names[-1]] = self.module
        for parent, child in zip(names, names[1:]):
            setattr(mods[parent], child.rsplit(".", 1)[1], mods[child])
        patcher = mock.patch.dict(sys.modules, mods)
        patcher.start()
        test.addCleanup(patcher.stop)


class SensorApiTests(unittest.TestCase):
    def test_make_sensor_call_shapes(self):
        fake = FakeRtx()
        fake.install(self)
        sensor = recorder.make_sensor(wire.CAMERA_PRIM, LIVE)
        self.assertEqual(fake.calls[0], ("RtxCamera", wire.CAMERA_PRIM, 0.0, {}))
        self.assertEqual(fake.calls[1][0], "CameraSensor")
        self.assertIsInstance(fake.calls[1][1], fake.module.RtxCamera)
        self.assertEqual(fake.calls[1][2:], ((720, 1280), ["rgb"], {}))   # (height, width)
        self.assertIsInstance(sensor, fake.module.CameraSensor)

    def test_tick_rate_none_leaves_the_prim_as_authored(self):
        fake = FakeRtx()
        fake.install(self)
        recorder.make_sensor(wire.CAMERA_PRIM, wire.OFFLINE_RES_HW, tick_rate=None)
        self.assertEqual(fake.calls[0], ("RtxCamera", wire.CAMERA_PRIM, None, {}))
        self.assertEqual(fake.calls[1][2], (1080, 1920))

    def test_bad_arguments_fail_before_any_import(self):
        for kw in ({"res_hw": (0, 1280)}, {"tick_rate": -1}, {"tick_rate": float("nan")},
                   {"tick_rate": True}, {"camera_path": "World/RecCam"}, {"annotator": ""}):
            args = {"camera_path": wire.CAMERA_PRIM, "res_hw": LIVE}
            args.update(kw)
            with self.subTest(kw=kw), self.assertRaises(ValueError):
                recorder.make_sensor(args.pop("camera_path"), args.pop("res_hw"), **args)

    def test_read_frame(self):
        frame = FakeFrame(LIVE)
        self.assertIs(recorder.read_frame(FakeSensor(then=frame))[0], frame)   # via .numpy()

        class Plain:
            def get_data(self, annotator):
                return frame, {"annotator": annotator}
        got, info = recorder.read_frame(Plain())
        self.assertIs(got, frame)
        self.assertEqual(info, {"annotator": "rgb"})
        self.assertEqual(recorder.read_frame(FakeSensor(then=None)), (None, {"call": 1}))


# =============================================================================== PNG stills
def decode_png(blob):
    """(width, height, rgb bytes) of an 8-bit RGB PNG with filter 0 rows; checks every CRC."""
    assert blob[:8] == b"\x89PNG\r\n\x1a\n"
    pos = 8
    chunks = []
    while pos < len(blob):
        (n,) = struct.unpack(">I", blob[pos:pos + 4])
        kind = blob[pos + 4:pos + 8]
        payload = blob[pos + 8:pos + 8 + n]
        (crc,) = struct.unpack(">I", blob[pos + 8 + n:pos + 12 + n])
        assert crc == zlib.crc32(kind + payload) & 0xFFFFFFFF, kind
        chunks.append((kind, payload))
        pos += 12 + n
    assert [k for k, _ in chunks] == [b"IHDR", b"IDAT", b"IEND"], [k for k, _ in chunks]
    w, h, depth, colour, comp, filt, inter = struct.unpack(">IIBBBBB", chunks[0][1])
    assert (depth, colour, comp, filt, inter) == (8, 2, 0, 0, 0)
    raw = zlib.decompress(chunks[1][1])
    stride = w * 3
    rows = [raw[r * (stride + 1):(r + 1) * (stride + 1)] for r in range(h)]
    assert all(row[0] == 0 for row in rows)
    return w, h, b"".join(row[1:] for row in rows)


class WritePngTests(unittest.TestCase):
    def test_round_trip(self):
        data = bytes(range(2 * 3 * 3))
        with support.temp_dir() as tmp:
            path = os.path.join(tmp, "C1.png")
            recorder.write_png(path, FakeFrame((2, 3), data=data))
            with open(path, "rb") as f:
                self.assertEqual(decode_png(f.read()), (3, 2, data))
            with self.assertRaises(FileExistsError):        # mode "x": never overwritten
                recorder.write_png(path, FakeFrame((2, 3), fill=9))
            with open(path, "rb") as f:
                self.assertEqual(decode_png(f.read())[2], data)

    @support.needs_numpy
    def test_a_numpy_frame(self):
        import numpy as np
        frame = np.arange(4 * 5 * 3, dtype=np.uint8).reshape(4, 5, 3)
        with support.temp_dir() as tmp:
            path = os.path.join(tmp, "s.png")
            recorder.write_png(path, frame)
            with open(path, "rb") as f:
                self.assertEqual(decode_png(f.read()), (5, 4, frame.tobytes()))

    def test_a_bad_frame_creates_nothing(self):
        with support.temp_dir() as tmp:
            for n, frame in enumerate((FakeFrame((2, 3), shape=(2, 3, 4)),
                                       FakeFrame((2, 3), dtype="float32"),
                                       FakeFrame((2, 3), data=b"\x00" * 5), object())):
                path = os.path.join(tmp, "%d.png" % n)
                with self.subTest(n=n), self.assertRaises(ValueError):
                    recorder.write_png(path, frame)
                self.assertFalse(os.path.exists(path))


if __name__ == "__main__":
    unittest.main()
