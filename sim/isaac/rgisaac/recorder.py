"""Recording: the camera sensor part (Isaac-only) and the frame writer (Mac-testable): a bounded
queue, a writer thread and the FIFO that ffmpeg reads (build group F4).

Live (L1 and L0): a CameraSensor with resolution (H, W) and the 'rgb' annotator; each grab is
get_data("rgb") -> (array or None, info); None repeats the previous frame (counted); arrays go
through a bounded queue of 8 frames to the writer thread and the FIFO that vm/take.sh made and
gave to ffmpeg before the tool started. About 60 warm-up renders, then the first-frame check
((H, W, 3) uint8, else exit 6). A full queue drops a frame (counted) and never blocks the loop.
Offline (rg_isaac_replay.py): the same writer at 1920x1080, and stills for the contact sheet.

Runs: the Isaac container (make_sensor, read_frame, Recorder); FrameWriter, check_frame,
write_png and NullRecorder also on the Mac and the rg-isaac host. Mac-testable: the writer part
(tests/test_recorder.py with fake arrays and a pipe). Imports: the standard library and
`from . import wire`; make_sensor imports the 6.2 sensor API inside the function:
    from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera
No numpy at import time: frames are duck-typed (.shape, .dtype, .tobytes()).

Conventions: CameraSensor resolution = (height, width) = wire.LIVE_RES_HW / OFFLINE_RES_HW (the
6.2 API's OpenCV/NumPy order); ffmpeg -s = W x H (wire.ffmpeg_size); the command lines' --res =
W H. Frames are (H, W, 3) uint8 written as rgb24. The video stream has wire.VIDEO_RATE frame
slots per s of sim time; every slot gets a frame of a wire.FRAME_KINDS kind: "grab" (a new
image), "repeat" (the previous image again: a skipped render or no data) or "hold" (the previous
image again between render ticks). The render schedule is not the recorder's: core.run_take
decides per tick whether to grab, repeat or hold. Frame indices count every frame put on the
stream (drops excluded) and appear in frames.csv and state100.csv.

Without a video (fifo None) the Recorder still builds the camera, warms it up, checks the first
frame and grabs on every render tick; the frames are numbered, logged in frames.csv and then
discarded. So a control-loop take without a video carries the same render and grab load as one
with a video.

Threading: one writer thread per FrameWriter; put(), put_repeat() and put_hold() never block the
caller (a full queue drops the frame and counts it). The FIFO is opened with O_WRONLY |
O_NONBLOCK (no reader: ENXIO -> the video is marked failed, the run goes on), then switched to
blocking writes in the writer thread. BrokenPipeError (ffmpeg gone; the entry scripts ignore
SIGPIPE through paths.install_signals, so the write raises instead of ending the process): the
video is marked failed, later frames are counted and discarded, nothing is raised to the loop.

The previous image. A repeat or hold shows the last image put; before the first grab, the
Recorder's warm-up image: warm_up() hands its checked first frame (a copy) to the writer without
writing it, so a slot right after the warm-up that finds no data still gets a frame. frames.csv
gives that image's sim time as nan: the recorder does not know which state it shows (the replay
poses its first slot's state for the warm-up; the runner and the mirror warm up on the scene as
it is before their first frame slot).

Accounting (every frame slot handed to a FrameWriter ends in exactly one of the first three):
  frames_written    put on the stream: given a frame index (and a frames.csv row) at the call,
                    repeats and holds included (frames_repeated, frames_held are the subsets of
                    those kinds); so a diff of counters() around a take is exact at once;
  frames_dropped    no frame for the slot: the queue was full, or a repeat or hold came before
                    any image (no grab yet and no warm-up image: nothing to show);
  frames_discarded  refused because the video had failed (or the writer was closed);
  frames_queued     frames given an index that the writer thread has not finished yet (the
                    queue and the frame being written): the backlog behind ffmpeg; 0 without a
                    FIFO, after close() and after a failure (the backlog is lost with the video);
  write_errors      errors seen: the one that failed the video (open or write), frames.csv write
                    errors (frames.csv is then closed, the video goes on), and frames of the wrong
                    shape, dtype or size, which are never written (the slot repeats the previous
                    image instead, so the raw stream stays aligned).
Without video_failed every frame given an index reaches the FIFO by close(); with it, the video
ends where the failure happened, and frames.csv (one row per index, written in the caller's
thread) may list frames that were still queued then.
A path given without an opener must be an existing FIFO (vm/take.sh makes it): a missing path or
anything that is not a FIFO marks the video failed, and nothing is ever created or overwritten
there. Tests pass opener= for a pipe or a plain file.
"""
from __future__ import annotations

import csv
import errno
import math
import os
import queue
import stat
import struct
import sys
import threading
import time
import zlib
from typing import Callable

from . import wire

# The keys of FrameWriter.counters() and Recorder.counters() (also NullRecorder's), in order.
WRITER_COUNTER_KEYS = ("frames_written", "frames_repeated", "frames_held", "frames_dropped",
                       "frames_discarded", "video_failed", "write_errors", "frames_queued")
RECORDER_COUNTER_KEYS = WRITER_COUNTER_KEYS + ("grabs", "repeats", "holds", "none_data",
                                               "first_frame", "video")
NO_SEGMENT = "-"                # frames.csv 'segment' before the first segment() call
FRAMES_FLUSH_EVERY = 25         # frames.csv is flushed every this many rows (one s of video)
NOTE_LIMIT = 3                  # each kind of repeated note is logged this many times at most
_STOP = object()                # the writer thread's end-of-queue marker
_PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"


def _default_log(msg: str) -> None:
    try:
        sys.stderr.write("recorder: %s\n" % msg)
        sys.stderr.flush()
    except Exception:
        pass                    # stderr itself is gone: nothing else could carry the note


def _check_res(res_hw) -> tuple[int, int]:
    """(height, width) as two positive ints; ValueError otherwise."""
    try:
        h, w = res_hw
    except (TypeError, ValueError):
        raise ValueError("resolution must be (height, width), got %r" % (res_hw,)) from None
    for v in (h, w):
        if isinstance(v, bool) or not isinstance(v, int) or v < 1:
            raise ValueError("resolution must be two positive ints (height, width), got %r"
                             % (res_hw,))
    return (h, w)


def _shape_of(frame):
    """frame.shape as a tuple of ints, or None when the object has no usable shape."""
    shape = getattr(frame, "shape", None)
    try:
        return tuple(int(d) for d in shape)
    except (TypeError, ValueError):
        return None


def _sim_t(value) -> float | None:
    """A frame's sim time: a finite number, else None (written as nan in frames.csv)."""
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def _fmt_t(value) -> str:
    return "nan" if value is None else "%.3f" % value


def _os_error_text(e: OSError) -> str:
    text = e.strerror or str(e) or type(e).__name__
    return "%s (errno %d)" % (text, e.errno) if e.errno else text


def check_frame(frame, res_hw: tuple[int, int]) -> None:
    """The first-frame check: frame.shape == wire.frame_shape(res_hw) and str(frame.dtype) ==
    "uint8", else wire.ExitError(wire.EXIT_FIRST_FRAME, "<what was seen>")."""
    expected = wire.frame_shape(_check_res(res_hw))
    shape = _shape_of(frame)
    dtype = str(getattr(frame, "dtype", None))
    if shape == expected and dtype == wire.FRAME_DTYPE:
        return
    raise wire.ExitError(wire.EXIT_FIRST_FRAME,
                         "camera frame is %s %s (%s), expected %s %s"
                         % (shape if shape is not None else "without a shape", dtype,
                            type(frame).__name__, expected, wire.FRAME_DTYPE))


def make_sensor(camera_path: str, res_hw: tuple[int, int], *,
                tick_rate: float | None = wire.CAMERA_TICK_RATE,
                annotator: str = wire.CAMERA_ANNOTATOR):
    """The one place a camera sensor is built (Recorder, the replay's contact sheet, smoke_g1):
        CameraSensor(RtxCamera(camera_path, tick_rate=tick_rate), resolution=res_hw,
                     annotators=[annotator])
    res_hw: (height, width). tick_rate: Hz; 0 = autotrigger mode (the OmniSensorAPI default of
    a new prim); None leaves the prim's omni:sensor:tickRate as authored. smoke_g1 builds it with
    0 and with None and reports which gives one fresh frame per render() while the timeline
    plays. The timeline must play (app_utils.play(commit=True)) before data arrives.
    annotator may also be a tuple of names (the robot camera's RGB and depth: annotators=[...]
    in that order).
    ValueError for a bad resolution, tick rate or annotator (before anything is imported)."""
    h, w = _check_res(res_hw)
    if tick_rate is not None:
        if isinstance(tick_rate, bool) or not isinstance(tick_rate, (int, float)) \
                or not math.isfinite(tick_rate) or tick_rate < 0:
            raise ValueError("tick_rate must be None or a finite number >= 0, got %r"
                             % (tick_rate,))
        tick_rate = float(tick_rate)
    if not isinstance(camera_path, str) or not camera_path.startswith("/"):
        raise ValueError("camera_path must be an absolute prim path, got %r" % (camera_path,))
    names = list(annotator) if isinstance(annotator, (list, tuple)) else [annotator]
    if not names or not all(isinstance(n, str) and n for n in names):
        raise ValueError("annotator must be a non-empty string, got %r" % (annotator,))
    # G1 check: the 6.2 API reference gives RtxCamera(path, *, tick_rate=None, ...) (None leaves
    # omni:sensor:tickRate as authored, 0 is autotrigger) and CameraSensor(path | RtxCamera, *,
    # resolution=(height, width), annotators=[...]); smoke_g1 'camera' confirms both call shapes
    # and that the 'rgb' annotator gives (H, W, 3) uint8 (the API also lists a separate 'rgba').
    from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera
    camera = RtxCamera(camera_path, tick_rate=tick_rate)
    return CameraSensor(camera, resolution=(h, w), annotators=names)


def read_frame(sensor, annotator: str = wire.CAMERA_ANNOTATOR):
    """(frame, info): data, info = sensor.get_data(annotator); frame is None when data is None
    (annotator warm-up, or nothing new); otherwise a host array: data.numpy() when the returned
    array has that method, else data itself. The array's device is a bring-up fact
    (smoke_g1 'camera')."""
    # G1 check: the 6.2 API documents get_data(annotator) -> (warp.array | None, info dict); on
    # a CUDA array .numpy() copies to the host. Also whether the array returned right after a
    # render() is that render's image (one frame of latency would shift frames.csv's sim_t by
    # one frame slot): smoke_g1 'stepping' checks it.
    data, info = sensor.get_data(annotator)
    if data is None:
        return None, info
    to_host = getattr(data, "numpy", None)
    return (to_host() if callable(to_host) else data), info


def _png_chunk(kind: bytes, payload: bytes) -> bytes:
    return (struct.pack(">I", len(payload)) + kind + payload
            + struct.pack(">I", zlib.crc32(kind + payload) & 0xFFFFFFFF))


def write_png(path: str, frame) -> None:
    """Write an (H, W, 3) uint8 frame as an 8-bit RGB PNG (standard library zlib and struct; no
    ancillary chunks), created with mode "x". The contact sheet's stills.
    ValueError for a frame that is not (H, W, 3) uint8 (nothing is created then);
    FileExistsError when the path exists (never overwritten)."""
    shape = _shape_of(frame)
    dtype = str(getattr(frame, "dtype", None))
    if shape is None or len(shape) != 3 or shape[2] != wire.FRAME_CHANNELS \
            or shape[0] < 1 or shape[1] < 1 or dtype != wire.FRAME_DTYPE:
        raise ValueError("a PNG still needs an (H, W, 3) uint8 frame, got %s %s" % (shape, dtype))
    h, w = shape[0], shape[1]
    data = frame.tobytes()
    stride = w * wire.FRAME_CHANNELS
    if len(data) != h * stride:
        raise ValueError("frame of shape %s has %d bytes, expected %d" % (shape, len(data),
                                                                          h * stride))
    raw = b"".join(b"\x00" + data[r * stride:(r + 1) * stride] for r in range(h))  # filter 0
    png = (_PNG_SIGNATURE
           + _png_chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))   # 8-bit RGB
           + _png_chunk(b"IDAT", zlib.compress(raw, 6))
           + _png_chunk(b"IEND", b""))
    with open(path, "xb") as f:
        f.write(png)


def _open_fifo(path):
    """The video FIFO, opened for writing without blocking (ENXIO without a reader), checked to be
    a FIFO on the open descriptor (a regular file is never written), then switched to blocking
    writes; an unbuffered binary file object. OSError on any failure."""
    fd = os.open(path, os.O_WRONLY | os.O_NONBLOCK)     # no O_CREAT: a missing path is ENOENT
    try:
        if not stat.S_ISFIFO(os.fstat(fd).st_mode):
            raise OSError(0, "%s is not a FIFO (vm/take.sh makes the FIFO; nothing else is "
                             "written)" % path)
        # G1 check: ffmpeg, started first by vm/take.sh, waits in its own open() of the FIFO;
        # this non-blocking open then finds that reader and succeeds (Linux FIFO semantics).
        os.set_blocking(fd, True)
        return os.fdopen(fd, "wb", buffering=0)
    except BaseException:
        os.close(fd)
        raise


def _write_all(sink, data) -> None:
    """Write every byte of data to sink (a raw file may write part of it, e.g. after a signal)."""
    view = memoryview(data)
    while len(view):
        n = sink.write(view)
        if n is None:           # a file object that reports nothing wrote all of it
            return
        if n <= 0:
            raise OSError(0, "the video sink accepted no bytes")
        view = view[n:]


class FrameWriter:
    """Frames -> bounded queue (depth) -> writer thread -> path (a FIFO, or a plain file in tests;
    None: a discard sink, no thread: frames are numbered and logged, their bytes dropped).

    res_hw: (H, W) of every frame; frame_log: path of frames.csv (wire.FRAMES_COLUMNS), created
    with mode "x", or None; opener: callable(path) -> a binary writable object, replacing the FIFO
    open (tests); log: callable(str), default stderr with the prefix "recorder: ".
    Without an opener the path must be an existing FIFO: a plain file is reached only through an
    opener (e.g. lambda p: open(p, "xb")), so a mistyped --video never fills a disk with raw
    frames or overwrites a file.

    Raises ValueError for a bad resolution or depth, and wire.ExitError(wire.EXIT_SETUP) when
    frames.csv cannot be created (it exists: never overwritten). A video that cannot be opened is
    not an exception: the writer is then failed from the start (see the module docstring)."""

    def __init__(self, path: str | None, res_hw: tuple[int, int], *, depth: int = wire.QUEUE_DEPTH,
                 frame_log: str | None = None, opener: Callable | None = None,
                 log: Callable[[str], None] | None = None) -> None:
        self.res_hw = _check_res(res_hw)
        if isinstance(depth, bool) or not isinstance(depth, int) or depth < 1:
            raise ValueError("queue depth must be an int >= 1, got %r" % (depth,))
        self.path = path
        self.depth = depth
        self._shape = wire.frame_shape(self.res_hw)
        self._nbytes = wire.frame_bytes(self.res_hw)
        self._log = log if log is not None else _default_log
        self._lock = threading.Lock()
        self._written = self._repeated = self._held = 0
        self._dropped = self._discarded = self._write_errors = 0
        self._failed = False
        self._fail_reason = None
        self._closed = False
        self._abandoned = False         # close() gave up waiting for a stuck write
        self._inflight = None           # index of the frame the writer thread is writing
        self._queued = 0                # frames given an index, not yet done by the writer
        self._next = 0                  # the next frame index
        self._last_image = None         # bytes a repeat or hold shows (None: nothing to show yet)
        self._last_sim_t = None         # sim time of that image (None: unknown)
        self._segments = []             # one dict per segment, in order
        self._seg = None                # the current segment's dict
        self._notes = {}                # note kind -> times logged
        self._frame_log = None
        self._csv = None
        self._rows = 0
        self._sink = None
        self._queue = None
        self._thread = None
        if frame_log is not None:
            try:
                self._frame_log = open(frame_log, "x", newline="")
            except FileExistsError:
                raise wire.ExitError(wire.EXIT_SETUP, "%s exists: frames.csv is never overwritten"
                                     % frame_log) from None
            except OSError as e:
                raise wire.ExitError(wire.EXIT_SETUP, "cannot create %s: %s"
                                     % (frame_log, _os_error_text(e))) from None
            try:
                self._csv = csv.writer(self._frame_log, lineterminator="\n")
                self._csv.writerow(wire.FRAMES_COLUMNS)
            except OSError as e:
                self._frame_log.close()
                raise wire.ExitError(wire.EXIT_SETUP, "cannot write %s: %s"
                                     % (frame_log, _os_error_text(e))) from None
        if path is None:
            return                      # the discard sink: no FIFO, no thread
        try:
            try:
                self._sink = opener(path) if opener is not None else _open_fifo(path)
            except OSError as e:
                hint = " (no reader: is ffmpeg running on it?)" if e.errno == errno.ENXIO else ""
                self._fail("cannot open the video %s: %s%s" % (path, _os_error_text(e), hint))
                return
            self._queue = queue.Queue(maxsize=depth)
            self._thread = threading.Thread(target=self._run, name="recorder-writer",
                                            daemon=True)
            self._thread.start()
        except BaseException:
            self._close_sink()
            self._close_frame_log()
            raise

    # ------------------------------------------------------------------ the caller's side
    def put(self, frame, sim_t: float | None = None) -> int | None:
        """A "grab": queue a copy of the frame's bytes (frame.tobytes(), taken here: the sensor
        may reuse its array). Returns the frame index given to it, or None when the queue was
        full (dropped, counted) or the video already failed (counted).
        A frame of the wrong shape, dtype or size is never written: it counts as a write error
        and the slot repeats the previous image (put_repeat's result is returned)."""
        if self._failed or self._closed:
            return self._put("grab", None, None)        # refused: no copy is taken
        data, why = self._frame_bytes(frame)
        if why is not None:
            with self._lock:
                self._write_errors += 1
            self._note("bad_frame", "a frame with %s (expected %s %s, %d bytes) was not written; "
                       "the slot repeats the previous image" % (why, self._shape,
                                                                wire.FRAME_DTYPE, self._nbytes))
            return self._put("repeat", None, None)
        return self._put("grab", data, _sim_t(sim_t))

    def _frame_bytes(self, frame):
        """(bytes, None) for a frame of this writer's shape, dtype and size (a copy: the sensor
        may reuse its array), else (None, what is wrong). Never raises."""
        try:
            has_shape = hasattr(frame, "shape")
            shape = _shape_of(frame)
            dtype = getattr(frame, "dtype", None)
            dtype = None if dtype is None else str(dtype)
        except Exception as e:          # noqa: BLE001 - a bad frame never breaks the loop
            return None, "attributes that cannot be read (%s: %s)" % (type(e).__name__, e)
        if has_shape and shape != self._shape:
            return None, "shape %s" % (shape,)
        if dtype is not None and dtype != wire.FRAME_DTYPE:
            return None, "dtype %s" % dtype
        try:
            data = frame.tobytes()
        except Exception as e:          # noqa: BLE001 - a bad frame never breaks the loop
            return None, "tobytes() failed: %s: %s" % (type(e).__name__, e)
        if not isinstance(data, (bytes, bytearray)) or len(data) != self._nbytes:
            return None, "%s bytes" % (len(data) if isinstance(data, (bytes, bytearray))
                                       else type(data).__name__)
        return bytes(data), None

    def _prime(self, frame) -> str | None:
        """For Recorder.warm_up: the checked warm-up frame becomes the image that a repeat or a
        hold shows until the first grab (a copy of its bytes; sim time unknown, nan in
        frames.csv). Nothing is written and no frame index is used. Returns None, or what is
        wrong with the frame (then nothing changes)."""
        data, why = self._frame_bytes(frame)
        if why is not None:
            return why
        with self._lock:
            self._last_image = data
            self._last_sim_t = None
        return None

    def put_repeat(self) -> int | None:
        """A "repeat" of the last frame put (frames.csv gets kind "repeat" and that image's own
        sim_t; before the first grab, the Recorder's warm-up image, sim_t nan). Returns the
        frame index; None before any image (dropped, counted), when the queue is full (dropped,
        counted) or after a failure."""
        return self._put("repeat", None, None)

    def put_hold(self) -> int | None:
        """A "hold" of the last frame put (a slot between render ticks); otherwise as
        put_repeat()."""
        return self._put("hold", None, None)

    def _current_segment(self) -> dict:
        if self._seg is None:
            self._seg = self._new_segment(NO_SEGMENT)
        return self._seg

    def _new_segment(self, label: str) -> dict:
        seg = {"segment": label, "first_frame": None, "last_frame": None, "sim_t_first": None,
               "sim_t_last": None, "frames_written": 0, "frames_repeated": 0, "frames_held": 0,
               "frames_dropped": 0}
        self._segments.append(seg)
        return seg

    def _count_written(self, kind: str, seg: dict) -> None:
        """Under the lock: one frame of `kind` was put on the stream."""
        self._written += 1
        seg["frames_written"] += 1
        if kind == "repeat":
            self._repeated += 1
            seg["frames_repeated"] += 1
        elif kind == "hold":
            self._held += 1
            seg["frames_held"] += 1

    def _put(self, kind: str, data, sim_t) -> int | None:
        note = None
        row = None
        with self._lock:
            if self._closed:
                self._discarded += 1
                note = ("after_close", "a frame put after close() was discarded")
                index = None
            elif self._failed:
                self._discarded += 1
                return None
            elif kind != "grab" and self._last_image is None:
                seg = self._current_segment()
                self._dropped += 1
                seg["frames_dropped"] += 1
                note = ("no_image", "no image yet to %s: the frame slot is dropped" % kind)
                index = None
            else:
                seg = self._current_segment()
                index = self._next
                if kind != "grab":
                    data = self._last_image     # every queued item carries the bytes it shows
                if self._queue is not None:
                    try:
                        self._queue.put_nowait((index, kind, data, seg))
                    except queue.Full:
                        self._dropped += 1
                        seg["frames_dropped"] += 1
                        return None
                    self._queued += 1
                self._next += 1
                if kind == "grab":
                    self._last_image = data
                    self._last_sim_t = sim_t
                shown = sim_t if kind == "grab" else self._last_sim_t
                if seg["first_frame"] is None:
                    seg["first_frame"] = index
                    seg["sim_t_first"] = shown
                seg["last_frame"] = index
                seg["sim_t_last"] = shown
                self._count_written(kind, seg)
                row = (index, kind, shown, seg["segment"])
        if note is not None:
            self._note(*note)
        if row is not None:
            self._log_row(row)
        return index

    def _log_row(self, row) -> None:
        if self._csv is None:
            return
        try:
            self._csv.writerow((row[0], row[1], _fmt_t(row[2]), row[3]))
            self._rows += 1
            if self._rows % FRAMES_FLUSH_EVERY == 0:
                self._frame_log.flush()
        except (OSError, ValueError) as e:
            with self._lock:
                self._write_errors += 1
            self._note("frames_csv", "frames.csv write failed (%s: %s): frames.csv is closed, the "
                       "video goes on" % (type(e).__name__, e))
            self._close_frame_log()

    def segment(self, label: str) -> None:
        """Label of the segment for the frames put from now on (frames.csv 'segment').
        The label of the current segment again continues it; any other label (also one used
        before) starts a new entry of segments(). ValueError for a label that is not a
        non-empty one-line string or that is "-" (the label before the first call)."""
        if not isinstance(label, str) or not label or label == NO_SEGMENT \
                or "\n" in label or "\r" in label:
            raise ValueError("segment label must be a non-empty one-line string other than %r, "
                             "got %r" % (NO_SEGMENT, label))
        with self._lock:
            if self._seg is not None and self._seg["segment"] == label:
                return
            self._seg = self._new_segment(label)

    def segments(self) -> list[dict]:
        """One dict per segment seen, in order, with wire.SEGMENT_KEYS (frames_written counts every
        frame of the segment written to the stream, repeats and holds included).
        A segment is seen once segment() named it, or ("-") once a frame slot came before the
        first segment() call; first_frame/last_frame and sim_t_first/sim_t_last (s, 3 decimals)
        are those of the frames put in it (None without any)."""
        with self._lock:
            out = []
            for seg in self._segments:
                d = {key: seg[key] for key in wire.SEGMENT_KEYS}
                for key in ("sim_t_first", "sim_t_last"):
                    if d[key] is not None:
                        d[key] = round(d[key], 3)
                out.append(d)
            return out

    @property
    def failed(self) -> bool:
        """True once the video failed (no reader, BrokenPipeError, another OSError)."""
        return self._failed

    def counters(self) -> dict:
        """{"frames_written", "frames_repeated", "frames_held", "frames_dropped",
        "frames_discarded", "video_failed" (bool), "write_errors"}, then "frames_queued" (the
        writer's backlog; see the module docstring)."""
        with self._lock:
            return {"frames_written": self._written, "frames_repeated": self._repeated,
                    "frames_held": self._held, "frames_dropped": self._dropped,
                    "frames_discarded": self._discarded, "video_failed": self._failed,
                    "write_errors": self._write_errors, "frames_queued": self._queued}

    def close(self, timeout: float = 10.0) -> None:
        """Stop the writer thread after the queued frames (bounded by timeout), close the FIFO and
        frames.csv. Idempotent; never raises.
        A writer still busy at the timeout (ffmpeg not reading) is left behind (a daemon thread
        that touches nothing of this object afterwards): the video is marked failed, the frames
        it had not written are lost with it (noted), and its FIFO stays open until the process
        ends.
        frames.csv is closed in every case; a KeyboardInterrupt (a signal while waiting) is not
        an error and still reaches the caller (paths.run_main's exit path relies on it)."""
        try:
            self._close(timeout)
        except Exception as e:          # noqa: BLE001 - close never raises
            self._note("close", "close() failed: %s: %s" % (type(e).__name__, e))

    def _close(self, timeout) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
        try:
            self._stop_thread(timeout)
        finally:
            self._close_frame_log()

    def _stop_thread(self, timeout) -> None:
        try:
            timeout = max(0.0, float(timeout))
        except (TypeError, ValueError):
            timeout = 10.0
        thread = self._thread
        if thread is not None:
            deadline = time.monotonic() + timeout
            stop_sent = False
            while not stop_sent:
                try:
                    self._queue.put(_STOP, timeout=max(0.0, min(0.05, deadline - time.monotonic())))
                    stop_sent = True
                except queue.Full:
                    if time.monotonic() >= deadline or not thread.is_alive():
                        break
            thread.join(max(0.0, deadline - time.monotonic()))
            if thread.is_alive():
                left = 0
                with self._lock:
                    self._abandoned = True
                    if self._inflight is not None:
                        left += 1
                    while True:
                        try:
                            item = self._queue.get_nowait()
                        except queue.Empty:
                            break
                        if item is not _STOP:
                            left += 1
                    self._queued = 0
                    try:
                        self._queue.put_nowait(_STOP)       # ends the thread once its write returns
                    except queue.Full:
                        pass
                self._fail("the writer thread did not finish within %g s (is ffmpeg reading?); "
                           "%d frames were not written" % (timeout, left))
            else:
                self._thread = None

    def _close_frame_log(self) -> None:
        f, self._frame_log, self._csv = self._frame_log, None, None
        if f is None:
            return
        try:
            f.close()
        except (OSError, ValueError) as e:
            with self._lock:
                self._write_errors += 1
            self._note("frames_csv", "closing frames.csv failed: %s: %s" % (type(e).__name__, e))

    # ------------------------------------------------------------------ the writer thread
    def _fail(self, reason: str) -> None:
        with self._lock:
            if self._failed:
                return
            self._failed = True
            self._fail_reason = reason
            self._write_errors += 1
        self._note("failed", "video failed: %s; the run goes on, later frames are counted and "
                   "discarded" % reason)

    def _run(self) -> None:
        while True:
            item = self._queue.get()
            if item is _STOP:
                break
            try:
                index, _kind, data, _seg = item     # data: the image's bytes, for every kind
                with self._lock:
                    if self._abandoned:         # taken after close() gave up on the backlog
                        break
                    live = not self._failed
                    if live:
                        self._inflight = index
                    else:                       # lost with the failed video
                        self._queued -= 1
                if not live:
                    continue
                err = None
                try:
                    _write_all(self._sink, data)
                except BrokenPipeError:
                    err = "ffmpeg closed the video FIFO (broken pipe)"
                except OSError as e:
                    err = "write to the video failed: %s" % _os_error_text(e)
                except Exception as e:  # noqa: BLE001 - the writer thread never dies silently
                    err = "write to the video failed: %s: %s" % (type(e).__name__, e)
                if err is not None:
                    self._fail(err)             # first: no backlog drop before the failure shows
                with self._lock:
                    self._inflight = None
                    if self._abandoned:         # close() gave up on this frame already
                        break
                    self._queued -= 1
            except Exception as e:      # noqa: BLE001 - a bug here must not stop the draining
                with self._lock:
                    abandoned = self._abandoned
                    if not abandoned:
                        self._inflight = None
                        self._queued = max(0, self._queued - 1)
                if abandoned:
                    break
                self._fail("writer thread error: %s: %s" % (type(e).__name__, e))
        self._close_sink()

    def _close_sink(self) -> None:
        sink, self._sink = self._sink, None
        if sink is None:
            return
        try:
            sink.close()
        except Exception as e:          # noqa: BLE001 - e.g. a buffered sink flushing into EPIPE
            if self._abandoned:
                return
            with self._lock:
                already = self._failed
            if already:
                return
            self._fail("closing the video failed: %s: %s" % (type(e).__name__, e))

    def _note(self, kind: str, msg: str) -> None:
        n = self._notes.get(kind, 0) + 1
        self._notes[kind] = n
        if n > NOTE_LIMIT:
            return
        if n == NOTE_LIMIT:
            msg += " (further notes of this kind are not logged; see counters())"
        try:
            self._log(msg)
        except Exception:               # noqa: BLE001 - a note never breaks the loop
            _default_log(msg)


class Recorder:
    """The live and offline camera recorder (Isaac only).

    camera_path: the camera prim (scene_isaac's h.camera_path, wire.CAMERA_PRIM); width, height:
    from --res W H; the sensor is make_sensor(camera_path, (height, width), tick_rate=tick_rate);
    fifo: the FIFO path, or None (frames grabbed and discarded, see the module docstring);
    frame_log: frames.csv path or None.

    The sensor is built first, then the FrameWriter (which opens the FIFO and creates frames.csv;
    an ExitError there releases the sensor again). An exception of the sensor API (building it,
    get_data) is not caught: Kit's state is then suspect and the tool ends through run_main."""

    def __init__(self, camera_path: str, *, width: int, height: int, fifo: str | None = None,
                 frame_log: str | None = None,
                 tick_rate: float | None = wire.CAMERA_TICK_RATE,
                 log: Callable[[str], None] | None = None) -> None:
        self.camera_path = camera_path
        self.res_hw = _check_res((height, width))
        self.fifo = fifo
        self._annotator = wire.CAMERA_ANNOTATOR
        self._log = log if log is not None else _default_log
        self._grabs = self._repeats = self._holds = self._none_data = 0
        self._first_frame = None
        self._closed = False
        self._sensor = None
        self._sensor = make_sensor(camera_path, self.res_hw, tick_rate=tick_rate,
                                   annotator=self._annotator)
        try:
            self._writer = FrameWriter(fifo, self.res_hw, frame_log=frame_log, log=self._log)
        except BaseException:
            self._release_sensor()
            raise

    def warm_up(self, pump: Callable[[], None], frames: int = wire.WARMUP_FRAMES) -> None:
        """The timeline must already play (app_utils.play(commit=True)). Call pump() `frames`
        times, then up to wire.WARMUP_EXTRA_MAX more while read_frame() still returns None;
        check_frame() the first array. Nothing of the warm-up is written; the checked frame
        (a copy) becomes the previous image, so a repeat or hold before the first grab (a first
        grab without data included) shows it, with sim time nan in frames.csv.
        Raises wire.ExitError(EXIT_FIRST_FRAME) on a wrong frame (also one whose bytes cannot be
        read or have the wrong size) or when none came."""
        if not callable(pump):
            raise TypeError("pump must be callable, got %r" % (pump,))
        if isinstance(frames, bool) or not isinstance(frames, int) or frames < 0:
            raise ValueError("warm-up frames must be an int >= 0, got %r" % (frames,))
        if self._closed:
            raise RuntimeError("warm_up() after close()")
        # G1 check: 60 renders, then up to 240 more, are enough for the first 'rgb' array while
        # the timeline plays (smoke_g1 'camera' counts the (None, info) results of the warm-up).
        for _ in range(frames):
            pump()
        extra = 0
        frame, _info = read_frame(self._sensor, self._annotator)
        while frame is None and extra < wire.WARMUP_EXTRA_MAX:
            pump()
            extra += 1
            frame, _info = read_frame(self._sensor, self._annotator)
        if frame is None:
            raise wire.ExitError(wire.EXIT_FIRST_FRAME,
                                 "no camera frame after %d warm-up renders (does the timeline "
                                 "play?)" % (frames + extra))
        check_frame(frame, self.res_hw)
        why = self._writer._prime(frame)
        if why is not None:
            raise wire.ExitError(wire.EXIT_FIRST_FRAME, "the first camera frame (%s %s) cannot "
                                 "be written: %s" % (_shape_of(frame), getattr(frame, "dtype",
                                                                               None), why))
        self._first_frame = list(_shape_of(frame))

    def grab(self, sim_t: float | None = None) -> int | None:
        """After a render: read_frame(); None -> a repeat (counted "none_data"); else
        FrameWriter.put(frame, sim_t). Returns the frame index or None."""
        if self._closed:
            return self._writer.put_repeat()            # counted as discarded
        self._grabs += 1
        frame, _info = read_frame(self._sensor, self._annotator)
        if frame is None:
            self._none_data += 1
            return self._writer.put_repeat()
        return self._writer.put(frame, sim_t)

    def repeat(self) -> int | None:
        """A render tick skipped (late): FrameWriter.put_repeat()."""
        if not self._closed:
            self._repeats += 1
        return self._writer.put_repeat()

    def hold(self) -> int | None:
        """A frame slot between render ticks: FrameWriter.put_hold()."""
        if not self._closed:
            self._holds += 1
        return self._writer.put_hold()

    def segment(self, label: str) -> None:
        """FrameWriter.segment(label)."""
        self._writer.segment(label)

    def segments(self) -> list[dict]:
        """FrameWriter.segments()."""
        return self._writer.segments()

    def counters(self) -> dict:
        """FrameWriter.counters() plus {"grabs", "repeats", "holds", "none_data", "first_frame":
        [H, W, C], "video": the FIFO path or None} (keys in RECORDER_COUNTER_KEYS order).
        grabs, repeats and holds count the calls; none_data the grabs that found no new data
        (each became a repeat); first_frame is None until warm_up() checked a frame."""
        out = self._writer.counters()
        out.update({"grabs": self._grabs, "repeats": self._repeats, "holds": self._holds,
                    "none_data": self._none_data,
                    "first_frame": None if self._first_frame is None else list(self._first_frame),
                    "video": self.fifo})
        return out

    def close(self) -> None:
        """FrameWriter.close(); release the sensor. Idempotent; never raises."""
        if self._closed:
            return
        self._closed = True
        try:
            self._writer.close()
        except Exception as e:          # noqa: BLE001 - close never raises
            self._safe_log("closing the frame writer failed: %s: %s" % (type(e).__name__, e))
        finally:
            self._release_sensor()

    def _release_sensor(self) -> None:
        sensor, self._sensor = self._sensor, None
        if sensor is None:
            return
        # G1 check: SensorRuntime.detach_annotators (6.2 API) releases the annotator before
        # app.close; CameraSensor documents no destroy(). Any error is logged, never raised.
        detach = getattr(sensor, "detach_annotators", None)
        if not callable(detach):
            return
        try:
            detach([self._annotator])
        except Exception as e:          # noqa: BLE001 - close never raises
            self._safe_log("releasing the camera sensor failed: %s: %s" % (type(e).__name__, e))

    def _safe_log(self, msg: str) -> None:
        try:
            self._log(msg)
        except Exception:               # noqa: BLE001
            _default_log(msg)


class NullRecorder:
    """No camera, no video (--world 2d, or --render-every 0): warm_up() does nothing; grab(),
    repeat() and hold() return None; segment() is recorded but no frames exist; segments() is [];
    counters() are zeros (video None); close() does nothing."""

    def __init__(self) -> None:
        self.label = None               # the last segment() label (nothing else uses it)

    def warm_up(self, pump: Callable[[], None], frames: int = wire.WARMUP_FRAMES) -> None:
        return None

    def grab(self, sim_t: float | None = None) -> int | None:
        return None

    def repeat(self) -> int | None:
        return None

    def hold(self) -> int | None:
        return None

    def segment(self, label: str) -> None:
        self.label = label

    def segments(self) -> list[dict]:
        return []

    def counters(self) -> dict:
        out = dict.fromkeys(RECORDER_COUNTER_KEYS, 0)
        out.update({"video_failed": False, "first_frame": None, "video": None})
        return out

    def close(self) -> None:
        return None
