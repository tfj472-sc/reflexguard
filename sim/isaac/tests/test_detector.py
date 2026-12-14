"""Tests of rgisaac.detector (robot-camera range, stage S1): exact area resampling (also against
exact integer overlap weights at the production sizes), the YOLOX pre-processing (BGR, top-left
placement on a canvas of 114, no mean and no std), decode at strides 8/16/32 on synthetic outputs
(square and non-square inputs), the inclusive score threshold, the 300-candidate cap before NMS,
the 100-output cap, class-aware NMS at IoU 0.45, the mapping back by 1/r with no offset and the
clipping, boxes outside the image (never returned, never in the caps or NMS), the pinned-file
refusal (ModelRefused, before onnxruntime is imported) and YoloxOnnx over a fake onnxruntime
module (with its run-time provider fallback disabled). Synthetic data only, except RealModelTests.

Run from the tree root:
    python3 -m unittest discover -s sim/isaac/tests -p test_detector.py -v
RealModelTests (YOLOX-S on dog.jpg: dog, bicycle and truck each >= 0.5 with their boxes within
2 px of an independently decoded reference, person-only output, CPU provider only) runs
only when RG_CAM_ORT_DIR (an onnxruntime installed with pip --target) and RG_CAM_WEIGHTS (the
folder holding yolox_s/yolox_s.onnx and dog/dog.jpg) are both set and those two files are there,
that onnxruntime is built for this interpreter (the Tag of its dist-info WHEEL file, read as
text) and imports, and PIL imports; otherwise it is skipped, with the reason.
Run it isolated:
    RG_CAM_ORT_DIR=$HOME/rg_demo/weights/ort132 RG_CAM_WEIGHTS=$HOME/rg_demo/weights \\
        python3 -I -m unittest discover -s sim/isaac/tests -p test_detector.py -v
"""
import contextlib
import gc
import hashlib
import inspect
import math
import os
import subprocess
import sys
import types
import unittest
import warnings
import weakref
from fractions import Fraction
from unittest import mock

import support

from rgisaac import detector, wire  # noqa: E402

try:
    import numpy as np
except ImportError:                 # every numpy test is skipped (support.needs_numpy)
    np = None

ENV_ORT_DIR = "RG_CAM_ORT_DIR"
ENV_WEIGHTS = "RG_CAM_WEIGHTS"
PERSON, BICYCLE, TRUCK, DOG = 0, 1, 7, 16           # COCO-80 ids
CPU, CUDA = "CPUExecutionProvider", "CUDAExecutionProvider"


def anchor_table(input_hw=(640, 640), strides=(8, 16, 32)):
    """[(stride, row, col)] of every anchor in YOLOX output order, built with plain loops."""
    return [(s, row, col) for s in strides
            for row in range(input_hw[0] // s) for col in range(input_hw[1] // s)]


TABLE_640 = anchor_table()
INDEX_640 = {a: i for i, a in enumerate(TABLE_640)}


def blank_raw(n=len(TABLE_640), dtype="float32"):
    return np.zeros((n, 5 + wire.CAM_NUM_CLASSES), dtype=dtype)


def put_box(raw, i, box, obj=1.0, probs=None, table=TABLE_640):
    """Write anchor i's row so that it decodes to box (x1, y1, x2, y2) in canvas pixels, with
    objectness obj and class probabilities probs ({class: p}; default {person: 1})."""
    s, row, col = table[i]
    x1, y1, x2, y2 = box
    raw[i, 0] = (x1 + x2) / 2.0 / s - col
    raw[i, 1] = (y1 + y2) / 2.0 / s - row
    raw[i, 2] = math.log((x2 - x1) / s)
    raw[i, 3] = math.log((y2 - y1) / s)
    raw[i, 4] = obj
    for c, p in (probs if probs is not None else {PERSON: 1.0}).items():
        raw[i, 5 + c] = p


def as_tuple(box, places=3):
    return tuple(round(v, places) for v in box[:4])


def exact_area_resize(img, out_h, out_w):
    """Area resampling of a small 2-D image with exact rational weights (Fraction)."""
    def weights(n_in, n_out):
        rows = []
        for i in range(n_out):
            lo, hi = Fraction(i * n_in, n_out), Fraction((i + 1) * n_in, n_out)
            rows.append([max(Fraction(0), min(hi, k + 1) - max(lo, Fraction(k))) / (hi - lo)
                         for k in range(n_in)])
        return rows
    h, w = len(img), len(img[0])
    wy, wx = weights(h, out_h), weights(w, out_w)
    return [[float(sum(wy[i][k] * wx[j][m] * int(img[k][m]) for k in range(h) for m in range(w)))
             for j in range(out_w)] for i in range(out_h)]


@contextlib.contextmanager
def onnxruntime_as(mod):
    """sys.modules['onnxruntime'] = mod for the block (None: any import of it fails); only that
    key is touched, and it is restored afterwards."""
    missing = object()
    saved = sys.modules.get("onnxruntime", missing)
    sys.modules["onnxruntime"] = mod
    try:
        yield mod
    finally:
        if saved is missing:
            sys.modules.pop("onnxruntime", None)
        else:
            sys.modules["onnxruntime"] = saved


def fake_ort(available, *, loaded=None, input_shape=(1, 3, 640, 640), raw=None, fail=False,
             file=None, fallback_api=True):
    """A stand-in for the onnxruntime module: get_available_providers() gives `available`;
    InferenceSession records its arguments (mod.sessions) and every run's feed (session.feeds),
    and returns `raw` (zeros if None) or raises a new RuntimeError when `fail`; its
    get_providers() gives `loaded`, or the names it was asked for. With fallback_api, the session
    has disable_fallback(), which sets session.fallback_disabled (an onnxruntime without it:
    fallback_api=False)."""
    mod = types.ModuleType("onnxruntime")
    mod.__version__ = "0.0.0-fake"
    mod.__file__ = file or os.path.join(os.sep, "fake", "onnxruntime", "__init__.py")
    mod.sessions = []
    mod.get_available_providers = lambda: list(available)

    class SessionOptions:
        def __init__(self):
            self.intra_op_num_threads = 0

    class InferenceSession:
        def __init__(self, model, sess_options=None, providers=None):
            self.model, self.options, self.requested = model, sess_options, list(providers)
            self.feeds = []
            self.fallback_disabled = False
            mod.sessions.append(self)

        def get_inputs(self):
            return [types.SimpleNamespace(name="images", shape=list(input_shape))]

        def get_outputs(self):
            return [types.SimpleNamespace(name="output", shape=[1, "N", 85])]

        def get_providers(self):
            if loaded is not None:
                return list(loaded)
            return [p if isinstance(p, str) else p[0] for p in self.requested]

        def run(self, names, feed):
            if fail:
                raise RuntimeError("fake session failure")
            self.feeds.append((list(names), dict(feed)))
            if raw is not None:
                return [raw]
            n = sum((input_shape[2] // s) * (input_shape[3] // s) for s in wire.CAM_STRIDES)
            return [np.zeros((1, n, 85), dtype=np.float32)]

    if fallback_api:
        def disable_fallback(self):
            self.fallback_disabled = True
        InferenceSession.disable_fallback = disable_fallback
    mod.SessionOptions = SessionOptions
    mod.InferenceSession = InferenceSession
    return mod


# =============================================================================== import
class ImportTests(unittest.TestCase):
    def test_importing_loads_neither_numpy_nor_onnxruntime(self):
        code = ("import sys\n"
                "sys.path[:0] = [%r, %r, %r]\n"
                "from rgisaac import detector\n"
                "print(','.join(sorted(m for m in sys.modules\n"
                "                      if m.split('.')[0] in ('numpy', 'onnxruntime'))))\n"
                % (support.ISAAC_DIR, support.SIM_DIR, support.BRIDGE_DIR))
        r = subprocess.run([support.PYTHON, "-c", code], cwd=support.ROOT,
                           stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                           universal_newlines=True, timeout=120)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(r.stdout.strip(), "")

    def test_the_api_names(self):
        for name in ("Box", "area_resize", "preprocess", "decode", "nms", "postprocess",
                     "file_sha256", "ModelRefused", "YoloxOnnx"):
            self.assertTrue(hasattr(detector, name), name)
        self.assertEqual(detector.Box._fields, ("x1", "y1", "x2", "y2", "score", "cls"))
        self.assertTrue(issubclass(detector.ModelRefused, Exception))

    def test_the_defaults_are_wire_constants(self):
        p = inspect.signature(detector.postprocess).parameters
        self.assertEqual(p["conf"].default, wire.CAM_SCORE_MIN)
        self.assertEqual(p["classes"].default, (wire.CAM_PERSON_CLASS,))
        self.assertEqual(p["iou"].default, wire.CAM_NMS_IOU)
        self.assertEqual(p["max_candidates"].default, wire.CAM_MAX_CANDIDATES)
        self.assertEqual(p["max_output"].default, wire.CAM_MAX_OUTPUT)
        self.assertEqual(inspect.signature(detector.decode).parameters["strides"].default,
                         wire.CAM_STRIDES)
        p = inspect.signature(detector.YoloxOnnx).parameters
        self.assertEqual(p["providers"].default, (CUDA, CPU))
        self.assertEqual(p["cpu_threads"].default, wire.CAM_CPU_THREADS)
        self.assertIsNone(p["pinned"].default)
        self.assertEqual(inspect.signature(detector.YoloxOnnx.warm).parameters["n"].default,
                         wire.CAM_WARMUP_RUNS)
        self.assertEqual(detector.CUDA_EP_OPTIONS, {"cudnn_conv_algo_search": "HEURISTIC"})


# =============================================================================== area resampling
@support.needs_numpy
class AreaResizeTests(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(20261208)

    def image(self, *shape):
        return self.rng.integers(0, 256, shape, dtype=np.uint8)

    def test_integer_factors_are_mean_pooling(self):
        img = self.image(12, 18, 3)
        for fy, fx in ((1, 1), (2, 2), (3, 3), (2, 3), (1, 6), (4, 1), (12, 18)):
            out = detector.area_resize(img, 12 // fy, 18 // fx)
            self.assertEqual(out.dtype, np.float32)
            self.assertEqual(out.shape, (12 // fy, 18 // fx, 3))
            want = np.zeros(out.shape, dtype=np.float32)
            for i in range(12 // fy):
                for j in range(18 // fx):
                    for c in range(3):
                        block = img[i * fy:(i + 1) * fy, j * fx:(j + 1) * fx, c]
                        want[i, j, c] = np.float32(int(block.astype(np.int64).sum()) / (fy * fx))
            np.testing.assert_array_equal(out, want, err_msg="factor %d x %d" % (fy, fx))
        grey = self.image(9, 6)
        out = detector.area_resize(grey, 3, 2)
        self.assertEqual(out.shape, (3, 2))
        self.assertEqual(out[1, 1], np.float32(int(grey[3:6, 3:6].astype(np.int64).sum()) / 9))

    def test_1280x720_to_640x360_is_2x2_pooling(self):
        img = self.image(720, 1280, 3)
        out = detector.area_resize(img, 360, 640)
        want = img.reshape(360, 2, 640, 2, 3).astype(np.float64).mean(axis=(1, 3))
        np.testing.assert_array_equal(out, want.astype(np.float32))
        a, b, c, d = (int(v) for v in (img[10, 20, 1], img[10, 21, 1], img[11, 20, 1],
                                       img[11, 21, 1]))
        self.assertEqual(out[5, 10, 1], (a + b + c + d) / 4.0)

    def test_1920x1080_to_640x360_is_3x3_pooling(self):
        img = self.image(1080, 1920, 3)
        out = detector.area_resize(img, 360, 640)
        want = img.reshape(360, 3, 640, 3, 3).astype(np.float64).mean(axis=(1, 3))
        np.testing.assert_array_equal(out, want.astype(np.float32))

    def test_non_integer_factors_match_exact_rational_weights(self):
        for (h, w), (oh, ow) in (((4, 5), (3, 2)), ((3, 4), (7, 9)), ((6, 4), (4, 4)),
                                 ((6, 9), (3, 4)), ((5, 7), (2, 3))):
            img = self.image(h, w)
            out = detector.area_resize(img, oh, ow)
            self.assertEqual(out.dtype, np.float32)
            np.testing.assert_allclose(out, np.array(exact_area_resize(img.tolist(), oh, ow)),
                                       rtol=0, atol=1e-4, err_msg="%s -> %s" % ((h, w), (oh, ow)))

    def test_production_sizes_match_exact_integer_weights(self):
        """dog.jpg 768x576 -> 640x480 and 1280x720 or 1920x1080 -> 416x234 (Tiny and Nano)
        against an exact reference: with output pixel i at [i n_in, (i + 1) n_in) and source
        pixel j at [j n_out, (j + 1) n_out) (both scaled by n_out), the overlap W[i, j] is an
        integer and out = Wy a Wx^T / (n_in_y n_in_x). Every product and partial sum is an integer
        below 2**53, so the float64 matrix products are exact."""
        def weights(n_in, n_out):
            i = np.arange(n_out, dtype=np.int64)[:, None]
            j = np.arange(n_in, dtype=np.int64)[None, :]
            return np.clip(np.minimum((i + 1) * n_in, (j + 1) * n_out)
                           - np.maximum(i * n_in, j * n_out), 0, None).astype(np.float64)
        for (h, w), (oh, ow) in (((576, 768), (480, 640)), ((720, 1280), (234, 416)),
                                 ((1080, 1920), (234, 416))):
            img = self.image(h, w, 3)
            wy, wx = weights(h, oh), weights(w, ow)
            self.assertTrue((wy.sum(axis=1) == h).all() and (wx.sum(axis=1) == w).all())
            out = detector.area_resize(img, oh, ow)
            self.assertEqual((out.shape, out.dtype), ((oh, ow, 3), np.float32))
            for c in range(3):
                want = (wy @ img[..., c].astype(np.float64) @ wx.T) / float(h * w)
                np.testing.assert_allclose(out[..., c], want, rtol=0, atol=1e-4,
                                           err_msg="%s -> %s, channel %d" % ((h, w), (oh, ow), c))

    def test_non_integer_factors_keep_the_mean(self):
        for (h, w), (oh, ow) in (((50, 70), (37, 53)), ((5, 7), (13, 11)), ((576, 768), (480, 640)),
                                 ((720, 1280), (234, 416))):
            img = self.image(h, w, 3)
            out = detector.area_resize(img, oh, ow)
            self.assertEqual(out.shape, (oh, ow, 3))
            for c in range(3):
                self.assertAlmostEqual(float(out[..., c].mean(dtype=np.float64)),
                                       float(img[..., c].mean(dtype=np.float64)), delta=1e-3)

    def test_a_constant_image_stays_constant(self):
        img = np.full((37, 53, 3), 114, dtype=np.uint8)
        for oh, ow in ((13, 17), (37, 53), (80, 100), (1, 1)):
            np.testing.assert_allclose(detector.area_resize(img, oh, ow), 114.0, rtol=0, atol=1e-4)

    def test_weight_rows_sum_to_one(self):
        for n_in, n_out in ((720, 234), (1280, 416), (576, 480), (5, 13), (6, 3), (7, 7)):
            idx, w = detector._area_weights(n_in, n_out)
            self.assertEqual(idx.shape, w.shape)
            np.testing.assert_allclose(w.sum(axis=1), 1.0, rtol=0, atol=1e-12)
            self.assertTrue((idx >= 0).all() and (idx < n_in).all())

    def test_bad_sizes_are_refused(self):
        img = self.image(4, 4, 3)
        for args in ((0, 2), (2, 0), (-1, 2)):
            with self.assertRaises(ValueError):
                detector.area_resize(img, *args)
        for bad in (np.zeros(5, np.uint8), np.zeros((2, 2, 2, 2), np.uint8),
                    np.zeros((0, 4, 3), np.uint8)):
            with self.assertRaises(ValueError):
                detector.area_resize(bad, 2, 2)


# =============================================================================== pre-processing
@support.needs_numpy
class PreprocessTests(unittest.TestCase):
    def test_a_1280x720_frame(self):
        rgb = np.zeros((720, 1280, 3), dtype=np.uint8)
        rgb[..., 0], rgb[..., 1], rgb[..., 2] = 10, 20, 30           # R, G, B
        rgb[0:2, 0:2] = (200, 100, 50)                               # top-left block
        rgb[718:720, 1278:1280] = (1, 2, 3)                          # bottom-right block
        tensor, r = detector.preprocess(rgb, (640, 640))
        self.assertEqual(tensor.shape, (1, 3, 640, 640))
        self.assertEqual(tensor.dtype, np.float32)
        self.assertEqual(r, 0.5)
        self.assertEqual(tensor[0, :, 0, 0].tolist(), [50.0, 100.0, 200.0])        # BGR
        self.assertEqual(tensor[0, :, 359, 639].tolist(), [3.0, 2.0, 1.0])
        middle = tensor[0, :, 100:300, :]                    # no marked pixel in these rows
        self.assertTrue((middle[0] == 30.0).all())                                 # B plane
        self.assertTrue((middle[1] == 20.0).all())                                 # G plane
        self.assertTrue((middle[2] == 10.0).all())                                 # R plane
        pad = tensor[0, :, 360:, :]
        self.assertEqual(pad.shape, (3, 280, 640))
        self.assertTrue((pad == wire.CAM_PAD_VALUE).all())
        self.assertFalse((tensor[0, :, 359, :] == wire.CAM_PAD_VALUE).any())
        rows = [y for y in range(640) if (tensor[0, :, y, :] == 114.0).all()]
        self.assertEqual(rows, list(range(360, 640)))

    def test_a_random_frame_is_its_pooled_image_in_bgr(self):
        rgb = np.random.default_rng(7).integers(0, 256, (720, 1280, 3), dtype=np.uint8)
        keep = rgb.copy()
        tensor, r = detector.preprocess(rgb, (640, 640))
        pooled = rgb.reshape(360, 2, 640, 2, 3).astype(np.float64).mean(axis=(1, 3))
        for c in range(3):
            np.testing.assert_array_equal(tensor[0, c, :360, :],
                                          pooled[..., 2 - c].astype(np.float32))
        np.testing.assert_array_equal(rgb, keep)                    # the input is not changed

    def test_no_mean_and_no_std(self):
        tensor, _ = detector.preprocess(np.full((720, 1280, 3), 255, dtype=np.uint8), (640, 640))
        self.assertEqual(float(tensor[0, :, :360].min()), 255.0)
        self.assertEqual(float(tensor.max()), 255.0)
        self.assertEqual(float(tensor.min()), 114.0)
        tensor, _ = detector.preprocess(np.zeros((720, 1280, 3), dtype=np.uint8), (640, 640))
        self.assertEqual(float(tensor[0, :, :360].max()), 0.0)

    def test_other_sizes(self):
        cases = (((576, 768), (640, 640), 640 / 768, (480, 640)),     # dog.jpg
                 ((1280, 640), (640, 640), 0.5, (640, 320)),          # tall: padding on the right
                 ((100, 50), (640, 640), 6.4, (640, 320)),            # a small crop, upscaled
                 ((720, 1280), (416, 416), 416 / 1280, (234, 416)),   # tiny and nano
                 ((1080, 1920), (640, 640), 1 / 3, (360, 640)))
        for (h, w), input_hw, r_want, (rh, rw) in cases:
            rgb = np.zeros((h, w, 3), dtype=np.uint8)
            rgb[...] = (90, 60, 30)
            tensor, r = detector.preprocess(rgb, input_hw)
            self.assertAlmostEqual(r, r_want, places=12)
            self.assertEqual(tensor.shape, (1, 3) + tuple(input_hw))
            np.testing.assert_allclose(tensor[0, 0, :rh, :rw], 30.0, atol=1e-4)
            np.testing.assert_allclose(tensor[0, 2, :rh, :rw], 90.0, atol=1e-4)
            self.assertTrue((tensor[0, :, rh:, :] == 114.0).all(), (h, w))
            self.assertTrue((tensor[0, :, :, rw:] == 114.0).all(), (h, w))

    def test_bad_images_are_refused(self):
        for bad in (np.zeros((4, 4, 3), np.float32), np.zeros((4, 4), np.uint8),
                    np.zeros((4, 4, 4), np.uint8), np.zeros((0, 4, 3), np.uint8)):
            with self.assertRaises(ValueError):
                detector.preprocess(bad, (640, 640))


# =============================================================================== decode
@support.needs_numpy
class DecodeTests(unittest.TestCase):
    def test_the_anchor_order_and_grid(self):
        boxes, scores = detector.decode(blank_raw(dtype="float64"), (640, 640))
        self.assertEqual(boxes.shape, (8400, 4))
        self.assertEqual(scores.shape, (8400, 80))
        t = np.array(TABLE_640, dtype=np.float64)
        s, cy, cx = t[:, 0], t[:, 1] * t[:, 0], t[:, 2] * t[:, 0]
        want = np.stack((cx - s / 2, cy - s / 2, cx + s / 2, cy + s / 2), axis=1)
        np.testing.assert_array_equal(boxes, want)

    def test_known_anchors_at_strides_8_16_32(self):
        self.assertEqual(INDEX_640[(8, 3, 5)], 245)
        self.assertEqual(INDEX_640[(16, 10, 20)], 6400 + 10 * 40 + 20)
        self.assertEqual(INDEX_640[(32, 19, 19)], 8399)
        raw = blank_raw(dtype="float64")
        raw[245, 0:4] = (0.5, 0.25, 0.0, 0.0)
        raw[6820, 0:4] = (-0.25, 0.75, math.log(2.0), math.log(0.5))
        raw[8399, 0:4] = (0.5, 0.5, math.log(3.0), math.log(5.0))
        boxes, _ = detector.decode(raw[None], (640, 640))
        self.assertEqual(boxes[245].tolist(), [40.0, 22.0, 48.0, 30.0])     # centre (44, 26), 8 x 8
        for got, want in ((boxes[6820], (300.0, 168.0, 332.0, 176.0)),      # (316, 172), 32 x 8
                          (boxes[8399], (576.0, 544.0, 672.0, 704.0))):     # (624, 624), 96 x 160
            for g, w in zip(got.tolist(), want):
                self.assertAlmostEqual(g, w, places=9)

    def test_scores_are_objectness_times_class_probability(self):
        raw = blank_raw()
        raw[100, 4], raw[100, 5 + DOG], raw[100, 5 + PERSON] = 0.5, 0.8, 0.25
        _, scores = detector.decode(raw, (640, 640))
        self.assertAlmostEqual(scores[100, DOG], 0.4, places=7)
        self.assertEqual(scores[100, PERSON], 0.125)
        self.assertEqual(float(np.abs(scores[np.arange(8400) != 100]).max()), 0.0)

    def test_the_batch_axis_and_the_anchor_count(self):
        raw = blank_raw()
        put_box(raw, 500, (10, 20, 50, 80))
        a, _ = detector.decode(raw, (640, 640))
        b, _ = detector.decode(raw[None], (640, 640))
        np.testing.assert_array_equal(a, b)
        for bad in (raw[:-1], np.stack((raw, raw)), raw[:, :5]):
            with self.assertRaises(ValueError):
                detector.decode(bad, (640, 640))
        table = anchor_table((416, 416))
        self.assertEqual(len(table), 3549)
        boxes, _ = detector.decode(blank_raw(3549), (416, 416))
        self.assertEqual(boxes[-1].tolist(), [368.0, 368.0, 400.0, 400.0])   # stride 32, (12, 12)
        self.assertEqual(boxes[2704].tolist(), [-8.0, -8.0, 8.0, 8.0])      # stride 16, (0, 0)

    def test_a_non_square_input(self):
        """64 x 96 (h x w): 8 x 12 + 4 x 6 + 2 x 3 = 126 anchors. A square input cannot tell the
        grid's rows from its columns; this one can (in_h // s rows of in_w // s cells)."""
        table = anchor_table((64, 96))
        self.assertEqual(len(table), 96 + 24 + 6)
        boxes, _ = detector.decode(blank_raw(len(table), dtype="float64"), (64, 96))
        t = np.array(table, dtype=np.float64)
        s, cy, cx = t[:, 0], t[:, 1] * t[:, 0], t[:, 2] * t[:, 0]
        np.testing.assert_array_equal(boxes, np.stack((cx - s / 2, cy - s / 2, cx + s / 2,
                                                       cy + s / 2), axis=1))
        # one known anchor per stride: (stride, row, col) -> index, centre
        for (st, row, col), index in (((8, 7, 11), 7 * 12 + 11), ((16, 1, 5), 96 + 1 * 6 + 5),
                                      ((32, 1, 2), 96 + 24 + 1 * 3 + 2)):
            self.assertEqual(table.index((st, row, col)), index)
            self.assertEqual(boxes[index].tolist(), [col * st - st / 2, row * st - st / 2,
                                                     col * st + st / 2, row * st + st / 2])
        self.assertEqual(boxes[-1].tolist(), [48.0, 16.0, 80.0, 48.0])      # stride 32, row 1, col 2
        raw = blank_raw(len(table), dtype="float64")
        put_box(raw, 7 * 12 + 11, (70, 40, 90, 60), table=table)          # stride 8, last cell
        put_box(raw, 96 + 6 + 5, (60, 10, 100, 30), table=table)          # stride 16, row 1, col 5
        boxes, _ = detector.decode(raw, (64, 96))
        for index, want in ((7 * 12 + 11, (70, 40, 90, 60)), (96 + 6 + 5, (60, 10, 100, 30))):
            for g, w in zip(boxes[index].tolist(), want):
                self.assertAlmostEqual(g, w, places=9)
        # the transposed input has the same anchor count but another grid (12 rows of 8 cells at
        # stride 8): anchor 95 is row 11, col 7 there, so a swapped grid fails the checks above
        boxes, _ = detector.decode(blank_raw(len(table), dtype="float64"), (96, 64))
        self.assertEqual(boxes[95].tolist(), [52.0, 84.0, 60.0, 92.0])     # centre (56, 88)


# =============================================================================== NMS
@support.needs_numpy
class NmsTests(unittest.TestCase):
    A = (0.0, 0.0, 10.0, 10.0)

    def keep(self, boxes, scores, iou=wire.CAM_NMS_IOU, max_out=100):
        k = detector.nms(np.array(boxes, dtype=np.float64), np.array(scores), iou, max_out)
        self.assertEqual(k.dtype, np.int64)
        return k.tolist()

    def test_iou_045(self):
        self.assertEqual(self.keep([self.A, (0, 0, 10, 5)], [0.9, 0.8]), [0])       # IoU 0.5
        self.assertEqual(self.keep([self.A, (0, 0, 10, 4)], [0.9, 0.8]), [0, 1])    # IoU 0.4
        self.assertEqual(self.keep([self.A, (0, 0, 10, 4.5)], [0.9, 0.8]), [0, 1])  # IoU == 0.45
        self.assertEqual(self.keep([self.A, (0, 0, 10, 4.6)], [0.9, 0.8]), [0])     # IoU 0.46

    def test_greedy_best_first(self):
        boxes = [(20 * k, 0, 20 * k + 10, 10) for k in range(5)]
        self.assertEqual(self.keep(boxes, [0.3, 0.9, 0.5, 0.7, 0.1]), [1, 3, 2, 0, 4])
        self.assertEqual(self.keep(boxes, [0.3, 0.9, 0.5, 0.7, 0.1], max_out=2), [1, 3])
        # a suppressed box suppresses nothing: B goes (IoU 0.54 with A), so C stays (0.25 with A)
        self.assertEqual(self.keep([self.A, (3, 0, 13, 10), (6, 0, 16, 10)], [0.9, 0.8, 0.7]),
                         [0, 2])

    def test_ties_and_degenerate_input(self):
        self.assertEqual(self.keep([self.A, self.A], [0.5, 0.5]), [0])
        self.assertEqual(self.keep([(5, 5, 5, 5), (5, 5, 5, 5)], [0.9, 0.8]), [0, 1])
        self.assertEqual(self.keep(np.zeros((0, 4)), []), [])
        self.assertEqual(self.keep([self.A], [0.9], max_out=0), [])


# =============================================================================== postprocess
@support.needs_numpy
class PostprocessTests(unittest.TestCase):
    def run_post(self, raw, **kw):
        r = kw.pop("r", 1.0)
        img_hw = kw.pop("img_hw", (640, 640))
        return detector.postprocess(raw, r, (640, 640), img_hw, **kw)

    def test_the_score_threshold_is_inclusive(self):
        raw = blank_raw()
        put_box(raw, 1000, (10, 10, 50, 90), obj=0.5, probs={PERSON: 0.5})            # 0.25
        put_box(raw, 2000, (200, 10, 240, 90), obj=0.5, probs={PERSON: 0.4999})       # below
        put_box(raw, 3000, (400, 10, 440, 90), obj=0.4999, probs={PERSON: 0.5})       # below
        out = self.run_post(raw)
        self.assertEqual(len(out), 1)
        self.assertEqual(out[0].score, 0.25)
        self.assertEqual(as_tuple(out[0]), (10.0, 10.0, 50.0, 90.0))
        self.assertEqual(len(self.run_post(raw, conf=0.2)), 3)
        self.assertEqual(self.run_post(blank_raw()), [])

    def test_only_the_asked_classes(self):
        raw = blank_raw()
        put_box(raw, 1000, (10, 10, 50, 90), probs={DOG: 0.9})
        put_box(raw, 2000, (200, 10, 240, 90), probs={PERSON: 0.8})
        self.assertEqual([b.cls for b in self.run_post(raw)], [PERSON])
        self.assertEqual([b.cls for b in self.run_post(raw, classes=None)], [DOG, PERSON])
        self.assertEqual([b.cls for b in self.run_post(raw, classes=(DOG,))], [DOG])
        self.assertEqual([b.cls for b in self.run_post(raw, classes=[PERSON, DOG])], [DOG, PERSON])
        with self.assertRaises(ValueError):
            self.run_post(raw, classes=(80,))

    def test_nms_is_per_class(self):
        raw = blank_raw()
        put_box(raw, 1000, (10, 10, 50, 90), probs={PERSON: 0.9, DOG: 0.8})     # one anchor
        put_box(raw, 2000, (10, 10, 50, 90), probs={DOG: 0.7})                  # same box
        out = self.run_post(raw, classes=None)
        self.assertEqual([(b.cls, round(b.score, 6)) for b in out], [(PERSON, 0.9), (DOG, 0.8)])
        self.assertEqual(as_tuple(out[0]), as_tuple(out[1]))

    def test_iou_045_suppression(self):
        raw = blank_raw()
        put_box(raw, 1000, (100, 100, 200, 200), probs={PERSON: 0.9})
        put_box(raw, 1001, (100, 100, 200, 150), probs={PERSON: 0.8})          # IoU 0.5: goes
        put_box(raw, 1002, (300, 300, 400, 400), probs={PERSON: 0.7})
        put_box(raw, 1003, (300, 300, 400, 340), probs={PERSON: 0.6})          # IoU 0.4: stays
        out = self.run_post(raw)
        self.assertEqual([round(b.score, 6) for b in out], [0.9, 0.7, 0.6])

    def build_sponge(self):
        """400 person candidates, best first: the best 300 share one box, the other 100 are
        separate 8 x 8 boxes. Returns (raw, the 400 scores as decode computes them)."""
        raw = blank_raw()
        probs = (0.99 - 0.0015 * np.arange(400)).astype(np.float32)
        for k in range(400):
            if k < 300:
                box = (100, 100, 200, 300)
            else:
                x, y = 10 + 20 * ((k - 300) % 25), 400 + 20 * ((k - 300) // 25)
                box = (x, y, x + 8, y + 8)
            put_box(raw, k, box, obj=1.0, probs={PERSON: float(probs[k])})
        return raw, probs.astype(np.float64)

    def test_the_300_candidate_cap_applies_before_nms(self):
        raw, scores = self.build_sponge()
        out = self.run_post(raw)
        self.assertEqual(len(out), 1)                    # the 100 separate boxes never reach NMS
        self.assertEqual(out[0].score, scores[0])
        self.assertEqual(len(self.run_post(raw, max_candidates=400, max_output=1000)), 101)
        self.assertEqual(len(self.run_post(raw, max_candidates=400)), 100)
        entered = []
        real_nms = detector.nms

        def spy(boxes, s, iou_thr, max_out):
            entered.extend(np.asarray(s).tolist())
            return real_nms(boxes, s, iou_thr, max_out)
        with mock.patch.object(detector, "nms", side_effect=spy):
            self.run_post(raw)
        self.assertEqual(len(entered), wire.CAM_MAX_CANDIDATES)
        self.assertEqual(sorted(entered, reverse=True), sorted(scores, reverse=True)[:300])

    def test_the_100_output_cap(self):
        raw = blank_raw()
        probs = (0.9 - 0.002 * np.arange(150)).astype(np.float32)
        for k in range(150):
            x, y = 10 + 20 * (k % 30), 10 + 20 * (k // 30)
            put_box(raw, 4000 + k, (x, y, x + 8, y + 8), probs={PERSON: float(probs[k])})
        out = self.run_post(raw)
        self.assertEqual(len(out), wire.CAM_MAX_OUTPUT)
        self.assertEqual([b.score for b in out], probs[:100].astype(np.float64).tolist())
        self.assertEqual(len(self.run_post(raw, max_output=1000)), 150)

    def test_boxes_map_back_by_1_over_r_without_offset(self):
        raw = blank_raw()
        put_box(raw, 1000, (100, 50, 300, 250))
        out = self.run_post(raw, r=0.5, img_hw=(720, 1280))
        self.assertEqual(as_tuple(out[0]), (200.0, 100.0, 600.0, 500.0))
        out = self.run_post(raw, r=640 / 768, img_hw=(576, 768))
        self.assertEqual(as_tuple(out[0]), (120.0, 60.0, 360.0, 300.0))
        with self.assertRaises(ValueError):
            self.run_post(raw, r=0.0)

    def test_boxes_are_clipped_to_the_image(self):
        raw = blank_raw()
        put_box(raw, 1000, (600, 300, 660, 380), probs={PERSON: 0.9})
        put_box(raw, 2000, (-10, -20, 50, 60), probs={PERSON: 0.8})
        out = self.run_post(raw, r=0.5, img_hw=(720, 1280))
        self.assertEqual([as_tuple(b) for b in out],
                         [(1200.0, 600.0, 1280.0, 720.0), (0.0, 0.0, 100.0, 120.0)])

    def test_boxes_wholly_outside_the_image_never_come_out(self):
        """A 1280x720 frame fills canvas rows 0-359 (r = 0.5); rows 360-639 are padding. 8 x 8
        boxes at stride-8 anchors decode exactly (log 1 = 0), so the edges are exact."""
        raw = blank_raw()
        put_box(raw, 1000, (300, 480, 308, 488), probs={PERSON: 0.9})    # in the padding rows
        put_box(raw, 2000, (300, 356, 308, 364), probs={PERSON: 0.8})    # straddles row 360
        put_box(raw, 3000, (100, 360, 108, 368), probs={PERSON: 0.7})    # starts at row 360
        put_box(raw, 4000, (100, -8, 108, 0), probs={PERSON: 0.6})       # ends at row 0
        put_box(raw, 5000, (-8, 100, 0, 108), probs={PERSON: 0.5})       # ends at column 0
        put_box(raw, 5001, (632, 100, 640, 108), probs={PERSON: 0.4})    # ends at column 640
        out = self.run_post(raw, r=0.5, img_hw=(720, 1280))
        self.assertEqual([as_tuple(b) for b in out],
                         [(600.0, 712.0, 616.0, 720.0), (1264.0, 200.0, 1280.0, 216.0)])
        self.assertEqual([round(b.score, 6) for b in out], [0.8, 0.4])
        raw = blank_raw()                       # a tall 1280x640 image: padding columns 320-639
        put_box(raw, 1000, (400, 100, 408, 108), probs={PERSON: 0.9})
        put_box(raw, 2000, (316, 100, 324, 108), probs={PERSON: 0.8})
        out = self.run_post(raw, r=0.5, img_hw=(1280, 640))
        self.assertEqual([as_tuple(b) for b in out], [(632.0, 200.0, 640.0, 216.0)])
        for b in out:
            self.assertTrue(b.x1 < b.x2 and b.y1 < b.y2)

    def test_an_outside_box_suppresses_nothing(self):
        """A box in the padding (score 0.9) overlaps a box that straddles the image's bottom edge
        (score 0.8) at IoU 0.72: it must not suppress it before being dropped."""
        raw = blank_raw()
        put_box(raw, 1000, (100, 362, 200, 400), probs={PERSON: 0.9})
        put_box(raw, 2000, (100, 350, 200, 398), probs={PERSON: 0.8})
        out = self.run_post(raw, r=0.5, img_hw=(720, 1280))
        self.assertEqual([(as_tuple(b), round(b.score, 6)) for b in out],
                         [((200.0, 700.0, 400.0, 720.0), 0.8)])

    def test_outside_boxes_take_no_place_in_the_caps(self):
        """400 better-scored candidates in the padding would fill the 300-candidate cap and the
        100-output cap; they are no candidates, so the one box in the image comes out."""
        raw = blank_raw()
        for k in range(400):
            x, y = 8 * (k % 80), 400 + 8 * (k // 80)
            put_box(raw, 3680 + k, (x, y, x + 8, y + 8), probs={PERSON: 0.99 - 0.001 * k})
        put_box(raw, 100, (10, 10, 50, 90), probs={PERSON: 0.5})
        for kw in ({}, {"max_candidates": 1}, {"max_output": 1}):
            out = self.run_post(raw, r=0.5, img_hw=(720, 1280), **kw)
            self.assertEqual([(as_tuple(b), round(b.score, 6)) for b in out],
                             [((20.0, 20.0, 100.0, 180.0), 0.5)], kw)

    def test_a_box_of_zero_width_never_comes_out(self):
        raw = blank_raw()
        put_box(raw, 1000, (10, 10, 50, 90), probs={PERSON: 0.9})
        put_box(raw, 2000, (200, 10, 240, 90), probs={PERSON: 0.95})
        raw[2000, 2] = -1000.0                           # exp underflows to 0: width 0
        with warnings.catch_warnings():
            warnings.simplefilter("error")
            out = self.run_post(raw)
        self.assertEqual([as_tuple(b) for b in out], [(10.0, 10.0, 50.0, 90.0)])

    def test_box_types_and_order(self):
        raw = blank_raw()
        for k, p in enumerate((0.3, 0.9, 0.6)):
            put_box(raw, 1000 + 7 * k, (100 * k, 0, 100 * k + 50, 50), probs={PERSON: p})
        out = self.run_post(raw)
        self.assertEqual([round(b.score, 6) for b in out], [0.9, 0.6, 0.3])
        for b in out:
            self.assertIsInstance(b, detector.Box)
            self.assertEqual([type(v) for v in b], [float] * 5 + [int])

    def test_rows_that_are_not_finite_never_come_out(self):
        raw = blank_raw()
        put_box(raw, 1000, (10, 10, 50, 90), probs={PERSON: 0.9})
        put_box(raw, 2000, (200, 10, 240, 90), probs={PERSON: 0.95})
        put_box(raw, 3000, (300, 10, 340, 90), probs={PERSON: 0.95})
        put_box(raw, 4000, (400, 10, 440, 90), probs={PERSON: 0.95})
        raw[2000, 0] = np.nan
        raw[3000, 2] = 1e4                               # exp overflows
        raw[4000, 5 + PERSON] = np.nan                   # a NaN score is below every conf
        with warnings.catch_warnings():
            warnings.simplefilter("error")
            out = self.run_post(raw)
        self.assertEqual([as_tuple(b) for b in out], [(10.0, 10.0, 50.0, 90.0)])


# =============================================================================== pinned files
class PinnedFileTests(unittest.TestCase):
    """The refusals need neither onnxruntime nor numpy."""

    def write(self, d, name, data):
        path = os.path.join(d, name)
        with open(path, "wb") as f:
            f.write(data)
        return path

    def test_file_sha256(self):
        data = b"rg" * (3 << 19)                          # 3 MiB: several chunks
        with support.temp_dir() as d:
            path = self.write(d, "x.onnx", data)
            self.assertEqual(detector.file_sha256(path), hashlib.sha256(data).hexdigest())

    def test_an_unpinned_basename_is_refused(self):
        data = b"some model"
        digest = hashlib.sha256(data).hexdigest()
        with support.temp_dir() as d, onnxruntime_as(None):
            path = self.write(d, "evil.onnx", data)
            with self.assertRaises(detector.ModelRefused) as cm:
                detector.YoloxOnnx(path)
            self.assertIn("not a pinned model file", str(cm.exception))
            self.assertIn("yolox_s.onnx", str(cm.exception))
            with self.assertRaises(detector.ModelRefused):
                detector.YoloxOnnx(path, pinned={"model.onnx": digest})   # right bytes, wrong name

    def test_a_wrong_sha256_is_refused(self):
        with support.temp_dir() as d, onnxruntime_as(None):
            path = self.write(d, "yolox_s.onnx", b"not the pinned file")
            with self.assertRaises(detector.ModelRefused) as cm:
                detector.YoloxOnnx(path)
            self.assertIn(wire.CAM_MODEL_SHA256["yolox_s.onnx"], str(cm.exception))
            self.assertIn(hashlib.sha256(b"not the pinned file").hexdigest(), str(cm.exception))
            path = self.write(d, "model.onnx", b"model A")
            with self.assertRaises(detector.ModelRefused):
                detector.YoloxOnnx(path,
                                   pinned={"model.onnx": hashlib.sha256(b"model B").hexdigest()})

    def test_onnxruntime_is_imported_only_after_the_check(self):
        """With the import made to fail, a pinned file gets as far as the import (ImportError),
        an unpinned one never does (ModelRefused)."""
        with support.temp_dir() as d, onnxruntime_as(None):
            path = self.write(d, "model.onnx", b"model A")
            with self.assertRaises(ImportError):
                detector.YoloxOnnx(path,
                                   pinned={"model.onnx": hashlib.sha256(b"model A").hexdigest()})
            with self.assertRaises(detector.ModelRefused):
                detector.YoloxOnnx(path, pinned={"model.onnx": "0" * 64})


# =============================================================================== YoloxOnnx, faked
class FakeOrtTests(unittest.TestCase):
    """YoloxOnnx over a fake onnxruntime module (no onnxruntime needed)."""

    MODEL = b"fake yolox model bytes"

    def setUp(self):
        self._tmp = support.temp_dir()
        self.dir = self._tmp.__enter__()
        self.addCleanup(self._tmp.__exit__, None, None, None)
        self.path = os.path.join(self.dir, "model.onnx")
        with open(self.path, "wb") as f:
            f.write(self.MODEL)
        self.pinned = {"model.onnx": hashlib.sha256(self.MODEL).hexdigest()}

    def make(self, mod, **kw):
        with onnxruntime_as(mod):
            return detector.YoloxOnnx(self.path, pinned=self.pinned, **kw)

    def test_only_available_providers_are_requested_in_order(self):
        mod = fake_ort([CPU])
        det = self.make(mod)
        self.assertEqual(mod.sessions[0].requested, [CPU])
        self.assertEqual(det.providers, [CPU])
        mod = fake_ort([CUDA, CPU, "CoreMLExecutionProvider"])
        det = self.make(mod)
        self.assertEqual(mod.sessions[0].requested,
                         [(CUDA, {"cudnn_conv_algo_search": "HEURISTIC"}), CPU])
        self.assertEqual(det.providers, [CUDA, CPU])
        mod = fake_ort([CUDA, CPU])
        self.make(mod, providers=(CPU, CUDA))
        self.assertEqual(mod.sessions[0].requested,
                         [CPU, (CUDA, {"cudnn_conv_algo_search": "HEURISTIC"})])
        with self.assertRaises(RuntimeError):
            self.make(fake_ort(["CoreMLExecutionProvider"]))

    def test_providers_are_the_sessions_not_the_available_ones(self):
        det = self.make(fake_ort([CUDA, CPU], loaded=[CPU]))      # the CUDA provider did not load
        self.assertEqual(det.providers, [CPU])

    def test_the_run_time_provider_fallback_is_disabled(self):
        """onnxruntime would move a session whose provider fails in a run to the CPU provider
        and carry on; YoloxOnnx disables that, so `providers` stays true for the whole take."""
        mod = fake_ort([CUDA, CPU])
        self.make(mod)
        self.assertTrue(mod.sessions[0].fallback_disabled)
        mod = fake_ort([CPU], fallback_api=False)                  # an onnxruntime without it
        det = self.make(mod)
        self.assertFalse(hasattr(mod.sessions[0], "disable_fallback"))
        self.assertEqual(det.providers, [CPU])

    def test_session_options_and_the_checked_bytes(self):
        mod = fake_ort([CPU])
        self.make(mod)
        self.assertEqual(mod.sessions[0].options.intra_op_num_threads, wire.CAM_CPU_THREADS)
        self.assertEqual(mod.sessions[0].model, self.MODEL)       # bytes, not the path
        mod = fake_ort([CPU])
        self.make(mod, cpu_threads=3)
        self.assertEqual(mod.sessions[0].options.intra_op_num_threads, 3)

    def test_attributes(self):
        det = self.make(fake_ort([CPU], input_shape=(1, 3, 416, 416)))
        self.assertEqual(det.path, os.path.abspath(self.path))
        self.assertEqual(det.name, "model.onnx")
        self.assertEqual(det.sha256, self.pinned["model.onnx"])
        self.assertEqual((det.input_name, det.output_name), ("images", "output"))
        self.assertEqual(det.input_hw, (416, 416))
        self.assertEqual(det.ort_version, "0.0.0-fake")
        self.assertTrue(det.ort_file.endswith("__init__.py"))
        self.assertIsNone(det.last_infer_ms)
        with self.assertRaises(ValueError):
            self.make(fake_ort([CPU], input_shape=(1, 3, "height", "width")))

    def test_ort_dir(self):
        ort_dir = os.path.join(self.dir, "ort")
        os.mkdir(ort_dir)
        inside = os.path.join(ort_dir, "onnxruntime", "__init__.py")
        with mock.patch.object(sys, "path", list(sys.path)):
            self.make(fake_ort([CPU], file=inside), ort_dir=ort_dir)
            self.assertEqual(sys.path[0], ort_dir)
            self.make(fake_ort([CPU], file=inside), ort_dir=ort_dir)
            self.assertEqual(sys.path.count(ort_dir), 1)
            with self.assertRaises(ImportError):                  # loaded from elsewhere
                self.make(fake_ort([CPU]), ort_dir=ort_dir)
            with self.assertRaises(ValueError):
                self.make(fake_ort([CPU], file=inside), ort_dir=os.path.join(self.dir, "nope"))

    @support.needs_numpy
    def test_run_raw_detect_and_warm(self):
        raw = blank_raw()[None]
        put_box(raw[0], 1000, (100, 50, 300, 250), probs={PERSON: 0.9, DOG: 0.6})
        mod = fake_ort([CPU], raw=raw)
        det = self.make(mod)
        rgb = np.zeros((720, 1280, 3), dtype=np.uint8)
        rgb[..., 0] = 200
        out, r = det.run_raw(rgb)
        self.assertEqual((out.shape, out.dtype, r), ((8400, 85), np.float32, 0.5))
        self.assertIsInstance(det.last_infer_ms, float)
        names, feed = mod.sessions[0].feeds[0]
        self.assertEqual((names, list(feed)), (["output"], ["images"]))
        tensor = feed["images"]
        self.assertEqual((tensor.shape, tensor.dtype), ((1, 3, 640, 640), np.float32))
        self.assertEqual(tensor[0, :, 0, 0].tolist(), [0.0, 0.0, 200.0])
        dets = det.detect(rgb)
        self.assertEqual([(as_tuple(b), b.cls) for b in dets], [((200.0, 100.0, 600.0, 500.0), 0)])
        self.assertEqual(len(det.detect(rgb, classes=None)), 2)
        self.assertEqual(det.detect(rgb, conf=0.95), [])

    @support.needs_numpy
    def test_warm(self):
        mod = fake_ort([CPU], input_shape=(1, 3, 64, 64))        # small feeds
        det = self.make(mod)
        times = det.warm(n=3)
        self.assertEqual(len(times), 3)
        self.assertTrue(all(isinstance(t, float) and t >= 0.0 for t in times))
        feeds = mod.sessions[0].feeds
        self.assertEqual(len(feeds), 3)
        for _, feed in feeds:                                    # uniform grey 114, pad 114
            self.assertEqual(feed["images"].shape, (1, 3, 64, 64))
            self.assertTrue((feed["images"] == 114.0).all())
        det.warm()
        self.assertEqual(len(feeds), 3 + wire.CAM_WARMUP_RUNS)

    @support.needs_numpy
    def test_no_reference_cycles(self):
        rgb = np.zeros((72, 128, 3), dtype=np.uint8)
        was_enabled = gc.isenabled()
        gc.disable()
        try:
            det = self.make(fake_ort([CPU]))
            det.detect(rgb)
            ref = weakref.ref(det)
            del det
            self.assertIsNone(ref(), "YoloxOnnx is in a reference cycle")
            det = self.make(fake_ort([CPU], fail=True))
            try:
                det.run_raw(rgb)
            except RuntimeError:
                pass
            kept = [k for k, v in vars(det).items()
                    if isinstance(v, (BaseException, types.TracebackType, types.MethodType,
                                      types.FrameType))]
            self.assertEqual(kept, [])
            ref = weakref.ref(det)
            del det
            self.assertIsNone(ref(), "YoloxOnnx kept alive after a failed run")
        finally:
            if was_enabled:
                gc.enable()


# =============================================================================== the real model
def wheel_tags(ort_dir):
    """The Tag values of the onnxruntime*.dist-info/WHEEL files in ort_dir (read as text)."""
    tags = []
    for name in sorted(os.listdir(ort_dir)):
        path = os.path.join(ort_dir, name, "WHEEL")
        if name.startswith("onnxruntime") and name.endswith(".dist-info") and os.path.isfile(path):
            with open(path) as f:
                tags += [ln.split(":", 1)[1].strip() for ln in f if ln.startswith("Tag:")]
    return tags


def built_for_this_python(tags):
    """True when a wheel tag (python-abi-platform) names this interpreter (cpXY) or abi3."""
    mine = "cp%d%d" % sys.version_info[:2]
    return any(len(t.split("-")) == 3 and (t.split("-")[0] == mine or t.split("-")[1] == "abi3")
               for t in tags)


@support.needs_numpy
class RealModelTests(unittest.TestCase):
    """YOLOX-S on dog.jpg through YoloxOnnx and the CPU provider (see the module docstring)."""

    @classmethod
    def setUpClass(cls):
        ort_dir, weights = os.environ.get(ENV_ORT_DIR, ""), os.environ.get(ENV_WEIGHTS, "")
        if not ort_dir or not weights:
            raise unittest.SkipTest("set %s and %s to run YOLOX-S on dog.jpg"
                                    % (ENV_ORT_DIR, ENV_WEIGHTS))
        ort_dir = os.path.abspath(os.path.expanduser(ort_dir))
        weights = os.path.abspath(os.path.expanduser(weights))
        if not os.path.isdir(ort_dir):
            raise unittest.SkipTest("%s=%s is not a directory" % (ENV_ORT_DIR, ort_dir))
        model = os.path.join(weights, "yolox_s", "yolox_s.onnx")
        dog = os.path.join(weights, "dog", "dog.jpg")
        missing = [p for p in (model, dog) if not os.path.isfile(p)]
        if missing:
            raise unittest.SkipTest("not found: %s" % ", ".join(missing))
        tags = wheel_tags(ort_dir)
        if tags and not built_for_this_python(tags):
            raise unittest.SkipTest("the onnxruntime in %s is built for %s, this is cp%d%d"
                                    % (ort_dir, ", ".join(tags), sys.version_info[0],
                                       sys.version_info[1]))
        try:
            from PIL import Image
        except Exception as e:                           # noqa: BLE001 (any failure skips)
            raise unittest.SkipTest("PIL does not import: %r" % (e,))
        cls.saved_path = list(sys.path)
        sys.path.insert(0, ort_dir)
        try:
            import onnxruntime  # noqa: F401
        except Exception as e:                           # noqa: BLE001 (any failure skips)
            sys.path[:] = cls.saved_path
            raise unittest.SkipTest("onnxruntime from %s does not import: %r" % (ort_dir, e))
        cls.ort_dir = ort_dir
        try:
            cls.det = detector.YoloxOnnx(model, ort_dir=ort_dir, providers=(CPU,))
            with Image.open(dog) as im:
                cls.rgb = np.asarray(im.convert("RGB"))
        except BaseException:
            sys.path[:] = cls.saved_path
            raise

    @classmethod
    def tearDownClass(cls):
        sys.path[:] = cls.saved_path
        cls.det = None

    # The best box per class on dog.jpg (768x576 px), as an independent decode of the same model
    # output gave it in the S1 review (its own pre-processing, anchor grid built from loops,
    # exp sizes, obj x cls scores and a pure-Python NMS); it matches the picture's layout.
    DOG_BOXES = {BICYCLE: (124.4, 119.7, 560.7, 421.1), DOG: (134.3, 222.9, 310.3, 549.3),
                 TRUCK: (462.7, 77.1, 694.1, 171.7)}

    def test_dog_bicycle_and_truck(self):
        dets = self.det.detect(self.rgb, classes=None)
        found = ", ".join("%d:%.3f" % (b.cls, b.score) for b in dets)
        for cls, want in sorted(self.DOG_BOXES.items()):
            mine = [b for b in dets if b.cls == cls]
            self.assertTrue(mine, "no box of class %d (all: %s)" % (cls, found))
            best = max(mine, key=lambda b: b.score)
            self.assertGreaterEqual(best.score, 0.5, "class %d: %.3f (all: %s)"
                                    % (cls, best.score, found))
            for got, ref in zip(best[:4], want):        # the geometry, not only the scores
                self.assertAlmostEqual(got, ref, delta=2.0, msg="class %d box %s, reference %s"
                                       % (cls, as_tuple(best, 1), want))

    def test_person_only(self):
        """dog.jpg holds no person: nothing at the default conf 0.25 (the best person score is
        below 0.01), and at conf 0.001 a non-empty list of person boxes only, best first."""
        self.assertEqual(self.det.detect(self.rgb), [])
        low = self.det.detect(self.rgb, conf=0.001)
        self.assertTrue(low, "no person box at conf 0.001")
        self.assertTrue(all(b.cls == PERSON for b in low), [b.cls for b in low])
        self.assertEqual([b.score for b in low], sorted((b.score for b in low), reverse=True))
        self.assertLess(low[0].score, 0.25)

    def test_only_the_cpu_provider(self):
        self.assertEqual(self.det.providers, [CPU])
        self.assertEqual(self.det.input_hw, (640, 640))
        self.assertTrue(os.path.realpath(self.det.ort_file).startswith(
            os.path.realpath(self.ort_dir) + os.sep), self.det.ort_file)

    def test_the_sigmoids_are_inside_the_graph(self):
        raw, r = self.det.run_raw(self.rgb)
        self.assertEqual(raw.shape, (8400, 85))
        self.assertAlmostEqual(r, 640 / 768, places=12)
        self.assertGreaterEqual(float(raw[:, 4:].min()), 0.0)
        self.assertLessEqual(float(raw[:, 4:].max()), 1.0)
        self.assertLess(float(raw[:, 2:4].min()), 0.0)        # the size logs are not squashed


if __name__ == "__main__":
    unittest.main()
