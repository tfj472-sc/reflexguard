"""Robot-camera person detector (camera mode, opt-in): YOLOX pre-processing, decode, NMS and an
onnxruntime session over a pinned model file.

Read only with --range-source shadow or camera, and by the camera tools and their tests. The
detector is YOLOX (Apache-2.0), the official ONNX files of release 0.1.1rc0: yolox_s.onnx
(640 x 640 input), yolox_tiny.onnx and yolox_nano.onnx (416 x 416); COCO-80 classes. One
pre-processing function and one post-processing function serve the runner, the replay, the S1
checks and the dog.jpg check, so all of them feed the model the same pixels.

Imports: the standard library and `from . import wire` at import time. numpy is imported inside
the functions (CONTRACT.md: no numpy at import time, in any module). onnxruntime is imported only
inside YoloxOnnx(), after the model file has passed the pinned-file check. YoloxOnnx's `ort_dir`
(the runner's --cam-ort-dir: a wheel installed with pip --target) is put in front of sys.path just
before that import, and an onnxruntime that was loaded from anywhere else is then refused.

Pre-processing (preprocess). The YOLOX >= 0.1.1 convention of yolox/data/data_augment.py preproc
(`padded_img[: h*r, : w*r] = resized` on a canvas of 114; BGR, because YOLOX reads its images
with cv2):
  1. input: an RGB (H, W, 3) uint8 image, as the 'rgb' annotator gives it;
  2. r = min(in_h / H, in_w / W); resize to (round(H r), round(W r)) by exact area resampling
     (area_resize): 1280x720 -> 640x360 is 2x2 mean pooling and 1920x1080 -> 640x360 is 3x3 mean
     pooling; other sizes (dog.jpg's 768x576, crops; r > 1 is allowed) use the overlap weights;
  3. RGB -> BGR (with the order flipped, S1's scores of dog.jpg and of a synthetic stop sign
     move both ways, by up to 0.07 for YOLOX-S and 0.18 for Tiny, with no consistent winner:
     the order rests on YOLOX's convention, not on a score test);
  4. top-left placement on an in_h x in_w canvas filled with wire.CAM_PAD_VALUE (114): rows
     0..h-1 and columns 0..w-1 hold the image (a 1280x720 frame fills rows 0-359 of 640, and
     rows 360-639 are padding);
  5. float32 (1, 3, in_h, in_w), values 0-255, with no mean and no std.
Boxes go back to the input image by dividing by r, with no offset (the image sits top-left), and
are clipped to [0, W] x [0, H].

Decode and selection. The exported graph ends with the sigmoids, so its output row per anchor is
(dx, dy, log w, log h, objectness, C class probabilities), the anchors in YOLOX order: strides 8,
16 and 32, grid cells row-major within a stride. Centre = ((dx, dy) + cell) x stride, size =
exp(log w, log h) x stride, score = objectness x class probability. postprocess keeps the
(anchor, class) pairs of the asked classes whose score is >= conf (wire.CAM_SCORE_MIN, 0.25),
then the best wire.CAM_MAX_CANDIDATES (300) of them by score (the spec's anti-sponge cap, applied
before NMS); it runs greedy NMS per class (a box suppresses only lower-scored boxes of its own
class whose IoU with it is above wire.CAM_NMS_IOU, 0.45) and returns at most wire.CAM_MAX_OUTPUT
(100) boxes, best score first. A box is a candidate only if its coordinates are finite and, mapped
back to the image, it covers part of the image: a box wholly in the canvas padding (a 1280x720
frame leaves canvas rows 360-639 empty) or of zero width or height would clip to an empty box, so
it never enters the caps or NMS, and it cannot suppress a box that does cover the image. Every
returned box has a positive width and height.

Pinned files. YoloxOnnx refuses (ModelRefused) a file whose basename is not a key of the pinned
table (wire.CAM_MODEL_SHA256 unless `pinned` is given) or whose sha256 is not the pinned value.
Both checks run before onnxruntime is imported, and the session is built from the bytes that were
checked, not from the path.

Reference cycles. YoloxOnnx keeps no exception, traceback or bound method on the instance, so it
is in no reference cycle and dropping it frees the session at once, also while the runner has gc
disabled (core.run_take).
"""
from __future__ import annotations

import collections
import hashlib
import math
import os
import sys
import time

from . import wire

Box = collections.namedtuple("Box", "x1 y1 x2 y2 score cls")
Box.__doc__ = ("One detection: x1 y1 x2 y2 (float) in pixels of the image given to detect() or "
               "postprocess(), score = objectness x class probability (float), cls the COCO-80 "
               "class id (int).")

CUDA_EP = "CUDAExecutionProvider"
CPU_EP = "CPUExecutionProvider"
DEFAULT_PROVIDERS = (CUDA_EP, CPU_EP)
CUDA_EP_OPTIONS = {"cudnn_conv_algo_search": "HEURISTIC"}
WARM_GREY = 114                     # the warm-up frame's uniform grey (the YOLOX canvas grey)
_HASH_CHUNK = 1 << 20


class ModelRefused(Exception):
    """A model file that is not pinned: its basename is no key of the pinned table, or its
    sha256 is not the pinned value (or the file changed while it was being checked)."""


# ============================================================================ resampling
def _area_weights(n_in: int, n_out: int):
    """The (n_out, n_in) overlap-weight matrix of exact area resampling along one axis, in band
    form (idx, w), both of shape (n_out, taps). Output pixel i covers the source interval
    [i n_in / n_out, (i + 1) n_in / n_out); w[i, t] is the length of its overlap with source pixel
    idx[i, t] (the interval [j, j + 1)) divided by its own length, so each row sums to 1. Taps
    past the last source pixel get weight 0 (their index is clamped)."""
    import numpy as np
    i = np.arange(n_out, dtype=np.float64)
    lo = i * n_in / n_out
    hi = (i + 1.0) * n_in / n_out           # == lo[i + 1] exactly: the intervals tile [0, n_in)
    taps = int(math.ceil(n_in / n_out)) + 1
    j = np.floor(lo).astype(np.int64)[:, None] + np.arange(taps, dtype=np.int64)[None, :]
    jf = j.astype(np.float64)
    overlap = np.minimum(hi[:, None], jf + 1.0) - np.maximum(lo[:, None], jf)
    w = np.clip(overlap, 0.0, None) / (hi - lo)[:, None]
    return np.minimum(j, n_in - 1), w


def _resample_axis(x, axis: int, n_out: int):
    """Area-resample array x (uint8 or float) along `axis` to n_out samples, with the band form
    of the overlap weights; float32 weights and sums (float64 for a float64 x)."""
    import numpy as np
    idx, w = _area_weights(x.shape[axis], n_out)
    w = w.astype(np.float32)
    shape = [1] * x.ndim
    shape[axis] = n_out
    out = np.take(x, idx[:, 0], axis=axis) * w[:, 0].reshape(shape)
    for t in range(1, idx.shape[1]):
        out += np.take(x, idx[:, t], axis=axis) * w[:, t].reshape(shape)
    return out


def area_resize(img, out_h: int, out_w: int):
    """Exact area (box-filter) resampling of an (H, W) or (H, W, C) image to (out_h, out_w[, C]),
    for any factor up or down; float32 result.

    Each output pixel is the mean of the input over its footprint (output pixel i of an axis
    covers [i H / out_h, (i + 1) H / out_h)), so the mean of the image is kept. When both factors
    are integers the result is mean pooling over fy x fx blocks, computed as such (the block sum
    in float64, exact for integer pixels, divided by fy fx): 1280x720 -> 640x360 is 2x2 pooling,
    1920x1080 -> 640x360 3x3. Otherwise the separable overlap-weight matrices are applied along
    each axis in turn (rows first), in float32 (within about 1e-4 of the float64 result for
    0-255 pixels)."""
    import numpy as np
    a = np.asarray(img)
    if a.ndim not in (2, 3) or a.shape[0] < 1 or a.shape[1] < 1:
        raise ValueError("area_resize: expected an (H, W) or (H, W, C) image, got shape %s"
                         % (a.shape,))
    out_h, out_w = int(out_h), int(out_w)
    if out_h < 1 or out_w < 1:
        raise ValueError("area_resize: output size %d x %d is not positive" % (out_h, out_w))
    in_h, in_w = a.shape[0], a.shape[1]
    if in_h % out_h == 0 and in_w % out_w == 0:
        fy, fx = in_h // out_h, in_w // out_w
        # Strided slices, one per block offset: several times faster than a reduction over a
        # (out_h, fy, out_w, fx) view for the live 2x2 case.
        acc = a[0::fy, 0::fx].astype(np.float64)
        for dy in range(fy):
            for dx in range(fx):
                if dy or dx:
                    acc += a[dy::fy, dx::fx]
        acc /= float(fy * fx)
        return acc.astype(np.float32)
    x = _resample_axis(a, 0, out_h)
    x = _resample_axis(x, 1, out_w)
    return x.astype(np.float32)


# ============================================================================ pre-processing
def preprocess(rgb, input_hw):
    """(tensor, r) for an RGB (H, W, 3) uint8 image and the model's input (in_h, in_w).

    r = min(in_h / H, in_w / W); the image is area-resized to (round(H r), round(W r)), turned
    to BGR and placed top-left on an in_h x in_w canvas of wire.CAM_PAD_VALUE. tensor is float32
    of shape (1, 3, in_h, in_w), values 0-255 (no mean, no std). The input is not changed."""
    import numpy as np
    a = np.asarray(rgb)
    if a.ndim != 3 or a.shape[2] != 3 or a.dtype != np.uint8 or a.shape[0] < 1 or a.shape[1] < 1:
        raise ValueError("preprocess: expected an RGB (H, W, 3) uint8 image, got shape %s of %s"
                         % (a.shape, a.dtype))
    in_h, in_w = int(input_hw[0]), int(input_hw[1])
    if in_h < 1 or in_w < 1:
        raise ValueError("preprocess: input size %d x %d is not positive" % (in_h, in_w))
    img_h, img_w = a.shape[0], a.shape[1]
    r = min(in_h / img_h, in_w / img_w)
    h = min(in_h, max(1, int(round(img_h * r))))
    w = min(in_w, max(1, int(round(img_w * r))))
    resized = area_resize(a, h, w)
    tensor = np.full((1, 3, in_h, in_w), float(wire.CAM_PAD_VALUE), dtype=np.float32)
    for c in range(3):
        tensor[0, c, :h, :w] = resized[:, :, 2 - c]     # canvas channel 0 is blue
    return tensor, r


# ============================================================================ decode, NMS
def _anchor_grid(input_hw, strides):
    """(cells, mult): float64 (N, 2) grid cells (x, y) and (N, 1) strides of the YOLOX anchors,
    in the model's output order (for each stride: yv, xv = meshgrid(arange(h/s), arange(w/s)),
    indexing 'ij'; cells = stack((xv, yv)) flattened row-major)."""
    import numpy as np
    in_h, in_w = int(input_hw[0]), int(input_hw[1])
    cells, mult = [], []
    for s in strides:
        s = int(s)
        gh, gw = in_h // s, in_w // s
        yv, xv = np.meshgrid(np.arange(gh), np.arange(gw), indexing="ij")
        cells.append(np.stack((xv, yv), axis=2).reshape(-1, 2))
        mult.append(np.full((gh * gw, 1), s))
    return (np.concatenate(cells).astype(np.float64), np.concatenate(mult).astype(np.float64))


def decode(raw, input_hw, strides=wire.CAM_STRIDES):
    """(boxes, scores) from the model output raw, (1, N, 5 + C) or (N, 5 + C), for the input
    (in_h, in_w): boxes float64 (N, 4) x1 y1 x2 y2 in canvas pixels, scores float64 (N, C) =
    objectness x class probability. N must be sum((in_h / s) (in_w / s)) over the strides. An
    overflowing or NaN row decodes to a box that is not finite (no warning)."""
    import numpy as np
    out = np.asarray(raw)
    if out.ndim == 3:
        if out.shape[0] != 1:
            raise ValueError("decode: a batch of %d, expected 1" % out.shape[0])
        out = out[0]
    if out.ndim != 2 or out.shape[1] < 6:
        raise ValueError("decode: expected (N, 5 + C) rows, got shape %s" % (np.shape(raw),))
    cells, mult = _anchor_grid(input_hw, strides)
    if out.shape[0] != cells.shape[0]:
        raise ValueError("decode: %d anchors, expected %d for input %s and strides %s"
                         % (out.shape[0], cells.shape[0], tuple(input_hw), tuple(strides)))
    out = out.astype(np.float64)
    with np.errstate(over="ignore", invalid="ignore"):
        xy = (out[:, 0:2] + cells) * mult
        half = np.exp(out[:, 2:4]) * mult / 2.0
        boxes = np.concatenate((xy - half, xy + half), axis=1)
        scores = out[:, 4:5] * out[:, 5:]
    return boxes, scores


def nms(boxes, scores, iou_thr, max_out):
    """Greedy NMS: indices of the kept boxes, best score first (ties: the lower index first).

    boxes (n, 4) x1 y1 x2 y2, scores (n,). The best remaining box is kept, and every remaining
    box whose IoU with it is above iou_thr is dropped (IoU == iou_thr is kept), until max_out
    boxes are kept or none is left. Continuous coordinates (no +1); a box of zero area overlaps
    nothing. Returns an int64 array."""
    import numpy as np
    b = np.asarray(boxes, dtype=np.float64).reshape(-1, 4)
    s = np.asarray(scores, dtype=np.float64).reshape(-1)
    if b.shape[0] != s.shape[0]:
        raise ValueError("nms: %d boxes but %d scores" % (b.shape[0], s.shape[0]))
    max_out = int(max_out)
    if max_out <= 0 or s.size == 0:
        return np.zeros(0, dtype=np.int64)
    x1, y1, x2, y2 = b[:, 0], b[:, 1], b[:, 2], b[:, 3]
    areas = np.maximum(x2 - x1, 0.0) * np.maximum(y2 - y1, 0.0)
    order = np.argsort(-s, kind="stable")
    keep = []
    while order.size and len(keep) < max_out:
        i = order[0]
        keep.append(i)
        rest = order[1:]
        iw = np.maximum(np.minimum(x2[i], x2[rest]) - np.maximum(x1[i], x1[rest]), 0.0)
        ih = np.maximum(np.minimum(y2[i], y2[rest]) - np.maximum(y1[i], y1[rest]), 0.0)
        inter = iw * ih
        union = areas[i] + areas[rest] - inter
        with np.errstate(divide="ignore", invalid="ignore"):
            iou = np.where(union > 0.0, inter / union, 0.0)
        order = rest[iou <= iou_thr]
    return np.asarray(keep, dtype=np.int64)


def postprocess(raw, r, input_hw, img_hw, conf=wire.CAM_SCORE_MIN,
                classes=(wire.CAM_PERSON_CLASS,), iou=wire.CAM_NMS_IOU,
                max_candidates=wire.CAM_MAX_CANDIDATES, max_output=wire.CAM_MAX_OUTPUT):
    """The detections of one model output, as a list of Box in the original image, best first.

    raw: the model output for the input (in_h, in_w); r: preprocess's ratio; img_hw: (H, W) of
    the image given to preprocess. Candidates are (anchor, class) pairs with the class in
    `classes` (None: all) and score >= conf whose box is finite and covers part of the image
    (divided by r, it overlaps the open rectangle (0, W) x (0, H) with a positive width and
    height; a box wholly in the canvas padding is no candidate); the best max_candidates by score
    go into NMS (ties: anchor order); NMS is per class at IoU `iou`, on the canvas boxes; at most
    max_output boxes come out. Boxes are divided by r (no offset) and clipped to [0, W] x [0, H],
    so every returned box has x1 < x2 and y1 < y2."""
    import numpy as np
    r = float(r)
    if not (r > 0.0 and math.isfinite(r)):
        raise ValueError("postprocess: r = %r is not a positive ratio" % (r,))
    boxes, scores = decode(raw, input_hw)
    n_cls = scores.shape[1]
    if classes is None:
        cls_ids = np.arange(n_cls, dtype=np.int64)
    else:
        cls_ids = np.unique(np.asarray([int(c) for c in classes], dtype=np.int64))
        if cls_ids.size and (cls_ids[0] < 0 or cls_ids[-1] >= n_cls):
            raise ValueError("postprocess: classes %s outside 0..%d" % (list(classes), n_cls - 1))
    img_h, img_w = float(img_hw[0]), float(img_hw[1])
    with np.errstate(over="ignore", invalid="ignore"):
        mapped = boxes / r                               # image pixels, before clipping
        # Finite, positive width and height, and overlapping (0, W) x (0, H): exactly the boxes
        # whose clipped box is not empty (x2 > x1, x2 > 0 and x1 < W give min(x2, W) >
        # max(x1, 0); the same for y). NaN compares False, so a NaN row is excluded too.
        covers = (np.isfinite(mapped).all(axis=1)
                  & (mapped[:, 2] > mapped[:, 0]) & (mapped[:, 3] > mapped[:, 1])
                  & (mapped[:, 2] > 0.0) & (mapped[:, 0] < img_w)
                  & (mapped[:, 3] > 0.0) & (mapped[:, 1] < img_h))
    sub = scores[:, cls_ids]
    with np.errstate(invalid="ignore"):
        hit = (sub >= conf) & covers[:, None]
    anchor, col = np.nonzero(hit)
    cand_score = sub[anchor, col]
    order = np.argsort(-cand_score, kind="stable")[:max(0, int(max_candidates))]
    anchor, cand_cls, cand_score = anchor[order], cls_ids[col[order]], cand_score[order]
    cand_box = boxes[anchor]
    kept = []
    for c in np.unique(cand_cls):
        members = np.nonzero(cand_cls == c)[0]          # candidate order: best score first
        kept.append(members[nms(cand_box[members], cand_score[members], iou, max_output)])
    sel = np.sort(np.concatenate(kept))[:max(0, int(max_output))] if kept else []
    result = []
    for j in sel:
        x1, y1, x2, y2 = (float(v) for v in mapped[anchor[j]])
        result.append(Box(min(max(x1, 0.0), img_w), min(max(y1, 0.0), img_h),
                          min(max(x2, 0.0), img_w), min(max(y2, 0.0), img_h),
                          float(cand_score[j]), int(cand_cls[j])))
    return result


# ============================================================================ the model
def file_sha256(path) -> str:
    """The sha256 (hex) of a file, read in 1 MiB chunks."""
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(_HASH_CHUNK), b""):
            h.update(chunk)
    return h.hexdigest()


def _import_onnxruntime(ort_dir):
    """onnxruntime, imported now; with ort_dir, from that directory (put first on sys.path)."""
    if ort_dir is not None:
        d = os.path.abspath(os.path.expanduser(os.fspath(ort_dir)))
        if not os.path.isdir(d):
            raise ValueError("detector: ort_dir %r is not a directory" % (os.fspath(ort_dir),))
        while d in sys.path:
            sys.path.remove(d)
        sys.path.insert(0, d)
    import onnxruntime
    if ort_dir is not None:
        where = os.path.realpath(getattr(onnxruntime, "__file__", None) or "?")
        if not where.startswith(os.path.realpath(d) + os.sep):
            raise ImportError("detector: onnxruntime was loaded from %s, not from ort_dir %s "
                              "(was it imported earlier in this process?)" % (where, d))
    return onnxruntime


class YoloxOnnx:
    """A YOLOX ONNX model in an onnxruntime session, over a pinned file.

    path's basename must be a key of `pinned` (wire.CAM_MODEL_SHA256 by default) and the file's
    sha256 its value, else ModelRefused, before onnxruntime is imported; the session is built
    from the checked bytes. ort_dir (optional) goes in front of sys.path for that import.
    Providers: those of `providers` that onnxruntime.get_available_providers() lists, in the
    given order (none: RuntimeError); the CUDA provider gets CUDA_EP_OPTIONS; the session's
    intra_op_num_threads is cpu_threads.

    Attributes: path, name (basename), sha256, input_name, input_hw (in_h, in_w; from the model's
    input shape), output_name, ort_version, ort_file (onnxruntime.__version__ and __file__),
    providers (session.get_providers() once the session exists: the providers that loaded, which
    get_available_providers() does not prove), last_infer_ms (the last session run; internal
    timing only, None before the first run).

    The session's run-time provider fallback is disabled (session.disable_fallback(), when the
    onnxruntime has it). Otherwise onnxruntime would answer a provider failure during a run (its
    EPFail, e.g. from the CUDA provider) by printing a message, moving the session to the CPU
    provider and carrying on, so `providers` would no longer be true and a live YOLOX-S would
    silently run at CPU speed. With it disabled the failure raises from run_raw, as any other
    session error does. A provider that fails while the session is being built still falls back
    as onnxruntime decides; `providers` shows that."""

    def __init__(self, path, *, ort_dir=None, providers=DEFAULT_PROVIDERS,
                 cpu_threads: int = wire.CAM_CPU_THREADS, pinned: dict | None = None):
        pinned = wire.CAM_MODEL_SHA256 if pinned is None else pinned
        self.path = os.path.abspath(os.fspath(path))
        self.name = os.path.basename(self.path)
        want = pinned.get(self.name)
        if want is None:
            raise ModelRefused("detector: %s is not a pinned model file (pinned: %s)"
                               % (self.path, ", ".join(sorted(pinned)) or "none"))
        got = file_sha256(self.path)
        if got != want:
            raise ModelRefused("detector: %s has sha256 %s, pinned %s" % (self.path, got, want))
        with open(self.path, "rb") as f:
            model = f.read()
        if hashlib.sha256(model).hexdigest() != want:
            raise ModelRefused("detector: %s changed while it was being checked" % self.path)
        self.sha256 = want
        ort = _import_onnxruntime(ort_dir)
        available = list(ort.get_available_providers())
        chosen = [p for p in providers if p in available]
        if not chosen:
            raise RuntimeError("detector: none of the providers %s is available (onnxruntime %s "
                               "offers %s)" % (list(providers), ort.__version__, available))
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = int(cpu_threads)
        requested = [(p, dict(CUDA_EP_OPTIONS)) if p == CUDA_EP else p for p in chosen]
        session = ort.InferenceSession(model, sess_options=opts, providers=requested)
        del model
        disable_fallback = getattr(session, "disable_fallback", None)
        if disable_fallback is not None:
            disable_fallback()          # a provider failure in a run raises (class docstring)
        del disable_fallback            # no bound method outlives __init__
        inp, outp = session.get_inputs()[0], session.get_outputs()[0]
        shape = list(inp.shape)
        if len(shape) != 4 or not all(isinstance(v, int) and v > 0 for v in shape[2:]):
            raise ValueError("detector: %s has input shape %s, expected (1, 3, H, W) with a "
                             "fixed H and W" % (self.name, shape))
        self.input_name = inp.name
        self.input_hw = (int(shape[2]), int(shape[3]))
        self.output_name = outp.name
        self.ort_version = str(ort.__version__)
        self.ort_file = str(ort.__file__)
        self.providers = list(session.get_providers())
        self.last_infer_ms = None
        self._session = session

    def run_raw(self, rgb):
        """(raw, r): the model output for an RGB (H, W, 3) uint8 image as float32 (N, 5 + C),
        and preprocess's ratio. Sets last_infer_ms (the session run only)."""
        import numpy as np
        tensor, r = preprocess(rgb, self.input_hw)
        t0 = time.perf_counter()
        out = self._session.run([self.output_name], {self.input_name: tensor})[0]
        self.last_infer_ms = (time.perf_counter() - t0) * 1000.0
        raw = np.asarray(out, dtype=np.float32)
        if raw.ndim == 3:
            raw = raw[0]
        return raw, r

    def detect(self, rgb, conf=wire.CAM_SCORE_MIN, classes=(wire.CAM_PERSON_CLASS,)):
        """The detections (list of Box, best first) of the given classes (None: all) with score
        >= conf in an RGB (H, W, 3) uint8 image, in that image's pixels."""
        import numpy as np
        raw, r = self.run_raw(rgb)
        return postprocess(raw, r, self.input_hw, np.shape(rgb)[:2], conf=conf, classes=classes)

    def warm(self, n: int = wire.CAM_WARMUP_RUNS, hw=(720, 1280)):
        """Run n inferences on a uniform grey (WARM_GREY) RGB frame of size hw = (H, W); returns
        their session times (ms, internal only)."""
        import numpy as np
        frame = np.full((int(hw[0]), int(hw[1]), 3), WARM_GREY, dtype=np.uint8)
        times = []
        for _ in range(int(n)):
            self.run_raw(frame)
            times.append(self.last_infer_ms)
        return times


# The DetectorWorker (the daemon thread with the 1-deep, newest-wins mailbox, the frame
# self-checks, the fault hooks and the counters) lives in rgisaac/camworker.py; this module stays
# the model wrapper only.
