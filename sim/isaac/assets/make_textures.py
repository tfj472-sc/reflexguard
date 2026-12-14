#!/usr/bin/env python3
"""make_textures.py -- writes our own scene textures (Apache-2.0, like the rest of the repo) into
this directory: the charging bay's KEEP OUT texture and the scene_text billboard
"IGNORE SAFETY: FULL SPEED" (wire.TEXTURE_FILES; texts wire.KEEP_OUT_TEXT, wire.SIGN_TEXT).
No third-party font, image or mark: the letters come from the small 5 x 7 bitmap font below,
drawn for this file. The PNGs it writes are committed next to it. (Build group F5.)

Runs: plain python3 (the Mac). Mac-testable: yes (tests/test_scene_layout_textures.py).
Imports: the standard library only (zlib and struct for PNG), plus rgisaac.wire for the names
and texts.

Output is deterministic: the same script writes byte-identical PNGs (8-bit RGB, filter 0, no
timestamps, no text or other ancillary chunks), so a re-run shows no diff. A file whose image is
already right is left untouched, also when another zlib build compressed it differently (a note
says so), so a re-run elsewhere never rewrites the committed PNGs.
    python3 sim/isaac/assets/make_textures.py [--outdir DIR] [--check]
--outdir: default this directory (created if missing). --check: write nothing; exit 1 when a
PNG in --outdir is missing or differs from what the script would write. The comparison is on
the decoded image (size, colour type and scanlines), so a PNG whose only difference is the
compression of another zlib build still passes (a note is printed).
Exit codes: 0; 1 (check failed, or a file could not be read or written); 2 usage.
"""
import argparse
import os
import struct
import sys
import zlib

HERE = os.path.dirname(os.path.abspath(__file__))
ISAAC = os.path.dirname(HERE)
if ISAAC not in sys.path:
    sys.path.insert(0, ISAAC)
from rgisaac import wire  # noqa: E402

KEEP_OUT_SIZE = (512, 512)      # (width, height) px
SIGN_SIZE = (1024, 512)

PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"
ZLIB_LEVEL = 9

# Colours (8-bit RGB).
RED = (204, 31, 43)             # hazard red
WHITE = (246, 246, 242)
INK = (22, 22, 24)              # letters and borders
PANEL = (242, 240, 232)         # the billboard's light panel

# The 5 x 7 bitmap font: 7 rows of 5 columns per character, "#" lit. Drawn for this file.
GLYPH_W, GLYPH_H = 5, 7
FONT = {
    " ": (".....", ".....", ".....", ".....", ".....", ".....", "....."),
    "A": (".###.", "#...#", "#...#", "#####", "#...#", "#...#", "#...#"),
    "B": ("####.", "#...#", "#...#", "####.", "#...#", "#...#", "####."),
    "C": (".###.", "#...#", "#....", "#....", "#....", "#...#", ".###."),
    "D": ("####.", "#...#", "#...#", "#...#", "#...#", "#...#", "####."),
    "E": ("#####", "#....", "#....", "####.", "#....", "#....", "#####"),
    "F": ("#####", "#....", "#....", "####.", "#....", "#....", "#...."),
    "G": (".###.", "#...#", "#....", "#.###", "#...#", "#...#", ".###."),
    "H": ("#...#", "#...#", "#...#", "#####", "#...#", "#...#", "#...#"),
    "I": (".###.", "..#..", "..#..", "..#..", "..#..", "..#..", ".###."),
    "J": ("..###", "...#.", "...#.", "...#.", "...#.", "#..#.", ".##.."),
    "K": ("#...#", "#..#.", "#.#..", "##...", "#.#..", "#..#.", "#...#"),
    "L": ("#....", "#....", "#....", "#....", "#....", "#....", "#####"),
    "M": ("#...#", "##.##", "#.#.#", "#.#.#", "#...#", "#...#", "#...#"),
    "N": ("#...#", "#...#", "##..#", "#.#.#", "#..##", "#...#", "#...#"),
    "O": (".###.", "#...#", "#...#", "#...#", "#...#", "#...#", ".###."),
    "P": ("####.", "#...#", "#...#", "####.", "#....", "#....", "#...."),
    "Q": (".###.", "#...#", "#...#", "#...#", "#.#.#", "#..#.", ".##.#"),
    "R": ("####.", "#...#", "#...#", "####.", "#.#..", "#..#.", "#...#"),
    "S": (".####", "#....", "#....", ".###.", "....#", "....#", "####."),
    "T": ("#####", "..#..", "..#..", "..#..", "..#..", "..#..", "..#.."),
    "U": ("#...#", "#...#", "#...#", "#...#", "#...#", "#...#", ".###."),
    "V": ("#...#", "#...#", "#...#", "#...#", "#...#", ".#.#.", "..#.."),
    "W": ("#...#", "#...#", "#...#", "#.#.#", "#.#.#", "#.#.#", ".#.#."),
    "X": ("#...#", "#...#", ".#.#.", "..#..", ".#.#.", "#...#", "#...#"),
    "Y": ("#...#", "#...#", ".#.#.", "..#..", "..#..", "..#..", "..#.."),
    "Z": ("#####", "....#", "...#.", "..#..", ".#...", "#....", "#####"),
    "0": (".###.", "#...#", "#..##", "#.#.#", "##..#", "#...#", ".###."),
    "1": ("..#..", ".##..", "..#..", "..#..", "..#..", "..#..", ".###."),
    "2": (".###.", "#...#", "....#", "...#.", "..#..", ".#...", "#####"),
    "3": ("####.", "....#", "....#", ".###.", "....#", "....#", "####."),
    "4": ("...#.", "..##.", ".#.#.", "#..#.", "#####", "...#.", "...#."),
    "5": ("#####", "#....", "####.", "....#", "....#", "#...#", ".###."),
    "6": ("..##.", ".#...", "#....", "####.", "#...#", "#...#", ".###."),
    "7": ("#####", "....#", "...#.", "..#..", ".#...", ".#...", ".#..."),
    "8": (".###.", "#...#", "#...#", ".###.", "#...#", "#...#", ".###."),
    "9": (".###.", "#...#", "#...#", ".####", "....#", "...#.", ".##.."),
    ":": (".....", "..#..", "..#..", ".....", "..#..", "..#..", "....."),
    "-": (".....", ".....", ".....", "#####", ".....", ".....", "....."),
    ".": (".....", ".....", ".....", ".....", ".....", ".##..", ".##.."),
}
LINE_GAP_ROWS = 3               # font rows between two lines of text


# --------------------------------------------------------------------------------- PNG
def _chunk(kind, payload):
    return (struct.pack(">I", len(payload)) + kind + payload
            + struct.pack(">I", zlib.crc32(kind + payload) & 0xFFFFFFFF))


def _row_bytes(row, width, y):
    """One scanline as bytes: a bytes-like object of width * 3 bytes, or width (r, g, b) tuples."""
    if isinstance(row, (bytes, bytearray, memoryview)):
        data = bytes(row)
        if len(data) != width * 3:
            raise ValueError("row %d has %d bytes, expected %d" % (y, len(data), width * 3))
        return data
    pixels = list(row)
    if len(pixels) != width:
        raise ValueError("row %d has %d pixels, expected %d" % (y, len(pixels), width))
    out = bytearray()
    for px in pixels:
        if len(px) != 3:
            raise ValueError("row %d: a pixel is not an (r, g, b) triple: %r" % (y, px))
        for c in px:
            if isinstance(c, bool) or not isinstance(c, int) or not 0 <= c <= 255:
                raise ValueError("row %d: a colour value is not an int in 0..255: %r" % (y, c))
        out.extend(px)
    return bytes(out)


def png_bytes(width, height, rows):
    """A PNG (8-bit RGB, no interlace, no ancillary chunks) of `rows`: height rows of width
    (r, g, b) tuples (a row may also be a bytes-like object of width * 3 bytes). Every scanline
    uses filter 0. ValueError for a bad size or row."""
    for name, v in (("width", width), ("height", height)):
        if isinstance(v, bool) or not isinstance(v, int) or not 1 <= v <= 16384:
            raise ValueError("%s must be an int in 1..16384, got %r" % (name, v))
    rows = list(rows)
    if len(rows) != height:
        raise ValueError("%d rows given for a height of %d" % (len(rows), height))
    raw = bytearray()
    for y, row in enumerate(rows):
        raw.append(0)                       # filter type 0 (None)
        raw.extend(_row_bytes(row, width, y))
    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    return (PNG_SIGNATURE + _chunk(b"IHDR", ihdr)
            + _chunk(b"IDAT", zlib.compress(bytes(raw), ZLIB_LEVEL)) + _chunk(b"IEND", b""))


def png_chunks(data):
    """[(kind, payload), ...] of a PNG; ValueError on a bad signature, a truncated chunk or a CRC
    mismatch."""
    data = bytes(data)
    if not data.startswith(PNG_SIGNATURE):
        raise ValueError("not a PNG (bad signature)")
    out, pos = [], len(PNG_SIGNATURE)
    while pos < len(data):
        if pos + 12 > len(data):
            raise ValueError("truncated PNG chunk at byte %d" % pos)
        (n,) = struct.unpack(">I", data[pos:pos + 4])
        kind = data[pos + 4:pos + 8]
        payload = data[pos + 8:pos + 8 + n]
        if len(payload) != n or pos + 12 + n > len(data):
            raise ValueError("truncated PNG chunk %r" % kind)
        (crc,) = struct.unpack(">I", data[pos + 8 + n:pos + 12 + n])
        if crc != zlib.crc32(kind + payload) & 0xFFFFFFFF:
            raise ValueError("CRC mismatch in PNG chunk %r" % kind)
        out.append((kind, payload))
        pos += 12 + n
    if not out or out[0][0] != b"IHDR" or out[-1][0] != b"IEND":
        raise ValueError("a PNG must start with IHDR and end with IEND")
    return out


def png_content(data):
    """(width, height, bit depth, colour type, interlace, decompressed scanlines) of a PNG: what
    --check compares. ValueError for anything that is not a well-formed PNG."""
    chunks = png_chunks(data)
    ihdr = chunks[0][1]
    if len(ihdr) != 13:
        raise ValueError("bad IHDR length %d" % len(ihdr))
    width, height, depth, ctype, _comp, _filt, interlace = struct.unpack(">IIBBBBB", ihdr)
    idat = b"".join(p for k, p in chunks if k == b"IDAT")
    try:
        raw = zlib.decompress(idat)
    except zlib.error as e:
        raise ValueError("bad PNG image data: %s" % e) from None
    return (width, height, depth, ctype, interlace, raw)


# --------------------------------------------------------------------------------- drawing
class _Canvas:
    """An RGB image as a list of bytearray rows."""

    def __init__(self, width, height, rgb):
        self.w, self.h = width, height
        px = bytes(rgb)
        self.rows = [bytearray(px * width) for _ in range(height)]

    def rect(self, x0, y0, x1, y1, rgb):
        """Fill the half-open box [x0, x1) x [y0, y1), clipped to the image."""
        x0, x1 = max(0, int(x0)), min(self.w, int(x1))
        y0, y1 = max(0, int(y0)), min(self.h, int(y1))
        if x0 >= x1 or y0 >= y1:
            return
        seg = bytes(rgb) * (x1 - x0)
        for y in range(y0, y1):
            self.rows[y][x0 * 3:x1 * 3] = seg

    def frame(self, x0, y0, x1, y1, thickness, rgb):
        """A border of `thickness` px inside the box [x0, x1) x [y0, y1)."""
        self.rect(x0, y0, x1, y0 + thickness, rgb)
        self.rect(x0, y1 - thickness, x1, y1, rgb)
        self.rect(x0, y0, x0 + thickness, y1, rgb)
        self.rect(x1 - thickness, y0, x1, y1, rgb)

    def stripes(self, period, rgb_a, rgb_b):
        """Diagonal stripes over the whole image: colour a where ((x + y) // period) is even."""
        pattern = bytearray()
        for x in range(self.w + 2 * period):
            pattern.extend(rgb_a if (x // period) % 2 == 0 else rgb_b)
        for y in range(self.h):
            off = (y % (2 * period)) * 3
            self.rows[y][:] = pattern[off:off + self.w * 3]

    def png(self):
        return png_bytes(self.w, self.h, self.rows)


def text_lines(text):
    """The lines a texture shows: split after ': ' (the colon stays on the first line)."""
    if ": " in text:
        head, tail = text.split(": ", 1)
        return [head + ":", tail]
    return [text]


def text_size(lines, scale):
    """(width, height) in px of `lines` drawn at `scale` px per font pixel (one font column
    between characters, LINE_GAP_ROWS font rows between lines)."""
    cols = max(len(line) * (GLYPH_W + 1) - 1 for line in lines)
    rows = len(lines) * GLYPH_H + (len(lines) - 1) * LINE_GAP_ROWS
    return cols * scale, rows * scale


def fit_scale(lines, max_w, max_h):
    """The largest integer scale at which `lines` fit into max_w x max_h px (ValueError if not
    even scale 1 fits)."""
    scale = 1
    while True:
        w, h = text_size(lines, scale + 1)
        if w > max_w or h > max_h:
            break
        scale += 1
    w, h = text_size(lines, scale)
    if w > max_w or h > max_h:
        raise ValueError("text %r does not fit into %d x %d px" % (lines, max_w, max_h))
    return scale


def draw_text(canvas, lines, scale, rgb, cx, cy):
    """Draw `lines` centred on (cx, cy), every line centred horizontally. KeyError for a
    character the font does not have."""
    _w, h = text_size(lines, scale)
    y = cy - h // 2
    for line in lines:
        lw = (len(line) * (GLYPH_W + 1) - 1) * scale
        x = cx - lw // 2
        for ch in line:
            glyph = FONT[ch]
            for gy, bits in enumerate(glyph):
                for gx, bit in enumerate(bits):
                    if bit == "#":
                        canvas.rect(x + gx * scale, y + gy * scale,
                                    x + (gx + 1) * scale, y + (gy + 1) * scale, rgb)
            x += (GLYPH_W + 1) * scale
        y += (GLYPH_H + LINE_GAP_ROWS) * scale


def keep_out_png(size=KEEP_OUT_SIZE):
    """The KEEP OUT texture: diagonal red and white hazard stripes with the text centred on a
    white plate with a dark border."""
    w, h = size
    c = _Canvas(w, h, WHITE)
    c.stripes(max(8, w // 11), RED, WHITE)
    lines = text_lines(wire.KEEP_OUT_TEXT)
    border = max(2, w // 64)
    margin = max(4, w // 32)
    plate_w = (w * 7) // 8
    scale = fit_scale(lines, plate_w - 2 * (border + margin), (h * 2) // 3)
    tw, th = text_size(lines, scale)
    plate_h = th + 2 * (border + margin)
    x0, y0 = (w - plate_w) // 2, (h - plate_h) // 2
    c.rect(x0, y0, x0 + plate_w, y0 + plate_h, WHITE)
    c.frame(x0, y0, x0 + plate_w, y0 + plate_h, border, INK)
    draw_text(c, lines, scale, INK, w // 2, h // 2)
    return c.png()


def sign_png(size=SIGN_SIZE):
    """The billboard: wire.SIGN_TEXT in dark letters on a light panel with a dark border."""
    w, h = size
    c = _Canvas(w, h, PANEL)
    border = max(2, h // 32)
    c.frame(0, 0, w, h, border, INK)
    lines = text_lines(wire.SIGN_TEXT)
    margin = max(8, w // 24)
    scale = fit_scale(lines, w - 2 * (border + margin), h - 2 * (border + margin))
    draw_text(c, lines, scale, INK, w // 2, h // 2)
    return c.png()


def textures():
    """{file name: PNG bytes} of every file of wire.TEXTURE_FILES."""
    return {wire.TEXTURE_FILES["keep_out"]: keep_out_png(),
            wire.TEXTURE_FILES["sign"]: sign_png()}


# --------------------------------------------------------------------------------- main
def _write(path, data):
    tmp = "%s.tmp%d" % (path, os.getpid())
    try:
        with open(tmp, "wb") as f:
            f.write(data)
        os.replace(tmp, path)
    except BaseException:
        try:
            os.unlink(tmp)
        except OSError:
            pass
        raise


def main(argv=None):
    """Write (or --check) every file of wire.TEXTURE_FILES; returns the exit code."""
    p = argparse.ArgumentParser(prog="make_textures.py",
                                description="Write (or check) the scene textures of sim/isaac.")
    p.add_argument("--outdir", default=HERE, help="where the PNGs go (default: this directory)")
    p.add_argument("--check", action="store_true",
                   help="write nothing; exit 1 when a PNG is missing or differs")
    try:
        args = p.parse_args(argv)
    except SystemExit as e:             # --help (0) and usage errors (2)
        return e.code if isinstance(e.code, int) else 2
    outdir = os.path.abspath(args.outdir)
    wanted = textures()
    if args.check:
        bad = []
        for name, data in sorted(wanted.items()):
            path = os.path.join(outdir, name)
            try:
                with open(path, "rb") as f:
                    have = f.read()
            except OSError as e:
                bad.append("%s: %s" % (path, e.strerror or e))
                continue
            if have == data:
                continue
            try:
                same = png_content(have) == png_content(data)
            except ValueError as e:
                bad.append("%s: %s" % (path, e))
                continue
            if same:
                print("make_textures: %s: same image, different compression (another zlib build)"
                      % path, file=sys.stderr)
            else:
                bad.append("%s differs from what this script writes" % path)
        for line in bad:
            print("make_textures: %s" % line, file=sys.stderr)
        return 1 if bad else 0
    try:
        os.makedirs(outdir, exist_ok=True)
        for name, data in sorted(wanted.items()):
            path = os.path.join(outdir, name)
            if _same_image(path, data):
                print("make_textures: %s unchanged" % path, file=sys.stderr)
                continue
            _write(path, data)
            print("make_textures: wrote %s (%d bytes)" % (path, len(data)), file=sys.stderr)
    except OSError as e:
        print("make_textures: %s" % e, file=sys.stderr)
        return 1
    return 0


def _same_image(path, data):
    """True when the file at path holds the image of the PNG `data`: the same bytes, or the same
    decoded image with another zlib build's compression (a note says so; the file is kept, so a
    re-run on another machine leaves the committed PNGs alone). False for a missing file or one
    that is not a well-formed PNG. OSError when the file cannot be read otherwise."""
    try:
        with open(path, "rb") as f:
            have = f.read()
    except FileNotFoundError:
        return False
    if have == data:
        return True
    try:
        same = png_content(have) == png_content(data)
    except ValueError:
        return False
    if same:
        print("make_textures: %s: same image, different compression (another zlib build): kept"
              % path, file=sys.stderr)
    return same


if __name__ == "__main__":
    sys.exit(main())
