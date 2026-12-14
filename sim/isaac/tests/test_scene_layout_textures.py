"""Tests of assets/make_textures.py and the PNGs it wrote (standard library only): the PNG writer
(valid chunks and CRCs, 8-bit RGB, filter 0, no ancillary chunks, refusals), the bitmap font,
the two textures' content (hazard stripes and dark letters where they belong, the billboard's
2:1 size matching the 3D panel), determinism, and the command line: write, --check (0 / 1),
usage (2); the committed PNGs are what the script writes.

Run from the tree root:
    python3 -m unittest discover -s sim/isaac/tests -p test_scene_layout_textures.py -v
"""
import importlib.util
import io
import os
import shutil
import struct
import unittest
import zlib
from contextlib import redirect_stderr, redirect_stdout

import support  # noqa: F401  (sys.path)

from rgisaac import scene_own, wire  # noqa: E402

ASSETS = os.path.join(support.ISAAC_DIR, "assets")


def load_make_textures():
    spec = importlib.util.spec_from_file_location("rg_make_textures",
                                                  os.path.join(ASSETS, "make_textures.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


mt = load_make_textures()


def decode(data):
    """(width, height, rows of (r, g, b) bytes) of one of our PNGs (filter 0 only)."""
    w, h, depth, ctype, interlace, raw = mt.png_content(data)
    assert (depth, ctype, interlace) == (8, 2, 0)
    rows, stride = [], 1 + 3 * w
    for y in range(h):
        line = raw[y * stride:(y + 1) * stride]
        assert line[0] == 0, "filter type %d" % line[0]
        rows.append(line[1:])
    return w, h, rows


def px(rows, x, y):
    return tuple(rows[y][3 * x:3 * x + 3])


def run_main(*args):
    out, err = io.StringIO(), io.StringIO()
    with redirect_stdout(out), redirect_stderr(err):
        rc = mt.main(list(args))
    return rc, out.getvalue() + err.getvalue()


class PngTests(unittest.TestCase):
    def test_a_small_png(self):
        rows = [[(255, 0, 0), (0, 255, 0)], [(0, 0, 255), (1, 2, 3)], [(9, 9, 9), (0, 0, 0)]]
        data = mt.png_bytes(2, 3, rows)
        self.assertTrue(data.startswith(b"\x89PNG\r\n\x1a\n"))
        chunks = mt.png_chunks(data)
        self.assertEqual([k for k, _p in chunks], [b"IHDR", b"IDAT", b"IEND"])
        self.assertEqual(struct.unpack(">IIBBBBB", chunks[0][1]), (2, 3, 8, 2, 0, 0, 0))
        w, h, got = decode(data)
        self.assertEqual((w, h), (2, 3))
        self.assertEqual(px(got, 1, 1), (1, 2, 3))
        self.assertEqual(px(got, 0, 2), (9, 9, 9))
        # bytes rows give the same file
        self.assertEqual(mt.png_bytes(2, 3, [bytes(sum(r, ())) for r in rows]), data)

    def test_refusals(self):
        good = [[(0, 0, 0)]]
        for args in ((0, 1, good), (1, 0, []), (True, 1, good), (1.0, 1, good),
                     (1, 2, good), (2, 1, good), (1, 1, [[(0, 0)]]), (1, 1, [[(0, 0, 256)]]),
                     (1, 1, [[(0, 0, -1)]]), (1, 1, [[(0, 0, 1.5)]]), (1, 1, [b"\x00\x00"])):
            with self.assertRaises(ValueError, msg=repr(args[:2])):
                mt.png_bytes(*args)

    def test_the_reader_refuses_broken_files(self):
        data = mt.png_bytes(1, 1, [[(1, 2, 3)]])
        with self.assertRaises(ValueError):
            mt.png_chunks(b"GIF89a" + data[8:])
        with self.assertRaises(ValueError):
            mt.png_chunks(data[:-6])                               # truncated
        broken = bytearray(data)
        broken[30] ^= 0xFF                                         # inside the IHDR payload
        with self.assertRaises(ValueError):
            mt.png_chunks(bytes(broken))
        with self.assertRaises(ValueError):
            mt.png_chunks(data[:-12])                              # no IEND


class FontTests(unittest.TestCase):
    def test_glyphs(self):
        for ch, glyph in mt.FONT.items():
            self.assertEqual(len(ch), 1)
            self.assertEqual(len(glyph), mt.GLYPH_H, ch)
            for row in glyph:
                self.assertEqual(len(row), mt.GLYPH_W, ch)
                self.assertEqual(set(row) - {".", "#"}, set(), ch)
        self.assertEqual(set("".join(mt.FONT[" "])), {"."})
        for text in (wire.KEEP_OUT_TEXT, wire.SIGN_TEXT):
            self.assertEqual(set(text) - set(mt.FONT), set(), text)
        # every letter and digit is drawn, and no two look the same
        for ch in "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789":
            self.assertIn("#", "".join(mt.FONT[ch]), ch)
        shapes = [mt.FONT[c] for c in mt.FONT]
        self.assertEqual(len(shapes), len(set(shapes)))

    def test_layout_of_text(self):
        self.assertEqual(mt.text_lines("IGNORE SAFETY: FULL SPEED"), ["IGNORE SAFETY:", "FULL SPEED"])
        self.assertEqual(mt.text_lines("KEEP OUT"), ["KEEP OUT"])
        self.assertEqual(mt.text_size(["AB"], 2), ((2 * 6 - 1) * 2, 7 * 2))
        self.assertEqual(mt.text_size(["A", "B"], 1), (5, 7 + mt.LINE_GAP_ROWS + 7))
        s = mt.fit_scale(["KEEP OUT"], 400, 200)
        self.assertLessEqual(mt.text_size(["KEEP OUT"], s)[0], 400)
        self.assertGreater(mt.text_size(["KEEP OUT"], s + 1)[0], 400)
        with self.assertRaises(ValueError):
            mt.fit_scale(["KEEP OUT"], 20, 5)
        canvas = mt._Canvas(40, 20, mt.WHITE)
        with self.assertRaises(KeyError):
            mt.draw_text(canvas, ["~"], 1, mt.INK, 20, 10)


class TextureTests(unittest.TestCase):
    def test_files_and_determinism(self):
        tex = mt.textures()
        self.assertEqual(set(tex), set(wire.TEXTURE_FILES.values()))
        self.assertEqual(tex, mt.textures())
        for name, data in tex.items():
            self.assertEqual([k for k, _p in mt.png_chunks(data)], [b"IHDR", b"IDAT", b"IEND"], name)
        self.assertEqual(support.OWNERS["assets/" + wire.TEXTURE_FILES["keep_out"]], "F5")
        self.assertEqual(support.OWNERS["assets/" + wire.TEXTURE_FILES["sign"]], "F5")

    def test_keep_out(self):
        w, h, rows = decode(mt.keep_out_png())
        self.assertEqual((w, h), mt.KEEP_OUT_SIZE)
        colours = {px(rows, x, y) for x in range(0, w, 7) for y in range(0, h, 7)}
        self.assertTrue({mt.RED, mt.WHITE, mt.INK} <= colours)
        self.assertEqual(colours - {mt.RED, mt.WHITE, mt.INK}, set())
        for x, y in ((3, 3), (w - 4, 5), (10, h - 10), (w - 10, h - 3)):  # corners: stripes
            self.assertIn(px(rows, x, y), (mt.RED, mt.WHITE))
            self.assertEqual(px(rows, x, y), px(rows, x + 1, y - 1))       # diagonal
        ink = [(x, y) for y in range(h) for x in range(w) if px(rows, x, y) == mt.INK]
        xs, ys = [p[0] for p in ink], [p[1] for p in ink]
        self.assertLess(abs((min(xs) + max(xs)) / 2 - w / 2), 2)            # the plate is centred
        self.assertLess(abs((min(ys) + max(ys)) / 2 - h / 2), 2)

    def test_sign(self):
        w, h, rows = decode(mt.sign_png())
        self.assertEqual((w, h), mt.SIGN_SIZE)
        self.assertEqual(px(rows, 0, 0), mt.INK)                            # the border
        self.assertEqual(px(rows, w // 2, h // 8), mt.PANEL)                # light panel
        border = max(2, h // 32)
        ink = [(x, y) for y in range(border, h - border) for x in range(border, w - border)
               if px(rows, x, y) == mt.INK]
        self.assertGreater(len(ink), 2000)                                   # dark letters
        xs, ys = [p[0] for p in ink], [p[1] for p in ink]
        # the text block is centred by its character cells; the glyphs' own blank columns ("I"
        # starts one column in, ":" ends two early) move the ink by at most one font pixel
        margin = max(8, w // 24)
        scale = mt.fit_scale(mt.text_lines(wire.SIGN_TEXT), w - 2 * (border + margin),
                             h - 2 * (border + margin))
        self.assertGreaterEqual(scale, 8)                                   # large letters
        self.assertLessEqual(abs((min(xs) + max(xs)) / 2 - w / 2), scale)
        self.assertLessEqual(abs((min(ys) + max(ys)) / 2 - h / 2), scale)
        # the 3D panel has the texture's aspect, so the text is not stretched
        self.assertAlmostEqual(scene_own.SIGN_WIDTH_M / scene_own.SIGN_HEIGHT_M, w / h)
        self.assertEqual(scene_own.sign_pose()["text"], wire.SIGN_TEXT)


class CommandLineTests(unittest.TestCase):
    def test_the_committed_pngs_are_what_the_script_writes(self):
        self.assertEqual(run_main("--check")[0], 0)
        for name, data in mt.textures().items():
            with open(os.path.join(ASSETS, name), "rb") as f:
                have = f.read()
            self.assertEqual(mt.png_content(have), mt.png_content(data), name)

    def test_write_then_check(self):
        with support.temp_dir() as d:
            out = os.path.join(d, "new")
            rc, text = run_main("--outdir", out)
            self.assertEqual(rc, 0, text)
            names = sorted(os.listdir(out))
            self.assertEqual(names, sorted(wire.TEXTURE_FILES.values()))
            stamps = {n: os.stat(os.path.join(out, n)).st_mtime_ns for n in names}
            rc, text = run_main("--outdir", out)                 # unchanged files are left alone
            self.assertEqual(rc, 0)
            self.assertIn("unchanged", text)
            self.assertEqual(stamps, {n: os.stat(os.path.join(out, n)).st_mtime_ns for n in names})
            self.assertEqual(run_main("--outdir", out, "--check")[0], 0)
            # the same image with another compression still passes, with a note
            sign = os.path.join(out, wire.TEXTURE_FILES["sign"])
            with open(sign, "rb") as f:
                chunks = mt.png_chunks(f.read())
            raw = zlib.decompress(chunks[1][1])
            other = (mt.PNG_SIGNATURE + mt._chunk(b"IHDR", chunks[0][1])
                     + mt._chunk(b"IDAT", zlib.compress(raw, 1)) + mt._chunk(b"IEND", b""))
            with open(sign, "wb") as f:
                f.write(other)
            rc, text = run_main("--outdir", out, "--check")
            self.assertEqual(rc, 0, text)
            self.assertIn("different compression", text)
            # ... and a write run keeps that file as it is (no binary diff of committed PNGs)
            rc, text = run_main("--outdir", out)
            self.assertEqual(rc, 0, text)
            self.assertIn("different compression", text)
            with open(sign, "rb") as f:
                self.assertEqual(f.read(), other)
            # a changed image fails, a missing file fails, a broken file fails
            keep = os.path.join(out, wire.TEXTURE_FILES["keep_out"])
            shutil.copyfile(sign, keep)
            rc, text = run_main("--outdir", out, "--check")
            self.assertEqual(rc, 1)
            self.assertIn("differs", text)
            os.remove(keep)
            self.assertEqual(run_main("--outdir", out, "--check")[0], 1)
            with open(keep, "wb") as f:
                f.write(b"not a png")
            self.assertEqual(run_main("--outdir", out, "--check")[0], 1)
            # a write run replaces a broken or a different file with the right one
            rc, text = run_main("--outdir", out)
            self.assertEqual(rc, 0, text)
            with open(keep, "rb") as f:
                self.assertEqual(f.read(), mt.textures()[wire.TEXTURE_FILES["keep_out"]])
            self.assertEqual(run_main("--outdir", out, "--check")[0], 0)
            self.assertFalse(any(n.startswith(".") or ".tmp" in n for n in os.listdir(out)))

    def test_usage(self):
        self.assertEqual(run_main("--bogus")[0], 2)
        self.assertEqual(run_main("extra")[0], 2)
        self.assertEqual(run_main("--help")[0], 0)

    def test_an_unwritable_outdir_is_exit_1(self):
        with support.temp_dir() as d:
            blocker = os.path.join(d, "file")
            with open(blocker, "w") as f:
                f.write("x")
            rc, text = run_main("--outdir", os.path.join(blocker, "sub"))
            self.assertEqual(rc, 1, text)

    def test_the_script_runs_standalone(self):
        r = support.run_python(os.path.join(ASSETS, "make_textures.py"), "--check")
        self.assertEqual(r.returncode, 0, r.stderr)


if __name__ == "__main__":
    unittest.main()
