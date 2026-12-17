#!/usr/bin/env python3
"""Pure-Python unit tests for perspective-warp coordinate math.

No GIMP required: perspective-warp.py guards its gi/Gimp imports, so the
screen <-> image helpers are importable with plain python3.
"""

import importlib.util
import pathlib
import unittest

ROOT = pathlib.Path(__file__).resolve().parent.parent


def load_plugin():
    spec = importlib.util.spec_from_file_location(
        "perspective_warp", ROOT / "perspective-warp.py")
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class TestCoordMath(unittest.TestCase):
    def setUp(self):
        self.mod = load_plugin()

    def test_screen_to_image(self):
        # undo the letterbox offset first, then the zoom
        self.assertEqual(self.mod.screen_to_image(10.0, 20.0, 2.0, 5.0, 7.0),
                         ((10.0 - 5.0) / 2.0, (20.0 - 7.0) / 2.0))
        self.assertEqual(self.mod.screen_to_image(5.0, 7.0, 2.0, 5.0, 7.0),
                         (0.0, 0.0))

    def test_image_to_screen(self):
        self.assertEqual(self.mod.image_to_screen(2.5, 6.5, 2.0, 5.0, 7.0),
                         (5.0 + 2.5 * 2.0, 7.0 + 6.5 * 2.0))

    def test_roundtrip(self):
        for zoom in (0.3, 1.0, 4.7):
            for offx, offy in ((0.0, 0.0), (-13.5, 22.25), (100.0, -50.0)):
                for wx, wy in ((0.0, 0.0), (12.5, -7.25), (999.0, 33.0)):
                    sx, sy = self.mod.image_to_screen(wx, wy, zoom, offx, offy)
                    bx, by = self.mod.screen_to_image(sx, sy, zoom, offx, offy)
                    self.assertAlmostEqual(bx, wx)
                    self.assertAlmostEqual(by, wy)

    def test_grid_cell(self):
        # 4x4 mesh over a 100x100 image at zoom 1: each cell is 25 px
        col, row = self.mod.grid_cell(30.0, 70.0, 1.0, 0.0, 0.0, 4, 4, 100.0, 100.0)
        self.assertEqual((col, row), (1, 3))
        # offsets shift the mapping
        col, row = self.mod.grid_cell(30.0, 70.0, 1.0, 5.0, 20.0, 4, 4, 100.0, 100.0)
        self.assertEqual((col, row), (1, 2))

    def test_nearest_vertex(self):
        verts = [(0, 0, 0.0, 0.0), (1, 1, 50.0, 50.0), (2, 0, 100.0, 0.0)]
        # zoom 1, no offset: vertex (1,1) sits at screen (50,50)
        hit = self.mod.nearest_vertex(48.0, 52.0, verts, 1.0, 0.0, 0.0, 10.0)
        self.assertEqual(hit[0], 1)
        # outside hit radius -> None (d^2 = 200 > r^2 = 25)
        miss = self.mod.nearest_vertex(60.0, 60.0, verts, 1.0, 0.0, 0.0, 5.0)
        self.assertIsNone(miss)
        # zoom/offset honoured: vertex (1,1) sits at screen (10+50*2, 10+50*2)
        hit = self.mod.nearest_vertex(112.0, 108.0, verts, 2.0, 10.0, 10.0, 5.0)
        self.assertEqual(hit[0], 1)


BUILD_LIB = ROOT / "build" / "libperspective-core.so"


class TestNativeLoader(unittest.TestCase):
    def setUp(self):
        self.mod = load_plugin()

    def test_missing_lib(self):
        lib, err = self.mod.load_native_core(paths=["/nonexistent/libx.so"])
        self.assertIsNone(lib)
        self.assertIn("not found", err)

    def test_abi_mismatch_message(self):
        class Fake:
            @staticmethod
            def pw_core_abi():
                return 99

        msg = self.mod._check_abi(Fake(), 3)
        self.assertIsNotNone(msg)
        self.assertIn("ABI 99", msg)
        self.assertIn("need 3", msg)

    def test_abi_ok(self):
        class Fake:
            @staticmethod
            def pw_core_abi():
                return 3

        self.assertIsNone(self.mod._check_abi(Fake(), 3))

    def test_abi_missing_symbol(self):
        class Fake:
            pass

        msg = self.mod._check_abi(Fake(), 3)
        self.assertIsNotNone(msg)


@unittest.skipUnless(BUILD_LIB.exists(), "meson build lib not present")
class TestNativeSolve(unittest.TestCase):
    def setUp(self):
        self.mod = load_plugin()
        self.lib, err = self.mod.load_native_core(paths=[str(BUILD_LIB)])
        self.assertIsNone(err)
        self.assertIsNotNone(self.lib)

    def test_trapezoid_matches_homography(self):
        # 3x3 mesh over a 100x100 image (4x4 vertices at multiples of
        # 100/3); pin the four corners to a projective quad and check
        # every vertex lands on the exact homography image of its rest
        # position.
        cols, rows, w = 3, 3, 100.0
        rest = {(c, r): (c * w / cols, r * w / rows)
                for r in range(rows + 1) for c in range(cols + 1)}
        dst = {(0, 0): (5.0, 8.0), (3, 0): (92.0, 11.0),
               (0, 3): (12.0, 91.0), (3, 3): (90.0, 87.0)}

        mesh = self.mod.NativeMesh(self.lib, cols, rows, w, w)
        for key, (x, y) in dst.items():
            self.assertTrue(mesh.pin_at(key[0], key[1], x, y))
        self.assertTrue(mesh.seed_homography())
        self.assertTrue(mesh.solve())
        verts = mesh.verts()
        self.assertEqual(len(verts), (cols + 1) * (rows + 1))

        # Pure-python DLT from the four corner correspondences.
        rows_eq = []
        for (sx, sy), (dx, dy) in ((rest[(0, 0)], dst[(0, 0)]),
                                   (rest[(3, 0)], dst[(3, 0)]),
                                   (rest[(0, 3)], dst[(0, 3)]),
                                   (rest[(3, 3)], dst[(3, 3)])):
            rows_eq.append((sx, sy, 1, 0, 0, 0, -sx * dx, -sy * dx, dx))
            rows_eq.append((0, 0, 0, sx, sy, 1, -sx * dy, -sy * dy, dy))
        a = [list(row) for row in rows_eq]
        for k in range(8):  # gaussian elimination with partial pivoting
            p = max(range(k, 8), key=lambda i: abs(a[i][k]))
            a[k], a[p] = a[p], a[k]
            for i in range(k + 1, 8):
                f = a[i][k] / a[k][k]
                for j in range(k, 9):
                    a[i][j] -= f * a[k][j]
        h = [0.0] * 8
        for k in range(7, -1, -1):
            s = a[k][8] - sum(a[k][j] * h[j] for j in range(k + 1, 8))
            h[k] = s / a[k][k]

        for idx, (x, y) in enumerate(verts):
            c, r = idx % (cols + 1), idx // (cols + 1)
            rx, ry = rest[(c, r)]
            ww = h[6] * rx + h[7] * ry + 1.0
            ex = (h[0] * rx + h[1] * ry + h[2]) / ww
            ey = (h[3] * rx + h[4] * ry + h[5]) / ww
            self.assertLess(abs(x - ex), 1e-9, f"vertex ({c},{r}) x")
            self.assertLess(abs(y - ey), 1e-9, f"vertex ({c},{r}) y")
        mesh.free()

    def test_interior_pin_moves_neighbours(self):
        # Identity corners plus an interior pin: the pin's four immediate
        # neighbours must all be displaced towards it.
        mesh = self.mod.NativeMesh(self.lib, 4, 4, 100.0, 100.0)
        for (c, r), (x, y) in (((0, 0), (0.0, 0.0)), ((4, 0), (100.0, 0.0)),
                               ((0, 4), (0.0, 100.0)), ((4, 4), (100.0, 100.0))):
            mesh.pin_at(c, r, x, y)
        px, py = 2 * 25.0 + 30.0, 2 * 25.0 + 20.0
        mesh.pin_at(2, 2, px, py)
        self.assertTrue(mesh.seed_homography())
        self.assertTrue(mesh.solve())
        verts = mesh.verts()

        seed = lambda c, r: (c * 25.0, r * 25.0)
        for nc, nr in ((1, 2), (3, 2), (2, 1), (2, 3)):
            k = nr * 5 + nc
            vx, vy = verts[k]
            sx, sy = seed(nc, nr)
            dx, dy = vx - sx, vy - sy
            tx, ty = px - sx, py - sy
            self.assertGreater(dx * tx + dy * ty, 0.0,
                               f"neighbour ({nc},{nr}) moved away from pin")
        mesh.free()


@unittest.skipUnless(BUILD_LIB.exists(), "meson build lib not present")
class TestNativePreview(unittest.TestCase):
    def setUp(self):
        self.mod = load_plugin()
        self.lib, err = self.mod.load_native_core(paths=[str(BUILD_LIB)])
        self.assertIsNone(err)
        self.assertIsNotNone(self.lib)

    @staticmethod
    def _pack(value):
        t = max(0.0, min(1.0, value))
        return int(round(t * 255.0))  # round-half-even, matches lrintf

    def test_preview_matches_row_render(self):
        import ctypes

        mesh = self.mod.NativeMesh(self.lib, 2, 2, 100.0, 75.0)
        for (c, r), (x, y) in (((0, 0), (5.0, 8.0)), ((2, 0), (96.0, 4.0)),
                               ((0, 2), (11.0, 88.0)), ((2, 2), (90.0, 82.0))):
            self.assertTrue(mesh.pin_at(c, r, x, y))
        self.assertTrue(mesh.seed_homography())
        self.assertTrue(mesh.solve())

        W = H = 48
        # Source is float RGBA in [0,1] - render_preview's input contract.
        src_f = (ctypes.c_float * (W * H * 4))()
        for y in range(H):
            for x in range(W):
                i = (y * W + x) * 4
                src_f[i] = x / (W - 1.0)
                src_f[i + 1] = y / (H - 1.0)
                src_f[i + 2] = 230 / 255 if (x // 4 + y // 4) & 1 else 51 / 255
                src_f[i + 3] = 1.0 if (x * 3 + y * 5) & 7 < 4 else 153 / 255

        rc, got = mesh.render_preview(src_f, W, H, W, H)
        self.assertEqual(rc, 0)
        self.assertEqual(len(got), W * H * 4)

        # Reference: pw_warp_row over the same extent, packed with the same
        # premultiplied clamp + round-half-even convention (cairo ARGB32).
        n = ctypes.c_int(0)
        verts = self.lib.pw_mesh_verts(mesh._m, ctypes.byref(n))
        row = (ctypes.c_float * (W * 4))()
        self.lib.pw_warp_row.restype = ctypes.c_int
        self.lib.pw_warp_row.argtypes = [
            ctypes.POINTER(self.mod.PwVec2), ctypes.c_int, ctypes.c_int,
            ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double,
            ctypes.POINTER(ctypes.c_float), ctypes.c_int, ctypes.c_int,
            ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,
            ctypes.c_int, ctypes.c_int, ctypes.c_int, ctypes.c_int,
            ctypes.c_int, ctypes.c_int, ctypes.POINTER(ctypes.c_float)]
        pack = self._pack
        for y in range(H):
            rc = self.lib.pw_warp_row(verts, 2, 2, 100.0, 75.0, W, H,
                                      src_f, W, H, 4, 0, 0, W, H,
                                      y, W, H, 0, 0, row)
            self.assertEqual(rc, 0)
            for x in range(W):
                i = (y * W + x) * 4
                j = x * 4
                a = pack(row[j + 3])
                # cairo ARGB32 little-endian: byte0 B, byte1 G, byte2 R, byte3 A
                ref = (pack(row[j + 2] * a / 255.0),
                       pack(row[j + 1] * a / 255.0),
                       pack(row[j] * a / 255.0),
                       a)
                for c in range(4):
                    self.assertLessEqual(abs(got[i + c] - ref[c]), 1.5)

        mesh.free()

    def test_preview_cairo_byte_order(self):
        # Solid-colour source through the real core: every pixel must come
        # out as cairo ARGB32 little-endian bytes B, G, R, A (uint32
        # 0xAARRGGBB) with premultiplied alpha.
        import ctypes
        W = H = 4
        mesh = self.mod.NativeMesh(self.lib, 2, 2, float(W), float(H))
        mesh.seed_homography()
        mesh.solve()

        def render(rgba):
            src = (ctypes.c_float * (W * H * 4))()
            for i in range(W * H):
                for c in range(4):
                    src[4 * i + c] = rgba[c]
            rc, out = mesh.render_preview(src, W, H, W, H)
            self.assertEqual(rc, 0)
            return out

        # opaque red -> 0xFFFF0000 (bytes B,G,R,A = 00 00 FF FF)
        for p in range(W * H):
            out = render((1.0, 0.0, 0.0, 1.0))
            self.assertEqual(out[4 * p:4 * p + 4], b"\x00\x00\xff\xff")
        # half-alpha red -> premultiplied (128,0,0,128) -> 0x80800000
        for p in range(W * H):
            out = render((1.0, 0.0, 0.0, 0.5))
            self.assertEqual(out[4 * p:4 * p + 4], b"\x00\x00\x80\x80")
        # opaque green -> 0xFF00FF00 (bytes B,G,R,A = 00 FF 00 FF)
        for p in range(W * H):
            out = render((0.0, 1.0, 0.0, 1.0))
            self.assertEqual(out[4 * p:4 * p + 4], b"\x00\xff\x00\xff")


if __name__ == "__main__":
    unittest.main()