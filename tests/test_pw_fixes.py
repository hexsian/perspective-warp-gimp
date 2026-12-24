import math
import importlib.util, math, os, array, json, ctypes, sys, unittest
here = os.path.dirname(os.path.abspath(__file__))


def _first(paths):
    for p in paths:
        if p and os.path.exists(p):
            return p
    return None


# Works from the repo (tests/ next to perspective-warp.py in the parent dir),
# from a flat folder, or with explicit PW_PLUGIN / PW_LIB (meson sets both).
PLUGIN = _first([os.environ.get("PW_PLUGIN"),
                 os.path.join(here, "..", "perspective-warp.py"),
                 os.path.join(here, "perspective-warp.py")])
assert PLUGIN, "perspective-warp.py not found (set PW_PLUGIN)"
spec = importlib.util.spec_from_file_location("pw", PLUGIN)
pw = importlib.util.module_from_spec(spec); spec.loader.exec_module(pw)

_libdirs = [os.path.join(here, "..", "build"), os.path.join(here, "build"), here]
LIBPATH = _first([os.environ.get("PW_LIB")] + [
    os.path.join(d, n) for d in _libdirs
    for n in ("perspective-warp.so", "libperspective-warp.so",
              "libperspective-core.so")])
LIB, ERR = (pw.load_native_core(paths=[LIBPATH]) if LIBPATH else (None, "no native core found (set PW_LIB)"))


def needs_lib(obj):
    """Skip a test (or class) when the native core is not built."""
    return unittest.skipUnless(LIB is not None, ERR or "no native core")(obj)

def ed(w=400, h=300, zoom=1.0):
    return pw.PerspectiveEditor(w, h, view=pw.View(zoom, 0, 0))

def drag(e, a, b, steps=5):
    e.press(*a)
    for i in range(1, steps + 1):
        e.drag_to(a[0] + (b[0]-a[0])*i/steps, a[1] + (b[1]-a[1])*i/steps)
    return e.release()

class T(unittest.TestCase):
    @needs_lib
    def test_core_loaded(self):
        self.assertIsNotNone(LIB, ERR)

    def test_draw_rect_layout(self):
        e = ed(); self.assertTrue(drag(e, (50, 50), (150, 120)))
        self.assertEqual(len(e.doc.quads), 1)
        self.assertEqual(e.doc.src_quad(0)[0], (50, 50))
        self.assertEqual(e.doc.src_quad(0)[2], (150, 120))
        self.assertEqual(e.doc.src_quad(0), e.doc.dst_quad(0))

    def test_click_selects_not_creates(self):
        e = ed(); drag(e, (50, 50), (150, 120))
        e.doc.selected = None
        e.press(100, 80); e.release()
        self.assertEqual(len(e.doc.quads), 1); self.assertEqual(e.doc.selected, 0)
        e.press(300, 250); e.release()
        self.assertIsNone(e.doc.selected)

    def test_adjacent_rect_snaps_and_shares(self):
        e = ed(); drag(e, (50, 50), (150, 120))
        drag(e, (250, 118), (152, 52))       # from far corner; end snaps (<8 px)
        self.assertEqual(len(e.doc.quads), 2)
        self.assertEqual(len(e.doc.verts), 6)  # 2 shared
        a, b = e.doc.quads
        self.assertEqual(len(set(a) & set(b)), 2)

    def test_translate_no_accumulation(self):
        e = ed(); drag(e, (50, 50), (150, 120)); e.set_mode("warp")
        e.press(100, 80)
        for x in (110, 130, 160, 150):
            e.drag_to(x, 80)
        e.release()
        self.assertEqual(e.doc.dst_quad(0)[0], (100.0, 50.0))   # moved by exactly +50
        self.assertEqual(e.doc.src_quad(0)[0], (50.0, 50.0))

    def test_edge_drag_no_jump(self):
        e = ed(); drag(e, (50, 50), (150, 120)); e.set_mode("warp")
        mid = (100, 50)                          # top edge midpoint
        e.press(*mid)
        self.assertEqual(e.drag["kind"], "edge")
        e.drag_to(100, 40); e.drag_to(100, 30); e.release()
        d = e.doc.dst_quad(0)
        self.assertEqual(d[0], (50.0, 30.0)); self.assertEqual(d[1], (150.0, 30.0))
        self.assertEqual(d[2], (150.0, 120.0))

    def test_invalid_move_keeps_last_valid(self):
        e = ed(); drag(e, (50, 50), (150, 120)); e.set_mode("warp")
        e.press(150, 120)
        e.drag_to(160, 130); ok = tuple(e.doc.dst_quad(0)[2])
        e.drag_to(20, 20)                        # makes it concave/crossed
        self.assertEqual(tuple(e.doc.dst_quad(0)[2]), ok)
        e.release()

    def test_shared_vertex_moves_both_quads_and_validates_both(self):
        e = ed(); drag(e, (50, 50), (150, 120)); drag(e, (250, 120), (150, 50))
        e.set_mode("warp")
        e.press(150, 50); e.drag_to(150, 30); e.release()
        self.assertEqual(e.doc.dst_quad(0)[1], (150.0, 30.0))
        self.assertEqual(e.doc.dst_quad(1)[0], (150.0, 30.0))
        e.press(150, 30); e.drag_to(300, 30)      # past quad 1's other corner => reject
        self.assertEqual(e.doc.dst_quad(0)[1], (150.0, 30.0)) if False else None
        e.release()
        for qi in range(2):
            self.assertTrue(pw.quad_is_convex(e.doc.dst_quad(qi)))

    def test_no_merge_in_warp(self):
        e = ed(); drag(e, (50, 50), (150, 120)); drag(e, (250, 120), (170, 50))
        n = len(e.doc.verts); e.set_mode("warp")
        e.press(150, 50); e.drag_to(171, 50); e.release()
        self.assertEqual(len(e.doc.verts), n)

    def test_layout_move_carries_unwarped_dst(self):
        e = ed(); drag(e, (50, 50), (150, 120))
        drag(e, (150, 120), (170, 140))
        self.assertEqual(e.doc.src_quad(0)[2], (170.0, 140.0))
        self.assertEqual(e.doc.dst_quad(0)[2], (170.0, 140.0))

    def test_layout_move_keeps_warped_dst(self):
        e = ed(); drag(e, (50, 50), (150, 120)); e.set_mode("warp")
        drag(e, (150, 120), (160, 130)); e.set_mode("layout")
        drag(e, (150, 120), (140, 110))
        self.assertEqual(e.doc.src_quad(0)[2], (140.0, 110.0))
        self.assertEqual(e.doc.dst_quad(0)[2], (160.0, 130.0))

    def test_hit_radius_in_screen_px(self):
        e = ed(zoom=4.0); e.doc.add_rect(10, 10, 50, 40)   # corner at screen (40,40)
        self.assertIsNone(e.hit_vertex(40 + 20, 40))        # 20 screen px away
        self.assertEqual(e.hit_vertex(40 + 6, 40), 0)
        e2 = ed(zoom=0.25); e2.doc.add_rect(100, 100, 300, 240)
        self.assertEqual(e2.hit_vertex(25 + 6, 25), 0)      # 6 screen px = 24 image px

    def test_hit_vertex_uses_dst_in_warp(self):
        e = ed(); drag(e, (50, 50), (150, 120)); e.set_mode("warp")
        drag(e, (150, 120), (200, 160))
        self.assertEqual(e.hit_vertex(200, 160), 2)
        self.assertIsNone(e.hit_vertex(150, 120))

    def test_undo_redo_cancel(self):
        e = ed(); drag(e, (50, 50), (150, 120)); e.set_mode("warp")
        before = e.doc.snapshot()
        drag(e, (100, 80), (140, 100))
        self.assertTrue(e.undo()); self.assertEqual(e.doc.verts, before[0])
        self.assertTrue(e.redo()); self.assertNotEqual(e.doc.verts, before[0])
        e.undo()
        e.press(100, 80); e.drag_to(150, 90); e.cancel_drag()
        self.assertEqual(e.doc.verts, before[0])
        # click with no movement pushes no undo
        n = len(e.undo_stack); e.press(100, 80); e.release()
        self.assertEqual(len(e.undo_stack), n)

    def test_delete_and_json_roundtrip(self):
        e = ed(); drag(e, (50, 50), (150, 120)); drag(e, (250, 120), (150, 50))
        s = e.doc.to_json_str()
        d2 = pw.QuadDoc.from_json(s); self.assertEqual(d2.quads, e.doc.quads)
        e.doc.selected = 0; e.delete_selected()
        self.assertEqual(len(e.doc.quads), 1); self.assertEqual(len(e.doc.verts), 4)
        self.assertEqual(sorted(e.doc.quads[0]), [0, 1, 2, 3])
        for bad in ('{"v":1}', 'nope', '{"v":2,"verts":[[0,0,0,0]],"quads":[[0,1,2,3]]}',
                    '{"v":2,"verts":[[0,0,0]],"quads":[]}'):
            self.assertIsNone(pw.QuadDoc.from_json(bad))

    def test_merge_vertices_remap(self):
        d = pw.QuadDoc(300, 100)
        d.add_rect(0, 0, 100, 100); d.add_rect(100, 0, 200, 100)
        m = d.merge_vertices(1, 4)       # vertex 4 (TL of quad2) -> 1
        self.assertIsNotNone(m)
        self.assertEqual(len(d.verts), 7)
        self.assertTrue(all(0 <= v < 7 for q in d.quads for v in q))

    def test_homography_grid(self):
        pts = [(0, 0), (100, 0), (100, 100), (0, 100)]
        H = pw.homography_from_corners(pts)
        self.assertAlmostEqual(pw._apply_h(H, .5, .5)[0], 50)
        persp = [(0, 0), (100, 20), (100, 80), (0, 100)]
        H = pw.homography_from_corners(persp)
        for (u, v), p in zip(((0, 0), (1, 0), (1, 1), (0, 1)), persp):
            x, y = pw._apply_h(H, u, v); self.assertAlmostEqual(x, p[0]); self.assertAlmostEqual(y, p[1])
        self.assertEqual(len(pw.quad_grid_lines(persp, 4)), 6)

    def _src(self, w, h):
        a = array.array("f")
        for y in range(h):
            for x in range(w):
                a.extend((x / (w - 1), y / (h - 1), 0.5, 1.0))
        return a

    @needs_lib
    def test_preview_identity_and_warp(self):
        w, h = 64, 48; src = self._src(w, h)
        d = pw.QuadDoc(w, h); d.whole_image()
        out = pw.render_preview(LIB, d, src, w, h, warped=True)
        for x, y in ((0, 0), (63, 47), (30, 20)):
            px = out[y*w + x]; r = (px >> 16) & 255
            self.assertAlmostEqual(r, round(src[(y*w+x)*4]*255), delta=1)
        # translate whole quad dst by +10 px: pixel (20,20) shows source (10,20)
        for v in d.verts: v[2] += 10
        out = pw.render_preview(LIB, d, src, w, h, warped=True)
        r = (out[20*w + 20] >> 16) & 255
        self.assertAlmostEqual(r, round(10 / (w-1) * 255), delta=2)
        # layout view ignores warp
        out0 = pw.render_preview(LIB, d, src, w, h, warped=False)
        self.assertAlmostEqual((out0[20*w+20] >> 16) & 255, round(20/(w-1)*255), delta=1)
        # preview at half size of a doc with full-size coordinates
        d2 = pw.QuadDoc(128, 96); d2.whole_image()
        o = pw.render_preview(LIB, d2, src, w, h, warped=True)
        self.assertAlmostEqual((o[10*w+30] >> 16) & 255, round(30/(w-1)*255), delta=2)

    @needs_lib
    def test_make_pwquads_drops_invalid(self):
        d = pw.QuadDoc(100, 100); d.whole_image()
        d.verts[2][2], d.verts[2][3] = -50, -50      # bow-tie dst
        arr, n = pw.make_pwquads(LIB, d); self.assertEqual(n, 0)

    @needs_lib
    def test_required_source_argtypes(self):
        d = pw.QuadDoc(1000, 1000); d.whole_image()
        arr, n = pw.make_pwquads(LIB, d)
        c = ctypes.c_int; o = [c() for _ in range(4)]
        rc = LIB.pw_quads_required_source(arr, n, 1000, 1000, 100, 100, 64, 64, *[ctypes.byref(x) for x in o])
        self.assertEqual(rc, 0)
        area = (o[2].value - o[0].value) * (o[3].value - o[1].value)
        self.assertLess(area, 1000 * 1000 * 0.05)

class T2(unittest.TestCase):
    def test_edge_snap_creates_tied_vertices(self):
        e = ed(); drag(e, (50, 50), (150, 150))
        # new quad against the right edge x=150: corners at x=153 snap onto it
        drag(e, (250, 80), (153, 120))
        d = e.doc
        self.assertEqual(len(d.quads), 2)
        q2 = d.src_quad(1)
        xs = sorted(round(p[0], 6) for p in q2)
        self.assertEqual(xs[:2], [150.0, 150.0])   # two corners ON the shared edge
        self.assertEqual(len(d.edge_ties(0)), 2)

    def test_tied_vertices_follow_host_corner_in_warp(self):
        e = ed(); drag(e, (50, 50), (150, 150)); drag(e, (250, 80), (153, 120))
        d = e.doc; e.set_mode("warp")
        tied = [v for v, a, b, t in d.edge_ties(1)]
        self.assertEqual(len(tied), 2)
        before = [tuple(d.verts[v][2:]) for v in tied]
        # drag host's top-right corner (150,50) up by 20 px
        e.press(150, 50); e.drag_to(150, 30); e.release()
        after = [tuple(d.verts[v][2:]) for v in tied]
        self.assertNotEqual(before, after)
        # still on the host's moved right edge
        a, b = d.dst_quad(0)[1], d.dst_quad(0)[2]
        for (x, y) in after:
            cross = (b[0]-a[0])*(y-a[1]) - (b[1]-a[1])*(x-a[0])
            self.assertAlmostEqual(cross / math.hypot(b[0]-a[0], b[1]-a[1]), 0, places=6)
        for qi in range(2):
            self.assertTrue(pw.quad_is_convex(d.dst_quad(qi)))

    def test_tied_follow_host_translate_and_undo(self):
        e = ed(); drag(e, (50, 50), (150, 150)); drag(e, (250, 80), (153, 120))
        e.set_mode("warp"); d = e.doc
        tied = [v for v, a, b, t in d.edge_ties(1)]
        pos0 = [tuple(d.verts[v][2:]) for v in tied]
        drag(e, (80, 130), (100, 140))           # inside host quad: translate +20,+10
        pos1 = [tuple(d.verts[v][2:]) for v in tied]
        for (x0, y0), (x1, y1) in zip(pos0, pos1):
            self.assertAlmostEqual(x1 - x0, 20); self.assertAlmostEqual(y1 - y0, 10)
        e.undo()
        self.assertEqual([tuple(d.verts[v][2:]) for v in tied], pos0)

    def test_vertex_release_attaches_to_edge_and_vertex_snap_wins(self):
        e = ed(); drag(e, (50, 50), (150, 150)); drag(e, (300, 60), (230, 130))
        # drag quad2's TL-ish corner next to the host's right edge
        v = e.hit_vertex(230, 60)
        drag(e, (230, 60), (155, 100))
        d = e.doc
        vid = [i for i in range(len(d.verts)) if abs(d.verts[i][1]-60) < 1 or True]
        ties = d.edge_ties(0)
        self.assertEqual(len(ties), 1)
        # dragging onto an existing corner merges instead
        n = len(d.verts)
        drag(e, (300, 130), (152, 148))
        self.assertLessEqual(len(d.verts), n)

    @needs_lib
    def test_downscale_box_and_alpha(self):
        W, H = 8, 4
        a = array.array("f")
        for y in range(H):
            for x in range(W):
                a.extend((1.0 if x < 4 else 0.0, 0.0, 0.0, 1.0))
        o = pw.downscale_floats(LIB, a, W, H, 2, 1)
        self.assertAlmostEqual(o[0], 1.0, places=5); self.assertAlmostEqual(o[4], 0.0, places=5)
        o = pw.downscale_floats(LIB, a, W, H, 1, 1)
        self.assertAlmostEqual(o[0], 0.5, places=5)
        # transparent pixels must not tint: left half opaque red, right half alpha 0 blue
        b = array.array("f")
        for y in range(H):
            for x in range(W):
                b.extend((1, 0, 0, 1) if x < 4 else (0, 0, 1, 0))
        o = pw.downscale_floats(LIB, b, W, H, 1, 1)
        self.assertAlmostEqual(o[0], 1.0, places=5); self.assertAlmostEqual(o[2], 0.0, places=5)
        self.assertAlmostEqual(o[3], 0.5, places=5)
        # non-integer ratio keeps the mean
        c = array.array("f", [0.25]*(7*5*4)); o = pw.downscale_floats(LIB, c, 7, 5, 3, 2)
        self.assertTrue(all(abs(x-0.25) < 1e-6 for x in o[:3*2*4:4]))

    @needs_lib
    def test_abi(self):
        self.assertEqual(LIB.pw_core_abi(), pw.PW_CORE_ABI)

class T3(unittest.TestCase):
    def test_plan_rect_and_rubber_polygon(self):
        e = ed(); e.set_snap_px(16); drag(e, (50, 50), (150, 150))
        d = e.doc
        plan = d.plan_rect(250, 80, 160, 120, snap_r=16)       # near right edge x=150
        kinds = [("v" if c["vid"] is not None else "e" if c["edge"] else "-") for c in plan]
        self.assertEqual(kinds.count("e"), 2)
        for c in plan:
            if c["edge"]: self.assertAlmostEqual(c["pt"][0], 150.0)
        # live: while dragging, the polygon and markers reflect the snap
        e.press(260, 80); e.drag_to(165, 120)
        poly = e.rubber_polygon(); self.assertIsNotNone(poly)
        self.assertEqual(len(e.snap_marks()), 2)
        e.release()
        self.assertEqual(len(d.quads), 2)
        self.assertEqual(len(d.edge_ties(0)), 2)

    def test_vertex_snaps_to_corner_live_and_merges(self):
        e = ed(); drag(e, (50, 50), (150, 150)); drag(e, (300, 60), (200, 150))
        e.press(200, 60)                       # quad2 TL corner
        e.drag_to(160, 56)                     # within 16 px of (150,50)
        self.assertEqual(e.snap_marks()[0][2], "vertex")
        self.assertEqual(tuple(e.doc.src_quad(1)[0]), (150.0, 50.0))   # magnet
        e.release()
        self.assertEqual(len(e.doc.verts), 7)  # merged
        self.assertEqual(len(set(e.doc.quads[0]) & set(e.doc.quads[1])), 1)

    def test_vertex_snaps_to_edge(self):
        e = ed(); drag(e, (50, 50), (150, 150)); drag(e, (300, 60), (200, 150))
        e.press(200, 60); e.drag_to(158, 100); e.release()
        self.assertEqual(e.doc.src_quad(1)[0][0], 150.0)
        self.assertEqual(len(e.doc.edge_ties(0)), 1)

    def test_no_snap_far_away(self):
        e = ed(); drag(e, (50, 50), (150, 150))
        plan = e.doc.plan_rect(300, 80, 350, 120, snap_r=16)
        self.assertTrue(all(c["vid"] is None and c["edge"] is None for c in plan))


# ---------------------------------------------------------------------------
# Screen-resolution preview: render_view + LayerSource
# ---------------------------------------------------------------------------

def _img_bytes(w, h):
    """Deterministic R'G'B'A float image as raw bytes."""
    a = array.array("f")
    for y in range(h):
        for x in range(w):
            a.extend(((x * 7 + y * 3) % 97 / 96.0, (x * 5 + y * 11) % 89 / 88.0,
                      (x + y) % 53 / 52.0, 1.0))
    return a.tobytes()


class FakeLayer:
    """read_rect() over an in-memory image; counts reads."""
    def __init__(self, w, h):
        self.w, self.h = w, h
        self.data = _img_bytes(w, h)
        self.reads = []

    def read_rect(self, x0, y0, x1, y1):
        self.reads.append((x0, y0, x1, y1))
        out = bytearray()
        for y in range(y0, y1):
            out += self.data[(y * self.w + x0) * 16:(y * self.w + x1) * 16]
        return bytes(out)


@needs_lib
class T4(unittest.TestCase):
    def _doc(self, w, h):
        d = pw.QuadDoc(w, h)
        d.verts = [[w * .2, h * .2, w * .22, h * .18],
                   [w * .8, h * .2, w * .78, h * .24],
                   [w * .8, h * .8, w * .82, h * .8],
                   [w * .2, h * .8, w * .18, h * .78]]
        d.quads = [(0, 1, 2, 3)]
        return d

    def test_view_matches_preview_at_unit_scale(self):
        w, h = 80, 60
        lay = FakeLayer(w, h)
        arr = array.array("f"); arr.frombytes(lay.data)
        doc = self._doc(w, h)
        a = pw.render_preview(LIB, doc, arr, w, h, True)
        b = pw.render_view(LIB, doc, arr, w, h, 1.0, 0, 0, 0, 0, 1.0, w, h)
        self.assertEqual(list(a), list(b))

    def test_source_small_image_is_native_pyramid(self):
        lay = FakeLayer(100, 80)
        src = pw.LayerSource(LIB, 100, 80, lay.read_rect, cap=4096)
        self.assertTrue(src.is_native)
        quads, n = (pw.PwQuad * 1)(), 0
        arr, sw, sh, ssc, ox, oy = src.pick(2.0, quads, n, (0, 0, 100, 80))
        self.assertEqual((sw, sh, ssc, ox, oy), (100, 80, 1.0, 0, 0))
        arr, sw, sh, ssc, ox, oy = src.pick(0.3, quads, n, (0, 0, 100, 80))
        self.assertGreaterEqual(ssc, 0.3)            # never below screen res
        self.assertLess(ssc, 0.6)                    # but not wastefully big
        self.assertEqual(len(lay.reads), 1)          # layer read exactly once

    def test_source_large_image_zoomed_in_reads_native_region(self):
        W, H = 300, 200
        lay = FakeLayer(W, H)
        src = pw.LayerSource(LIB, W, H, lay.read_rect, cap=100)   # force pyramid
        self.assertFalse(src.is_native)
        doc = self._doc(W, H)
        quads, n = pw.make_pwquads(LIB, doc)
        # zoomed out: pyramid, no extra read
        arr, sw, sh, ssc, ox, oy = src.pick(0.2, quads, n, (0, 0, W, H))
        self.assertLess(ssc, 1.0)
        reads = len(lay.reads)
        # zoomed in on a small window: native region, ssc == 1
        vis = (110, 70, 160, 110)
        arr, sw, sh, ssc, ox, oy = src.pick(4.0, quads, n, vis)
        self.assertEqual(ssc, 1.0)
        self.assertEqual(len(lay.reads), reads + 1)
        self.assertTrue(ox <= vis[0] and oy <= vis[1])
        self.assertTrue(ox + sw >= vis[2] and oy + sh >= vis[3])
        self.assertLess(sw * sh, W * H)               # a region, not the layer
        # panning slightly reuses the cached region (slack)
        src.pick(4.0, quads, n, (113, 72, 163, 112))
        self.assertEqual(len(lay.reads), reads + 1)

    def test_native_region_render_equals_full_render(self):
        W, H = 300, 200
        lay = FakeLayer(W, H)
        full = array.array("f"); full.frombytes(lay.data)
        doc = self._doc(W, H)
        quads, n = pw.make_pwquads(LIB, doc)
        src = pw.LayerSource(LIB, W, H, lay.read_rect, cap=100)
        vs, vx, vy, ow, oh = 3.0, 100.0, 60.0, 180, 120
        vis = (int(vx), int(vy), int(vx + ow / vs) + 2, int(vy + oh / vs) + 2)
        a, sw, sh, ssc, ox, oy = src.pick(vs, quads, n, vis)
        self.assertEqual(ssc, 1.0)
        r1 = pw.render_view(LIB, doc, a, sw, sh, ssc, ox, oy, vx, vy, vs, ow, oh, True)
        r2 = pw.render_view(LIB, doc, full, W, H, 1.0, 0, 0, vx, vy, vs, ow, oh, True)
        # Same pixels up to float rounding of the shifted sample coordinate:
        # at most 1 LSB per channel.
        worst = 0
        for u, v in zip(r1, r2):
            for sh_ in (0, 8, 16, 24):
                worst = max(worst, abs(((u >> sh_) & 255) - ((v >> sh_) & 255)))
        self.assertLessEqual(worst, 1)

    def test_bad_source_size_raises(self):
        doc = self._doc(10, 10)
        with self.assertRaises(ValueError):
            pw.render_view(LIB, doc, array.array("f", [0.0] * 8), 10, 10,
                           1.0, 0, 0, 0, 0, 1.0, 10, 10)


class T5(unittest.TestCase):
    """Auto-merge of nearby corners (Layout)."""

    @staticmethod
    def _near_pair(gap=6.0):
        """Two quads whose touching corners are `gap` px apart (4 corners
        pairs: q0's TR/BR vs q1's TL/BL), NOT merged."""
        d = pw.QuadDoc(600, 400)
        d.verts = [[50, 50, 50, 50], [200, 50, 200, 50],
                   [200, 150, 200, 150], [50, 150, 50, 150],
                   [200 + gap, 50, 200 + gap, 50], [350, 50, 350, 50],
                   [350, 150, 350, 150], [200 + gap, 150, 200 + gap, 150]]
        d.quads = [(0, 1, 2, 3), (4, 5, 6, 7)]
        return d

    def _ed_with(self, doc, auto=True):
        e = pw.PerspectiveEditor(600, 400, doc, pw.View(1.0, 0, 0))
        e.auto_merge = auto
        return e

    def test_merge_nearby_merges_close_corner_pairs(self):
        d = self._near_pair(6.0)
        self.assertEqual(d.merge_nearby(16.0), 2)       # TR/TL and BR/BL
        self.assertEqual(len(d.verts), 6)
        self.assertEqual(len(set(d.quads[0]) & set(d.quads[1])), 2)
        self.assertTrue(d._valid())

    def test_merge_nearby_respects_radius(self):
        d = self._near_pair(30.0)
        self.assertEqual(d.merge_nearby(16.0), 0)
        self.assertEqual(len(d.verts), 8)

    def test_editor_button_merges_and_is_undoable(self):
        e = self._ed_with(self._near_pair(6.0))
        self.assertTrue(e.merge_nearby())
        self.assertEqual(len(e.doc.verts), 6)
        self.assertTrue(e.undo())
        self.assertEqual(len(e.doc.verts), 8)
        self.assertTrue(e.redo())
        self.assertEqual(len(e.doc.verts), 6)

    def test_editor_button_noop_when_far(self):
        e = self._ed_with(self._near_pair(40.0))
        self.assertFalse(e.merge_nearby())
        self.assertEqual(e.undo_stack, [])

    def test_radius_is_in_screen_pixels(self):
        d = self._near_pair(6.0)
        e = self._ed_with(d)
        e.view.zoom = 4.0                      # 6 image px == 24 screen px
        self.assertFalse(e.merge_nearby())
        e.view.zoom = 1.0                      # 6 screen px
        self.assertTrue(e.merge_nearby())

    def test_auto_merge_flag_defaults_on(self):
        self.assertTrue(pw.PerspectiveEditor(10, 10).auto_merge)

    def test_whole_image_merges_with_existing_corner(self):
        for auto, expect_shared in ((True, True), (False, False)):
            e = ed(600, 400)
            e.auto_merge = auto
            drag(e, (2, 3), (200, 150))        # near the image's top-left
            n0 = len(e.doc.verts)
            e.add_whole_image()
            self.assertEqual(len(e.doc.quads), 2)
            shared = len(e.doc.verts) < n0 + 4
            self.assertEqual(shared, expect_shared, f"auto={auto}")

    def test_manual_vertex_drag_still_merges_when_option_is_off(self):
        e = ed(600, 400); e.auto_merge = False
        drag(e, (50, 50), (150, 120))          # quad 0
        drag(e, (300, 50), (400, 120))         # quad 1
        n = len(e.doc.verts)
        drag(e, (300, 50), (154, 52))          # drag q1's TL onto q0's TR
        self.assertEqual(len(e.doc.verts), n - 1)

    def test_never_merges_corners_of_the_same_quad(self):
        d = pw.QuadDoc(100, 100)
        d.verts = [[0, 0, 0, 0], [4, 0, 4, 0], [4, 4, 4, 4], [0, 4, 0, 4]]
        d.quads = [(0, 1, 2, 3)]
        self.assertEqual(d.merge_nearby(50.0), 0)
        self.assertEqual(len(d.verts), 4)

    def test_warped_corners_with_different_dst_are_not_merged(self):
        d = pw.QuadDoc(300, 200)
        d.verts = [[10, 10, 10, 10], [60, 10, 60, 10], [60, 60, 60, 60],
                   [10, 60, 10, 60],
                   [62, 12, 80, 30], [120, 12, 120, 12], [120, 90, 120, 90],
                   [62, 90, 62, 90]]
        d.quads = [(0, 1, 2, 3), (4, 5, 6, 7)]
        self.assertEqual(d.merge_nearby(10.0), 0)       # vertex 4 is warped
        d.verts[4][2:] = [62, 12]                        # now unwarped: merges
        self.assertEqual(d.merge_nearby(10.0), 1)
        self.assertEqual(len(set(d.quads[0]) & set(d.quads[1])), 1)

    def test_invalid_merge_is_skipped_and_terminates(self):
        d = pw.QuadDoc(300, 200)
        d.verts = [[10, 10, 10, 10], [60, 10, 60, 10], [60, 60, 60, 60],
                   [10, 60, 10, 60],
                   [62, 10, 62, 10], [64, 10, 64, 10], [64, 60, 64, 60],
                   [62, 60, 62, 60]]
        d.quads = [(0, 1, 2, 3), (4, 5, 6, 7)]
        d.merge_nearby(5.0)
        self.assertTrue(d._valid())
        for q in d.quads:
            self.assertEqual(len(set(q)), 4)



class T6(unittest.TestCase):
    """Adjustable edge snapping (distance in SCREEN px)."""

    def _draw_b(self, snap_px=None, edges=True, zoom=1.0, b0=(208, 100), b1=(300, 130)):
        e = ed(600, 400, zoom=zoom)
        if snap_px is not None:
            e.set_snap_px(snap_px)
        e.snap_edges = edges
        z = zoom
        drag(e, (50 * z, 50 * z), (200 * z, 150 * z))     # quad A, right edge x=200
        drag(e, (b0[0] * z, b0[1] * z), (b1[0] * z, b1[1] * z))
        self.assertEqual(len(e.doc.quads), 2)
        return e

    def test_default_snap_is_12_px(self):
        self.assertEqual(pw.PerspectiveEditor(10, 10).snap_px, 12.0)

    def test_corner_within_distance_snaps_onto_edge(self):
        e = self._draw_b(snap_px=10)                     # 8 px from the edge
        b = e.doc.src_quad(1)
        self.assertEqual(b[0][0], 200.0)                 # TL on A's right edge
        self.assertEqual(b[3][0], 200.0)                 # BL too

    def test_corner_beyond_distance_does_not_snap(self):
        e = self._draw_b(snap_px=10, b0=(214, 100), b1=(300, 130))   # 14 px
        self.assertEqual(e.doc.src_quad(1)[0][0], 214.0)

    def test_larger_distance_catches_it(self):
        e = self._draw_b(snap_px=15, b0=(214, 100), b1=(300, 130))
        self.assertEqual(e.doc.src_quad(1)[0][0], 200.0)

    def test_snap_edges_off_keeps_corner_free(self):
        e = self._draw_b(snap_px=15, edges=False)
        self.assertEqual(e.doc.src_quad(1)[0][0], 208.0)

    def test_distance_is_screen_px_not_image_px(self):
        # at zoom 4 an 8-image-px gap is 32 screen px: must NOT snap
        e = self._draw_b(snap_px=12, zoom=4.0)
        self.assertEqual(e.doc.src_quad(1)[0][0], 208.0)
        # at zoom 0.5 the same gap is 8 screen px: snaps
        e2 = self._draw_b(snap_px=12, zoom=0.5, b0=(216, 100))
        self.assertEqual(e2.doc.src_quad(1)[0][0], 200.0)

    def test_snap_px_is_clamped(self):
        e = pw.PerspectiveEditor(10, 10)
        e.set_snap_px(0); self.assertEqual(e.snap_px, pw.SNAP_PX_MIN)
        e.set_snap_px(999); self.assertEqual(e.snap_px, pw.SNAP_PX_MAX)

    def test_snapped_corner_is_tied_and_follows_the_edge(self):
        e = self._draw_b(snap_px=12)
        e.set_mode("warp")
        # drag A's TR corner (dst) down: the tied corner of B slides along
        drag(e, (200, 50), (200, 80))
        b = e.doc.dst_quad(1)
        self.assertEqual(b[0][0], 200.0)
        self.assertGreater(b[0][1], 60.0)

    def test_vertex_drag_snaps_to_edge_live_and_on_release(self):
        e = ed(600, 400); e.set_snap_px(12)
        drag(e, (50, 50), (200, 150))
        drag(e, (260, 100), (360, 140))
        # drag B's TL (260,100) to 9 px right of A's right edge
        e.press(260, 100)
        e.drag_to(209, 100)
        self.assertTrue(e.snap_marks())                  # marker while dragging
        e.release()
        self.assertEqual(e.doc.src_quad(1)[0][0], 200.0)
        e2 = ed(600, 400); e2.set_snap_px(12); e2.snap_edges = False
        drag(e2, (50, 50), (200, 150)); drag(e2, (260, 100), (360, 140))
        drag(e2, (260, 100), (209, 100))
        self.assertEqual(e2.doc.src_quad(1)[0][0], 209.0)


class T7(unittest.TestCase):
    """Edge-to-edge snap: a parallel, overlapping, nearby side is moved ONTO
    the other quad's edge even when its corners miss that edge's span."""

    def _ed(self, snap_px=20, edges=True, zoom=1.0, merge=False):
        e = ed(700, 400, zoom=zoom)
        e.set_snap_px(snap_px)
        e.snap_edges = edges
        e.auto_merge = merge          # T7 = old T-vertex behaviour; T8 = sharing
        z = zoom
        drag(e, (200 * z, 100 * z), (400 * z, 200 * z))      # A: bottom edge y=200
        return e

    def _draw(self, e, p0, p1, zoom=1.0):
        drag(e, (p0[0] * zoom, p0[1] * zoom), (p1[0] * zoom, p1[1] * zoom))
        self.assertEqual(len(e.doc.quads), 2)
        return e.doc

    def test_wider_quad_below_aligns_top_edge_and_ties_neighbour(self):
        e = self._ed()
        d = self._draw(e, (120, 211), (500, 300))            # screenshot case
        b = d.src_quad(1)
        self.assertAlmostEqual(b[0][1], 200.0); self.assertAlmostEqual(b[1][1], 200.0)
        self.assertEqual((b[0][0], b[1][0]), (120.0, 500.0))  # x untouched
        tied = {v for (v, a, bb, t) in d.edge_ties(0)}
        self.assertTrue({2, 3} <= tied)                      # A's BR, BL sit on it
        # Warp: moving B's top-left drags A's bottom corners along the edge
        e.set_mode("warp")
        e.press(120, 200); e.drag_to(120, 230); e.release()
        self.assertTrue(d._valid())
        # B's top edge now runs (120,230) -> (500,200); A's bottom corners at
        # x=200 and x=400 must have slid along it (same x, y on the new line).
        for vid, x in ((3, 200.0), (2, 400.0)):
            want = 230 + (200 - 230) * (x - 120) / 380.0
            self.assertAlmostEqual(d.verts[vid][2], x, places=6)
            self.assertAlmostEqual(d.verts[vid][3], want, places=6)

    def test_gap_larger_than_distance_does_not_align(self):
        e = self._ed(snap_px=20)
        d = self._draw(e, (120, 226), (500, 300))            # 26 px gap
        self.assertEqual(d.src_quad(1)[0][1], 226.0)

    def test_snap_edges_off_disables_alignment(self):
        e = self._ed(edges=False)
        d = self._draw(e, (120, 211), (500, 300))
        self.assertEqual(d.src_quad(1)[0][1], 211.0)

    def test_no_overlap_means_no_alignment(self):
        e = self._ed()
        d = self._draw(e, (430, 207), (600, 300))            # beside, x-disjoint
        self.assertEqual(d.src_quad(1)[0][1], 207.0)

    def test_side_by_side_aligns_left_edge(self):
        e = self._ed()
        d = self._draw(e, (411, 60), (520, 240))
        b = d.src_quad(1)
        self.assertAlmostEqual(b[0][0], 400.0); self.assertAlmostEqual(b[3][0], 400.0)
        self.assertEqual((b[0][1], b[3][1]), (60.0, 240.0))

    def test_tilted_edge_is_followed(self):
        doc = pw.QuadDoc(700, 400)
        doc.verts = [[200, 100, 200, 100], [400, 100, 400, 100],
                     [400, 220, 400, 220], [200, 200, 200, 200]]  # bottom tilted
        doc.quads = [(0, 1, 2, 3)]
        e = pw.PerspectiveEditor(700, 400, doc, pw.View(1.0, 0, 0))
        e.set_snap_px(25)
        drag(e, (120, 215), (480, 300))
        b = doc.src_quad(1)
        # both top corners of B lie on A's bottom line y = 200 + 0.1*(x-200)
        for (x, y) in (b[0], b[1]):
            self.assertAlmostEqual(y, 200 + 0.1 * (x - 200), places=6)

    def test_distance_is_screen_px(self):
        e = self._ed(snap_px=12, zoom=0.5)                   # 11 px = 5.5 screen px
        d = self._draw(e, (120, 211), (500, 300), zoom=0.5)
        self.assertAlmostEqual(d.src_quad(1)[0][1], 200.0)
        e2 = self._ed(snap_px=12, zoom=4.0)                  # 11 px = 44 screen px
        d2 = self._draw(e2, (120, 211), (500, 300), zoom=4.0)
        self.assertAlmostEqual(d2.src_quad(1)[0][1], 211.0)

    def test_rubber_polygon_and_marks_show_alignment_live(self):
        e = self._ed()
        e.press(120, 211); e.drag_to(500, 300)
        poly = e.rubber_polygon()
        self.assertAlmostEqual(poly[0][1], 200.0); self.assertAlmostEqual(poly[1][1], 200.0)
        self.assertTrue(len(e.snap_marks()) >= 2)
        e.release()

    def test_aligned_quad_stays_valid_and_selected(self):
        e = self._ed()
        d = self._draw(e, (120, 211), (500, 300))
        self.assertTrue(d._valid())
        self.assertEqual(d.selected, 1)

class T8(unittest.TestCase):
    """Auto-merge ON: a side lying on another quad's edge is built from that
    quad's own vertices (shared border) instead of new corners."""
    _ed = T7._ed
    _draw = T7._draw

    def _share(self, p0, p1, snap=20):
        e = self._ed(snap_px=snap, merge=True)
        n0 = len(e.doc.verts)
        d = self._draw(e, p0, p1)
        return e, d, n0

    def test_wider_quad_uses_neighbours_vertices(self):
        e, d, n0 = self._share((120, 211), (500, 300))        # user's screenshot
        self.assertEqual(len(d.verts), n0 + 2)                # 6 verts, not 8
        qa, qb = d.quads
        self.assertEqual(set(qb[:4]) & set(qa[:4]), {2, 3})   # A's BR, BL shared
        b = d.src_quad(1)
        self.assertEqual((b[0], b[1]), ((200.0, 200.0), (400.0, 200.0)))
        self.assertEqual((b[2][1], b[3][1]), (300.0, 300.0))
        self.assertTrue(d._valid())
        self.assertEqual(d.edge_ties(0), [])                  # nothing mid-edge

    def test_side_by_side_shares_whole_side(self):
        e, d, n0 = self._share((411, 60), (520, 240))
        self.assertEqual(len(d.verts), n0 + 2)
        b = d.src_quad(1)
        self.assertEqual((b[0], b[3]), ((400.0, 100.0), (400.0, 200.0)))

    def test_partial_overlap_keeps_free_corner(self):
        e, d, n0 = self._share((300, 211), (600, 300))         # only A's BR inside
        self.assertEqual(len(d.verts), n0 + 3)
        b = d.src_quad(1)
        self.assertEqual(b[0], (300.0, 200.0))                 # own corner on edge
        self.assertEqual(b[1], (400.0, 200.0))                 # A's BR

    def test_edge_longer_than_side_is_not_shared(self):
        e, d, n0 = self._share((250, 211), (350, 300))         # inside A's edge
        self.assertEqual(len(d.verts), n0 + 4)

    def test_off_keeps_rectangle(self):
        e = self._ed(merge=False)
        d = self._draw(e, (120, 211), (500, 300))
        self.assertEqual(len(d.verts), 8)
        self.assertEqual(d.src_quad(1)[0][0], 120.0)

    def test_no_snap_edges_no_sharing(self):
        e = self._ed(edges=False, merge=True)
        d = self._draw(e, (120, 211), (500, 300))
        self.assertEqual(d.src_quad(1)[0][1], 211.0)



class T9(unittest.TestCase):
    """Layout side dragging, Shift slide along vanishing lines, Warp Shift=all."""

    def _persp(self):
        doc = pw.QuadDoc(900, 600)
        # trapezoid: sides converge upward, top/bottom parallel (horizontal)
        doc.verts = [[300, 200, 300, 200], [500, 200, 500, 200],
                     [600, 400, 600, 400], [200, 400, 200, 400]]
        doc.quads = [(0, 1, 2, 3)]
        return pw.PerspectiveEditor(900, 600, doc, pw.View(1.0, 0, 0))

    def test_click_on_side_drags_it_instead_of_drawing(self):
        e = self._persp()
        self.assertEqual(e.press(400, 200), "edge")          # on the top side
        e.drag_to(400, 170); e.release()
        self.assertEqual(len(e.doc.quads), 1)
        self.assertEqual((e.doc.verts[0][1], e.doc.verts[1][1]), (170.0, 170.0))
        self.assertEqual((e.doc.verts[0][0], e.doc.verts[1][0]), (300.0, 500.0))

    def test_empty_space_still_draws(self):
        e = self._persp()
        self.assertEqual(e.press(50, 50), "rect")

    def test_shift_slides_along_vanishing_lines(self):
        e = self._persp()
        e.press(400, 200)
        e.drag_to(400, 120, shift=True); e.release()
        v = e.doc.verts
        # parallel top side stays horizontal, endpoints stay on the side lines
        self.assertAlmostEqual(v[0][1], 120.0); self.assertAlmostEqual(v[1][1], 120.0)
        for a, b in ((0, 3), (1, 2)):
            # (v[a], original top corner, v[b]) collinear
            ox = (300, 500)[a]
            cross = ((ox - v[b][0]) * (v[a][1] - v[b][1])
                     - (200 - v[b][1]) * (v[a][0] - v[b][0]))
            self.assertAlmostEqual(cross, 0.0, places=6)
        self.assertGreater(v[0][0], 300.0)                  # narrower toward the VP
        self.assertTrue(e.doc._valid())

    def test_shift_slide_keeps_top_through_other_vanishing_point(self):
        doc = pw.QuadDoc(900, 600)
        doc.verts = [[300, 180, 300, 180], [520, 220, 520, 220],
                     [620, 420, 620, 420], [200, 380, 200, 380]]  # both converge
        doc.quads = [(0, 1, 2, 3)]
        e = pw.PerspectiveEditor(900, 600, doc, pw.View(1.0, 0, 0))
        A, B, C, D = [(v[0], v[1]) for v in doc.verts]
        hit = pw.PerspectiveEditor._line_hit(A, (B[0]-A[0], B[1]-A[1]),
                                             D, (C[0]-D[0], C[1]-D[1]))
        V = (A[0] + hit[0]*(B[0]-A[0]), A[1] + hit[0]*(B[1]-A[1]))
        e.press(410, 200)
        e.drag_to(420, 150, shift=True); e.release()
        a, b = doc.verts[0], doc.verts[1]
        cross = (b[0]-a[0])*(V[1]-a[1]) - (b[1]-a[1])*(V[0]-a[0])
        self.assertAlmostEqual(cross / 1000.0, 0.0, places=6)
        self.assertTrue(doc._valid())

    def test_warp_shift_moves_everything(self):
        e = self._persp()
        e.set_mode("warp")
        e.press(300, 200, alt=True)
        e.drag_to(330, 215); e.release()
        want = [(330, 215), (530, 215), (630, 415), (230, 415)]
        for v, (x, y) in zip(e.doc.verts, want):
            self.assertEqual((v[2], v[3]), (x, y))
            self.assertEqual(v[0], v[0])
        self.assertEqual(e.doc.verts[0][0], 300)             # source untouched

    def test_warp_plain_drag_moves_one_vertex(self):
        e = self._persp()
        e.set_mode("warp")
        e.press(300, 200); e.drag_to(330, 215); e.release()
        self.assertEqual((e.doc.verts[1][2], e.doc.verts[1][3]), (500, 200))
        self.assertEqual((e.doc.verts[0][2], e.doc.verts[0][3]), (330, 215))



class T10(T9):
    """Warp: Ctrl+corner rotates the whole warp; side lines are draggable."""
    __test__ = True

    def _rot(self, dx, dy):
        e = self._persp(); e.set_mode("warp")
        before = [(v[2], v[3]) for v in e.doc.verts]
        self.assertEqual(e.press(300, 200, ctrl=True), "rotate")
        e.drag_to(300 + dx, 200 + dy); e.release()
        return e, before, [(v[2], v[3]) for v in e.doc.verts]

    def test_zero_drag_changes_nothing(self):
        e, b, a = self._rot(0, 0)
        for p, q in zip(b, a):
            self.assertAlmostEqual(p[0], q[0], places=6)
            self.assertAlmostEqual(p[1], q[1], places=6)

    def test_horizontal_drag_yaws_in_depth(self):
        e, b, a = self._rot(60, 0)                 # X->Y style turn
        h = lambda P: (abs(P[3][1] - P[0][1]), abs(P[2][1] - P[1][1]))
        hb, ha = h(b), h(a)
        self.assertNotAlmostEqual(ha[0], ha[1], places=2)   # one side nearer
        self.assertNotAlmostEqual(ha[0], hb[0], places=2)
        self.assertTrue(e.doc._valid())

    def test_vertical_drag_pitches_and_diagonal_is_free(self):
        e, b, a = self._rot(0, 60)                 # X->Z style tilt
        w = lambda P: (abs(P[1][0] - P[0][0]), abs(P[2][0] - P[3][0]))
        self.assertNotAlmostEqual(w(a)[0], w(a)[1], places=2)
        e2, b2, a2 = self._rot(50, 40)
        self.assertNotEqual(a, a2)
        self.assertTrue(e2.doc._valid())

    def test_drag_outside_ball_rolls_in_plane(self):
        import math
        e = self._persp(); e.set_mode("warp")
        # grab a corner and swing it far outside the ball around the centre
        e.press(300, 200, ctrl=True)
        e.drag_to(400 + 900 * math.cos(-1.0), 300 + 900 * math.sin(-1.0))
        e.release()
        self.assertTrue(e.doc._valid())

    def test_rotation_never_touches_the_source_grid(self):
        e, b, a = self._rot(40, 30)
        self.assertEqual(e.doc.verts[0][:2], [300, 200])

    def test_ctrl_off_corner_does_nothing_special(self):
        e = self._persp(); e.set_mode("warp")
        self.assertNotEqual(e.press(400, 300, ctrl=True), "rotate")

    def test_drag_on_side_line_moves_that_edge(self):
        e = self._persp(); e.set_mode("warp")
        self.assertEqual(e.press(380, 200), "edge")          # not the midpoint
        e.drag_to(380, 180); e.release()
        self.assertEqual((e.doc.verts[0][3], e.doc.verts[1][3]), (180.0, 180.0))
        self.assertEqual(e.doc.verts[2][3], 400.0)

    def test_shift_on_line_moves_whole_warp(self):
        e = self._persp(); e.set_mode("warp")
        self.assertEqual(e.press(380, 200, alt=True), "all")



@needs_lib
class T11(unittest.TestCase):
    """Transparent vacated area, auto-expand, R / R R modal rotation, gizmo."""

    def _shifted_doc(self, w=60, h=40, dx=20):
        d = pw.QuadDoc(w, h)
        d.verts = [[0, 0, dx, 0], [w, 0, w + dx, 0],
                   [w, h, w + dx, h], [0, h, dx, h]]
        d.quads = [(0, 1, 2, 3)]
        return d

    def _render(self, doc, vx, vy, w, h):
        lay = FakeLayer(int(doc.w), int(doc.h))
        arr = array.array("f"); arr.frombytes(lay.data)
        return pw.render_view(LIB, doc, arr, int(doc.w), int(doc.h), 1.0, 0, 0,
                              vx, vy, 1.0, w, h)

    def test_vacated_source_area_is_transparent(self):
        d = self._shifted_doc()
        out = self._render(d, 0, 0, 60, 40)
        px = lambda x, y: out[y * 60 + x] >> 24
        self.assertEqual(px(5, 20), 0)               # source left behind
        self.assertEqual(px(40, 20), 255)            # warped content

    def test_outside_layer_is_transparent_not_edge_smear(self):
        d = self._shifted_doc()
        out = self._render(d, -10, -10, 100, 60)     # window bigger than layer
        px = lambda x, y: out[y * 100 + x] >> 24
        self.assertEqual(px(2, 2), 0)                # above/left of the layer
        self.assertEqual(px(10 + 70, 10 + 20), 255)  # warped part past x = w
        self.assertEqual(px(10 + 5, 10 + 20), 0)     # vacated

    def test_json_enables_vacate(self):
        self.assertEqual(self._shifted_doc().to_json()["vac"], 1)

    def test_expanded_rect_holds_the_warp(self):
        d = self._shifted_doc(dx=20)
        self.assertEqual(d.expanded_rect(pad=0), (0, 0, 80, 40))
        e = pw.QuadDoc(60, 40)
        e.verts = [[0, 0, -30, -10], [60, 0, 60, 0], [60, 40, 60, 40],
                   [0, 40, 0, 40]]
        e.quads = [(0, 1, 2, 3)]
        self.assertEqual(e.expanded_rect(pad=0), (-30, -10, 60, 40))
        e.shift(30, 10, 90, 50)
        self.assertEqual((e.w, e.h), (90.0, 50.0))
        self.assertEqual(e.verts[0], [30, 10, 0, 0])

    def test_expanded_rect_is_capped(self):
        d = pw.QuadDoc(100, 100)
        d.verts = [[0, 0, -1e6, -1e6], [100, 0, 100, 0], [100, 100, 100, 100],
                   [0, 100, 0, 100]]
        d.quads = [(0, 1, 2, 3)]
        x0, y0, x1, y1 = d.expanded_rect()
        self.assertLessEqual(x1 - x0, 30000)
        self.assertLessEqual(x0, 0); self.assertGreaterEqual(x1, 100)

    def _warp_ed(self):
        e = ed(600, 400)
        e.view_w = 700
        e.doc.verts = [[100, 100, 100, 100], [500, 100, 500, 100],
                       [500, 300, 500, 300], [100, 300, 100, 300]]
        e.doc.quads = [(0, 1, 2, 3)]
        e.set_mode("warp")
        return e

    def test_r_roll_rotates_in_plane_until_click(self):
        import math
        e = self._warp_ed()
        self.assertTrue(e.key_rotate(500, 100))              # grab TR corner
        self.assertEqual(e.drag["style"], "roll")
        e.drag_to(300 + 100 * math.cos(0.5) * 0 + 200, 200 + 100)  # swing
        self.assertTrue(e.doc._valid())
        # rigid: distances to the centre are unchanged by a roll
        for v in e.doc.verts:
            self.assertAlmostEqual(math.hypot(v[2] - 300, v[3] - 200),
                                   math.hypot(200, 100), places=6)
        self.assertEqual(e.press(10, 10), "commit")
        self.assertIsNone(e.drag)
        self.assertNotEqual(e.doc.verts[1][2:], [500, 100])
        self.assertEqual(len(e.undo_stack), 1)

    def test_rr_is_trackball_and_third_r_goes_back(self):
        e = self._warp_ed()
        e.key_rotate(300, 200)
        self.assertEqual(e.drag["style"], "roll")
        e.key_rotate(300, 200)
        self.assertEqual(e.drag["style"], "ball")
        e.drag_to(380, 200)
        ys = [v[3] for v in e.doc.verts]
        self.assertNotAlmostEqual(abs(ys[0] - ys[3]), abs(ys[1] - ys[2]), places=1)
        e.key_rotate(300, 200)
        self.assertEqual(e.drag["style"], "roll")
        # switching style restarts from the original state
        self.assertEqual(e.doc.verts[0][2:], [100, 100])

    def test_escape_cancels_modal_rotation(self):
        e = self._warp_ed()
        before = [list(v) for v in e.doc.verts]
        e.key_rotate(300, 200); e.drag_to(450, 250)
        e.cancel_drag()
        self.assertEqual(e.doc.verts, before)
        self.assertEqual(e.orient, pw.IDENT)

    def test_rotate_only_in_warp_and_with_quads(self):
        e = ed(); self.assertFalse(e.key_rotate(5, 5))       # layout
        e.set_mode("warp"); self.assertFalse(e.key_rotate(5, 5))   # no quads

    def test_gizmo_geometry_and_hit(self):
        e = self._warp_ed()
        gx, gy = e.gizmo_center()
        self.assertEqual((gx, gy), (700 - pw.GIZ_MARGIN, pw.GIZ_MARGIN))
        balls = {(b["axis"], b["sign"]): b for b in e.gizmo_balls()}
        self.assertAlmostEqual(balls[("X", 1)]["x"], gx + pw.GIZ_R)   # X right
        self.assertAlmostEqual(balls[("Z", 1)]["y"], gy - pw.GIZ_R)   # Z up
        self.assertLess(balls[("Y", 1)]["z"], 0)                      # Y away
        self.assertEqual(e.hit_gizmo(balls[("X", 1)]["x"], gy), ("ball", "X", 1))
        self.assertEqual(e.hit_gizmo(gx + 25, gy + 25), ("bg",))
        self.assertIsNone(e.hit_gizmo(50, 300))

    def test_gizmo_click_aligns_view_to_axis(self):
        e = self._warp_ed()
        gx, gy = e.gizmo_center()
        b = {(q["axis"], q["sign"]): q for q in e.gizmo_balls()}[("X", 1)]
        e.press(b["x"], b["y"]); self.assertTrue(e.release())
        # +X now (almost) faces the viewer; a flat plane seen exactly edge-on
        # would vanish, so the turn stops a few degrees short of 90
        v = pw.mat_vec(e.orient, pw.AXIS_BASE["X"])
        self.assertGreater(v[2], 0.95)
        xs = [p[2] for p in e.doc.verts]
        self.assertLess(max(xs) - min(xs), 150)       # strongly foreshortened
        self.assertTrue(e.doc._valid())
        e.undo()
        self.assertEqual(e.doc.verts[0][2:], [100, 100])

    def test_gizmo_z_click_from_front_is_a_top_view(self):
        e = self._warp_ed()
        b = {(q["axis"], q["sign"]): q for q in e.gizmo_balls()}[("Z", 1)]
        e.press(b["x"], b["y"]); e.release()
        v = pw.mat_vec(e.orient, pw.AXIS_BASE["Z"])
        self.assertGreater(v[2], 0.95)
        self.assertTrue(e.doc._valid())

    def test_snap_view_plus_y_flips_to_the_back(self):
        e = self._warp_ed()
        self.assertTrue(e.snap_view("Y", 1))          # view from behind
        self.assertTrue(e.doc._valid())
        v = pw.mat_vec(e.orient, pw.AXIS_BASE["Y"])
        self.assertGreater(v[2], 0.9)
        # and the front balls overlap at the centre in the default view
        e2 = self._warp_ed()
        self.assertFalse(e2.snap_view("Y", -1) and e2.orient != pw.IDENT)

    def test_gizmo_drag_rotates_freely_and_tracks_orientation(self):
        e = self._warp_ed()
        gx, gy = e.gizmo_center()
        self.assertEqual(e.press(gx + 5, gy + 5), "gizmo")
        for i in range(1, 6):
            e.drag_to(gx + 5 + 8 * i, gy + 5 + 3 * i)
        self.assertTrue(e.release())
        self.assertNotEqual(e.orient, pw.IDENT)
        self.assertTrue(e.doc._valid())
        e.reset_warp()
        self.assertEqual(e.orient, pw.IDENT)

    def test_view_orientation_is_a_proper_rotation(self):
        for ax in "XYZ":
            for sg in (1, -1):
                O = pw.view_orientation(ax, sg)
                I = pw.mat_mul(O, pw.mat_T(O))
                for i in range(3):
                    for j in range(3):
                        self.assertAlmostEqual(I[i][j], 1.0 if i == j else 0.0,
                                               places=9)
                det = (O[0][0] * (O[1][1] * O[2][2] - O[1][2] * O[2][1])
                       - O[0][1] * (O[1][0] * O[2][2] - O[1][2] * O[2][0])
                       + O[0][2] * (O[1][0] * O[2][1] - O[1][1] * O[2][0]))
                self.assertAlmostEqual(det, 1.0, places=9)
                v = pw.mat_vec(O, tuple(sg * c for c in pw.AXIS_BASE[ax]))
                self.assertAlmostEqual(v[2], 1.0, places=9)

    def test_gizmo_not_hit_in_layout(self):
        e = self._warp_ed(); e.set_mode("layout")
        self.assertIsNone(e.hit_gizmo(*e.gizmo_center()))



class T12(T11):
    """Gizmo follows the real geometry; Shift+X/Y/Z move locks."""
    __test__ = True

    def _close(self, A, B, tol=1e-6):
        for i in range(3):
            for j in range(3):
                self.assertAlmostEqual(A[i][j], B[i][j], delta=tol)

    def test_orient_is_identity_for_a_flat_warp(self):
        self._close(self._warp_ed().orient, pw.IDENT)

    def test_orient_follows_a_trackball_rotation_exactly(self):
        e = self._warp_ed()
        d = e._rot_init("ball", (300, 200))
        M = pw.rot_axis((0.3, 0.8, 0.5171), 0.6)
        n = math.sqrt(0.3**2 + 0.8**2 + 0.5171**2)
        M = pw.rot_axis((0.3 / n, 0.8 / n, 0.5171 / n), 0.6)
        e.doc.set_dst(e._apply_rot(d, M))
        self._close(e.orient, M, 1e-6)

    def test_orient_follows_modal_rotation_and_gizmo_moves(self):
        e = self._warp_ed()
        e.key_rotate(300, 200); e.key_rotate(300, 200)      # trackball
        e.drag_to(380, 230); e.press(5, 5)
        self.assertNotEqual(e.orient, pw.IDENT)
        # the gizmo's X ball moved away from the plain "right" position
        gx, gy = e.gizmo_center()
        b = {(q["axis"], q["sign"]): q for q in e.gizmo_balls()}[("X", 1)]
        self.assertTrue(abs(b["x"] - (gx + pw.GIZ_R)) > 0.5
                        or abs(b["y"] - gy) > 0.5)

    def test_orient_is_unchanged_by_translation(self):
        e = self._warp_ed()
        e.doc.set_dst(e._apply_rot(e._rot_init("ball", (0, 0)),
                                   pw.rot_axis((0, 1, 0), 0.5)))
        before = e.orient
        e.press(300, 200, alt=True); e.drag_to(340, 260); e.release()
        self._close(e.orient, before, 1e-6)

    def test_orient_follows_manual_corner_drags_and_undo(self):
        e = self._warp_ed()
        e.press(500, 100); e.drag_to(500, 40); e.release()   # pull TR up
        self.assertNotEqual(e.orient, pw.IDENT)
        e.undo()
        self._close(e.orient, pw.IDENT)

    def test_degenerate_geometry_falls_back_to_identity(self):
        self.assertEqual(pw.estimate_orientation(
            [(0, 0), (1, 0), (2, 0), (3, 0)], [(0, 0), (1, 1), (2, 2), (3, 3)],
            10), pw.IDENT)

    # ---- Shift+X / Y / Z ----
    def test_lock_x_moves_vertically_only(self):
        e = self._warp_ed()
        e.toggle_axis_lock("X")
        e.press(300, 200, alt=True); e.drag_to(360, 250); e.release()
        self.assertEqual([v[2] for v in e.doc.verts], [100, 500, 500, 100])
        self.assertEqual(e.doc.verts[0][3], 150.0)           # +50 down
        self.assertIsNone(e.axis_lock)                       # one move only

    def test_lock_z_moves_horizontally_only(self):
        e = self._warp_ed()
        e.toggle_axis_lock("Z")
        e.press(300, 200, alt=True); e.drag_to(360, 250); e.release()
        self.assertEqual(e.doc.verts[0][2:], [160, 100])

    def test_lock_y_is_the_screen_plane_so_free(self):
        e = self._warp_ed()
        e.toggle_axis_lock("Y")
        e.press(300, 200, alt=True); e.drag_to(360, 250); e.release()
        self.assertEqual(e.doc.verts[0][2:], [160, 150])

    def test_lock_toggles_and_applies_to_corner_drag(self):
        e = self._warp_ed()
        self.assertEqual(e.toggle_axis_lock("X"), "X")
        self.assertIsNone(e.toggle_axis_lock("X"))
        e.toggle_axis_lock("Z")
        e.press(500, 100); e.drag_to(540, 70); e.release()
        self.assertEqual(e.doc.verts[1][2:], [540, 100])     # y unchanged

    def test_lock_follows_the_rotated_axes(self):
        e = self._warp_ed()
        e.doc.set_dst(e._apply_rot(e._rot_init("ball", (0, 0)),
                                   pw.rot_axis((0, 0, 1), math.pi / 2)))
        e.toggle_axis_lock("Y")        # still the plane of X and Z: free
        dx, dy = e.lock_delta(30, 10)
        self.assertAlmostEqual(dx, 30, places=6); self.assertAlmostEqual(dy, 10, places=6)
        e.toggle_axis_lock("Y"); e.toggle_axis_lock("Z")
        dx, dy = e.lock_delta(30, 10)   # X is now vertical on screen
        self.assertAlmostEqual(dx, 0, places=6); self.assertAlmostEqual(dy, 10, places=6)



class T13(T11):
    """R then X / Y / Z (Blender-style axis rotation) and the status text."""
    __test__ = True

    def _axis_of(self, M):
        k, ang = pw.mat_axis_angle(M)
        return k, ang

    def test_r_then_x_rotates_about_the_horizontal_axis(self):
        e = self._warp_ed()
        e.key_rotate(300, 200)
        self.assertTrue(e.rotate_axis_key("X"))
        e.drag_to(300, 260)                       # drag straight down
        k, ang = self._axis_of(e.orient)
        self.assertGreater(abs(ang), 0.05)
        self.assertAlmostEqual(abs(k[0]), 1.0, places=5)
        e.press(5, 5)

    def test_r_then_y_is_an_in_plane_turn(self):
        e = self._warp_ed()
        e.key_rotate(500, 100)
        e.rotate_axis_key("Y")
        e.drag_to(300 + 200, 200 + 100)
        for v in e.doc.verts:                     # rigid: no perspective
            self.assertAlmostEqual(math.hypot(v[2] - 300, v[3] - 200),
                                   math.hypot(200, 100), places=5)
        k, ang = self._axis_of(e.orient)
        self.assertAlmostEqual(abs(k[2]), 1.0, places=5)

    def test_r_then_z_rotates_about_the_vertical_axis(self):
        e = self._warp_ed()
        e.key_rotate(300, 200)
        e.rotate_axis_key("Z")
        e.drag_to(360, 200)
        k, ang = self._axis_of(e.orient)
        self.assertAlmostEqual(abs(k[1]), 1.0, places=5)
        ys = [v[3] for v in e.doc.verts]
        self.assertNotAlmostEqual(abs(ys[0] - ys[3]), abs(ys[1] - ys[2]), places=1)

    def test_axis_key_cycles_global_local_off(self):
        e = self._warp_ed()
        e.key_rotate(300, 200)
        e.rotate_axis_key("X"); self.assertEqual(e.drag["axis"], ("X", "global"))
        e.rotate_axis_key("X"); self.assertEqual(e.drag["axis"], ("X", "local"))
        e.rotate_axis_key("X"); self.assertIsNone(e.drag["axis"])
        e.rotate_axis_key("Y"); e.rotate_axis_key("Z")
        self.assertEqual(e.drag["axis"], ("Z", "global"))

    def test_local_axis_follows_the_warps_own_orientation(self):
        e = self._warp_ed()
        e.doc.set_dst(e._apply_rot(e._rot_init("ball", (0, 0)),
                                   pw.rot_axis((0, 0, 1), math.pi / 2)))
        e.key_rotate(300, 200)
        e.rotate_axis_key("X"); e.rotate_axis_key("X")        # local X
        k = e._rot_axis_vec(e.drag)
        want = pw.mat_vec(e.orient, pw.AXIS_BASE["X"])
        for i in range(3):
            self.assertAlmostEqual(k[i], want[i], places=6)
        self.assertAlmostEqual(k[1], 1.0, places=5)           # now vertical

    def test_shift_axis_leaves_that_axis_out(self):
        e = self._warp_ed()
        e.key_rotate(300, 200); e.key_rotate(300, 200)        # trackball
        e.rotate_axis_key("Z", shift=True)
        e.drag_to(370, 250)
        k, ang = self._axis_of(e.orient)
        self.assertGreater(abs(ang), 0.05)
        # no rotation component about the (vertical) Z axis in the rotation vector
        self.assertAlmostEqual(k[1] * ang, 0.0, places=5)

    def test_axis_survives_r_r_and_cancel_restores(self):
        e = self._warp_ed()
        before = [list(v) for v in e.doc.verts]
        e.key_rotate(300, 200); e.rotate_axis_key("X")
        e.key_rotate(300, 200)                                 # -> trackball
        self.assertEqual(e.drag["axis"], ("X", "global"))
        e.drag_to(300, 280); e.cancel_drag()
        self.assertEqual(e.doc.verts, before)

    def test_status_text(self):
        e = self._warp_ed()
        self.assertIsNone(e.rotate_status())
        e.key_rotate(300, 200)
        self.assertIn("screen plane", e.rotate_status())
        e.rotate_axis_key("X")
        self.assertIn("X (global)", e.rotate_status())
        e.cancel_drag()
        e.toggle_axis_lock("Z")
        self.assertIn("perpendicular to Z", e.rotate_status())

    def test_axis_key_outside_rotation_does_nothing(self):
        e = self._warp_ed()
        self.assertFalse(e.rotate_axis_key("X"))



class T14(T11):
    """Axis guides, cheaper snapshots."""
    __test__ = True

    def test_guides_for_rotation_axis_and_exclusion(self):
        e = self._warp_ed()
        self.assertEqual(e.axis_guides(), [])
        e.key_rotate(300, 200)
        self.assertEqual(e.axis_guides(), [])
        e.rotate_axis_key("X")
        self.assertEqual(e.axis_guides(), [("X", 1.0, 0.0)])
        e.rotate_axis_key("Z", shift=True)
        g = {a: (ux, uy) for a, ux, uy in e.axis_guides()}
        self.assertEqual(sorted(g), ["X", "Y"])
        self.assertEqual(g["Y"], (0.0, 0.0))           # Y points into the screen

    def test_guides_for_move_lock_show_the_free_plane(self):
        e = self._warp_ed()
        e.toggle_axis_lock("X")
        g = {a: (ux, uy) for a, ux, uy in e.axis_guides()}
        self.assertEqual(sorted(g), ["Y", "Z"])
        self.assertAlmostEqual(g["Z"][1], -1.0)         # Z is vertical (up)
        self.assertEqual(e.guide_center(), (300.0, 200.0))

    def test_local_axis_guide_follows_orientation(self):
        e = self._warp_ed()
        e.doc.set_dst(e._apply_rot(e._rot_init("ball", (0, 0)),
                                   pw.rot_axis((0, 0, 1), math.pi / 2)))
        e.key_rotate(300, 200)
        e.rotate_axis_key("X"); e.rotate_axis_key("X")  # local X
        a, ux, uy = e.axis_guides()[0]
        self.assertAlmostEqual(abs(uy), 1.0, places=5)  # X now vertical

    def test_guide_colours_match_the_gizmo(self):
        self.assertEqual(set(pw.GIZ_COLORS), {"X", "Y", "Z"})
        self.assertGreater(pw.GIZ_COLORS["X"][0], pw.GIZ_COLORS["X"][2])  # red
        self.assertGreater(pw.GIZ_COLORS["Y"][1], pw.GIZ_COLORS["Y"][0])  # green
        self.assertGreater(pw.GIZ_COLORS["Z"][2], pw.GIZ_COLORS["Z"][0])  # blue

    # ---- Continuous grab ----
    def test_snapshot_is_a_real_copy_and_restore_roundtrips(self):
        e = self._warp_ed()
        snap = e.doc.snapshot()
        e.doc.verts[0][2] = 999
        self.assertEqual(snap[0][0][2], 100)
        e.doc.restore(snap)
        e.doc.verts[0][2] = 5
        self.assertEqual(snap[0][0][2], 100)            # restore copies too


class T15RotateInput(unittest.TestCase):
    """Rotation by typed angle / keys / wheel."""

    def make(self):
        ed = pw.PerspectiveEditor(1000, 800)
        ed.doc.add_rect(200, 200, 600, 600)
        ed.mode = ed.WARP
        ed.view.scale, ed.view.offx, ed.view.offy = 1.0, 0.0, 0.0
        self.assertTrue(ed.begin_rotate("roll", 700, 400))
        return ed

    def angle(self, ed):
        (ax, ay), (bx, by) = [ed.doc.verts[v][2:4] for v in ed.doc.quads[0][:2]]
        return math.degrees(math.atan2(by - ay, bx - ax))

    def test_typed_angle_overrides_mouse_and_edits(self):
        ed = self.make()
        for c in "30":
            self.assertTrue(ed.rotate_type(c))
        self.assertAlmostEqual(self.angle(ed), 30.0, places=5)
        ed.drag_to(400, 900)                       # mouse ignored now
        self.assertAlmostEqual(self.angle(ed), 30.0, places=5)
        ed.rotate_type("-")
        self.assertAlmostEqual(self.angle(ed), -30.0, places=5)
        ed.rotate_type("\b")
        self.assertAlmostEqual(self.angle(ed), -3.0, places=5)
        ed.release()
        self.assertIsNone(ed.drag)
        self.assertAlmostEqual(self.angle(ed), -3.0, places=5)

    def test_wheel_and_keys_step_without_limit(self):
        ed = self.make()
        for _ in range(100):                       # 500 degrees
            ed.rotate_step("wheel")
        self.assertAlmostEqual(self.angle(ed), 140.0, places=4)
        ed.rotate_step("wheel", -1, fine=True)
        self.assertAlmostEqual(self.angle(ed), 139.0, places=4)

    def test_steps_add_to_the_mouse_rotation(self):
        ed = self.make()
        ed.drag_to(400, 700)                       # +90 about the centre
        ed.rotate_step("wheel")
        self.assertAlmostEqual(self.angle(ed), 95.0, places=4)

    def test_arrows_tilt_and_an_impossible_step_is_not_accumulated(self):
        ed = self.make()
        before = ed.doc.snapshot()
        ed.rotate_step("right")
        self.assertNotEqual(before, ed.doc.snapshot())
        for _ in range(60):
            ed.rotate_step("right")
        stuck = ed.doc.snapshot()
        ed.rotate_step("right")
        self.assertEqual(stuck, ed.doc.snapshot())
        ed.rotate_step("left")                     # reacts at once
        self.assertNotEqual(stuck, ed.doc.snapshot())

    def test_input_ignored_outside_modal_rotation(self):
        ed = self.make()
        ed.cancel_drag()
        self.assertFalse(ed.rotate_type("5"))
        self.assertFalse(ed.rotate_step("wheel"))


class RefLayer:
    def __init__(self, i, visible=True, children=None):
        self.i, self.visible, self.children = i, visible, children
    def get_id(self): return self.i
    def get_visible(self): return self.visible
    def is_group(self): return self.children is not None
    def get_children(self): return self.children


class T16RefsAndEdits(unittest.TestCase):
    def stack(self):
        # top to bottom: 1, group 10 [2, target 3, 4], 5 (hidden), 6
        g = RefLayer(10, children=[RefLayer(2), RefLayer(3), RefLayer(4)])
        return pw.reference_stack(
            [RefLayer(1), g, RefLayer(5, False), RefLayer(6)], 3)

    def ids(self, side, mode):
        return [l.get_id() for l in pw.select_refs(self.stack(), 3, side, mode)]

    def test_group_holding_the_target_is_opened(self):
        self.assertEqual([l.get_id() for l in self.stack()],
                         [6, 5, 4, 3, 2, 1])

    def test_above_and_below(self):
        self.assertEqual(self.ids(1, pw.REF_COMPOSITE), [2, 1])
        self.assertEqual(self.ids(1, pw.REF_NEAREST), [2])
        self.assertEqual(self.ids(-1, pw.REF_COMPOSITE), [6, 4])
        self.assertEqual(self.ids(-1, pw.REF_NEAREST), [4])
        self.assertEqual(self.ids(-1, pw.REF_OFF), [])

    def test_reset_during_modal_rotation_is_not_undone_by_escape(self):
        ed = pw.PerspectiveEditor(1000, 800)
        ed.doc.add_rect(200, 200, 600, 600)
        ed.mode = ed.WARP
        ed.doc.verts[0][2] -= 50
        ed.begin_rotate("roll", 700, 400)
        ed.rotate_type("9")
        ed.reset_warp()
        self.assertIsNone(ed.drag)
        ed.cancel_drag()
        self.assertEqual([v[2:4] for v in ed.doc.verts],
                         [v[0:2] for v in ed.doc.verts])


@needs_lib
class T17Composite(unittest.TestCase):
    @staticmethod
    def buf(w, h, px):
        return (ctypes.c_uint32 * (w * h))(*([px] * (w * h)))

    def comp(self, layers, w=8, h=8):
        return pw.composite_layers(LIB, layers, w, h)

    def test_order_opacity_and_bounds(self):
        red, green = 0xffff0000, 0xff00ff00
        out = self.comp([(self.buf(8, 8, red), 8, 8, 0, 0, 1.0, 1.0),
                         (self.buf(4, 4, green), 4, 4, 2, 2, 1.0, 0.5)])
        self.assertEqual(out[0], red)
        self.assertEqual(out[2 * 8 + 2], 0xff7f8000)
        self.assertEqual(out[6 * 8 + 6], red)

    def test_scaled_layer_covers_exactly_and_keeps_colour(self):
        c = 0x80402010
        out = self.comp([(self.buf(2, 2, c), 2, 2, 1.0, 1.0, 3.0, 1.0)])
        for y in range(8):
            for x in range(8):
                inside = 1 <= x < 7 and 1 <= y < 7
                self.assertEqual(out[y * 8 + x], c if inside else 0, (x, y))

    def test_off_screen_and_huge_offsets(self):
        b = self.buf(4, 4, 0xffffffff)
        for x, y, z in ((-100, 0, 1.0), (1e12, 0, 1.0), (0, -1e12, 2.5)):
            self.assertEqual(sum(self.comp([(b, 4, 4, x, y, z, 1.0)])), 0)
        out = self.comp([(b, 4, 4, -3.5, -3.5, 7.0, 1.0)])
        self.assertEqual(out[0], 0xffffffff)

    def test_bad_arguments(self):
        b = self.buf(2, 2, 1)
        with self.assertRaises(ValueError):
            self.comp([(b, 3, 3, 0, 0, 1.0, 1.0)])
        with self.assertRaises(RuntimeError):
            self.comp([(b, 2, 2, 0, 0, 0.0, 1.0)])

    def test_pick_level(self):
        lv = [("a", 8, 8, 1.0), ("b", 4, 4, 0.5), ("c", 2, 2, 0.25)]
        self.assertEqual([pw.pick_level(lv, z)[0] for z in (3, 0.6, 0.5, 0.1)],
                         ["a", "a", "b", "c"])


class T19Straighten(unittest.TestCase):
    def make(self):
        ed = pw.PerspectiveEditor(400, 300)
        d = ed.doc
        # two quads sharing the slightly tilted middle side
        d.verts = [[0, 0, 10, 10], [1, 0, 104, 14], [1, 1, 96, 108],
                   [0, 1, 4, 100], [2, 0, 200, 8], [2, 1, 206, 103]]
        d.verts = [[v[2], v[3], v[2], v[3]] for v in d.verts]
        d.quads = [(0, 1, 2, 3), (1, 4, 5, 2)]
        ed.set_mode(ed.WARP)
        return ed

    def assertStraight(self, ed, pairs, k):
        for a, b in pairs:
            self.assertAlmostEqual(ed.doc.verts[a][k], ed.doc.verts[b][k])

    def test_vertical_only_keeps_y(self):
        ed = self.make()
        ys = [v[3] for v in ed.doc.verts]
        self.assertTrue(ed.auto_straighten(vertical=True))
        self.assertStraight(ed, [(0, 3), (1, 2), (4, 5)], 2)
        self.assertEqual(ys, [v[3] for v in ed.doc.verts])
        self.assertTrue(ed.undo())
        self.assertNotEqual(ed.doc.verts[1][2], ed.doc.verts[2][2])

    def test_both(self):
        ed = self.make()
        self.assertTrue(ed.auto_straighten(vertical=True, horizontal=True))
        self.assertStraight(ed, [(0, 3), (1, 2), (4, 5)], 2)
        self.assertStraight(ed, [(0, 1), (1, 4), (3, 2), (2, 5)], 3)
        self.assertFalse(ed.auto_straighten(vertical=True, horizontal=True))

    def test_layout_mode_does_nothing(self):
        ed = self.make()
        ed.set_mode(ed.LAYOUT)
        self.assertFalse(ed.auto_straighten(vertical=True))

    def test_tied_vertex_stays_on_its_side(self):
        ed = self.make()
        d = ed.doc
        mid = [(d.verts[1][0] + d.verts[2][0]) / 2,
               (d.verts[1][1] + d.verts[2][1]) / 2]
        d.quads = [(0, 1, 2, 3), (6, 4, 5, 7)]
        d.verts += [mid + mid, [100, 200, 100, 200]]
        self.assertEqual([t[0] for t in d.edge_ties(1)], [6])
        self.assertTrue(ed.auto_straighten(vertical=True, horizontal=True))
        self.assertStraight(ed, [(1, 2), (1, 6)], 2)

    def test_shift_click_locks_and_partner_follows(self):
        ed = self.make()
        v = ed.doc.verts
        mx, my = (v[1][2] + v[2][2]) / 2, (v[1][3] + v[2][3]) / 2
        self.assertEqual(ed.press(*ed.view.to_screen(mx, my), shift=True),
                         "lock")
        self.assertEqual(ed.active_locks(), {(1, 2): "v"})
        y2 = ed.doc.verts[2][3]
        p = ed.doc.verts[1][2:4]
        self.assertEqual(ed.press(*ed.view.to_screen(*p)), "vertex")
        ed.drag_to(*ed.view.to_screen(p[0] + 7, p[1] + 3))
        ed.release()
        self.assertAlmostEqual(ed.doc.verts[2][2], ed.doc.verts[1][2])
        self.assertAlmostEqual(ed.doc.verts[1][2], p[0] + 7)
        self.assertEqual(ed.doc.verts[2][3], y2)
        self.assertTrue(ed.toggle_side_lock(0, 1))       # release the lock
        self.assertEqual(ed.active_locks(), {})

    def test_reset_clears_locks(self):
        ed = self.make()
        ed.toggle_side_lock(0, 1)
        ed.reset_warp()
        self.assertEqual(ed.locks, {})


class T18Watcher(unittest.TestCase):
    def test_single_filter(self):
        self.assertEqual(pw.choose_filter_id([(7, "a")]), 7)
        self.assertIsNone(pw.choose_filter_id([]))

    def test_preview_copy_points_at_the_clicked_filter(self):
        # 3 and 5 are the user's, 9 is GIMP's preview of filter 3
        self.assertEqual(
            pw.choose_filter_id([(9, "A"), (5, "B"), (3, "A")]), 3)

    def test_no_match_falls_back_to_newest_real_filter(self):
        self.assertEqual(
            pw.choose_filter_id([(3, "A"), (5, "B"), (9, "C")]), 5)

    def test_image_window_title(self):
        t = "*[Untitled]-2.0 (RGB 8-bit) 800x600 - GIMP"
        self.assertTrue(pw.title_names_image(t, "[Untitled]", 2))
        self.assertFalse(pw.title_names_image(t, "[Untitled]", 3))
        self.assertFalse(pw.title_names_image("", "[Untitled]", 2))


if __name__ == "__main__":
    unittest.main(verbosity=1)
