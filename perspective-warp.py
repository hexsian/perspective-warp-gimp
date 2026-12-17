#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Perspective Warp plugin for GIMP 3.2+ (hybrid GEGL + Python dialog).

A non-destructive perspective warp filter:
  - GEGL operation `custom:perspective-warp` does the pixel work and keeps
    the editor state in its `grid_json` property, so the filter is re-editable
    from the layer's fx list;
  - this plug-in provides the real editor window (mesh canvas with corner /
    edge pins), applies and updates the filter.

Mesh model matches the op: {"cols":N,"rows":M,"targets":[[col,row,x,y],...]}
with vertex positions in destination/image space. Default mesh is the image
rectangle (4 corners); extra pins warp locally around their cell.

The screen <-> image coordinate helpers below are pure Python (no GIMP
dependency) and are unit-tested by tests/test_perspective_warp.py.
"""

import array
import ctypes
import json
import math
import os
import sys
import traceback


# ---------------------------------------------------------------------------
# Native core loader (pure Python; used by the GIMP dialog to solve meshes)
# ---------------------------------------------------------------------------

PW_CORE_ABI = 5


def _core_candidate_paths():
    """Search order for the native perspective-warp core library."""
    cands = []
    for d in os.environ.get("GEGL_PATH", "").split(os.pathsep):
        if d:
            cands += [os.path.join(d, "perspective-warp.so"),
                      os.path.join(d, "libperspective-core.so"),
                      os.path.join(d, "perspective-warp.dll")]
    home = os.path.expanduser("~")
    cands.append(os.path.join(home, ".local", "share", "gegl-0.4",
                              "plug-ins", "perspective-warp.so"))
    if sys.platform == "win32":
        la = os.environ.get("LOCALAPPDATA", "")
        if la:
            cands.append(os.path.join(la, "gegl-0.4", "plug-ins",
                                      "perspective-warp.dll"))
    # Development fallback: meson build tree next to this file.
    here = os.path.dirname(os.path.abspath(__file__))
    for name in ("libperspective-core.so", "libperspective-core.dylib"):
        cands.append(os.path.join(here, "build", name))
    return cands


def _check_abi(lib, abi):
    """Return None when lib's ABI matches, else a human-readable error."""
    try:
        have = int(lib.pw_core_abi())
    except (AttributeError, OSError, TypeError, ctypes.ArgumentError):
        return "native core exports no pw_core_abi"
    if have != abi:
        return f"native core is outdated (ABI {have}, need {abi})"
    return None


class PwVec2(ctypes.Structure):
    _fields_ = [("x", ctypes.c_double), ("y", ctypes.c_double)]


def _declare_core_api(lib):
    """Declare argtypes/restype for the mesh API used by the dialog."""
    vp = ctypes.c_void_p
    lib.pw_mesh_new.restype = vp
    lib.pw_mesh_new.argtypes = [ctypes.c_int, ctypes.c_int,
                                ctypes.c_double, ctypes.c_double]
    lib.pw_mesh_pin_at.restype = ctypes.c_int
    lib.pw_mesh_pin_at.argtypes = [vp, ctypes.c_int, ctypes.c_int,
                                   ctypes.c_double, ctypes.c_double]
    lib.pw_mesh_seed_homography.restype = ctypes.c_int
    lib.pw_mesh_seed_homography.argtypes = [vp]
    lib.pw_mesh_solve.restype = ctypes.c_int
    lib.pw_mesh_solve.argtypes = [vp, ctypes.c_double]
    lib.pw_mesh_n.restype = ctypes.c_int
    lib.pw_mesh_n.argtypes = [vp]
    lib.pw_mesh_verts.restype = ctypes.POINTER(PwVec2)
    lib.pw_mesh_verts.argtypes = [vp, ctypes.POINTER(ctypes.c_int)]
    lib.pw_mesh_free.restype = None
    lib.pw_mesh_free.argtypes = [vp]
    lib.pw_render_preview.restype = ctypes.c_int
    lib.pw_render_preview.argtypes = [
        ctypes.POINTER(PwVec2), ctypes.c_int, ctypes.c_int,
        ctypes.c_double, ctypes.c_double,
        ctypes.POINTER(ctypes.c_float), ctypes.c_int, ctypes.c_int,
        ctypes.c_int, ctypes.c_int, ctypes.c_int,
        ctypes.POINTER(ctypes.c_uint32), ctypes.c_int]


def load_native_core(abi=PW_CORE_ABI, paths=None):
    """Load the native core; returns (lib, error).

    lib is a ctypes.CDLL with the mesh API declared, or None on failure.
    On ABI mismatch the error reads "native core is outdated (ABI x,
    need abi)"; when no candidate exists it is "native core not found".
    """
    for p in paths if paths is not None else _core_candidate_paths():
        if not os.path.exists(p):
            continue
        try:
            lib = ctypes.CDLL(p)
        except OSError:
            continue
        err = _check_abi(lib, abi)
        if err is not None:
            return None, err
        _declare_core_api(lib)
        return lib, None
    return None, "native core not found"


class NativeMesh:
    """Thin wrapper over the C mesh API; the dialog rebuilds per edit."""

    def __init__(self, lib, cols, rows, w, h):
        self._lib = lib
        self.cols, self.rows = cols, rows
        self.w, self.h = float(w), float(h)
        self._m = lib.pw_mesh_new(cols, rows, self.w, self.h)
        if not self._m:
            raise ValueError(f"pw_mesh_new({cols}, {rows}) failed")

    def pin_at(self, i, j, tx, ty):
        return self._lib.pw_mesh_pin_at(self._m, i, j, float(tx), float(ty)) == 0

    def seed_homography(self):
        return self._lib.pw_mesh_seed_homography(self._m) == 0

    def solve(self, stiffness=1.0):
        return self._lib.pw_mesh_solve(self._m, float(stiffness)) == 0

    def verts(self):
        n = ctypes.c_int(0)
        arr = self._lib.pw_mesh_verts(self._m, ctypes.byref(n))
        if not arr:
            return []
        return [(arr[k].x, arr[k].y) for k in range(n.value)]

    def render_preview(self, src_floats, src_w, src_h, out_w, out_h):
        """Render src_floats (row-major RGBA floats in [0,1]) through the
        mesh into an ARGB32 preview buffer; returns (rc, argb_bytes) holding
        out_w*out_h native-endian 0xAARRGGBB values (cairo image order)."""
        n = ctypes.c_int(0)
        verts = self._lib.pw_mesh_verts(self._m, ctypes.byref(n))
        src_f = (ctypes.c_float * len(src_floats))(*src_floats)
        dst = (ctypes.c_uint32 * (out_w * out_h))()
        rc = self._lib.pw_render_preview(verts, self.cols, self.rows,
                                         self.w, self.h, src_f, src_w, src_h,
                                         4, out_w, out_h, dst, out_w)
        return rc, bytes(dst)

    def free(self):
        if self._m:
            self._lib.pw_mesh_free(self._m)
            self._m = None


def solve_mesh(lib, cols, rows, w, h, targets, stiffness=1.0):
    """Solve one mesh (corner homography + Dirichlet pins).

    Returns the solved vertex list [(x, y), ...] in row-major order,
    or None when the core reports an error.
    """
    m = NativeMesh(lib, cols, rows, w, h)
    try:
        for (c, r, x, y) in targets:
            m.pin_at(c, r, float(x), float(y))
        if not m.seed_homography():
            return None
        if not m.solve(stiffness):
            return None
        return m.verts()
    finally:
        m.free()


# ---------------------------------------------------------------------------
# Pure coordinate math (no GIMP dependency; see tests/test_perspective_warp.py)
# ---------------------------------------------------------------------------

def screen_to_image(px, py, zoom, offx, offy):
    """Widget pixel -> image space (undo letterbox offset, then zoom)."""
    return (px - offx) / zoom, (py - offy) / zoom


def image_to_screen(wx, wy, zoom, offx, offy):
    """Image space -> widget pixel."""
    return offx + wx * zoom, offy + wy * zoom


def grid_cell(px, py, zoom, offx, offy, cols, rows, cw, ch):
    """Nearest mesh cell (col, row) for a widget position; unclamped."""
    wx, wy = screen_to_image(px, py, zoom, offx, offy)
    col = int(round(wx / (cw / max(1, cols))))
    row = int(round(wy / (ch / max(1, rows))))
    return col, row


def nearest_vertex(px, py, vertices, zoom, offx, offy, hit_r):
    """Nearest vertex within hit_r screen px; vertices are (col,row,wx,wy).

    Returns the vertex tuple or None.
    """
    best, bd = None, hit_r * hit_r
    for v in vertices:
        sx, sy = image_to_screen(v[2], v[3], zoom, offx, offy)
        d2 = (sx - px) ** 2 + (sy - py) ** 2
        if d2 <= bd:
            bd, best = d2, v
    return best


# ---------------------------------------------------------------------------
# GIMP-dependent part (guarded so plain python3 can import this module)
# ---------------------------------------------------------------------------

try:
    import gi
    gi.require_version("Gimp", "3.0")
    gi.require_version("GimpUi", "3.0")
    gi.require_version("Gtk", "3.0")
    gi.require_version("Gdk", "3.0")
    gi.require_version("Gegl", "0.4")

    from gi.repository import Gimp, GimpUi, Gtk, Gdk, GLib
    try:
        from gi.repository import Gegl
    except ImportError:
        Gegl = None

    try:
        import cairo
    except ImportError:
        from gi.repository import cairo

    _HAVE_GIMP = True
except Exception:  # no GIMP introspection data (unit tests, plain python)
    _HAVE_GIMP = False
    Gimp = GimpUi = Gtk = Gdk = GLib = cairo = Gegl = None


if _HAVE_GIMP:
    PLUG_IN_NAME = "perspective-warp"
    PLUG_IN_PROC = "plug-in-perspective-warp"
    GEGL_OP_NAME = "custom:perspective-warp"
    GEGL_OP_LABEL = "Perspective Warp"

    # -----------------------------------------------------------------------
    # Optional native solver (loaded lazily; the dialog works without it)
    # -----------------------------------------------------------------------

    _native_cache = {}

    # Preview rasterisation size (longest side): fast while dragging, sharp
    # when the button is released.
    PREVIEW_DRAG_LONG = 384
    PREVIEW_IDLE_LONG = 1024

    def native_core():
        if "lib" not in _native_cache:
            _native_cache["lib"], _native_cache["err"] = load_native_core()
            if _native_cache["lib"] is None and _native_cache["err"]:
                print(f"[perspective-warp] {_native_cache['err']}")
        return _native_cache["lib"]

    # -----------------------------------------------------------------------
    # Filter management helpers (mirror the mesh-warp plugin conventions)
    # -----------------------------------------------------------------------

    def _find_perspective_filter(drawable):
        """Return an existing perspective-warp filter on `drawable`, or None."""
        try:
            for filt in drawable.get_filters():
                if filt.get_operation_name() == GEGL_OP_NAME:
                    return filt
        except Exception:
            pass
        return None

    def _apply_filter(drawable, cols, rows, targets, image):
        """Create/update the op's filter with the given state and refresh."""
        w, h = drawable.get_width(), drawable.get_height()
        grid_json = json.dumps(
            {"cols": cols, "rows": rows, "targets": targets})

        try:
            image.undo_group_start()
        except Exception:
            pass
        try:
            filt = _find_perspective_filter(drawable)
            if filt is not None:
                try:
                    cfg = filt.get_config()
                    cfg.set_property("grid-json", grid_json)
                    filt.update()
                except Exception:
                    filt = None
            if filt is None:
                filt = Gimp.DrawableFilter.new(
                    drawable, GEGL_OP_NAME, GEGL_OP_LABEL)
                cfg = filt.get_config()
                cfg.set_property("grid-json", grid_json)
                drawable.append_filter(filt)
            drawable.update(0, 0, w, h)
        finally:
            try:
                image.undo_group_end()
            except Exception:
                pass
        return True

    # -----------------------------------------------------------------------
    # Editor dialog
    # -----------------------------------------------------------------------

    class PerspectiveWarpDialog(Gtk.Dialog):
        HANDLE_R = 6          # grab radius, screen px
        HIT_R = 12

        def __init__(self, image, drawable):
            # `image` is a Gimp.Image, not a Gtk.Window: set the transient
            # parent via GimpUi.window_set_transient() before run() instead.
            super().__init__(title="Perspective Warp")
            self.set_default_size(900, 700)
            self.image = image
            self.drawable = drawable
            self.cw, self.ch = drawable.get_width(), drawable.get_height()

            # mesh state
            try:
                existing = _find_perspective_filter(drawable)
                loaded = json.loads(existing.get_config().get_property("grid-json")) \
                    if existing else None
            except Exception:
                loaded = None
            if loaded and loaded.get("cols", 1) >= 2 and loaded.get("rows", 1) >= 2:
                self.cols = int(loaded["cols"])
                self.rows = int(loaded["rows"])
                self.targets = [(int(t[0]), int(t[1]), float(t[2]), float(t[3]))
                                for t in loaded["targets"]]
            else:
                self.cols, self.rows = 4, 3
                self.targets = [
                    (0, 0, 0.0, 0.0), (self.cols, 0, float(self.cw), 0.0),
                    (0, self.rows, 0.0, float(self.ch)),
                    (self.cols, self.rows, float(self.cw), float(self.ch)),
                ]

            # view transform (fit image into canvas, letterboxed)
            self.zoom = 1.0
            self.offx = self.offy = 0.0
            self._fit()

            # optional native mesh solver (None when the lib is missing)
            self._mesh_lib = native_core()
            self._solve_key = None
            self._solved = None
            self._mesh = None         # live NativeMesh used for the preview
            self._preview_surf = None  # cairo surface of the warped layer
            self._src_cache = {}       # (drawable, pw, ph) -> float source
            self._preview_long = self.PREVIEW_IDLE_LONG
            self._preview_key = None   # (id(mesh), long_side) of current surf
            self._preview_error_printed = False

            self.drag = None          # (col, row, x0, y0) while dragging
            self._undo = []
            self._redo = []

            area = Gtk.DrawingArea()
            area.set_can_focus(True)
            area.add_events(Gdk.EventMask.BUTTON_PRESS_MASK |
                            Gdk.EventMask.BUTTON_RELEASE_MASK |
                            Gdk.EventMask.POINTER_MOTION_MASK |
                            Gdk.EventMask.KEY_PRESS_MASK |
                            Gdk.EventMask.SCROLL_MASK)
            area.connect("draw", self.on_draw)
            area.connect("button-press-event", self.on_press)
            area.connect("button-release-event", self.on_release)
            area.connect("motion-notify-event", self.on_motion)
            area.connect("scroll-event", self.on_scroll)
            area.connect("key-press-event", self.on_key)
            self.area = area

            bar = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=8)
            for label, cb in (("Fit", self._fit), ("Reset", self._reset),
                              ("Undo", self._undo_one), ("Redo", self._redo_one)):
                b = Gtk.Button(label=label)
                b.connect("clicked", cb)
                bar.pack_start(b, False, False, 0)
            bar.pack_start(Gtk.Label(label="drag corners/edges · Ctrl+Z/Y · "
                                         "wheel zoom"), True, True, 0)

            content = self.get_content_area()
            content.set_spacing(6)
            content.pack_start(area, True, True, 0)
            content.pack_start(bar, False, False, 0)
            self.add_button("_Cancel", Gtk.ResponseType.CANCEL)
            self.add_button("_OK", Gtk.ResponseType.OK)
            self.show_all()
            self.area.grab_focus()

        # -- mesh helpers ------------------------------------------------------

        def _fit(self, *_):
            # scale so the whole image fits in the default viewport (letterboxed)
            vw, vh = 860, 620
            self.zoom = min(vw / max(1, self.cw), vh / max(1, self.ch))
            self.offx = (vw - self.cw * self.zoom) / 2
            self.offy = (vh - self.ch * self.zoom) / 2
            if hasattr(self, "area") and self.area is not None:
                self.area.queue_draw()

        def _reset(self, *_):
            self._push()
            self.targets = [
                (0, 0, 0.0, 0.0), (self.cols, 0, float(self.cw), 0.0),
                (0, self.rows, 0.0, float(self.ch)),
                (self.cols, self.rows, float(self.cw), float(self.ch)),
            ]
            self.queue_draw()

        def _push(self):
            """Record current mesh state for undo."""
            self._undo.append((self.cols, self.rows, list(self.targets)))
            if len(self._undo) > 64:
                self._undo.pop(0)
            self._redo.clear()

        def _undo_one(self, *_):
            if not self._undo:
                return
            st = self._undo.pop()
            self._redo.append((self.cols, self.rows, list(self.targets)))
            self.cols, self.rows, self.targets = st[0], st[1], st[2]
            self.queue_draw()

        def _redo_one(self, *_):
            if not self._redo:
                return
            st = self._redo.pop()
            self._undo.append((self.cols, self.rows, list(self.targets)))
            self.cols, self.rows, self.targets = st[0], st[1], st[2]
            self.queue_draw()

        def _ensure_solved(self):
            """Rebuild the solved mesh when targets changed since last solve."""
            key = (self.cols, self.rows, self.cw, self.ch,
                   tuple(sorted(self.targets)))
            if key == self._solve_key:
                return
            self._solve_key = key
            self._solved = None
            self._preview_surf = None
            if self._mesh is not None:
                self._mesh.free()
                self._mesh = None
            if (self._mesh_lib is not None and self.cols >= 2
                    and self.rows >= 2 and len(self.targets) >= 4):
                try:
                    m = NativeMesh(self._mesh_lib, self.cols, self.rows,
                                   self.cw, self.ch)
                    for (c, r, x, y) in self.targets:
                        m.pin_at(c, r, float(x), float(y))
                    if m.seed_homography() and m.solve():
                        self._mesh = m
                        self._solved = m.verts()
                        self._preview_key = None
                    else:
                        m.free()
                except Exception:
                    self._solved = None

        def _layer_source(self, pw, ph):
            """RGBA float source for the layer at preview size (pw, ph),
            cached per (drawable, pw, ph) so dragging only re-renders."""
            key = (self.drawable, pw, ph)
            if key in self._src_cache:
                return self._src_cache[key]
            bw = self.drawable.get_width()
            bh = self.drawable.get_height()
            if bw <= 0 or bh <= 0:
                return None
            buf = self.drawable.get_buffer()
            rect = Gegl.Rectangle(0, 0, bw, bh)
            scale = float(pw) / float(bw)
            sample = buf.get(rect, scale, "R'G'B'A float",
                             Gegl.AbyssPolicy.CLAMP)
            flat = array.array("f", sample.data)
            stride_f = max(1, sample.stride // 4)
            out = array.array("f")
            for r in range(ph):
                out.extend(flat[r * stride_f: r * stride_f + pw * 4])
            if len(out) != pw * ph * 4:
                return None
            if len(self._src_cache) >= 4:
                self._src_cache.pop(next(iter(self._src_cache)))
            self._src_cache[key] = out
            return out

        def _refresh_preview(self, mesh, long_side):
            """Rasterize the layer through the native core for the canvas."""
            try:
                bw = self.drawable.get_width()
                bh = self.drawable.get_height()
                if bw <= 0 or bh <= 0:
                    return
                scale = min(1.0, float(long_side) / max(bw, bh))
                pw = max(1, int(round(bw * scale)))
                ph = max(1, int(round(bh * scale)))
                src = self._layer_source(pw, ph)
                if src is None:
                    return
                rc, argb = mesh.render_preview(src, pw, ph, pw, ph)
                if rc == 0 and argb:
                    self._preview = bytearray(argb)
                    self._preview_surf = cairo.ImageSurface.create_for_data(
                        self._preview, cairo.FORMAT_ARGB32, pw, ph)
                    self._preview_key = (id(mesh), long_side)
            except Exception:
                if not self._preview_error_printed:
                    self._preview_error_printed = True
                    traceback.print_exc()
                self._preview_surf = None

        def _vertex(self, col, row):
            for t in self.targets:
                if t[0] == col and t[1] == row:
                    return t
            # default rest position for a non-pinned vertex
            x = col * self.cw / max(1, self.cols)
            y = row * self.ch / max(1, self.rows)
            return (col, row, x, y)

        def _vertices(self):
            out = []
            for j in range(self.rows + 1):
                for i in range(self.cols + 1):
                    t = self._vertex(i, j)
                    out.append((i, j, t[2], t[3]))
            return out

        def _hit_test(self, px, py):
            return nearest_vertex(px, py, self._vertices(),
                                  self.zoom, self.offx, self.offy, self.HIT_R)

        # -- events ------------------------------------------------------------

        def on_press(self, w, ev):
            if getattr(ev, "button", None) != 1:
                return True
            px, py = ev.x, ev.y
            hit = self._hit_test(px, py)
            if hit:
                col, row = hit[0], hit[1]
                # dragging an unpinned vertex auto-pins it at its rest spot
                if not any(v[0] == col and v[1] == row for v in self.targets):
                    self._push()
                    self.targets.append((col, row, hit[2], hit[3]))
                self.drag = (col, row, px, py)
            else:
                # add a pin where clicked (interior cells only; corners exist)
                col, row = grid_cell(px, py, self.zoom, self.offx, self.offy,
                                     self.cols, self.rows, self.cw, self.ch)
                col = max(1, min(self.cols - 1, col))
                row = max(1, min(self.rows - 1, row))
                wx, wy = screen_to_image(px, py, self.zoom, self.offx, self.offy)
                if not any(v[0] == col and v[1] == row for v in self.targets):
                    self._push()
                    self.targets.append((col, row, wx, wy))
            return True

        def on_motion(self, w, ev):
            if self.drag:
                col, row, _, _ = self.drag
                wx, wy = screen_to_image(ev.x, ev.y, self.zoom,
                                         self.offx, self.offy)
                for i, t in enumerate(self.targets):
                    if t[0] == col and t[1] == row:
                        self.targets[i] = (t[0], t[1], wx, wy)
                self._preview_long = self.PREVIEW_DRAG_LONG
                self._ensure_solved()
                self.queue_draw()
            return True

        def on_release(self, w, ev):
            self.drag = None
            self._preview_long = self.PREVIEW_IDLE_LONG
            self._preview_key = None  # re-render the released mesh sharply
            self.queue_draw()
            return True

        def on_scroll(self, w, ev):
            factor = 1.15 if ev.direction == Gdk.ScrollDirection.UP else 1 / 1.15
            self.zoom = max(0.05, min(20.0, self.zoom * factor))
            self.queue_draw()
            return True

        def on_key(self, w, ev):
            ctrl = bool(ev.state & Gdk.ModifierType.CONTROL_MASK)
            if ctrl and ev.keyval in (Gdk.KEY_z, Gdk.KEY_Z):
                self._undo_one()
            elif ctrl and ev.keyval in (Gdk.KEY_y, Gdk.KEY_Y):
                self._redo_one()
            elif ev.keyval == Gdk.KEY_Escape:
                self.response(Gtk.ResponseType.CANCEL)
            elif ev.keyval in (Gdk.KEY_Return, Gdk.KEY_KP_Enter):
                self.response(Gtk.ResponseType.OK)
            return True

        # -- painting -----------------------------------------------------------

        def on_draw(self, w, cr):
            self._ensure_solved()
            if (self._mesh is not None and
                    self._preview_key != (id(self._mesh), self._preview_long)):
                self._refresh_preview(self._mesh, self._preview_long)
            cr.set_source_rgb(0.16, 0.16, 0.18)
            cr.paint()
            cr.save()
            cr.translate(self.offx, self.offy)
            cr.scale(self.zoom, self.zoom)
            cr.set_source_rgb(0.25, 0.27, 0.3)
            cr.rectangle(0, 0, self.cw, self.ch)
            cr.fill()

            # image border (rest rectangle)
            cr.set_source_rgb(0.45, 0.5, 0.55)
            cr.set_line_width(max(1.0 / self.zoom, 1))
            cr.rectangle(0, 0, self.cw, self.ch)
            cr.stroke()

            # native preview of the warped layer (under the mesh overlay)
            if self._preview_surf is not None:
                pw = self._preview_surf.get_width()
                ph = self._preview_surf.get_height()
                if pw > 0 and ph > 0:
                    cr.save()
                    cr.scale(self.cw / pw, self.ch / ph)
                    cr.set_source_surface(self._preview_surf, 0, 0)
                    cr.paint()
                    cr.restore()

            # mesh grid: rows then columns through every vertex position
            # (the native-solved mesh when available, else rest positions)
            s = self._solved

            def pos(i, j):
                if s is not None:
                    return s[j * (self.cols + 1) + i]
                t = self._vertex(i, j)
                return (t[2], t[3])

            cr.set_source_rgb(0.65, 0.8, 0.9)
            cr.set_line_width(max(0.8 / self.zoom, 0.5))
            for j in range(self.rows + 1):
                for i in range(self.cols):
                    a, b = pos(i, j), pos(i + 1, j)
                    cr.move_to(a[0], a[1])
                    cr.line_to(b[0], b[1])
            for i in range(self.cols + 1):
                for j in range(self.rows):
                    a, b = pos(i, j), pos(i, j + 1)
                    cr.move_to(a[0], a[1])
                    cr.line_to(b[0], b[1])
            cr.stroke()

            # vertices: corners orange, explicitly pinned interior red,
            # free solved positions light grey
            pinned = {(t[0], t[1]) for t in self.targets}
            for j in range(self.rows + 1):
                for i in range(self.cols + 1):
                    corner = (i in (0, self.cols)) or (j in (0, self.rows))
                    r = 5.0 / self.zoom if corner else 4.0 / self.zoom
                    if corner:
                        cr.set_source_rgb(0.95, 0.65, 0.2)
                    elif (i, j) in pinned:
                        cr.set_source_rgb(0.95, 0.35, 0.3)
                    else:
                        cr.set_source_rgb(0.75, 0.78, 0.8)
                    x, y = pos(i, j)
                    cr.arc(x, y,
                          r * (1.4 if (self.drag and self.drag[:2] == (i, j)) else 1.0),
                          0, 6.283)
                    cr.fill()
            cr.restore()

        # -- apply ---------------------------------------------------------------

        def apply(self):
            cols, rows = max(2, self.cols), max(2, self.rows)
            targets = [(c, r, round(x, 2), round(y, 2)) for c, r, x, y in self.targets]
            # ensure the four corners are present so the op has a valid PH grid
            have = {(t[0], t[1]) for t in targets}
            for (c, r) in ((0, 0), (cols, 0), (0, rows), (cols, rows)):
                if (c, r) not in have:
                    x = c * self.cw / cols
                    y = r * self.ch / rows
                    targets.append((c, r, x, y))
            _apply_filter(self.drawable, cols, rows, targets, self.image)

    # -----------------------------------------------------------------------
    # Plugin entry point
    # -----------------------------------------------------------------------

    class PerspectiveWarpPlugin(Gimp.PlugIn):
        def do_set_i18n(self, procname):
            return True, None, None

        def do_query_procedures(self):
            return [PLUG_IN_PROC]

        def do_create_procedure(self, name):
            proc = Gimp.ImageProcedure.new(
                self, name, Gimp.PDBProcType.PLUGIN, self.run, None)
            proc.set_image_types("RGB*, GRAY*")
            proc.set_menu_label("_Perspective Warp...")
            proc.add_menu_path("<Image>/Filters/Deform")
            proc.set_sensitivity_mask(
                Gimp.ProcedureSensitivityMask.DRAWABLE |
                Gimp.ProcedureSensitivityMask.DRAWABLES)
            proc.set_documentation(
                "Non-destructive perspective warp with an interactive mesh.",
                "Drag the corner and edge pins to set a perspective; the warp is "
                "stored as a layer effect and stays re-editable in the fx list.",
                name)
            return proc

        def run(self, procedure, run_mode, image, drawables, config, data):
            if run_mode == Gimp.RunMode.NONINTERACTIVE:
                return procedure.new_return_values(Gimp.PDBStatusType.CANCEL, None)
            if len(drawables) != 1 or not isinstance(drawables[0], Gimp.Drawable):
                return procedure.new_return_values(Gimp.PDBStatusType.CANCEL, None)

            try:
                GimpUi.init(PLUG_IN_NAME)
            except Exception:
                traceback.print_exc()

            dialog = PerspectiveWarpDialog(image, drawables[0])
            # Gimp.Image is not a Gtk.Window; attach the transient parent the
            # GimpUi way (mesh-warp convention) before running the dialog.
            try:
                GimpUi.window_set_transient(dialog)
            except Exception:
                traceback.print_exc()
            resp = dialog.run()
            ok = (resp == Gtk.ResponseType.OK)
            try:
                if ok:
                    dialog.apply()
            except Exception as e:
                traceback.print_exc()
                Gimp.message(f"Perspective Warp apply error: {e}")
            dialog.destroy()
            return procedure.new_return_values(
                Gimp.PDBStatusType.SUCCESS if ok else Gimp.PDBStatusType.CANCEL,
                None)


    if __name__ == "__main__":
        Gimp.main(PerspectiveWarpPlugin.__gtype__, sys.argv)