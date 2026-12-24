#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Perspective Warp plug-in for GIMP 3.2+ (GEGL op + Python editor).

Photoshop-style Perspective Warp:
  * Layout mode: draw one or more quads on the image (sharing corners snaps
    them together); every quad is one homography.
  * Warp mode: drag corners / edge midpoints / the whole quad; the image
    inside each quad is re-projected, everything outside is untouched.

The pixel work is done by the GEGL op ``custom:perspective-warp`` (same
native core, loaded here through ctypes only for the live preview).  The
editor state is stored in the op's ``grid-json`` property (v2):

    {"v":2,"verts":[[sx,sy,dx,dy],...],"quads":[[a,b,c,d],...]}

Quads list their corners TL,TR,BR,BL as vertex ids; later quads draw on top.

Everything above the "GIMP / GTK" section is pure Python (no gi import) and
is covered by test_pw_fixes.py.
"""

import array
import ctypes
import gc
import json
import math
import os
import sys
import time
import traceback

# Native core loader
PW_CORE_ABI = 9
PwPoint = ctypes.c_double * 2


class PwQuad(ctypes.Structure):
    """Mirror of the core's PwQuad: s[4], d[4] corners + solved Hinv."""
    _fields_ = [("s", PwPoint * 4), ("d", PwPoint * 4),
                ("Hinv", ctypes.c_double * 9), ("ok", ctypes.c_int),
                ("vacate", ctypes.c_int)]


class PwLayer(ctypes.Structure):
    _fields_ = [("px", ctypes.POINTER(ctypes.c_uint32)),
                ("w", ctypes.c_int32), ("h", ctypes.c_int32),
                ("x", ctypes.c_double), ("y", ctypes.c_double),
                ("zoom", ctypes.c_double), ("opacity", ctypes.c_double)]


def composite_layers(lib, layers, out_w, out_h):
    """layers: bottom-to-top (buf, w, h, x, y, zoom, opacity) with buf a
    ctypes uint32 array of premultiplied ARGB32 -> ctypes array out_w*out_h."""
    arr = (PwLayer * max(1, len(layers)))()
    for d, (buf, w, h, x, y, zoom, opacity) in zip(arr, layers):
        if len(buf) < w * h:
            raise ValueError("layer buffer too small")
        d.px = ctypes.cast(buf, ctypes.POINTER(ctypes.c_uint32))
        d.w, d.h, d.x, d.y, d.zoom, d.opacity = w, h, x, y, zoom, opacity
    out = (ctypes.c_uint32 * (out_w * out_h))()
    rc = lib.pw_composite_layers(arr, len(layers), out, out_w, out_h, out_w)
    if rc != 0:
        raise RuntimeError(f"pw_composite_layers failed ({rc})")
    return out


def pick_level(levels, zoom):
    """levels: [(buf, w, h, px_per_image_px)], finest first.  The coarsest one
    that still has a source pixel per screen pixel."""
    best = levels[0]
    for lv in levels[1:]:
        if lv[3] < zoom:
            break
        best = lv
    return best


def _declare_core_api(lib):
    c_int, c_dbl = ctypes.c_int, ctypes.c_double
    pf = ctypes.POINTER(ctypes.c_float)
    pq = ctypes.POINTER(PwQuad)
    lib.pw_core_abi.restype = c_int
    lib.pw_core_abi.argtypes = []
    lib.pw_quad_prepare.restype = c_int
    lib.pw_quad_prepare.argtypes = [pq]
    lib.pw_quads_required_source.restype = c_int
    lib.pw_quads_required_source.argtypes = (
        [pq, c_int] + [c_int] * 6 + [ctypes.POINTER(c_int)] * 4)
    lib.pw_quads_warp_row.restype = c_int
    lib.pw_quads_warp_row.argtypes = (
        [pq, c_int, c_dbl, c_dbl, pf] + [c_int] * 11 + [pf])
    lib.pw_downscale_float.restype = c_int
    lib.pw_downscale_float.argtypes = [pf, c_int, c_int, c_int, pf, c_int, c_int]
    lib.pw_quads_render_preview.restype = c_int
    lib.pw_quads_render_preview.argtypes = (
        [pq, c_int, c_dbl, c_dbl, pf] + [c_int] * 5
        + [ctypes.POINTER(ctypes.c_uint32), c_int])
    lib.pw_quads_render_view_ex.restype = c_int
    lib.pw_quads_render_view_ex.argtypes = (
        [pq, c_int, pf, c_int, c_int, c_int, c_dbl, c_dbl, c_dbl,
         c_dbl, c_dbl, c_dbl, c_int, c_int, c_int,
         ctypes.POINTER(ctypes.c_uint32), c_int, c_dbl, c_dbl])
    lib.pw_composite_layers.restype = c_int
    lib.pw_composite_layers.argtypes = (
        [ctypes.POINTER(PwLayer), c_int, ctypes.POINTER(ctypes.c_uint32)]
        + [c_int] * 3)
    lib.pw_quads_render_view.restype = c_int
    lib.pw_quads_render_view.argtypes = (
        [pq, c_int, pf, c_int, c_int, c_int, c_dbl, c_dbl, c_dbl,
         c_dbl, c_dbl, c_dbl, c_int, c_int, c_int,
         ctypes.POINTER(ctypes.c_uint32), c_int])


def _core_candidate_paths():
    """Where the native core may live: perspective-warp.so (the single
    GEGL op + core module) or, for development, libperspective-core.so."""
    here = os.path.dirname(os.path.abspath(__file__))
    if sys.platform == "win32":
        names = ["perspective-warp.dll", "perspective-core.dll"]
    elif sys.platform == "darwin":
        names = ["perspective-warp.so", "perspective-warp.dylib",
                 "libperspective-core.dylib"]
    else:
        names = ["perspective-warp.so", "libperspective-warp.so",
                 "libperspective-core.so"]
    dirs = [here, os.path.join(here, "build")]
    for d in os.environ.get("PERSPECTIVE_WARP_LIB", "").split(os.pathsep):
        if d:
            dirs.insert(0, d)
    for d in os.environ.get("GEGL_PATH", "").split(os.pathsep):
        if d:
            dirs.append(d)
    data = os.environ.get("XDG_DATA_HOME", "")    # Flatpak / Snap
    if data:
        dirs.append(os.path.join(data, "gegl-0.4", "plug-ins"))
    home = os.path.expanduser("~")
    dirs += [os.path.join(home, ".local", "share", "gegl-0.4", "plug-ins"),
             os.path.join(home, ".local", "lib"),
             "/usr/local/lib", "/usr/lib", "/usr/lib64",
             "/usr/lib/x86_64-linux-gnu"]
    la = os.environ.get("LOCALAPPDATA", "")
    if la:
        dirs.append(os.path.join(la, "gegl-0.4", "plug-ins"))
    return [os.path.join(d, n) for d in dirs for n in names]


def _add_dll_dirs(path):
    """Windows (Python >= 3.8) no longer searches PATH for the dependencies of
    a DLL loaded through ctypes: add the DLL's own folder, the folder of the
    running interpreter (GIMP's bin, where gegl/glib live) and PATH entries."""
    if sys.platform != "win32" or not hasattr(os, "add_dll_directory"):
        return
    dirs = [os.path.dirname(os.path.abspath(path)),
            os.path.dirname(os.path.abspath(sys.executable))]
    dirs += [d for d in os.environ.get("PATH", "").split(os.pathsep) if d]
    for d in dirs:
        if os.path.isdir(d):
            try:
                os.add_dll_directory(d)
            except OSError:
                pass


def load_native_core(abi=PW_CORE_ABI, paths=None):
    """Return (lib, error). error is None on success."""
    failures = []
    for p in (paths if paths is not None else _core_candidate_paths()):
        if not os.path.exists(p):
            continue
        _add_dll_dirs(p)
        try:
            lib = ctypes.CDLL(p)
        except OSError as e:
            failures.append(f"{p}: {e}")
            continue
        try:
            have = int(lib.pw_core_abi())
        except (AttributeError, OSError, TypeError):
            return None, "native core exports no pw_core_abi"
        if have != abi:
            return None, f"native core is outdated (ABI {have}, need {abi})"
        _declare_core_api(lib)
        return lib, None
    if failures:
        return None, "native core could not be loaded: " + "; ".join(failures)
    return None, "native core not found"


# Geometry helpers
def quad_is_convex(pts):
    """True when the 4 points form a strictly convex, non-degenerate quad."""
    signs = []
    for i in range(4):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % 4]
        x2, y2 = pts[(i + 2) % 4]
        c = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0)
        if abs(c) < 1e-9:
            return False
        signs.append(c > 0)
    return all(signs) or not any(signs)


def point_in_quad(px, py, pts):
    if len(pts) != 4 or not quad_is_convex(pts):
        return False
    s = None
    for i in range(4):
        ax, ay = pts[i]
        bx, by = pts[(i + 1) % 4]
        c = (bx - ax) * (py - ay) - (by - ay) * (px - ax)
        if abs(c) < 1e-12:
            continue            # on the edge counts as inside
        here = c > 0
        if s is None:
            s = here
        elif here != s:
            return False
    return True


def quad_area(pts):
    a = 0.0
    for i in range(4):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % 4]
        a += x0 * y1 - x1 * y0
    return a / 2.0


def homography_from_corners(pts):
    """3x3 homography (row-major, 9 floats) mapping the unit square
    (0,0),(1,0),(1,1),(0,1) onto the 4 corners TL,TR,BR,BL; None if
    degenerate (Heckbert's closed form)."""
    (x0, y0), (x1, y1), (x2, y2), (x3, y3) = pts
    dx1, dx2, dx3 = x1 - x2, x3 - x2, x0 - x1 + x2 - x3
    dy1, dy2, dy3 = y1 - y2, y3 - y2, y0 - y1 + y2 - y3
    if abs(dx3) < 1e-12 and abs(dy3) < 1e-12:
        return [x1 - x0, x2 - x1, x0, y1 - y0, y2 - y1, y0, 0.0, 0.0, 1.0]
    den = dx1 * dy2 - dx2 * dy1
    if abs(den) < 1e-12:
        return None
    g = (dx3 * dy2 - dx2 * dy3) / den
    h = (dx1 * dy3 - dx3 * dy1) / den
    return [x1 - x0 + g * x1, x3 - x0 + h * x3, x0,
            y1 - y0 + g * y1, y3 - y0 + h * y3, y0,
            g, h, 1.0]


def _apply_h(H, u, v):
    w = H[6] * u + H[7] * v + H[8]
    if abs(w) < 1e-12:
        return None
    return ((H[0] * u + H[1] * v + H[2]) / w,
            (H[3] * u + H[4] * v + H[5]) / w)


def quad_grid_lines(pts, div=4):
    """Display grid inside a quad: segments ((x0,y0),(x1,y1)) that are the
    image of a uniform div x div grid of the unit square (perspective-aware;
    straight lines stay straight under a homography)."""
    H = homography_from_corners(pts)
    if H is None:
        return []
    segs = []
    for i in range(1, div):
        t = i / div
        for a, b in (((t, 0.0), (t, 1.0)), ((0.0, t), (1.0, t))):
            p, q = _apply_h(H, *a), _apply_h(H, *b)
            if p and q:
                segs.append((p, q))
    return segs


# Quad document
class QuadDoc:
    """Quads sharing vertices.  verts[i] = [sx, sy, dx, dy]."""

    def __init__(self, w=0.0, h=0.0):
        self.w = float(w)
        self.h = float(h)
        self.verts = []
        self.quads = []          # (a, b, c, d) vertex ids, TL,TR,BR,BL
        self.selected = None

    # -- accessors --
    def src_quad(self, q):
        return [tuple(self.verts[k][:2]) for k in self.quads[q]]

    def dst_quad(self, q):
        return [tuple(self.verts[k][2:]) for k in self.quads[q]]

    def quads_using(self, vid):
        return [i for i, q in enumerate(self.quads) if vid in q]

    def is_warped(self, vid):
        v = self.verts[vid]
        return abs(v[0] - v[2]) > 1e-9 or abs(v[1] - v[3]) > 1e-9

    # -- snapshots --
    def snapshot(self):
        return ([v[:] for v in self.verts], list(self.quads), self.selected)

    def restore(self, snap):
        self.verts = [v[:] for v in snap[0]]
        self.quads = list(snap[1])
        self.selected = snap[2]

    # -- validation --
    def _valid(self, vids=None):
        for qi, q in enumerate(self.quads):
            if len(set(q)) != 4:
                return False
            if vids is not None and not any(v in vids for v in q):
                continue
            if not quad_is_convex(self.src_quad(qi)):
                return False
            if not quad_is_convex(self.dst_quad(qi)):
                return False
        return True

    TIE_TOL = 0.5     # image px: a vertex this close to an edge is "on" it

    @staticmethod
    def _edge_param(P, a, b, v, i0):
        """(t, dist) of vertex v projected on edge a-b using coords at i0."""
        ax, ay = P[a][i0], P[a][i0 + 1]
        dx, dy = P[b][i0] - ax, P[b][i0 + 1] - ay
        l2 = dx * dx + dy * dy
        if l2 < 1e-12:
            return None
        px, py = P[v][i0] - ax, P[v][i0 + 1] - ay
        t = (px * dx + py * dy) / l2
        return t, abs(px * dy - py * dx) / math.sqrt(l2)

    def edge_ties(self, side):
        """Vertices lying on the interior of another quad's edge:
        [(v, a, b, t)].  Such a vertex follows the edge when its end points
        move, so quads drawn against an edge stay glued to it."""
        i0 = 2 * side
        used = sorted({v for q in self.quads for v in q})
        ties, seen = [], set()
        for q in self.quads:
            for e in range(4):
                a, b = q[e], q[(e + 1) % 4]
                for v in used:
                    if v in q or v in seen:
                        continue
                    r = self._edge_param(self.verts, a, b, v, i0)
                    if r is None or not (1e-3 < r[0] < 1 - 1e-3) \
                            or r[1] > self.TIE_TOL:
                        continue
                    if side == 1:       # must also be tied in the source
                        r0 = self._edge_param(self.verts, a, b, v, 0)
                        if r0 is None or r0[1] > self.TIE_TOL:
                            continue
                    ties.append((v, a, b, r[0]))
                    seen.add(v)
        return ties

    def nearest_edge_point(self, x, y, r, exclude_quads=()):
        """Closest point on any quad's SOURCE edge within r image px, as
        (a, b, t) or None; edges of exclude_quads are ignored."""
        best, bd = None, r
        for qi, q in enumerate(self.quads):
            if qi in exclude_quads:
                continue
            for e in range(4):
                a, b = q[e], q[(e + 1) % 4]
                ax, ay = self.verts[a][0], self.verts[a][1]
                dx, dy = self.verts[b][0] - ax, self.verts[b][1] - ay
                l2 = dx * dx + dy * dy
                if l2 < 1e-12:
                    continue
                t = max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / l2))
                d = math.hypot(ax + t * dx - x, ay + t * dy - y)
                if d <= bd:
                    best, bd = (a, b, t), d
        return best

    def _lerp(self, a, b, t, i0):
        return (self.verts[a][i0] + t * (self.verts[b][i0] - self.verts[a][i0]),
                self.verts[a][i0 + 1] + t * (self.verts[b][i0 + 1]
                                              - self.verts[a][i0 + 1]))

    def attach_to_edge(self, vid, a, b, t):
        """Put vertex vid on edge a-b at parameter t, in BOTH source and
        destination (so the junction is seamless even on a warped edge)."""
        old = list(self.verts[vid])
        sx, sy = self._lerp(a, b, t, 0)
        dx, dy = self._lerp(a, b, t, 2)
        self.verts[vid] = [sx, sy, dx, dy]
        if self._valid({vid}):
            return True
        self.verts[vid] = old
        return False

    def _set_one(self, v, side, x, y, carry):
        r = list(self.verts[v])
        if side == 0:
            carried = carry and not self.is_warped(v)
            r[0], r[1] = float(x), float(y)
            if carried:
                r[2], r[3] = float(x), float(y)
        else:
            r[2], r[3] = float(x), float(y)
        self.verts[v] = r

    def _try_set(self, side, changes, carry=False, follow=True):
        """Atomically set src (side 0) or dst (side 1) of several vertices.
        With carry, an unwarped vertex (dst == src) drags its dst along.
        With follow, vertices tied to an edge whose end points move slide
        along it.  Reverts and returns False when any affected quad would
        stop being convex."""
        ties = self.edge_ties(side) if follow else []
        old = {v: list(self.verts[v]) for v in changes}
        for v, (x, y) in changes.items():
            self._set_one(v, side, x, y, carry)
        induced = {}
        for (v, a, b, t) in ties:
            if v not in changes and (a in changes or b in changes):
                induced[v] = self._lerp(a, b, t, 2 * side)
        for v, (x, y) in induced.items():
            old[v] = list(self.verts[v])
            self._set_one(v, side, x, y, carry)
        if self._valid(set(changes) | set(induced)):
            return True
        for v, r in old.items():
            self.verts[v] = r
        return False

    def move_vertex_src(self, vid, x, y):
        return self._try_set(0, {vid: (x, y)}, carry=True)

    def move_vertex_dst(self, vid, x, y):
        return self._try_set(1, {vid: (x, y)})

    def set_dst(self, changes):
        return self._try_set(1, changes)

    def move_edge_dst(self, qi, edge, dx, dy):
        """Translate both end vertices of an edge by (dx, dy) from their
        CURRENT dst (callers pass an absolute-from-start delta via
        set_dst when dragging; this is the one-shot form)."""
        a = self.quads[qi][edge]
        b = self.quads[qi][(edge + 1) % 4]
        ch = {v: (self.verts[v][2] + dx, self.verts[v][3] + dy) for v in (a, b)}
        return self._try_set(1, ch)

    def translate_quad_dst(self, qi, dx, dy):
        ch = {v: (self.verts[v][2] + dx, self.verts[v][3] + dy)
              for v in self.quads[qi]}
        return self._try_set(1, ch)

    # -- straight (vertical / horizontal) sides --
    STRAIGHT_TOL = 0.01       # image px

    def side_orientation(self, a, b):
        """'v' or 'h': which of the two the warped side a-b is closer to."""
        dx = self.verts[b][2] - self.verts[a][2]
        dy = self.verts[b][3] - self.verts[a][3]
        return "v" if abs(dx) <= abs(dy) else "h"

    def sides(self):
        """Every quad side once, as sorted vertex pairs."""
        return sorted({tuple(sorted((q[e], q[(e + 1) % 4])))
                       for q in self.quads for e in range(4)})

    def straighten(self, sides):
        """Make sides [(a, b, 'v' | 'h')] exactly vertical / horizontal in the
        destination.  Vertices joined by such sides get the mean x (vertical)
        or y (horizontal), so shared corners stay shared, and vertices tied to
        a side stay on it.  False when a quad would stop being convex."""
        ties = self.edge_ties(1)
        wanted = {(min(a, b), max(a, b), o) for a, b, o in sides}
        changes, fixed = {}, set()
        for k, o in ((0, "v"), (1, "h")):
            parent = {}

            def find(v):
                while parent.setdefault(v, v) != v:
                    v = parent[v]
                return v

            for a, b, oo in wanted:
                if oo == o:
                    parent[find(a)] = find(b)
            for v, a, b, _t in ties:
                if (min(a, b), max(a, b), o) in wanted:
                    parent[find(v)] = find(a)
            groups = {}
            for v in list(parent):
                groups.setdefault(find(v), []).append(v)
            for members in groups.values():
                mean = sum(self.verts[v][2 + k] for v in members) / len(members)
                for v in members:
                    changes.setdefault(v, list(self.verts[v][2:4]))[k] = mean
                    fixed.add((v, k))
        for v, a, b, t in ties:
            if a not in changes and b not in changes:
                continue
            pa = changes.get(a, self.verts[a][2:4])
            pb = changes.get(b, self.verts[b][2:4])
            pos = changes.setdefault(v, list(self.verts[v][2:4]))
            for k in (0, 1):
                if (v, k) not in fixed:
                    pos[k] = pa[k] + t * (pb[k] - pa[k])
        if not changes:
            return False
        return self._try_set(1, {v: tuple(p) for v, p in changes.items()},
                             follow=False)

    # -- structure edits --
    def nearest_vertex_src(self, x, y, r, exclude=()):
        best, bd = None, r * r
        used = {v for q in self.quads for v in q}
        for i in used:
            if i in exclude:
                continue
            d = (self.verts[i][0] - x) ** 2 + (self.verts[i][1] - y) ** 2
            if d <= bd:
                best, bd = i, d
        return best

    def plan_rect(self, x0, y0, x1, y1, snap_r=0.0, edges=True, share=False):
        """Where the 4 corners of a new rectangle would land after snapping:
        [{"pt": (x, y), "vid": id|None, "edge": (a, b, t)|None}, ...] in
        TL,TR,BR,BL order.  Pure query (used for the live rubber band)."""
        x0, x1 = sorted((x0, x1))
        y0, y1 = sorted((y0, y1))
        plan, used = [], set()
        for (x, y) in ((x0, y0), (x1, y0), (x1, y1), (x0, y1)):
            vid, edge, pt = None, None, (x, y)
            if snap_r > 0:
                vid = self.nearest_vertex_src(x, y, snap_r, exclude=used)
                if vid is not None:
                    used.add(vid)
                    pt = (self.verts[vid][0], self.verts[vid][1])
                elif edges:
                    edge = self.nearest_edge_point(x, y, snap_r)
                    if edge is not None:
                        pt = self._lerp(edge[0], edge[1], edge[2], 0)
            plan.append({"pt": pt, "vid": vid, "edge": edge, "aligned": False})
        if edges and snap_r > 0:
            aligned = self._align_rect_sides(plan, snap_r)
            if share:
                self._share_edge_ends(plan, aligned)
        return plan

    def _share_edge_ends(self, plan, aligned):
        """After a side was put ON an existing edge E, make the borders of
        the two quads out of the SAME vertices: an end point of E that lies
        strictly inside the new side replaces that side's nearer corner, so
        the new quad uses E's vertex instead of creating its own corner next
        to it (and E's vertex no longer sits in the middle of a longer
        edge).  aligned = [(i, j, a, b)]: side corners i, j snapped to edge
        a-b."""
        for (i, j, a, b) in aligned:
            ax, ay = self.verts[a][0], self.verts[a][1]
            ex, ey = self.verts[b][0] - ax, self.verts[b][1] - ay
            l2 = ex * ex + ey * ey
            if l2 < 1e-12:
                continue
            ci, cj = plan[i], plan[j]
            ui = ((ci["pt"][0] - ax) * ex + (ci["pt"][1] - ay) * ey) / l2
            uj = ((cj["pt"][0] - ax) * ex + (cj["pt"][1] - ay) * ey) / l2
            lo_c, hi_c = (ci, cj) if ui <= uj else (cj, ci)
            lo, hi = min(ui, uj), max(ui, uj)
            for vid, u, corner in ((a, 0.0, lo_c), (b, 1.0, hi_c)):
                if not (lo + 1e-9 < u < hi - 1e-9):
                    continue                         # end point not inside
                if corner["vid"] is not None or corner["edge"] is not None:
                    continue
                if any(c["vid"] == vid for c in plan):
                    continue
                corner["vid"] = vid
                corner["pt"] = (self.verts[vid][0], self.verts[vid][1])

    ALIGN_MAX_DEG = 12.0      # a side is "parallel" to an edge within this

    def _align_rect_sides(self, plan, r):
        """Edge-to-edge snap for a new rectangle.  A side that is nearly
        parallel to, overlaps, and lies within r image px of an existing
        quad's edge is moved ONTO that edge's line (its two corners slide
        along the rectangle's own axis), so the quads share a border even
        when the new corners are not near the other edge's span.  Corners
        already snapped to a vertex/edge stay where they are."""
        sin_max = math.sin(math.radians(self.ALIGN_MAX_DEG))
        records = []
        # (corner i, corner j, unit axis the corners may move along)
        for i, j, n in ((0, 1, (0.0, 1.0)), (1, 2, (1.0, 0.0)),
                        (2, 3, (0.0, 1.0)), (3, 0, (1.0, 0.0))):
            ci, cj = plan[i], plan[j]
            fixed = [c for c in (ci, cj)
                     if c["vid"] is not None or c["edge"] is not None]
            if len(fixed) == 2:
                continue
            P = [ci["pt"], cj["pt"]]
            sx, sy = P[1][0] - P[0][0], P[1][1] - P[0][1]
            sl = math.hypot(sx, sy)
            if sl < 1e-9:
                continue
            best = None
            for q in self.quads:
                for e in range(4):
                    a, b = q[e], q[(e + 1) % 4]
                    ax, ay = self.verts[a][0], self.verts[a][1]
                    ex, ey = self.verts[b][0] - ax, self.verts[b][1] - ay
                    el = math.hypot(ex, ey)
                    if el < 1e-9:
                        continue
                    if abs(sx * ey - sy * ex) > sin_max * sl * el:
                        continue                          # not parallel
                    den = n[0] * ey - n[1] * ex           # cross(n, edge dir)
                    if abs(den) < 1e-9:
                        continue
                    moved, us, ok, cost = [], [], True, 0.0
                    for c in (ci, cj):
                        px, py = c["pt"]
                        lam = ((ax - px) * ey - (ay - py) * ex) / den
                        if c in fixed:
                            if abs(lam) > 0.5:            # fixed corner off E
                                ok = False
                                break
                            moved.append(c["pt"])
                        else:
                            if abs(lam) > r:
                                ok = False
                                break
                            moved.append((px + n[0] * lam, py + n[1] * lam))
                            cost += abs(lam)
                        us.append(((moved[-1][0] - ax) * ex
                                   + (moved[-1][1] - ay) * ey) / (el * el))
                    if not ok:
                        continue
                    lo, hi = max(min(us), 0.0), min(max(us), 1.0)
                    overlap = (hi - lo) * el
                    if overlap < max(2.0, 0.2 * min(sl, el)):
                        continue                          # side misses E
                    key = (cost, -overlap)
                    if best is None or key < best[0]:
                        best = (key, moved, (a, b))
            if best is not None:
                for c, pt in zip((ci, cj), best[1]):
                    if c not in fixed:
                        c["pt"] = pt
                        c["aligned"] = True
                records.append((i, j) + best[2])
        return records

    def add_rect(self, x0, y0, x1, y1, snap_r=0.0, edges=True, share=False):
        """New quad.  Each corner within snap_r (image px) of an existing
        vertex reuses it; otherwise a corner within snap_r of an existing
        quad's edge is put ON that edge (and stays tied to it).  Returns the
        new quad index, or None (nothing changed) if the result would not be
        a valid convex quad."""
        if abs(x1 - x0) < 1e-6 or abs(y1 - y0) < 1e-6:
            return None
        snap = self.snapshot()
        ids, attach = [], []
        for c in self.plan_rect(x0, y0, x1, y1, snap_r, edges, share):
            vid = c["vid"]
            if vid is None:
                x, y = c["pt"]
                self.verts.append([float(x), float(y), float(x), float(y)])
                vid = len(self.verts) - 1
                if c["edge"] is not None:
                    attach.append((vid,) + c["edge"])
            ids.append(vid)
        self.quads.append(tuple(ids))
        ok = self._valid(set(ids))
        for (vid, a, b, t) in attach:
            if ok:
                ok = self.attach_to_edge(vid, a, b, t)
        if not ok:
            self.restore(snap)
            if share:                      # keep the snapping, drop sharing
                return self.add_rect(x0, y0, x1, y1, snap_r, edges, False)
            if snap_r <= 0:
                return None
            return self.add_rect(x0, y0, x1, y1, 0.0, edges)
        self.selected = len(self.quads) - 1
        return self.selected

    def whole_image(self):
        return self.add_rect(0, 0, self.w, self.h)

    def delete_selected(self):
        if self.selected is None or not (0 <= self.selected < len(self.quads)):
            return False
        del self.quads[self.selected]
        used = sorted({v for q in self.quads for v in q})
        remap = {old: new for new, old in enumerate(used)}
        self.quads = [tuple(remap[v] for v in q) for q in self.quads]
        self.verts = [self.verts[o] for o in used]
        self.selected = (min(self.selected, len(self.quads) - 1)
                         if self.quads else None)
        return True

    def merge_vertices(self, keep, drop):
        """Make two corners one shared vertex (keep's position wins).
        Returns the {old_id: new_id} map, or None when the merge would make
        an invalid quad (the document is left untouched)."""
        if keep == drop:
            return {i: i for i in range(len(self.verts))}
        snap = self.snapshot()
        self.quads = [tuple(keep if v == drop else v for v in q)
                      for q in self.quads]
        remap = {}
        for i in range(len(self.verts)):
            if i == drop:
                continue
            remap[i] = i if i < drop else i - 1
        remap[drop] = remap[keep]
        del self.verts[drop]
        self.quads = [tuple(remap[v] for v in q) for q in self.quads]
        if not self._valid():
            self.restore(snap)
            return None
        return remap

    def _share_quad(self, a, b):
        return any(a in q and b in q for q in self.quads)

    def merge_nearby(self, r):
        """Merge every pair of corners (of DIFFERENT quads) whose layout
        positions are closer than r image px into one shared vertex, nearest
        pair first.  Warped corners are only merged when their destinations
        coincide too, and a merge that would make an invalid quad is skipped.
        Returns the number of merges done."""
        done, bad = 0, set()
        r2 = r * r
        while True:
            used = sorted({v for q in self.quads for v in q})
            best = None
            for ia, a in enumerate(used):
                va = self.verts[a]
                for b in used[ia + 1:]:
                    if (a, b) in bad or self._share_quad(a, b):
                        continue
                    vb = self.verts[b]
                    d2 = (va[0] - vb[0]) ** 2 + (va[1] - vb[1]) ** 2
                    if d2 > r2 or (best is not None and d2 >= best[0]):
                        continue
                    if (self.is_warped(a) or self.is_warped(b)) and (
                            abs(va[2] - vb[2]) > 1e-6
                            or abs(va[3] - vb[3]) > 1e-6):
                        continue
                    best = (d2, a, b)
            if best is None:
                return done
            _, a, b = best
            if self.merge_vertices(a, b) is None:
                bad.add((a, b))
            else:
                done += 1
                bad.clear()                 # ids were renumbered

    def reset_warp(self):
        for v in self.verts:
            v[2], v[3] = v[0], v[1]

    def dst_bounds(self):
        """(x0, y0, x1, y1) of all destination corners, or None."""
        used = {v for q in self.quads for v in q}
        if not used:
            return None
        xs = [self.verts[v][2] for v in used]
        ys = [self.verts[v][3] for v in used]
        return min(xs), min(ys), max(xs), max(ys)

    def expanded_rect(self, pad=2.0, max_side=30000, max_px=150e6):
        """Integer image rect (x0, y0, x1, y1) that holds the layer AND every
        warped quad: where "Auto-expand" grows the layer to.  Capped so a
        runaway warp cannot ask for an absurd canvas."""
        x0, y0, x1, y1 = 0, 0, int(round(self.w)), int(round(self.h))
        b = self.dst_bounds()
        if b is not None:
            x0 = min(x0, int(math.floor(b[0] - pad)))
            y0 = min(y0, int(math.floor(b[1] - pad)))
            x1 = max(x1, int(math.ceil(b[2] + pad)))
            y1 = max(y1, int(math.ceil(b[3] + pad)))
        W, H = int(round(self.w)), int(round(self.h))
        ml, mt, mr, mb = -x0, -y0, x1 - W, y1 - H     # margins around layer
        while (W + ml + mr > max_side or H + mt + mb > max_side
               or (W + ml + mr) * (H + mt + mb) > max_px):
            if ml == mt == mr == mb == 0:
                break
            ml, mt, mr, mb = ml // 2, mt // 2, mr // 2, mb // 2
        x0, y0, x1, y1 = -ml, -mt, W + mr, H + mb
        return x0, y0, x1, y1

    def shift(self, dx, dy, w=None, h=None):
        """Translate every vertex (source AND destination) and optionally set
        a new canvas size: used after the layer was grown up/left."""
        for v in self.verts:
            v[0] += dx; v[1] += dy; v[2] += dx; v[3] += dy
        if w is not None:
            self.w = float(w)
        if h is not None:
            self.h = float(h)

    # -- JSON --
    def to_json(self):
        return {"v": 2, "w": round(self.w), "h": round(self.h), "vac": 1,
                "verts": [[round(x, 3) for x in v] for v in self.verts],
                "quads": [list(q) for q in self.quads]}

    def to_json_str(self):
        return json.dumps(self.to_json(), separators=(",", ":"))

    @classmethod
    def from_json(cls, blob):
        if isinstance(blob, str):
            try:
                blob = json.loads(blob)
            except ValueError:
                return None
        if not isinstance(blob, dict) or blob.get("v") != 2:
            return None
        verts, quads = blob.get("verts"), blob.get("quads")
        if not isinstance(verts, list) or not isinstance(quads, list):
            return None
        doc = cls(blob.get("w", 0), blob.get("h", 0))
        for v in verts:
            if not isinstance(v, (list, tuple)) or len(v) != 4:
                return None
            try:
                row = [float(x) for x in v]
            except (TypeError, ValueError):
                return None
            if not all(math.isfinite(x) for x in row):
                return None
            doc.verts.append(row)
        for q in quads:
            if (not isinstance(q, (list, tuple)) or len(q) != 4
                    or any(not isinstance(i, int) or isinstance(i, bool)
                           or i < 0 or i >= len(doc.verts) for i in q)):
                return None
            doc.quads.append(tuple(q))
        return doc


def make_pwquads(lib, doc):
    """ctypes PwQuad array for the valid quads of doc -> (array, count)."""
    items = []
    for qi in range(len(doc.quads)):
        q = PwQuad()
        q.vacate = 1            # source area -> transparent, seamless borders
        for k, (sx, sy) in enumerate(doc.src_quad(qi)):
            q.s[k][0], q.s[k][1] = sx, sy
        for k, (dx, dy) in enumerate(doc.dst_quad(qi)):
            q.d[k][0], q.d[k][1] = dx, dy
        if lib.pw_quad_prepare(ctypes.byref(q)) == 0 and q.ok:
            items.append(q)
    arr = (PwQuad * max(1, len(items)))(*items) if items else (PwQuad * 1)()
    return arr, len(items)


def render_preview(lib, doc, src_floats, src_w, src_h, warped=True,
                   channels=4):
    """ARGB32-premultiplied preview (ctypes uint32 array, stride src_w).
    src_floats: float32 buffer (array('f') or ctypes) of src_w*src_h*4.
    warped=False renders the plain image (Layout view)."""
    n_px = src_w * src_h
    if len(src_floats) < n_px * channels:
        raise ValueError("source buffer too small")
    if isinstance(src_floats, array.array):
        src_ptr = (ctypes.c_float * len(src_floats)).from_buffer(src_floats)
    else:
        src_ptr = src_floats
    out = (ctypes.c_uint32 * n_px)()
    if warped and doc.quads:
        arr, n = make_pwquads(lib, doc)
    else:
        arr, n = (PwQuad * 1)(), 0
    rc = lib.pw_quads_render_preview(arr, n, doc.w, doc.h, src_ptr,
                                     src_w, src_h, channels,
                                     src_w, src_h, out, src_w)
    if rc != 0:
        raise RuntimeError(f"pw_quads_render_preview failed ({rc})")
    return out


def render_view(lib, doc, src_floats, src_w, src_h, ssc, src_x0, src_y0,
                view_x, view_y, vs, out_w, out_h, cubic=False, warped=True,
                channels=4):
    """Render the visible region at SCREEN resolution (ARGB32 premultiplied,
    stride out_w).  Output pixel (ox, oy) covers the image point
    (view_x + (ox+.5)/vs, view_y + (oy+.5)/vs).  src_floats is a
    src_w x src_h image at scale ssc (source px per image px) whose top-left
    pixel sits at (src_x0, src_y0) in that scaled space."""
    if len(src_floats) < src_w * src_h * channels:
        raise ValueError("source buffer too small")
    if isinstance(src_floats, array.array):
        src_ptr = (ctypes.c_float * len(src_floats)).from_buffer(src_floats)
    else:
        src_ptr = src_floats
    out = (ctypes.c_uint32 * (out_w * out_h))()
    if warped and doc.quads:
        arr, n = make_pwquads(lib, doc)
    else:
        arr, n = (PwQuad * 1)(), 0
    rc = lib.pw_quads_render_view_ex(
        arr, n, src_ptr, src_w, src_h, channels,
        float(src_x0), float(src_y0), float(ssc),
        float(view_x), float(view_y), float(vs),
        1 if cubic else 0, out_w, out_h, out, out_w,
        float(doc.w), float(doc.h))
    del src_ptr
    if rc != 0:
        raise RuntimeError(f"pw_quads_render_view failed ({rc})")
    return out


# View + editor state machine
class View:
    def __init__(self, zoom=1.0, offx=0.0, offy=0.0):
        self.zoom, self.offx, self.offy = zoom, offx, offy

    def to_screen(self, x, y):
        return self.offx + x * self.zoom, self.offy + y * self.zoom

    def to_image(self, sx, sy):
        return (sx - self.offx) / self.zoom, (sy - self.offy) / self.zoom

    def fit(self, w, h, cw, ch, margin=0.94):
        self.zoom = max(1e-3, min(cw / max(w, 1), ch / max(h, 1)) * margin)
        self.offx = (cw - w * self.zoom) / 2.0
        self.offy = (ch - h * self.zoom) / 2.0

    def zoom_at(self, sx, sy, factor):
        ix, iy = self.to_image(sx, sy)
        self.zoom = min(64.0, max(0.02, self.zoom * factor))
        self.offx = sx - ix * self.zoom
        self.offy = sy - iy * self.zoom


HIT_PX = 8.0       # hit radius in SCREEN pixels
SIDE_HIT_PX = 5.0  # Layout: grab a quad SIDE within this many screen px
SNAP_PX = 12.0     # default snap radius (corners AND edges), SCREEN pixels
SNAP_PX_MIN, SNAP_PX_MAX = 2.0, 40.0
CLICK_PX = 4.0     # a press-release closer than this is a click, not a drag


REF_OFF, REF_NEAREST, REF_COMPOSITE = 0, 1, 2
REF_LABELS = ("Off", "Nearest", "Composite")
REF_CAP = 4096          # long side of a cached reference-layer composite


def _holds(layer, target_id):
    return layer.is_group() and any(
        c.get_id() == target_id or _holds(c, target_id)
        for c in layer.get_children())


def reference_stack(layers, target_id):
    """layers: siblings top-to-bottom (GIMP order).  -> bottom-to-top list;
    a group that contains the target is opened, other groups stay one item."""
    out = []
    for layer in reversed(list(layers)):
        if layer.get_id() != target_id and _holds(layer, target_id):
            out.extend(reference_stack(layer.get_children(), target_id))
        else:
            out.append(layer)
    return out


def select_refs(stack, target_id, side, mode):
    """Visible layers above (side +1) or below (-1) the target, bottom-most
    first; REF_NEAREST keeps only the one next to it."""
    ids = [layer.get_id() for layer in stack]
    if mode == REF_OFF or target_id not in ids:
        return []
    i = ids.index(target_id)
    cand = [l for l in (stack[i + 1:] if side > 0 else stack[:i])
            if l.get_visible()]
    if mode == REF_NEAREST:
        cand = cand[:1] if side > 0 else cand[-1:]
    return cand


GIZ_COLORS = {"X": (0.93, 0.27, 0.35), "Y": (0.55, 0.86, 0.17),
              "Z": (0.27, 0.55, 1.0)}
GIZ_R = 34.0           # navigation gizmo radius (screen px)
GIZ_MARGIN = 58.0      # its centre, from the canvas' top-right corner
IDENT = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
# Blender-style axes in the screen frame (x right, y DOWN, z toward viewer):
# X to the right, Z up, Y pointing away from the viewer.
AXIS_BASE = {"X": (1.0, 0.0, 0.0), "Y": (0.0, 0.0, -1.0), "Z": (0.0, -1.0, 0.0)}


def mat_mul(A, B):
    return tuple(tuple(sum(A[i][k] * B[k][j] for k in range(3))
                       for j in range(3)) for i in range(3))


def mat_vec(M, v):
    return tuple(sum(M[i][k] * v[k] for k in range(3)) for i in range(3))


def mat_T(M):
    return tuple(tuple(M[j][i] for j in range(3)) for i in range(3))


def rot_axis(k, ang):
    """Rodrigues: rotation by ang about the unit vector k."""
    c, s_ = math.cos(ang), math.sin(ang)
    x, y, z = k
    t = 1 - c
    return ((t * x * x + c, t * x * y - s_ * z, t * x * z + s_ * y),
            (t * x * y + s_ * z, t * y * y + c, t * y * z - s_ * x),
            (t * x * z - s_ * y, t * y * z + s_ * x, t * z * z + c))


def mat_axis_angle(M):
    """(unit axis, angle) of a rotation matrix."""
    tr = M[0][0] + M[1][1] + M[2][2]
    ang = math.acos(max(-1.0, min(1.0, (tr - 1.0) / 2.0)))
    if ang < 1e-9:
        return (0.0, 0.0, 1.0), 0.0
    if math.pi - ang < 1e-6:                     # half turn: from the diagonal
        x = math.sqrt(max(0.0, (M[0][0] + 1) / 2))
        y = math.sqrt(max(0.0, (M[1][1] + 1) / 2))
        z = math.sqrt(max(0.0, (M[2][2] + 1) / 2))
        if x >= y and x >= z:
            y = math.copysign(y, M[0][1]); z = math.copysign(z, M[0][2])
        elif y >= z:
            x = math.copysign(x, M[0][1]); z = math.copysign(z, M[1][2])
        else:
            x = math.copysign(x, M[0][2]); y = math.copysign(y, M[1][2])
        n = math.sqrt(x * x + y * y + z * z) or 1.0
        return (x / n, y / n, z / n), ang
    k = (M[2][1] - M[1][2], M[0][2] - M[2][0], M[1][0] - M[0][1])
    n = 2 * math.sin(ang)
    return (k[0] / n, k[1] / n, k[2] / n), ang


def solve_homography(src, dst):
    """3x3 H (list of rows, H[2][2] = 1) with dst ~ H src for 4 point pairs,
    or None when degenerate.  Plain Gaussian elimination."""
    A = []
    for (x, y), (u, v) in zip(src, dst):
        A.append([x, y, 1, 0, 0, 0, -u * x, -u * y, u])
        A.append([0, 0, 0, x, y, 1, -v * x, -v * y, v])
    for c in range(8):
        piv = max(range(c, 8), key=lambda r: abs(A[r][c]))
        if abs(A[piv][c]) < 1e-12:
            return None
        A[c], A[piv] = A[piv], A[c]
        for r in range(8):
            if r != c:
                f = A[r][c] / A[c][c]
                if f:
                    A[r] = [a - f * b for a, b in zip(A[r], A[c])]
    h = [A[i][8] / A[i][i] for i in range(8)]
    return [h[0:3], h[3:6], [h[6], h[7], 1.0]]


def estimate_orientation(src, dst, f):
    """Rotation (screen frame) that turned the plane quad `src` into `dst`
    under the same pinhole model the rotations use (principal point = the
    image of the source centre, focal length f).  Identity for a pure
    translation/scale; IDENT when the quad is degenerate."""
    cs = (sum(p[0] for p in src) / 4.0, sum(p[1] for p in src) / 4.0)
    H = solve_homography(src, dst)
    if H is None:
        return IDENT
    w = H[2][0] * cs[0] + H[2][1] * cs[1] + H[2][2]
    if abs(w) < 1e-12:
        return IDENT
    cd = ((H[0][0] * cs[0] + H[0][1] * cs[1] + H[0][2]) / w,
          (H[1][0] * cs[0] + H[1][1] * cs[1] + H[1][2]) / w)
    # H' = T(-cd) * H * T(cs)
    T1 = ((1, 0, cs[0]), (0, 1, cs[1]), (0, 0, 1))
    T2 = ((1, 0, -cd[0]), (0, 1, -cd[1]), (0, 0, 1))
    Hc = mat_mul(T2, mat_mul(tuple(map(tuple, H)), T1))
    k = f / Hc[2][2] if abs(Hc[2][2]) > 1e-12 else 0.0
    if k == 0.0:
        return IDENT
    h1 = (Hc[0][0] * k / f, Hc[1][0] * k / f, -Hc[2][0] * k)
    h2 = (Hc[0][1] * k / f, Hc[1][1] * k / f, -Hc[2][1] * k)
    n1 = math.sqrt(sum(c * c for c in h1))
    if n1 < 1e-12:
        return IDENT
    r1 = tuple(c / n1 for c in h1)
    d = sum(h2[i] * r1[i] for i in range(3))
    r2 = tuple(h2[i] - d * r1[i] for i in range(3))
    n2 = math.sqrt(sum(c * c for c in r2))
    if n2 < 1e-12:
        return IDENT
    r2 = tuple(c / n2 for c in r2)
    r3 = (r1[1] * r2[2] - r1[2] * r2[1], r1[2] * r2[0] - r1[0] * r2[2],
          r1[0] * r2[1] - r1[1] * r2[0])
    return ((r1[0], r2[0], r3[0]), (r1[1], r2[1], r3[1]), (r1[2], r2[2], r3[2]))


def view_orientation(axis, sign):
    """Orientation (screen frame) that turns the object so its +/-axis points
    at the viewer, like clicking that axis on Blender's gizmo: Z stays up for
    X/Y views, Y is up for Z views."""
    a = tuple(sign * c for c in AXIS_BASE[axis])
    u = AXIS_BASE["Y" if axis == "Z" else "Z"]
    d = sum(u[i] * a[i] for i in range(3))
    u = tuple(u[i] - d * a[i] for i in range(3))
    n = math.sqrt(sum(c * c for c in u))
    u = tuple(c / n for c in u)
    r = tuple(-(u[1] * a[2] - u[2] * a[1]) if i == 0 else
              -(u[2] * a[0] - u[0] * a[2]) if i == 1 else
              -(u[0] * a[1] - u[1] * a[0]) for i in range(3))
    F = ((r[0], u[0], a[0]), (r[1], u[1], a[1]), (r[2], u[2], a[2]))
    T = ((1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0))
    return mat_mul(T, mat_T(F))


class PerspectiveEditor:
    """Pure state machine behind the canvas (all pointer args in widget
    pixels).  Layout edits source corners; Warp edits destination corners."""

    LAYOUT, WARP = "layout", "warp"

    def __init__(self, w, h, doc=None, view=None):
        self.doc = doc if doc is not None else QuadDoc(w, h)
        self.doc.w, self.doc.h = float(w), float(h)
        self.view = view or View()
        self.mode = self.LAYOUT
        self.undo_stack, self.redo_stack = [], []
        self.drag = None
        self._press_snap = None
        self.auto_merge = True    # merge nearby corners after each Layout edit
        self.snap_px = SNAP_PX     # snap distance in screen px (adjustable)
        self.snap_edges = True     # snap/attach corners onto other quads' edges
        self.auto_expand = True    # grow the layer to hold the warped result
        self.axis_lock = None      # Shift+X/Y/Z: moves stay in the plane _|_ axis
        self._orient_cache = (None, IDENT)
        self.view_w = 0            # canvas width in px (gizmo is top-right)
        self.locks = {}            # Shift+click: {(a, b): 'v' | 'h'}
        self._lock_quads = ()      # quads the lock indices refer to

    # -- mode / history --
    def set_mode(self, mode):
        if mode not in (self.LAYOUT, self.WARP):
            raise ValueError(mode)
        self.cancel_drag()
        self.mode = mode

    def push_undo(self, snap=None):
        self.undo_stack.append(snap if snap is not None else self.doc.snapshot())
        del self.undo_stack[:-100]
        self.redo_stack.clear()

    def undo(self):
        if not self.undo_stack:
            return False
        self.cancel_drag()
        self.redo_stack.append(self.doc.snapshot())
        self.doc.restore(self.undo_stack.pop())
        return True

    def redo(self):
        if not self.redo_stack:
            return False
        self.cancel_drag()
        self.undo_stack.append(self.doc.snapshot())
        self.doc.restore(self.redo_stack.pop())
        return True

    def set_snap_px(self, px):
        self.snap_px = max(SNAP_PX_MIN, min(SNAP_PX_MAX, float(px)))

    def _snap_r(self):
        """Snap radius in IMAGE px (the setting is in screen px)."""
        return self.snap_px / self.view.zoom

    def _merge_radius(self):
        return self._snap_r()

    def merge_nearby(self):
        """Merge all corners that are within the snap radius now (undoable).
        Returns True when something changed."""
        snap = self.doc.snapshot()
        if self.doc.merge_nearby(self._merge_radius()) == 0:
            return False
        self.push_undo(snap)
        return True

    def add_whole_image(self):
        self.cancel_drag()                 # e.g. a running modal rotation
        snap = self.doc.snapshot()
        if self.doc.whole_image() is None:
            return False
        if self.auto_merge:
            self.doc.merge_nearby(self._merge_radius())
        self.push_undo(snap)
        return True

    def reset_warp(self):
        self.cancel_drag()
        snap = self.doc.snapshot()
        self.doc.reset_warp()
        self.locks = {}
        if self.doc.snapshot()[0] != snap[0]:
            self.push_undo(snap)
            return True
        return False

    def delete_selected(self):
        self.cancel_drag()
        snap = self.doc.snapshot()
        if self.doc.delete_selected():
            self.push_undo(snap)
            return True
        return False

    # -- straighten / locked sides --
    def active_locks(self):
        """Locks that still hold.  A side that is no longer straight (undo,
        rotation, reset) or a changed quad list makes a lock inactive."""
        d = self.doc
        if tuple(d.quads) != self._lock_quads:
            return {}
        return {(a, b): o for (a, b), o in self.locks.items()
                if abs(d.verts[a][2 if o == "v" else 3]
                       - d.verts[b][2 if o == "v" else 3])
                <= d.STRAIGHT_TOL}

    def auto_straighten(self, vertical=False, horizontal=False):
        """Warp: straighten all near-vertical and/or near-horizontal sides."""
        if self.mode != self.WARP:
            return False
        self.cancel_drag()
        doc = self.doc
        want = {o for o, on in (("v", vertical), ("h", horizontal)) if on}
        sides = [(a, b, o) for a, b in doc.sides()
                 for o in (doc.side_orientation(a, b),) if o in want]
        sides += [(a, b, o) for (a, b), o in self.active_locks().items()]
        snap = doc.snapshot()
        if not doc.straighten(sides) or doc.verts == snap[0]:
            return False
        self.push_undo(snap)
        return True

    def toggle_side_lock(self, qi, e):
        """Shift+click a side: straighten it and keep it straight while its
        corners are dragged; click again to release."""
        doc = self.doc
        a, b = sorted((doc.quads[qi][e], doc.quads[qi][(e + 1) % 4]))
        locks = self.active_locks()
        if (a, b) in locks:
            del locks[(a, b)]
        else:
            o = doc.side_orientation(a, b)
            snap = doc.snapshot()
            sides = [(i, j, k) for (i, j), k in locks.items()] + [(a, b, o)]
            if not doc.straighten(sides):
                return False
            if doc.verts != snap[0]:
                self.push_undo(snap)
            locks[(a, b)] = o
        self.locks, self._lock_quads = locks, tuple(doc.quads)
        return True

    def _apply_locks(self, locks, changes):
        """Extend a destination move so locked sides stay straight: whatever
        is joined to a moved corner by a vertical (horizontal) lock takes its
        x (y)."""
        out = {v: list(p) for v, p in changes.items()}
        for k, o in ((0, "v"), (1, "h")):
            todo = list(changes)
            done = set(todo)
            while todo:
                v = todo.pop()
                for (a, b), oo in locks.items():
                    if oo != o or v not in (a, b):
                        continue
                    w = b if v == a else a
                    if w not in done:
                        done.add(w)
                        todo.append(w)
                        out.setdefault(
                            w, list(self.doc.verts[w][2:4]))[k] = out[v][k]
        return {v: tuple(p) for v, p in out.items()}

    # -- hit testing --
    def _side(self):
        return 0 if self.mode == self.LAYOUT else 2

    def _quad_pts(self, qi):
        return (self.doc.src_quad(qi) if self.mode == self.LAYOUT
                else self.doc.dst_quad(qi))

    def _dist_px(self, x, y, px, py):
        sx, sy = self.view.to_screen(px, py)
        return math.hypot(sx - x, sy - y)

    def hit_vertex(self, sx, sy, max_px=HIT_PX):
        """Vertex id under the pointer (nearest within max_px) or None."""
        i0 = self._side()
        best, bd = None, max_px
        for v in sorted({v for q in self.doc.quads for v in q}):
            d = self._dist_px(sx, sy, self.doc.verts[v][i0],
                              self.doc.verts[v][i0 + 1])
            if d <= bd:
                best, bd = v, d
        return best

    def hit_edge_mid(self, sx, sy, max_px=HIT_PX):
        """(quad, edge) whose midpoint is under the pointer, else None;
        the selected quad wins ties."""
        order = list(range(len(self.doc.quads)))[::-1]
        if self.doc.selected in order:
            order.remove(self.doc.selected)
            order.insert(0, self.doc.selected)
        best, bd = None, max_px
        for qi in order:
            p = self._quad_pts(qi)
            for e in range(4):
                mx = (p[e][0] + p[(e + 1) % 4][0]) / 2
                my = (p[e][1] + p[(e + 1) % 4][1]) / 2
                d = self._dist_px(sx, sy, mx, my)
                if d < bd - 1e-9:
                    best, bd = (qi, e), d
        return best

    def hit_edge(self, sx, sy, max_px=HIT_PX):
        """(quad, edge) whose SIDE passes within max_px of the pointer (screen
        px); the selected quad wins ties, then the topmost one."""
        order = list(range(len(self.doc.quads)))[::-1]
        if self.doc.selected in order:
            order.remove(self.doc.selected)
            order.insert(0, self.doc.selected)
        best, bd = None, max_px
        for qi in order:
            p = [self.view.to_screen(x, y) for x, y in self._quad_pts(qi)]
            for e in range(4):
                (ax, ay), (bx, by) = p[e], p[(e + 1) % 4]
                ex, ey = bx - ax, by - ay
                l2 = ex * ex + ey * ey
                t = 0.0 if l2 < 1e-12 else max(0.0, min(1.0, (
                    (sx - ax) * ex + (sy - ay) * ey) / l2))
                d = math.hypot(sx - (ax + t * ex), sy - (ay + t * ey))
                if d < bd - 1e-9:
                    best, bd = (qi, e), d
        return best

    def quad_at(self, sx, sy):
        x, y = self.view.to_image(sx, sy)
        for qi in range(len(self.doc.quads) - 1, -1, -1):
            if point_in_quad(x, y, self._quad_pts(qi)):
                return qi
        return None

    # -- navigation gizmo (Warp, top-right) --
    @property
    def orient(self):
        """Current 3-D orientation of the warp, read from its geometry (so it
        follows ANY edit: rotation, corner drags, undo ...)."""
        doc = self.doc
        if not doc.quads:
            return IDENT
        qi = doc.selected if doc.selected is not None and \
            doc.selected < len(doc.quads) else None
        if qi is None:
            qi = self._big_quad_cache(doc)
        src = doc.src_quad(qi)
        key = (qi, tuple(src), tuple(doc.dst_quad(qi)), len(doc.verts))
        if self._orient_cache[0] == key:
            return self._orient_cache[1]
        used = {v for q in doc.quads for v in q}
        xs = [doc.verts[v][0] for v in used]
        ys = [doc.verts[v][1] for v in used]
        diag = max(1.0, math.hypot(max(xs) - min(xs), max(ys) - min(ys)))
        M = estimate_orientation(src, doc.dst_quad(qi), 2.5 * diag)
        self._orient_cache = (key, M)
        return M

    def _big_quad_cache(self, doc):
        """Index of the quad with the largest source area (cached: the
        source grid does not change while warping)."""
        k = (len(doc.quads), len(doc.verts), tuple(doc.quads[:1]))
        c = getattr(self, "_big_cache", None)
        if c is None or c[0] != k:
            c = (k, max(range(len(doc.quads)), key=lambda i: abs(
                quad_area(doc.src_quad(i)))))
            self._big_cache = c
        return c[1]

    def toggle_axis_lock(self, axis):
        """Shift+X / Y / Z: moves stay in the plane perpendicular to that
        axis (the axis itself is ignored); same key again clears it."""
        self.axis_lock = None if self.axis_lock == axis else axis
        return self.axis_lock

    def lock_delta(self, dx, dy):
        """Project a pointer move onto the screen span of the two axes of the
        locked plane (least squares; the ignored axis cannot be moved on)."""
        if self.axis_lock is None:
            return dx, dy
        O = self.orient
        vs = []
        for ax in "XYZ":
            if ax != self.axis_lock:
                v = mat_vec(O, AXIS_BASE[ax])
                vs.append((v[0], v[1]))
        (a1, b1), (a2, b2) = vs
        n11, n12, n22 = a1 * a1 + b1 * b1, a1 * a2 + b1 * b2, a2 * a2 + b2 * b2
        r1, r2 = a1 * dx + b1 * dy, a2 * dx + b2 * dy
        det = n11 * n22 - n12 * n12
        if det > 1e-6 * max(1e-12, n11 * n22):
            u = (r1 * n22 - r2 * n12) / det
            w = (n11 * r2 - n12 * r1) / det
            return u * a1 + w * a2, u * b1 + w * b2
        v, n = ((a1, b1), n11) if n11 >= n22 else ((a2, b2), n22)
        if n < 1e-12:
            return 0.0, 0.0
        t = (v[0] * dx + v[1] * dy) / n
        return t * v[0], t * v[1]

    def gizmo_center(self):
        return (self.view_w - GIZ_MARGIN, GIZ_MARGIN)

    def gizmo_balls(self):
        """Axis balls for drawing/hit-testing, back to front:
        [{axis, sign, x, y, z, r}] (screen px)."""
        gx, gy = self.gizmo_center()
        out = []
        O = self.orient                       # once, not per ball
        for ax in "XYZ":
            for sign in (1, -1):
                v = mat_vec(O, AXIS_BASE[ax])
                out.append({"axis": ax, "sign": sign,
                            "x": gx + sign * v[0] * GIZ_R,
                            "y": gy + sign * v[1] * GIZ_R,
                            "z": sign * v[2], "r": 9.0 if sign > 0 else 6.0})
        out.sort(key=lambda b: b["z"])
        return out

    def hit_gizmo(self, sx, sy):
        """('ball', axis, sign) / ('bg',) / None for a pointer at (sx, sy)."""
        if self.mode != self.WARP or self.view_w <= 0 or not self.doc.quads:
            return None
        for b in reversed(self.gizmo_balls()):
            if math.hypot(sx - b["x"], sy - b["y"]) <= b["r"] + 2:
                return ("ball", b["axis"], b["sign"])
        gx, gy = self.gizmo_center()
        if math.hypot(sx - gx, sy - gy) <= GIZ_R + 16:
            return ("bg",)
        return None

    def _rot_init(self, style, p0, **extra):
        doc = self.doc
        used = {v for q in doc.quads for v in q}
        init = {v: (doc.verts[v][2], doc.verts[v][3]) for v in used}
        xs = [p[0] for p in init.values()]
        ys = [p[1] for p in init.values()]
        c = ((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2)
        diag = max(1.0, math.hypot(max(xs) - min(xs), max(ys) - min(ys)))
        d = {"kind": "rotate", "style": style, "p0": p0, "init": init, "c": c,
             "R": 0.6 * diag, "f": 2.5 * diag, "orient0": self.orient,
             "M": IDENT, "moved": False,
             "typed": "", "steps": IDENT, "ptr": None}
        d.update(extra)
        return d

    def begin_rotate(self, style, sx, sy):
        """Modal rotation (keys R / R R): the pointer rotates the warp until a
        click confirms it (Esc / right click cancels).  style 'roll' turns it
        in the screen plane, 'ball' is a free trackball."""
        if self.mode != self.WARP or not self.doc.quads:
            return False
        prev = self.drag if (self.drag and self.drag.get("modal")) else None
        if self.drag is not None:
            self.cancel_drag()               # restores the start state
        self._press_snap = self.doc.snapshot()
        p0 = self.view.to_image(sx, sy)
        keep = {}
        if prev is not None:                 # R / R R keep the chosen axis
            keep = {k: prev[k] for k in ("axis", "excl") if prev.get(k)}
        self.drag = self._rot_init(style, p0, modal=True, **keep)
        return True

    def key_rotate(self, sx, sy):
        """R: roll; R again: trackball; R again: roll."""
        d = self.drag
        if d and d.get("modal"):
            nxt = "ball" if d["style"] == "roll" else "roll"
        else:
            nxt = "roll"
        return self.begin_rotate(nxt, sx, sy)

    def snap_view(self, axis, sign):
        """Gizmo click: turn the warp so that axis*sign faces the viewer."""
        doc = self.doc
        if not doc.quads:
            return False
        snap = doc.snapshot()
        d = self._rot_init("ball", (0.0, 0.0))
        M = mat_mul(view_orientation(axis, sign), mat_T(self.orient))
        k, ang = mat_axis_angle(M)
        xs = [p[0] for p in d["init"].values()]
        ys = [p[1] for p in d["init"].values()]
        area0 = max(1e-9, (max(xs) - min(xs)) * (max(ys) - min(ys)))
        # A flat plane seen exactly edge-on vanishes, so stop a few degrees
        # short of such a view: try 100 %, 94 %, ... of the full turn.
        for frac in (1.0, 0.94, 0.88, 0.82, 0.76):
            Mf = rot_axis(k, ang * frac)
            ch = self._apply_rot(d, Mf)
            if ch is None:
                continue
            nx = [p[0] for p in ch.values()]
            ny = [p[1] for p in ch.values()]
            if (max(nx) - min(nx)) * (max(ny) - min(ny)) < 0.04 * area0:
                continue
            if doc.set_dst(ch):
                self.push_undo(snap)
                return True
            doc.restore(snap)
        return False

    # -- pointer --
    def press(self, sx, sy, shift=False, ctrl=False, alt=False):
        """Start an interaction; returns the drag kind or None.
        Warp + Alt: the whole warp moves; Warp + Ctrl + corner: free 3-D
        (trackball) rotation of the whole warp.  Layout: a side is dragged
        (Shift while dragging = slide it along the plane's vanishing lines)."""
        if self.drag is not None and self.drag.get("modal"):
            self.release()                   # a click confirms the rotation
            return "commit"
        self.cancel_drag()
        doc = self.doc
        self._press_snap = doc.snapshot()
        p0 = self.view.to_image(sx, sy)
        i0 = self._side()
        if self.mode == self.WARP:
            g = self.hit_gizmo(sx, sy)
            if g is not None:
                gc = self.gizmo_center()
                self.drag = self._rot_init(
                    "ball", p0, screen=True, ac=gc, aR=GIZ_R * 1.6,
                    s0=(sx, sy), ball=g, gmoved=False)
                return "gizmo"
        if self.mode == self.WARP and ctrl and doc.quads:
            vid = self.hit_vertex(sx, sy)
            if vid is not None:                    # Ctrl + corner = rotate all
                self.drag = self._rot_init("ball", p0)
                return "rotate"
        if self.mode == self.WARP and shift and self.hit_vertex(sx, sy) is None:
            hit = self.hit_edge_mid(sx, sy) or self.hit_edge(sx, sy)
            if hit is not None:
                doc.selected = hit[0]
                self.toggle_side_lock(*hit)
                self._press_snap = None
                return "lock"
        if self.mode == self.WARP and alt and doc.quads:
            used = {v for q in doc.quads for v in q}
            init = {v: (doc.verts[v][2], doc.verts[v][3]) for v in used}
            self.drag = {"kind": "all", "p0": p0, "init": init, "moved": False}
            return "all"
        vid = self.hit_vertex(sx, sy)
        if vid is not None:
            qs = doc.quads_using(vid)
            if qs:
                doc.selected = qs[-1]
            init = {vid: (doc.verts[vid][i0], doc.verts[vid][i0 + 1])}
            self.drag = {"kind": "vertex", "p0": p0, "init": init, "vid": vid,
                         "moved": False}
            return "vertex"
        if self.mode == self.WARP:
            # side mid-point handle first, then any point of a side line
            hit = self.hit_edge_mid(sx, sy) or self.hit_edge(sx, sy)
            if hit is not None:
                qi, e = hit
                doc.selected = qi
                ids = (doc.quads[qi][e], doc.quads[qi][(e + 1) % 4])
                init = {v: (doc.verts[v][2], doc.verts[v][3]) for v in ids}
                self.drag = {"kind": "edge", "p0": p0, "init": init,
                             "moved": False}
                return "edge"
            qi = self.quad_at(sx, sy)
            if qi is not None:
                doc.selected = qi
                init = {v: (doc.verts[v][2], doc.verts[v][3])
                        for v in doc.quads[qi]}
                self.drag = {"kind": "quad", "p0": p0, "init": init,
                             "moved": False}
                return "quad"
            doc.selected = None
            return None
        if self.mode == self.LAYOUT:
            hit = self.hit_edge(sx, sy, SIDE_HIT_PX)
            if hit is not None:
                qi, e = hit
                doc.selected = qi
                ids = (doc.quads[qi][e], doc.quads[qi][(e + 1) % 4])
                init = {v: (doc.verts[v][0], doc.verts[v][1]) for v in ids}
                self.drag = {"kind": "edge", "p0": p0, "init": init,
                             "quad": qi, "edge": e,
                             "pts": [tuple(pt) for pt in doc.src_quad(qi)],
                             "moved": False}
                return "edge"
        # Layout: drag draws a rectangle; a click selects the quad there.
        self.drag = {"kind": "rect", "p0": p0, "s0": (sx, sy), "p1": p0,
                     "moved": False}
        return "rect"

    @staticmethod
    def _line_hit(p, u, q, w):
        """Intersection of p + s*u and q + t*w -> (s, t) or None."""
        den = u[0] * w[1] - u[1] * w[0]
        if abs(den) < 1e-12:
            return None
        rx, ry = q[0] - p[0], q[1] - p[1]
        return ((rx * w[1] - ry * w[0]) / den, (rx * u[1] - ry * u[0]) / den)

    def slide_edge_along_vanishing(self, d, px, py):
        """Layout Shift-drag of side A-B of quad A,B,C,D: A and B slide along
        the neighbouring sides D-A and C-B (the plane's vanishing lines) and
        the new side stays on a line through the OTHER vanishing point (the
        meeting point of A-B and D-C), so the plane keeps its angles and its
        perspective - it only gets longer or shorter.  -> changes dict."""
        A, B, C, D = (d["pts"][(d["edge"] + k) % 4] for k in range(4))
        # direction of the new side through the pointer
        hit = self._line_hit(A, (B[0] - A[0], B[1] - A[1]),
                             D, (C[0] - D[0], C[1] - D[1]))
        if hit is None:
            u = (B[0] - A[0], B[1] - A[1])            # parallel: keep direction
        else:
            V = (A[0] + hit[0] * (B[0] - A[0]), A[1] + hit[0] * (B[1] - A[1]))
            u = (V[0] - px, V[1] - py)
            if math.hypot(*u) < 1e-6:
                return None
            # keep orientation A->B the same as originally
            if u[0] * (B[0] - A[0]) + u[1] * (B[1] - A[1]) < 0:
                u = (-u[0], -u[1])
        ha = self._line_hit((px, py), u, D, (A[0] - D[0], A[1] - D[1]))
        hb = self._line_hit((px, py), u, C, (B[0] - C[0], B[1] - C[1]))
        if ha is None or hb is None or ha[1] <= 0.02 or hb[1] <= 0.02:
            return None
        a2 = (D[0] + ha[1] * (A[0] - D[0]), D[1] + ha[1] * (A[1] - D[1]))
        b2 = (C[0] + hb[1] * (B[0] - C[0]), C[1] + hb[1] * (B[1] - C[1]))
        q = self.doc.quads[d["quad"]]
        return {q[d["edge"]]: a2, q[(d["edge"] + 1) % 4]: b2}

    @staticmethod
    def _arc_vec(x, y, R):
        """Point on the virtual trackball (Holroyd): sphere inside, hyperbola
        outside, so dragging outside the ball rolls (turns in the screen
        plane) and dragging inside tilts (yaw/pitch) - fully free."""
        r2, R2 = x * x + y * y, R * R
        z = math.sqrt(R2 - r2) if r2 <= R2 / 2 else R2 / (2 * math.sqrt(r2))
        n = math.sqrt(r2 + z * z)
        return (x / n, y / n, z / n)

    def _apply_rot(self, d, M):
        """Rotate the warp's plane (z=0 through its centre) by M and project
        it back with a mild perspective -> {vertex: (x, y)} or None."""
        c, f = d["c"], d["f"]
        out = {}
        for v, (x, y) in d["init"].items():
            q = mat_vec(M, (x - c[0], y - c[1], 0.0))
            den = f - q[2]                       # z toward the viewer
            if den < 0.2 * f:
                return None
            sc = f / den
            out[v] = (c[0] + q[0] * sc, c[1] + q[1] * sc)
        return out

    def _rot_axis_vec(self, d):
        """Unit screen-frame vector of the axis chosen with X / Y / Z during
        a modal rotation: first press = fixed (global) axis, second press =
        the warp's own (local) axis as the gizmo shows it."""
        ax = d.get("axis")
        if not ax:
            return None
        base = AXIS_BASE[ax[0]]
        return mat_vec(d["orient0"], base) if ax[1] == "local" else base

    def _ball_vector(self, d, px, py, sx, sy):
        """Trackball rotation as a vector (axis * angle)."""
        if d.get("screen"):
            ac, R = d["ac"], d["aR"]
            a, b = d["s0"], (sx, sy)
        else:
            ac, R = d["c"], d["R"]
            a, b = d["p0"], (px, py)
        v0 = self._arc_vec(a[0] - ac[0], a[1] - ac[1], R)
        v1 = self._arc_vec(b[0] - ac[0], b[1] - ac[1], R)
        ax = (v0[1] * v1[2] - v0[2] * v1[1], v0[2] * v1[0] - v0[0] * v1[2],
              v0[0] * v1[1] - v0[1] * v1[0])
        sn = math.sqrt(ax[0] ** 2 + ax[1] ** 2 + ax[2] ** 2)
        cs = max(-1.0, min(1.0, sum(v0[i] * v1[i] for i in range(3))))
        if sn < 1e-12:
            return (0.0, 0.0, 0.0)
        ang = math.atan2(sn, cs)
        return (ax[0] / sn * ang, ax[1] / sn * ang, ax[2] / sn * ang)

    def _rotate_matrix(self, d, px, py, sx, sy):
        k = self._rot_axis_vec(d)
        if k is not None:                       # R, then X / Y / Z
            if abs(k[2]) >= 0.5:                # axis points at/away from us:
                c = d["c"]                      # turn like a dial
                a0 = math.atan2(d["p0"][1] - c[1], d["p0"][0] - c[0])
                a = math.atan2(py - c[1], px - c[0]) - a0
                a = math.atan2(math.sin(a), math.cos(a))
                return rot_axis(k, a if k[2] > 0 else -a)
            rv = self._ball_vector(d, px, py, sx, sy)   # in-plane axis:
            return rot_axis(k, sum(rv[i] * k[i] for i in range(3)))
        if d["style"] == "roll":
            c = d["c"]
            a0 = math.atan2(d["p0"][1] - c[1], d["p0"][0] - c[0])
            return rot_axis((0.0, 0.0, 1.0),
                            math.atan2(py - c[1], px - c[0]) - a0)
        rv = self._ball_vector(d, px, py, sx, sy)
        ex = d.get("excl")
        if ex:                                  # Shift+axis: leave that axis out
            k = self._rot_axis_vec({"axis": (ex, "global"), "orient0": IDENT})
            dot = sum(rv[i] * k[i] for i in range(3))
            rv = tuple(rv[i] - dot * k[i] for i in range(3))
        ang = math.sqrt(sum(c * c for c in rv))
        if ang < 1e-12:
            return IDENT
        return rot_axis(tuple(c / ang for c in rv), ang)

    def rotate_axis_key(self, axis, shift=False):
        """During a modal rotation: X/Y/Z = rotate about that axis (press
        again: the warp's own axis, again: off); Shift+X/Y/Z = free trackball
        rotation that leaves that axis out."""
        d = self.drag
        if not (d and d.get("modal") and d["kind"] == "rotate"):
            return False
        if shift:
            d["axis"] = None
            d["excl"] = None if d.get("excl") == axis else axis
            if d["excl"] and d["style"] == "roll":
                d["style"] = "ball"
        else:
            d["excl"] = None
            cur = d.get("axis")
            if not cur or cur[0] != axis:
                d["axis"] = (axis, "global")
            elif cur[1] == "global":
                d["axis"] = (axis, "local")
            else:
                d["axis"] = None
        d["steps"] = IDENT                 # steps belonged to the old axis
        self._apply_modal(d)
        return True

    # -- rotation by number / keys / wheel (no pointer travel needed) --
    def _modal_rotation(self):
        d = self.drag
        if d and d.get("modal") and d["kind"] == "rotate":
            return d
        return None

    @staticmethod
    def typed_degrees(text):
        try:
            return float(text.replace(",", "."))
        except ValueError:
            return 0.0                       # "", "-", "."

    def _current_matrix(self, d):
        if d["typed"]:                      # a typed angle overrides the mouse
            k = self._rot_axis_vec(d) or (0.0, 0.0, 1.0)
            return rot_axis(k, math.radians(self.typed_degrees(d["typed"])))
        M = IDENT
        if d["ptr"] is not None:
            M = self._rotate_matrix(d, *d["ptr"])
        return mat_mul(d["steps"], M)

    def _apply_modal(self, d):
        M = self._current_matrix(d)
        ch = self._apply_rot(d, M)
        if ch is None or not self.doc.set_dst(ch):
            return False
        d["M"] = M
        d["moved"] = True
        return True

    def rotate_type(self, ch):
        """Blender-like numeric input: digits, '.', '-' flips the sign,
        '\b' erases.  -> False when no modal rotation or not such a key."""
        d = self._modal_rotation()
        if d is None or len(ch) != 1 or ch not in "0123456789.,-\b":
            return False
        t = d["typed"]
        if ch == "\b":
            t = t[:-1]
        elif ch == "-":
            t = t[1:] if t.startswith("-") else "-" + t
        elif ch in ".,":
            t = t if "." in t else t + "."
        elif len(t) < 8:
            t += ch
        d["typed"] = t
        self._apply_modal(d)
        return True

    def rotate_step(self, how, amount=1.0, fine=False):
        """Turn by 5 degrees (1 when fine) * amount.  how: 'left' / 'right'
        (yaw), 'up' / 'down' (pitch), 'wheel' (screen plane).  With an axis
        chosen, everything turns about that axis."""
        d = self._modal_rotation()
        if d is None:
            return False
        deg = (1.0 if fine else 5.0) * amount
        k = self._rot_axis_vec(d)
        if how in ("left", "down"):
            deg = -deg
        if k is None:
            k = {"left": (0.0, 1.0, 0.0), "right": (0.0, 1.0, 0.0),
                 "up": (1.0, 0.0, 0.0), "down": (1.0, 0.0, 0.0),
                 "wheel": (0.0, 0.0, 1.0)}[how]
            ex = d.get("excl")
            if ex and abs(sum(a * b for a, b in zip(k, AXIS_BASE[ex]))) > 0.99:
                return True
        old = d["typed"], d["steps"]
        if d["typed"]:
            d["typed"] = f"{self.typed_degrees(d['typed']) + deg:g}"
        else:
            d["steps"] = mat_mul(rot_axis(k, math.radians(deg)), d["steps"])
        if not self._apply_modal(d):
            d["typed"], d["steps"] = old       # impossible view: stay put
        return True

    def axis_guides(self):
        """Axes to draw while an axis choice is active: [(axis, ux, uy)] with
        a unit screen direction (0, 0 = the axis points along the view
        direction).  Rotation about X: the X axis; Shift+X (rotation or
        move): the other two axes - the plane that stays free."""
        d = self.drag
        names = None
        if d and d.get("modal") and d["kind"] == "rotate":
            if d.get("axis"):
                names = [d["axis"][0]]
            elif d.get("excl"):
                names = [a for a in "XYZ" if a != d["excl"]]
        elif self.axis_lock:
            names = [a for a in "XYZ" if a != self.axis_lock]
        if not names:
            return []
        out = []
        for a in names:
            if d and d.get("modal") and d.get("axis"):
                v = (AXIS_BASE[a] if d["axis"][1] == "global"
                     else mat_vec(d["orient0"], AXIS_BASE[a]))
            elif d and d.get("modal"):
                v = AXIS_BASE[a]              # Shift+axis rotation: fixed axes
            else:
                v = mat_vec(self.orient, AXIS_BASE[a])   # move lock
            n = math.hypot(v[0], v[1])
            out.append((a, v[0] / n, v[1] / n) if n > 0.05 else (a, 0.0, 0.0))
        return out

    def guide_center(self):
        """Screen point the guide lines pass through: the warp's centre."""
        b = self.doc.dst_bounds()
        if b is None:
            return None
        return self.view.to_screen((b[0] + b[2]) / 2, (b[1] + b[3]) / 2)

    def rotate_status(self):
        """Text for the canvas while a modal rotation runs (or a move lock)."""
        d = self.drag
        if d and d.get("modal") and d["kind"] == "rotate":
            if d["typed"]:
                about = d["axis"][0] if d.get("axis") else "screen"
                return (f"Angle {d['typed']} deg ({about}) - Enter confirms, "
                        f"Backspace edits")
            if d.get("axis"):
                return (f"Rotate about {d['axis'][0]} ({d['axis'][1]}) - "
                        f"X/Y/Z again: local / off; type angle, arrows / wheel")
            if d.get("excl"):
                return f"Rotate without the {d['excl']} axis"
            return ("Rotate: " + ("screen plane" if d["style"] == "roll"
                                  else "trackball") + " - X / Y / Z = axis, "
                    "Shift+X/Y/Z = without axis; type angle, arrows / "
                    "wheel")
        if self.axis_lock:
            return (f"Move locked to the plane perpendicular to "
                    f"{self.axis_lock}  (Shift+{self.axis_lock} clears)")
        return None

    def drag_to(self, sx, sy, shift=False):
        d = self.drag
        if d is None:
            return False
        px, py = self.view.to_image(sx, sy)
        if d["kind"] == "rect":
            d["p1"] = (px, py)
            d["moved"] = math.hypot(sx - d["s0"][0], sy - d["s0"][1]) >= CLICK_PX
            return True
        dx, dy = px - d["p0"][0], py - d["p0"][1]
        if self.mode == self.WARP and d["kind"] != "rotate":
            dx, dy = self.lock_delta(dx, dy)
        ch = {v: (x + dx, y + dy) for v, (x, y) in d["init"].items()}
        d["moved"] = True
        if d["kind"] == "rotate":
            if d.get("screen"):
                d["gmoved"] = d["gmoved"] or math.hypot(
                    sx - d["s0"][0], sy - d["s0"][1]) >= CLICK_PX
            d["ptr"] = (px, py, sx, sy)
            return self._apply_modal(d)
        if self.mode == self.LAYOUT:
            d["snap"] = None
            if d["kind"] == "edge" and shift:
                sl = self.slide_edge_along_vanishing(d, px, py)
                if sl is None:
                    return False
                return self.doc._try_set(0, sl, carry=True)
            if d["kind"] == "vertex":
                snapped = self._snap_target(d["vid"], *ch[d["vid"]])
                if snapped is not None:
                    pos, mark = snapped
                    if self.doc._try_set(0, {d["vid"]: pos}, carry=True):
                        d["snap"] = mark
                        return True
            return self.doc._try_set(0, ch, carry=True)
        if d["kind"] in ("vertex", "edge", "quad"):
            if "locks" not in d:           # fixed for the whole drag
                d["locks"] = self.active_locks()
            ch = self._apply_locks(d["locks"], ch)
        return self.doc.set_dst(ch)

    def _snap_target(self, vid, x, y):
        """Magnet for a vertex dragged in Layout: ((x, y), (x, y, kind)) of
        the nearest foreign vertex, else foreign edge, within SNAP_PX."""
        doc = self.doc
        r = self._snap_r()
        mine = doc.quads_using(vid)
        share = {v for qi in mine for v in doc.quads[qi]}
        other = doc.nearest_vertex_src(x, y, r, exclude=share)
        if other is not None:
            pos = (doc.verts[other][0], doc.verts[other][1])
            return pos, (pos[0], pos[1], "vertex")
        if not self.snap_edges:
            return None
        edge = doc.nearest_edge_point(x, y, r, exclude_quads=set(mine))
        if edge is not None:
            pos = doc._lerp(edge[0], edge[1], edge[2], 0)
            return pos, (pos[0], pos[1], "edge")
        return None

    def snap_marks(self):
        """Markers (x, y, kind) to draw while snapping: kind 'vertex'/'edge'."""
        d = self.drag
        if not d or self.mode != self.LAYOUT:
            return []
        if d["kind"] == "rect" and d["moved"]:
            plan = self.doc.plan_rect(d["p0"][0], d["p0"][1], d["p1"][0],
                                      d["p1"][1], self._snap_r(),
                                      self.snap_edges, self.auto_merge)
            return [(c["pt"][0], c["pt"][1], "vertex" if c["vid"] is not None
                     else "edge") for c in plan
                    if (c["vid"] is not None or c["edge"] is not None
                        or c.get("aligned"))]
        if d["kind"] == "vertex" and d.get("snap"):
            return [d["snap"]]
        return []

    def rubber_rect(self):
        d = self.drag
        if d and d["kind"] == "rect" and d["moved"]:
            return d["p0"], d["p1"]
        return None

    def rubber_polygon(self):
        """The 4 corners the new quad would get (after snapping), or None."""
        d = self.drag
        if d and d["kind"] == "rect" and d["moved"]:
            plan = self.doc.plan_rect(d["p0"][0], d["p0"][1], d["p1"][0],
                                      d["p1"][1], self._snap_r(),
                                      self.snap_edges, self.auto_merge)
            return [c["pt"] for c in plan]
        return None

    def release(self):
        self.axis_lock = None                   # a lock lasts for one move
        d, self.drag = self.drag, None
        snap, self._press_snap = self._press_snap, None
        if d is None:
            return False
        doc = self.doc
        if d["kind"] == "rotate":
            if d.get("screen") and not d["gmoved"]:     # a click on the gizmo
                doc.restore(snap)
                g = d["ball"]
                return bool(g[0] == "ball" and self.snap_view(g[1], g[2]))
        if d["kind"] == "rect":
            if not d["moved"]:                      # a click: select
                sx, sy = d["s0"]
                qi = self.quad_at(sx, sy)
                doc.selected = qi
                return False
            r = self._snap_r()
            if doc.add_rect(d["p0"][0], d["p0"][1], d["p1"][0], d["p1"][1],
                            snap_r=r, edges=self.snap_edges,
                            share=self.auto_merge) is None:
                return False
            if self.auto_merge:
                doc.merge_nearby(r)
            self.push_undo(snap)
            return True
        if d["kind"] == "vertex" and self.mode == self.LAYOUT and d["moved"]:
            vid = d["vid"]
            r = self._snap_r()
            mine = doc.quads_using(vid)
            share = {v for qi in mine for v in doc.quads[qi]}
            other = doc.nearest_vertex_src(doc.verts[vid][0],
                                           doc.verts[vid][1], r,
                                           exclude=share)
            if other is not None:
                doc.merge_vertices(other, vid)
            elif self.snap_edges:
                edge = doc.nearest_edge_point(doc.verts[vid][0],
                                              doc.verts[vid][1], r,
                                              exclude_quads=set(mine))
                if edge is not None:
                    doc.attach_to_edge(vid, *edge)
        if (self.auto_merge and self.mode == self.LAYOUT and d["moved"]
                and d["kind"] in ("vertex", "edge", "quad")):
            doc.merge_nearby(self._merge_radius())
        changed = (doc.verts != snap[0] or doc.quads != snap[1])
        if changed:
            self.push_undo(snap)
        return changed

    def cancel_drag(self):
        if self.drag is not None and self._press_snap is not None:
            self.doc.restore(self._press_snap)
        self.drag = None
        self._press_snap = None


# Backwards-compatible name used by older tests.
PerspectiveWarpDialog = PerspectiveEditor

# GIMP / GTK
PLUG_IN_PROC = "plug-in-perspective-warp"
PLUG_IN_BINARY = "perspective-warp"
GEGL_OP_NAME = "custom:perspective-warp"
GEGL_OP_LABEL = "Perspective Warp"


def choose_filter_id(entries):
    """Which filter was clicked in the fx list.  ``entries`` = [(id, json)] of
    this op on one layer.  While its own dialog is open GIMP has one extra
    preview filter (the highest id) holding a copy of the clicked filter's
    settings, so the clicked one is the other filter with the same settings."""
    if not entries:
        return None
    if len(entries) == 1:
        return entries[0][0]
    ordered = sorted(entries, key=lambda e: e[0])
    preview, others = ordered[-1], ordered[:-1]
    same = [i for i, js in others if js == preview[1]]
    return same[-1] if same else others[-1][0]

try:
    import gi
    gi.require_version('Gimp', '3.0')
    gi.require_version('GimpUi', '3.0')
    gi.require_version('Gtk', '3.0')
    gi.require_version('Gdk', '3.0')
    gi.require_version('Gegl', '0.4')
    gi.require_version('Pango', '1.0')
    from gi.repository import (Gimp, GimpUi, Gtk, Gdk, Gegl, GLib, Gio,
                               Pango)
    try:
        import cairo
    except ImportError:
        from gi.repository import cairo
    _HAVE_GIMP = True
except Exception:       # pure-Python use (unit tests)
    _HAVE_GIMP = False

_core, _CORE_ERROR = (None, "not loaded")
if _HAVE_GIMP:
    _core, _CORE_ERROR = load_native_core()


def _gegl_op_available():
    try:
        return bool(Gegl.has_operation(GEGL_OP_NAME))
    except Exception:
        return True          # cannot tell: let the apply try


def _filters(drawable):
    """Our DrawableFilters on ``drawable``."""
    found = []
    try:
        for f in drawable.get_filters() or []:
            try:
                if f.get_operation_name() == GEGL_OP_NAME:
                    found.append(f)
            except Exception:
                continue
    except Exception:
        pass
    return found


def _find_filter(drawable):
    found = _filters(drawable)
    return found[0] if found else None


def _filter_id(filt):
    try:
        return int(filt.get_property("id"))
    except Exception:
        return None


def _filter_json(filt):
    try:
        return filt.get_config().get_property("grid-json") or ""
    except Exception:
        return ""


def _clicked_filter(drawable):
    """The filter to re-edit when the editor was opened from the fx list."""
    found = _filters(drawable)
    by_id = {_filter_id(f): f for f in found if _filter_id(f) is not None}
    chosen = choose_filter_id([(i, _filter_json(f)) for i, f in by_id.items()])
    return by_id.get(chosen, found[0] if found else None)


# Filter-dialog watcher (C side: see the watcher block in perspective-warp.c)
WATCH_PROC = "plug-in-perspective-warp-watcher"
WATCH_TRIGGER_NAME = "perspective-warp-trigger"
_WATCH_PENDING = [False]


def _watch_enabled():
    """On by default; PSW_WATCH=0 disables it."""
    return os.environ.get("PSW_WATCH", "1") != "0"


def _pswlog(msg):
    """Timestamped debug line (PSW_DEBUG); stamps match the C side's [t=]."""
    if os.environ.get("PSW_DEBUG"):
        print(f"[t={int(time.time() * 1000) % 1000000}] [psw-py] {msg}",
              flush=True)


def _watch_file(name):
    return os.path.join(GLib.get_tmp_dir(), "perspective-warp-" + name)


def _watch_write(name):
    try:
        with open(_watch_file(name), "w") as fh:
            fh.write("1")
    except Exception:
        pass
    _pswlog("watcher: " + name)


def _watch_ack():
    """Tell the C side the editor is up, so it can cancel the hidden GEGL
    dialog now (not before: that triggers GIMP's re-render)."""
    if _WATCH_PENDING[0]:
        _WATCH_PENDING[0] = False
        _watch_write("ack")


def _walk_layers(layers):
    for layer in layers:
        yield layer
        try:
            if layer.is_group():
                yield from _walk_layers(layer.get_children())
        except Exception:
            pass


def title_names_image(hint, name, image_id):
    """Does the image-window title ("*[name]-<id>.<n> ... - GIMP") belong to
    this image?"""
    return bool(hint) and ("%s-%d." % (name, image_id)) in hint


def _editing_layer(img):
    """The layer whose filter GIMP's own tool is editing: it holds the newest
    filter of this op and has at least two (the original and the preview)."""
    best = None                      # (filter id, layer, count)
    for layer in _walk_layers(list(img.get_layers() or [])):
        ids = [i for i in map(_filter_id, _filters(layer)) if i is not None]
        if ids and (best is None or max(ids) > best[0]):
            best = (max(ids), layer, len(ids))
    return best[1] if best is not None and best[2] >= 2 else None


def _find_watch_target(hint=""):
    """(image, layer) to edit: in the image whose window the dialog belongs
    to, the layer GIMP is editing; else a selected layer with the filter; else
    any layer with it.  None when nothing has the filter."""
    try:
        images = list(Gimp.get_images() or [])
    except Exception:
        return None
    try:
        named = [i for i in images
                 if title_names_image(hint, i.get_name(), i.get_id())]
    except Exception:
        named = []
    if named:
        images = named[:1] + [i for i in images if i not in named[:1]]
        try:
            layer = _editing_layer(images[0])
        except Exception:
            layer = None
        if layer is not None:
            return images[0], layer
    for img in images:
        try:
            for d in img.get_selected_drawables() or []:
                if _filters(d):
                    return img, d
            for layer in _walk_layers(list(img.get_layers() or [])):
                if _filters(layer):
                    return img, layer
        except Exception:
            continue
    return None


def _release_memory():
    """The watcher process lives as long as GIMP: give big buffers back."""
    gc.collect()
    if sys.platform.startswith("linux"):
        try:
            ctypes.CDLL("libc.so.6").malloc_trim(0)
        except (OSError, AttributeError):
            pass


def decimate_floats(arr, W, H, pw, ph, channels=4):
    """Nearest-neighbour downscale of a packed float image W x H -> pw x ph
    (pure Python, used when GEGL does not honour the read scale)."""
    if pw == W and ph == H:
        return arr
    out = array.array("f", bytes(4 * channels * pw * ph))
    xs = [min(W - 1, int((x + 0.5) * W / pw)) for x in range(pw)]
    for y in range(ph):
        sy = min(H - 1, int((y + 0.5) * H / ph))
        base = sy * W * channels
        row = arr[base: base + W * channels]
        o = y * pw * channels
        for c in range(channels):
            out[o + c: o + pw * channels: channels] = array.array(
                "f", [row[x * channels + c] for x in xs])
    return out


def _gegl_read(drawable, scale, rect=None):
    """Raw R'G'B'A float bytes of the layer, or of rect=(x0, y0, x1, y1)."""
    W, H = drawable.get_width(), drawable.get_height()
    buf = drawable.get_buffer()
    if rect is None:
        rect = (0, 0, W, H)
    grect = Gegl.Rectangle.new(rect[0], rect[1], rect[2] - rect[0],
                               rect[3] - rect[1])
    data = buf.get(grect, scale, "R'G'B'A float", Gegl.AbyssPolicy.CLAMP)
    if hasattr(data, "get_data"):                     # GLib.Bytes
        data = data.get_data()
    return bytes(data)


def downscale_floats(lib, arr, W, H, pw, ph, channels=4):
    """Box-filter downscale via the native core; returns array('f')."""
    if pw == W and ph == H:
        return arr
    out = array.array("f", bytes(4 * channels * pw * ph))
    src = (ctypes.c_float * len(arr)).from_buffer(arr)
    dst = (ctypes.c_float * len(out)).from_buffer(out)
    rc = lib.pw_downscale_float(src, W, H, channels, dst, pw, ph)
    del src, dst
    if rc != 0:
        raise RuntimeError(f"pw_downscale_float failed ({rc})")
    return out


class LayerSource:
    """Pixel source for the screen-resolution preview.

    A mip pyramid of the whole layer (level 0 = the layer itself when its
    long side <= cap, else a box-filtered copy at scale cap/long_side), plus,
    for layers larger than cap, a cached NATIVE-resolution region read on
    demand so zooming in stays sharp.  read_rect(x0, y0, x1, y1) must return
    R'G'B'A float bytes of that region at scale 1."""

    CHANNELS = 4

    def __init__(self, lib, W, H, read_rect, cap=4096,
                 max_native_px=36_000_000):
        self.lib, self.W, self.H = lib, int(W), int(H)
        self.read_rect, self.cap = read_rect, int(cap)
        self.max_native_px = int(max_native_px)
        self._levels = None            # [(array, w, h, ssc)]
        self._native = None            # (x0, y0, x1, y1, array)

    # -- pyramid ------------------------------------------------------
    @staticmethod
    def _floats(data, w, h):
        if len(data) != w * h * 16:
            raise RuntimeError(f"unexpected pixel buffer size {len(data)} "
                               f"for {w}x{h} (need {w * h * 16})")
        arr = array.array("f")
        arr.frombytes(data)
        return arr

    def levels(self):
        if self._levels is None:
            data = self.read_rect(0, 0, self.W, self.H)
            full = self._floats(data, self.W, self.H)
            del data
            k = min(1.0, self.cap / float(max(self.W, self.H)))
            pw = max(1, int(round(self.W * k)))
            ph = max(1, int(round(self.H * k)))
            base = downscale_floats(self.lib, full, self.W, self.H, pw, ph)
            del full
            self._levels = [(base, pw, ph, pw / float(self.W))]
        return self._levels

    def _level(self, k):
        lv = self.levels()
        while len(lv) <= k:
            arr, w, h, ssc = lv[-1]
            if w <= 8 or h <= 8:
                return lv[-1]
            nw, nh = max(1, w // 2), max(1, h // 2)
            lv.append((downscale_floats(self.lib, arr, w, h, nw, nh),
                       nw, nh, nw / float(self.W)))
        return lv[k]

    @property
    def is_native(self):
        """True when level 0 already is the full-resolution layer."""
        return self.W <= self.cap and self.H <= self.cap

    # -- source selection ----------------------------------------------
    def pick(self, vs, quads, n, vis):
        """Source for a render at vs screen px per image px, visible image
        rect vis=(x0, y0, x1, y1).  Returns (arr, w, h, ssc, ox, oy)."""
        lv0 = self.levels()[0]
        if not self.is_native and vs > lv0[3] * 1.001:
            got = self._native_region(quads, n, vis)
            if got is not None:
                return got
        # smallest-resolution level that still has >= 1 source px per
        # screen px (no upsampling blur); level 0 when magnifying.
        k = 0
        while True:
            nxt = self._level(k + 1)
            if nxt is self._level(k) or nxt[3] < vs:
                break
            k += 1
        arr, w, h, ssc = self._level(k)
        return arr, w, h, ssc, 0, 0

    def _native_region(self, quads, n, vis):
        x0, y0, x1, y1 = (int(v) for v in vis)
        x0, y0 = max(0, x0), max(0, y0)
        x1, y1 = min(self.W, max(x1, x0 + 1)), min(self.H, max(y1, y0 + 1))
        c_int = ctypes.c_int
        rx0, ry0, rx1, ry1 = c_int(), c_int(), c_int(), c_int()
        if self.lib.pw_quads_required_source(
                quads, n, self.W, self.H, x0, y0, x1 - x0, y1 - y0,
                ctypes.byref(rx0), ctypes.byref(ry0), ctypes.byref(rx1),
                ctypes.byref(ry1)) != 0:
            return None
        need = (max(0, rx0.value - 3), max(0, ry0.value - 3),
                min(self.W, rx1.value + 3), min(self.H, ry1.value + 3))
        c = self._native
        if c and c[0] <= need[0] and c[1] <= need[1] \
                and c[2] >= need[2] and c[3] >= need[3]:
            return c[4], c[2] - c[0], c[3] - c[1], 1.0, c[0], c[1]
        # Read with 40 % slack on each side so small drags reuse the region.
        mx = int((need[2] - need[0]) * 0.4)
        my = int((need[3] - need[1]) * 0.4)
        reg = (max(0, need[0] - mx), max(0, need[1] - my),
               min(self.W, need[2] + mx), min(self.H, need[3] + my))
        if (reg[2] - reg[0]) * (reg[3] - reg[1]) > self.max_native_px:
            reg = need
            if (reg[2] - reg[0]) * (reg[3] - reg[1]) > self.max_native_px:
                return None
        self._native = None                       # free the old region first
        data = self.read_rect(*reg)
        arr = self._floats(data, reg[2] - reg[0], reg[3] - reg[1])
        del data
        self._native = (reg[0], reg[1], reg[2], reg[3], arr)
        return arr, reg[2] - reg[0], reg[3] - reg[1], 1.0, reg[0], reg[1]


def read_master(drawable, lib, cap=4096):
    """Whole layer as non-premultiplied R'G'B'A floats, long side <= cap,
    area-averaged (not decimated).  Returns (array('f'), w, h).  The layer is
    read at scale 1 (PyGObject's Gegl.Buffer.get() ignores the read scale)
    and the full-resolution copy is dropped right after downscaling."""
    W, H = drawable.get_width(), drawable.get_height()
    data = _gegl_read(drawable, 1.0)
    if len(data) != W * H * 16:
        raise RuntimeError(f"unexpected pixel buffer size {len(data)} "
                           f"for {W}x{H} (need {W * H * 16})")
    full = array.array("f")
    full.frombytes(data)
    del data
    scale = min(1.0, float(cap) / max(W, H))
    pw, ph = max(1, int(round(W * scale))), max(1, int(round(H * scale)))
    return downscale_floats(lib, full, W, H, pw, ph), pw, ph


if _HAVE_GIMP:

    class PerspectiveWarpWindow(Gtk.Dialog):
        IDLE_MS = 120          # delay before the high-quality re-render

        def __init__(self, image, drawable, from_fx=False):
            super().__init__(title="Perspective Warp")
            self.image, self.drawable = image, drawable
            W, H = drawable.get_width(), drawable.get_height()
            self.existing = (_clicked_filter(drawable) if from_fx
                             else _find_filter(drawable))
            # looked up again by id on apply: opened from the fx list, GIMP's
            # preview filter disappears while this window is open
            self._existing_id = (None if self.existing is None
                                 else _filter_id(self.existing))
            doc = None
            if self.existing is not None:
                try:
                    doc = QuadDoc.from_json(
                        self.existing.get_config().get_property("grid-json"))
                except Exception:
                    doc = None
            self.ed = PerspectiveEditor(W, H, doc)
            self._source = LayerSource(
                _core, W, H,
                lambda x0, y0, x1, y1: _gegl_read(self.drawable, 1.0,
                                                  (x0, y0, x1, y1)))
            self._prev = {"key": None, "surf": None, "keep": None,
                          "x0": 0, "y0": 0, "hq": False}
            self._zoom_t = 0.0
            self._timer = 0
            self._panning = None
            self._fit_pending = True
            self._ref_mode = {1: REF_OFF, -1: REF_OFF}
            self._ref_images = {}          # side -> (levels, x, y) | None
            self._opacity = 1.0

            self.set_default_size(980, 740)
            self._maximized = False
            self._last_ptr = (0.0, 0.0)
            box = self.get_content_area()
            box.set_spacing(6)

            bar = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
            self.b_layout = Gtk.RadioButton.new_with_label_from_widget(
                None, "Layout (L)")
            self.b_warp = Gtk.RadioButton.new_with_label_from_widget(
                self.b_layout, "Warp (W)")
            self.b_layout.connect("toggled", self._on_mode)
            for w in (self.b_layout, self.b_warp):
                bar.pack_start(w, False, False, 0)
            self.straight_btns = []
            for label, tip, kw in (
                    ("|||", "Straighten near-vertical sides",
                     {"vertical": True}),
                    ("\u2261", "Level near-horizontal sides",
                     {"horizontal": True}),
                    ("#", "Straighten both",
                     {"vertical": True, "horizontal": True})):
                b = Gtk.Button.new_with_label(label)
                b.set_tooltip_text(tip + " (Warp mode). Shift+click a side "
                                   "to straighten and lock just that one.")
                b.connect("clicked", self._on_straighten, kw)
                bar.pack_start(b, False, False, 0)
                self.straight_btns.append(b)
            for label, cb in (("Whole image", self._on_whole),
                              ("Delete quad", self._on_delete),
                              ("Reset warp", self._on_reset),
                              ("Undo", self._on_undo),
                              ("Redo", self._on_redo),
                              ("Fit", self._on_fit),
                              ("Maximize", self._on_maximize)):
                b = Gtk.Button.new_with_label(label)
                if label == "Maximize":
                    self.btn_max = b
                b.connect("clicked", cb)
                bar.pack_start(b, False, False, 0)
            box.pack_start(bar, False, False, 0)
            bar = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)

            self.chk_merge = Gtk.CheckButton.new_with_label("Auto-merge vertices")
            self.chk_merge.set_active(self.ed.auto_merge)
            self.chk_merge.set_tooltip_text(
                "Corners of different quads that end up close together are "
                "merged into one shared vertex automatically (Layout). "
                "Turn off to merge only by dragging a corner onto another.")
            self.chk_merge.connect("toggled", self._on_auto_merge)
            bar.pack_start(self.chk_merge, False, False, 6)

            self.chk_edges = Gtk.CheckButton.new_with_label("Snap edges")
            self.chk_edges.set_active(self.ed.snap_edges)
            self.chk_edges.set_tooltip_text(
                "Corners dragged or drawn near another quad's edge are put "
                "on that edge and stay tied to it.")
            self.chk_edges.connect("toggled", self._on_snap_edges)
            bar.pack_start(self.chk_edges, False, False, 6)
            self.chk_expand = Gtk.CheckButton.new_with_label("Auto-expand")
            self.chk_expand.set_active(self.ed.auto_expand)
            self.chk_expand.set_tooltip_text(
                "Grow the layer (transparent) so the whole warped result fits, "
                "instead of cutting it off at the layer border.")
            self.chk_expand.connect("toggled", self._on_auto_expand)
            bar.pack_start(self.chk_expand, False, False, 6)
            bar.pack_start(Gtk.Label(label="Snap distance"), False, False, 2)
            adj = Gtk.Adjustment(value=self.ed.snap_px, lower=SNAP_PX_MIN,
                                 upper=SNAP_PX_MAX, step_increment=1,
                                 page_increment=4)
            self.spin_snap = Gtk.SpinButton(adjustment=adj, digits=0)
            self.spin_snap.set_tooltip_text(
                "Snap/merge distance in screen pixels (8-15 is typical).")
            self.spin_snap.connect("value-changed", self._on_snap_px)
            bar.pack_start(self.spin_snap, False, False, 0)
            bar.pack_start(Gtk.Label(label="px"), False, False, 2)
            box.pack_start(bar, False, False, 0)

            bar = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
            for side, label in ((1, "Layers above"), (-1, "Layers below")):
                bar.pack_start(Gtk.Label(label=label), False, False, 2)
                combo = Gtk.ComboBoxText()
                for t in REF_LABELS:
                    combo.append_text(t)
                combo.set_active(self._ref_mode[side])
                combo.set_tooltip_text(
                    "Show other layers around the edited one (preview only): "
                    "the nearest visible one, or all visible ones.")
                combo.connect("changed", self._on_ref_changed, side)
                bar.pack_start(combo, False, False, 0)
            bar.pack_start(Gtk.Label(label="Opacity"), False, False, 8)
            scale = Gtk.Scale.new_with_range(
                Gtk.Orientation.HORIZONTAL, 10, 100, 1)
            scale.set_value(100)
            scale.set_value_pos(Gtk.PositionType.RIGHT)
            scale.set_size_request(180, -1)
            scale.set_tooltip_text("Fade the preview of the edited layer to "
                                   "line it up with other layers (the result "
                                   "is not faded).")
            scale.connect("value-changed", self._on_opacity)
            bar.pack_start(scale, False, False, 0)
            box.pack_start(bar, False, False, 0)

            self.area = Gtk.DrawingArea()
            self.area.set_can_focus(True)
            self.area.add_events(
                Gdk.EventMask.BUTTON_PRESS_MASK | Gdk.EventMask.BUTTON_RELEASE_MASK
                | Gdk.EventMask.POINTER_MOTION_MASK | Gdk.EventMask.SCROLL_MASK
                | Gdk.EventMask.SMOOTH_SCROLL_MASK | Gdk.EventMask.KEY_PRESS_MASK)
            self.area.connect("draw", self._on_draw)
            self.area.connect("button-press-event", self._on_press)
            self.area.connect("button-release-event", self._on_release)
            self.area.connect("motion-notify-event", self._on_motion)
            self.area.connect("scroll-event", self._on_scroll)
            self.area.connect("size-allocate", self._on_size)
            self.connect("key-press-event", self._on_key)
            self.connect("window-state-event", self._on_window_state)
            box.pack_start(self.area, True, True, 0)

            # bottom row: shortcut help next to Cancel / OK
            row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
            self.hint = Gtk.Label(xalign=0)
            self.hint.set_line_wrap(True)
            self.hint.set_lines(2)
            self.hint.set_ellipsize(Pango.EllipsizeMode.END)
            self.hint.set_max_width_chars(40)      # take the space we are given
            row.pack_start(self.hint, True, True, 4)
            for label, resp in (("_Cancel", Gtk.ResponseType.CANCEL),
                                ("_OK", Gtk.ResponseType.OK)):
                b = Gtk.Button.new_with_mnemonic(label)
                b.set_size_request(90, -1)
                b.set_valign(Gtk.Align.CENTER)
                b.connect("clicked", lambda _b, r=resp: self.response(r))
                row.pack_start(b, False, False, 0)
                if resp == Gtk.ResponseType.OK:
                    self.ok_btn = b
            box.pack_end(row, False, False, 4)
            self._update_ui()
            self.show_all()
            GLib.idle_add(self._preload)

        # ---- plumbing ----
        def _preload(self):
            """Read the layer + build the mip pyramid right after the window
            opens, so the first paint/drag does not stall."""
            try:
                self._source.levels()
            except Exception:
                traceback.print_exc()
            return False

        def _update_ui(self):
            self.ok_btn.set_sensitive(bool(self.ed.doc.quads))
            for b in self.straight_btns:
                b.set_sensitive(self.ed.mode == PerspectiveEditor.WARP
                                and bool(self.ed.doc.quads))
            if self.ed.mode == PerspectiveEditor.LAYOUT:
                text = ("Drag: draw a quad / move a corner or side. "
                        "Shift+side: lengthen along perspective. "
                        "Wheel: pan, Ctrl+wheel: zoom.")
            else:
                text = ("Drag corner/side/inside; Shift+click side: lock "
                        "straight; Alt: move all; Ctrl+corner: "
                        "rotate. R (R R): rotate, X/Y/Z axis, type angle / "
                        "arrows / wheel, Enter/Esc. Shift+X/Y/Z: lock. "
                        "Wheel: pan, Ctrl+wheel: zoom.")
            self.hint.set_text(text)
            self.hint.set_tooltip_text(text)
            self.area.queue_draw()

        def _extent(self):
            """Image-space rect the preview covers: the layer, plus (in Warp
            with Auto-expand) everything the warped quads reach."""
            d = self.ed.doc
            if (self.ed.mode == PerspectiveEditor.WARP and self.ed.auto_expand
                    and d.quads):
                return d.expanded_rect()
            return 0, 0, int(round(d.w)), int(round(d.h))

        def _view_params(self):
            """Screen-aligned render window: (x0, y0, w, h, view_x, view_y,
            vs) or None when the image is entirely off screen.  One output
            pixel == one screen pixel, so the surface is drawn 1:1 (no
            resampling by cairo)."""
            a = self.area.get_allocation()
            v, d = self.ed.view, self.ed.doc
            ex0, ey0, ex1, ey1 = self._extent()
            x0 = max(0, int(math.floor(v.offx + ex0 * v.zoom)))
            y0 = max(0, int(math.floor(v.offy + ey0 * v.zoom)))
            x1 = min(a.width, int(math.ceil(v.offx + ex1 * v.zoom)))
            y1 = min(a.height, int(math.ceil(v.offy + ey1 * v.zoom)))
            if x1 <= x0 or y1 <= y0 or v.zoom <= 0:
                return None
            return (x0, y0, x1 - x0, y1 - y0,
                    (x0 - v.offx) / v.zoom, (y0 - v.offy) / v.zoom, v.zoom)

        def _sig(self, vp, warped):
            d = self.ed.doc
            return (tuple(round(x, 6) for x in vp), warped,
                    repr(d.verts), tuple(d.quads))

        def _render(self, hq):
            """Render the visible region at screen resolution; never raises
            and never retries a failing render for the same state."""
            ed = self.ed
            vp = self._view_params()
            if vp is None:
                self._prev.update(surf=None, key=None)
                return
            warped = ed.mode == PerspectiveEditor.WARP
            sig = self._sig(vp, warped)
            if self._prev["key"] == sig and (self._prev["hq"] or not hq):
                return
            if self._prev.get("fail") == (sig, hq):
                return
            x0, y0, ow, oh, vx, vy, vs = vp
            try:
                arr, n = (make_pwquads(_core, ed.doc) if warped and ed.doc.quads
                          else ((PwQuad * 1)(), 0))
                vis = (math.floor(vx), math.floor(vy),
                       math.ceil(vx + ow / vs) + 1, math.ceil(vy + oh / vs) + 1)
                src, sw, sh, ssc, ox, oy = self._source.pick(vs, arr, n, vis)
                cubic = bool(hq and vs > ssc * 1.0001)
                out = render_view(_core, ed.doc, src, sw, sh, ssc, ox, oy,
                                  vx, vy, vs, ow, oh, cubic, warped)
                surf = cairo.ImageSurface.create_for_data(
                    out, cairo.FORMAT_ARGB32, ow, oh, ow * 4)
                # not magnifying: high quality would give the same pixels
                hq = hq or not vs > ssc * 1.0001
            except Exception as e:
                traceback.print_exc()
                self._prev["fail"] = (sig, hq)
                self._prev["err"] = f"{type(e).__name__}: {e}"
                return
            self._prev.update(key=sig, surf=surf, keep=out, x0=x0, y0=y0,
                              hq=hq, fail=None, err=None)

        def _schedule_idle(self):
            if self._timer:
                GLib.source_remove(self._timer)
            self._timer = GLib.timeout_add(self.IDLE_MS, self._idle_render)
            return True

        def _idle_render(self):
            self._timer = 0
            self._render(True)
            self.area.queue_draw()
            return False

        # ---- toolbar ----
        def _on_mode(self, btn):
            self.ed.set_mode(PerspectiveEditor.LAYOUT if self.b_layout.get_active()
                             else PerspectiveEditor.WARP)
            self._update_ui()

        def _set_mode(self, mode):
            (self.b_layout if mode == PerspectiveEditor.LAYOUT
             else self.b_warp).set_active(True)

        def _on_ref_changed(self, combo, side):
            self._ref_mode[side] = max(0, combo.get_active())
            self._ref_images.pop(side, None)
            self.area.queue_draw()

        def _on_opacity(self, scale):
            self._opacity = scale.get_value() / 100.0
            self.area.queue_draw()

        # ---- reference layers ----
        @staticmethod
        def _argb_buffer(w, h):
            """(ctypes uint32 array, cairo surface drawing into it)."""
            buf = (ctypes.c_uint32 * (w * h))()
            return buf, cairo.ImageSurface.create_for_data(
                buf, cairo.FORMAT_ARGB32, w, h, w * 4)

        def _ref_image(self, side):
            """The chosen layers flattened over the image canvas, plus halved
            copies for zoomed-out views: (levels, x, y) in the edited layer's
            coordinates, or None.  Built once per choice."""
            if self._ref_mode[side] == REF_OFF:
                return None
            if side in self._ref_images:
                return self._ref_images[side]
            result = None
            try:
                stack = reference_stack(self.image.get_layers(),
                                        self.drawable.get_id())
                chosen = select_refs(stack, self.drawable.get_id(), side,
                                     self._ref_mode[side])
                if chosen:
                    W, H = self.image.get_width(), self.image.get_height()
                    f = min(1.0, REF_CAP / float(max(W, H)))
                    w, h = max(1, int(W * f)), max(1, int(H * f))
                    buf, surf = self._argb_buffer(w, h)
                    cr = cairo.Context(surf)
                    cr.scale(f, f)
                    for layer in chosen:
                        self._paint_layer(cr, layer)
                    surf.flush()
                    levels = [(buf, w, h, f)]
                    while min(w, h) >= 512:          # each half: box average
                        nw, nh = w // 2, h // 2
                        half, hsurf = self._argb_buffer(nw, nh)
                        cr = cairo.Context(hsurf)
                        cr.scale(0.5, 0.5)
                        cr.set_source_surface(surf, 0, 0)
                        cr.get_source().set_filter(cairo.FILTER_BILINEAR)
                        cr.paint()
                        hsurf.flush()
                        buf, surf, w, h = half, hsurf, nw, nh
                        levels.append((buf, w, h, levels[-1][3] / 2))
                    _ok, bx, by = self.drawable.get_offsets()
                    result = (levels, -bx, -by)
            except Exception:
                traceback.print_exc()
            self._ref_images[side] = result
            return result

        @staticmethod
        def _paint_layer(cr, layer):
            """One layer at its image position (normal mode, layer opacity)."""
            w, h = layer.get_width(), layer.get_height()
            _ok, x, y = layer.get_offsets()
            data = bytearray(layer.get_buffer().get(
                Gegl.Rectangle.new(0, 0, w, h), 1.0, "cairo-ARGB32",
                Gegl.AbyssPolicy.NONE))
            src = cairo.ImageSurface.create_for_data(
                data, cairo.FORMAT_ARGB32, w, h, w * 4)
            cr.set_source_surface(src, x, y)
            cr.get_source().set_filter(cairo.FILTER_BILINEAR)
            cr.paint_with_alpha(layer.get_opacity() / 100.0)
            cr.set_source_rgb(0, 0, 0)          # drop the reference to data
            src.finish()

        def _paint_stack(self, cr, a):
            """Layers below + edited layer (with opacity) + layers above.  With
            reference layers on, the native core composites them in one
            multi-threaded pass (cairo is far too slow at rescaling them)."""
            surf = self._prev["surf"]
            refs = {s: self._ref_image(s) for s in (-1, 1)}
            if refs[-1] is None and refs[1] is None:
                if surf is not None:
                    cr.set_source_surface(surf, self._prev["x0"],
                                          self._prev["y0"])
                    cr.paint_with_alpha(self._opacity)   # 1:1, no resampling
                return
            v = self.ed.view

            def ref(img):
                levels, x, y = img
                buf, w, h, scale = pick_level(levels, v.zoom)
                return (buf, w, h, *v.to_screen(x, y), v.zoom / scale, 1.0)

            layers = [ref(refs[-1])] if refs[-1] else []
            if surf is not None:
                layers.append((self._prev["keep"], surf.get_width(),
                               surf.get_height(), self._prev["x0"],
                               self._prev["y0"], 1.0, self._opacity))
            if refs[1]:
                layers.append(ref(refs[1]))
            w, h = max(1, a.width), max(1, a.height)
            out = composite_layers(_core, layers, w, h)
            frame = cairo.ImageSurface.create_for_data(
                out, cairo.FORMAT_ARGB32, w, h, w * 4)
            cr.set_source_surface(frame, 0, 0)
            cr.paint()
            cr.set_source_rgb(0, 0, 0)          # drop the reference to out
            frame.finish()

        def _on_auto_merge(self, btn):
            self.ed.auto_merge = btn.get_active()
            if self.ed.auto_merge:
                self.ed.merge_nearby()        # tidy what is already there
            self._update_ui()

        def _on_auto_expand(self, btn):
            self.ed.auto_expand = btn.get_active()
            self.area.queue_draw()

        def _on_snap_edges(self, btn):
            self.ed.snap_edges = btn.get_active()
            self._update_ui()

        def _on_snap_px(self, spin):
            self.ed.set_snap_px(spin.get_value())
            self.area.queue_draw()

        def _on_whole(self, *_):
            self.ed.add_whole_image()
            self._update_ui()

        def _on_delete(self, *_):
            self.ed.delete_selected()
            self._update_ui()

        def _on_straighten(self, _btn, kw):
            self.ed.auto_straighten(**kw)
            self._update_ui()
            self._schedule_idle()
            self.area.grab_focus()

        def _on_reset(self, *_):
            self.ed.reset_warp()
            self._update_ui()

        def _on_undo(self, *_):
            self.ed.undo()
            self._update_ui()

        def _on_redo(self, *_):
            self.ed.redo()
            self._update_ui()

        def _on_maximize(self, *_):
            if self._maximized:
                self.unmaximize()
            else:
                self.maximize()

        def _on_window_state(self, w, ev):
            m = bool(ev.new_window_state & Gdk.WindowState.MAXIMIZED)
            if m != self._maximized:
                self._maximized = m
                self._fit_pending = True            # next size-allocate fits
                self.btn_max.set_label("Restore" if m else "Maximize")
            return False

        def _on_fit(self, *_):
            a = self.area.get_allocation()
            self.ed.view.fit(self.ed.doc.w, self.ed.doc.h, a.width, a.height)
            self.area.queue_draw()

        def _on_size(self, w, alloc):
            self.ed.view_w = alloc.width
            if self._fit_pending and alloc.width > 50:
                self._fit_pending = False
                self.ed.view.fit(self.ed.doc.w, self.ed.doc.h,
                                 alloc.width, alloc.height)

        # ---- events ----
        def _on_key(self, w, ev):
            k = Gdk.keyval_name(ev.keyval) or ""
            ctrl = bool(ev.state & Gdk.ModifierType.CONTROL_MASK)
            shift = bool(ev.state & Gdk.ModifierType.SHIFT_MASK)
            if k in ("l", "L"):
                self._set_mode(PerspectiveEditor.LAYOUT)
            elif k in ("w", "W"):
                self._set_mode(PerspectiveEditor.WARP)
            elif not ctrl and self.ed._modal_rotation() is not None and (
                    k in ("Left", "Right", "Up", "Down", "Return", "KP_Enter",
                          "BackSpace")
                    or chr(Gdk.keyval_to_unicode(ev.keyval) or 32)
                    in "0123456789.,-"):
                if k in ("Left", "Right", "Up", "Down"):
                    self.ed.rotate_step(k.lower(), fine=shift)
                elif k in ("Return", "KP_Enter"):
                    self.ed.release()
                    self._update_ui()
                    self._schedule_idle()
                else:
                    self.ed.rotate_type(
                        "\b" if k == "BackSpace"
                        else chr(Gdk.keyval_to_unicode(ev.keyval)))
                self.area.queue_draw()
            elif k in ("Delete", "BackSpace"):
                self._on_delete()
            elif ctrl and k in ("z", "Z"):
                self._on_undo()
            elif ctrl and k in ("y", "Y"):
                self._on_redo()
            elif k.upper() in ("X", "Y", "Z") and not ctrl \
                    and self.ed.rotate_axis_key(k.upper(), shift):
                self.area.queue_draw()
            elif k in ("X", "Y", "Z") and shift and not ctrl \
                    and self.ed.mode == PerspectiveEditor.WARP:
                self.ed.toggle_axis_lock(k)
                self.area.queue_draw()
            elif k in ("r", "R") and not ctrl:
                px, py = self._last_ptr
                if self.ed.key_rotate(px, py):
                    self.area.queue_draw()
            elif k == "Escape" and self.ed.drag is not None:
                self.ed.cancel_drag()
                self._update_ui()
                self.area.queue_draw()
            else:
                return False
            return True

        def _on_press(self, w, ev):
            self.area.grab_focus()
            if ev.button == 3 and self.ed.drag is not None \
                    and self.ed.drag.get("modal"):
                self.ed.cancel_drag()                   # right click cancels
                self._update_ui()
                self.area.queue_draw()
                return True
            if ev.button in (2, 3):
                self._panning = (ev.x, ev.y, self.ed.view.offx, self.ed.view.offy)
                return True
            if ev.button != 1:
                return False
            self.ed.press(ev.x, ev.y,
                          bool(ev.state & Gdk.ModifierType.SHIFT_MASK),
                          bool(ev.state & Gdk.ModifierType.CONTROL_MASK),
                          bool(ev.state & Gdk.ModifierType.MOD1_MASK))
            self.area.queue_draw()
            return True

        def _on_motion(self, w, ev):
            self._last_ptr = (ev.x, ev.y)
            if self._panning:
                x0, y0, ox, oy = self._panning
                self.ed.view.offx = ox + ev.x - x0
                self.ed.view.offy = oy + ev.y - y0
                self.area.queue_draw()
            elif self.ed.drag is not None:
                # Only update the model; the preview is rendered at most once
                # per frame from the draw handler (no render per mouse event).
                self.ed.drag_to(ev.x, ev.y,
                                bool(ev.state & Gdk.ModifierType.SHIFT_MASK))
                self.area.queue_draw()
            return True

        def _on_release(self, w, ev):
            if self._panning and ev.button in (2, 3):
                self._panning = None
                self._schedule_idle()
                return True
            if ev.button == 1:
                self.ed.release()
                self._update_ui()
                if self.ed.mode == PerspectiveEditor.WARP:
                    self._schedule_idle()
            return True

        def _on_scroll(self, w, ev):
            """GIMP-style: wheel = pan vertically, Shift+wheel = pan
            horizontally, Ctrl+wheel = zoom at the pointer."""
            ctrl = bool(ev.state & Gdk.ModifierType.CONTROL_MASK)
            shift = bool(ev.state & Gdk.ModifierType.SHIFT_MASK)
            D = Gdk.ScrollDirection
            if ev.direction == D.SMOOTH:
                dx, dy = ev.delta_x, ev.delta_y
            else:
                dx, dy = {D.UP: (0, -1), D.DOWN: (0, 1),
                          D.LEFT: (-1, 0), D.RIGHT: (1, 0)}.get(
                              ev.direction, (0, 0))
            v = self.ed.view
            if not ctrl and self.ed._modal_rotation() is not None:
                turn = -(dy or dx)
                if turn:
                    self.ed.rotate_step("wheel", turn, fine=shift)
                    self.area.queue_draw()
                return True
            if ctrl:
                self.ed.view.zoom_at(ev.x, ev.y, 1.15 ** (-dy if dy else -dx))
                self._zoom_t = time.monotonic()
            else:
                step = 60.0                          # screen px per wheel notch
                if shift and not dx:
                    dx, dy = dy, 0                   # Shift+wheel -> horizontal
                v.offx -= dx * step
                v.offy -= dy * step
            self.area.queue_draw()
            return True

        # ---- drawing ----
        _checker_pattern = None

        @classmethod
        def _checker(cls, cr, x, y, w, h, cell=8):
            """Transparency checkerboard over the rect (x, y, w, h)."""
            if cls._checker_pattern is None:
                surf = cairo.ImageSurface(cairo.FORMAT_RGB24,
                                          cell * 2, cell * 2)
                c2 = cairo.Context(surf)
                c2.set_source_rgb(0.30, 0.30, 0.31)
                c2.paint()
                c2.set_source_rgb(0.23, 0.23, 0.24)
                c2.rectangle(0, 0, cell, cell)
                c2.rectangle(cell, cell, cell, cell)
                c2.fill()
                cls._checker_pattern = cairo.SurfacePattern(surf)
                cls._checker_pattern.set_extend(cairo.EXTEND_REPEAT)
            cr.save()
            cr.rectangle(x, y, w, h)
            cr.clip()
            cr.translate(x, y)
            cr.set_source(cls._checker_pattern)
            cr.paint()
            cr.restore()

        def _draw_axis_guides(self, cr, a):
            """Full-length coloured axis lines (same colours as the gizmo)
            through the warp's centre while an X/Y/Z choice is active."""
            ed = self.ed
            guides = ed.axis_guides()
            c = ed.guide_center() if guides else None
            if not guides or c is None:
                return
            far = math.hypot(a.width, a.height) * 2
            cr.save()
            for ax, ux, uy in guides:
                col = GIZ_COLORS[ax]
                cr.set_source_rgba(col[0], col[1], col[2], 0.85)
                if ux == 0.0 and uy == 0.0:            # points into the screen
                    cr.set_line_width(2)
                    cr.arc(c[0], c[1], 7, 0, 2 * math.pi)
                    cr.stroke()
                    continue
                cr.set_line_width(1.5)
                cr.move_to(c[0] - ux * far, c[1] - uy * far)
                cr.line_to(c[0] + ux * far, c[1] + uy * far)
                cr.stroke()
            cr.restore()

        def _draw_gizmo(self, cr):
            ed = self.ed
            if ed.mode != PerspectiveEditor.WARP or not ed.doc.quads:
                return
            gx, gy = ed.gizmo_center()
            cr.arc(gx, gy, GIZ_R + 14, 0, 2 * math.pi)
            cr.set_source_rgba(0.12, 0.12, 0.13, 0.55)
            cr.fill()
            cols = GIZ_COLORS
            cr.select_font_face("sans-serif", cairo.FONT_SLANT_NORMAL,
                                cairo.FONT_WEIGHT_BOLD)
            cr.set_font_size(11)
            for b in ed.gizmo_balls():                 # back to front
                col = cols[b["axis"]]
                al = 1.0 if b["z"] >= -1e-9 else 0.55   # far side is dimmer
                if b["sign"] > 0:
                    cr.set_line_width(2.2)
                    cr.set_source_rgba(col[0], col[1], col[2], al)
                    cr.move_to(gx, gy)
                    cr.line_to(b["x"], b["y"])
                    cr.stroke()
                    cr.new_path()
                    cr.arc(b["x"], b["y"], b["r"], 0, 2 * math.pi)
                    cr.set_source_rgba(col[0], col[1], col[2], al)
                    cr.fill()
                    cr.set_source_rgba(0.05, 0.05, 0.06, al)
                    ext = cr.text_extents(b["axis"])
                    cr.move_to(b["x"] - ext.width / 2 - ext.x_bearing,
                               b["y"] - ext.height / 2 - ext.y_bearing)
                    cr.show_text(b["axis"])
                    cr.new_path()
                else:                                   # negative: dark, no letter
                    cr.new_path()
                    cr.arc(b["x"], b["y"], b["r"], 0, 2 * math.pi)
                    cr.set_source_rgba(col[0] * 0.55, col[1] * 0.55,
                                       col[2] * 0.55, al * 0.9)
                    cr.fill()
                    cr.new_path()

        def _on_draw(self, w, cr):
            _watch_ack()                 # no-op unless opened by the watcher
            ed, v, doc = self.ed, self.ed.view, self.ed.doc
            a = self.area.get_allocation()
            cr.set_source_rgb(0.16, 0.16, 0.17)
            cr.paint()
            warped = ed.mode == PerspectiveEditor.WARP
            try:
                busy = (ed.drag is not None or self._panning is not None
                        or time.monotonic() - self._zoom_t < 0.25)
                vp = self._view_params()
                if vp is not None:
                    sig = self._sig(vp, warped)
                    fresh = self._prev["key"] == sig
                    if busy:
                        self._render(False)           # bilinear, screen-res
                        self._schedule_idle()
                    elif not fresh:
                        self._render(False)           # first paint / changed
                        self._schedule_idle()
                    elif not self._prev["hq"] and not self._timer:
                        self._schedule_idle()
            except Exception:
                traceback.print_exc()
            if self._prev.get("err"):
                cr.set_source_rgb(1, 0.45, 0.4)
                cr.move_to(12, 24)
                cr.show_text("Preview error: " + self._prev["err"][:150])
            ed.view_w = a.width
            ex0, ey0, ex1, ey1 = self._extent()
            cr.save()
            cr.translate(v.offx, v.offy)
            if warped:
                self._checker(cr, ex0 * v.zoom, ey0 * v.zoom,
                              (ex1 - ex0) * v.zoom, (ey1 - ey0) * v.zoom)
            else:
                cr.rectangle(0, 0, doc.w * v.zoom, doc.h * v.zoom)
                cr.set_source_rgb(0.25, 0.25, 0.26)
                cr.fill()
            cr.restore()
            cr.save()
            self._paint_stack(cr, a)
            cr.restore()

            def stroke_lines(segs, rgb, width):
                """Dark halo first, then the colour: visible on any image."""
                for w_, col in ((width + 2.0, (0, 0, 0, 0.55)),
                                (width, rgb + (1.0,))):
                    cr.set_line_width(w_)
                    cr.set_source_rgba(*col)
                    for (x0, y0), (x1, y1) in segs:
                        cr.move_to(x0, y0)
                        cr.line_to(x1, y1)
                    cr.stroke()

            for qi in range(len(doc.quads)):
                pts = doc.dst_quad(qi) if warped else doc.src_quad(qi)
                sel = (qi == doc.selected)
                rgb = (1.0, 0.75, 0.1) if sel else (1.0, 1.0, 1.0)
                sp = [v.to_screen(x, y) for x, y in pts]
                outline = [(sp[i], sp[(i + 1) % 4]) for i in range(4)]
                grid = [(v.to_screen(*p_), v.to_screen(*q_))
                        for p_, q_ in quad_grid_lines(pts)]
                cr.set_line_cap(cairo.LINE_CAP_ROUND)
                if not warped:                          # Warp: one unified shape
                    stroke_lines(grid, rgb, 1.2)
                stroke_lines(outline, rgb, 1.8 if sel else 1.4)
                for (x, y) in sp:
                    cr.new_sub_path()
                    cr.arc(x, y, 4.6, 0, 2 * math.pi)
                    cr.set_source_rgb(1, 1, 1)
                    cr.fill_preserve()
                    cr.set_source_rgb(0.1, 0.1, 0.1)
                    cr.set_line_width(1)
                    cr.stroke()
                if warped and sel:
                    for e in range(4):
                        mx = (sp[e][0] + sp[(e + 1) % 4][0]) / 2
                        my = (sp[e][1] + sp[(e + 1) % 4][1]) / 2
                        cr.arc(mx, my, 3.4, 0, 2 * math.pi)
                        cr.set_source_rgb(*rgb)
                        cr.fill_preserve()
                        cr.set_source_rgb(0.1, 0.1, 0.1)
                        cr.set_line_width(1)
                        cr.stroke()
            if warped:                                   # locked sides
                locked = [(v.to_screen(*doc.verts[a][2:4]),
                           v.to_screen(*doc.verts[b][2:4]))
                          for a, b in ed.active_locks()]
                if locked:
                    stroke_lines(locked, (0.2, 0.85, 1.0), 3.0)
            poly = ed.rubber_polygon()
            if poly:
                sp = [v.to_screen(x, y) for x, y in poly]
                cr.move_to(*sp[0])
                for q_ in sp[1:]:
                    cr.line_to(*q_)
                cr.close_path()
                cr.set_source_rgba(0.3, 0.7, 1, 0.12)
                cr.fill_preserve()
                cr.set_source_rgba(0.3, 0.7, 1, 0.95)
                cr.set_dash([5, 3])
                cr.set_line_width(1.4)
                cr.stroke()
                cr.set_dash([])
            self._draw_gizmo(cr)
            self._draw_axis_guides(cr, a)
            msg = ed.rotate_status()
            if msg:
                cr.set_source_rgb(1.0, 0.85, 0.35)
                cr.select_font_face("sans-serif", cairo.FONT_SLANT_NORMAL,
                                    cairo.FONT_WEIGHT_BOLD)
                cr.set_font_size(13)
                cr.move_to(14, a.height - 14)
                cr.show_text(msg)
            for (mx, my, kind) in ed.snap_marks():
                sx_, sy_ = v.to_screen(mx, my)
                cr.arc(sx_, sy_, 7 if kind == "vertex" else 5, 0, 2 * math.pi)
                cr.set_source_rgba(0.15, 0.9, 0.35, 0.35)
                cr.fill_preserve()
                cr.set_source_rgba(0.15, 0.9, 0.35, 1.0)
                cr.set_line_width(2)
                cr.stroke()
            return False

        # ---- apply ----
        def _expand_layer(self):
            """Auto-expand: grow the layer (transparent) up/left/down/right so
            the whole warped result fits, and move the document into the new
            layer coordinates.  No-op when nothing sticks out."""
            doc = self.ed.doc
            if not (self.ed.auto_expand and doc.quads):
                return
            x0, y0, x1, y1 = doc.expanded_rect()
            W, H = int(round(doc.w)), int(round(doc.h))
            if (x0, y0, x1, y1) == (0, 0, W, H):
                return
            lay = self.drawable
            try:
                if hasattr(lay, "has_alpha") and not lay.has_alpha():
                    lay.add_alpha()
                ok = lay.resize(x1 - x0, y1 - y0, -x0, -y0)
            except Exception as e:
                Gimp.message(f"Perspective Warp: could not expand the layer "
                             f"({e}); the result is cut at the layer border.")
                return
            if ok is False:
                Gimp.message("Perspective Warp: could not expand the layer; "
                             "the result is cut at the layer border.")
                return
            doc.shift(-x0, -y0, x1 - x0, y1 - y0)
            print(f"[perspective-warp] layer expanded {W}x{H} -> "
                  f"{x1 - x0}x{y1 - y0} (offset {-x0},{-y0})", flush=True)

        def apply_to_drawable(self):
            doc = self.ed.doc
            self.image.undo_group_start()
            try:
                self._expand_layer()
            finally:
                self.image.undo_group_end()
            js = doc.to_json_str()
            if not _gegl_op_available():
                raise RuntimeError(
                    "GEGL operation '%s' is not loaded.\nCopy perspective-warp.so "
                    "into ~/.local/share/gegl-0.4/plug-ins/ and restart GIMP."
                    % GEGL_OP_NAME)
            self.image.undo_group_start()
            try:
                filt = self.existing
                if filt is not None and self._existing_id is not None:
                    filt = next((f for f in _filters(self.drawable)
                                 if _filter_id(f) == self._existing_id), None)
                if filt is not None:
                    try:
                        filt.get_config().set_property("grid-json", js)
                        filt.update()
                    except Exception as e:
                        Gimp.message(f"Perspective Warp: could not update "
                                     f"filter ({e}); recreating.")
                        filt = None
                if filt is None:
                    filt = Gimp.DrawableFilter.new(self.drawable, GEGL_OP_NAME,
                                                   GEGL_OP_LABEL)
                    filt.get_config().set_property("grid-json", js)
                    try:
                        filt.set_visible(True)
                    except Exception:
                        pass
                    # Sync the config into the GEGL node BEFORE attaching it.
                    filt.update()
                    self.drawable.append_filter(filt)
                    filt.update()
                self.drawable.update(0, 0, int(doc.w), int(doc.h))
                if _find_filter(self.drawable) is None:
                    Gimp.message("Perspective Warp: the filter was not added "
                                 "to the layer (see GIMP's stderr).")
                else:
                    try:
                        back = filt.get_config().get_property("grid-json")
                    except Exception:
                        back = None
                    print(f"[perspective-warp] applied {len(doc.quads)} quad(s), "
                          f"{len(js)} bytes of grid-json "
                          f"(config readback {len(back) if back else 'EMPTY'}, "
                          f"op={GEGL_OP_NAME})", flush=True)
            finally:
                self.image.undo_group_end()
                Gimp.displays_flush()

    class PerspectiveWarpPlugin(Gimp.PlugIn):
        def do_set_i18n(self, procname):
            return True, 'gimp30-python', None

        _watch_mode = False

        def do_query_procedures(self):
            procs = [PLUG_IN_PROC]
            if _watch_enabled():
                procs.append(WATCH_PROC)
            return procs

        def do_init_procedures(self):
            return [WATCH_PROC] if _watch_enabled() else []

        # Persistent background procedure: opens this editor when the GEGL
        # options dialog of the filter is opened from the layer's fx list.
        def watch_run(self, procedure, config, data):
            try:
                procedure.persistent_ready()
                self.persistent_enable()
            except Exception as e:
                print(f"[perspective-warp] watcher init failed: {e}")
                return procedure.new_return_values(
                    Gimp.PDBStatusType.CANCEL, None)

            state = {"busy": False, "retries": 0}
            trigger = _watch_file("trigger")

            def fire():
                try:
                    with open(trigger, encoding="utf-8",
                              errors="replace") as fh:
                        parts = fh.read().split("\n", 1)
                    os.unlink(trigger)
                except FileNotFoundError:
                    return False
                except OSError:
                    # Windows: the C side may still hold the file open
                    if state["retries"] < 40:
                        state["retries"] += 1
                        GLib.timeout_add(25, fire)
                    return False
                state["retries"] = 0
                _WATCH_PENDING[0] = True
                if state["busy"]:          # an editor is open: just close
                    _watch_ack()
                    return False
                _watch_write("claim")      # C side now waits much longer
                target = _find_watch_target(
                    parts[1].strip() if len(parts) > 1 else "")
                if target is None:
                    _pswlog("watcher: no target")
                    _watch_ack()
                    return False
                state["busy"] = True
                try:
                    self._watch_mode = True
                    self.run(procedure, Gimp.RunMode.INTERACTIVE,
                             target[0], [target[1]], None, None)
                except Exception:
                    traceback.print_exc()
                finally:
                    self._watch_mode = False
                    state["busy"] = False
                    _watch_ack()           # no-op if sent on first draw
                    target = None
                    _release_memory()
                return False

            def on_event(_mon, gfile, other, event):
                # g_file_set_contents() writes a temp file and renames it, so
                # the trigger can show up as CREATED, MOVED_IN or RENAMED.
                names = {f.get_basename() for f in (gfile, other)
                         if f is not None}
                if WATCH_TRIGGER_NAME in names and event in (
                        Gio.FileMonitorEvent.CREATED,
                        Gio.FileMonitorEvent.CHANGES_DONE_HINT,
                        Gio.FileMonitorEvent.CHANGED,
                        Gio.FileMonitorEvent.RENAMED,
                        Gio.FileMonitorEvent.MOVED_IN):
                    GLib.idle_add(fire, priority=GLib.PRIORITY_HIGH)

            # load GTK once shortly after start-up so the first open is quick
            def prewarm():
                try:
                    GimpUi.init(PLUG_IN_BINARY)
                except Exception:
                    traceback.print_exc()
                return False

            if os.environ.get("PSW_WATCH_PREWARM", "1") != "0":
                GLib.timeout_add_seconds(3, prewarm)
            try:
                os.unlink(trigger)         # stale, from a crashed session
            except OSError:
                pass
            try:
                monitor = Gio.File.new_for_path(
                    GLib.get_tmp_dir()).monitor_directory(
                        Gio.FileMonitorFlags.WATCH_MOVES, None)
                monitor.connect("changed", on_event)
                self._monitor = monitor    # keep alive
            except Exception as e:
                print(f"[perspective-warp] file monitor unavailable ({e}); "
                      "polling")
                GLib.timeout_add(
                    500,
                    lambda: (os.path.exists(trigger) and fire(), True)[1])
            GLib.MainLoop().run()
            return procedure.new_return_values(
                Gimp.PDBStatusType.SUCCESS, None)

        def do_create_procedure(self, name):
            if name == WATCH_PROC:
                p = Gimp.Procedure.new(self, name,
                                       Gimp.PDBProcType.PERSISTENT,
                                       self.watch_run, None)
                p.set_documentation(
                    "Perspective Warp background watcher",
                    "Opens the Perspective Warp editor when its filter is "
                    "opened from the layer's fx list.", name)
                p.set_attribution("Hex", "Hex", "2026")
                return p
            if name != PLUG_IN_PROC:
                return None
            p = Gimp.ImageProcedure.new(self, name, Gimp.PDBProcType.PLUGIN,
                                        self.run, None)
            p.set_image_types("RGB*, GRAY*, INDEXED*")
            p.set_sensitivity_mask(Gimp.ProcedureSensitivityMask.DRAWABLE |
                                   Gimp.ProcedureSensitivityMask.DRAWABLES)
            p.set_menu_label("_Perspective Warp...")
            p.add_menu_path("<Image>/Filters/Deform")
            p.set_attribution("Hex", "Hex", "2026")
            p.set_documentation(
                "Photoshop-style Perspective Warp",
                "Draw quads (Layout), then drag corners/edges (Warp). "
                "Non-destructive GEGL filter, re-editable from the layer.",
                PLUG_IN_PROC)
            return p

        def run(self, procedure, run_mode, image, drawables, config, data):
            if run_mode == Gimp.RunMode.NONINTERACTIVE:
                return procedure.new_return_values(
                    Gimp.PDBStatusType.CANCEL, None)
            if len(drawables) != 1 or not isinstance(drawables[0], Gimp.Drawable):
                Gimp.message("Perspective Warp requires exactly one layer.")
                return procedure.new_return_values(
                    Gimp.PDBStatusType.CANCEL, None)
            if _core is None:
                Gimp.message("Perspective Warp: native core unavailable.\n%s"
                             % _CORE_ERROR)
                return procedure.new_return_values(
                    Gimp.PDBStatusType.CANCEL, None)
            try:
                GimpUi.init(PLUG_IN_BINARY)
                dlg = PerspectiveWarpWindow(image, drawables[0],
                                            from_fx=self._watch_mode)
            except Exception as e:
                traceback.print_exc()
                Gimp.message(f"Perspective Warp error:\n{e}")
                return procedure.new_return_values(
                    Gimp.PDBStatusType.CANCEL, None)
            # The watcher process started with GIMP, so its parent-window
            # handle is stale; on Wayland using it is a fatal protocol error.
            if not self._watch_mode:
                GimpUi.window_set_transient(dlg)
            resp = dlg.run()
            ok = resp == Gtk.ResponseType.OK
            if ok:
                try:
                    dlg.apply_to_drawable()
                except Exception as e:
                    traceback.print_exc()
                    Gimp.message(f"Perspective Warp apply error: {e}")
            dlg.destroy()
            return procedure.new_return_values(
                Gimp.PDBStatusType.SUCCESS if ok else Gimp.PDBStatusType.CANCEL,
                None)

    if __name__ == '__main__':
        Gimp.main(PerspectiveWarpPlugin.__gtype__, sys.argv)
