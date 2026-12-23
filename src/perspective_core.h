/* perspective_core.h - Piecewise homography + mesh energy-minimization warp core.
 *
 * Pure C, no GEGL dependency. Used by the GEGL operation (gegl/perspective-warp.c)
 * and by unit tests (tests/).
 */

#ifndef PERSPECTIVE_CORE_H
#define PERSPECTIVE_CORE_H

#include <stddef.h>
#include <stdint.h>

#ifdef _WIN32
# define PW_EXPORT __declspec(dllexport)
#else
# define PW_EXPORT __attribute__((visibility("default")))
#endif

/* Library ABI number: checked by the Python dialog via ctypes so that a
   mismatched .py/.so pair fails with a clear message instead of crashing.
   8: PwQuad.vacate (transparent source area, seamless quad borders).
   2: pw_warp_row takes full extent dimensions (full_w/full_h).
   3: pw_warp_row reads a source sub-region (src_x0/src_y0/src_stride);
      new pw_required_source() tells callers which region they need.
   6: adds pw_downscale_float() (box-filter downscale for the preview).
   5: same API as 4 but the quad functions were fixed (tight required
      source, correct preview scaling/rows, n==0 = identity): an ABI-4
      core must not be used with this Python file.
   4: piecewise quad warp (the "quad" model): PwQuad/pw_quad_prepare(),
      pw_quads_warp_row(), pw_quads_required_source(),
      pw_quads_render_preview(). Row functions also take the packed
      source height (buf_h) for clamping: sub-buffers may be narrower
      than src_w, so bilinear taps clamp to the packed bounds
      [src_x0, src_x0+src_stride) x [src_y0, +buf_h). */
PW_EXPORT int pw_core_abi (void);

typedef struct { double x, y; } PwVec2;

/* ------------------------------------------------------------------
 * Homography (projective transform), row-major 3x3: H[r*3+c].
 * ------------------------------------------------------------------ */

/* Compute H such that dst ~ H * src for the four point pairs.
   src/dst are ordered corner points. Returns 0 on success, -1 if the
   configuration is degenerate (e.g. collinear correspondences). */
PW_EXPORT int pw_homography_from_corners (const double src[4][2],
                                          const double dst[4][2],
                                          double H[9]);

/* Apply H with perspective division. Returns 0 on success, -1 if degenerate. */
PW_EXPORT int pw_homography_apply (const double H[9],
                                   double sx, double sy,
                                   double *dx, double *dy);

/* Invert H in place-safe fashion (Hi may alias H). Returns 0 or -1. */
PW_EXPORT int pw_homography_invert (const double H[9], double Hi[9]);

/* ------------------------------------------------------------------
 * Mesh energy solver.
 *
 * Vertices are a (cols+1) x (rows+1) grid over [0,w] x [0,h]. The solve
 * minimizes the Laplace interpolation energy of the displacements
 *   E = sum_edges |(p_i - p_j) - (s_i - s_j)|^2,   s = seed positions,
 * i.e. d = p - s obeys the discrete Laplace equation with hard Dirichlet
 * values d_v = target_v - s_v at pinned vertices; it is solved exactly by
 * banded Cholesky, like arap_grid.c in puppet-warp. Pinning a vertex at its
 * seed leaves the mesh unchanged; free vertices interpolate between the
 * pinned displacements.
 * pw_mesh_seed_homography stores the projected grid as the seed (regular
 * grid when fewer than four corners are pinned) before pin targets overwrite
 * pos; the solver then returns pos = seed + d.
 * ------------------------------------------------------------------ */

typedef struct PwMesh PwMesh;

/* Create a mesh; rest positions are uniform over [0,w]x[0,h]. w,h <= 0 or
   cols/rows < 1 -> NULL. */
PW_EXPORT PwMesh *pw_mesh_new (int cols, int rows, double w, double h);

/* Pin vertex (i,j) to target (tx,ty). Replaces a previous pin at the same
   vertex. Returns 0 on success, -1 if out of range. */
PW_EXPORT int pw_mesh_pin_at (PwMesh *m, int i, int j, double tx, double ty);

/* Store the seed configuration: project every vertex through the corner
   homography into m->seed (regular grid when fewer than four corners are
   pinned), then overwrite pos with the pin targets at pinned vertices.
   Call after all pw_mesh_pin_at calls. Returns 0 or -1. */
PW_EXPORT int pw_mesh_seed_homography (PwMesh *m);

/* Seed positions stored by pw_mesh_seed_homography (the regular grid until
   it runs); *n_out receives m->n, may be NULL. */
PW_EXPORT const PwVec2 *pw_mesh_seeds (const PwMesh *m, int *n_out);

/* Per-vertex pin flags (1 where pw_mesh_pin_at was called); *n_out receives
   m->n, may be NULL. */
PW_EXPORT const unsigned char *pw_mesh_pinned (const PwMesh *m, int *n_out);

/* Solve the Laplace system for d = pos - seed with hard Dirichlet values at
   pinned vertices, then pos = seed + d. stiffness is reserved for future
   soft pins: it must be > 0 and is otherwise unused.

   Returns 0 on success; -1 on invalid input (m == NULL or stiffness <= 0,
   pos untouched); -2 when the system is singular (no pins at all, or a free
   vertex group disconnected from any pin) — in that case pos is restored to
   seed, so it never contains NaN or garbage after a -2. */
PW_EXPORT int pw_mesh_solve (PwMesh *m, double stiffness);

/* Final vertex positions in row-major order ((j*(cols+1)) + i). Valid after
   solve. NULL if no mesh. */
PW_EXPORT const PwVec2 *pw_mesh_verts (const PwMesh *m, int *n_out);

/* Mesh dimensions. */
PW_EXPORT int pw_mesh_cols (const PwMesh *m);
PW_EXPORT int pw_mesh_rows (const PwMesh *m);
PW_EXPORT int pw_mesh_n (const PwMesh *m);

/* Internal homography helpers reused by the mesh seeding (row-major 3x3). */
PW_EXPORT int pw_homography_solve (const double A[8][8], const double b[8],
                                   double x[8]);
PW_EXPORT void pw_homography_project (const double H[9], double sx, double sy,
                                      double *dx, double *dy);

PW_EXPORT void pw_mesh_free (PwMesh *m);

/* Continuous source coordinates (fx, fy) sampled for destination point
   (px, py) in extent space; pixel centres map through the solved mesh as
   fx = su*src_w/cols - 0.5. Returns 0, or -1 if degenerate. */
PW_EXPORT int pw_mesh_src_at (const PwVec2 *verts, int cols, int rows,
                              double mesh_w, double mesh_h,
                              int src_w, int src_h,
                              double px, double py,
                              float *fx, float *fy);

/* ------------------------------------------------------------------
 * Row-wise warp: sample src into dst for one output row using the mesh
 * as the backward map (bilinear interpolation of inverse positions).
 * ------------------------------------------------------------------ */

/* For output row oy in [0, out_h): compute source positions by inverting
   the mesh bilinearly per pixel, then sample. `verts` is the solved mesh
   (pw_mesh_verts), a (cols+1)x(rows+1) grid of destination positions; the
   output covers [0,mesh_w]x[0,mesh_h] in destination space. Out-of-range
   pixels clamp to the nearest valid source sample. `channels` is the number
   of float channels per pixel (e.g. 4 for RGBA). `full_w`/`full_h` are the
   dimensions of the FULL destination extent; destination positions are
   mesh_w*(x_off+ox+0.5)/full_w so tiled processing stays consistent with
   the mesh mapping regardless of tile size.

   Source access (ABI 3): `src` may be a sub-buffer whose row stride is
   `src_stride` floats and whose top-left pixel sits at full-image
   coordinates (src_x0, src_y0); bilinear taps clamp to the packed bounds
   [src_x0, src_x0+src_stride) x [src_y0, src_y0+buf_h) where buf_h is the
   packed source height (ABI 4). Returns 0 or -1 on bad arguments.

   Sub-region selection: see pw_required_source below. */
PW_EXPORT int pw_warp_row (const PwVec2 *verts, int cols, int rows,
                           double mesh_w, double mesh_h,
                           double full_w, double full_h,
                           const float *src, int src_w, int src_h, int channels,
                           int src_x0, int src_y0, int src_stride, int buf_h,
                           int oy, int out_w, int out_h, int x_off, int y_off,
                           float *dst_row);

/* Render the whole mesh warp into an ARGB32 preview buffer at cairo's native
 * order (bytes B, G, R, A per pixel == little-endian uint32 0xAARRGGBB,
 * premultiplied alpha) at
 * resolution out_w x out_h, using the same backward map as pw_warp_row:
 * output pixel (ox, oy) maps to extent coordinates ((ox+0.5)*mesh_w/out_w,
 * (oy+0.5)*mesh_h/out_h). Source pixels are floats in [0,1] with `channels`
 * channels each (3 or 4; a missing alpha channel is treated as opaque).
 * dst rows are dst_stride uint32 values apart. Returns 0 on success, -1 on
 * bad arguments. */
PW_EXPORT int pw_render_preview (const PwVec2 *verts, int cols, int rows,
                                 double mesh_w, double mesh_h,
                                 const float *src, int src_w, int src_h,
                                 int channels,
                                 int out_w, int out_h,
                                 uint32_t *dst, int dst_stride);

/* Smallest axis-aligned source rectangle [x0,x1) x [y0,y1), clipped to
 * [0,src_w) x [0,src_h), that contains every bilinear tap of every target
 * pixel whose centre lies in the destination ROI
 * [roi_x, roi_x+roi_w) x [roi_y, roi_y+roi_h).
 *
 * Every target pixel centre in the ROI is mapped through the same bilinear
 * inverse as pw_warp_row (mesh_invert_bil), and the exact source coordinates
 * it samples — including the floor/ceil taps of bilinear interpolation — are
 * unioned into the result, clipped to the image. An adaptive stride keeps the
 * sampling cost linear in the ROI area for large ROIs; degenerate or empty
 * ROIs fall back to the whole image. Returns 0 on success, -1 on bad
 * arguments. */
PW_EXPORT int pw_required_source (const PwVec2 *verts, int cols, int rows,
                                  double mesh_w, double mesh_h,
                                  int src_w, int src_h,
                                  int roi_x, int roi_y, int roi_w, int roi_h,
                                  int *x0, int *y0, int *x1, int *y1);

/* ------------------------------------------------------------------
 * Piecewise quad warp (ABI 4): Photoshop-style Perspective Warp.
 *
 * A quad maps four source corners to four destination corners through one
 * homography. Quads are composited in order: later quads paint over earlier
 * ones; pixels outside every quad keep the original image.
 * ------------------------------------------------------------------ */

typedef struct {
  double s[4][2];           /* source corners, continuous pixel coords    */
  double d[4][2];           /* destination corners (same vertex order)    */
  double Hinv[9];           /* dst -> src homography (row-major 3x3)      */
  int ok;                   /* 1 after a successful pw_quad_prepare()     */
  int vacate;               /* ABI 8: 1 = the SOURCE quad area is cleared to
                               transparent before the quads are painted, and
                               edges overlap by half a pixel so adjacent
                               quads leave no seam. 0 = classic behaviour
                               (pixels outside the destination quads keep the
                               original image). Not touched by prepare(). */
} PwQuad;

/* Compute the source->destination homography from s/d and store its inverse
   (dst -> src) in Hinv. Sets q->ok = 1 on success, 0 on failure.
   Returns 0, or -1 if q is NULL/has non-finite corners or either quad is
   degenerate: non-convex (bow-tie / reflex vertex), ~zero area, or a
   singular correspondence. */
PW_EXPORT int pw_quad_prepare (PwQuad *q);

/* Backward-map one output row of the full extent through n quads.
 *
 * Destination pixel centres live in full-image pixel space: output pixel
 * (x_off+ox, y_off+oy) maps to (x_off+ox+0.5, y_off+oy+0.5). Each dst_row
 * starts as the ORIGINAL image sample at the same location; then, for every
 * quad in order (later quads on top), pixels inside the destination quad are
 * blended toward the sample of the source quad through Hinv:
 *
 *   coverage c = clamp(0.5 + signed distance to the nearest destination
 *                    edge, 0, 1)            (one-pixel antialiasing)
 *   dst = lerp(dst, bilinear(Hinv(x, y)), c)
 *
 * Bilinear sampling clamps to the packed source bounds: [src_x0,
 * src_x0+src_stride) x [src_y0, src_y0+buf_h). Returns 0 on success, -1 on
 * bad args.
 */
/* ABI 8: like pw_quads_warp_row, but the untouched ("identity") pixels come
   from their own packed buffer `base` (origin base_x0/base_y0, base_stride x
   base_h) instead of from `src`: the tile itself and the area it samples
   from can then be read as two small rectangles instead of one huge union.
   pw_quads_required_samples() is pw_quads_required_source() WITHOUT the ROI
   itself; it returns an empty rectangle (x1 == x0) when no quad paints
   anything in the ROI (then pass any 1-pixel buffer as src). */
PW_EXPORT int pw_quads_warp_row2 (const PwQuad *q, int n,
                                  double full_w, double full_h,
                                  const float *src, int src_w, int src_h,
                                  int channels,
                                  int src_x0, int src_y0, int src_stride,
                                  int buf_h,
                                  const float *base, int base_x0, int base_y0,
                                  int base_stride, int base_h,
                                  int oy, int out_w, int x_off, int y_off,
                                  float *dst_row);
PW_EXPORT int pw_quads_required_samples (const PwQuad *q, int n,
                                         int src_w, int src_h,
                                         int roi_x, int roi_y,
                                         int roi_w, int roi_h,
                                         int *x0, int *y0, int *x1, int *y1);

PW_EXPORT int pw_quads_warp_row (const PwQuad *q, int n,
                                 double full_w, double full_h,
                                 const float *src, int src_w, int src_h,
                                 int channels,
                                 int src_x0, int src_y0, int src_stride,
                                 int buf_h,
                                 int oy, int out_w, int x_off, int y_off,
                                 float *dst_row);

/* Smallest source rectangle [x0,x1) x [y0,y1), clipped to the image, that
   covers every bilinear tap of the target ROI [roi_x,roi_y,roi_w,roi_h):
   the ROI itself (identity pixels) unioned with the bounding boxes of all
   quads whose destination bbox intersects the ROI (each grown by 2px for
   antialiasing). Empty quads/ROIs fall back to the whole image.
   Returns 0 on success, -1 on bad args. */
PW_EXPORT int pw_quads_required_source (const PwQuad *q, int n,
                                        int src_w, int src_h,
                                        int roi_x, int roi_y, int roi_w,
                                        int roi_h,
                                        int *x0, int *y0, int *x1, int *y1);

/* Quad preview: ARGB32 premultiplied 0xAARRGGBB at out_w x out_h, dst rows
   dst_stride uint32s apart. The quads are in FULL-image coordinates
   (full_w x full_h); src is the layer downscaled to src_w x src_h and the
   output must have the same size (out_w == src_w, out_h == src_h): the quads
   are scaled into preview space internally. n == 0 renders the plain image.
   Returns 0 on success, -1 on bad arguments. */
PW_EXPORT int pw_quads_render_preview (const PwQuad *q, int n,
                                       double full_w, double full_h,
                                       const float *src, int src_w,
                                       int src_h, int channels,
                                       int out_w, int out_h,
                                       uint32_t *dst, int dst_stride);


/* Area-averaged downscale of a packed float image (alpha-weighted colour for
   4 channels). Returns 0 or -1 on bad arguments. */
PW_EXPORT int pw_downscale_float (const float *src, int W, int H,
                                  int channels, float *dst, int pw, int ph);

/* ABI 7: render the VISIBLE region at screen resolution.
 *
 * The quads are in FULL-image coordinates. Output pixel (ox, oy) of the
 * out_w x out_h ARGB32 (premultiplied) surface covers the image point
 *   (view_x + (ox + 0.5) / vs, view_y + (oy + 0.5) / vs),
 * i.e. vs = screen pixels per image pixel and (view_x, view_y) is the image
 * coordinate of the surface's top-left corner.
 *
 * `src` is a src_w x src_h float image at scale `ssc` (source pixels per
 * image pixel; 1.0 = native, 0.5 = half-resolution level). Its top-left
 * pixel sits at (src_x0, src_y0) in that scaled space, so it may be a
 * sub-region of the level image. Taps outside the buffer clamp to its edge:
 * callers must supply a region covering the sampled area (use
 * pw_quads_required_source for the visible image rect, grown by 2 px).
 * cubic != 0 selects Catmull-Rom (use when magnifying: vs > ssc), otherwise
 * bilinear (use on a mip level when minifying). Edge antialiasing is one
 * SCREEN pixel wide. n == 0 renders the plain image. Returns 0 or -1.
 */
/* ABI 8: like pw_quads_render_view, plus the layer size img_w x img_h (image
   pixels): everything outside [0,img_w] x [0,img_h] starts out transparent
   instead of repeating the edge pixels (img_w <= 0: unbounded). */
PW_EXPORT int pw_quads_render_view_ex (const PwQuad *q, int n,
                                       const float *src, int src_w, int src_h,
                                       int channels,
                                       double src_x0, double src_y0,
                                       double ssc,
                                       double view_x, double view_y, double vs,
                                       int cubic, int out_w, int out_h,
                                       uint32_t *dst, int dst_stride,
                                       double img_w, double img_h);

PW_EXPORT int pw_quads_render_view (const PwQuad *q, int n,
                                    const float *src, int src_w, int src_h,
                                    int channels,
                                    double src_x0, double src_y0, double ssc,
                                    double view_x, double view_y, double vs,
                                    int cubic,
                                    int out_w, int out_h,
                                    uint32_t *dst, int dst_stride);

/* One picture of the editor's layer stack: premultiplied ARGB32 (cairo
 * layout), placed so that source pixel (0,0) starts at (x, y) on screen and
 * each source pixel covers `zoom` screen pixels. */
typedef struct
{
  const uint32_t *px;
  int32_t         w, h;           /* also the row stride: w pixels */
  double          x, y, zoom;
  double          opacity;        /* 0..1 */
} PwLayer;

/* Clear dst (out_w x out_h) and composite l[0..n-1] source-over, in order.
 * Returns 0, or -1 on bad arguments. */
PW_EXPORT int pw_composite_layers (const PwLayer *l, int n, uint32_t *dst,
                                   int out_w, int out_h, int dst_stride);

#endif
