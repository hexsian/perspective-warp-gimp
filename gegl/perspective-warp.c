/* perspective-warp.c - GEGL operation custom:perspective-warp.
 *
 * Combines piecewise homography (corner pins) with mesh energy
 * minimization (banded Cholesky over an ARAP-like grid, see core).
 * State lives in the `grid_json` property:
 *   {"cols":4,"rows":3,"targets":[[col,row,x,y],...]}
 * targets pin grid vertices (x,y in destination/image space). */

#ifdef GEGL_PROPERTIES

property_string (grid_json, "Grid JSON", "")
  description ("Pin list for the warp grid: {\"cols\":N,\"rows\":M,"
               "\"targets\":[[col,row,x,y],...]} in image space.")

#else

#define GEGL_OP_FILTER
#define GEGL_OP_NAME     perspective_warp
#define GEGL_OP_C_FILE   "perspective-warp.c"

#include <gegl-plugin.h>
#include "../src/perspective_core.h"
#include "gegl-op.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

/* Filter-dialog watcher (needs GTK; the build adds -DPW_HAVE_GTK). */
#ifdef PW_HAVE_GTK
# include <gtk/gtk.h>
# include <glib/gstdio.h>
# ifdef _WIN32
#  include <windows.h>
# endif
#endif

typedef struct
{
  int   cols, rows;      /* grid resolution */
  int   n_targets;
  int  *t_col, *t_row;   /* vertex indices */
  double *t_x, *t_y;     /* destination positions */
} WarpGrid;

/* Solved mesh cache. process() runs on tiles in parallel, so the cache is
   guarded by a mutex and keyed by grid_json + extent size. Callers get a
   private copy of the vertex array (the cached mesh stays owned by the
   cache). */
typedef struct
{
  char   *json;
  int     w, h;
  PwMesh *mesh;          /* NULL when v2 or empty */
  PwQuad *quads;         /* non-NULL only for v2 ("quads") JSON */
  int     n_quads;
  gboolean v2;           /* cached document was v2 (even with 0 valid quads) */
} MeshCache;

static GMutex mesh_cache_lock;
static MeshCache mesh_cache = { NULL, 0, 0, NULL, NULL, 0, FALSE };

/* Everything a tile worker needs from the cached mesh, copied while the
   cache lock is still held (see mesh_view_for). */
typedef struct
{
  PwVec2 *verts;   /* private copy; caller g_free()s */
  int n, cols, rows;
  PwQuad *quads;   /* private copy for v2; caller g_free()s (NULL if none) */
  int n_quads;
  gboolean v2;     /* TRUE when the JSON used the "quads" format */
} MeshView;
#define MESH_VIEW_EMPTY ((MeshView) { NULL, 0, 0, 0, NULL, 0, FALSE })

static void
warp_grid_free (WarpGrid *g)
{
  free (g->t_col); free (g->t_row); free (g->t_x); free (g->t_y);
  memset (g, 0, sizeof *g);
}

static void
mesh_cache_clear (void)
{
  free (mesh_cache.json);
  if (mesh_cache.mesh)
    pw_mesh_free (mesh_cache.mesh);
  free (mesh_cache.quads);
  memset (&mesh_cache, 0, sizeof mesh_cache);
}

/* Parser for the v2 quad format: {"v":2,"verts":[[sx,sy,dx,dy],...],
   "quads":[[a,b,c,d],...]}. Structural errors make the whole document
   invalid (the caller falls back to a passthrough copy); per-quad
   degeneracy (bow-tie, zero area) is dropped individually, so only quads
   that survive pw_quad_prepare() are kept. On success *out is a
   g_malloc0()'d array (g_free() by the caller; NULL when no quad survived)
   of *n_out prepared quads. Arrays grow dynamically up to the limits. */
#define PW_MAX_VERTS 4096
#define PW_MAX_QUADS 1024

static gboolean
parse_v2_quads (const char *json, PwQuad **out, int *n_out)
{
  const char *vp = strstr (json, "\"verts\"");
  const char *qp = strstr (json, "\"quads\"");
  /* optional "vac": 1 -> the source area is cleared (transparent) */
  int vacate = 0;
  {
    const char *vc = strstr (json, "\"vac\"");
    if (vc && (vc = strchr (vc, ':')))
      {
        vc++;
        while (*vc == ' ') vc++;
        vacate = (*vc == '1');
      }
  }
  if (!vp || !(vp = strchr (vp, '[')))
    return FALSE;
  if (!qp || !(qp = strchr (qp, '[')))
    return FALSE;

  int vcap = 16, nv = 0, qcap = 8, nq = 0;
  double (*verts)[4] = malloc ((size_t) vcap * sizeof *verts);
  int (*idx)[4] = malloc ((size_t) qcap * sizeof *idx);
  PwQuad *quads = NULL;
  gboolean ok = FALSE;
  int kept = 0;
  char *e;

  if (!verts || !idx)
    goto done;

  vp++;
  for (;;)
    {
      while (*vp == ' ' || *vp == '\t' || *vp == '\n' || *vp == '\r' || *vp == ',')
        vp++;
      if (*vp == ']')
        break;
      if (*vp != '[')
        goto done;
      vp++;
      double v[4];
      for (int k = 0; k < 4; k++)
        {
          while (*vp == ' ' || *vp == '\t' || *vp == '\n' || *vp == '\r' || *vp == ',')
            vp++;
          v[k] = g_ascii_strtod (vp, &e);
          if (e == vp || !isfinite (v[k]))
            goto done;
          vp = e;
        }
      while (*vp == ' ' || *vp == '\t' || *vp == '\n' || *vp == '\r')
        vp++;
      if (*vp != ']')
        goto done;
      vp++;
      if (nv >= PW_MAX_VERTS)
        goto done;
      if (nv == vcap)
        {
          vcap *= 2;
          double (*nvp)[4] = realloc (verts, (size_t) vcap * sizeof *verts);
          if (!nvp)
            goto done;
          verts = nvp;
        }
      memcpy (verts[nv++], v, sizeof v);
    }
  if (!nv)
    goto done;

  qp++;
  for (;;)
    {
      while (*qp == ' ' || *qp == '\t' || *qp == '\n' || *qp == '\r' || *qp == ',')
        qp++;
      if (*qp == ']')
        break;
      if (*qp != '[')
        goto done;
      qp++;
      int id[4];
      for (int k = 0; k < 4; k++)
        {
          while (*qp == ' ' || *qp == '\t' || *qp == '\n' || *qp == '\r' || *qp == ',')
            qp++;
          long val = strtol (qp, &e, 10);
          if (e == qp || val < 0 || val >= nv)
            goto done;
          id[k] = (int) val;
          qp = e;
        }
      while (*qp == ' ' || *qp == '\t' || *qp == '\n' || *qp == '\r')
        qp++;
      if (*qp != ']')
        goto done;
      qp++;
      if (nq >= PW_MAX_QUADS)
        goto done;
      if (nq == qcap)
        {
          qcap *= 2;
          int (*nip)[4] = realloc (idx, (size_t) qcap * sizeof *idx);
          if (!nip)
            goto done;
          idx = nip;
        }
      memcpy (idx[nq++], id, sizeof id);
    }
  if (!nq)
    goto done;

  quads = g_malloc0 ((gsize) nq * sizeof (PwQuad));
  for (int i = 0; i < nq; i++)
    {
      PwQuad tmp;
      memset (&tmp, 0, sizeof tmp);
      for (int k = 0; k < 4; k++)
        {
          tmp.s[k][0] = verts[idx[i][k]][0];
          tmp.s[k][1] = verts[idx[i][k]][1];
          tmp.d[k][0] = verts[idx[i][k]][2];
          tmp.d[k][1] = verts[idx[i][k]][3];
        }
      tmp.vacate = vacate;
      if (pw_quad_prepare (&tmp) == 0 && tmp.ok)
        quads[kept++] = tmp;
    }
  if (kept == 0)
    {
      g_free (quads);
      quads = NULL;
    }
  *out = quads;
  *n_out = kept;
  ok = TRUE;

done:
  free (verts);
  free (idx);
  return ok;
}

static WarpGrid
parse_grid (const char *json, int img_w, int img_h)
{
  WarpGrid g = {0};
  const char *p = json;
  int cols = 4, rows = 3;
  char *e;
  const char *k;
  if ((k = strstr (p, "\"cols\""))) { k = strchr (k, ':'); long v = k ? strtol (k + 1, &e, 10) : 0; if (v > 0) cols = (int) v; }
  if ((k = strstr (p, "\"rows\""))) { k = strchr (k, ':'); long v = k ? strtol (k + 1, &e, 10) : 0; if (v > 0) rows = (int) v; }
  /* defaults: identity mesh over the image */
  g.cols = cols; g.rows = rows;
  if (img_w < 1 || img_h < 1) return g;

  const char *t = strstr (p, "\"targets\"");
  if (!t) return g;
  t = strchr (t, '[');
  if (!t) return g;

  int cap = 8;
  g.n_targets = 0;
  g.t_col = malloc (cap * sizeof *g.t_col);
  g.t_row = malloc (cap * sizeof *g.t_row);
  g.t_x   = malloc (cap * sizeof *g.t_x);
  g.t_y   = malloc (cap * sizeof *g.t_y);

  t++;
  for (;;)
    {
      while (*t == ' ' || *t == '\t' || *t == '\n') t++;
      if (*t == ']') break;
      int col, row; double x, y;
      char *e2;
      if (*t == '[') t++;               /* element arrays: [col,row,x,y] */
      col = (int) strtol (t, &e2, 10); if (*e2 != ',') goto fail; t = e2 + 1;
      row = (int) strtol (t, &e2, 10); if (*e2 != ',') goto fail; t = e2 + 1;
      x = g_ascii_strtod (t, &e2);             if (*e2 != ',') goto fail; t = e2 + 1;
      y = g_ascii_strtod (t, &e2);             t = e2;
      if (col < 0 || col > cols || row < 0 || row > rows) goto fail;
      if (g.n_targets == cap)
        {
          cap *= 2;
          g.t_col = realloc (g.t_col, cap * sizeof *g.t_col);
          g.t_row = realloc (g.t_row, cap * sizeof *g.t_row);
          g.t_x   = realloc (g.t_x,   cap * sizeof *g.t_x);
          g.t_y   = realloc (g.t_y,   cap * sizeof *g.t_y);
        }
      g.t_col[g.n_targets] = col; g.t_row[g.n_targets] = row;
      g.t_x[g.n_targets] = x;     g.t_y[g.n_targets] = y;
      g.n_targets++;
      while (*t == ' ' || *t == '\t' || *t == '\n') t++;
      if (*t == ']') t++;               /* close element array (optional) */
      while (*t == ' ' || *t == '\t' || *t == '\n') t++;
      if (*t == ',') t++;
      else if (*t != ']') goto fail;
    }
  return g;
fail:
  g_debug ("parse_grid: malformed JSON at '%.20s'", t);
  warp_grid_free (&g);
  return (WarpGrid) {0};
}

/* Solve the mesh for (json, extent) and cache it. On success *out receives
   a private copy of the vertex array plus the grid dimensions; everything is
   read under the lock so a concurrent cache replacement cannot free what we
   are still using (tiles run in parallel). Caller owns out->verts. */
static gboolean
mesh_view_for (const char *json, int w, int h, MeshView *out)
{
  g_mutex_lock (&mesh_cache_lock);
  if ((!mesh_cache.mesh && !mesh_cache.v2) ||
      !mesh_cache.json || strcmp (mesh_cache.json, json) != 0 ||
      mesh_cache.w != w || mesh_cache.h != h)
    {
      if (strstr (json ? json : "", "\"quads\""))
        {
          /* v2 quad format: no mesh solve, just the prepared quads. */
          PwQuad *qs = NULL;
          int nq = 0;
          if (!parse_v2_quads (json ? json : "", &qs, &nq))
            {
              g_mutex_unlock (&mesh_cache_lock);
              return FALSE;
            }
          if (g_getenv ("PERSPECTIVE_WARP_DEBUG"))
            g_printerr ("[pw-op] new v2 document: %d usable quad(s), %dx%d\n",
                        nq, w, h);
          mesh_cache_clear ();
          mesh_cache.json = g_strdup (json);
          mesh_cache.w = w;
          mesh_cache.h = h;
          mesh_cache.quads = qs;
          mesh_cache.n_quads = nq;
          mesh_cache.v2 = TRUE;
        }
      else
        {
          WarpGrid g = parse_grid (json ? json : "", w, h);
          if (!g.t_col || g.cols < 1 || g.rows < 1)
            {
              if (g.t_col) warp_grid_free (&g);
              g_mutex_unlock (&mesh_cache_lock);
              return FALSE;
            }
          PwMesh *m = pw_mesh_new (g.cols, g.rows, w, h);
          for (int i = 0; i < g.n_targets; i++)
            pw_mesh_pin_at (m, g.t_col[i], g.t_row[i], g.t_x[i], g.t_y[i]);
          warp_grid_free (&g);
          if (!m)
            { g_mutex_unlock (&mesh_cache_lock); return FALSE; }
          pw_mesh_seed_homography (m);
          pw_mesh_solve (m, 1.0);

          mesh_cache_clear ();
          mesh_cache.json = g_strdup (json ? json : "");
          mesh_cache.w = w;
          mesh_cache.h = h;
          mesh_cache.mesh = m;
        }
    }
  /* Copy everything the caller needs while still holding the lock. */
  if (mesh_cache.v2) {
    out->v2 = TRUE;
    out->n_quads = mesh_cache.n_quads;
    out->quads = NULL;
    if (out->n_quads) {
      out->quads = g_malloc ((gsize) out->n_quads * sizeof (PwQuad));
      memcpy (out->quads, mesh_cache.quads,
              (gsize) out->n_quads * sizeof (PwQuad));
    }
  } else {
    PwMesh *m = mesh_cache.mesh;
    out->n = pw_mesh_n (m);
    const PwVec2 *v = pw_mesh_verts (m, &out->n);
    out->verts = g_new (PwVec2, out->n);
    memcpy (out->verts, v, (size_t) out->n * sizeof (PwVec2));
    out->cols = pw_mesh_cols (m);
    out->rows = pw_mesh_rows (m);
  }
  g_mutex_unlock (&mesh_cache_lock);
  return TRUE;
}

/* Part of tile (extent coordinates) that any quad can change: its destination
   bbox and, when it vacates, its source bbox, each grown by 2 px (the
   antialiasing bands are 1 px at most). Returns FALSE when nothing changes. */
static gboolean
quads_affected_rect (const PwQuad *q, int n, const GeglRectangle *tile,
                     int ex, int ey, GeglRectangle *out)
{
  const double tx0 = tile->x - ex, ty0 = tile->y - ey;
  const double tx1 = tx0 + tile->width, ty1 = ty0 + tile->height;
  double ax0 = tx1, ay0 = ty1, ax1 = tx0, ay1 = ty0;

  for (int i = 0; i < n; i++)
    {
      if (!q[i].ok)
        continue;
      for (int side = 0; side < (q[i].vacate ? 2 : 1); side++)
        {
          const double (*p)[2] = side ? q[i].s : q[i].d;
          double x0 = p[0][0], x1 = p[0][0], y0 = p[0][1], y1 = p[0][1];
          for (int k = 1; k < 4; k++)
            {
              x0 = MIN (x0, p[k][0]); x1 = MAX (x1, p[k][0]);
              y0 = MIN (y0, p[k][1]); y1 = MAX (y1, p[k][1]);
            }
          x0 = MAX (x0 - 2.0, tx0); y0 = MAX (y0 - 2.0, ty0);
          x1 = MIN (x1 + 2.0, tx1); y1 = MIN (y1 + 2.0, ty1);
          if (x0 >= x1 || y0 >= y1)
            continue;
          ax0 = MIN (ax0, x0); ay0 = MIN (ay0, y0);
          ax1 = MAX (ax1, x1); ay1 = MAX (ay1, y1);
        }
    }
  if (ax0 >= ax1 || ay0 >= ay1)
    return FALSE;
  out->x = ex + (int) floor (ax0);
  out->y = ey + (int) floor (ay0);
  out->width = ex + (int) ceil (ax1) - out->x;
  out->height = ey + (int) ceil (ay1) - out->y;
  return TRUE;
}

static gboolean
process (GeglOperation *operation,
         GeglBuffer *input,
         GeglBuffer *output,
         const GeglRectangle *result,
         gint level)
{
  GeglProperties *o = GEGL_PROPERTIES (operation);
  const Babl *fmt = babl_format ("R'G'B'A float");
  (void) level;

  const GeglRectangle *src_rect =
    gegl_operation_source_get_bounding_box (operation, "input");
  /* Without a source node (direct process() call), fall back to the output
     buffer's own extent, which spans the whole image. */
  GeglRectangle in_extent;
  if (src_rect)
    in_extent = *src_rect;
  else
    {
      const GeglRectangle *oe = gegl_buffer_get_extent (output);
      in_extent = oe ? *oe : *result;
    }
  /* Never read outside the input buffer. */
  const GeglRectangle *ie = gegl_buffer_get_extent (input);
  if (ie)
    {
      gint x0 = MAX (in_extent.x, ie->x);
      gint y0 = MAX (in_extent.y, ie->y);
      gint x1 = MIN (in_extent.x + in_extent.width, ie->x + ie->width);
      gint y1 = MIN (in_extent.y + in_extent.height, ie->y + ie->height);
      in_extent.x = x0; in_extent.y = y0;
      in_extent.width = MAX (0, x1 - x0);
      in_extent.height = MAX (0, y1 - y0);
    }
  if (in_extent.width < 1 || in_extent.height < 1)
    {
      gegl_buffer_set (output, result, 0, fmt, NULL, GEGL_ABYSS_NONE);
      return TRUE;
    }

  /* v2 "quads" documents carry no mesh targets: skip the grid gate and let
     mesh_view_for() parse the quads instead. */
  const gboolean is_v2 = o->grid_json && strstr (o->grid_json, "\"quads\"");
  WarpGrid g = {0};
  if (!is_v2)
    g = parse_grid (o->grid_json ? o->grid_json : "",
                    in_extent.width, in_extent.height);
  if (!is_v2 && (!g.t_col || g.cols < 1 || g.rows < 1))
    {
      gegl_buffer_copy (input, result, GEGL_ABYSS_NONE, output, result);
      if (g.t_col) warp_grid_free (&g);
      return TRUE;
    }

  /* Cache the solved mesh for this grid_json + extent; process() runs on
     tiles in parallel so the solve is shared behind a mutex. */
  MeshView mv = MESH_VIEW_EMPTY;
  if (!mesh_view_for (o->grid_json ? o->grid_json : "",
                      in_extent.width, in_extent.height, &mv))
    {
      gegl_buffer_copy (input, result, GEGL_ABYSS_NONE, output, result);
      if (g.t_col) warp_grid_free (&g);
      return TRUE;
    }
  warp_grid_free (&g);

  /* A v2 document whose quads are all degenerate renders as the plain image
     (never as an error: the user may be mid-drag). */
  if (mv.v2 && mv.n_quads == 0)
    {
      gegl_buffer_copy (input, result, GEGL_ABYSS_NONE, output, result);
      g_free (mv.verts);
      g_free (mv.quads);
      return TRUE;
    }

  if (mv.v2)
    {
      /* v2: read the tile itself and the (usually much smaller, possibly far
         away) area its quads sample from as TWO rectangles.  One union
         rectangle grows to millions of pixels per tile once the warp moves
         things far, which made large images crawl. */
      const int ex = in_extent.x, ey = in_extent.y;
      GeglRectangle tile = *result;
      {
        gint x0 = MAX (tile.x, in_extent.x), y0 = MAX (tile.y, in_extent.y);
        gint x1 = MIN (tile.x + tile.width, in_extent.x + in_extent.width);
        gint y1 = MIN (tile.y + tile.height, in_extent.y + in_extent.height);
        tile.x = x0; tile.y = y0;
        tile.width = MAX (0, x1 - x0); tile.height = MAX (0, y1 - y0);
      }
      if (tile.width < 1 || tile.height < 1)
        {
          g_free (mv.quads);
          return TRUE;
        }
      /* Pixels no quad touches are passed through by GEGL itself (shared
         tiles, no float round trip); only the affected part is computed. */
      {
        GeglRectangle hit;
        if (!quads_affected_rect (mv.quads, mv.n_quads, &tile, ex, ey, &hit))
          {
            gegl_buffer_copy (input, &tile, GEGL_ABYSS_NONE, output, &tile);
            g_free (mv.quads);
            return TRUE;
          }
        if (!gegl_rectangle_equal (&hit, &tile))
          {
            gegl_buffer_copy (input, &tile, GEGL_ABYSS_NONE, output, &tile);
            tile = hit;
          }
      }
      int sx0, sy0, sx1, sy1;
      GeglRectangle sr = { 0, 0, 0, 0 };
      if (pw_quads_required_samples (mv.quads, mv.n_quads,
                                     in_extent.width, in_extent.height,
                                     tile.x - ex, tile.y - ey,
                                     tile.width, tile.height,
                                     &sx0, &sy0, &sx1, &sy1) == 0 &&
          sx1 > sx0 && sy1 > sy0)
        {
          sr.x = ex + sx0; sr.y = ey + sy0;
          sr.width = sx1 - sx0; sr.height = sy1 - sy0;
        }
      gfloat *base = g_new (gfloat, (gsize) tile.width * tile.height * 4);
      gegl_buffer_get (input, &tile, 1.0, fmt, base,
                       tile.width * 4 * sizeof (gfloat), GEGL_ABYSS_NONE);
      gfloat *samp;
      if (sr.width > 0)
        {
          samp = g_new (gfloat, (gsize) sr.width * sr.height * 4);
          gegl_buffer_get (input, &sr, 1.0, fmt, samp,
                           sr.width * 4 * sizeof (gfloat), GEGL_ABYSS_NONE);
        }
      else
        {
          sr.x = ex; sr.y = ey; sr.width = 1; sr.height = 1;
          samp = g_new0 (gfloat, 4);      /* no quad paints in this tile */
        }
      gfloat *obuf = g_new (gfloat, (gsize) tile.width * tile.height * 4);
      int rc = 0;
      for (int oy = 0; oy < tile.height && !rc; oy++)
        rc = pw_quads_warp_row2 (mv.quads, mv.n_quads,
                                 in_extent.width, in_extent.height,
                                 samp, in_extent.width, in_extent.height, 4,
                                 sr.x - ex, sr.y - ey, sr.width, sr.height,
                                 base, tile.x - ex, tile.y - ey,
                                 tile.width, tile.height,
                                 oy, tile.width, tile.x - ex, tile.y - ey,
                                 &obuf[(size_t) oy * tile.width * 4]);
      g_free (samp);
      g_free (base);
      if (!rc)
        gegl_buffer_set (output, &tile, 0, fmt, obuf, GEGL_AUTO_ROWSTRIDE);
      g_free (obuf);
      g_free (mv.quads);
      return rc == 0;
    }

  const PwVec2 *verts = mv.verts;
  int n_col = mv.cols, n_row = mv.rows;
  const double mesh_w = in_extent.width, mesh_h = in_extent.height;

  /* Read only the source rectangle this tile's pixels sample from.
     Falls back to the full input extent when the required region is
     degenerate or missing. */
  GeglRectangle req = *result;
  {
    int rx0, ry0, rx1, ry1;
    gboolean have = FALSE;
    if (mv.v2)
      have = pw_quads_required_source (mv.quads, mv.n_quads,
                                       in_extent.width, in_extent.height,
                                       result->x - in_extent.x,
                                       result->y - in_extent.y,
                                       result->width, result->height,
                                       &rx0, &ry0, &rx1, &ry1) == 0 &&
             rx1 > rx0 && ry1 > ry0;
    else
      have = pw_required_source (verts, n_col, n_row, mesh_w, mesh_h,
                                 in_extent.width, in_extent.height,
                                 result->x - in_extent.x,
                                 result->y - in_extent.y,
                                 result->width, result->height,
                                 &rx0, &ry0, &rx1, &ry1) == 0 &&
             rx1 > rx0 && ry1 > ry0;
    if (have)
      {
        req.x = in_extent.x + rx0;
        req.y = in_extent.y + ry0;
        req.width = rx1 - rx0;
        req.height = ry1 - ry0;
        /* Never read outside the input buffer. */
        if (ie)
          {
            gint x0 = MAX (req.x, ie->x);
            gint y0 = MAX (req.y, ie->y);
            gint x1 = MIN (req.x + req.width, ie->x + ie->width);
            gint y1 = MIN (req.y + req.height, ie->y + ie->height);
            req.x = x0; req.y = y0;
            req.width = MAX (0, x1 - x0);
            req.height = MAX (0, y1 - y0);
          }
      }
    if (req.width < 1 || req.height < 1)
      { req = in_extent; }
    else
      {
        /* The scratch buffer must cover every pixel process() samples,
           i.e. the whole output tile mapped back into source space.  If
           the required rectangle was truncated (output bbox larger than
           input, or quads whose destination bbox misses the ROI), fall
           back to reading the entire input instead of overrunning it. */
        gint need_x0 = result->x - in_extent.x;
        gint need_y0 = result->y - in_extent.y;
        if (req.x - in_extent.x > need_x0 ||
            req.y - in_extent.y > need_y0 ||
            req.x + req.width - in_extent.x < need_x0 + result->width ||
            req.y + req.height - in_extent.y < need_y0 + result->height)
          req = in_extent;
      }
  }

  /* Format is fixed in prepare() to R'G'B'A float: 4 samples per pixel,
     packed rows. */
  const int src_stride = req.width;   /* pixels per source row */

  /* Pack rows explicitly: the source buffer may use an internal, wider
     row stride than width*4 floats, and AUTO_ROWSTRIDE would then skew
     every row below the first. */
  gfloat *src = g_new0 (gfloat, (gsize) req.width * req.height * 4);
  gegl_buffer_get (input, &req, 1.0, fmt, src, req.width * 4 * sizeof (gfloat),
                   GEGL_ABYSS_NONE);
  const int src_x0 = req.x - in_extent.x;
  const int src_y0 = req.y - in_extent.y;

  gfloat *buf = g_new0 (gfloat, (gsize) result->width * result->height * 4);
  for (int oy = 0; oy < result->height; oy++)
    {
      gfloat *row = &buf[(size_t) oy * result->width * 4];
      int rc;
      if (mv.v2)
        rc = pw_quads_warp_row (mv.quads, mv.n_quads,
                                mesh_w, mesh_h,
                                src, in_extent.width, in_extent.height, 4,
                                src_x0, src_y0, src_stride, req.height,
                                oy, result->width,
                                result->x - in_extent.x,
                                result->y - in_extent.y,
                                row);
      else
        rc = pw_warp_row (verts, n_col, n_row,
                          mesh_w, mesh_h,
                          in_extent.width, in_extent.height,  /* full extent */
                          src, in_extent.width, in_extent.height, 4,
                          src_x0, src_y0, src_stride, req.height,
                          oy, result->width, in_extent.height,
                          result->x - in_extent.x, result->y - in_extent.y,
                          row);
      if (rc) { g_free (src); g_free (buf);
                g_free ((gpointer) verts); g_free (mv.quads); return FALSE; }
    }
  g_free (src);
  gegl_buffer_set (output, result, 0, fmt, buf, GEGL_AUTO_ROWSTRIDE);
  g_free (buf);
  g_free ((gpointer) verts);
  g_free (mv.quads);
  return TRUE;
}

#ifdef PW_HAVE_GTK
/* ==================================================================
 * Filter-dialog watcher (GIMP main process only; on by default, disable
 * with PSW_WATCH=0, PSW_WATCH=2 = dry run, PSW_DEBUG=1 = timestamped log).
 *
 * Event driven: no timer, no polling. An emission hook on GtkWidget::map
 * fires only when some widget is mapped; the cheap checks (top-level
 * dialog, title) run only for those rare events. On a hit the GEGL options
 * dialog is made fully transparent at once (no flash) and a trigger file is
 * written; the persistent Python plug-in (file monitor) re-opens the real
 * Perspective Warp window and writes an ack file when its first frame is drawn,
 * after which the hidden dialog is cancelled.
 *
 * gegl-op.h generates gegl_module_register() itself, so the watcher starts
 * from a constructor that runs when GEGL dlopen()s this module.
 * ================================================================== */
static gulong   psw_watch_hook    = 0;
static guint    psw_watch_sig     = 0;
static gint64   psw_watch_last    = 0;
static gboolean psw_watch_pending = FALSE;

static gboolean
psw_debug_on (void)
{
  const char *e = getenv ("PSW_DEBUG");
  return e && *e && g_strcmp0 (e, "0") != 0;
}

/* wall-clock ms (mod 1e6), comparable with the Python plug-in's [t=] stamps */
static long
psw_ts (void)
{
  return (long) ((g_get_real_time () / 1000) % 1000000);
}

static gboolean
psw_watch_is_target (GtkWidget *w)
{
  const gchar *t;
  GtkWidget *tb;

  if (!GTK_IS_DIALOG (w) || !gtk_widget_is_toplevel (w))
    return FALSE;

  t  = gtk_window_get_title (GTK_WINDOW (w));
  tb = gtk_window_get_titlebar (GTK_WINDOW (w));
  if ((!t || !*t) && tb && GTK_IS_HEADER_BAR (tb))
    t = gtk_header_bar_get_title (GTK_HEADER_BAR (tb));

  return t && strstr (t, "Perspective Warp") != NULL;
}

/* Hard timeout so a missing watcher can never leave a hidden dialog around. */
#define PSW_WATCH_ACK_TIMEOUT_US (4 * G_USEC_PER_SEC)

/* Once the Python side has taken the trigger it writes a "claim" file; the
 * wait is then extended (building the editor for a huge layer can take far
 * longer than the short unclaimed timeout). */
#define PSW_WATCH_CLAIM_TIMEOUT_US (120 * G_USEC_PER_SEC)

typedef struct
{
  GtkWidget *w;
  gint64     deadline;
  gboolean   claimed;
} PswWatchWait;

static gchar *
psw_watch_path (const char *name)
{
  return g_build_filename (g_get_tmp_dir (), name, NULL);
}

static gboolean
psw_watch_close_poll (gpointer data)
{
  PswWatchWait *wt = data;
  gchar *ack = psw_watch_path ("perspective-warp-ack");
  gboolean acked = g_file_test (ack, G_FILE_TEST_EXISTS);

  if (!wt->claimed)
    {
      gchar *claim = psw_watch_path ("perspective-warp-claim");

      if (g_file_test (claim, G_FILE_TEST_EXISTS))
        {
          wt->claimed  = TRUE;
          wt->deadline = g_get_monotonic_time () + PSW_WATCH_CLAIM_TIMEOUT_US;
          g_unlink (claim);
          if (psw_debug_on ())
            fprintf (stderr, "[t=%ld] [psw-watch] editor claimed trigger\n",
                     psw_ts ());
        }
      g_free (claim);
    }

  /* Windows: unlink fails while the writer still has the file open; keep
     polling until it can be removed (or the timeout hits). */
  if (acked && g_unlink (ack) != 0 &&
      g_get_monotonic_time () < wt->deadline)
    {
      g_free (ack);
      return G_SOURCE_CONTINUE;
    }

  if (acked || g_get_monotonic_time () >= wt->deadline)
    {
      g_free (ack);

      if (GTK_IS_DIALOG (wt->w))
        gtk_dialog_response (GTK_DIALOG (wt->w), GTK_RESPONSE_CANCEL);
      if (psw_debug_on ())
        fprintf (stderr, "[t=%ld] [psw-watch] closed dialog (%s)\n", psw_ts (),
                 acked ? "acked" : "timeout");

      g_object_unref (wt->w);
      g_free (wt);
      psw_watch_pending = FALSE;
      return G_SOURCE_REMOVE;
    }

  g_free (ack);
  return G_SOURCE_CONTINUE;
}

static gboolean
psw_watch_close_idle (gpointer data)
{
  GtkWidget *w = GTK_WIDGET (data);

  if (g_strcmp0 (getenv ("PSW_WATCH"), "2") == 0)
    {
      gtk_widget_set_opacity (w, 1.0);
      if (psw_debug_on ())
        fprintf (stderr, "[psw-watch] dry run: would close dialog\n");
      g_object_unref (w);
      psw_watch_pending = FALSE;
    }
  else
    {
      PswWatchWait *wt = g_new0 (PswWatchWait, 1);
      gchar *trig = psw_watch_path ("perspective-warp-trigger");
      gchar *ack  = psw_watch_path ("perspective-warp-ack");

      gchar *claim = psw_watch_path ("perspective-warp-claim");

      g_unlink (ack);                       /* drop any stale ack/claim first */
      g_unlink (claim);
      {
        /* "1\n<title of the image window the dialog belongs to>": the title
           contains "<image name>-<image id>.<n>", which the Python side uses
           to open the editor for the image whose fx entry was clicked. */
        GtkWindow *par = gtk_window_get_transient_for (GTK_WINDOW (w));
        const gchar *pt = par ? gtk_window_get_title (par) : NULL;
        gchar *buf = g_strdup_printf ("1\n%s", pt ? pt : "");

        g_file_set_contents (trig, buf, -1, NULL);
        g_free (buf);
      }
      g_free (trig);
      g_free (ack);
      g_free (claim);

      wt->w = w;                            /* keeps our ref */
      wt->deadline = g_get_monotonic_time () + PSW_WATCH_ACK_TIMEOUT_US;
      g_timeout_add (5, psw_watch_close_poll, wt);
    }

  return G_SOURCE_REMOVE;
}

static gboolean
psw_watch_map_hook (GSignalInvocationHint *ihint, guint n_params,
                   const GValue *params, gpointer data)
{
  GtkWidget *w;
  gint64 now;

  (void) ihint; (void) data;

  if (n_params < 1 || !G_VALUE_HOLDS_OBJECT (&params[0]))
    return TRUE;

  w = g_value_get_object (&params[0]);
  if (w && psw_debug_on () && GTK_IS_DIALOG (w) && gtk_widget_is_toplevel (w))
    {
      const gchar *dt = gtk_window_get_title (GTK_WINDOW (w));
      GtkWidget *dtb = gtk_window_get_titlebar (GTK_WINDOW (w));
      if ((!dt || !*dt) && dtb && GTK_IS_HEADER_BAR (dtb))
        dt = gtk_header_bar_get_title (GTK_HEADER_BAR (dtb));
      fprintf (stderr, "[t=%ld] [psw-watch] dialog seen: title=\"%s\"\n",
               psw_ts (), dt ? dt : "(null)");
    }
  if (!w || !psw_watch_is_target (w))
    return TRUE;

  if (psw_watch_pending)
    return TRUE;

  now = g_get_monotonic_time ();
  if (now - psw_watch_last < G_USEC_PER_SEC / 2)
    return TRUE;
  psw_watch_last = now;

  if (psw_debug_on ())
    fprintf (stderr, "[t=%ld] [psw-watch] dialog mapped\n", psw_ts ());

  psw_watch_pending = TRUE;
  gtk_widget_set_opacity (w, 0.0);
  g_idle_add_full (G_PRIORITY_HIGH, psw_watch_close_idle, g_object_ref (w), NULL);
  return TRUE;
}

/* Runs from the main loop (retried until it works): the module is loaded
 * by gegl_init() long before GTK is up, so GtkWidget::map cannot be looked
 * up from the constructor itself. */
static gboolean
psw_watch_install (gpointer data)
{
  static gint tries = 0;

  (void) data;

  if (psw_watch_hook)
    return G_SOURCE_REMOVE;

  psw_watch_sig = g_signal_lookup ("map", GTK_TYPE_WIDGET);
  if (!psw_watch_sig)
    {
      if (++tries < 100)                    /* ~20 s, then give up */
        return G_SOURCE_CONTINUE;
      if (psw_debug_on ())
        fprintf (stderr, "[psw-watch] gave up: GtkWidget::map not found\n");
      return G_SOURCE_REMOVE;
    }

  psw_watch_hook = g_signal_add_emission_hook (psw_watch_sig, 0,
                                              psw_watch_map_hook, NULL, NULL);
  if (psw_debug_on ())
    fprintf (stderr, "[psw-watch] started, event-driven (after %d retries)\n",
             tries);
  return G_SOURCE_REMOVE;
}

static void
psw_watch_start (void)
{
  const char *prg = g_get_prgname ();
  const char *env = getenv ("PSW_WATCH");

  if (psw_debug_on ())
    fprintf (stderr, "[psw-watch] init called (prgname=%s, active=%s)\n",
             prg ? prg : "(null)", getenv ("PSW_WATCH_ACTIVE") ? "yes" : "no");

  if (psw_watch_hook)
    return;

  if (env && g_strcmp0 (env, "0") == 0)
    return;

  /* GEGL can load this module more than once; only the first copy owns the
     hook (build with -Wl,-z,nodelete so it is never unmapped). The guard
     variable is specific to Perspective Warp so it never clashes with the Mesh
     Warp / Puppet Warp watchers living in the same GIMP process. */
  if (getenv ("PSW_WATCH_ACTIVE"))
    return;

  /* only inside GIMP itself, never in a plug-in process */
  if (!prg || g_ascii_strncasecmp (prg, "gimp", 4) != 0)
    {
      if (psw_debug_on ())
        fprintf (stderr, "[psw-watch] not started: prgname=%s\n",
                 prg ? prg : "(null)");
      return;
    }

#ifdef _WIN32
  /* No -Wl,-z,nodelete on Windows: pin this DLL so GEGL can never unload
     the code the hook points into. */
  {
    HMODULE self_mod = NULL;
    GetModuleHandleExA (GET_MODULE_HANDLE_EX_FLAG_PIN |
                        GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS,
                        (LPCSTR) &psw_watch_start, &self_mod);
  }
#endif

  g_setenv ("PSW_WATCH_ACTIVE", "1", TRUE);
  g_timeout_add (200, psw_watch_install, NULL);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((constructor)) static void
psw_watch_ctor (void)
{
  psw_watch_start ();
}
#endif
#endif /* PW_HAVE_GTK */

static void
prepare (GeglOperation *operation)
{
  const Babl *fmt = babl_format ("R'G'B'A float");
  gegl_operation_set_format (operation, "input", fmt);
  gegl_operation_set_format (operation, "output", fmt);
}

/* The op is defined over its whole input. */
static GeglRectangle
get_bounding_box (GeglOperation *operation)
{
  const GeglRectangle *src =
    gegl_operation_source_get_bounding_box (operation, "input");
  return src ? *src : (GeglRectangle) { 0, 0, 0, 0 };
}

/* The source region this output tile actually samples from, derived from
   the cached mesh for the current grid_json + extent. Falls back to the
   full input bbox when the mesh is unavailable. */
static GeglRectangle
get_required_for_output (GeglOperation       *operation,
                         const gchar         *input_pad,
                         const GeglRectangle *output_roi)
{
  (void) input_pad;
  const GeglRectangle *src =
    gegl_operation_source_get_bounding_box (operation, "input");
  if (!output_roi || !src || src->width < 1 || src->height < 1)
    return output_roi ? *output_roi : (GeglRectangle) { 0, 0, 0, 0 };

  GeglProperties *p = GEGL_PROPERTIES (operation);
  MeshView mv = MESH_VIEW_EMPTY;
  gboolean have = mesh_view_for (p->grid_json ? p->grid_json : "",
                                 src->width, src->height, &mv);
  if (!have)
    return *output_roi;

  GeglRectangle req = *output_roi;
  int rx0, ry0, rx1, ry1;
  gboolean have_src = mv.v2
    ? pw_quads_required_source (mv.quads, mv.n_quads,
                                src->width, src->height,
                                output_roi->x - src->x,
                                output_roi->y - src->y,
                                output_roi->width, output_roi->height,
                                &rx0, &ry0, &rx1, &ry1) == 0 &&
      rx1 > rx0 && ry1 > ry0
    : pw_required_source (mv.verts, mv.cols, mv.rows,
                          src->width, src->height,
                          src->width, src->height,
                          output_roi->x - src->x, output_roi->y - src->y,
                          output_roi->width, output_roi->height,
                          &rx0, &ry0, &rx1, &ry1) == 0 &&
      rx1 > rx0 && ry1 > ry0;
  if (have_src)
    {
      /* Same rectangle process() reads: the sample bounding box plus the
         1-px bilinear halo pw_required_source already includes in [rx0,rx1).
         Clamped to the input extent only - never to the output tile. */
      gint x0 = MAX (src->x + rx0, src->x);
      gint y0 = MAX (src->y + ry0, src->y);
      gint x1 = MIN (src->x + rx1, src->x + src->width);
      gint y1 = MIN (src->y + ry1, src->y + src->height);
      req.x = x0;
      req.y = y0;
      req.width = MAX (0, x1 - x0);
      req.height = MAX (0, y1 - y0);
    }
  g_free (mv.verts);
  g_free (mv.quads);
  return req;
}

static void
gegl_op_class_init (GeglOpClass *klass)
{
  GeglOperationClass       *operation_class = GEGL_OPERATION_CLASS (klass);
  GeglOperationFilterClass *filter_class    = GEGL_OPERATION_FILTER_CLASS (klass);

  operation_class->prepare               = prepare;
  operation_class->get_bounding_box      = get_bounding_box;
  operation_class->get_required_for_output = get_required_for_output;
  filter_class->process                  = process;

  gegl_operation_class_set_keys (operation_class,
    "name",        "custom:perspective-warp",
    "title",       "Perspective Warp",
    "categories",  "distort",
    "description", "Piecewise homography + mesh energy minimization warp.",
    NULL);
}

#endif