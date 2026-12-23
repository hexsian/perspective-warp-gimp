/* test_gegl_op.c - headless render test of custom:perspective-warp GEGL op. */

#include <gegl.h>
#include <operation/gegl-operation-filter.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <math.h>
#include <locale.h>
#include <stdlib.h>

/* Provided by perspective-warp.c compiled into the test executable. */
void gegl_op_perspective_warp_register_type (GTypeModule *module);
GType  gegl_op_perspective_warp_get_type (void);

static int g_fail = 0;

#define CHECK(cond, ...) do { \
  if (!(cond)) { fprintf (stderr, "FAIL %s:%d: ", __FILE__, __LINE__); \
    printf (__VA_ARGS__); printf ("\n"); g_fail++; } \
} while (0)

#define W 256
#define H 192

#define FMT babl_format ("R'G'B'A float")

static void fill_input (gfloat *data)
{
  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x++)
      for (int c = 0; c < 4; c++)
        data[(y * W + x) * 4 + c] =
          c == 3 ? 1.0f : (gfloat) (x * 2 + y);
}

/* Identity warp: grid corners pinned to image corners -> out == in. */
static void test_identity (void)
{
  /* Legacy v1 grid is pinned to a 4x4 image; W/H are the v2 tile size. */
  enum { iw = 4, ih = 4 };
  GeglRectangle r = { 0, 0, iw, ih };
  GeglBuffer *in = gegl_buffer_new (&r, FMT);
  GeglBuffer *out = gegl_buffer_new (&r, FMT);
  gfloat idata[iw * ih * 4] = { 0 };
  for (int y = 0; y < ih; y++)
    for (int x = 0; x < iw; x++)
      for (int c = 0; c < 3; c++)
        idata[(y * iw + x) * 4 + c] = (gfloat) (x * 2 + y);
  gegl_buffer_set (in, &r, 0, FMT, idata, GEGL_AUTO_ROWSTRIDE);

  const char *legacy_json =
    "{\"cols\":1,\"rows\":1,\"targets\":["
    "[0,0,0,0],[1,0,4,0],[1,1,4,4],[0,1,0,4]]}";

  GObject *op = g_object_new (gegl_op_perspective_warp_get_type (),
                              "grid-json", legacy_json, NULL);
  GeglOperationFilterClass *fc =
    GEGL_OPERATION_FILTER_GET_CLASS (GEGL_OPERATION (op));
  CHECK (fc != NULL && fc->process != NULL, "process vfunc present");
  if (!fc->process) return;

  fc->process (GEGL_OPERATION (op), in, out, &r, 0);

  gfloat odata[iw * ih * 4] = { 0 };
  gegl_buffer_get (out, &r, 1.0, FMT, odata, GEGL_AUTO_ROWSTRIDE, GEGL_ABYSS_NONE);
  for (int y = 0; y < ih; y++)
    for (int x = 0; x < iw; x++)
      for (int c = 0; c < 3; c++)
        {
          int i = (y * iw + x) * 4 + c;
          CHECK (fabsf (odata[i] - idata[i]) < 0.05f,
                 "identity warp preserves source at (%d,%d,%d): got %g want %g",
                 x, y, c, odata[i], idata[i]);
        }
}

static void render (const char *json, int w, int h, gfloat *out, gfloat *idata)
{
  GeglRectangle r = { 0, 0, w, h };
  GeglBuffer *in = gegl_buffer_new (&r, FMT);
  GeglBuffer *bout = gegl_buffer_new (&r, FMT);
  gegl_buffer_set (in, &r, 0, FMT, idata, GEGL_AUTO_ROWSTRIDE);
  GObject *op = g_object_new (gegl_op_perspective_warp_get_type (),
                              "grid-json", json, NULL);
  GeglOperationFilterClass *fc =
    GEGL_OPERATION_FILTER_GET_CLASS (GEGL_OPERATION (op));
  fc->process (GEGL_OPERATION (op), in, bout, &r, 0);
  gegl_buffer_get (bout, &r, 1.0, FMT, out, GEGL_AUTO_ROWSTRIDE, GEGL_ABYSS_NONE);
}

static void fill_ramp (int w, int h, gfloat *data)
{
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++)
      for (int c = 0; c < 3; c++)
        data[(y * w + x) * 4 + c] = (gfloat) (x * 2 + y);
}

/* Shifted warp: grid vertices pinned +1 extent unit -> interior of the
   output samples the input shifted by ~(-1,-1). Only corners are pinned, so
   a harmonic-map bulge of a fraction of a cell remains; use a fine grid and
   sample far from the borders with a loose tolerance. */
static void test_translation (void)
{
  int w = 18, h = 18;
  gfloat idata[w * h * 4], odata[w * h * 4];
  fill_ramp (w, h, idata);
  render ("{\"cols\":6,\"rows\":6,\"targets\":["
          "[0,0,1,1],[6,0,19,1],[6,6,19,19],[0,6,1,19]]}", w, h, odata, idata);
  /* Interior sample: out(9,9) ~ in(8,8) = 8*2+8 = 24. */
  float got = odata[(9 * w + 9) * 4];
  CHECK (fabsf (got - 24.0f) < 3.0f,
         "shifted output samples source near (x-1,y-1): got %g want 24 +- 3",
         got);
  CHECK (fabsf (got - idata[(9 * w + 9) * 4]) >= 1.0f,
         "warp actually displaced content: got %g want != %g",
         got, idata[(9 * w + 9) * 4]);
}

/* Patterned input so sampling differences are visible per pixel. */
static void
fill_pattern (int w, int h, gfloat *data)
{
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++)
      for (int c = 0; c < 3; c++)
        {
          gfloat v = (gfloat) (x * 2 + y * 3 + ((x ^ y) & 1 ? 17 : 0)) / 255.0f;
          data[(y * w + x) * 4 + c] = v;
        }
}

/* Whole-image render must equal the same render done tile by tile: the op
   reads source pixels through the full-extent mesh, so tile processing has
   to see the whole image, not just its own rectangle. */
static void
test_tiling (void)
{
  const int w = 256, h = 256;
  gfloat idata[w * h * 4], adata[w * h * 4], bdata[w * h * 4];
  fill_pattern (w, h, idata);

  GeglRectangle full = { 0, 0, w, h };
  GeglBuffer *in = gegl_buffer_new (&full, FMT);
  gegl_buffer_set (in, &full, 0, FMT, idata, GEGL_AUTO_ROWSTRIDE);

  const char *json =
    "{\"cols\":8,\"rows\":8,\"targets\":["
    "[0,0,0,0],[8,0,255,0],[8,8,255,255],[0,8,0,255],"
    "[4,4,180,60]]}";

  GeglOperationFilterClass *fc = NULL;
  GObject *op_a = g_object_new (gegl_op_perspective_warp_get_type (),
                                "grid-json", json, NULL);
  fc = GEGL_OPERATION_FILTER_GET_CLASS (GEGL_OPERATION (op_a));
  GeglBuffer *out_a = gegl_buffer_new (&full, FMT);
  fc->process (GEGL_OPERATION (op_a), in, out_a, &full, 0);

  /* Tile-by-tile render into a second buffer. */
  GObject *op_b = g_object_new (gegl_op_perspective_warp_get_type (),
                                "grid-json", json, NULL);
  GeglOperationFilterClass *fc2 =
    GEGL_OPERATION_FILTER_GET_CLASS (GEGL_OPERATION (op_b));
  GeglBuffer *out_b = gegl_buffer_new (&full, FMT);
  for (int ty = 0; ty < h; ty += 64)
    for (int tx = 0; tx < w; tx += 64)
      {
        GeglRectangle tile = { tx, ty,
                               (tx + 64 <= w) ? 64 : w - tx,
                               (ty + 64 <= h) ? 64 : h - ty };
        fc2->process (GEGL_OPERATION (op_b), in, out_b, &tile, 0);
      }

  gegl_buffer_get (out_a, &full, 1.0, FMT, adata, GEGL_AUTO_ROWSTRIDE, GEGL_ABYSS_NONE);
  gegl_buffer_get (out_b, &full, 1.0, FMT, bdata, GEGL_AUTO_ROWSTRIDE, GEGL_ABYSS_NONE);

  int diffs = 0;
  for (int i = 0; i < w * h * 4 && diffs < 5; i++)
    if (fabsf (adata[i] - bdata[i]) > 1e-6f)
      { diffs++; CHECK (0, "tile render differs at %d: %g vs %g", i, adata[i], bdata[i]); }
  CHECK (diffs == 0, "whole-image render equals 64x64 tile renders (%d diffs)", diffs);

  /* And the warp actually moves content (pattern is not identity). */
  int moved = 0;
  float maxd = 0;
  for (int i = 0; i < w * h * 4; i++)
    { float d = fabsf (adata[i] - idata[i]); if (d > maxd) maxd = d; if (d > 1e-3f) moved++; }
  printf("DBG maxdiff %g moved %d of %d\n", maxd, moved, w * h * 4);
  CHECK (moved, "warp displaces content");

  g_object_unref (op_a);
  g_object_unref (op_b);
  g_object_unref (in);
  g_object_unref (out_a);
  g_object_unref (out_b);
}

/* Real GEGL graph: buffer-source -> custom:perspective-warp, blitted
   through small ROIs (64x64 and 17x13 at several positions) and compared
   pixel-exactly (< 1e-6) against the same render blitted whole. The op's
   get_required_for_output must report the tight source region per tile;
   an over-broad or broken answer shows up here as ROI/whole mismatch or
   as wrong content at tile edges. */
static void test_graph_blit (void)
{
  const int w = 256, h = 192;
  gfloat idata[w * h * 4], ref[w * h * 4];
  fill_pattern (w, h, idata);

  GeglRectangle full = { 0, 0, w, h };
  GeglBuffer *in = gegl_buffer_new (&full, FMT);
  gegl_buffer_set (in, &full, 0, FMT, idata, GEGL_AUTO_ROWSTRIDE);

  GeglNode *graph = gegl_node_new ();
  GeglNode *src = gegl_node_new_child (graph, "operation", "gegl:buffer-source",
                                       "buffer", in, NULL);
  const char *json =
    "{\"cols\":8,\"rows\":8,\"targets\":["
    "[0,0,0,0],[8,0,255,0],[8,8,255,192],[0,8,0,192],"
    "[4,4,180,60]]}";
  GeglNode *warp = gegl_node_new_child (graph,
                                        "operation", "custom:perspective-warp",
                                        "grid-json", json, NULL);
  gegl_node_link_many (src, warp, NULL);

  /* Whole-image reference render (gegl_node_blit_buffer: the raw-pointer
     blit path crashes in this GEGL build even for built-in ops). */
  GeglBuffer *refbuf = gegl_buffer_new (&full, FMT);
  gegl_node_blit_buffer (warp, refbuf, &full, 0, GEGL_ABYSS_NONE);
  gegl_buffer_get (refbuf, &full, 1.0, FMT, ref, GEGL_AUTO_ROWSTRIDE,
                   GEGL_ABYSS_NONE);

  /* Tightness of get_required_for_output via the op vtable.
     * Offset-warp mesh: the required region may be offset from the tile, so
     * only locality and non-degeneracy are asserted here; the identity grid
     * below asserts the exact tile+halo coverage. */
  GeglOperation *warp_op = gegl_node_get_gegl_operation (warp);
  GeglOperationClass *oc = warp_op ? GEGL_OPERATION_GET_CLASS (warp_op) : NULL;
  CHECK (oc != NULL && oc->get_required_for_output != NULL,
         "get_required_for_output vfunc present");
  if (oc && oc->get_required_for_output)
    {
      GeglRectangle roi = { 32, 48, 64, 64 };
      GeglRectangle req = oc->get_required_for_output (warp_op, "input", &roi);
      CHECK (req.width > 0 && req.height > 0, "required region non-degenerate");
      /* The mesh-lookup bug made pw_required_source return -1 (zeroed
       * cols/rows), so the vtable fell back to exactly output_roi. */
      CHECK (req.width > roi.width || req.height > roi.height,
             "required region differs from output tile");
      CHECK (req.width <= roi.width + 16 && req.height <= roi.height + 16,
             "required region stays local");

      /* Identity grid: required region = tile + halo exactly. Link the node
       * into the graph so source_get_bounding_box resolves. */
      const char *identity =
        "{\"cols\":4,\"rows\":3,\"targets\":["
        "[0,0,0,0],[4,0,256,0],[4,3,256,192],[0,3,0,192]]}";
      GeglNode *warp_i = gegl_node_new_child (graph,
                                              "operation",
                                              "custom:perspective-warp",
                                              "grid-json", identity, NULL);
      gegl_node_link (src, warp_i);
      GeglOperation *warp_i_op = gegl_node_get_gegl_operation (warp_i);
      GeglOperationClass *oc_i =
        warp_i_op ? GEGL_OPERATION_GET_CLASS (warp_i_op) : NULL;
      CHECK (oc_i != NULL && oc_i->get_required_for_output != NULL,
             "identity warp vfunc present");
      if (oc_i && oc_i->get_required_for_output)
        {
          GeglRectangle reqi = oc_i->get_required_for_output (warp_i_op, "input", &roi);
          CHECK (reqi.width > 0 && reqi.height > 0,
                 "identity required region non-degenerate");
          CHECK (reqi.x <= roi.x - 1 && reqi.y <= roi.y - 1 &&
                 reqi.x + reqi.width >= roi.x + roi.width + 1 &&
                 reqi.y + reqi.height >= roi.y + roi.height + 1,
                 "identity required region covers tile + 1px halo");
          CHECK (reqi.width <= roi.width + 8 && reqi.height <= roi.height + 8,
                 "identity required region stays local");
        }
      g_object_unref (warp_i);
    }

  /* ROI renders at several positions and sizes. */
  const int roi_w[] = { 64, 64, 64, 64, 17, 17, 13, 13 };
  const int roi_h[] = { 64, 64, 64, 64, 17, 13, 13, 17 };
  const int roi_x[] = { 0, 32, 100, 192, 5, 64, 239, 200 };
  const int roi_y[] = { 0, 17, 50, 128, 7, 32, 179, 150 };

  for (int r = 0; r < 8; r++)
    {
      GeglRectangle roi = { roi_x[r], roi_y[r], roi_w[r], roi_h[r] };
      if (roi.x + roi.width > w) roi.width = w - roi.x;
      if (roi.y + roi.height > h) roi.height = h - roi.y;
      GeglBuffer *outbuf = gegl_buffer_new (&full, FMT);
      gegl_node_blit_buffer (warp, outbuf, &roi, 0, GEGL_ABYSS_NONE);
      gfloat *odata = g_new0 (gfloat, (gsize) roi.width * roi.height * 4);
      gegl_buffer_get (outbuf, &roi, 1.0, FMT, odata, GEGL_AUTO_ROWSTRIDE,
                       GEGL_ABYSS_NONE);
      int diffs = 0;
      for (int y = 0; y < roi.height && diffs < 5; y++)
        for (int x = 0; x < roi.width && diffs < 5; x++)
          for (int c = 0; c < 4; c++)
            {
              int i = (y * roi.width + x) * 4 + c;
              int j = ((roi.y + y) * w + (roi.x + x)) * 4 + c;
              if (fabsf (odata[i] - ref[j]) > 1e-6f)
                { diffs++; CHECK (0, "roi %d (%d,%d)+%dx%d differs at (%d,%d,%d): %g vs %g",
                                  r, roi.x, roi.y, roi.width, roi.height,
                                  x, y, c, odata[i], ref[j]); }
            }
      CHECK (diffs == 0, "roi %d matches whole-image render", r);
      g_free (odata);
      g_object_unref (outbuf);
    }

  /* The warp must actually displace content through the graph. */
  int moved = 0;
  for (int i = 0; i < w * h * 4 && !moved; i++)
    if (fabsf (ref[i] - idata[i]) > 1e-3f) moved = 1;
  CHECK (moved, "graph render displaces content");

  g_object_unref (src);
  g_object_unref (warp);
  g_object_unref (in);
  g_object_unref (refbuf);
  g_object_unref (graph);
}

/* Malformed grid JSON must fall back to an identity copy and stay quiet
   on stderr (no debug fprintf noise). */
static void test_bad_json (void)
{
  GeglRectangle r = { 0, 0, W, H };
  GeglBuffer *in = gegl_buffer_new (&r, FMT);
  GeglBuffer *out = gegl_buffer_new (&r, FMT);
  gfloat idata[W * H * 4] = { 0 };
  fill_input (idata);
  gegl_buffer_set (in, &r, 0, FMT, idata, GEGL_AUTO_ROWSTRIDE);

  /* Malformed element inside "targets" hits the parser's fail path. */
  GObject *op = g_object_new (gegl_op_perspective_warp_get_type (),
                              "grid-json", "{\"targets\":[[0,0,1]]}", NULL);
  GeglOperationFilterClass *fc =
    GEGL_OPERATION_FILTER_GET_CLASS (GEGL_OPERATION (op));
  CHECK (fc != NULL && fc->process != NULL, "process vfunc present");
  if (!fc->process) { g_object_unref (op); return; }

  int p[2];
  if (pipe (p) != 0) { g_warning ("pipe failed"); g_object_unref (op); return; }
  int err_save = dup (fileno (stderr));
  dup2 (p[1], fileno (stderr));
  close (p[1]);

  gboolean ok = fc->process (GEGL_OPERATION (op), in, out, &r, 0);

  fflush (stderr);
  dup2 (err_save, fileno (stderr));
  close (err_save);
  char buf[1024];
  ssize_t n = read (p[0], buf, sizeof buf - 1);
  close (p[0]);
  if (n < 0) n = 0;
  buf[n] = '\0';

  CHECK (ok, "bad json still processes");
  CHECK (strstr (buf, "DBG") == NULL,
         "no stderr noise on parse fail: '%s'", buf);

  gfloat odata[W * H * 4] = { 0 };
  gegl_buffer_get (out, &r, 1.0, FMT, odata, GEGL_AUTO_ROWSTRIDE, GEGL_ABYSS_NONE);
  int same = 1;
  for (int i = 0; i < W * H * 4; i++)
    if (fabsf (odata[i] - idata[i]) > 1e-6f) { same = 0; break; }
  CHECK (same, "bad json falls back to identity copy");

  g_object_unref (op);
  g_object_unref (in);
  g_object_unref (out);
}

/* ---- v2 format: {"v":2,"quads":[...]} (PS-style) ---------------- */

static void fill_buffer (GeglBuffer *b, const gfloat *data)
{
  GeglRectangle r = { 0, 0, W, H };
  gegl_buffer_set (b, &r, 0, FMT, data, GEGL_AUTO_ROWSTRIDE);
}

/* Identity quads: two adjacent quads sharing an edge. */
static const char *V2_IDENTITY =
  "{\"v\":2,\"verts\":[[60,40,60,40],[120,40,120,40],[120,100,120,100],"
  "[60,100,60,100],[180,40,180,40],[180,100,180,100]],"
  "\"quads\":[[0,1,2,3],[1,4,5,2]]}";

/* Adjacent quads translated: q1 (-8,-4), q2 (+10,+6). Layout quad corners
   (sx,sy) map to the destination corners (dx,dy) through one homography. */
static const char *V2_TILED =
  "{\"v\":2,\"verts\":[[60,40,52,36],[120,40,112,36],[120,100,112,96],"
  "[60,100,52,96],[120,40,130,46],[180,40,190,46],[180,100,190,106],"
  "[120,100,130,106]],"
  "\"quads\":[[0,1,2,3],[1,4,5,2]]}";

/* q2 is a bow-tie (self-intersecting / zero-area walk): must be skipped,
   q1 kept. Walk v3 -> v5 -> v2 -> v4 crosses itself at the mid-edge. */
static const char *V2_BOWTIE =
  "{\"v\":2,\"verts\":[[60,40,52,36],[120,40,112,36],[120,100,112,96],"
  "[60,100,52,96],[120,40,130,46],[180,40,190,46],[180,100,190,106],"
  "[120,100,130,106]],"
  "\"quads\":[[0,1,2,3],[3,5,2,4]]}";

/* Truncated JSON: parse failure -> passthrough. */
static const char *V2_TRUNCATED =
  "{\"v\":2,\"verts\":[[60,40,52,36],[120,40,112,36],[120,100,112,96]";

/* Quad indices pointing outside the vertex array: parse failure. */
static const char *V2_OOB =
  "{\"v\":2,\"verts\":[[60,40,52,36],[120,40,112,36]],"
  "\"quads\":[[0,1,7,3]]}";

static void test_v2 (const char *json, const gfloat *expect, double tol)
{
  GeglRectangle r = { 0, 0, W, H };
  GeglBuffer *in = gegl_buffer_new (&r, FMT);
  gfloat idata[W * H * 4] = { 0 };
  fill_input (idata);
  fill_buffer (in, idata);

  GeglOperation *op = g_object_new (gegl_op_perspective_warp_get_type (),
                                    "grid-json", json, NULL);
  GeglBuffer *out = gegl_buffer_new (&r, FMT);
  GeglOperationFilterClass *fc =
    GEGL_OPERATION_FILTER_GET_CLASS (GEGL_OPERATION (op));
  CHECK (fc != NULL && fc->process != NULL, "filter process vfunc");
  if (!fc || !fc->process) { g_object_unref (op); g_object_unref (in);
                             g_object_unref (out); return; }

  CHECK (fc->process (GEGL_OPERATION (op), in, out, &r, 0), "v2 render");

  gfloat odata[W * H * 4] = { 0 };
  gegl_buffer_get (out, &r, 1.0, FMT, odata, GEGL_AUTO_ROWSTRIDE,
                   GEGL_ABYSS_NONE);
  double maxd = 0; int mi = -1;
  for (int i = 0; i < W * H * 4; i++)
    if (fabs ((double) odata[i] - expect[i]) > maxd)
      { maxd = fabs ((double) odata[i] - expect[i]); mi = i; }
  printf ("v2 render: max diff %.3g", maxd);
  if (mi >= 0)
    printf (" at (%d,%d,c%d) got %g want %g",
            mi / 4 % W, mi / 4 / W, mi % 4,
            odata[mi], expect[mi]);
  printf ("\n");
  if (maxd >= tol && mi >= 0)
    {
      int y = mi / 4 / W, x = mi / 4 % W;
      printf ("DBG row %d got :", y);
      for (int xx = x - 3; xx <= x + 3; xx++)
        printf (" %g", odata[(y * W + xx) * 4]);
      printf ("\nDBG row %d want:", y);
      for (int xx = x - 3; xx <= x + 3; xx++)
        printf (" %g", expect[(y * W + xx) * 4]);
      printf ("\n");
      /* column through max */
      printf ("DBG col %d got :", x);
      for (int yy = y - 3; yy <= y + 3; yy++)
        printf (" %g", odata[(yy * W + x) * 4]);
      printf ("\nDBG col %d want:", x);
      for (int yy = y - 3; yy <= y + 3; yy++)
        printf (" %g", expect[(yy * W + x) * 4]);
      printf ("\n");
    }
  CHECK (maxd < tol, "v2 matches expected (%.3g >= %g)", maxd, tol);

  g_object_unref (op);
  g_object_unref (in);
  g_object_unref (out);
}

/* Expected output for the identity quads: unchanged input. */
static void test_v2_identity (void)
{
  gfloat expect[W * H * 4];
  fill_input (expect);
  test_v2 (V2_IDENTITY, expect, 1e-6);
}

/* V2_BOWTIE keeps q1 (translation -8,-4) and drops the bow-tie q2. */
static void test_v2_bowtie (void)
{
  GeglRectangle r = { 0, 0, W, H };
  GeglBuffer *in = gegl_buffer_new (&r, FMT);
  gfloat idata[W * H * 4] = { 0 };
  fill_input (idata);
  fill_buffer (in, idata);

  GeglOperation *op = g_object_new (gegl_op_perspective_warp_get_type (),
                                    "grid-json", V2_BOWTIE, NULL);
  GeglBuffer *out = gegl_buffer_new (&r, FMT);
  GeglOperationFilterClass *fc =
    GEGL_OPERATION_FILTER_GET_CLASS (GEGL_OPERATION (op));
  if (!fc || !fc->process) { g_object_unref (op); return; }

  fc->process (GEGL_OPERATION (op), in, out, &r, 0);

  /* Expected: every pixel inside quad1 shifted by (-8,-4). */
  gfloat expect[W * H * 4];
  fill_input (expect);
  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x++)
      /* Destination quad of V2_BOWTIE q1: (52,36)-(112,96), pure
         translation (-8,-4): dest pixel (x,y) samples source (x+8,y+4). */
      if (x >= 52 && x < 112 && y >= 36 && y < 96)
        for (int c = 0; c < 4; c++)
          {
            int sx = x + 8, sy = y + 4;
            if (sx >= 0 && sx < W && sy >= 0 && sy < H)
              expect[((size_t) y * W + x) * 4 + c] =
                idata[((size_t) sy * W + sx) * 4 + c];
          }

  double maxd = 0;
  gfloat odata[W * H * 4] = { 0 };
  gegl_buffer_get (out, &r, 1.0, FMT, odata, GEGL_AUTO_ROWSTRIDE,
                   GEGL_ABYSS_NONE);
  for (int i = 0; i < W * H * 4; i++)
    if (fabs ((double) odata[i] - expect[i]) > maxd)
      maxd = fabs ((double) odata[i] - expect[i]);
  printf ("v2 bowtie: max diff %.3g\n", maxd);
  CHECK (maxd < 1e-6, "bowtie q1 translation (%.3g >= %g)", maxd, 1e-6);

  g_object_unref (op);
  g_object_unref (in);
  g_object_unref (out);
}

/* Tiled blit of the translated quads through the graph: process() must be
   consistent between tiles and the full render. Uses the real GEGL graph,
   not just process(), so get_required_for_output is exercised too. */
static void test_v2_tiled_graph (void)
{
  GeglNode *graph = gegl_node_new ();
  GeglRectangle r = { 0, 0, W, H };
  GeglBuffer *in = gegl_buffer_new (&r, FMT);
  gfloat idata[W * H * 4] = { 0 };
  fill_input (idata);
  fill_buffer (in, idata);

  GeglNode *src = gegl_node_new_child (graph,
      "operation", "gegl:buffer-source", "buffer", in, NULL);
  GeglNode *warp = gegl_node_new_child (graph,
      "operation", "custom:perspective-warp",
      "grid-json", V2_TILED, NULL);
  gegl_node_link_many (src, warp, NULL);

  /* Odd-size tile that straddles quad borders and tile seams. */
  GeglRectangle t = { 13, 42, 64, 64 };

  /* Reference render (full) vs tile render through the real graph,
     exercising get_required_for_output + process(). */
  GeglBuffer *rbuf = gegl_buffer_new (&r, FMT);
  GeglBuffer *obuf = gegl_buffer_new (&t, FMT);
  gegl_node_blit_buffer (warp, rbuf, &r, 1.0, GEGL_ABYSS_NONE);
  gegl_node_blit_buffer (warp, obuf, &t, 1.0, GEGL_ABYSS_NONE);

  gfloat *rbuf_data = g_new0 (gfloat, (gsize) W * H * 4);
  gfloat *odata_data = g_new0 (gfloat, (gsize) 64 * 64 * 4);
  gegl_buffer_get (rbuf, &r, 1.0, FMT, rbuf_data, GEGL_AUTO_ROWSTRIDE,
                   GEGL_ABYSS_NONE);
  gegl_buffer_get (obuf, &t, 1.0, FMT, odata_data, GEGL_AUTO_ROWSTRIDE,
                   GEGL_ABYSS_NONE);

  int diffs = 0;
  for (int y = 0; y < t.height; y++)
    for (int x = 0; x < t.width; x++)
      for (int c = 0; c < 4; c++)
        {
          float a = odata_data[((size_t) y * 64 + x) * 4 + c];
          float b = rbuf_data[((size_t) (t.y + y) * W + t.x + x) * 4 + c];
          if (fabsf (a - b) > 1e-6f)
            { diffs++; CHECK (0, "tile differs at (%d,%d,%d): %g vs %g", x, y, c, a, b); }
        }

  CHECK (diffs < 4, "tiled render differs at %d pixels", diffs);
  printf ("v2 tiled: %d diffs\n", diffs);

  g_object_unref (obuf);
  g_object_unref (rbuf);
  g_object_unref (graph);
}



static void test_v2_bad_quads (void)
{
  /* All-bad JSON / degenerate quads: passthrough, no crash. */
  gfloat expect[W * H * 4];
  fill_input (expect);
  /* Truncated / out-of-bounds JSON: whole document invalid -> passthrough. */
  test_v2 (V2_TRUNCATED, expect, 1e-6);
  test_v2 (V2_OOB, expect, 1e-6);

  /* Bowtie skips only q2; q1 (translation -8,-4) still moves. */
  gfloat idata[W * H * 4] = { 0 };
  fill_input (idata);
  gfloat shifted[W * H * 4];
  fill_input (shifted);
  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x++)
      if (x >= 52 && x < 112 && y >= 36 && y < 96)
        {
          int sx = x + 8, sy = y + 4;
          if (sx >= 0 && sx < W && sy >= 0 && sy < H)
            for (int c = 0; c < 4; c++)
              shifted[((size_t) y * W + x) * 4 + c] =
                idata[((size_t) sy * W + sx) * 4 + c];
        }
  test_v2 (V2_BOWTIE, shifted, 1e-6);
}

/* ---- Locale regression ------------------------------------------------
   GIMP calls setlocale() from the user's environment (e.g. LC_NUMERIC=vi_VN
   uses ',' as the decimal mark). A parser built on strtod() then reads
   "52.5" as 52 and rejects the document, so the op silently copies the
   image. The op must parse JSON numbers independent of the locale.
   The first render under the comma locale must be a cache MISS, so the JSON
   below is unique to this test. */
static void render_v2_raw (const char *json, gfloat *odata)
{
  GeglRectangle r = { 0, 0, W, H };
  GeglBuffer *in = gegl_buffer_new (&r, FMT);
  gfloat *idata = g_new0 (gfloat, W * H * 4);
  fill_input (idata);
  fill_buffer (in, idata);
  g_free (idata);
  GeglOperation *op = g_object_new (gegl_op_perspective_warp_get_type (),
                                    "grid-json", json, NULL);
  GeglBuffer *out = gegl_buffer_new (&r, FMT);
  GeglOperationFilterClass *fc =
    GEGL_OPERATION_FILTER_GET_CLASS (GEGL_OPERATION (op));
  if (fc && fc->process)
    CHECK (fc->process (GEGL_OPERATION (op), in, out, &r, 0), "locale render");
  gegl_buffer_get (out, &r, 1.0, FMT, odata, GEGL_AUTO_ROWSTRIDE,
                   GEGL_ABYSS_NONE);
  g_object_unref (op);
  g_object_unref (in);
  g_object_unref (out);
}

static void test_v2_locale (void)
{
  /* Fractional coordinates; a leading space keeps the two documents distinct
     so the C-locale render is not served from the mesh cache. */
  const char *json_comma =
    "{\"v\":2,\"verts\":[[60,40,52.5,36.5],[120,40,112.5,36.5],"
    "[120,100,112.5,96.5],[60,100,52.5,96.5]],\"quads\":[[0,1,2,3]]}";
  const char *json_c =
    " {\"v\":2,\"verts\":[[60,40,52.5,36.5],[120,40,112.5,36.5],"
    "[120,100,112.5,96.5],[60,100,52.5,96.5]],\"quads\":[[0,1,2,3]]}";

  static const char *const cands[] = {
    "vi_VN.UTF-8", "vi_VN", "de_DE.UTF-8", "de_DE", "fr_FR.UTF-8",
    "fr_FR", "ru_RU.UTF-8", "vi-VN", "de-DE", "fr-FR", NULL };
  char *old = g_strdup (setlocale (LC_NUMERIC, NULL));
  gboolean have = FALSE;
  for (int i = 0; cands[i] && !have; i++)
    if (setlocale (LC_NUMERIC, cands[i]))
      {
        char *e;
        /* Only a locale that really uses ',' can reproduce the bug. */
        (void) strtod ("1.5", &e);
        have = (*e == '.');
      }
  if (!have)
    {
      setlocale (LC_NUMERIC, old);
      g_free (old);
      printf ("v2 locale: SKIP (no comma-decimal locale installed)\n");
      return;
    }

  gfloat *a = g_new0 (gfloat, W * H * 4);
  gfloat *b = g_new0 (gfloat, W * H * 4);
  gfloat *in = g_new0 (gfloat, W * H * 4);
  fill_input (in);
  render_v2_raw (json_comma, a);        /* comma decimal locale, cache miss */
  setlocale (LC_NUMERIC, "C");
  render_v2_raw (json_c, b);            /* reference under the C locale */
  setlocale (LC_NUMERIC, old);
  g_free (old);

  double maxd = 0, moved = 0;
  for (int i = 0; i < W * H * 4; i++)
    {
      maxd = MAX (maxd, fabs ((double) a[i] - b[i]));
      moved = MAX (moved, fabs ((double) a[i] - in[i]));
    }
  printf ("v2 locale: comma-vs-C max diff %.3g, moved %.3g\n", maxd, moved);
  CHECK (moved > 1.0, "op warped the image under a comma locale "
                      "(passthrough means the JSON parse failed)");
  CHECK (maxd < 1e-6, "same result under comma and C locale (%.3g)", maxd);
  g_free (a); g_free (b); g_free (in);
}

int main (void)
{
  gegl_init (NULL, NULL);
  gegl_op_perspective_warp_register_type (NULL);
  test_identity ();
  test_translation ();
  test_tiling ();
  test_graph_blit ();
  test_bad_json ();
  fprintf (stderr, "@v2i\n"); test_v2_identity ();
  fprintf (stderr, "@v2t\n"); test_v2_tiled_graph ();
  fprintf (stderr, "@v2b\n"); test_v2_bowtie ();
  test_v2_bad_quads ();
  fprintf (stderr, "@locale\n"); test_v2_locale ();
  if (g_fail) return 1;
  puts ("all GEGL render checks passed");
  return 0;
}