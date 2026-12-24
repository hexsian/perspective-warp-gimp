/* test_required.c - tight source-region selection (pw_required_source) and
 * tile rendering through it: the per-tile source buffer must cover every
 * pixel the mesh samples, and tiled renders must match full renders. */

#include "perspective_core.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_fail = 0;
#define CHECK(cond, ...) do { if (!(cond)) \
  { printf ("FAIL %s:%d: ", __FILE__, __LINE__); printf (__VA_ARGS__); \
    printf ("\n"); g_fail++; } } while (0)

/* Deterministic LCG so runs are reproducible. */
static unsigned long long g_rng = 1u;
static void rng_seed (unsigned long long s) { g_rng = s * 2654435761ULL + 1u; }
static double rnd (void)
{
  g_rng = g_rng * 6364136223846793005ULL + 1442695040888963407ULL;
  return (double) ((g_rng >> 33) & 0xFFFFFF) / 16777215.0;
}
static int rnd_int (int a, int b) { return a + (int) (rnd () * (b - a + 1e-9)); }

/* Random mesh with random pins near their rest positions: the map stays
   non-folded (cells invertible), like a real edit. */
static PwMesh *random_mesh (double w, double h)
{
  int cols = rnd_int (2, 12), rows = rnd_int (2, 12);
  PwMesh *m = pw_mesh_new (cols, rows, w, h);
  int pins = rnd_int (1, 6);
  for (int k = 0; k < pins; k++)
    {
      int i = rnd_int (0, cols), j = rnd_int (0, rows);
      double cx = w * i / cols, cy = h * j / rows;
      pw_mesh_pin_at (m, i, j, cx * (0.7 + 0.6 * rnd ()),
                            cy * (0.7 + 0.6 * rnd ()));
    }
  pw_mesh_seed_homography (m);
  pw_mesh_solve (m, 1.0);
  return m;
}

/* For one ROI: every bilinear tap of every target pixel must fall inside
   the region returned by pw_required_source. Returns uncovered count
   (-1 on API failure). */
static long check_roi_coverage (const PwVec2 *v, int cols, int rows,
                                double mw, double mh,
                                int src_w, int src_h,
                                int rx, int ry, int rw, int rh)
{
  int x0, y0, x1, y1;
  if (pw_required_source (v, cols, rows, mw, mh, src_w, src_h,
                          rx, ry, rw, rh, &x0, &y0, &x1, &y1) < 0)
    return -1;
  CHECK (x0 >= 0 && x1 <= src_w && y0 >= 0 && y1 <= src_h && x1 > x0 && y1 > y0,
         "region bounds [0,%d)x[0,%d): got [%d,%d)x[%d,%d)",
         src_w, src_h, x0, x1, y0, y1);

  long uncovered = 0;
  for (int oy = 0; oy < rh; oy++)
    for (int ox = 0; ox < rw; ox++)
      {
        /* pw_warp_row maps dest (x_off+ox+0.5) through the full extent;
           with full_w == mesh_w the pixel sits at px = rx + ox + 0.5. */
        double px = rx + ox + 0.5, py = ry + oy + 0.5;
        float fx, fy;
        if (pw_mesh_src_at (v, cols, rows, mw, mh, src_w, src_h,
                            px, py, &fx, &fy) != 0)
          continue; /* degenerate cell: nothing sampled */

        /* Bilinear taps exactly as sample_bil picks them (full-image
           pixel coords, edge-clamped). */
        float cfx = fx < 0.0f ? 0.0f : (fx > src_w - 1 ? (float) src_w - 1 : fx);
        float cfy = fy < 0.0f ? 0.0f : (fy > src_h - 1 ? (float) src_h - 1 : fy);
        int tx0 = (int) cfx, ty0 = (int) cfy;
        int tx1 = tx0 + 1 < src_w ? tx0 + 1 : src_w - 1;
        int ty1 = ty0 + 1 < src_h ? ty0 + 1 : src_h - 1;
        if (!(tx0 >= x0 && tx0 < x1 && tx1 >= x0 && tx1 < x1 &&
              ty0 >= y0 && ty0 < y1 && ty1 >= y0 && ty1 < y1))
          uncovered++;
      }
  return uncovered;
}

/* Render one tile through the tight region and compare with a full render. */
static void check_tile (const PwVec2 *v, int cols, int rows,
                        double mw, double mh,
                        const float *src, int W, int H, int CH,
                        const float *ref,
                        int tx, int ty, int tw, int th)
{
  int rx, ry, rw, rh;
  if (pw_required_source (v, cols, rows, mw, mh, W, H,
                          tx, ty, tw, th, &rx, &ry, &rw, &rh) < 0)
    { CHECK (0, "required_source failed for tile"); return; }
  /* pw_required_source returns absolute coordinates (x0,y0,x1,y1). */
  int rw_abs = rw - rx, rh_abs = rh - ry;
  CHECK (rw_abs > 0 && rh_abs > 0, "required region non-empty");
  CHECK (rx >= 0 && ry >= 0 && rw <= W && rh <= H,
         "required region within image bounds");

  float *sub = malloc ((size_t) rw_abs * rh_abs * CH * sizeof (float));
  CHECK (sub != NULL, "malloc sub");
  if (!sub) return;
  for (int j = 0; j < rh_abs; j++)
    memcpy (sub + (size_t) j * rw_abs * CH,
            src + ((size_t) (ry + j) * W + rx) * CH,
            (size_t) rw_abs * CH * sizeof (float));

  float *dst = calloc ((size_t) tw * th * CH, sizeof (float));
  CHECK (dst != NULL, "calloc dst");
  if (!dst) { free (sub); return; }
  for (int y = 0; y < th; y++)
    CHECK (pw_warp_row (v, cols, rows, mw, mh, mw, mh,
                        sub, W, H, CH, rx, ry, rw_abs, rh_abs,
                        y, tw, th, tx, ty, dst + (size_t) y * tw * CH) == 0,
           "tight tile warp row");

  int diffs = 0;
  for (int y = 0; y < th && diffs < 3; y++)
    for (int x = 0; x < tw && diffs < 3; x++)
      for (int c = 0; c < CH; c++)
        {
          float a = dst[(size_t) y * tw * CH + x * CH + c];
          float b = ref[((size_t) (ty + y) * W + tx + x) * CH + c];
          if (fabsf (a - b) >= 1e-6f) diffs++;
        }
  CHECK (diffs == 0, "tight-region tile matches full render (%d diffs)", diffs);
  free (sub);
  free (dst);
}

/* Brute-force coverage over random meshes and ROIs (incl. tiny edge and
   outside-grid ROIs): uncovered taps must be zero everywhere. */
static void test_coverage (void)
{
  const int src = 128;
  long total_px = 0, uncovered_all = 0;
  for (int trial = 0; trial < 640; trial++)
    {
      rng_seed (1000 + trial);
      PwMesh *m = random_mesh (src, src);
      int cols = pw_mesh_cols (m), rows = pw_mesh_rows (m);
      const PwVec2 *v = pw_mesh_verts (m, NULL);

      for (int k = 0; k < 12; k++)
        {
          rng_seed (7000 + trial * 100 + k);
          int sizes[4] = { 16, 33, 64, src / 2 };
          int rw_ = sizes[rnd_int (0, 3)], rh_ = sizes[rnd_int (0, 3)];
          if (rw_ < 16) rw_ = 16;
          if (rh_ < 16) rh_ = 16;
          int rx = rnd_int (-rw_ / 2 - 8, src + 8);
          int ry = rnd_int (-rh_ / 2 - 8, src + 8);

          long un = check_roi_coverage (v, cols, rows, src, src, src, src,
                                        rx, ry, rw_, rh_);
          if (un < 0)
            { CHECK (0, "coverage: required_source failed"); continue; }
          uncovered_all += un;
          total_px += (long) rw_ * rh_;
        }
      pw_mesh_free (m);
    }
  printf ("coverage: %ld px, %ld uncovered\n", total_px, uncovered_all);
  CHECK (uncovered_all == 0, "%ld taps outside tight region", uncovered_all);
  CHECK (total_px > 10000000, "expected tens of millions of pixels, got %ld", total_px);
}

/* Tiled render via tight source region == full render, odd tiles too. */
static void test_tile_render (void)
{
  const int W = 96, H = 64, CH = 3;
  float *src = malloc ((size_t) W * H * CH * sizeof (float));
  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x++)
      for (int c = 0; c < CH; c++)
        src[(y * W + x) * CH + c] = (float) (x * 7 + y * 13 + c * 5);

  PwMesh *m = pw_mesh_new (4, 3, W, H);
  int cols = pw_mesh_cols (m), rows = pw_mesh_rows (m);
  /* Mildly warped homography-ish pins; interior pin stays inside. */
  pw_mesh_pin_at (m, 0, 0, -6, -4);
  pw_mesh_pin_at (m, cols, 0, W + 8, -2);
  pw_mesh_pin_at (m, cols, rows, W + 4, H + 6);
  pw_mesh_pin_at (m, 0, rows, -3, H + 5);
  pw_mesh_seed_homography (m);
  pw_mesh_solve (m, 1.0);
  const PwVec2 *s = pw_mesh_verts (m, NULL);

  float *ref = calloc ((size_t) W * H * CH, sizeof (float));
  for (int y = 0; y < H; y++)
    CHECK (pw_warp_row (s, cols, rows, W, H, W, H, src, W, H, CH,
                        0, 0, W, H, y, W, H, 0, 0, ref + (size_t) y * W * CH) == 0,
           "full render row");

  for (int ty = 0; ty < H; ty += 13)
    for (int tx = 0; tx < W; tx += 17)
      {
        int tw = (tx + 17 <= W) ? 17 : W - tx;
        int th = (ty + 13 <= H) ? 13 : H - ty;
        check_tile (s, cols, rows, W, H, src, W, H, CH, ref, tx, ty, tw, th);
      }

  /* Efficiency probe: ROI 256x256 over a light 4096x4096 warp reads
     < 10% of the source area on average. */
  PwMesh *big = pw_mesh_new (16, 16, 4096, 4096);
  int bc = pw_mesh_cols (big), br = pw_mesh_rows (big);
  for (int i = 0; i <= bc; i++)
    for (int j = 0; j <= br; j++)
      {
        double cx = 4096.0 * i / bc, cy = 4096.0 * j / br;
        pw_mesh_pin_at (big, i, j, cx * (0.9 + 0.2 * ((i * 31 + j * 17) % 100) / 100.0),
                              cy * (0.9 + 0.2 * ((i * 13 + j * 29) % 100) / 100.0));
      }
  pw_mesh_seed_homography (big);
  pw_mesh_solve (big, 1.0);
  const PwVec2 *bv = pw_mesh_verts (big, NULL);
  double bmx = bv[(bc + 1) * (br + 1) - 1].x, bmy = bv[bc * (br + 1)].y;

  long total_px = 0;
  int nroi = 0;
  for (int ry = 512; ry <= 3300; ry += 700)
    for (int rx = 512; rx <= 3300; rx += 900)
      {
        int x0, y0, x1, y1;
        if (pw_required_source (bv, bc, br, bmx, bmy, 4096, 4096,
                                rx, ry, 256, 256, &x0, &y0, &x1, &y1) < 0)
          continue;
        total_px += (long) (x1 - x0) * (y1 - y0);
        nroi++;
      }
  double pct = nroi ? (double) total_px / nroi / (4096.0 * 4096.0) * 100.0 : 1e9;
  printf ("read area: %.2f%% of source on average (%d ROIs)\n", pct, nroi);
  pw_mesh_free (m);
  free (src);
  free (ref);
  pw_mesh_free (big);
  CHECK (nroi > 0 && pct < 10.0, "ROI source area %.2f%% should be < 10%%", pct);
}

int main (void)
{
  test_coverage ();
  test_tile_render ();
  if (g_fail) return 1;
  puts ("all required-region checks passed");
  return 0;
}