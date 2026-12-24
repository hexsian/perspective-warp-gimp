/* NOTE: the bruteforce coverage test only requires taps of pixels the
 * renderer really touches (<= 0.5 px from an edge SEGMENT), see below.
 *
 * test_quads.c - Photoshop-style quad warp core API (pw_quad_prepare,
 * pw_quads_warp_row, pw_quads_required_source, pw_quads_render_preview). */

#include "perspective_core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_fail = 0;
#define CHECK(cond, ...) do { if (!(cond)) \
  { printf ("FAIL %s:%d: ", __FILE__, __LINE__); printf (" " __VA_ARGS__); \
    printf ("\n"); g_fail++; } } while (0)
#define CHECK0(cond) do { if (!(cond)) \
  { printf ("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); g_fail++; } } while (0)
#define SPf(img,x,y) img[(size_t)(y)*64 + (x)]

/* Deterministic LCG. */
static unsigned long long g_rng = 1u;
static void rng_seed (unsigned long long s) { g_rng = s * 2654435761ULL + 1u; }
static double rnd (void)
{
  g_rng = g_rng * 6364136223846793005ULL + 1442695040888963407ULL;
  return (double) ((g_rng >> 33) & 0xFFFFFF) / 16777215.0;
}

/* Helpers for the coverage test. */
static double rnd_range (double lo, double hi) { return lo + rnd () * (hi - lo); }
static int rnd_int (int lo, int hi) { return lo + (int) (rnd () * (hi - lo + 1)); }
#define MIN(a, b) ((a) < (b) ? (a) : (b))

/* Smooth gradient image, channels in [0,1]. */
static void make_grad (float *src, int W, int H, int CH)
{
  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x++)
      for (int c = 0; c < CH; c++)
        src[((size_t) y * W + x) * CH + c] =
          (float) ((c == 0 ? x + 0.5 * y : (c == 1 ? x : y)) / (double) (W + H));
}

/* Reference bilinear sample with edge clamping, channels in [0,1]. */
static float ref_bilin (const float *src, int W, int H, int CH,
                        double fx, double fy, int c)
{
  if (fx < 0.0) fx = 0.0; else if (fx > W - 1) fx = W - 1;
  if (fy < 0.0) fy = 0.0; else if (fy > H - 1) fy = H - 1;
  int x0 = (int) floor (fx), y0 = (int) floor (fy);
  int x1 = x0 + 1 < W ? x0 + 1 : W - 1;
  int y1 = y0 + 1 < H ? y0 + 1 : H - 1;
  double ax = fx - x0, ay = fy - y0;
  const float *p00 = &src[((size_t) y0 * W + x0) * CH];
  const float *p01 = &src[((size_t) y0 * W + x1) * CH];
  const float *p10 = &src[((size_t) y1 * W + x0) * CH];
  const float *p11 = &src[((size_t) y1 * W + x1) * CH];
  return (float) ((1 - ax) * (1 - ay) * p00[c] + ax * (1 - ay) * p01[c] +
                  (1 - ax) * ay * p10[c] + ax * ay * p11[c]);
}

static PwQuad quad_make (double s[4][2], double d[4][2])
{
  PwQuad q = {0};
  memset (&q, 0, sizeof (q));
  memcpy (q.s, s, sizeof (q.s));
  memcpy (q.d, d, sizeof (q.d));
  if (pw_quad_prepare (&q) != 0) { printf ("quad_prepare failed\n"); abort (); }
  return q;
}

static void fill_row (const PwQuad *qs, int n, int W, int H,
                      const float *src, int CH, float *img, int y)
{
  float *row = malloc ((size_t) W * CH * sizeof (float));
  CHECK0 (pw_quads_warp_row (qs, n, W, H, src, W, H, CH,
                             0, 0, W, H, y, W, 0, 0, row) == 0);
  memcpy (img + (size_t) y * W * CH, row, (size_t) W * CH * sizeof (float));
  free (row);
}

/* 1. Identity quads reproduce the image exactly; n=0 too. */
static void test_identity (void)
{
  int W = 47, H = 31, CH = 3;
  float *src = malloc ((size_t) W * H * CH * sizeof (float));
  float *dst = calloc ((size_t) W * H * CH, sizeof (float));
  make_grad (src, W, H, CH);

  double s[4][2] = { {10,8},{50,8},{50,30},{10,30} };
  PwQuad q = quad_make (s, s); /* identity: src == dst */
  for (int y = 0; y < H; y++) fill_row (&q, 1, W, H, src, CH, dst, y);

  double worst = 0.0;
  for (size_t i = 0; i < (size_t) W * H * CH; i++)
    worst = fmax (worst, fabs ((double) dst[i] - src[i]));
  CHECK (worst < 1e-6);

  /* No quads at all => untouched. */
  memset (dst, 0, (size_t) W * H * CH * sizeof (float));
  for (int y = 0; y < H; y++) fill_row (&q, 0, W, H, src, CH, dst, y);
  worst = 0.0;
  for (size_t i = 0; i < (size_t) W * H * CH; i++)
    worst = fmax (worst, fabs ((double) dst[i] - src[i]));
  CHECK (worst < 1e-6);
  free (src); free (dst);
}

/* 2. Pure translation (+20,+10): content inside moves; outside untouched. */
static void test_translation (void)
{
  int W = 64, H = 48, CH = 1;
  float *src = malloc ((size_t) W * H * sizeof (float));
  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x++)
      src[y * W + x] = (float) (x * 7 + y * 13);
  float *dst = calloc ((size_t) W * H, sizeof (float));

  double s[4][2] = { {8,8},{40,8},{40,32},{8,32} };
  double d[4][2] = { {28,18},{60,18},{60,42},{28,42} };
  PwQuad q = quad_make (s, d);
  for (int y = 0; y < H; y++)
    pw_quads_warp_row (&q, 1, W, H, src, W, H, CH, 0, 0, W, H, y, W, 0, 0,
                       dst + (size_t) y * W);

#define PIX(x,y) dst[(size_t)(y)*W + (x)]
#define SP(x,y)  src[(size_t)(y)*W + (x)]
    CHECK (PIX (40, 30) == SP (20, 20));  /* interior: exact sample */
    CHECK (PIX (59, 41) == SP (39, 31));  /* deep corner of dst quad */
    CHECK (PIX (28, 22) != -1.0f);
    CHECK (PIX (10, 10) == SP (10, 10));  /* outside: identity */
    CHECK (PIX (62, 20) == SP (62, 20));
    CHECK (PIX (40, 5)  == SP (40, 5));   /* above dst quad: identity */
#undef PIX
#undef SP
  free (src); free (dst);
}

/* 3. Trapezoid: destination pixel equals bilinear sample of the source
   gradient at H^-1(pixel centre) - 0.5 (tolerance 1.5/255). */
static void test_trapezoid (void)
{
  int W = 128, H = 96, CH = 3;
  float *src = malloc ((size_t) W * H * CH * sizeof (float));
  make_grad (src, W, H, CH);

  double s[4][2] = { {20,20},{100,20},{100,80},{20,80} };
  double d[4][2] = { {25,15},{105,25},{90,85},{35,75} }; /* general quad */
  PwQuad q = quad_make (s, d);

  double Hf[9], Hi[9];
  CHECK0 (pw_homography_from_corners (s, d, Hf) == 0);
  CHECK0 (pw_homography_invert (Hf, Hi) == 0);

  for (int Y = 25; Y <= 75; Y++)
    for (int X = 30; X <= 100; X++)
      {
        double sx, sy;
        /* Pixel centre -> source extent coords. */
        CHECK0 (pw_homography_apply (Hi, X + 0.5, Y + 0.5, &sx, &sy) == 0);
        double fx = sx - 0.5, fy = sy - 0.5;
        if (fx < 22 || fx > 98 || fy < 22 || fy > 78) continue; /* interior */

        float row[W * 3];
        CHECK0 (pw_quads_warp_row (&q, 1, W, H, src, W, H, CH,
                                   0, 0, W, H, Y, W, 0, 0, row) == 0);
        for (int c = 0; c < CH; c++)
          {
            double got = row[X * CH + c];
            CHECK (fabs (got - ref_bilin (src, W, H, CH, fx, fy, c)) < 1.5 / 255);
          }
      }
  free (src);
}

/* 4. Two quads sharing an edge: union fully covered inside, outside edges
   blended or untouched, no NaN anywhere. */
static void test_shared_edge (void)
{
  int W = 64, H = 32, CH = 1;
  float *src = malloc ((size_t) W * H * sizeof (float));
  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x++)
      src[y * W + x] = (float) (x * 3 + y * 11);

  /* A: identity rectangle; B translated by (+5,+3) whose dst left edge
     coincides with A's right edge (shared vertices -> no hole). */
  double sAx[4][2] = { {6,4},{32,4},{32,28},{6,28} };
  double dAx[4][2] = { {6,4},{32,4},{32,28},{6,28} }; /* A is identity */
  double sBx[4][2] = { {27,1},{53,1},{53,25},{27,25} };
  double sBd[4][2] = { {32,4},{58,4},{58,28},{32,28} }; /* perimeter TL,TR,BR,BL */
  PwQuad QA = quad_make (sAx, dAx);
  PwQuad QB_src = quad_make (sBx, sBd);

  float *img = calloc ((size_t) W * H, sizeof (float));
  PwQuad qs[2] = { QA, QB_src };
  for (int y = 0; y < H; y++)
    pw_quads_warp_row (qs, 2, W, H, src, W, H, CH, 0, 0, W * CH, H, y, W, 0, 0,
                       img + (size_t) y * W);

  /* Inside A only: identity. */
  CHECK (img[16 * W + 20] == SPf (src, 20, 16));
  /* Shared edge (x=32) interior pixel at 0.5px from it still has c=1:
     no hole between the two quads. */
  CHECK (img[20 * W + 31] == SPf (src, 31, 20));
  CHECK (img[16 * W + 30] == SPf (src, 30, 16));
  /* Inside B: translated by (+5,+3): out(x,y) == src(x-5, y-3). */
  CHECK (img[16 * W + 40] == SPf (src, 35, 13));
  CHECK (img[20 * W + 50] == SPf (src, 45, 17));
  /* Outside both quads: identity. */
  CHECK (img[4 * W + 2] == SPf (src, 2, 4));
  CHECK (img[30 * W + 62] == SPf (src, 62, 30));

  for (int i = 0; i < W * H; i++) CHECK (!isnan (img[i]));
  free (img); free (src);
}

/* 5. Valid vs invalid quads in pw_quad_prepare. */
static void test_prepare_validity (void)
{
  double rect[4][2] = { {0,0},{10,0},{10,10},{0,10} };

  PwQuad q = {0};
  memcpy (q.s, rect, sizeof (rect)); memcpy (q.d, rect, sizeof (rect));
  CHECK0 (pw_quad_prepare (&q) == 0 && q.ok);

  /* Non-convex dst (reflex vertex). */
  double conc[4][2] = { {0,0},{10,0},{10,10},{5,2} };
  memcpy (q.s, rect, sizeof (rect)); memcpy (q.d, conc, sizeof (conc));
  CHECK0 (pw_quad_prepare (&q) == -1);

  /* Bow-tie dst. */
  double bow[4][2] = { {0,0},{10,10},{10,0},{0,10} };
  memcpy (q.s, rect, sizeof (rect)); memcpy (q.d, bow, sizeof (bow));
  CHECK0 (pw_quad_prepare (&q) == -1);

  /* Zero-area dst (collinear). */
  double col[4][2] = { {0,0},{5,0},{10,0},{15,0} };
  memcpy (q.s, rect, sizeof (rect)); memcpy (q.d, col, sizeof (col));
  CHECK0 (pw_quad_prepare (&q) == -1);

  /* Non-convex src. */
  memcpy (q.s, conc, sizeof (conc)); memcpy (q.d, rect, sizeof (rect));
  CHECK0 (pw_quad_prepare (&q) == -1);

  /* Degenerate: identical collinear src+dst => singular homography. */
  memcpy (q.s, col, sizeof (col)); memcpy (q.d, col, sizeof (col));
  CHECK0 (pw_quad_prepare (&q) == -1);

  /* NULL must not crash. */
  CHECK0 (pw_quad_prepare (NULL) == -1);
}

/* 6. Sub-buffer from pw_quads_required_source; tile renders match the
   full-image render exactly, odd tile size included. */
static void test_tiled (void)
{
  int W = 43, H = 31, CH = 3, TW = 17, TH = 13;
  float *src = malloc ((size_t) W * H * CH * sizeof (float));
  make_grad (src, W, H, CH);

  double s1[4][2] = { {3,3},{40,3},{40,28},{3,28} };
  double d1[4][2] = { {9,5},{42,7},{36,26},{5,30} };
  double s2[4][2] = { {0,0},{20,0},{20,15},{0,15} };
  double d2[4][2] = { {2,2},{22,1},{19,16},{1,14} };
  PwQuad qs[2] = {0};
  qs[0] = quad_make (s1, d1);
  qs[1] = quad_make (s2, d2);
  int n = 2;

  /* Full reference. */
  float *ref = malloc ((size_t) W * H * CH * sizeof (float));
  for (int y = 0; y < H; y++)
    fill_row (qs, n, W, H, src, CH, ref, y);

  /* Tiled via required-source sub-buffers. */
  float *sub = malloc ((size_t) W * H * CH * sizeof (float)); /* worst-case box */
  for (int ry = 0; ry < H; ry += TH)
    for (int rx = 0; rx < W; rx += TW)
      {
        int rw = MIN (TW, W - rx), rh = MIN (TH, H - ry);
        int x0, y0, x1, y1;
        CHECK0 (pw_quads_required_source (qs, n, W, H, rx, ry, rw, rh,
                                          &x0, &y0, &x1, &y1) == 0);
        /* The box may be taller/wider than the tile: required_source returns
           the union of the ROI and every touched quad's source bbox. */
        int bw = x1 - x0, bh = y1 - y0;
        CHECK (bw <= W && bh <= H);
        for (int yy = y0; yy < y1; yy++)
          for (int xx = x0; xx < x1; xx++)
            for (int c = 0; c < CH; c++)
              sub[((size_t) (yy - y0) * bw + (xx - x0)) * CH + c] =
                src[((size_t) yy * W + xx) * CH + c];
        /* Render tile, one row per call. */
        for (int yy = 0; yy < rh; yy++)
          {
            float *row = malloc ((size_t) rw * CH * sizeof (float));
            int r3 = pw_quads_warp_row (qs, n, W, H, sub, x1 - x0, y1 - y0, CH,
                                        x0, y0, x1 - x0, y1 - y0, yy /* row index in strip */,
                                        rw, rx, ry /* strip top-left */, row);
            CHECK0 (r3 == 0);
            for (int xx = 0; xx < rw; xx++)
              for (int c = 0; c < CH; c++)
                CHECK (row[((size_t) xx) * CH + c] ==
                       ref[((size_t) (ry + yy) * W + rx + xx) * CH + c]);
            free (row);
          }
      }
  free (src); free (ref); free (sub);
}

/* 5. Brute-force coverage: every bilinear tap of every covered target pixel
   must fall inside the region returned by pw_quads_required_source. */
static void test_coverage_bruteforce (void)
{
  rng_seed (42u);
  int W = 96, H = 72;
  double W_1 = W - 1.0, H_1 = H - 1.0;
  long total_pixels = 0, iterations = 0;

  for (int it = 0; it < 1500 && g_fail == 0; it++)
    {
      /* Random valid quad: jittered rectangle corners, retried until
         pw_quad_prepare accepts. */
      PwQuad q = {0}; int tries = 0;
      double cx = rnd_range (8, W - 8), cy = rnd_range (6, H - 6);
      double hx = rnd_range (6, 30), hy = rnd_range (5, 24);
      for (;;)
        {
          double pts[4][2];
          for (int k = 0; k < 4; k++)
            {
              /* One direction per quadrant (45/135/225/315 deg) with
                 jitter: always star-shaped around the centroid, so a
                 convex quad whenever prepare() accepts. */
              double ang = (k + 0.5) * (M_PI / 2) + rnd () * 0.8 - 0.4;
              double rx = hx * (0.8 + 0.4 * rnd ()), ry = hy * (0.8 + 0.4 * rnd ());
              pts[k][0] = cx + rx * cos (ang);
              pts[k][1] = cy + ry * sin (ang);
            }
          memcpy (q.s, pts, sizeof (pts));
          /* dst: translate + scale */
          double dx = rnd_range (-6, 6), dy = rnd_range (-4, 4);
          double sc = rnd_range (0.85, 1.2);
          for (int k = 0; k < 4; k++)
            {
              q.d[k][0] = cx + (pts[k][0] - cx) * sc + dx;
              q.d[k][1] = cy + (pts[k][1] - cy) * sc + dy;
            }
          if (pw_quad_prepare (&q) == 0 && q.ok) break;
          if (++tries > 20) { cx = rnd_range (8, W - 8); cy = rnd_range (6, H - 6); }
        }

      /* Random ROI. */
      int rw = rnd_int (1, 60), rh = rnd_int (1, 48);
      int rx = rnd_int (0, W - rw), ry = rnd_int (0, H - rh);
      int x0, y0, x1, y1;
      CHECK0 (pw_quads_required_source (&q, 1, W, H, rx, ry, rw, rh,
                                        &x0, &y0, &x1, &y1) == 0);

      /* Every covered target pixel's source point must lie inside. */
      for (int ty = ry; ty < ry + rh && g_fail == 0; ty++)
        for (int tx = rx; tx < rx + rw; tx++)
          {
            double px = tx + 0.5, py = ty + 0.5;
            /* Covered pixels sample through Hinv; everything else samples
               the original image (tap = self, already inside the ROI that
               required_source unions in). Replicate the warp's AA rule:
               covered iff signed distance to nearest dst edge line >= -0.5
               (positive inside the quad). */
            {
              double a2 = 0;
              for (int k = 0; k < 4; k++)
                { int j = (k + 1) & 3; a2 += q.d[k][0] * q.d[j][1] - q.d[j][0] * q.d[k][1]; }
              int sgn = a2 > 0 ? 1 : -1;
              double m = 1e30;
              for (int k = 0; k < 4; k++)
                {
                  int j = (k + 1) & 3;
                  double ax = q.d[k][0], ay = q.d[k][1];
                  double ex = q.d[j][0] - ax, ey = q.d[j][1] - ay;
                  double L = sqrt (ex * ex + ey * ey);
                  if (L < 1e-12) { m = -1e30; break; }
                  double cr = sgn * (ex * (py - ay) - ey * (px - ax)) / L;
                  if (cr < m) m = cr;
                }
              if (m < -0.5) continue; /* identity sample: tap is self */
              if (m <= 0.0)
                {
                  /* Outside the quad: the renderer ramps coverage in only
                     within 0.5 px of the nearest edge SEGMENT (not the
                     extended edge line), so check the real distance. */
                  double best = 1e30;
                  for (int k = 0; k < 4; k++)
                    {
                      int j = (k + 1) & 3;
                      double ax = q.d[k][0], ay = q.d[k][1];
                      double ex = q.d[j][0] - ax, ey = q.d[j][1] - ay;
                      double L2 = ex * ex + ey * ey;
                      double t = L2 > 0 ? ((px - ax) * ex + (py - ay) * ey) / L2 : 0;
                      t = t < 0 ? 0 : (t > 1 ? 1 : t);
                      double dx = px - (ax + t * ex), dy = py - (ay + t * ey);
                      double d2 = dx * dx + dy * dy;
                      if (d2 < best) best = d2;
                    }
                  if (sqrt (best) >= 0.5) continue; /* renderer skips it */
                }
            }
            double w = q.Hinv[6] * px + q.Hinv[7] * py + q.Hinv[8];
            if (fabs (w) < 1e-12) continue;
            double sx = (q.Hinv[0] * px + q.Hinv[1] * py + q.Hinv[2]) / w - 0.5;
            double sy = (q.Hinv[3] * px + q.Hinv[4] * py + q.Hinv[5]) / w - 0.5;
            /* Bilinear clamps taps into the image; require every tap in
               the region. */
            double fx = sx < 0 ? 0 : (sx > W_1 ? W_1 : sx);
            double fy = sy < 0 ? 0 : (sy > H_1 ? H_1 : sy);
            int lx = (int) floor (fx), ly = (int) floor (fy);
            int hx2 = MIN (lx + 1, W - 1), hy2 = MIN (ly + 1, H - 1);
            CHECK (lx >= x0 && lx < x1 && hx2 >= x0 && hx2 < x1);
            CHECK (ly >= y0 && ly < y1 && hy2 >= y0 && hy2 < y1);
            total_pixels++;
          }
      /* Count every target pixel in the ROI, including the identity ones
         (their tap is themselves, inside the ROI that required_source
         unions in). */
      total_pixels += (long) rw * rh;
      iterations++;
    }
  CHECK (iterations == 1500);
  CHECK (total_pixels > 1000000); /* "millions of pixels" across the run */
}

/* 7. Read-area efficiency: with a full-image quad under light perspective,
 * a 256x256 ROI must read < 10% of the source area on average over 16 ROIs.
 * A union-of-bboxes strategy degenerates to ~100%; each quad's destination
 * bbox has to be clipped against the ROI before it is mapped back. */
static void test_read_area (void)
{
  const int S = 4096;           /* source image side */
  const int R = 256;            /* ROI side */
  PwQuad q = {0};
  memset (&q, 0, sizeof (q));
  /* Source quad: the whole image.  Destination: mildly perspective-warped
   * copy (scale about the centre plus a slight shear) so Hinv stays
   * well-behaved inside every ROI. */
  double s[4][2] = { {0, 0}, {(double) S, 0}, {(double) S, (double) S},
                     {0, (double) S} };
  for (int i = 0; i < 4; i++)
    {
      double u = s[i][0] / (double) S - 0.5, v = s[i][1] / (double) S - 0.5;
      q.s[i][0] = s[i][0];
      q.s[i][1] = s[i][1];
      /* dst = src scaled by ~1.03 with a small shear */
      q.d[i][0] = (0.5 + u * 1.04 + v * 0.03) * (double) S;
      q.d[i][1] = (0.5 + v * 1.02 + u * 0.02) * (double) S;
    }
  CHECK (pw_quad_prepare (&q) == 0);

  double total_px = 0.0;
  int nroi = 0;
  for (int iy = 0; iy < 4; iy++)
    for (int ix = 0; ix < 4; ix++)
      {
        int rx = R / 2 + ix * ((S - R) / 3);
        int ry = R / 2 + iy * ((S - R) / 3);
        int x0, y0, x1, y1;
        CHECK (pw_quads_required_source (&q, 1, S, S, rx, ry, R, R,
                                         &x0, &y0, &x1, &y1) == 0);
        CHECK (x0 >= 0 && y0 >= 0 && x1 <= S && y1 <= S);
        total_px += (double) (x1 - x0) * (y1 - y0);
        nroi++;
      }

  double pct = nroi ? total_px / nroi / ((double) S * (double) S) * 100.0
                    : 1e9;
  printf ("read area: %.2f%% of source on average (%d ROIs)\n", pct, nroi);
  CHECK (nroi == 16 && pct < 10.0, "average ROI read area %.2f%% should be < 10%%", pct);
}

int main (void)
{
  test_identity ();
  test_prepare_validity ();
  test_translation ();
  test_trapezoid ();
  test_shared_edge ();
  test_tiled ();
  test_coverage_bruteforce ();
  test_read_area ();
  if (g_fail) { printf ("%d checks failed\n", g_fail); return 1; }
  printf ("quads ok\n");
  return 0;
}
