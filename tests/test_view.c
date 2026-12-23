/* test_view.c - pw_quads_render_view: screen-resolution render of the
   visible region (ABI 7). */
#include "perspective_core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf ("FAIL line %d: ", __LINE__); \
  printf (__VA_ARGS__); printf ("\n"); } } while (0)

static double rnd (double a, double b) { return a + (b - a) * (rand () / (double) RAND_MAX); }

static void mkquad (PwQuad *q, double w, double h, int jitter)
{
  double x0 = rnd (0.1 * w, 0.4 * w), y0 = rnd (0.1 * h, 0.4 * h);
  double x1 = rnd (0.6 * w, 0.9 * w), y1 = rnd (0.6 * h, 0.9 * h);
  double s[4][2] = { {x0, y0}, {x1, y0}, {x1, y1}, {x0, y1} };
  memcpy (q->s, s, sizeof s);
  for (int i = 0; i < 4; i++)
    {
      q->d[i][0] = s[i][0] + (jitter ? rnd (-0.08 * w, 0.08 * w) : 0);
      q->d[i][1] = s[i][1] + (jitter ? rnd (-0.08 * h, 0.08 * h) : 0);
    }
  pw_quad_prepare (q);
}

static float *mkimg (int w, int h, int ch)
{
  float *p = malloc ((size_t) w * h * ch * sizeof *p);
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++)
      for (int c = 0; c < ch; c++)
        p[((size_t) y * w + x) * ch + c] =
          c == 3 ? 1.0f : (float) (((x * 7 + y * 3 + c * 11) % 97) / 96.0);
  return p;
}

/* 1. vs = ssc = 1, view at origin == the established preview renderer. */
static void test_matches_preview (void)
{
  int W = 90, H = 70;
  float *img = mkimg (W, H, 4);
  PwQuad q[2] = {0};
  mkquad (&q[0], W, H, 1); mkquad (&q[1], W, H, 1);
  uint32_t *a = calloc ((size_t) W * H, 4), *b = calloc ((size_t) W * H, 4);
  CHECK (pw_quads_render_preview (q, 2, W, H, img, W, H, 4, W, H, a, W) == 0, "preview");
  CHECK (pw_quads_render_view (q, 2, img, W, H, 4, 0, 0, 1.0, 0, 0, 1.0, 0,
                               W, H, b, W) == 0, "view");
  long diff = 0;
  for (int i = 0; i < W * H; i++) if (a[i] != b[i]) diff++;
  CHECK (diff == 0, "view(vs=1) differs from preview in %ld px", diff);
  free (img); free (a); free (b);
}

/* 2. A cropped view with a sub-buffer == the same crop of the full render. */
static void test_subregion (void)
{
  srand (7);
  for (int it = 0; it < 300; it++)
    {
      int W = 60 + rand () % 200, H = 50 + rand () % 160;
      float *img = mkimg (W, H, 4);
      int nq = 1 + rand () % 3;
      PwQuad q[3] = {0};
      for (int k = 0; k < nq; k++) mkquad (&q[k], W, H, 1);
      double vs = rnd (0.5, 3.0);
      int ow = (int) (W * vs), oh = (int) (H * vs);
      uint32_t *full = calloc ((size_t) ow * oh, 4);
      int cubic = vs > 1.0;
      CHECK (pw_quads_render_view (q, nq, img, W, H, 4, 0, 0, 1.0, 0, 0, vs,
                                   cubic, ow, oh, full, ow) == 0, "full");
      /* random window */
      int cw = 8 + rand () % (ow > 16 ? ow - 8 : 1), ch = 8 + rand () % (oh > 16 ? oh - 8 : 1);
      if (cw > ow) cw = ow;
      if (ch > oh) ch = oh;
      int cx = rand () % (ow - cw + 1), cy = rand () % (oh - ch + 1);
      /* required source for the window (image px), grown by 3 */
      int rx = (int) floor (cx / vs), ry = (int) floor (cy / vs);
      int rw = (int) ceil (cw / vs) + 2, rh = (int) ceil (ch / vs) + 2;
      int x0, y0, x1, y1;
      CHECK (pw_quads_required_source (q, nq, W, H, rx, ry, rw, rh,
                                       &x0, &y0, &x1, &y1) == 0, "req");
      x0 = x0 - 3 < 0 ? 0 : x0 - 3; y0 = y0 - 3 < 0 ? 0 : y0 - 3;
      x1 = x1 + 3 > W ? W : x1 + 3; y1 = y1 + 3 > H ? H : y1 + 3;
      int sw = x1 - x0, sh = y1 - y0;
      float *sub = malloc ((size_t) sw * sh * 4 * sizeof *sub);
      for (int y = 0; y < sh; y++)
        memcpy (&sub[(size_t) y * sw * 4], &img[((size_t) (y + y0) * W + x0) * 4],
                (size_t) sw * 4 * sizeof *sub);
      uint32_t *crop = calloc ((size_t) cw * ch, 4);
      CHECK (pw_quads_render_view (q, nq, sub, sw, sh, 4, x0, y0, 1.0,
                                   cx / vs, cy / vs, vs, cubic, cw, ch, crop, cw) == 0, "crop");
      /* view_x + (ox+.5)/vs vs (ox+cx+.5)/vs differ by an ulp, which can
         flip one 8-bit rounding: allow 1 LSB, nothing more. */
      long diff = 0;
      for (int y = 0; y < ch; y++)
        for (int x = 0; x < cw; x++)
          {
            uint32_t u = crop[(size_t) y * cw + x];
            uint32_t v = full[(size_t) (y + cy) * ow + x + cx];
            for (int sh_ = 0; sh_ < 32; sh_ += 8)
              if (abs ((int) ((u >> sh_) & 255) - (int) ((v >> sh_) & 255)) > 1)
                { diff++; break; }
          }
      CHECK (diff == 0, "iter %d: crop differs in %ld px (vs %.2f cubic %d)", it, diff, vs, cubic);
      free (img); free (full); free (sub); free (crop);
    }
}

/* 3. Catmull-Rom reproduces a linear ramp exactly (away from the border). */
static void test_cubic_ramp (void)
{
  int W = 32, H = 32;
  float *img = malloc ((size_t) W * H * 4 * sizeof *img);
  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x++)
      { float v = (x * 0.02f + y * 0.01f); float *p = &img[((size_t) y * W + x) * 4];
        p[0] = p[1] = p[2] = v; p[3] = 1; }
  int vs = 4, ow = 16 * vs, oh = 16 * vs;
  uint32_t *o = calloc ((size_t) ow * oh, 4);
  CHECK (pw_quads_render_view (NULL, 0, img, W, H, 4, 0, 0, 1.0, 8, 8, vs, 1,
                               ow, oh, o, ow) == 0, "cubic");
  double maxe = 0;
  for (int y = 0; y < oh; y++)
    for (int x = 0; x < ow; x++)
      {
        double ix = 8 + (x + 0.5) / vs, iy = 8 + (y + 0.5) / vs;
        double want = (ix - 0.5) * 0.02 + (iy - 0.5) * 0.01;
        double got = ((o[(size_t) y * ow + x] >> 16) & 255) / 255.0;
        if (fabs (got - want) > maxe) maxe = fabs (got - want);
      }
  CHECK (maxe < 1.0 / 255 + 1e-4, "cubic ramp max error %.4f", maxe);
  free (img); free (o);
}

/* 4. Mip level (ssc = 0.5) at vs = 0.5: flat regions stay flat, no crash. */
static void test_level (void)
{
  int W = 128, H = 96, LW = 64, LH = 48;
  float *lvl = malloc ((size_t) LW * LH * 4 * sizeof *lvl);
  for (int i = 0; i < LW * LH; i++)
    { lvl[i*4] = 0.25f; lvl[i*4+1] = 0.5f; lvl[i*4+2] = 0.75f; lvl[i*4+3] = 1; }
  PwQuad q = {0}; mkquad (&q, W, H, 1);
  uint32_t *o = calloc ((size_t) LW * LH, 4);
  CHECK (pw_quads_render_view (&q, 1, lvl, LW, LH, 4, 0, 0, 0.5, 0, 0, 0.5, 0,
                               LW, LH, o, LW) == 0, "level");
  int bad = 0;
  for (int i = 0; i < LW * LH; i++)
    if (((o[i] >> 16) & 255) != 64 || ((o[i] >> 8) & 255) != 128 || (o[i] & 255) != 191) bad++;
  CHECK (bad == 0, "flat level changed in %d px", bad);
  free (lvl); free (o);
}

/* 5. Bad arguments are rejected, not crashed on. */
static void test_args (void)
{
  float px[4] = {0, 0, 0, 1}; uint32_t o[1];
  CHECK (pw_quads_render_view (NULL, 0, NULL, 1, 1, 4, 0, 0, 1, 0, 0, 1, 0, 1, 1, o, 1) == -1, "null src");
  CHECK (pw_quads_render_view (NULL, 0, px, 1, 1, 4, 0, 0, 0, 0, 0, 1, 0, 1, 1, o, 1) == -1, "ssc 0");
  CHECK (pw_quads_render_view (NULL, 0, px, 1, 1, 4, 0, 0, 1, 0, 0, 0, 0, 1, 1, o, 1) == -1, "vs 0");
  CHECK (pw_quads_render_view (NULL, 1, px, 1, 1, 4, 0, 0, 1, 0, 0, 1, 0, 1, 1, o, 1) == -1, "n>0 null q");
  CHECK (pw_quads_render_view (NULL, 0, px, 1, 1, 4, 0, 0, 1, 0, 0, 1, 0, 1, 1, o, 1) == 0, "1x1 ok");
}

int main (void)
{
  test_matches_preview ();
  test_subregion ();
  test_cubic_ramp ();
  test_level ();
  test_args ();
  if (fails) { printf ("%d FAILED\n", fails); return 1; }
  puts ("all view checks passed");
  return 0;
}
