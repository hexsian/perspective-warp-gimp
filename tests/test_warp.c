/* test_warp.c - row-wise mesh warp: bilinear inverse map + bilinear sampling. */

#include "perspective_core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_fail = 0;
#define CHECK(cond, msg) do { if (!(cond)) { printf ("FAIL %s:%d: %s\n", __FILE__, __LINE__, msg); g_fail++; } } while (0)
#define CLOSE(a, b) (fabs ((a) - (b)) < 1e-4)

static PwVec2 *grid_mesh (int cols, int rows, double w, double h)
{
  int n = (cols + 1) * (rows + 1);
  PwVec2 *v = malloc (n * sizeof (PwVec2));
  for (int j = 0; j <= rows; j++)
    for (int i = 0; i <= cols; i++)
      { v[j * (cols + 1) + i] = (PwVec2) { w * i / cols, h * j / rows }; }
  return v;
}

/* Identity mesh over a linear ramp: bilinear sampling must be exact. */
static void test_identity (void)
{
  int cols = 3, rows = 2, W = 40, H = 30, CH = 3;
  PwVec2 *v = grid_mesh (cols, rows, 40, 30);
  float *src = malloc ((size_t) W * H * CH * sizeof (float));
  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x++)
      for (int c = 0; c < CH; c++)
        src[((size_t) y * W + x) * CH + c] = (float) (x * 7 + y * 13 + c * 5);
  float *dst = calloc ((size_t) W * CH, sizeof (float));
  int ok = 1;
  for (int y = 0; y < H && ok; y++)
    {
      CHECK (pw_warp_row (v, cols, rows, 40, 30, 40, 30, src, W, H, CH, 0, 0, W, H,
                          y, W, H, 0, 0, dst) == 0, "identity row");
      for (int x = 0; x < W && ok; x++)
        for (int c = 0; c < CH; c++)
          if (!CLOSE (dst[x * CH + c], src[((size_t) y * W + x) * CH + c]))
            { ok = 0; break; }
      CHECK (ok, "identity mesh reproduces source");
    }
  free (v); free (src); free (dst);
}

/* Mesh shifted by (+1,+1) extent units with a linear ramp: output pixel
   (x,y) samples the source at exactly (x-1, y-1), clamped at edges. */
static void test_translation (void)
{
  int cols = 2, rows = 2, W = 20, H = 20, CH = 1;
  PwVec2 *v = grid_mesh (cols, rows, 20, 20);
  for (int i = 0; i < (cols + 1) * (rows + 1); i++)
    { v[i].x += 1; v[i].y += 1; }
  float *src = malloc ((size_t) W * H * sizeof (float));
  float *dst = calloc ((size_t) W * sizeof (float), 1);
  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x++)
      src[y * W + x] = (float) (x * 7 + y * 13);
  int ok = 1;
  for (int y = 0; y < H && ok; y++)
    {
      CHECK (pw_warp_row (v, cols, rows, 20, 20, 20, 20, src, W, H, CH, 0, 0, W, H,
                          y, W, H, 0, 0, dst) == 0, "translate row");
      for (int x = 0; x < W && ok; x++)
        {
          float sx = x - 1, sy = y - 1;
          if (sx < 0) sx = 0;
          if (sx > W - 1) sx = W - 1;
          if (sy < 0) sy = 0;
          if (sy > H - 1) sy = H - 1;
          if (!CLOSE (dst[x], sx * 7 + sy * 13)) { ok = 0; break; }
        }
      CHECK (ok, "translation maps correctly");
    }
  free (v); free (src); free (dst);
}

/* Mesh with a displaced centre vertex (non-trivial map, so tiling really
   exercises the extent-space mapping). */
static PwVec2 *
pin_mesh (int cols, int rows, double w, double h)
{
  PwVec2 *v = grid_mesh (cols, rows, w, h);
  int ci = cols / 2, cj = rows / 2;
  v[cj * (cols + 1) + ci] = (PwVec2) { w * ci / cols + 7.0, h * cj / rows + 5.0 };
  return v;
}

/* Full-image render must equal the same render done tile by tile: right
   half, 32x32 tiles, and odd 17x13 tiles (GEGL renders in tiles). */
static void test_tiling (void)
{
  int cols = 3, rows = 2;
  int W = 40, H = 30, CH = 2;
  double MW = 40, MH = 30;               /* mesh extent == image extent */
  PwVec2 *v = pin_mesh (cols, rows, MW, MH);
  float *src = malloc ((size_t) W * H * CH * sizeof (float));
  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x++)
      for (int c = 0; c < CH; c++)
        src[((size_t) y * W + x) * CH + c] = (float) (x * 3 + y * 11 + c * 7);
  float *ref = calloc ((size_t) W * H * CH, sizeof (float));
  float *dst = calloc ((size_t) 32 * 32 * CH, sizeof (float)); /* max tile */

  for (int y = 0; y < H; y++)
    CHECK (pw_warp_row (v, cols, rows, MW, MH, MW, MH, src, W, H, CH, 0, 0, W, H,
                        y, W, H, 0, 0, ref + (size_t) y * W * CH) == 0,
           "reference full render");

  /* Right half: x in [W/2, W), one row at a time. */
  int hw = W / 2;
  for (int y = 0; y < H; y++)
    {
      CHECK (pw_warp_row (v, cols, rows, MW, MH, MW, MH, src, W, H, CH, 0, 0, W, H,
                          y, hw, H, hw, 0, dst) == 0, "right-half row");
      for (int x = 0; x < hw; x++)
        for (int c = 0; c < CH; c++)
          CHECK (fabs (dst[x * CH + c] - ref[((size_t) y * W + hw + x) * CH + c]) < 1e-6,
                 "right half matches full render");
    }

  /* 32x32 tiles. */
  for (int ty = 0; ty < H; ty += 32)
    for (int tx = 0; tx < W; tx += 32)
      {
        int tw = (tx + 32 <= W) ? 32 : W - tx;
        int th = (ty + 32 <= H) ? 32 : H - ty;
        for (int y = 0; y < th; y++)
          {
            CHECK (pw_warp_row (v, cols, rows, MW, MH, MW, MH, src, W, H, CH, 0, 0, W, H,
                                y, tw, th, tx, ty, dst + (size_t) y * tw * CH) == 0,
                   "32x32 tile row");
            for (int x = 0; x < tw; x++)
              for (int c = 0; c < CH; c++)
                CHECK (fabs (dst[(size_t) y * tw * CH + x * CH + c] -
                             ref[((size_t) (ty + y) * W + tx + x) * CH + c]) < 1e-6,
                       "32x32 tile matches full render");
          }
      }

  /* Odd 17x13 tiles. */
  for (int ty = 0; ty < H; ty += 13)
    for (int tx = 0; tx < W; tx += 17)
      {
        int tw = (tx + 17 <= W) ? 17 : W - tx;
        int th = (ty + 13 <= H) ? 13 : H - ty;
        for (int y = 0; y < th; y++)
          {
            CHECK (pw_warp_row (v, cols, rows, MW, MH, MW, MH, src, W, H, CH, 0, 0, W, H,
                                y, tw, th, tx, ty, dst + (size_t) y * tw * CH) == 0,
                   "17x13 tile row");
            for (int x = 0; x < tw; x++)
              for (int c = 0; c < CH; c++)
                CHECK (fabs (dst[(size_t) y * tw * CH + x * CH + c] -
                             ref[((size_t) (ty + y) * W + tx + x) * CH + c]) < 1e-6,
                       "17x13 tile matches full render");
          }
      }

  free (v); free (src); free (ref); free (dst);
}

/* Bad arguments must return -1. */
static void test_bad_args (void)
{
  int cols = 1, rows = 1, W = 4, H = 4, CH = 1;
  PwVec2 v[4] = { {0,0},{4,0},{4,4},{0,4} };
  float *src = calloc ((size_t) H * W * CH, sizeof (float));
  float *dst = calloc ((size_t) W * CH, sizeof (float));
  CHECK (pw_warp_row (NULL, cols, rows, 4, 4, 4, 4, src, W, H, CH, 0, 0, W, H, 0, W, H, 0, 0, dst) == -1, "null verts");
  CHECK (pw_warp_row (v, 0, 1, 4, 4, 4, 4, src, W, H, CH, 0, 0, W, H, 0, W, H, 0, 0, dst) == -1, "zero cols");
  CHECK (pw_warp_row (v, cols, rows, 0, 4, 4, 4, src, W, H, CH, 0, 0, W, H, 0, W, H, 0, 0, dst) == -1, "zero mesh_w");
  CHECK (pw_warp_row (v, cols, rows, 4, 4, 0, 4, src, W, H, CH, 0, 0, W, H, 0, W, H, 0, 0, dst) == -1, "zero full_w");
  free (src); free (dst);
}

int main (void)
{
  test_identity ();
  test_translation ();
  test_tiling ();
  test_bad_args ();
  if (g_fail) { printf ("%d warp checks FAILED\n", g_fail); return 1; }
  puts ("all warp checks passed");
  return 0;
}