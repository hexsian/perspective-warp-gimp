/* test_preview.c - pw_render_preview: ARGB32 preview rendered through the
   same backward mesh map as pw_warp_row. */

#include "perspective_core.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_fail = 0;
#define CHECK(cond, msg) do { if (!(cond)) { printf ("FAIL %s:%d: %s\n", __FILE__, __LINE__, msg); g_fail++; } } while (0)

static double
clamp01 (double v)
{
  return v < 0.0 ? 0.0 : (v > 1.0 ? 1.0 : v);
}

static PwVec2 *
pin_mesh (int cols, int rows, double w, double h)
{
  int n = (cols + 1) * (rows + 1);
  PwVec2 *v = malloc (n * sizeof (PwVec2));
  for (int j = 0; j <= rows; j++)
    for (int i = 0; i <= cols; i++)
      { v[j * (cols + 1) + i] = (PwVec2) { w * i / cols, h * j / rows }; }
  int ci = cols / 2, cj = rows / 2;
  v[cj * (cols + 1) + ci] = (PwVec2) { w * ci / cols + 7.0, h * cj / rows + 5.0 };
  return v;
}

/* Preview pixels must equal a row-wise pw_warp_row render of the same
   extent at the same resolution, within 1.5/255 per channel. */
static void check_matches_rows (const PwVec2 *v, int cols, int rows,
                                double MW, double MH,
                                const float *src, int W, int H, int CH,
                                int PW, int PH)
{
  uint32_t *dst = calloc ((size_t) PW * PH, sizeof (uint32_t));
  CHECK (pw_render_preview (v, cols, rows, MW, MH, src, W, H, CH,
                            PW, PH, dst, PW) == 0, "render ok");

  float *row = calloc ((size_t) PW * CH, sizeof (float));
  double maxd = 0.0;
  for (int y = 0; y < PH; y++)
    {
      CHECK (pw_warp_row (v, cols, rows, MW, MH, PW, PH, src, W, H, CH,
                          0, 0, W, H, y, PW, PH, 0, 0, row) == 0, "row ref");
      for (int x = 0; x < PW; x++)
        {
          uint32_t got = dst[(size_t) y * PW + x];
          double ga[4], ra[4];
          /* cairo ARGB32 little-endian: bytes B, G, R, A => uint32 0xAARRGGBB,
             with premultiplied alpha. */
          ga[0] = (got >> 24) & 0xff;   /* A */
          ga[1] = (got >> 16) & 0xff;   /* R (premultiplied) */
          ga[2] = (got >> 8) & 0xff;    /* G (premultiplied) */
          ga[3] = got & 0xff;           /* B (premultiplied) */
          double a = CH == 4 ? clamp01 (row[(size_t) x * CH + 3]) : 1.0;
          for (int c = 0; c < 3; c++)
            ra[c + 1] = lrint (clamp01 (row[(size_t) x * CH + c]) * a * 255.0);
          ra[0] = lrint (a * 255.0);
          for (int c = 0; c < 4; c++)
            if (fabs (ga[c] - ra[c]) > maxd)
              maxd = fabs (ga[c] - ra[c]);
        }
    }
  CHECK (maxd <= 1.5, "preview matches row render within 1.5/255");
  free (row);
  free (dst);
}

/* Exact pixel values: a solid-colour source through an identity mesh must
   land as cairo ARGB32 (little-endian 0xAARRGGBB) with premultiplied alpha. */
static void check_argb_premultiplied (void)
{
  int cols = 2, rows = 2;
  double MW = 8, MH = 6;
  PwVec2 *v = malloc ((size_t) (cols + 1) * (rows + 1) * sizeof (PwVec2));
  for (int j = 0; j <= rows; j++)
    for (int i = 0; i <= cols; i++)
      v[j * (cols + 1) + i] = (PwVec2) { MW * i / cols, MH * j / rows };

  int W = 8, H = 6, CH = 4;
  float *src = malloc ((size_t) W * H * CH * sizeof (float));
  uint32_t *dst = malloc ((size_t) W * H * sizeof (uint32_t));

  struct { float rgba[4]; uint32_t want; } cases[] = {
    { { 1.0f, 0.0f, 0.0f, 1.0f }, 0xFFFF0000u },  /* opaque red   */
    { { 1.0f, 0.0f, 0.0f, 0.5f }, 0x80800000u },  /* half red     */
    { { 0.0f, 1.0f, 0.0f, 1.0f }, 0xFF00FF00u },  /* opaque green */
  };
  for (size_t k = 0; k < sizeof cases / sizeof *cases; k++)
    {
      for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++)
          {
            float *p = &src[((size_t) y * W + x) * CH];
            p[0] = cases[k].rgba[0]; p[1] = cases[k].rgba[1];
            p[2] = cases[k].rgba[2]; p[3] = cases[k].rgba[3];
          }
      CHECK (pw_render_preview (v, cols, rows, MW, MH, src, W, H, CH,
                                W, H, dst, W) == 0, "render ok");
      for (int i = 0; i < W * H; i++)
        if (dst[i] != cases[k].want)
          { printf ("FAIL %s:%d: pixel %d is %08X want %08X\n",
                    __FILE__, __LINE__, i, dst[i], cases[k].want); g_fail++; }
    }
  free (src);
  free (dst);
  free (v);
}

static void test_preview (void)
{
  int cols = 3, rows = 2;
  double MW = 40, MH = 30;
  PwVec2 *v = pin_mesh (cols, rows, MW, MH);
  int W = 48, H = 36, CH = 4;
  float *src = malloc ((size_t) W * H * CH * sizeof (float));
  for (int y = 0; y < H; y++)
    for (int x = 0; x < W; x++)
      {
        float *p = &src[((size_t) y * W + x) * CH];
        p[0] = (float) x / (W - 1);
        p[1] = (float) y / (H - 1);
        p[2] = ((x / 4 + y / 4) & 1) ? 0.9f : 0.2f;
        p[3] = ((x * 3 + y * 5) & 7) < 4 ? 1.0f : 0.6f;
      }

  /* Same resolution as the source: pixel-for-pixel comparison. */
  check_matches_rows (v, cols, rows, MW, MH, src, W, H, CH, W, H);
  /* Odd rescaled preview: exercises the extent-space mapping. */
  check_matches_rows (v, cols, rows, MW, MH, src, W, H, CH, 33, 25);

  /* Invalid arguments are rejected without touching the buffer. */
  uint32_t guard = 0xA5A5A5A5;
  CHECK (pw_render_preview (v, cols, rows, MW, MH, src, W, H, CH,
                            0, 10, &guard, 10) == -1, "zero width");
  CHECK (guard == 0xA5A5A5A5, "buffer untouched on error");
  CHECK (pw_render_preview (v, cols, rows, MW, MH, src, W, H, CH,
                            8, 8, NULL, 8) == -1, "null dst");

  free (src);
  free (v);
}

int main (void)
{
  check_argb_premultiplied ();
  test_preview ();
  if (g_fail) return 1;
  puts ("all preview checks passed");
  return 0;
}