/* test_homography.c - unit tests for pw_homography_* (TDD: written first). */

#include "perspective_core.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#define EPS 1e-9
#define CLOSE(a, b) (fabs ((a) - (b)) < 1e-6)

static int g_fail = 0;

#define CHECK(cond, ...) do { if (!(cond)) { \
  printf ("FAIL %s:%d: ", __FILE__, __LINE__); printf (__VA_ARGS__); \
  printf ("\n  at %s\n", #cond); g_fail++; } } while (0)

/* Exact affine homography: identity + translation. */
static void test_identity_translate (void)
{
  double src[4][2] = {{0,0},{10,0},{10,10},{0,10}};
  double dst[4][2] = {{5,3},{15,3},{15,13},{5,13}};
  double H[9];
  double dx, dy;

  CHECK (pw_homography_from_corners (src, dst, H) == 0, "solve failed");
  CHECK (pw_homography_apply (H, 1.0, 2.0, &dx, &dy) == 0, "apply failed");
  CHECK (CLOSE (dx, 6.0) && CLOSE (dy, 5.0), "identity+translate: got (%g,%g)", dx, dy);
}

/* Pure projective transform: perspective scaling. */
static void test_projective (void)
{
  /* Square mapped to a trapezoid (classic perspective warp). */
  double src[4][2] = {{0,0},{1,0},{1,1},{0,1}};
  double dst[4][2] = {{0,0},{1,0},{0.5,1},{0,1}};
  double H[9];
  double dx, dy;

  CHECK (pw_homography_from_corners (src, dst, H) == 0, "solve failed");
  CHECK (pw_homography_apply (H, 0.5, 0.5, &dx, &dy) == 0, "apply failed");
  /* Bilinear center of the trapezoid under H: x' = u/(v+1), y' = 2v/(v+1). */
  CHECK (CLOSE (dx, 1.0 / 3.0) && CLOSE (dy, 2.0 / 3.0), "projective: got (%g,%g)", dx, dy);
}

/* Round-trip through the inverse. */
static void test_inverse_roundtrip (void)
{
  double src[4][2] = {{0,0},{1,0},{1,1},{0,1}};
  double dst[4][2] = {{0,0},{2,0.1},{1.8,1.2},{0.1,1}};
  double H[9], Hi[9];
  double dx, dy, bx, by;

  CHECK (pw_homography_from_corners (src, dst, H) == 0, "solve failed");
  CHECK (pw_homography_invert (H, Hi) == 0, "invert failed");
  CHECK (pw_homography_apply (H, 0.3, 0.7, &dx, &dy) == 0, "apply fwd");
  CHECK (pw_homography_apply (Hi, dx, dy, &bx, &by) == 0, "apply inv");
  CHECK (CLOSE (bx, 0.3) && CLOSE (by, 0.7), "roundtrip: got (%g,%g)", bx, by);
}

/* Degenerate (collinear correspondences) must fail cleanly, not NaN/hang. */
static void test_degenerate (void)
{
  double src[4][2] = {{0,0},{1,0},{2,0},{3,0}};   /* collinear */
  double dst[4][2] = {{0,0},{1,0},{2,0},{3,0}};
  double H[9];

  CHECK (pw_homography_from_corners (src, dst, H) == -1, "expected -1 for collinear");
}

/* Cross-ratio invariance: a projective transform preserves cross-ratio of
   four collinear points. */
static void test_cross_ratio (void)
{
  double src[4][2] = {{0,0},{1,0},{1,1},{0,1}};
  double dst[4][2] = {{0,0},{2,0},{1,2},{0,1}};
  double H[9];
  double p[4], q[4];
  double cr_src, cr_dst;
  int i;

  CHECK (pw_homography_from_corners (src, dst, H) == 0, "solve failed");

  /* Four collinear points along y=0.3 in source space. */
  for (i = 0; i < 4; i++)
    {
      double xs[4] = {0.2, 0.5, 0.9, 2.0};
      double px, py;
      p[i] = xs[i];
      CHECK (pw_homography_apply (H, xs[i], 0.3, &px, &py) == 0, "apply %d", i);
      q[i] = px; /* use x only; line not through origin in general - use 1D ratio */
    }

  cr_src = (p[0]-p[2]) * (p[1]-p[3]);
  cr_dst = (q[0]-q[2]) * (q[1]-q[3]);
  CHECK (CLOSE (cr_src / ((p[0]-p[3]) * (p[1]-p[2])),
                cr_dst / ((q[0]-q[3]) * (q[1]-q[2]))),
         "cross-ratio changed: %g vs %g",
         cr_src / ((p[0]-p[3]) * (p[1]-p[2])),
         cr_dst / ((q[0]-q[3]) * (q[1]-q[2])));
}

/* Source corners NOT at the origin: H must map them correctly. */
static void test_offset_corners (void)
{
  double src[4][2] = {{10,20},{30,20},{30,40},{10,40}};
  double dst[4][2] = {{20,5},{60,5},{70,50},{30,50}};
  double H[9];
  int i;

  CHECK (pw_homography_from_corners (src, dst, H) == 0, "solve failed");

  for (i = 0; i < 4; i++)
    {
      double dx, dy;
      CHECK (pw_homography_apply (H, src[i][0], src[i][1], &dx, &dy) == 0,
             "apply corner %d", i);
      CHECK (CLOSE (dx, dst[i][0]) && CLOSE (dy, dst[i][1]),
             "offset corner %d: got (%g,%g) want (%g,%g)",
             i, dx, dy, dst[i][0], dst[i][1]);
    }

  /* Midpoint (25,30): H is affine here, so the midpoint maps to the mean of
     the mapped corners' transform; verify the exact DLT solution. */
  double dx, dy;
  CHECK (pw_homography_apply (H, 25.0, 30.0, &dx, &dy) == 0, "apply mid");
  CHECK (CLOSE (dx, 55.0) && CLOSE (dy, 27.5),
         "offset midpoint: got (%g,%g) want (55,27.5)", dx, dy);
  /* Round-trip: inverse maps H(mid+1, mid.y) back to (26,30). */
  double Hi[9];
  CHECK (pw_homography_invert (H, Hi) == 0, "invert failed");
  double bx, by;
  CHECK (pw_homography_apply (Hi, dx + 1, dy, &bx, &by) == 0, "inv");
  CHECK (CLOSE (bx, 25.5) && CLOSE (by, 30.0),
         "inverse roundtrip at offset corners: got (%g,%g)", bx, by);
}

/* Direct pw_homography_solve test: translation from source corners that are
   NOT at the origin. Analytic solution: dst = H*src with
   dx = (1*sx + 0*sy + tx)/1, dy = (0*sx + 1*sy + ty)/1, h6=h7=0, h8=1. */
static void test_offset_solve (void)
{
  double src[4][2] = {{10,20},{30,20},{30,40},{10,40}};
  double tx = 3.0, ty = 7.0;
  double A0[8][8], b0[8], x[8];
  int i;

  for (i = 0; i < 4; i++)
    {
      double sx = src[i][0], sy = src[i][1];
      double dx = sx + tx, dy = sy + ty;
      A0[i][0] = sx;      A0[i][1] = sy;      A0[i][2] = 1.0;
      A0[i][3] = 0;       A0[i][4] = 0;       A0[i][5] = 0;
      A0[i][6] = -sx*dx;  A0[i][7] = -sy*dx;
      b0[i] = dx;
      A0[4+i][0] = 0;     A0[4+i][1] = 0;     A0[4+i][2] = 0;
      A0[4+i][3] = sx;    A0[4+i][4] = sy;    A0[4+i][5] = 1.0;
      A0[4+i][6] = -sx*dy; A0[4+i][7] = -sy*dy;
      b0[4+i] = dy;
    }

  CHECK (pw_homography_solve (A0, b0, x) == 0, "solve failed");
  CHECK (CLOSE (x[0], 1.0) && CLOSE (x[1], 0.0) && CLOSE (x[2], tx) &&
         CLOSE (x[3], 0.0) && CLOSE (x[4], 1.0) && CLOSE (x[5], ty),
         "offset solve: got (%g,%g,%g,%g,%g,%g,%g,%g)",
         x[0],x[1],x[2],x[3],x[4],x[5],x[6],x[7]);

  /* Map an interior point through the solved H (h8 = 1). */
  double H[9] = { x[0], x[1], x[2], x[3], x[4], x[5], x[6], x[7], 1.0 };
  double dx, dy;
  pw_homography_project (H, 25.0, 30.0, &dx, &dy);
  CHECK (CLOSE (dx, 28.0) && CLOSE (dy, 37.0),
         "offset solve projection: got (%g,%g)", dx, dy);
}

/* Genuinely projective (not affine) mapping from offset source corners:
   catches coefficient-overwrite bugs that an affine case hides because the
   true solution then has h6 = h7 ~ 0. */
static void test_projective_offset_corners (void)
{
  double src[4][2] = {{10,5},{110,5},{110,85},{10,85}};
  double dst[4][2] = {{20,10},{130,30},{110,110},{5,90}};
  double H[9];
  int i;

  CHECK (pw_homography_from_corners (src, dst, H) == 0, "solve failed");

  for (i = 0; i < 4; i++)
    {
      double dx, dy;
      CHECK (pw_homography_apply (H, src[i][0], src[i][1], &dx, &dy) == 0,
             "apply corner %d", i);
      CHECK (fabs (dx - dst[i][0]) < EPS && fabs (dy - dst[i][1]) < EPS,
             "projective offset corner %d: got (%g,%g) want (%g,%g)",
             i, dx, dy, dst[i][0], dst[i][1]);
    }

  /* Interior point must stay inside the mapped quadrilateral. */
  double dx, dy;
  CHECK (pw_homography_apply (H, 60.0, 45.0, &dx, &dy) == 0, "apply mid");
  CHECK (dx > 5.0 && dx < 130.0 && dy > 10.0 && dy < 110.0,
         "projective interior: (%g,%g)", dx, dy);
}

int main (void)
{
  test_identity_translate ();
  test_projective ();
  test_inverse_roundtrip ();
  test_degenerate ();
  test_cross_ratio ();
  test_offset_corners ();
  test_projective_offset_corners ();
  test_offset_solve ();
  printf (g_fail ? "%d homography checks FAILED\n" : "all homography checks passed\n", g_fail);
  return g_fail ? 1 : 0;
}