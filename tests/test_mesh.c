/* test_mesh.c - unit tests for the mesh energy solver (TDD: written first).
 *
 * Model under test (see perspective_core.h):
 *   E = sum_edges |(p_i - p_j) - (s_i - s_j)|^2,  s = seed positions
 * i.e. the discrete Laplace equation for d = p - s with hard Dirichlet
 * values d_v = target_v - s_v at pinned vertices. */

#include <math.h>
#include <stdio.h>

#include "perspective_core.h"

#define CLOSE(a, b) (fabs ((a) - (b)) < 1e-6)

static int g_fail = 0;

#define CHECK(cond, ...) do { if (!(cond)) { \
  printf ("FAIL %s:%d: ", __FILE__, __LINE__); printf (__VA_ARGS__); \
  printf ("\n  at %s\n", #cond); g_fail++; } } while (0)

/* Displacement Laplacian residual at vertex k: magnitude of the SIGNED sum
   over in-mesh neighbours of ((v_i - s_i) - (v_j - s_j)), per axis, added.
   The optimality condition of E = sum |(p_i - p_j) - (s_i - s_j)|^2 is the
   signed Laplace equation deg*d_k - sum_free d_u - sum_pinned d_u = 0. */
static double
residual_d (const PwVec2 *v, const PwVec2 *s, int k, int cols, int rows)
{
  int w = cols + 1;
  int i = k % w, j = k / w;
  double rx = 0.0, ry = 0.0;
#define RQ(o) do { \
    rx += (v[k].x - s[k].x) - (v[o].x - s[o].x); \
    ry += (v[k].y - s[k].y) - (v[o].y - s[o].y); } while (0)
  if (i > 0)    RQ (k - 1);
  if (i < cols) RQ (k + 1);
  if (j > 0)    RQ (k - w);
  if (j < rows) RQ (k + w);
#undef RQ
  return fabs (rx) + fabs (ry);
}

/* t-projection of vertex k's displacement on the pin displacement. */
static void
projection_t (const PwVec2 *v, const PwVec2 *s, double dx, double dy,
              double dd, int k, double *out)
{
  *out = ((v[k].x - s[k].x) * dx + (v[k].y - s[k].y) * dy) / dd;
}

static double
energy_d (const PwVec2 *v, const PwVec2 *s, int cols, int rows)
{
  int w = cols + 1;
  double e = 0.0;
  for (int j = 0; j <= rows; j++)
    for (int i = 0; i <= cols; i++)
      {
        int k = j * w + i;
        if (i < cols)
          { double dx = (v[k+1].x - v[k].x) - (s[k+1].x - s[k].x); e += dx * dx; }
        if (j < rows)
          { double dy = (v[k+w].y - v[k].y) - (s[k+w].y - s[k].y); e += dy * dy; }
      }
  return e;
}

/* Test 1: every pin equals its seed => the mesh does not move at all. */
static void test_fixed_points (void)
{
  PwMesh *m = pw_mesh_new (4, 3, 100.0, 50.0);
  CHECK (m != NULL, "mesh_new");
  for (int j = 0; j <= 3; j++)
    for (int i = 0; i <= 4; i++)
      pw_mesh_pin_at (m, i, j, 100.0 * i / 4.0, 50.0 * j / 3.0);
  pw_mesh_seed_homography (m);
  CHECK (pw_mesh_solve (m, 1.0) == 0, "solve");
  const PwVec2 *v = pw_mesh_verts (m, NULL);
  for (int k = 0; k < pw_mesh_n (m); k++)
    {
      double ex = 100.0 * (double)(k % 5) / 4.0, ey = 50.0 * (double)(k / 5) / 3.0;
      CHECK (fabs (v[k].x - ex) < 1e-9 && fabs (v[k].y - ey) < 1e-9,
             "vertex %d: (%g,%g) want (%g,%g)", k, v[k].x, v[k].y, ex, ey);
    }
  pw_mesh_free (m);
}

/* Test 2: Laplace residual. At every free vertex the seed-displacement
   Laplacian sum must vanish (the solver's own optimality condition). */
static void test_laplace_residual (void)
{
  const int cols = 4, rows = 3;              /* 5x4 vertices             */
  PwMesh *m = pw_mesh_new (cols, rows, 20.0, 12.0);
  pw_mesh_pin_at (m, 0, 0, 1.0, 2.0);        /* corners pulled off seed  */
  pw_mesh_pin_at (m, cols, 0, 18.0, -1.0);
  pw_mesh_pin_at (m, cols, rows, 21.0, 13.0);
  pw_mesh_pin_at (m, 0, rows, -2.0, 12.5);
  pw_mesh_pin_at (m, 2, 1, 14.0, 9.0);       /* interior vertex dragged  */
  pw_mesh_seed_homography (m);
  CHECK (pw_mesh_solve (m, 1.0) == 0, "solve");

  const PwVec2 *s = pw_mesh_seeds (m, NULL);
  const PwVec2 *v = pw_mesh_verts (m, NULL);
  CHECK (s != NULL && v != NULL, "seeds/verts");
  const unsigned char *pin = pw_mesh_pinned (m, NULL);
  for (int k = 0; k < pw_mesh_n (m); k++)
    if (!pin[k])
      {
        double r = residual_d (v, s, k, cols, rows);
        CHECK (r < 1e-9, "vertex %d: Laplace residual %g", k, r);
      }
  pw_mesh_free (m);
}

/* Test 3: displaced-projection check. 5x5 vertices, four corners fixed, the
   centre pin dragged by (60,40): every free vertex's displacement must lie
   on the pin ray with t in [0,1], neighbours of the pin larger than far
   ones; reference values from a direct solve of the same grid. */
static void test_displaced_projection (void)
{
  const int cols = 4, rows = 4;              /* 5x5 vertices             */
  PwMesh *m = pw_mesh_new (cols, rows, 80.0, 60.0);
  double sx = 80.0 / cols, sy = 60.0 / rows;
  for (int j = 0; j <= rows; j++)
    for (int i = 0; i <= cols; i++)
      if ((i == 0 || i == cols) && (j == 0 || j == rows))
        pw_mesh_pin_at (m, i, j, sx * (double)i, sy * (double)j); /* corners at seed */
  pw_mesh_pin_at (m, cols / 2, rows / 2,
                  sx * (double)(cols / 2) + 60.0, sy * (double)(rows / 2) + 40.0); /* centre + (60,40) */
  pw_mesh_seed_homography (m);
  CHECK (pw_mesh_solve (m, 1.0) == 0, "solve");

  const PwVec2 *s = pw_mesh_seeds (m, NULL);
  const PwVec2 *v = pw_mesh_verts (m, NULL);
  int kc = (rows / 2) * (cols + 1) + cols / 2;
  double dx = v[kc].x - s[kc].x, dy = v[kc].y - s[kc].y;
  double dd = dx * dx + dy * dy;             /* = 60^2 + 40^2            */
  CHECK (fabs (dx - 60.0) < 1e-9 && fabs (dy - 40.0) < 1e-9, "pin displacement");

  const unsigned char *pin = pw_mesh_pinned (m, NULL);
  for (int j = 0; j <= rows; j++)
    for (int i = 0; i <= cols; i++)
      {
        int k = j * (cols + 1) + i;
        if (pin[k] && k != kc) continue;
        double t;
        projection_t (v, s, dx, dy, dd, k, &t);
        CHECK (t > -1e-9 && t < 1.0 + 1e-9, "vertex (%d,%d): t=%g outside [0,1]", i, j, t);
      }

  double t_near, t_far, t_diag;
  projection_t (v, s, dx, dy, dd, 2 * (cols + 1) + 3, &t_near);
  projection_t (v, s, dx, dy, dd, 2 * (cols + 1) + 4, &t_far);
  projection_t (v, s, dx, dy, dd, 1 * (cols + 1) + 1, &t_diag);
  CHECK (fabs (t_near - 0.524) < 0.05, "t near pin: %g want ~0.524", t_near);
  CHECK (fabs (t_far - 0.333) < 0.05, "t far vertex: %g want ~0.333", t_far);
  CHECK (fabs (t_diag - 0.381) < 0.05, "t diagonal vertex: %g want ~0.381", t_diag);
  CHECK (t_near > t_far && t_near > t_diag, "ordering near > far/diag");

  double e_sol = energy_d (v, s, cols, rows), e_seed = 4.0 * dd;
  CHECK (e_sol <= e_seed + 1e-9, "energy decreased: %g <= %g", e_sol, e_seed);
  CHECK (fabs (e_seed - 20800.0) < 1e-6, "seed energy %g want 20800", e_seed);
  /* Ground truth from an independent dense Laplacian solve of the same
     graph: E_min = 4952.38 px^2 for this 5x5 grid / centre-pin config. */
  CHECK (fabs (e_sol - 4952.38) < 1.0, "solution energy %g want ~4952.38", e_sol);
  pw_mesh_free (m);
}

/* Rigid pin: a mesh pinned at all four corners with an exact affine map
   reproduces that map; interior vertices are checked against the discrete
   Laplace residual instead of exactness, because boundary-midpoint stencils
   lose one neighbour and no longer reproduce global affine maps exactly. */
static void test_affine_residual (void)
{
  PwMesh *m = pw_mesh_new (4, 3, 100.0, 50.0);
  pw_mesh_pin_at (m, 0, 0, 10.0, 20.0);
  pw_mesh_pin_at (m, 4, 0, 90.0, 20.0);
  pw_mesh_pin_at (m, 4, 3, 90.0, 60.0);
  pw_mesh_pin_at (m, 0, 3, 10.0, 60.0);
  pw_mesh_seed_homography (m);
  CHECK (pw_mesh_solve (m, 1.0) == 0, "solve");
  const PwVec2 *s = pw_mesh_seeds (m, NULL), *v = pw_mesh_verts (m, NULL);
  const unsigned char *pin = pw_mesh_pinned (m, NULL);
  for (int k = 0; k < pw_mesh_n (m); k++)
    if (!pin[k])
      CHECK (residual_d (v, s, k, 4, 3) < 1e-9, "vertex %d residual", k);
  /* Interior vertices (full stencil) still land exactly on the map. */
  for (int j = 1; j <= 2; j++)
    for (int i = 1; i <= 3; i++)
      {
        const PwVec2 *p = &v[j * 5 + i];
        CHECK (CLOSE (p->x, 10.0 + 20.0 * i) && CLOSE (p->y, 20.0 + (40.0 / 3.0) * j),
               "interior (%d,%d): (%g,%g)", i, j, p->x, p->y);
      }
  pw_mesh_free (m);
}

/* ---- Robustness contract (round 2, item 3) ---- */

/* No pins at all: singular system must be reported (-2) and pos restored to
   seed — never NaN or garbage. */
static void test_no_pins (void)
{
  PwMesh *m = pw_mesh_new (4, 3, 100.0, 50.0);
  CHECK (m != NULL, "mesh_new");
  pw_mesh_seed_homography (m);
  int rc = pw_mesh_solve (m, 1.0);
  CHECK (rc == -2, "no-pin solve returns -2, got %d", rc);
  const PwVec2 *s = pw_mesh_seeds (m, NULL), *v = pw_mesh_verts (m, NULL);
  for (int k = 0; k < pw_mesh_n (m); k++)
    CHECK (v[k].x == s[k].x && v[k].y == s[k].y,
           "vertex %d moved to (%g,%g) want seed (%g,%g)",
           k, v[k].x, v[k].y, s[k].x, s[k].y);
  pw_mesh_free (m);
}

/* Invalid arguments and non-positive stiffness are rejected with -1. */
static void test_reject_inputs (void)
{
  CHECK (pw_mesh_solve (NULL, 1.0) == -1, "NULL mesh rejected");
  PwMesh *m = pw_mesh_new (2, 2, 40.0, 20.0);
  pw_mesh_seed_homography (m);
  CHECK (pw_mesh_solve (m, 0.0) == -1, "stiffness 0 rejected");
  CHECK (pw_mesh_solve (m, -3.0) == -1, "negative stiffness rejected");
  CHECK (pw_mesh_solve (m, 0.0 / 0.0) == -1, "NaN stiffness rejected");
  pw_mesh_free (m);
}

/* Every vertex pinned: exact Dirichlet problem — pos equals the targets. */
static void test_all_pinned (void)
{
  const int cols = 3, rows = 2;
  PwMesh *m = pw_mesh_new (cols, rows, 60.0, 40.0);
  for (int j = 0; j <= rows; j++)
    for (int i = 0; i <= cols; i++)
      pw_mesh_pin_at (m, i, j, 7.5 * i + 1.0, -3.0 * j + 2.0);
  pw_mesh_seed_homography (m);
  CHECK (pw_mesh_solve (m, 1.0) == 0, "all-pinned solve");
  const PwVec2 *v = pw_mesh_verts (m, NULL);
  for (int k = 0; k < pw_mesh_n (m); k++)
    {
      double ex = 7.5 * (k % (cols + 1)) + 1.0;
      double ey = -3.0 * (k / (cols + 1)) + 2.0;
      CHECK (fabs (v[k].x - ex) < 1e-9 && fabs (v[k].y - ey) < 1e-9,
             "vertex %d: (%g,%g) want (%g,%g)", k, v[k].x, v[k].y, ex, ey);
    }
  pw_mesh_free (m);
}

/* A single pin: the mesh stretches smoothly toward it (harmonic extension,
   not a rigid translation). The pinned vertex lands exactly on the target and
   by the discrete maximum principle no free vertex overshoots it. */
static void test_single_pin (void)
{
  const int cols = 4, rows = 3;
  PwMesh *m = pw_mesh_new (cols, rows, 80.0, 60.0);
  double tx = 123.0, ty = -45.0;
  pw_mesh_pin_at (m, 0, 0, tx, ty);
  pw_mesh_seed_homography (m);
  CHECK (pw_mesh_solve (m, 1.0) == 0, "single-pin solve");

  const PwVec2 *s = pw_mesh_seeds (m, NULL), *v = pw_mesh_verts (m, NULL);
  CHECK (fabs (v[0].x - tx) < 1e-9 && fabs (v[0].y - ty) < 1e-9,
         "pin vertex at (%g,%g) want (%g,%g)", v[0].x, v[0].y, tx, ty);

  double pdx = v[0].x - s[0].x, pdy = v[0].y - s[0].y;
  double pmax = sqrt (pdx * pdx + pdy * pdy);
  double e_sol = energy_d (v, s, cols, rows);
  /* Feasible reference state: only the pinned vertex moved to its target. */
  double e_ref = 0.0;
  int w = cols + 1;
  /* edges incident to vertex 0 carry the full pin displacement */
  if (cols >= 1) e_ref += pdx * pdx + pdy * pdy;   /* edge (0,1)  */
  if (rows >= 1) e_ref += pdx * pdx + pdy * pdy;   /* edge (0,w)  */

  for (int k = 0; k < w * (rows + 1); k++)
    {
      CHECK (isfinite (v[k].x) && isfinite (v[k].y), "vertex %d non-finite", k);
      double dx = v[k].x - s[k].x, dy = v[k].y - s[k].y;
      double dm = sqrt (dx * dx + dy * dy);
      CHECK (dm <= pmax + 1e-9,
             "vertex %d displacement %g exceeds pin %g", k, dm, pmax);
    }
  CHECK (e_sol <= e_ref + 1e-9, "energy %g <= reference %g", e_sol, e_ref);
  pw_mesh_free (m);
}

/* 1x1 and 2x2 meshes solve cleanly in both directions. */
static void test_tiny_mesh (void)
{
  PwMesh *m = pw_mesh_new (1, 1, 30.0, 20.0);
  pw_mesh_seed_homography (m);
  CHECK (pw_mesh_solve (m, 1.0) == -2, "unpinned 1x1 is singular");
  const PwVec2 *s = pw_mesh_seeds (m, NULL), *v = pw_mesh_verts (m, NULL);
  CHECK (v[0].x == s[0].x && v[0].y == s[0].y, "1x1 pos restored to seed");
  pw_mesh_pin_at (m, 0, 0, 12.0, -5.0);
  CHECK (pw_mesh_solve (m, 1.0) == 0, "pinned 1x1 solve");
  v = pw_mesh_verts (m, NULL);
  CHECK (v[0].x == 12.0 && v[0].y == -5.0, "1x1 vertex at target");
  pw_mesh_free (m);

  m = pw_mesh_new (2, 2, 40.0, 30.0);
  pw_mesh_seed_homography (m);
  pw_mesh_pin_at (m, 0, 0, 5.0, 5.0);
  pw_mesh_pin_at (m, 2, 2, 50.0, 40.0);
  CHECK (pw_mesh_solve (m, 1.0) == 0, "2x2 solve");
  v = pw_mesh_verts (m, NULL);
  for (int k = 0; k < pw_mesh_n (m); k++)
    CHECK (isfinite (v[k].x) && isfinite (v[k].y), "2x2 vertex %d finite", k);
  pw_mesh_free (m);
}

/* Pin held exactly at its seed position: Dirichlet d = 0 there, so the
   vertex must stay put however far the other pins drag the mesh. */
static void test_pin_at_seed (void)
{
  const int cols = 4, rows = 3;
  PwMesh *m = pw_mesh_new (cols, rows, 100.0, 50.0);
  double sx = 100.0 / cols, sy = 50.0 / rows;
  pw_mesh_pin_at (m, 0, 0, -20.0, 10.0);
  pw_mesh_pin_at (m, cols, rows, 140.0, 80.0);
  pw_mesh_pin_at (m, 2, 1, sx * 2, sy * 1);   /* exactly at seed */
  pw_mesh_seed_homography (m);
  CHECK (pw_mesh_solve (m, 1.0) == 0, "pin-at-seed solve");
  const PwVec2 *v = pw_mesh_verts (m, NULL);
  int k = 1 * (cols + 1) + 2;
  CHECK (v[k].x == sx * 2 && v[k].y == sy * 1,
         "vertex %d moved to (%g,%g) want seed (%g,%g)",
         k, v[k].x, v[k].y, sx * 2, sy * 1);
  pw_mesh_free (m);
}

int main (void)
{
  test_fixed_points ();
  test_laplace_residual ();
  test_displaced_projection ();
  test_affine_residual ();
  test_no_pins ();
  test_reject_inputs ();
  test_all_pinned ();
  test_single_pin ();
  test_pin_at_seed ();
  test_tiny_mesh ();
  printf (g_fail ? "%d mesh checks FAILED\n" : "all mesh checks passed\n", g_fail);
  return g_fail ? 1 : 0;
}