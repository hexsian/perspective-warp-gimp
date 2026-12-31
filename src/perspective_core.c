/* perspective_core.c - piecewise homography + mesh energy minimization.
 * TDD stubs: each function is filled in as its test goes green. */

#include "perspective_core.h"


#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <limits.h>
#ifdef _WIN32
# define WIN32_LEAN_AND_MEAN
# include <windows.h>
#else
# include <pthread.h>
# include <stdatomic.h>
# include <unistd.h>
#endif

PW_EXPORT int pw_core_abi (void) { return 9; }

/* Solve A x = b (8x8, Gaussian elimination with partial pivoting). */
int
pw_homography_solve (const double A0[8][8], const double b0[8], double x[8])
{
  double A[8][9];
  int c, r, i;

  for (r = 0; r < 8; r++)
    for (c = 0; c < 9; c++)
      A[r][c] = (c < 8) ? A0[r][c] : 0.0;
  for (r = 0; r < 8; r++)
    A[r][8] = b0[r];

  for (c = 0; c < 8; c++)
    {
      int piv = c;
      for (r = c + 1; r < 8; r++)
        if (fabs (A[r][c]) > fabs (A[piv][c]))
          piv = r;
      if (fabs (A[piv][c]) < 1e-12)
        return -1;
      if (piv != c)
        for (i = 0; i < 9; i++)
          { double t = A[c][i]; A[c][i] = A[piv][i]; A[piv][i] = t; }

      double p = A[c][c];
      for (i = 0; i < 9; i++)
        A[c][i] /= p;
      for (r = 0; r < 8; r++)
        {
          if (r == c)
            continue;
          double f = A[r][c];
          if (f == 0.0)
            continue;
          for (i = 0; i < 9; i++)
            A[r][i] -= f * A[c][i];
        }
    }

  for (i = 0; i < 8; i++)
    x[i] = A[i][8];
  return 0;
}

/* Apply H without the degenerate check (seeding path). */
void
pw_homography_project (const double H[9], double sx, double sy,
                       double *dx, double *dy)
{
  double w = H[6] * sx + H[7] * sy + H[8];
  if (fabs (w) < 1e-12)
    w = 1e-12;
  *dx = (H[0] * sx + H[1] * sy + H[2]) / w;
  *dy = (H[3] * sx + H[4] * sy + H[5]) / w;
}

/* ------------------------------- Homography ------------------------------ */

/* Solve the 8x8 DLT system for h0..h7 with h8 = 1, via pw_homography_solve.
   Near-zero pivot means degenerate correspondences (returns -1). */
int
pw_homography_from_corners (const double src[4][2], const double dst[4][2],
                            double H[9])
{
  double A0[8][8], b[8], x[8];
  int i;

  for (i = 0; i < 4; i++)
    {
      double sx = src[i][0], sy = src[i][1];
      double dx = dst[i][0], dy = dst[i][1];

      A0[i][0] = sx;     A0[i][1] = sy;   A0[i][2] = 1.0;
      A0[i][3] = 0;      A0[i][4] = 0;    A0[i][5] = 0;
      A0[i][6] = -sx*dx; A0[i][7] = -sy*dx;
      b[i] = dx;

      A0[4 + i][0] = 0;  A0[4 + i][1] = 0;  A0[4 + i][2] = 0;
      A0[4 + i][3] = sx; A0[4 + i][4] = sy; A0[4 + i][5] = 1.0;
      A0[4 + i][6] = -sx*dy; A0[4 + i][7] = -sy*dy;
      b[4 + i] = dy;
    }

  if (pw_homography_solve (A0, b, x) != 0)
    return -1;

  for (i = 0; i < 8; i++)
    H[i] = x[i];
  H[8] = 1.0;
  return 0;
}

int
pw_homography_apply (const double H[9], double sx, double sy,
                     double *dx, double *dy)
{
  double w = H[6] * sx + H[7] * sy + H[8];
  if (fabs (w) < 1e-12)
    return -1;
  *dx = (H[0] * sx + H[1] * sy + H[2]) / w;
  *dy = (H[3] * sx + H[4] * sy + H[5]) / w;
  return 0;
}

int
pw_homography_invert (const double H[9], double Hi[9])
{
  double det = H[0] * (H[4] * H[8] - H[5] * H[7])
             - H[1] * (H[3] * H[8] - H[5] * H[6])
             + H[2] * (H[3] * H[7] - H[4] * H[6]);
  if (fabs (det) < 1e-12)
    return -1;

  Hi[0] = (H[4] * H[8] - H[5] * H[7]) / det;
  Hi[1] = (H[2] * H[7] - H[1] * H[8]) / det;
  Hi[2] = (H[1] * H[5] - H[2] * H[4]) / det;
  Hi[3] = (H[5] * H[6] - H[3] * H[8]) / det;
  Hi[4] = (H[0] * H[8] - H[2] * H[6]) / det;
  Hi[5] = (H[2] * H[3] - H[0] * H[5]) / det;
  Hi[6] = (H[3] * H[7] - H[4] * H[6]) / det;
  Hi[7] = (H[1] * H[6] - H[0] * H[7]) / det;
  Hi[8] = (H[0] * H[4] - H[1] * H[3]) / det;
  return 0;
}

/* ---------------------------------- Mesh --------------------------------- */

struct PwMesh
{
  int cols, rows, n;
  double w, h;
  PwVec2 *pos;
  PwVec2 *seed;           /* rest positions for the Laplace solve */
  double *tx, *ty;        /* per-vertex pin targets */
  unsigned char *pinned;
};

PwMesh *
pw_mesh_new (int cols, int rows, double w, double h)
{
  PwMesh *m;

  if (cols < 1 || rows < 1 || !(w > 0.0) || !(h > 0.0))
    return NULL;

  m = calloc (1, sizeof (*m));
  if (!m)
    return NULL;

  m->cols = cols;
  m->rows = rows;
  m->n = (cols + 1) * (rows + 1);
  m->w = w;
  m->h = h;
  m->pos = calloc (m->n, sizeof (PwVec2));
  m->seed = calloc (m->n, sizeof (PwVec2));
  m->tx = calloc (m->n, sizeof (double));
  m->ty = calloc (m->n, sizeof (double));
  m->pinned = calloc (m->n, 1);
  if (!m->pos || !m->seed || !m->tx || !m->ty || !m->pinned)
    { pw_mesh_free (m); return NULL; }

  for (int j = 0; j <= rows; j++)
    for (int i = 0; i <= cols; i++)
      {
        PwVec2 *p = &m->pos[j * (cols + 1) + i];
        p->x = w * i / cols;
        p->y = h * j / rows;
        m->seed[j * (cols + 1) + i] = *p;
      }
  return m;
}

int
pw_mesh_pin_at (PwMesh *m, int i, int j, double tx, double ty)
{
  if (!m || i < 0 || j < 0 || i > m->cols || j > m->rows)
    return -1;

  int v = j * (m->cols + 1) + i;
  m->pinned[v] = 1;
  m->tx[v] = tx;
  m->ty[v] = ty;
  return 0;
}

int
pw_mesh_seed_homography (PwMesh *m)
{
  if (!m)
    return -1;

  double src[4][2], dst[4][2], H[9];
  const int ci[4] = { 0, m->cols, m->cols, 0 };
  const int cj[4] = { 0, 0, m->rows, m->rows };
  int all = 1;

  for (int k = 0; k < 4; k++)
    {
      int v = cj[k] * (m->cols + 1) + ci[k];
      if (!m->pinned[v])
        { all = 0; break; }
      src[k][0] = m->pos[v].x; src[k][1] = m->pos[v].y;
      dst[k][0] = m->tx[v];    dst[k][1] = m->ty[v];
    }

  if (all && pw_homography_from_corners (src, dst, H) == 0)
    for (int i = 0; i < m->n; i++)
      pw_homography_project (H, m->pos[i].x, m->pos[i].y,
                             &m->seed[i].x, &m->seed[i].y);

  /* Pin targets are applied by the solver as Dirichlet displacements
     d = target - seed; pos keeps the regular grid until then. */
  return 0;
}

/* Banded Cholesky  A = R^T R  for the free-DOF graph Laplacian with
   Dirichlet pins. Element (r,c), r <= c, is stored at R[(r-c)*n + c];
   nonzero only when r-c <= K. Pinned DOFs are identity rows (their rhs
   entry is the pinned displacement); couplings into a pinned column are
   removed here and their targets are added to the rhs by pw_mesh_solve. */
static int
band_factor (const PwMesh *m, double *R)
{
  const int n = m->n, w = m->cols + 1, K = w;

  /* Pass 1: assemble the banded Laplacian plus Dirichlet identity rows. */
  for (int j = 0; j < n; j++)
    {
      int jj = j / w, ji = j % w;
      int imax = j + K < n - 1 ? j + K : n - 1;

      if (m->pinned[j])
        {
          R[j] = 1.0;               /* Dirichlet row: target goes to rhs */
          continue;
        }

      /* Degree plus banded Laplacian couplings to right/lower neighbours.
         Element (r,c) with c-r = d is stored at d*n + r. The diagonal is the
         in-mesh degree; missing boundary neighbours are simply absent
         (Neumann), and pinned directions are fixed exactly by the Dirichlet
         elimination below. */
      double a = (ji > 0) + (ji < m->cols) + (jj > 0) + (jj < m->rows);
      for (int i = j; i <= imax; i++)
        {
          int d = i - j;
          if (d == 0)
            R[j] = a;               /* diagonal: in-mesh degree */
          else if (d == 1 && ji != m->cols)
            R[n + (i - d)] += -1.0;          /* horizontal neighbour (j, j+1) */
          else if (d == w && jj != m->rows)
            R[w * n + (i - d)] += -1.0;      /* vertical neighbour (j, j+w) */
          else
            continue;
        }
    }

  /* Dirichlet elimination: pinned rows become identity and every in-band
     coupling into a pinned column is removed; its contribution is added to
     the right-hand side by pw_mesh_solve. */
  for (int j = 0; j < n; j++)
    if (m->pinned[j])
      {
        int jj = j / w, ji = j % w;
        R[j] = 1.0;
        if (ji != m->cols) R[n + j] = 0.0;          /* element (j, j+1) */
        if (jj != m->rows) R[w * n + j] = 0.0;      /* element (j, j+w) */
        if (ji > 0)         R[n + (j - 1)] = 0.0;   /* element (j-1, j) */
        if (jj > 0)         R[w * n + (j - w)] = 0.0; /* element (j-w, j) */
      }

  /* Pass 2: Cholesky of the symmetric banded SPD matrix. */
  for (int j = 0; j < n; j++)
    {
      int imax = j + K < n - 1 ? j + K : n - 1;
      for (int i = j; i <= imax; i++)
        {
          double a = R[(i - j) * n + j];
          int klo = i > K ? i - K : 0;
          if (j > K && j - K > klo)
            klo = j - K;
          for (int k = klo; k < j; k++)
            a -= R[(i - k) * n + k] * R[(j - k) * n + k];

          if (i == j)
            {
              if (a <= 0.0)
                return -1;
              R[j] = sqrt (a);
            }
          else
            R[(i - j) * n + j] = a / R[j];
        }
    }
  return 0;
}

/* Back-substitution solve of R^T R x = b for the interleaved coordinate array
   (stride 2); `off` selects x or y, rhs points at the per-vertex targets. */
static void
band_solve (const double *R, int n, int K, const double *rhs, double *x,
            double *tmp, int off)
{
  for (int j = 0; j < n; j++)
    {
      double s = rhs[j];
      int klo = j > K ? j - K : 0;
      for (int k = klo; k < j; k++)
        s -= R[(j - k) * n + k] * tmp[k];
      tmp[j] = s / R[j];
    }

  /* Back substitution. */

  for (int j = n - 1; j >= 0; j--)
    {
      double s = tmp[j];
      int imax = j + K < n - 1 ? j + K : n - 1;
      for (int i = j + 1; i <= imax; i++)
        s -= R[(i - j) * n + j] * x[2 * i + off];
      x[2 * j + off] = s / R[j];
    }
}

int
pw_mesh_solve (PwMesh *m, double stiffness)
{
  if (!m || !(stiffness > 0.0))
    return -1;

  const int n = m->n, K = m->cols + 1;
  double *R = calloc ((K + 1) * n, sizeof (double));
  double *tmp = calloc (n, sizeof (double));
  double *d = calloc (2 * n, sizeof (double));
  if (!R || !tmp || !d)
    { free (R); free (tmp); free (d); return -1; }

  /* Restore pos = seed and report the documented -2 for a system we refuse
     to solve: no pins at all (singular constant nullspace), or a failed
     factorization (e.g. a free vertex group disconnected from any pin). */
  #define SOLVE_FAIL(code)                              \
    do {                                                \
      for (int j = 0; j < n; j++) m->pos[j] = m->seed[j]; \
      free (R); free (tmp); free (d);                   \
      return (code);                                    \
    } while (0)

  int any_pin = 0;
  for (int j = 0; j < n; j++)
    if (m->pinned[j]) { any_pin = 1; break; }
  if (!any_pin)
    SOLVE_FAIL (-2);

  if (band_factor (m, R) != 0)
    SOLVE_FAIL (-2);

  /* Solve the Laplace equation for the displacement d = pos - seed per
     axis; pinned vertices get the Dirichlet value target - seed, free
     vertices the sum of their pinned neighbours' values. The result is
     added back onto the seed so pos = seed + d. */
  for (int axis = 0; axis < 2; axis++)
    {
      double *rhs = calloc (n, sizeof (double));
      if (!rhs)
        { free (rhs); free (R); free (tmp); free (d); return -1; }
      int w = m->cols + 1;
      for (int j = 0; j < n; j++)
        {
          int jj = j / w, ji = j % w;
          double t = axis ? m->ty[j] : m->tx[j];
          if (m->pinned[j])
            { rhs[j] = t - (axis ? m->seed[j].y : m->seed[j].x); continue; }
          /* Free row: band_factor's Dirichlet elimination dropped the -1
             couplings into pinned columns; put their targets back in. */
          double r = 0.0;
#define DT(o) ((axis ? m->ty[o] : m->tx[o]) - (axis ? m->seed[o].y : m->seed[o].x))
          if (ji > 0 && m->pinned[j - 1]) r += DT (j - 1);
          if (ji < m->cols && m->pinned[j + 1]) r += DT (j + 1);
          if (jj > 0 && m->pinned[j - w]) r += DT (j - w);
          if (jj < m->rows && m->pinned[j + w]) r += DT (j + w);
#undef DT
          rhs[j] = r;
        }
      band_solve (R, n, K, rhs, d, tmp, axis);
      free (rhs);
    }
  /* Safety net: a factorization that "succeeded" on a numerically singular
     system can yield non-finite displacements; fall back to seed + -2. */
  for (int j = 0; j < 2 * n; j++)
    if (!isfinite (d[j]))
      SOLVE_FAIL (-2);
  #undef SOLVE_FAIL

  for (int j = 0; j < n; j++)
    {
      m->pos[j].x = m->seed[j].x + d[2 * j];
      m->pos[j].y = m->seed[j].y + d[2 * j + 1];
    }

  free (d);
  free (R); free (tmp);
  return 0;
}

const PwVec2 *
pw_mesh_verts (const PwMesh *m, int *n_out)
{
  if (n_out)
    *n_out = m ? m->n : 0;
  return m ? m->pos : NULL;
}

const PwVec2 *
pw_mesh_seeds (const PwMesh *m, int *n_out)
{
  if (n_out)
    *n_out = m ? m->n : 0;
  return m ? m->seed : NULL;
}

const unsigned char *
pw_mesh_pinned (const PwMesh *m, int *n_out)
{
  if (n_out)
    *n_out = m ? m->n : 0;
  return m ? m->pinned : NULL;
}

int pw_mesh_cols (const PwMesh *m) { return m ? m->cols : 0; }
int pw_mesh_rows (const PwMesh *m) { return m ? m->rows : 0; }
int pw_mesh_n (const PwMesh *m) { return m ? m->n : 0; }

void
pw_mesh_free (PwMesh *m)
{
  if (!m)
    return;
  free (m->pos);
  free (m->seed);
  free (m->tx);
  free (m->ty);
  free (m->pinned);
  free (m);
}

/* Forward: static bilinear inverter defined below. */
static int mesh_invert_bil (const PwVec2 *verts, int cols, int rows,
                           double mesh_w, double mesh_h,
                           double px, double py, double *su, double *sv);

/* Continuous source coordinates (fx, fy) sampled for destination point
   (px, py): inverts the mesh bilinearly, then maps grid coords to pixel
   centres (pixel i spans [i*src_w/cols, (i+1)*src_w/cols), centre at -0.5). */
int
pw_mesh_src_at (const PwVec2 *verts, int cols, int rows,
                double mesh_w, double mesh_h, int src_w, int src_h,
                double px, double py, float *fx, float *fy)
{
  if (!verts || cols < 1 || rows < 1 || mesh_w <= 0.0 || mesh_h <= 0.0 ||
      src_w < 1 || src_h < 1)
    return -1;
  double su, sv;
  if (mesh_invert_bil (verts, cols, rows, mesh_w, mesh_h,
                       px, py, &su, &sv) != 0)
    return -1;
  *fx = (float) (su * src_w / cols - 0.5);
  *fy = (float) (sv * src_h / rows - 0.5);
  return 0;
}

/* Smallest source rectangle covering every bilinear tap of every target
   pixel whose centre lies in the destination ROI. Samples each ROI pixel
   centre (with an adaptive stride for huge ROIs), inverts it through the
   mesh, and unions the taps of the bilinear samples. Pixels outside the
   grid extrapolate to the border cell and clamp, so their taps stay inside
   the image; the union of all sampled taps covers them.
   Returns 0 on success, -1 on bad arguments. */
int
pw_required_source (const PwVec2 *verts, int cols, int rows,
                    double mesh_w, double mesh_h, int src_w, int src_h,
                    int roi_x, int roi_y, int roi_w, int roi_h,
                    int *x0, int *y0, int *x1, int *y1)
{
  if (!verts || cols < 1 || rows < 1 || mesh_w <= 0.0 || mesh_h <= 0.0 ||
      src_w < 1 || src_h < 1 || roi_w < 1 || roi_h < 1)
    return -1;

  int ux0 = INT_MAX, uy0 = INT_MAX, ux1 = INT_MIN, uy1 = INT_MIN;

  /* Adaptive stride: dense (stride 1) up to ~1M pixels, then coarser. */
  size_t area = (size_t) roi_w * (size_t) roi_h;
  int stride = 1;
  if (area > ((size_t) 1 << 20))
    {
      double s = sqrt ((double) area / (double) (1 << 20));
      stride = (int) ceil (s);
      if (stride < 1)
        stride = 1;
    }
  int pad = stride + 2; /* bilinear/border margin + gap between samples */

  for (int py = roi_y; py < roi_y + roi_h; py += stride)
    for (int px = roi_x; px < roi_x + roi_w; px += stride)
      {
        double su, sv;
        if (mesh_invert_bil (verts, cols, rows, mesh_w, mesh_h,
                             px + 0.5, py + 0.5, &su, &sv) != 0)
          continue;
        double fx = su * src_w / cols - 0.5;
        double fy = sv * src_h / rows - 0.5;
        /* Clamp to the same range as sample_bil. */
        if (fx < 0.0) fx = 0.0; else if (fx > src_w - 1) fx = src_w - 1;
        if (fy < 0.0) fy = 0.0; else if (fy > src_h - 1) fy = src_h - 1;
        int tx0 = (int) floor (fx) - pad, ty0 = (int) floor (fy) - pad;
        int tx1 = (int) ceil (fx) + pad, ty1 = (int) ceil (fy) + pad;
        if (tx0 < 0) tx0 = 0;
        if (ty0 < 0) ty0 = 0;
        if (tx1 > src_w) tx1 = src_w;
        if (ty1 > src_h) ty1 = src_h;
        if (tx0 < ux0) ux0 = tx0;
        if (ty0 < uy0) uy0 = ty0;
        if (tx1 > ux1) ux1 = tx1;
        if (ty1 > uy1) uy1 = ty1;
      }

  if (ux1 <= ux0 || uy1 <= uy0)
    {
      *x0 = 0; *y0 = 0; *x1 = src_w; *y1 = src_h;
      return 0;
    }
  *x0 = ux0; *y0 = uy0; *x1 = ux1; *y1 = uy1;
  return 0;
}

/* --------------------------------- Warp ---------------------------------- */

/* Bilinear evaluation of the mesh map on unit-grid coordinates (su, sv) in
   [0,cols] x [0,rows]: destination position for source point (su, sv).
   Writes both partial derivatives into dux/dvy/dvx/dvy. */
static void
mesh_eval_bil (const PwVec2 *verts, int cols, int rows,
                double su, double sv, double *dx, double *dy)
{
  /* No clamping of (su, sv): Newton extrapolates past the border cells
     using the last cell's linear map, which keeps the Jacobian non-singular
     for out-of-range destination points. */
  int i = (int) su, j = (int) sv;
  if (i < 0) { i = 0; } else if (i > cols) { i = cols; }
  if (j < 0) { j = 0; } else if (j > rows) { j = rows; }
  if (i >= cols) { i = cols - 1; }
  if (j >= rows) { j = rows - 1; }
  double fu = su - i, fv = sv - j;
  const PwVec2 *v00 = &verts[j * (cols + 1) + i];
  const PwVec2 *v01 = v00 + 1;
  const PwVec2 *v10 = &verts[(j + 1) * (cols + 1) + i];
  const PwVec2 *v11 = v10 + 1;
  /* Position. */
  double a = v00->x + fu * (v01->x - v00->x);
  double b = v10->x + fu * (v11->x - v10->x);
  double c = v00->y + fu * (v01->y - v00->y);
  double d = v10->y + fu * (v11->y - v10->y);
  *dx = a + fv * (b - a);
  *dy = c + fv * (d - c);
}

/* Invert the bilinear cell map: source coordinates (su, sv) for a
   destination point (px, py).

   Two Newton runs are compared: one confined to [0,cols] x [0,rows]
   (finds the true preimage when the cell map is well behaved) and one
   confined to the regular-grid cell containing (px, py). The local run
   keeps neighbouring pixels sampling neighbouring source points even on
   a jittered or folded mesh, so it wins whenever it converges tightly. */
static void
mesh_newton_run (const PwVec2 *verts, int cols, int rows,
                 double mesh_w, double mesh_h, double px, double py,
                 double u_lo, double v_lo, double u_hi, double v_hi,
                 double *su, double *sv, double *res)
{
  double u = mesh_w > 0 ? px * cols / mesh_w : 0;
  double v = mesh_h > 0 ? py * rows / mesh_h : 0;
  if (u < u_lo) u = u_lo; else if (u > u_hi) u = u_hi;
  if (v < v_lo) v = v_lo; else if (v > v_hi) v = v_hi;
  double r = 1e30;
  for (int it = 0; it < 12; it++)
    {
      double dx, dy;
      mesh_eval_bil (verts, cols, rows, u, v, &dx, &dy);
      double ex = dx - px, ey = dy - py;
      r = ex * ex + ey * ey;
      if (r < 1e-10)
        break;
      /* Jacobian by finite differences on the unit grid. */
      double d1x, d1y, d2x, d2y;
      double du = 1e-4, dv = 1e-4;
      mesh_eval_bil (verts, cols, rows, u + du, v, &d1x, &d1y);
      mesh_eval_bil (verts, cols, rows, u, v + dv, &d2x, &d2y);
      double j11 = (d1x - dx) / du, j12 = (d2x - dx) / dv;
      double j21 = (d1y - dy) / du, j22 = (d2y - dy) / dv;
      double det = j11 * j22 - j12 * j21;
      if (det == 0.0)
        { r = 1e30; break; }
      u -= (j22 * ex - j12 * ey) / det;
      v -= (-j21 * ex + j11 * ey) / det;
      if (u < u_lo) u = u_lo; else if (u > u_hi) u = u_hi;
      if (v < v_lo) v = v_lo; else if (v > v_hi) v = v_hi;
    }
  *su = u; *sv = v; *res = r;
}

/* Invert the mesh map: source coordinates (su, sv) for destination point
   (px, py). Returns 0 on success, -1 if degenerate. */
static int
mesh_invert_bil (const PwVec2 *verts, int cols, int rows,
                 double mesh_w, double mesh_h,
                 double px, double py, double *su, double *sv)
{
  double u0 = mesh_w > 0 ? px * cols / mesh_w : 0;
  double v0 = mesh_h > 0 ? py * rows / mesh_h : 0;
  if (u0 < 0) u0 = 0; else if (u0 > cols) u0 = cols;
  if (v0 < 0) v0 = 0; else if (v0 > rows) v0 = rows;

  double g_u, g_v, g_r, l_u, l_v, l_r;
  mesh_newton_run (verts, cols, rows, mesh_w, mesh_h, px, py,
                   0.0, 0.0, (double) cols, (double) rows, &g_u, &g_v, &g_r);
  double ci = u0 >= cols ? cols - 1 : (int) u0;
  double cj = v0 >= rows ? rows - 1 : (int) v0;
  mesh_newton_run (verts, cols, rows, mesh_w, mesh_h, px, py,
                   ci, cj, ci + 1.0, cj + 1.0, &l_u, &l_v, &l_r);

  if (l_r < 1e-10) { *su = l_u; *sv = l_v; return 0; }
  /* Accept the unconstrained solution only when it stays near the initial
     cell: on a folded mesh Newton can converge to a distant preimage, and
     such far-away taps would force the source region to span the image.
     A near-but-not-quite-converged global solution with a smaller residual
     still wins (e.g. the true preimage lies in a neighbouring cell). */
  double gx = g_u < ci ? ci - g_u : (g_u > ci + 1.0 ? g_u - (ci + 1.0) : 0.0);
  double gy = g_v < cj ? cj - g_v : (g_v > cj + 1.0 ? g_v - (cj + 1.0) : 0.0);
  int near_g = gx * gx + gy * gy <= 2.25;
  if (near_g && (g_r < 1e-10 || g_r < l_r))
    { *su = g_u; *sv = g_v; return 0; }
  *su = l_u; *sv = l_v;
  return 0;
}
/* Bilinear sample of a `channels`-channel float image at continuous
   coordinates (fx, fy), edge-clamped against the FULL image dimensions.
   The buffer may be a sub-image: its row stride is `stride` floats and its
   top-left pixel sits at full-image coordinates (bx, by).
   Writes `channels` values to dst. */
static void
sample_bil_off (const float *src, int buf_h,
                int bx, int by, int stride, int channels,
                float fx, float fy, float *dst)
{
  /* Clamp in buffer-local coordinates: the packed source covers
     [bx, bx+stride) x [by, by+buf_h); bilinear taps must stay inside
     those bounds (the packed row may be narrower than src_w). */
  int bw = stride;                 /* pixels per packed row        */
  int bh = buf_h;                  /* rows in the packed buffer    */
  float lx = fx - (float) bx, ly = fy - (float) by;
  if (lx < 0.0f) lx = 0.0f; else if (lx > bw - 1) lx = (float) bw - 1;
  if (ly < 0.0f) ly = 0.0f; else if (ly > bh - 1) ly = (float) bh - 1;
  int x0 = (int) lx, y0 = (int) ly;
  int x1 = x0 + 1 < bw ? x0 + 1 : bw - 1;
  int y1 = y0 + 1 < bh ? y0 + 1 : bh - 1;
  float ax = lx - x0, ay = ly - y0;
  const float *p00 = &src[((size_t) y0 * stride + x0) * channels];
  const float *p01 = &src[((size_t) y0 * stride + x1) * channels];
  const float *p10 = &src[((size_t) y1 * stride + x0) * channels];
  const float *p11 = &src[((size_t) y1 * stride + x1) * channels];
  for (int c = 0; c < channels; c++)
    {
      float a = p00[c] + ax * (p01[c] - p00[c]);
      float b = p10[c] + ax * (p11[c] - p10[c]);
      dst[c] = a + ay * (b - a);
    }
}

/* sample_bil_off() for 4 channels, inlined into the interior-span loop. */
static inline void
sample_bil4 (const float *src, int bh, int bx, int by, int stride,
             float fx, float fy, float *dst)
{
  float lx = fx - (float) bx, ly = fy - (float) by;
  if (!(lx >= 0.0f)) lx = 0.0f; else if (lx > stride - 1) lx = (float) stride - 1;
  if (!(ly >= 0.0f)) ly = 0.0f; else if (ly > bh - 1) ly = (float) bh - 1;
  const int x0 = (int) lx, y0 = (int) ly;
  const size_t dx = x0 + 1 < stride ? 4 : 0;
  const size_t dy = y0 + 1 < bh ? (size_t) stride * 4 : 0;
  const float ax = lx - x0, ay = ly - y0;
  const float *p = &src[((size_t) y0 * stride + x0) * 4];
  for (int c = 0; c < 4; c++)
    {
      const float a = p[c] + ax * (p[c + dx] - p[c]);
      const float b = p[c + dy] + ax * (p[c + dy + dx] - p[c + dy]);
      dst[c] = a + ay * (b - a);
    }
}

int
pw_warp_row (const PwVec2 *verts, int cols, int rows, double mesh_w,
             double mesh_h, double full_w, double full_h,
             const float *src, int src_w, int src_h,
             int channels, int src_x0, int src_y0, int src_stride,
             int buf_h, int oy, int out_w, int out_h, int x_off, int y_off,
             float *dst_row)
{
  if (!verts || cols < 1 || rows < 1 || mesh_w <= 0.0 || mesh_h <= 0.0 ||
      full_w <= 0.0 || full_h <= 0.0 ||
      !src || src_w < 1 || src_h < 1 || channels < 1 ||
      src_stride < 1 || buf_h < 1 ||
      oy < 0 || out_w < 1 || out_h < 1 || !dst_row)
    return -1;

  for (int ox = 0; ox < out_w; ox++)
    {
      /* Destination point in extent space (tile offsets included); divided
         by the FULL extent so tiles agree with a whole-image render. */
      double px = mesh_w * (x_off + ox + 0.5) / full_w;
      double py = mesh_h * (y_off + oy + 0.5) / full_h;
      double su, sv;
      if (mesh_invert_bil (verts, cols, rows, mesh_w, mesh_h,
                           px, py, &su, &sv) != 0)
        { for (int c = 0; c < channels; c++) dst_row[ox * channels + c] = 0.0f; continue; }
      /* Grid coords -> continuous source pixel coords (pixel centers). */
      float fx = (float) (su * src_w / cols - 0.5);
      float fy = (float) (sv * src_h / rows - 0.5);
      sample_bil_off (src, buf_h, src_x0, src_y0, src_stride, channels,
                      fx, fy, &dst_row[(size_t) ox * channels]);
    }
  return 0;
}

static uint32_t
clut (float v)
{
  if (v < 0.0f) v = 0.0f; else if (v > 1.0f) v = 1.0f;
  return (uint32_t) lrintf (v * 255.0f);
}

int
pw_render_preview (const PwVec2 *verts, int cols, int rows, double mesh_w,
                   double mesh_h, const float *src, int src_w, int src_h,
                   int channels, int out_w, int out_h,
                   uint32_t *dst, int dst_stride)
{
  if (!verts || cols < 1 || rows < 1 || mesh_w <= 0.0 || mesh_h <= 0.0 ||
      !src || src_w < 1 || src_h < 1 || (channels != 3 && channels != 4) ||
      out_w < 1 || out_h < 1 || !dst || dst_stride < out_w)
    return -1;

  float *row = malloc ((size_t) out_w * channels * sizeof (float));
  if (!row)
    return -1;

  for (int oy = 0; oy < out_h; oy++)
    {
      /* Whole-extent render: each preview row maps to one mesh-space row. */
      if (pw_warp_row (verts, cols, rows, mesh_w, mesh_h,
                       out_w, out_h, src, src_w, src_h, channels,
                       0, 0, src_w, src_h, oy, out_w, out_h, 0, 0, row) != 0)
        {
          free (row);
          return -1;
        }

      uint32_t *out = dst + (size_t) oy * dst_stride;
      for (int ox = 0; ox < out_w; ox++)
        {
          const float *px = &row[(size_t) ox * channels];
          /* Cairo ARGB32 (little-endian): bytes B, G, R, A == uint32
           * 0xAARRGGBB, with premultiplied alpha. */
          float a = channels == 4 ? px[3] : 1.0f;
          if (!(a >= 0.0f)) a = 0.0f; else if (a > 1.0f) a = 1.0f;
          out[ox] = (clut (a) << 24) | (clut (px[0] * a) << 16) |
                    (clut (px[1] * a) << 8) | clut (px[2] * a);
        }
    }

  free (row);
  return 0;
}

/* ------------------------------------------------------------------ *
 * Piecewise quad warp (ABI 4).
 * ------------------------------------------------------------------ */

/* Convexity + orientation of one quad in continuous pixel coordinates.
   Returns +1 (CCW), -1 (CW), or 0 when degenerate: ~zero area, a repeated
   corner, or a non-convex/bow-tie shape (mixed edge turns). */
static int
quad_winding (const double q[4][2])
{
  double a2 = 0.0;
  for (int i = 0; i < 4; i++)
    {
      int j = (i + 1) & 3;
      a2 += q[i][0] * q[j][1] - q[j][0] * q[i][1];
    }
  if (fabs (a2) < 1e-9)
    return 0;
  int sgn = a2 > 0.0 ? 1 : -1;
  for (int i = 0; i < 4; i++)
    {
      int j = (i + 1) & 3, k = (j + 1) & 3;
      double ex = q[j][0] - q[i][0], ey = q[j][1] - q[i][1];
      double turn = ex * (q[k][1] - q[j][1]) - ey * (q[k][0] - q[j][0]);
      if (sgn * turn <= 0.0)
        return 0; /* reflex vertex or bow-tie */
    }
  return sgn;
}

/* Squared distance from p to the segment a-b. */
static double
seg_dist2 (double ax, double ay, double bx, double by, double px, double py)
{
  double ex = bx - ax, ey = by - ay;
  double L2 = ex * ex + ey * ey;
  if (L2 < 1e-24)
    {
      double dx = px - ax, dy = py - ay;
      return dx * dx + dy * dy;
    }
  double t = ((px - ax) * ex + (py - ay) * ey) / L2;
  if (t < 0.0) t = 0.0; else if (t > 1.0) t = 1.0;
  double dx = px - (ax + t * ex), dy = py - (ay + t * ey);
  return dx * dx + dy * dy;
}

/* Signed distance to the nearest destination edge: positive inside,
   negative outside (distance to the nearest edge LINE, so coverage ramps
   over one pixel across every edge). */
static double
sdist_pts (const double P[4][2], double px, double py)
{
  int sgn = quad_winding (P);
  if (sgn == 0)
    return -1e30;

  /* Inside test: all cross products share the winding sign. */
  double m = 1e30;
  for (int i = 0; i < 4; i++)
    {
      int j = (i + 1) & 3;
      double ax = P[i][0], ay = P[i][1];
      double bx = P[j][0], by = P[j][1];
      double ex = bx - ax, ey = by - ay;
      double L = sqrt (ex * ex + ey * ey);
      if (L < 1e-12)
        return -1e30;
      double cr = (ex * (py - ay) - ey * (px - ax)) / L;
      m = sgn * cr < m ? sgn * cr : m;
    }

  if (m > 0.0)
    return m; /* inside: distance to nearest edge line */

  /* Outside: true distance to the nearest edge segment, sign-matched so
     it stays negative (coverage only ramps IN across the boundary). */
  double best = 1e30;
  for (int i = 0; i < 4; i++)
    {
      int j = (i + 1) & 3;
      double d2 = seg_dist2 (P[i][0], P[i][1],
                             P[j][0], P[j][1], px, py);
      if (d2 < best) best = d2;
    }
  return -sqrt (best);
}

static double
quad_signed_dist (const PwQuad *q, double px, double py)
{
  return sdist_pts (q->d, px, py);
}

/* Cover of the SOURCE quad for vacating: 1 at/inside its edge lines, ramping
   to 0 over one pixel OUTSIDE (so adjacent source quads leave no residue). */
static double
vacate_cover (const PwQuad *q, double px, double py, double scale)
{
  double sd = sdist_pts (q->s, px, py) * scale;
  double v = 1.0 + sd;
  return v < 0.0 ? 0.0 : (v > 1.0 ? 1.0 : v);
}

/* Replace-blend in premultiplied space, result stored non-premultiplied. */
static void
blend_pm (float *col, const float *s, double c)
{
  double ba = col[3], sa = s[3];
  double oa = ba * (1.0 - c) + sa * c;
  if (oa <= 1e-9)
    {
      col[3] = 0.0f;
      return;
    }
  for (int k = 0; k < 3; k++)
    col[k] = (float) ((col[k] * ba * (1.0 - c) + s[k] * sa * c) / oa);
  col[3] = (float) oa;
}

int
pw_quad_prepare (PwQuad *q)
{
  if (!q)
    return -1;
  q->ok = 0;
  for (int i = 0; i < 4; i++)
    for (int k = 0; k < 2; k++)
      if (!isfinite (q->s[i][k]) || !isfinite (q->d[i][k]))
        return -1;
  if (quad_winding (q->s) == 0)
    return -1; /* degenerate or non-convex source */
  if (quad_winding (q->d) == 0)
    return -1; /* degenerate or non-convex destination */

  double H[9];
  if (pw_homography_from_corners (q->s, q->d, H) != 0)
    return -1;
  if (pw_homography_invert (H, q->Hinv) != 0)
    return -1;
  for (int i = 0; i < 9; i++)
    if (!isfinite (q->Hinv[i]))
      return -1;

  q->ok = 1;
  return 0;
}

/* Backward-map one output row through n quads, composited in order.
 *
 * Fast path: the identity layer is a plain (clamped) copy -- the sample
 * position is an exact integer, so bilinear == copy -- and every quad only
 * touches the columns of its destination bbox (+ the 0.5 px AA band) on rows
 * that intersect it. Results are identical to evaluating every quad at every
 * pixel (verified against the reference implementation in the tests). */
static int
warp_row_impl (const PwQuad *q, int n,
               double full_w, double full_h,
               const float *src, int src_w, int src_h, int channels,
               int src_x0, int src_y0, int src_stride, int buf_h,
               const float *base, int base_x0, int base_y0, int base_stride,
               int base_h,
               int oy, int out_w, int x_off, int y_off, float *dst_row)
{
  if ((!q && n > 0) || n < 0 || full_w <= 0.0 || full_h <= 0.0 ||
      !src || !base || src_w < 1 || src_h < 1 || channels < 1 || channels > 4 ||
      src_x0 < 0 || src_y0 < 0 || src_stride < 1 || buf_h < 1 ||
      base_x0 < 0 || base_y0 < 0 || base_stride < 1 || base_h < 1 ||
      oy < 0 || out_w < 1 || x_off < 0 || y_off < 0 || !dst_row)
    return -1;

  const double py = y_off + oy + 0.5;

  /* Identity layer (read from the BASE buffer). */
  {
    int iy = y_off + oy - base_y0;
    if (iy < 0) iy = 0; else if (iy > base_h - 1) iy = base_h - 1;
    const float *srow = &base[(size_t) iy * base_stride * channels];
    for (int ox = 0; ox < out_w; ox++)
      {
        int ix = x_off + ox - base_x0;
        if (ix < 0) ix = 0; else if (ix > base_stride - 1) ix = base_stride - 1;
        const float *p = &srow[(size_t) ix * channels];
        float *d = &dst_row[(size_t) ox * channels];
        for (int c = 0; c < channels; c++)
          d[c] = p[c];
      }
  }

  if (channels == 4)
    for (int k = 0; k < n; k++)
      {
        const PwQuad *qq = &q[k];
        if (!qq->ok || !qq->vacate)
          continue;
        double sminx = 1e30, smaxx = -1e30, sminy = 1e30, smaxy = -1e30;
        for (int i = 0; i < 4; i++)
          {
            if (qq->s[i][0] < sminx) sminx = qq->s[i][0];
            if (qq->s[i][0] > smaxx) smaxx = qq->s[i][0];
            if (qq->s[i][1] < sminy) sminy = qq->s[i][1];
            if (qq->s[i][1] > smaxy) smaxy = qq->s[i][1];
          }
        if (py < sminy - 1.0 || py > smaxy + 1.0)
          continue;
        int vx0 = (int) floor (sminx - 1.0 - x_off) - 1;
        int vx1 = (int) ceil (smaxx + 1.0 - x_off) + 1;
        if (vx0 < 0) vx0 = 0;
        if (vx1 > out_w - 1) vx1 = out_w - 1;
        for (int ox = vx0; ox <= vx1; ox++)
          {
            double v = vacate_cover (qq, x_off + ox + 0.5, py, 1.0);
            if (v > 0.0)
              dst_row[(size_t) ox * 4 + 3] *= (float) (1.0 - v);
          }
      }

  for (int k = 0; k < n; k++)
    {
      const PwQuad *qq = &q[k];
      if (!qq->ok)
        continue; /* degenerate quads are skipped, like required_source */

      int sgn = quad_winding (qq->d);
      if (sgn == 0)
        continue;

      double dminx = 1e30, dmaxx = -1e30, dminy = 1e30, dmaxy = -1e30;
      for (int i = 0; i < 4; i++)
        {
          if (qq->d[i][0] < dminx) dminx = qq->d[i][0];
          if (qq->d[i][0] > dmaxx) dmaxx = qq->d[i][0];
          if (qq->d[i][1] < dminy) dminy = qq->d[i][1];
          if (qq->d[i][1] > dmaxy) dmaxy = qq->d[i][1];
        }
      const double band = qq->vacate ? 1.0 : 0.5;
      if (py < dminy - band - 1e-9 || py > dmaxy + band + 1e-9)
        continue; /* whole row is outside this quad's AA band */

      int ox0 = (int) floor (dminx - 1.0 - x_off) - 1;
      int ox1 = (int) ceil (dmaxx + 1.0 - x_off) + 1;
      if (ox0 < 0) ox0 = 0;
      if (ox1 > out_w - 1) ox1 = out_w - 1;
      if (ox0 > ox1)
        continue;

      /* Unit edge directions for the inside distance. */
      double ex[4], ey[4], ax[4], ay[4];
      int bad = 0;
      for (int i = 0; i < 4; i++)
        {
          int j = (i + 1) & 3;
          double dx = qq->d[j][0] - qq->d[i][0];
          double dy = qq->d[j][1] - qq->d[i][1];
          double L = sqrt (dx * dx + dy * dy);
          if (L < 1e-12)
            bad = 1;
          ex[i] = dx / (L > 0 ? L : 1.0);
          ey[i] = dy / (L > 0 ? L : 1.0);
          ax[i] = qq->d[i][0];
          ay[i] = qq->d[i][1];
        }
      if (bad)
        continue;

      /* Columns [in0, in1] lie at least 1 px inside every edge of this
         (convex) quad: full coverage, so they need no distance test. */
      int in0 = ox0, in1 = ox1;
      for (int i = 0; i < 4; i++)
        {
          /* sgn * cross = k * px + b >= 1 */
          const double k = -sgn * ey[i];
          const double b = sgn * (ex[i] * (py - ay[i]) + ey[i] * ax[i]);
          if (fabs (k) < 1e-12)
            {
              if (b < 1.0)
                in1 = in0 - 1;
              continue;
            }
          const double t = (1.0 - b) / k - x_off - 0.5;   /* column bound */
          if (k > 0.0)
            {
              if (t > in0) in0 = t > ox1 ? ox1 + 1 : (int) ceil (t);
            }
          else if (t < in1)
            in1 = t < ox0 ? ox0 - 1 : (int) floor (t);
        }
      if (channels != 4)
        in1 = in0 - 1;

      const double *Hi = qq->Hinv;
      const double row_x = Hi[1] * py + Hi[2], row_y = Hi[4] * py + Hi[5];
      const double row_w = Hi[7] * py + Hi[8];

      for (int ox = ox0; ox <= ox1; ox++)
        {
          if (ox == in0 && in0 <= in1)
            {
              for (; ox <= in1; ox++)
                {
                  const double px = x_off + ox + 0.5;
                  const double w = Hi[6] * px + row_w;
                  if (fabs (w) < 1e-12)
                    continue;
                  const double iw = 1.0 / w;
                  float *dst = &dst_row[(size_t) ox * 4];
                  float samp[4];
                  sample_bil4 (src, buf_h, src_x0, src_y0, src_stride,
                               (float) ((Hi[0] * px + row_x) * iw - 0.5),
                               (float) ((Hi[3] * px + row_y) * iw - 0.5), samp);
                  if (!qq->vacate || samp[3] > 1e-9f)
                    memcpy (dst, samp, sizeof samp);
                  else
                    dst[3] = 0.0f;
                }
              if (ox > ox1)
                break;
            }
          const double px = x_off + ox + 0.5;
          double m = 1e30;
          for (int i = 0; i < 4; i++)
            {
              double cr = sgn * (ex[i] * (py - ay[i]) - ey[i] * (px - ax[i]));
              if (cr < m) m = cr;
            }
          double sd;
          if (m > 0.0)
            sd = m;
          else if (m <= -band)
            continue; /* farther than the AA band from the edge line */
          else
            sd = quad_signed_dist (qq, px, py);
          if (sd <= -band)
            continue;
          double c = (qq->vacate ? 1.0 : 0.5) + sd;
          if (c > 1.0) c = 1.0; else if (c < 0.0) c = 0.0;

          double w = qq->Hinv[6] * px + qq->Hinv[7] * py + qq->Hinv[8];
          if (fabs (w) < 1e-12)
            continue;
          double sx = (qq->Hinv[0] * px + qq->Hinv[1] * py + qq->Hinv[2]) / w - 0.5;
          double sy = (qq->Hinv[3] * px + qq->Hinv[4] * py + qq->Hinv[5]) / w - 0.5;

          float samp[4];
          sample_bil_off (src, buf_h, src_x0, src_y0, src_stride,
                          channels, (float) sx, (float) sy, samp);
          float *dst = &dst_row[(size_t) ox * channels];
          if (qq->vacate && channels == 4)
            blend_pm (dst, samp, c);
          else
            for (int ch = 0; ch < channels; ch++)
              dst[ch] = (float) (dst[ch] * (1.0 - c) + samp[ch] * c);
        }
    }
  return 0;
}

int
pw_quads_warp_row (const PwQuad *q, int n,
                   double full_w, double full_h,
                   const float *src, int src_w, int src_h, int channels,
                   int src_x0, int src_y0, int src_stride,
                   int buf_h,
                   int oy, int out_w, int x_off, int y_off, float *dst_row)
{
  return warp_row_impl (q, n, full_w, full_h, src, src_w, src_h, channels,
                        src_x0, src_y0, src_stride, buf_h,
                        src, src_x0, src_y0, src_stride, buf_h,
                        oy, out_w, x_off, y_off, dst_row);
}

int
pw_quads_warp_row2 (const PwQuad *q, int n,
                    double full_w, double full_h,
                    const float *src, int src_w, int src_h, int channels,
                    int src_x0, int src_y0, int src_stride, int buf_h,
                    const float *base, int base_x0, int base_y0,
                    int base_stride, int base_h,
                    int oy, int out_w, int x_off, int y_off, float *dst_row)
{
  return warp_row_impl (q, n, full_w, full_h, src, src_w, src_h, channels,
                        src_x0, src_y0, src_stride, buf_h,
                        base, base_x0, base_y0, base_stride, base_h,
                        oy, out_w, x_off, y_off, dst_row);
}

/* Smallest source rectangle [x0,x1) x [y0,y1) covering every bilinear tap
   used by the destination ROI.
   - identity pixels: the ROI itself, grown by 1 px for the bilinear taps;
   - per quad: the part of the quad's destination bbox (grown by the 0.5 px
     antialiasing band) that overlaps the ROI pixel centres is mapped through
     Hinv. Hinv's denominator is affine, so when it keeps one sign over that
     rectangle the image of the rectangle is the convex hull of its four
     corner images; otherwise (pole inside) the whole image is returned. */
static int
required_impl (const PwQuad *q, int n, int src_w, int src_h,
               int roi_x, int roi_y, int roi_w, int roi_h,
               int *x0, int *y0, int *x1, int *y1, int seed_roi)
{
  if ((!q && n > 0) || !x0 || !y0 || !x1 || !y1 ||
      n < 0 || src_w < 1 || src_h < 1 || roi_w < 1 || roi_h < 1)
    return -1;

  int64_t ax0 = (int64_t) roi_x - 1, ay0 = (int64_t) roi_y - 1;
  int64_t ax1 = (int64_t) roi_x + roi_w + 1, ay1 = (int64_t) roi_y + roi_h + 1;
  int any = 0;
  if (!seed_roi)
    {
      ax0 = ay0 = INT64_MAX;
      ax1 = ay1 = -INT64_MAX;
    }

  const double cx0 = roi_x + 0.5, cy0 = roi_y + 0.5;
  const double cx1 = roi_x + roi_w - 0.5, cy1 = roi_y + roi_h - 0.5;

  for (int i = 0; i < n; i++)
    {
      const PwQuad *qq = &q[i];
      if (!qq->ok)
        continue;

      double dminx = 1e30, dminy = 1e30, dmaxx = -1e30, dmaxy = -1e30;
      for (int k = 0; k < 4; k++)
        {
          if (qq->d[k][0] < dminx) dminx = qq->d[k][0];
          if (qq->d[k][0] > dmaxx) dmaxx = qq->d[k][0];
          if (qq->d[k][1] < dminy) dminy = qq->d[k][1];
          if (qq->d[k][1] > dmaxy) dmaxy = qq->d[k][1];
        }

      /* ROI pixel centres that can fall inside the quad or its AA band. */
      double rx0 = dminx - 0.5 > cx0 ? dminx - 0.5 : cx0;
      double ry0 = dminy - 0.5 > cy0 ? dminy - 0.5 : cy0;
      double rx1 = dmaxx + 0.5 < cx1 ? dmaxx + 0.5 : cx1;
      double ry1 = dmaxy + 0.5 < cy1 ? dmaxy + 0.5 : cy1;
      if (rx0 > rx1 || ry0 > ry1)
        continue;
      rx0 -= 0.5; ry0 -= 0.5; rx1 += 0.5; ry1 += 0.5;
      any = 1;

      double cxs[4], cys[4], ws[4];
      int whole = 0;
      for (int k = 0; k < 4; k++)
        {
          cxs[k] = (k & 1) ? rx1 : rx0;
          cys[k] = (k & 2) ? ry1 : ry0;
          ws[k] = qq->Hinv[6] * cxs[k] + qq->Hinv[7] * cys[k] + qq->Hinv[8];
          if (!(fabs (ws[k]) > 1e-9))
            whole = 1;
        }
      for (int k = 1; k < 4 && !whole; k++)
        if ((ws[k] > 0.0) != (ws[0] > 0.0))
          whole = 1;
      if (whole)
        {
          ax0 = 0; ay0 = 0; ax1 = src_w; ay1 = src_h;
          break;
        }

      double sminx = 1e30, sminy = 1e30, smaxx = -1e30, smaxy = -1e30;
      for (int k = 0; k < 4; k++)
        {
          double sx = (qq->Hinv[0] * cxs[k] + qq->Hinv[1] * cys[k] + qq->Hinv[2]) / ws[k];
          double sy = (qq->Hinv[3] * cxs[k] + qq->Hinv[4] * cys[k] + qq->Hinv[5]) / ws[k];
          if (!isfinite (sx) || !isfinite (sy))
            { whole = 1; break; }
          if (sx < sminx) sminx = sx;
          if (sx > smaxx) smaxx = sx;
          if (sy < sminy) sminy = sy;
          if (sy > smaxy) smaxy = sy;
        }
      if (whole)
        {
          ax0 = 0; ay0 = 0; ax1 = src_w; ay1 = src_h;
          break;
        }
      /* taps: floor(f) and floor(f)+1 with f = s - 0.5; plus a 1 px margin */
      double bx0 = floor (sminx - 0.5) - 1.0, by0 = floor (sminy - 0.5) - 1.0;
      double bx1 = floor (smaxx - 0.5) + 3.0, by1 = floor (smaxy - 0.5) + 3.0;
      if (bx0 < -1e9) bx0 = -1e9;
      if (by0 < -1e9) by0 = -1e9;
      if (bx1 > 1e9) bx1 = 1e9;
      if (by1 > 1e9) by1 = 1e9;
      if ((int64_t) bx0 < ax0) ax0 = (int64_t) bx0;
      if ((int64_t) by0 < ay0) ay0 = (int64_t) by0;
      if ((int64_t) bx1 > ax1) ax1 = (int64_t) bx1;
      if ((int64_t) by1 > ay1) ay1 = (int64_t) by1;
    }

  if (!seed_roi && !any)
    {                               /* no quad samples anything here */
      *x0 = *y0 = *x1 = *y1 = 0;
      return 0;
    }
  if (ax0 < 0) ax0 = 0; else if (ax0 > src_w - 1) ax0 = src_w - 1;
  if (ay0 < 0) ay0 = 0; else if (ay0 > src_h - 1) ay0 = src_h - 1;
  if (ax1 > src_w) ax1 = src_w;
  if (ay1 > src_h) ay1 = src_h;
  if (ax1 < ax0 + 1) ax1 = ax0 + 1;
  if (ay1 < ay0 + 1) ay1 = ay0 + 1;

  *x0 = (int) ax0; *y0 = (int) ay0; *x1 = (int) ax1; *y1 = (int) ay1;
  return 0;
}

int
pw_quads_required_source (const PwQuad *q, int n, int src_w, int src_h,
                          int roi_x, int roi_y, int roi_w, int roi_h,
                          int *x0, int *y0, int *x1, int *y1)
{
  return required_impl (q, n, src_w, src_h, roi_x, roi_y, roi_w, roi_h,
                        x0, y0, x1, y1, 1);
}

int
pw_quads_required_samples (const PwQuad *q, int n, int src_w, int src_h,
                           int roi_x, int roi_y, int roi_w, int roi_h,
                           int *x0, int *y0, int *x1, int *y1)
{
  return required_impl (q, n, src_w, src_h, roi_x, roi_y, roi_w, roi_h,
                        x0, y0, x1, y1, 0);
}

/* ---------------------------------------------------------------------------
 * Run row (ctx, y) for y in [0, n) on all cores; rows are handed out `chunk`
 * at a time.  Windows uses the system thread pool.  Elsewhere the helper
 * threads are started and joined inside the call, so none of them outlives it
 * (nothing to shut down when the module is unloaded).  If a thread cannot be
 * started, the others and the caller do its share.
 * ------------------------------------------------------------------------- */
typedef void (*PwRowFn) (const void *ctx, int y);

#define PW_MAX_HELPERS 63

typedef struct
{
  PwRowFn row;
  const void *ctx;
  int n, chunk;
#ifdef _WIN32
  volatile LONG next;
#else
  atomic_int next;
#endif
} PwRows;

static void
pw_rows_run (PwRows *job)
{
  for (;;)
    {
#ifdef _WIN32
      int y = (int) InterlockedExchangeAdd (&job->next, job->chunk);
#else
      int y = atomic_fetch_add (&job->next, job->chunk);
#endif
      if (y >= job->n)
        return;
      const int end = job->n - y > job->chunk ? y + job->chunk : job->n;
      for (; y < end; y++)
        job->row (job->ctx, y);
    }
}

/* Threads worth adding to the caller for n rows. */
static int
pw_helper_count (int n, int chunk)
{
#ifdef _WIN32
  SYSTEM_INFO info;
  GetSystemInfo (&info);
  int helpers = (int) info.dwNumberOfProcessors - 1;
#else
  int helpers = (int) sysconf (_SC_NPROCESSORS_ONLN) - 1;
#endif
  if (helpers > (n - 1) / chunk)
    helpers = (n - 1) / chunk;
  if (helpers > PW_MAX_HELPERS)
    helpers = PW_MAX_HELPERS;
  return helpers > 0 ? helpers : 0;
}

#ifdef _WIN32
static VOID CALLBACK
pw_rows_work (PTP_CALLBACK_INSTANCE instance, PVOID data, PTP_WORK work)
{
  (void) instance;
  (void) work;
  pw_rows_run (data);
}
#else
static void *
pw_rows_thread (void *data)
{
  pw_rows_run (data);
  return NULL;
}
#endif

static void
pw_parallel_rows (int n, int chunk, PwRowFn row, const void *ctx)
{
  PwRows job = { row, ctx, n, chunk, 0 };
  const int helpers = pw_helper_count (n, chunk);
#ifdef _WIN32
  PTP_WORK work = helpers > 0 ? CreateThreadpoolWork (pw_rows_work, &job, NULL)
                              : NULL;
  if (work)
    for (int i = 0; i < helpers; i++)
      SubmitThreadpoolWork (work);
  pw_rows_run (&job);                   /* the caller works too */
  if (work)
    {
      WaitForThreadpoolWorkCallbacks (work, FALSE);
      CloseThreadpoolWork (work);
    }
#else
  pthread_t thread[PW_MAX_HELPERS];
  int started = 0;
  while (started < helpers &&
         pthread_create (&thread[started], NULL, pw_rows_thread, &job) == 0)
    started++;
  pw_rows_run (&job);                   /* the caller works too */
  for (int i = 0; i < started; i++)
    pthread_join (thread[i], NULL);
#endif
}

#define PW_PREVIEW_BAND 8

typedef struct
{
  const PwQuad *sq;
  int n;
  const float *src;
  int src_w, src_h, channels, out_w, out_h;
  uint32_t *dst;
  int dst_stride;
  volatile int *failed;
} PwPreviewJob;

/* Warp one band of preview rows, with a scratch row of its own. */
static void
preview_band (const void *ctx, int band)
{
  const PwPreviewJob *job = ctx;
  const int channels = job->channels, out_w = job->out_w;
  float *row = malloc ((size_t) out_w * channels * sizeof (float));
  if (!row)
    {
      *job->failed = 1;
      return;
    }
  const int y0 = band * PW_PREVIEW_BAND;
  const int y1 = job->out_h - y0 > PW_PREVIEW_BAND ? y0 + PW_PREVIEW_BAND
                                                   : job->out_h;
  for (int oy = y0; oy < y1; oy++)
    {
      if (pw_quads_warp_row (job->sq, job->n, out_w, job->out_h, job->src,
                             job->src_w, job->src_h, channels, 0, 0,
                             job->src_w, job->src_h, oy, out_w, 0, 0,
                             row) != 0)
        continue;

      uint32_t *out = job->dst + (size_t) oy * job->dst_stride;
      for (int ox = 0; ox < out_w; ox++)
        {
          const float *p = &row[(size_t) ox * channels];
          float a = channels == 4 ? p[3] : 1.0f;
          if (!(a >= 0.0f)) a = 0.0f; else if (a > 1.0f) a = 1.0f;
          out[ox] = (clut (a) << 24) | (clut (p[0] * a) << 16) |
                    (clut (p[1] * a) << 8) | clut (p[2] * a);
        }
    }
  free (row);
}

/* Preview: the quads live in full-image coordinates (full_w x full_h); the
   source buffer is the layer downscaled to src_w x src_h and the output has
   the same size (out == src), so the quads are scaled into preview space and
   the ordinary row warp is reused. */
int
pw_quads_render_preview (const PwQuad *q, int n, double full_w, double full_h,
                         const float *src, int src_w, int src_h, int channels,
                         int out_w, int out_h, uint32_t *dst, int dst_stride)
{
  if ((!q && n > 0) || n < 0 || !(full_w > 0.0) || !(full_h > 0.0) ||
      !src || src_w < 1 || src_h < 1 || channels < 1 || channels > 4 ||
      out_w != src_w || out_h != src_h || !dst || dst_stride < out_w)
    return -1;

  PwQuad *sq = NULL;
  if (n > 0)
    {
      sq = malloc ((size_t) n * sizeof (PwQuad));
      if (!sq)
        return -1;
      const double kx = (double) out_w / full_w, ky = (double) out_h / full_h;
      for (int i = 0; i < n; i++)
        {
          sq[i] = q[i];
          for (int k = 0; k < 4; k++)
            {
              sq[i].s[k][0] *= kx; sq[i].s[k][1] *= ky;
              sq[i].d[k][0] *= kx; sq[i].d[k][1] *= ky;
            }
          if (q[i].ok)
            pw_quad_prepare (&sq[i]);
          else
            sq[i].ok = 0;
        }
    }

  volatile int failed = 0;              /* only ever set to 1 */
  const PwPreviewJob job = { sq, n, src, src_w, src_h, channels, out_w, out_h,
                             dst, dst_stride, &failed };
  pw_parallel_rows ((out_h + PW_PREVIEW_BAND - 1) / PW_PREVIEW_BAND, 1,
                    preview_band, &job);

  free (sq);
  return failed ? -1 : 0;
}

/* Area-averaged (box) downscale of a packed float image, W x H -> pw x ph.
 * With 4 channels the colour is alpha-weighted, so transparent pixels do not
 * darken or tint the result. Used for the editor preview of large layers:
 * much better than nearest-neighbour decimation. Returns 0, or -1 on bad
 * arguments. */
PW_EXPORT int
pw_downscale_float (const float *src, int W, int H, int channels,
                    float *dst, int pw, int ph)
{
  if (!src || !dst || W < 1 || H < 1 || pw < 1 || ph < 1
      || channels < 1 || channels > 4)
    return -1;
  if (pw == W && ph == H)
    {
      memcpy (dst, src, (size_t) W * H * channels * sizeof (float));
      return 0;
    }
  const double sx = (double) W / pw, sy = (double) H / ph;
  for (int oy = 0; oy < ph; oy++)
    {
      double y0 = oy * sy, y1 = (oy + 1) * sy;
      int iy0 = (int) floor (y0), iy1 = (int) ceil (y1);
      if (iy1 > H)
        iy1 = H;
      for (int ox = 0; ox < pw; ox++)
        {
          double x0 = ox * sx, x1 = (ox + 1) * sx;
          int ix0 = (int) floor (x0), ix1 = (int) ceil (x1);
          if (ix1 > W)
            ix1 = W;
          double acc[4] = { 0, 0, 0, 0 }, wsum = 0, asum = 0;
          for (int y = iy0; y < iy1; y++)
            {
              double wy = fmin (y + 1.0, y1) - fmax ((double) y, y0);
              if (wy <= 0)
                continue;
              const float *row = src + (size_t) y * W * channels;
              for (int x = ix0; x < ix1; x++)
                {
                  double wx = fmin (x + 1.0, x1) - fmax ((double) x, x0);
                  if (wx <= 0)
                    continue;
                  double w = wx * wy;
                  const float *p = row + (size_t) x * channels;
                  wsum += w;
                  if (channels == 4)
                    {
                      double a = p[3] * w;
                      asum += a;
                      acc[0] += p[0] * a;
                      acc[1] += p[1] * a;
                      acc[2] += p[2] * a;
                      acc[3] += a;
                    }
                  else
                    for (int c = 0; c < channels; c++)
                      acc[c] += p[c] * w;
                }
            }
          float *o = dst + ((size_t) oy * pw + ox) * channels;
          if (wsum <= 0)
            {
              for (int c = 0; c < channels; c++)
                o[c] = 0.0f;
              continue;
            }
          if (channels == 4)
            {
              for (int c = 0; c < 3; c++)
                o[c] = asum > 0 ? (float) (acc[c] / asum) : 0.0f;
              o[3] = (float) (asum / wsum);
            }
          else
            for (int c = 0; c < channels; c++)
              o[c] = (float) (acc[c] / wsum);
        }
    }
  return 0;
}


/* ------------------------------------------------------------------ *
 * View renderer (ABI 7): render the VISIBLE region at screen resolution.
 * ------------------------------------------------------------------ */

/* Catmull-Rom weights for the 4 taps around a sample, t in [0,1). */
static void
cr_weights (float t, float w[4])
{
  float t2 = t * t, t3 = t2 * t;
  w[0] = -0.5f * t3 + t2 - 0.5f * t;
  w[1] = 1.5f * t3 - 2.5f * t2 + 1.0f;
  w[2] = -1.5f * t3 + 2.0f * t2 + 0.5f * t;
  w[3] = 0.5f * t3 - 0.5f * t2;
}

/* Bicubic (Catmull-Rom) sample at buffer-local continuous coordinates
   (pixel centres on integers), edge-clamped to the buffer. */
static void
sample_cubic (const float *src, int bw, int bh, int channels,
              float lx, float ly, float *dst)
{
  if (lx < 0.0f) lx = 0.0f; else if (lx > bw - 1) lx = (float) bw - 1;
  if (ly < 0.0f) ly = 0.0f; else if (ly > bh - 1) ly = (float) bh - 1;
  int x0 = (int) lx, y0 = (int) ly;
  float wx[4], wy[4];
  cr_weights (lx - x0, wx);
  cr_weights (ly - y0, wy);
  int xi[4], yi[4];
  for (int k = 0; k < 4; k++)
    {
      int xx = x0 - 1 + k, yy = y0 - 1 + k;
      xi[k] = xx < 0 ? 0 : (xx > bw - 1 ? bw - 1 : xx);
      yi[k] = yy < 0 ? 0 : (yy > bh - 1 ? bh - 1 : yy);
    }
  float acc[4] = { 0, 0, 0, 0 };
  for (int j = 0; j < 4; j++)
    {
      const float *rowp = &src[(size_t) yi[j] * bw * channels];
      for (int i = 0; i < 4; i++)
        {
          float w = wx[i] * wy[j];
          const float *p = &rowp[(size_t) xi[i] * channels];
          for (int c = 0; c < channels; c++)
            acc[c] += w * p[c];
        }
    }
  for (int c = 0; c < channels; c++)
    {
      float v = acc[c];
      dst[c] = v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
    }
}

static void
view_sample (const float *src, int bw, int bh, int channels, int cubic,
             double lx, double ly, float *dst)
{
  if (cubic)
    sample_cubic (src, bw, bh, channels, (float) lx, (float) ly, dst);
  else
    sample_bil_off (src, bh, 0, 0, bw, channels, (float) lx, (float) ly, dst);
}

typedef struct
{
  const PwQuad * q;
  int n;
  const float * src;
  int src_w;
  int src_h;
  int channels;
  double src_x0;
  double src_y0;
  double ssc;
  double view_x;
  double view_y;
  double vs;
  int cubic;
  int out_w;
  uint32_t * dst;
  int dst_stride;
  double img_w;
  double img_h;
  const double (*bb)[4];
  const double (*sb)[4];
} PwViewJob;

static void
view_row (const void *ctx, int oy)
{
  const PwViewJob *job = ctx;
  const PwQuad * q = job->q;
  int n = job->n;
  const float * src = job->src;
  int src_w = job->src_w;
  int src_h = job->src_h;
  int channels = job->channels;
  double src_x0 = job->src_x0;
  double src_y0 = job->src_y0;
  double ssc = job->ssc;
  double view_x = job->view_x;
  double view_y = job->view_y;
  double vs = job->vs;
  int cubic = job->cubic;
  int out_w = job->out_w;
  uint32_t * dst = job->dst;
  int dst_stride = job->dst_stride;
  double img_w = job->img_w;
  double img_h = job->img_h;
  const double (*bb)[4] = job->bb;
  const double (*sb)[4] = job->sb;

    double py = view_y + (oy + 0.5) / vs;
    uint32_t *out = dst + (size_t) oy * dst_stride;
    for (int ox = 0; ox < out_w; ox++)
      {
        double px = view_x + (ox + 0.5) / vs;
        float col[4] = { 0, 0, 0, 1 };

        view_sample (src, src_w, src_h, channels, cubic,
                     px * ssc - 0.5 - src_x0, py * ssc - 0.5 - src_y0, col);

        if (channels == 4 && img_w > 0.0 && img_h > 0.0)
          {                       /* outside the layer: transparent */
            double m = px < img_w - px ? px : img_w - px;
            double m2 = py < img_h - py ? py : img_h - py;
            if (m2 < m) m = m2;
            double cov = 0.5 + m * vs;
            if (cov < 1.0)
              col[3] *= (float) (cov < 0.0 ? 0.0 : cov);
          }

        if (channels == 4)
          for (int k = 0; k < n; k++)
            {
              const PwQuad *qq = &q[k];
              if (!qq->ok || !qq->vacate)
                continue;
              if (px < sb[k][0] || px > sb[k][2] ||
                  py < sb[k][1] || py > sb[k][3])
                continue;
              double v = vacate_cover (qq, px, py, vs);
              if (v > 0.0)
                col[3] *= (float) (1.0 - v);
            }

        for (int k = 0; k < n; k++)
          {
            const PwQuad *qq = &q[k];
            if (!qq->ok)
              continue;
            if (px < bb[k][0] || px > bb[k][2] ||
                py < bb[k][1] || py > bb[k][3])
              continue;
            double sd = quad_signed_dist (qq, px, py) * vs; /* screen px */
            if (sd <= (qq->vacate ? -1.0 : -0.5))
              continue;
            double c = (qq->vacate ? 1.0 : 0.5) + sd;
            if (c > 1.0) c = 1.0; else if (c < 0.0) c = 0.0;

            double w = qq->Hinv[6] * px + qq->Hinv[7] * py + qq->Hinv[8];
            if (fabs (w) < 1e-12)
              continue;
            double sx = (qq->Hinv[0] * px + qq->Hinv[1] * py + qq->Hinv[2]) / w;
            double sy = (qq->Hinv[3] * px + qq->Hinv[4] * py + qq->Hinv[5]) / w;

            float samp[4] = { 0, 0, 0, 1 };
            view_sample (src, src_w, src_h, channels, cubic,
                         sx * ssc - 0.5 - src_x0, sy * ssc - 0.5 - src_y0,
                         samp);
            if (qq->vacate && channels == 4)
              blend_pm (col, samp, c);
            else
              for (int ch = 0; ch < channels; ch++)
                col[ch] = (float) (col[ch] * (1.0 - c) + samp[ch] * c);
          }

        float a = channels == 4 ? col[3] : 1.0f;
        if (!(a >= 0.0f)) a = 0.0f; else if (a > 1.0f) a = 1.0f;
        out[ox] = (clut (a) << 24) | (clut (col[0] * a) << 16) |
                  (clut (col[1] * a) << 8) | clut (col[2] * a);
      }
}

int
pw_quads_render_view_ex (const PwQuad *q, int n,
                         const float *src, int src_w, int src_h, int channels,
                         double src_x0, double src_y0, double ssc,
                         double view_x, double view_y, double vs, int cubic,
                         int out_w, int out_h, uint32_t *dst, int dst_stride,
                         double img_w, double img_h)
{
  if ((!q && n > 0) || n < 0 || !src || src_w < 1 || src_h < 1 ||
      channels < 1 || channels > 4 || !(ssc > 0.0) || !(vs > 0.0) ||
      !isfinite (view_x) || !isfinite (view_y) || !isfinite (src_x0) ||
      !isfinite (src_y0) || out_w < 1 || out_h < 1 || !dst ||
      dst_stride < out_w)
    return -1;

  /* Per-quad destination bbox, grown by the AA band, in image space. */
  double (*bb)[4] = NULL, (*sb)[4] = NULL;
  if (n > 0)
    {
      bb = malloc ((size_t) n * sizeof *bb);
      sb = malloc ((size_t) n * sizeof *sb);
      if (!bb || !sb)
        {
          free (bb); free (sb);
          return -1;
        }
      const double pad = 1.0 / vs + 1e-6;
      for (int k = 0; k < n; k++)
        {
          double x0 = 1e30, y0 = 1e30, x1 = -1e30, y1 = -1e30;
          for (int i = 0; i < 4; i++)
            {
              if (q[k].d[i][0] < x0) x0 = q[k].d[i][0];
              if (q[k].d[i][0] > x1) x1 = q[k].d[i][0];
              if (q[k].d[i][1] < y0) y0 = q[k].d[i][1];
              if (q[k].d[i][1] > y1) y1 = q[k].d[i][1];
            }
          bb[k][0] = x0 - pad; bb[k][1] = y0 - pad;
          bb[k][2] = x1 + pad; bb[k][3] = y1 + pad;
          x0 = 1e30; y0 = 1e30; x1 = -1e30; y1 = -1e30;
          for (int i = 0; i < 4; i++)
            {
              if (q[k].s[i][0] < x0) x0 = q[k].s[i][0];
              if (q[k].s[i][0] > x1) x1 = q[k].s[i][0];
              if (q[k].s[i][1] < y0) y0 = q[k].s[i][1];
              if (q[k].s[i][1] > y1) y1 = q[k].s[i][1];
            }
          sb[k][0] = x0 - pad; sb[k][1] = y0 - pad;
          sb[k][2] = x1 + pad; sb[k][3] = y1 + pad;
        }
    }

  int failed = 0;
  const PwViewJob job = { q, n, src, src_w, src_h, channels, src_x0, src_y0,
                          ssc, view_x, view_y, vs, cubic, out_w, dst,
                          dst_stride, img_w, img_h,
                          (const double (*)[4]) bb, (const double (*)[4]) sb };
  pw_parallel_rows (out_h, 8, view_row, &job);

  free (bb);
  free (sb);
  return failed ? -1 : 0;
}

int
pw_quads_render_view (const PwQuad *q, int n,
                      const float *src, int src_w, int src_h, int channels,
                      double src_x0, double src_y0, double ssc,
                      double view_x, double view_y, double vs, int cubic,
                      int out_w, int out_h, uint32_t *dst, int dst_stride)
{
  return pw_quads_render_view_ex (q, n, src, src_w, src_h, channels, src_x0,
                                  src_y0, ssc, view_x, view_y, vs, cubic,
                                  out_w, out_h, dst, dst_stride, 0.0, 0.0);
}

/* ---------------------------------------------------------------------------
 * Layer stack compositor for the editor (layers below + edited + above).
 * ------------------------------------------------------------------------- */

/* All four 8-bit channels of p * a / 255 (rounded), two at a time. */
static inline uint32_t
scale_px (uint32_t p, uint32_t a)
{
  uint32_t rb = (p & 0x00ff00ffu) * a + 0x00800080u;
  uint32_t ag = ((p >> 8) & 0x00ff00ffu) * a + 0x00800080u;
  rb = ((rb + ((rb >> 8) & 0x00ff00ffu)) >> 8) & 0x00ff00ffu;
  ag = (ag + ((ag >> 8) & 0x00ff00ffu)) & 0xff00ff00u;
  return rb | ag;
}

/* p + (q - p) * t / 256 on all channels. */
static inline uint32_t
mix_px (uint32_t p, uint32_t q, uint32_t t)
{
  uint32_t rb = ((p & 0x00ff00ffu) * (256 - t) + (q & 0x00ff00ffu) * t) >> 8;
  uint32_t ag = ((p >> 8) & 0x00ff00ffu) * (256 - t) +
                ((q >> 8) & 0x00ff00ffu) * t;
  return (rb & 0x00ff00ffu) | (ag & 0xff00ff00u);
}

static inline void
over_px (uint32_t *d, uint32_t s, uint32_t op)
{
  if (op < 255)
    s = scale_px (s, op);
  uint32_t a = s >> 24;
  if (a == 255)
    *d = s;
  else if (a)
    *d = s + scale_px (*d, 255 - a);      /* premultiplied: cannot overflow */
}

/* First / one-past-last screen pixel whose centre falls inside the layer. */
static void
cover_range (double start, double size, int limit, int *a, int *b)
{
  double lo = ceil (start - 0.5), hi = ceil (start + size - 0.5);
  *a = lo <= 0 ? 0 : lo >= limit ? limit : (int) lo;
  *b = hi <= 0 ? 0 : hi >= limit ? limit : (int) hi;
}

typedef struct
{
  const PwLayer * l;
  int n;
  uint32_t * dst;
  int out_w;
  int out_h;
  int dst_stride;
} PwCompositeJob;

static void
composite_row (const void *ctx, int oy)
{
  const PwCompositeJob *job = ctx;
  const PwLayer * l = job->l;
  int n = job->n;
  uint32_t * dst = job->dst;
  int out_w = job->out_w;
  int out_h = job->out_h;
  int dst_stride = job->dst_stride;

    uint32_t *row = dst + (size_t) oy * dst_stride;
    memset (row, 0, (size_t) out_w * sizeof *row);
    for (int k = 0; k < n; k++)
      {
        const PwLayer *p = &l[k];
        double op = p->opacity > 1.0 ? 1.0 : p->opacity;
        if (!(op > 0.0))
          continue;
        const uint32_t a = (uint32_t) (op * 255.0 + 0.5);
        int x0, x1, y0, y1;
        cover_range (p->x, p->w * p->zoom, out_w, &x0, &x1);
        cover_range (p->y, p->h * p->zoom, out_h, &y0, &y1);
        if (oy < y0 || oy >= y1 || x0 >= x1)
          continue;

        if (p->zoom == 1.0 && p->x == floor (p->x) && p->y == floor (p->y))
          {                                   /* 1:1, no resampling */
            const uint32_t *src = p->px + (size_t) (oy - (int) p->y) * p->w;
            const int off = (int) p->x;
            for (int ox = x0; ox < x1; ox++)
              over_px (&row[ox], src[ox - off], a);
            continue;
          }

        /* bilinear, 16.16 fixed point, edges clamped */
        const double inv = 1.0 / p->zoom;
        double v = (oy + 0.5 - p->y) * inv - 0.5;
        if (v < 0.0) v = 0.0; else if (v > p->h - 1) v = p->h - 1;
        const int iy = (int) v;
        const uint32_t ty = (uint32_t) ((v - iy) * 256.0);
        const uint32_t *r0 = p->px + (size_t) iy * p->w;
        const uint32_t *r1 = iy + 1 < p->h ? r0 + p->w : r0;
        const int64_t step = (int64_t) (inv * 65536.0);
        const int64_t last = (int64_t) (p->w - 1) << 16;
        int64_t u = (int64_t) (((x0 + 0.5 - p->x) * inv - 0.5) * 65536.0);
        for (int ox = x0; ox < x1; ox++, u += step)
          {
            int64_t c = u < 0 ? 0 : u > last ? last : u;
            int ix = (int) (c >> 16), ix1 = ix + 1 < p->w ? ix + 1 : ix;
            uint32_t tx = (uint32_t) ((c >> 8) & 0xff);
            over_px (&row[ox], mix_px (mix_px (r0[ix], r0[ix1], tx),
                                       mix_px (r1[ix], r1[ix1], tx), ty), a);
          }
      }
}

PW_EXPORT int
pw_composite_layers (const PwLayer *l, int n, uint32_t *dst,
                     int out_w, int out_h, int dst_stride)
{
  if (!dst || n < 0 || (n > 0 && !l) || out_w < 1 || out_h < 1 ||
      dst_stride < out_w)
    return -1;
  for (int k = 0; k < n; k++)
    if (!l[k].px || l[k].w < 1 || l[k].h < 1 || !(l[k].zoom > 0.0) ||
        !isfinite (l[k].x) || !isfinite (l[k].y))
      return -1;

  const PwCompositeJob job = { l, n, dst, out_w, out_h, dst_stride };
  pw_parallel_rows (out_h, 16, composite_row, &job);

  return 0;
}
