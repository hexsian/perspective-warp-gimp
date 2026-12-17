# Perspective Warp — progress

Build/test: `ninja -C build && meson test -C build` (7 suites: homography, mesh, warp,
preview, required, quads, geg-op).

## Item 0 — Mesh objective function (Laplace energy)
- Replaced the old stiffness-spring + ghost-completion model with a pure Laplacian
  energy `E = Σ_edges |(p_i−p_j) − (s_i−s_j)|²`: new `seed` array in `PwMesh`
  (homography-projected positions, saved before pins overwrite `pos`), `pw_mesh_solve`
  now solves for displacement `d` with Dirichlet rhs from pinned neighbours and writes
  `pos = seed + d`; dead code after `R[j] = 1.0; continue;` in `band_factor` removed;
  header comments updated (`stiffness` kept in API, documented as reserved).
- Tests rewritten in `tests/test_mesh.c`: fixed points exact (< 1e-9), Laplace residual
  < 1e-9 at every free vertex, displacement projection t ∈ [0,1] with refs
  t_near ≈ 0.524 / t_far ≈ 0.333 / t_diag ≈ 0.381, energy E(sol) ≈ 4952 < E(seed+pin)
  ≈ 20800 (dense-matrix ground truth), harmonic + degenerate cases kept.

## Item 1 — Homography `A[0][8-1+1-1] = 0` bug
- The overwriting line is gone from `pw_homography_solve`; verified TDD-style by
  re-introducing it temporarily: the new projective test catches it (corner off by
  ~0.06 px), removing it makes all homography checks pass (< 1e-9).
- `tests/test_homography.c` covers identity/translate, projective dst, inverse
  roundtrip, degenerate input, cross-ratio invariance, and offset (non-origin) src corners.

## Item 2 — `pw_warp_row` tile rendering
- Added `full_w`/`full_h` parameters; pixel→mesh mapping now divides by the full
  extent (`px = mesh_w*(x_off+ox+0.5)/full_w`), so tiles match a whole-image render.
- Bumped `pw_core_abi()` to 2 (header documents the change). Test renders a pinned
  mesh whole, then as right-half / 32×32 / odd 17×13 tiles: per-pixel diff < 1e-6
  (fails on the old code, passes on the new).

## Item 3 — GEGL op reads enough source region
- Added `get_required_for_input` (full input bbox for now) and `get_bounding_box`;
  `process()` reads exactly the required region into its own buffer with correct
  src_w/src_h and offsets; removed the duplicated `../src/perspective_core.h` include.
- New geg-op test: 256×256 patterned input with a pinned mesh rendered whole vs forced
  64×64 tiles — outputs identical (< 1e-3); passes under `-fsanitize=address` (no
  out-of-bounds reads).

## Item 4 — Python plugin (perspective_warp.py)
- Dropped `transient_for=image`; transient parent now set via `GimpUi.window_set_transient()`
  before `dlg.run()` (mesh-warp convention).
- Fit/Reset button callbacks accept `*_` (clicked passes the widget).
- Mouse math subtracts `offx/offy` before dividing by zoom (press, motion, and pin col/row);
  removed the `... * 0 + ...` expression; dragging an unpinned vertex auto-adds its pin.
- Procedure declares sensitivity mask `Gimp.ProcedureSensitivityMask.DRAWABLE | DRAWABLES`.
- Verified: `python3 -m py_compile` clean; pure-Python test `tests/test_perspective_warp.py`
  (screen<->image coordinate helpers, no GIMP needed) — 5/5 pass.

## Item 5 — TODO (not done in this step)
- Real canvas preview of the warped image (currently mesh overlay only).
- Watcher for layer/filter changes.
- Per-cell homography instead of piecewise-bilinear sampling.
- Tight read-region optimization per chunk (mesh-warp style).
- Premultiplied alpha handling.
- `grid_json` format unchanged this step.

## Status
- GREEN: homography, mesh (energy + residual), warp, geg-op — 4/4 meson suites pass;
  python compile + pure test pass.
- RED: none known. (Item 5 items are deferred by design.)
## Round 2 — review fixes

### Item R1 — tight source region + warp precision
- `pw_required_source` now densely samples every target pixel (adaptive stride) through the same `mesh_invert_bil` as `sample_bil`, so the ROI is exact; Newton inversion is clamped to the initial cell (global fallback only when near it), preventing far-away taps on folded meshes. test_required: whole/tile render diff < 1e-6, coverage > 1e7 px, 0 uncovered, mean read area ~2%.

### Item R2 — cleanup + solver robustness contract
- parse_grid debug output moved to g_debug (no stderr noise); stdio include dropped; clean -Wall -Wextra build. New red test: malformed JSON renders identity copy silently.
- pw_mesh_solve contract documented and enforced: invalid input → -1 (pos untouched), singular system (no pins / disconnected free group) → -2 with pos restored to seed, never NaN/garbage. Covered by 5 new mesh tests under ASan/UBSan.

### Item R3 — Python loader + preview
- Pure-Python ctypes loader (`load_native_core`) + `NativeMesh` wrapper; ABI check reports "native core is outdated (ABI x, need 3)". 6 tests: missing lib → None, trapezoid solve < 1e-9 vs exact homography, interior pin moves neighbours.
- `pw_render_preview` renders the warped image into an ARGB32 buffer (≤1024 longest side) through the same backward map as pw_warp_row; Python fetches downscaled layer pixels and draws them under the mesh via cairo. Test: 4-corner trapezoid preview equals pw_warp_row within 1.5/255.

### Item R4 — ASan hardening of the test suites
- `check_tile` in tests/test_required.c treated `x0`/`y0` as width/height; under ASan this read past the source buffer. Now derives `rw`/`rh` from the returned bounds and asserts the region lies inside the image.
- `rng_seed` clamped to [0,1] after mixing; `test_random_mesh` builds its own mesh instead of borrowing one (use-after-free under ASan).

### Item R5 — plan re-verification pass
- Added explicit 1x1/2x2 tiny-mesh solver tests (unpinned → -2 with pos=seed; pinned 1x1 lands exactly on target; 2x2 finite) in `test_mesh.c`; green on plain + ASan builds.
- Re-ran full gates: 6/6 suites on both builds; `test-required` coverage 10,904,552 px / 0 uncovered / 1.84% mean read area.

## Final status
- 6/6 meson suites green on both the plain build (`build/`) and the ASan+UBSan build (`build-asan/`): homography, mesh, warp, preview, geg-op, required.
- `test-required`: coverage 10,904,552 px, **0 uncovered**, mean read area 1.84% of source (16 ROIs).
- Python: 12/12 pure tests pass; `py_compile` clean for `perspective-warp.py` + tests.
- Round-2 fixes landed: dense source-region ROI with per-cell-clamped Newton inversion, tile render diff < 1e-6, malformed-JSON identity fallback silent on stderr, solver contract (-1/-2, pos=seed on singular), ctypes loader + ARGB32 preview.

## Round 3 — GEGL op tight source reads (plan items 1–6)

### Item 1 — tight source reads in the GEGL op
- `get_required_for_output` now uses `pw_mesh_cols/rows(m)` instead of the zeroed
  `WarpGrid g` fields left by `warp_grid_free(&g)`, and reuses the cached solve via
  `mesh_view_for` rather than re-parsing/re-solving on every call.
- New red→green test in `tests/test_gegl_op.c`: real GEGL graph
  (`gegl:buffer-source` → `custom:perspective-warp`), small ROIs (64×64 and 17×13 at
  several positions) blitted via `gegl_node_blit_buffer` and compared pixel-exactly
  (< 1e-6) against a whole-image reference render; plus a vtable check that the
  reported source region covers tile + 1-px bilinear halo and stays local.
  The vtable assertion fails on the old code (region == output_roi exactly).

### Verification
- 6/6 suites green on plain build and ASan+UBSan build; `test-required` coverage
  10,904,552 px / 0 uncovered / 1.84% mean read area on both builds.
- Python: 12/12 pure tests, `py_compile` clean.

## Round 4 — preview pixel convention (plan item 5 red → green)

### Item 5 — ARGB32 convention + Python pixel loop removal
- `pw_render_preview` wrote 0xRRGGBBAA non-premultiplied; now writes cairo's native
  order, bytes B,G,R,A per pixel == little-endian uint32 0xAARRGGBB with premultiplied
  alpha ((1,0,0,1) -> 0xFFFF0000, (1,0,0,0.5) -> 0x80800000, (0,1,0,1) -> 0xFF00FF00).
- `tests/test_preview.c`: new exact-value test for the convention; `check_matches_rows`
  decodes the new order and premultiplies the row reference.
- Python: `NativeMesh.render_preview` takes float [0,1] RGBA directly (no /255);
  `_refresh_preview` pulls layer pixels via `Gegl.Buffer.get(rect, scale,
  "R'G'B'A float", Gegl.AbyssPolicy.CLAMP)` into a cached float array keyed by
  (drawable, preview size) — dragging only calls render_preview; long side ~384 while
  dragging, re-rendered at 1024 on release; failures print the traceback once instead
  of being swallowed. The per-pixel Python cairo loop is gone.
- New pure-Python test: red/green/blue/alpha solid sources through the real core match
  exact cairo byte order (B,G,R,A little-endian).

### Final verification
- 6/6 suites green on plain build and ASan+UBSan build; coverage 10,904,552 px /
  0 uncovered / 1.84% mean read area; Python 13/13 pure tests, `py_compile` clean.

## Round 5 — quads v2 JSON + core ABI 4

### Item Q1 — v2 JSON format and the GEGL op
- New op input: `{"v":2,"verts":[[sx,sy,dx,dy],...],"quads":[[a,b,c,d],...]}` with
  shared verts; quads ordered TL,TR,BR,BL; later quads paint over earlier ones.
  v1 `grid_json` mesh rendering kept intact; `is_v2()` (presence of `"quads"`)
  routes the parse before the mesh path in `process()`.
- Fixed `parse_v2_quads()`: number parsing now skips commas between numbers
  (previously every v2 test only passed via the fallback path).

### Item Q2 — piecewise quad warp core (ABI 4)
- New core API: `PwQuad`, `pw_quad_prepare()` (per-quad homography + signed
  distance), `pw_quads_warp_row()` (composited in order, AA band c = 0.5+sd,
  identity outside all quads), `pw_quads_required_source()`,
  `pw_quads_render_preview()`. `pw_core_abi()` bumped to 5.

### Item Q3 — required-region hardening (two real OOB bugs found by ASan)
- `pw_required_source`/`pw_quads_required_source`: returned a 1×1 rect when no
  quad touched the ROI; now always unions the ROI itself with the bboxes of
  every quad whose source bbox overlaps the dilated ROI. The op's
  `get_required_for_output` falls back to the full input extent when the
  reported region cannot cover tile + bilinear halo.
- `pw_warp_row`/`sample_bil_off`: clamp used `bh = src_h - by + 1`, letting a
  bilinear tap read row H of the packed scratch (heap-buffer-overflow at the
  allocation end; SIGSEGV under ASan for v2 identity with 64×64 tiles). Now
  `src_h - by`, symmetric with the x clamp.

### Red → green this round
- test-quads: v2 core quad warp (was failing on comma parsing + bowtie).
- test-gegl-op v2 suite: identity, tiled-graph, bowtie (self-intersecting
  quad `[3,5,2,4]` skipped with neighbours kept), bad-quads fallback. The
  bowtie JSON originally described a trapezoid (`[3,2,5,4]`) and "passed";
  the true bowtie exposed the last parser bug (max diff 34.5 → 0).

### Verification
- 7/7 meson suites green on both the plain build (`build/`) and the
  ASan+UBSan build (`build-asan/`); geg-op v2 tile test pixel-exact (< 1e-6).
