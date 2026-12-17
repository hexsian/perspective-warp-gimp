test_homography = executable('test-homography', 'test_homography.c',
  dependencies: [lib_perspective_dep],
  include_directories: inc_perspective)

test_mesh = executable('test-mesh', 'test_mesh.c',
  dependencies: [lib_perspective_dep],
  include_directories: inc_perspective)

test_warp = executable('test-warp', 'test_warp.c',
  dependencies: [lib_perspective_dep],
  include_directories: inc_perspective)

test_preview = executable('test-preview', 'test_preview.c',
  dependencies: [lib_perspective_dep],
  include_directories: inc_perspective)

test_required = executable('test-required', 'test_required.c',
  dependencies: [lib_perspective_dep],
  include_directories: inc_perspective)

test_quads = executable('test-quads', 'test_quads.c',
  dependencies: [lib_perspective_dep],
  include_directories: inc_perspective)

test_gegl = executable('test-gegl-op',
  ['test_gegl_op.c', '../gegl/perspective-warp.c', '../src/perspective_core.c'],
  dependencies: [lib_perspective_dep, pkg_gegl, pkg_glib],
  include_directories: inc_perspective,
  # Same GEGL system-header warning suppression as the op module.
  c_args: ['-I' + meson.current_source_dir() / '..' / 'gegl',
           '-Wno-cast-function-type', '-Wno-unused-parameter'])

test('homography', test_homography)
test('mesh', test_mesh)
test('warp', test_warp)
test('required', test_required, timeout: 300)
test('quads', test_quads, timeout: 300)
test('preview', test_preview)
# GEGL's runtime (module cache, gobject type registration) intentionally
# keeps allocations alive past exit; leak detection would flag them.
test('gegl-op', test_gegl, env: {'ASAN_OPTIONS': 'detect_leaks=0'})