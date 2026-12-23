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

test_view = executable('test-view', 'test_view.c',
  dependencies: [lib_perspective_dep],
  include_directories: inc_perspective)

test_vacate = executable('test-vacate', 'test_vacate.c',
  dependencies: [lib_perspective_dep],
  include_directories: inc_perspective)

# The GEGL render test uses POSIX pipes (unistd.h): not built on Windows.
have_gegl_test = host_machine.system() != 'windows'
if have_gegl_test
  test_gegl = executable('test-gegl-op',
    ['test_gegl_op.c', '../gegl/perspective-warp.c', '../src/perspective_core.c'],
    dependencies: [lib_perspective_dep, pkg_gegl, pkg_glib],
    include_directories: inc_perspective,
    # Same GEGL system-header warning suppression as the op module.
    c_args: ['-I' + meson.current_source_dir() / '..' / 'gegl',
             '-Wno-cast-function-type', '-Wno-unused-parameter'])
endif

test('homography', test_homography)
test('mesh', test_mesh)
test('warp', test_warp)
test('required', test_required, timeout: 300)
test('quads', test_quads, timeout: 300)
test('view', test_view, timeout: 300)
test('vacate', test_vacate)
test('preview', test_preview)
# GEGL's runtime (module cache, gobject type registration) intentionally
# keeps allocations alive past exit; leak detection would flag them.
# gegl_init() would otherwise load the perspective-warp.so you installed in
# ~/.local/share/gegl-0.4/plug-ins/, which registers the same GType as the op
# compiled into this test ("cannot register existing type"). Point GEGL at
# an empty user data dir (XDG_DATA_HOME). Do NOT set GEGL_PATH: it replaces
# GEGL's default op directory, so gegl:nop etc. would not load.
if have_gegl_test
  gegl_iso = meson.current_build_dir() / 'gegl-isolated'
  test('gegl-op', test_gegl,
    env: {'ASAN_OPTIONS': 'detect_leaks=0',
          'XDG_DATA_HOME': gegl_iso / 'xdg'})
endif
# Python editor tests (pure-Python model + the real native core). They replace
# the old test_perspective_warp.py. PW_LIB / PW_PLUGIN tell the test where the
# built perspective-warp.so and perspective-warp.py are.
py = find_program('python3', required: false)
if py.found()
  test('python-editor', py,
    args: [files('test_pw_fixes.py')],
    depends: [pw_module],
    env: {'PW_LIB': pw_module.full_path(),
          'PW_PLUGIN': meson.project_source_root() / 'perspective-warp.py'})
endif
