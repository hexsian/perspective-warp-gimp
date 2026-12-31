project('perspective-warp', 'c',
  version: '0.1.0',
  default_options: ['c_std=gnu17', 'warning_level=2', 'buildtype=debugoptimized'])

# ---- Core warp library (pure C, no GEGL). Static only: it is linked into the
# GEGL op below and used directly by the C tests. It is NOT installed.
inc_perspective = include_directories('src')

pkg_m = meson.get_compiler('c').find_library('m', required: true)
# The editor preview is multi-threaded: pthreads here, the system thread pool
# on Windows (no library needed).
pkg_threads = dependency('threads')

# The core does all the pixel work: always optimise it for speed, whatever the
# build type. These flags do not change the output (no -ffast-math).
core_c_args = meson.get_compiler('c').get_supported_arguments(
  '-fno-math-errno', '-fno-trapping-math')

lib_perspective = static_library('perspective-core',
  'src/perspective_core.c',
  include_directories: inc_perspective,
  dependencies: [pkg_m, pkg_threads],
  c_args: core_c_args,
  override_options: ['optimization=3'],
  pic: true)

lib_perspective_dep = declare_dependency(
  link_with: lib_perspective,
  dependencies: [pkg_m, pkg_threads],
  include_directories: inc_perspective)

pkg_gegl = dependency('gegl-0.4')
pkg_glib = dependency('glib-2.0')

# ---- Filter-dialog watcher (optional, needs GTK 3): clicking the filter in the
# layer's fx list opens the editor instead of GIMP's generic options dialog.
pkg_gtk = dependency('gtk+-3.0', required: false)
watch_c_args = []
watch_link_args = []
if pkg_gtk.found()
  watch_c_args += '-DPW_HAVE_GTK'
  if host_machine.system() != 'windows'
    # never unmap the module: a GTK signal hook points into its code
    watch_link_args += meson.get_compiler('c').get_supported_link_arguments(
      '-Wl,-z,nodelete')
  endif
else
  message('gtk+-3.0 not found: building without the filter-dialog watcher')
endif

# GEGL loads ops with global symbol binding: keep our own calls bound to our
# own code even if another warp module exports a function of the same name.
if host_machine.system() != 'windows'
  watch_link_args += meson.get_compiler('c').get_supported_link_arguments(
    '-Wl,-Bsymbolic-functions')
endif

# ---- ONE shared object: perspective-warp.so
# It is the GEGL operation (layer effect) AND carries the native core, whose
# pw_* functions are exported (PW_EXPORT = default visibility), so the Python
# dialog loads this very same file through ctypes for its live preview.
# link_whole keeps every core symbol even if the op does not reference it.
pw_module = shared_module('perspective-warp',
  'gegl/perspective-warp.c',
  include_directories: inc_perspective,
  dependencies: [pkg_gegl, pkg_glib, pkg_gtk, pkg_m, pkg_threads],
  link_args: watch_link_args,
  link_whole: lib_perspective,
  name_prefix: '',
  gnu_symbol_visibility: 'default',
  # GEGL's own system header (gegl-op.h) trips -Wall/-Wextra cast and
  # unused-parameter warnings; suppress them for this target only.
  c_args: ['-I' + meson.current_source_dir() / 'gegl',
           '-Wno-cast-function-type', '-Wno-unused-parameter'] + watch_c_args,
  install: true,
  install_dir: get_option('libdir') / 'gegl-0.4')

install_headers('src/perspective_core.h', subdir: 'perspective-warp')

subdir('tests')
