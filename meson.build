project('perspective-warp', 'c',
  version: '0.1.0',
  default_options: ['c_std=gnu17', 'warning_level=2', 'buildtype=debugoptimized'])

# ---- Core warp library (pure C, no GEGL): used by the GEGL op and by tests.
inc_perspective = include_directories('src')

pkg_m      = meson.get_compiler('c').find_library('m', required: true)

lib_perspective = static_library('perspective-core',
  'src/perspective_core.c',
  include_directories: inc_perspective,
  dependencies: [pkg_m])

lib_perspective_dep = declare_dependency(
  link_with: lib_perspective,
  dependencies: [pkg_m],
  include_directories: inc_perspective)

# Shared variant of the core for the Python dialog (ctypes); exports
# pw_* symbols with default visibility and carries the ABI check.
lib_perspective_shared = library('perspective-core',
  'src/perspective_core.c',
  include_directories: inc_perspective,
  dependencies: [pkg_m],
  gnu_symbol_visibility: 'default',
  install: true)

pkg_gegl   = dependency('gegl-0.4')
pkg_glib   = dependency('glib-2.0')

# ---- GEGL operation (layer effect).
# The op is compiled as a shared module; meson handles symbol visibility.
shared_module('perspective-warp-op',
  'gegl/perspective-warp.c',
  include_directories: inc_perspective,
  dependencies: [lib_perspective_dep, pkg_gegl, pkg_glib, pkg_m],
  gnu_symbol_visibility: 'hidden',
  # GEGL's own system header (gegl-op.h) trips -Wall/-Wextra cast and
  # unused-parameter warnings; suppress them for this target only.
  c_args: ['-I' + meson.current_source_dir() / 'gegl',
           '-Wno-cast-function-type', '-Wno-unused-parameter'],
  install: true)

# ---- Install layout for GIMP 3.2 (Linux).
install_headers('src/perspective_core.h', subdir: 'perspective-warp')

subdir('tests')