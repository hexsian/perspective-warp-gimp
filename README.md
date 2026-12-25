# Perspective Warp for GIMP 3.2

Perspective Warp as a non-destructive GIMP filter. Draw quads over the planes of an image, then drag their corners to change the perspective.

* **Layer effect**: a GEGL operation, `custom:perspective-warp`, so the warp stays editable in the layer's **fx** list.
* **Interactive editor**: a Python (GTK 3) window with a live preview.
* **Native core**: written in C, with a multi-threaded preview (OpenMP on Linux, the system thread pool on Windows). One shared library serves both the GEGL operation and the editor.

## Demo


https://github.com/user-attachments/assets/33a6cdd4-07ee-4987-b8cb-289a257e9be9


## How it works

1. **Layout**: draw one quad over each plane. Quads can share corners and edges.
2. **Warp**: drag corners, edges or whole quads. Each quad is mapped with its own homography.
3. **OK**: the result is applied to the layer as a filter. Where quads overlap, later quads are drawn on top.

## Features

* Auto-merge of nearby corners, and edge snapping (distance adjustable from 2 to 40 screen pixels)
* One-click straightening of near-vertical and near-horizontal sides, and Shift+click side locks
* Auto-expand: grows the layer so the warped result is not cut off
* Modal 3-D rotation (roll and trackball) with axis constraints and typed angles
* Navigation gizmo
* Preview of the layers above and below (off, nearest or composite), with an opacity slider
* Re-editing from the fx list
* Undo and redo

## Requirements

* GIMP 3.2 with Python plug-in support (PyGObject and pycairo)
* Meson, Ninja and a C compiler
* Development files for GEGL 0.4 and GLib
* GTK 3 development files (optional, needed for [re-editing from the fx list](#re-editing-from-the-fx-list))
* OpenMP (optional, Linux; without it the preview uses one core). Windows does not need it.

On Arch or CachyOS:

```sh
sudo pacman -S --needed base-devel meson ninja gegl gtk3 python-gobject python-cairo
```

## Install from a release zip

Close GIMP, extract the zip for your system and run the installer:

* **Linux:** `./install.sh` (remove with `./install.sh --uninstall`)
* **Windows:** double-click `install.bat` (remove with `install.bat -Action uninstall`)

## Build

```sh
meson setup build
ninja -C build
```

## Install (Linux)

GEGL operation:

```sh
mkdir -p ~/.local/share/gegl-0.4/plug-ins
cp build/perspective-warp.so ~/.local/share/gegl-0.4/plug-ins/
```

Python plug-in. The folder name must match the script name:

```sh
PLUGINS=~/.config/GIMP/3.2/plug-ins
mkdir -p "$PLUGINS/perspective-warp"
cp perspective-warp.py "$PLUGINS/perspective-warp/"
chmod +x "$PLUGINS/perspective-warp/perspective-warp.py"
```

Restart GIMP, then open **Filters → Deform → Perspective Warp...**

Always update the `.so` and the `.py` together.

### Windows

Build in the MSYS2 **UCRT64** shell:

```sh
pacman -S --needed mingw-w64-ucrt-x86_64-{gcc,meson,ninja,pkgconf,gegl,gtk3}
meson setup build
ninja -C build
```

The build produces `perspective-warp.dll`. OpenMP is turned off on Windows, because GIMP for Windows does not ship `libgomp-1.dll`; the preview is multi-threaded through the Windows thread pool instead. Close GIMP before replacing the DLL. It goes in `%LOCALAPPDATA%\gegl-0.4\plug-ins\`, and the script goes in your GIMP `plug-ins\perspective-warp\` folder. The Windows build has been tested.

## Controls

### Both modes

| Action | Control |
|---|---|
| Layout / Warp mode | `L` / `W` |
| Pan vertically / horizontally | Wheel / `Shift` + wheel |
| Pan freely | Middle-drag or right-drag |
| Zoom at the pointer | `Ctrl` + wheel |
| Undo / redo | `Ctrl+Z` / `Ctrl+Y` |
| Delete the selected quad | `Delete` or `Backspace` |
| Cancel the current drag | `Esc` |

### Layout mode

| Action | Control |
|---|---|
| Draw a quad | Drag on empty space |
| Select a quad | Click it |
| Move a corner or a side | Drag it |
| Lengthen or shorten a plane along its vanishing lines | Hold `Shift` while dragging a side |

### Warp mode

| Action | Control |
|---|---|
| Move a corner, side or quad | Drag it |
| Straighten vertical / horizontal / both | `\|\|\|` / `≡` / `#` buttons |
| Straighten one side and keep it straight (click again to release) | `Shift` + click the side |
| Move the whole warp | `Alt` + drag |
| Free rotation of the whole warp | `Ctrl` + drag a corner |
| Lock moves to the plane perpendicular to an axis | `Shift+X` / `Shift+Y` / `Shift+Z` (lasts for one move) |
| Snap the view to an axis | Click a ball on the gizmo |
| Rotate with the gizmo | Drag the gizmo |

Some window managers, including some Linux compositors, use `Alt` + drag to move windows. If so, change that shortcut in your window manager.

### Rotating (Warp mode)

Press `R` to start rotating in the screen plane (roll). Press `R` again to switch to trackball, and again to go back to roll. Move the pointer to rotate.

| Action | Control |
|---|---|
| Rotate about an axis | `X`, `Y`, `Z` (press again for the warp's own axis, a third time to release) |
| Trackball without one axis | `Shift+X`, `Shift+Y`, `Shift+Z` |
| Type an exact angle | Digits, `.`, `-`, `Backspace` |
| Turn in 5° steps (1° with `Shift`) | Arrow keys or wheel |
| Confirm | `Enter` or click |
| Cancel | `Esc` or right-click |

## Re-editing from the fx list

GIMP normally opens a generic dialog when you click a GEGL filter in a layer's fx list. This plug-in replaces that dialog with its own editor:

* The GEGL library detects the "Perspective Warp" dialog, hides it and writes a trigger file to the temp folder.
* A background procedure, `plug-in-perspective-warp-watcher`, opens the editor for the image, layer and filter you clicked.
* The hidden dialog is closed as soon as the editor has drawn its first frame.

This needs GTK 3 at build time. Without it the plug-in still works from the menu. It relies on GIMP's GTK widgets, so a future GIMP release may break it. It works alongside the Mesh Warp and Puppet Warp watchers.

To check that a build includes it:

```sh
nm -D build/perspective-warp.so | grep gtk_
```

## Environment variables

| Variable | Effect |
|---|---|
| `PSW_WATCH=0` | Turn off the watcher |
| `PSW_WATCH=2` | Watcher dry run: the generic dialog stays open |
| `PSW_DEBUG=1` | Log `[psw-watch]` and `[psw-py]` lines (start GIMP from a terminal) |
| `PSW_WATCH_PREWARM=0` | Do not load GTK in the background at startup |
| `PERSPECTIVE_WARP_DEBUG=1` | Log each new warp document read by the GEGL operation |
| `PERSPECTIVE_WARP_LIB` | Extra folders to search for the native library |

## Tests

```sh
meson test -C build
```

## Troubleshooting

| Problem | What to check |
|---|---|
| Menu entry missing | The script is executable and sits in a folder with the same name. |
| "native core unavailable" or "operation is not loaded" | `perspective-warp.so` is in the GEGL plug-ins folder. Restart GIMP. |
| Clicking the filter opens GIMP's dialog | GTK 3 was found at build time, `PSW_WATCH` is not `0`, and GIMP was restarted. Run with `PSW_DEBUG=1`. |
