#!/bin/sh
# Build the library with build.sh, and install it:
#
#   ./install.sh            # in the folder of the system (/usr/local on Linux and macOS)
#   ./install.sh --test     # only if all the tests pass
#   ./install.sh --help
#
# It asks for the password of sudo only if the folder needs it, and nothing is built as root. All the options are for build.sh, which
# keeps those of CMake for the next time. For example, to install it in a folder of your own, without sudo:
#
#   ./install.sh -DCMAKE_INSTALL_PREFIX="$HOME/opt"
#
# It works on Linux and macOS, and on Windows in Git Bash with a folder of your own (see docs/installation.md#windows).
set -eu

for option do
    case $option in
        -h | --help) sed -n '2,/^set/s/^# \{0,1\}//p' "$0"; exit 0 ;;
    esac
done

if [ "$(id -u)" = 0 ] && [ -n "${SUDO_USER:-}" ]; then
    echo "Run it without sudo: it asks for the password when it is needed. Otherwise, the folder build would be of root" >&2
    exit 1
fi

cd "$(dirname "$0")"
./build.sh "$@"

cached() { sed -n "s/^$1:[A-Z]*=//p" build/CMakeCache.txt; }
prefix=$(cached CMAKE_INSTALL_PREFIX)

# Whether this user can write in a folder, or make it
writable() {
    folder=$1
    while [ ! -e "$folder" ] && [ "$folder" != "$(dirname "$folder")" ]; do
        folder=$(dirname "$folder")
    done
    [ -w "$folder" ]
}
as_root=
for folder in "$prefix" "$prefix/bin" "$prefix/include" "$prefix/lib" "$prefix/share"; do
    writable "$folder" || as_root=sudo
done
if [ -n "$as_root" ] && ! command -v sudo >/dev/null; then
    echo "You cannot write in $prefix. Choose another folder: ./install.sh -DCMAKE_INSTALL_PREFIX=<folder>" >&2
    exit 1
fi

echo
echo "Installing in $prefix${as_root:+, with sudo}"
[ -w build/install_manifest.txt ] || rm -f build/install_manifest.txt  # of root, if it was installed with sudo before
$as_root "$(command -v cmake)" --install build --config Release  # the whole path: sudo may not find it
if [ "$(uname -s)" = Linux ] && { [ -n "$as_root" ] || [ "$(id -u)" = 0 ]; }; then
    $as_root ldconfig  # so that the programs find the library
fi

echo
echo "mujoco_stage $(cached CMAKE_PROJECT_VERSION) is installed in $prefix"

# On Linux, the desktop prefers the files of the user to those of the system. So an old copy there, e.g., of the icon (see
# docs/installation.md), hides the one that was just installed. This tells which ones are old, and what to do: it changes nothing
warn_old_copies() {
    user_data=${XDG_DATA_HOME:-$HOME/.local/share}
    # Whether the desktop reads the folder of the installation. Otherwise, the copies are needed
    case ":$(echo "${XDG_DATA_DIRS:-/usr/local/share:/usr/share}" | sed 's|/*:|:|g; s|/*$||'):" in
        *":$prefix/share:"*) is_read=1 ;;
        *) is_read= ;;
    esac
    commands=
    list=
    for file in icons/hicolor/512x512/apps/mujoco_stage.png icons/hicolor/scalable/apps/mujoco_stage.svg \
                applications/mujoco_stage.desktop applications/mujoco_stage_editor.desktop mime/packages/mujoco_stage_editor.xml; do
        copy=$user_data/$file
        installed=$prefix/share/$file
        [ -f "$copy" ] || continue
        if [ ! -f "$installed" ]; then
            case $file in *.svg) ;; *) continue ;; esac  # the logo is not an SVG any more
        elif cmp -s "$copy" "$installed"; then
            continue
        fi
        list="$list
  $copy"
        if [ -n "$is_read" ] || [ ! -f "$installed" ]; then
            commands="$commands
  rm \"$copy\""
        else
            commands="$commands
  install -m644 \"$installed\" \"$copy\""
        fi
    done
    [ -n "$list" ] || return 0
    case $list in *icons/*) commands="$commands
  touch \"$user_data/icons/hicolor\"   # so that the desktop reads the icons again" ;; esac
    case $list in *mime/*) commands="$commands
  update-mime-database \"$user_data/mime\"" ;; esac
    case $list in *applications/*) commands="$commands
  update-desktop-database \"$user_data/applications\"" ;; esac
    echo
    echo "Warning: your user folder has old copies of these files, and the desktop uses them instead of the new ones (e.g., the old icon):"
    echo "$list" | sed 1d
    echo
    if [ -n "$is_read" ]; then
        echo "They are not needed. To remove them:"
    else
        echo "The desktop does not look in $prefix/share, so they are needed. To update them:"
    fi
    echo
    echo "$commands" | sed 1d
    echo
    echo "Then open the editor again. If the dock still has the old icon, log out and log in."
}
if [ "$(uname -s)" = Linux ] && command -v cmp >/dev/null; then
    warn_old_copies
fi
