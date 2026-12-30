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
