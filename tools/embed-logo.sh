#!/usr/bin/env bash
# Draws the logo (docs/images/logo.svg and logo_small.svg) as the pixels that CMakeLists.txt embeds in
# the library: resources/logo_192.rgba and logo_32.rgba (rows from top to bottom, 4 bytes per pixel),
# and as docs/images/logo.png. Run it after changing the logo. It needs Inkscape and ImageMagick.
set -euo pipefail
cd "$(dirname "$0")/.."
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

draw() {  # <svg> <size> <png>
    inkscape "$1" -w "$2" -h "$2" -o "$3" 2> /dev/null
}

draw docs/images/logo.svg 512 docs/images/logo.png
draw docs/images/logo.svg 192 "$tmp/192.png"
draw docs/images/logo_small.svg 32 "$tmp/32.png"
for size in 192 32; do
    convert "$tmp/$size.png" -depth 8 "rgba:resources/logo_$size.rgba"
done
