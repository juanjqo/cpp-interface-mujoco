#!/bin/bash
# Gets the two packages that the live pages use, from npm: MuJoCo for the browser, and three.js.
#
#   docs/live/get_packages.sh <folder of the site>/live/vendor
#
# Their versions are fixed, and the files are only used if they are the expected ones (their SHA-512 is that of the registry of npm).
# They are kept in build/live-packages, so they are downloaded only once.
set -e
VENDOR="${1:?Usage: get_packages.sh <folder>}"
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
PACKAGES="$ROOT/build/live-packages"

MUJOCO=mujoco-4.2.0
MUJOCO_SHA512=qNtsCHBSppTgkiOwdowduAUfDvF5witRrKwTle3HAT2NI1+tpjFdRc/VuWaZzplfSUDvZ1mmiPfj28xZk/Jy3A==
THREE=three-0.188.0
THREE_SHA512=GaivmqgAanchd5Jcw3qV2BY6HwWjkJsYDIuG7MHFNAiVFqrJJjgUtZR+wfCNNIfoWb7pFGcI5nywzfeyvCamYg==

get() {  # <file> <address> <sha512>
    [ -f "$PACKAGES/$1" ] || curl -fsSL --retry 5 --retry-all-errors -o "$PACKAGES/$1.part" "$2"
    [ ! -f "$PACKAGES/$1.part" ] || mv "$PACKAGES/$1.part" "$PACKAGES/$1"
    if [ "$(openssl dgst -sha512 -binary "$PACKAGES/$1" | openssl base64 -A)" != "$3" ]; then
        rm "$PACKAGES/$1"
        echo "$1 is not the expected file: it was deleted" >&2
        exit 1
    fi
}

copy() {  # <file> <folder> <files of the package>...
    mkdir -p "$2"
    tar -xzf "$PACKAGES/$1" -C "$2" --strip-components="$(tr -cd / <<< "$3" | wc -c)" "${@:3}"
}

# The scenes should do the same as in the library
LIBRARY="$(sed -nE 's/^set\(MUJOCO_VERSION "([0-9.]+)"\)$/\1/p' "$ROOT/dependencies.cmake")"
if [ "$MUJOCO" != "mujoco-$LIBRARY" ]; then
    echo "The library uses MuJoCo $LIBRARY, and the live pages $MUJOCO: change its version and its SHA-512 in $0" >&2
    exit 1
fi

mkdir -p "$PACKAGES" "$VENDOR"
get "$MUJOCO.tgz" "https://registry.npmjs.org/@mujoco/mujoco/-/$MUJOCO.tgz" "$MUJOCO_SHA512"
get "$THREE.tgz" "https://registry.npmjs.org/three/-/$THREE.tgz" "$THREE_SHA512"
copy "$MUJOCO.tgz" "$VENDOR/mujoco" package/mujoco.js package/mujoco.wasm
copy "$THREE.tgz" "$VENDOR/three" package/build/three.module.js package/build/three.core.js
copy "$THREE.tgz" "$VENDOR/three/addons/controls" package/examples/jsm/controls/OrbitControls.js
