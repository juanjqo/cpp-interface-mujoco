#!/bin/bash
# Builds the web page in build/site: the guides with Sphinx, the API reference with Doxygen in build/site/api, and the live examples
# in build/site/live.
# It needs Python 3 with venv, and Doxygen: set DOXYGEN to use one that is not in the PATH.
# The warnings are errors, as in the workflow that publishes it (.github/workflows/doxygen-pages.yml).
set -e
cd "$(dirname "$0")/.."

VENV=build/docs-venv
[ -x "$VENV/bin/python" ] || python3 -m venv "$VENV"
"$VENV/bin/pip" install --quiet -r docs/requirements.txt

"$VENV/bin/sphinx-build" -W --keep-going -d build/site-doctrees docs build/site

# The pages with a simulation that runs in the browser
mkdir -p build/site/live
cp docs/live/*.{html,css,js,xml,bin,txt} build/site/live
cp -r docs/live/solar_system build/site/live
docs/live/get_packages.sh build/site/live/vendor

PROJECT_VERSION="$(sed -nE 's/^ *VERSION ([0-9.]+)$/\1/p' CMakeLists.txt)"
[ -n "$PROJECT_VERSION" ] || { echo "The version was not found in CMakeLists.txt" >&2; exit 1; }
export PROJECT_VERSION
( cat Doxyfile; echo "WARN_AS_ERROR = FAIL_ON_WARNINGS" ) | "${DOXYGEN:-doxygen}" -

echo "Open build/site/index.html"
