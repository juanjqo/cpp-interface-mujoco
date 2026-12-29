#!/bin/bash
# Builds the web page in build/site: the guides with Sphinx, and the API reference with Doxygen in build/site/api.
# It needs Python 3, and Doxygen: set DOXYGEN to use one that is not in the PATH.
set -e
cd "$(dirname "$0")/.."

VENV=build/docs-venv
[ -x "$VENV/bin/python" ] || python3 -m venv "$VENV"
"$VENV/bin/pip" install --quiet -r docs/requirements.txt

"$VENV/bin/sphinx-build" -W --keep-going -d build/site-doctrees docs build/site

PROJECT_VERSION="$(sed -nE 's/^ *VERSION ([0-9.]+)$/\1/p' CMakeLists.txt)"
export PROJECT_VERSION
( cat docs/doxygen/Doxyfile; echo "WARN_AS_ERROR = FAIL_ON_WARNINGS" ) | "${DOXYGEN:-doxygen}" -

echo "Open build/site/index.html"
