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

# The header of the pages is that of this version of Doxygen, with the scripts of the theme
HEADER=build/doxygen_header.html
"${DOXYGEN:-doxygen}" -w html "$HEADER" build/doxygen_footer.html build/doxygen_style.css
SCRIPTS=""
for script in doxygen-awesome-darkmode-toggle doxygen-awesome-fragment-copy-button doxygen-awesome-paragraph-link custom; do
    SCRIPTS+="<script src=\"\$relpath^$script.js\"></script>"
done
sed -i "s|</head>|$SCRIPTS</head>|" "$HEADER"
grep -q "custom.js" "$HEADER" || { echo "The scripts were not added to $HEADER" >&2; exit 1; }

( cat Doxyfile; echo "HTML_HEADER = $HEADER"; echo "WARN_AS_ERROR = FAIL_ON_WARNINGS" ) | "${DOXYGEN:-doxygen}" -

echo "Open build/site/index.html"
