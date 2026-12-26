#!/usr/bin/env bash
# Compute the version of the Debian package: YY.MM.NNNN
#   YY.MM : current year and month
#   NNNN  : number of commits in the repository
# Output: 26.12.0224
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

YYMM="$(date +%y.%m)"

NN=0
if [ -e "${ROOT}/.git" ] && command -v git >/dev/null 2>&1; then
    # A shallow clone does not have all the commits.
    if [ "$(git -C "${ROOT}" rev-parse --is-shallow-repository 2>/dev/null)" = "true" ]; then
        echo "ERROR: shallow clone, cannot count the commits (run git fetch --unshallow)" >&2
        exit 1
    fi
    NN="$(git -C "${ROOT}" rev-list HEAD --count 2>/dev/null || echo 0)"
    if [ "${NN}" -eq 0 ]; then
        echo "ERROR: no commits found" >&2
        exit 1
    fi
else
    echo "ERROR: git or the git history is missing" >&2
    exit 1
fi

printf '%s.%04d\n' "${YYMM}" "${NN:-0}"
