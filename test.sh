#!/bin/sh
set -eu
cd "$(dirname "$0")"
if [ -z "${PYTHON:-}" ]; then
    PYTHON=python3
    if [ -x .venv/bin/python ]; then PYTHON=.venv/bin/python; fi
fi
"$PYTHON" -X utf8 -B verify.py
if [ "${1:-}" = "--arm" ]; then
    shift
    "$PYTHON" -X utf8 -B firmware/build.py "$@"
fi
