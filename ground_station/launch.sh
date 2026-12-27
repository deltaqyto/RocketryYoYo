#!/usr/bin/env bash

# Set PYTHON to use an interpreter other than the one in .venv.

# Launch the YoYo ground station:
# FastAPI backend on http://127.0.0.1:8383
# Vite dev server on http://127.0.0.1:5173

set -euo pipefail
cd "$(dirname "$0")"

if [ -z "${PYTHON:-}" ]; then
    # venv puts the interpreter in Scripts/ on Windows and bin/ elsewhere
    if [ -x .venv/Scripts/python.exe ]; then
        PYTHON=.venv/Scripts/python.exe
    elif [ -x .venv/bin/python ]; then
        PYTHON=.venv/bin/python
    else
        echo "The ground station Python environment was not found in .venv - run tools/install.sh first." >&2
        exit 1
    fi
fi

if ! command -v npm >/dev/null 2>&1; then
    echo "npm not found on PATH - install Node.js first." >&2
    exit 1
fi

if [ ! -d webui/node_modules ]; then
    echo "Installing dependencies..."
    (cd webui && npm install)
fi

# Stopped when this script exits
"$PYTHON" -m yoyo_ground &
backend_pid=$!
trap 'kill "$backend_pid" 2>/dev/null || true' EXIT

cd webui

echo "Starting Vite dev server on http://127.0.0.1:5173 ..."
npm run dev
