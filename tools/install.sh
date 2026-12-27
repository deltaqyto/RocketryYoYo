#!/usr/bin/env bash
# Installs what the ground station launch scripts need on Linux/macOS
set -euo pipefail
cd "$(dirname "$0")/.."

fail() {
    echo "ERROR: $1" >&2
    exit 1
}

echo "==> Python"
PYTHON=""
for candidate in python3 python; do
    if command -v "$candidate" >/dev/null 2>&1; then
        PYTHON="$candidate"
        break
    fi
done
if [ -z "$PYTHON" ]; then
    fail "Python not found - install Python 3 (for example 'sudo apt install python3 python3-venv' or 'brew install python'), then run this script again."
fi
echo "    OK  $(command -v "$PYTHON")"

echo "==> Ground station Python environment"
VENV_PYTHON=""
# The venv puts the interpreter in Scripts/ on Windows and bin/ elsewhere
if [ -x ground_station/.venv/Scripts/python.exe ]; then
    VENV_PYTHON=ground_station/.venv/Scripts/python.exe
elif [ -x ground_station/.venv/bin/python ]; then
    VENV_PYTHON=ground_station/.venv/bin/python
fi
if [ -z "$VENV_PYTHON" ]; then
    "$PYTHON" -m venv ground_station/.venv
    if [ -x ground_station/.venv/Scripts/python.exe ]; then
        VENV_PYTHON=ground_station/.venv/Scripts/python.exe
    elif [ -x ground_station/.venv/bin/python ]; then
        VENV_PYTHON=ground_station/.venv/bin/python
    else
        fail "The Python environment could not be created in ground_station/.venv."
    fi
fi
"$VENV_PYTHON" -m pip install --disable-pip-version-check -r ground_station/requirements.txt
echo "    OK  ground_station/.venv"

echo "==> Node.js"
if ! command -v npm >/dev/null 2>&1; then
    fail "npm not found - install Node.js (for example 'sudo apt install nodejs npm', 'brew install node', or from https://nodejs.org/), then run this script again."
fi
echo "    OK  $(command -v npm)"

echo "==> Ground station web interface packages"
if [ ! -d ground_station/webui/node_modules ]; then
    (cd ground_station/webui && npm install)
fi
echo "    OK  ground_station/webui"

echo ""
echo "Everything is installed. Run ground_station/launch.sh to start the ground station."
