#!/bin/bash
# Double-click on macOS: starts the XLeRobot dashboard in the foreground.
# Pass extra args in a terminal, e.g. ./start.command --demo --port 8090
cd "$(dirname "$0")" || exit 1
PY="$HOME/miniforge3/envs/xlerobot/bin/python"
[ -x "$PY" ] || PY=python
URL="http://127.0.0.1:8090"
PYTHONPATH="$PWD/.pydeps" "$PY" -c "import fastapi" 2>/dev/null || {
  echo "dashboard dependencies missing; install with:"
  echo "  ~/miniforge3/envs/xlerobot/bin/pip install --no-cache-dir --target .pydeps fastapi uvicorn websockets"
  read -r -p "press enter to close"
  exit 1
}
( sleep 2; open "$URL" >/dev/null 2>&1 ) &
exec "$PY" server.py "$@" --port 8090
