#!/bin/bash
# Double-click on macOS: starts the dashboard in demo mode (no hardware).
cd "$(dirname "$0")" || exit 1
PY="$HOME/miniforge3/envs/xlerobot/bin/python"
[ -x "$PY" ] || PY=python
( sleep 2; open "http://127.0.0.1:8090" >/dev/null 2>&1 ) &
exec "$PY" server.py --demo --port 8090 "$@"
