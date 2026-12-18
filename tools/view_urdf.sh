#!/usr/bin/env bash
# Opens the interactive DOFBOT model on this computer (no Pi needed).
# Browsers will not load the mesh files from file://, so this serves the repo locally.
# Usage: tools/view_urdf.sh   then press Ctrl+C to stop
set -euo pipefail
cd "$(dirname "$0")/.."
PORT=8000
URL="http://localhost:$PORT/tools/urdf_viewer/"
echo "Serving $URL  (Ctrl+C to stop)"
(sleep 1 && (open "$URL" 2>/dev/null || xdg-open "$URL" 2>/dev/null || true)) &
python3 -m http.server "$PORT" --bind 127.0.0.1
