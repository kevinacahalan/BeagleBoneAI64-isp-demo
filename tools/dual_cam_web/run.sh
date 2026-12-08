#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
PORT="${PORT:-8080}"
exec python3 "$HERE/server.py" --host 0.0.0.0 --port "$PORT" "$@"
