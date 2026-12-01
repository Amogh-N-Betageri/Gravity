#!/usr/bin/env bash
set -euo pipefail

APP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PORT="8090"
MODE_FLAG="--sim"
if [[ "${1:-}" == "--hw" ]]; then
  MODE_FLAG="--hw"
fi

mkdir -p "$APP_DIR/logs"

is_up() {
  python3 -c "import urllib.request; urllib.request.urlopen('http://127.0.0.1:${PORT}/api/health', timeout=0.8)" >/dev/null 2>&1
}

if ! is_up; then
  cd "$APP_DIR"
  nohup python3 "$APP_DIR/dashboard_server.py" "$MODE_FLAG" --port "$PORT" \
    >"$APP_DIR/logs/dashboard.log" 2>&1 &
  for _ in $(seq 1 20); do
    if is_up; then
      break
    fi
    sleep 0.2
  done
fi

xdg-open "http://localhost:${PORT}/" >/dev/null 2>&1 &
