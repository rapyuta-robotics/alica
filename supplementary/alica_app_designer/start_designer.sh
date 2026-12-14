#!/usr/bin/env bash
#
# start_designer.sh — Launch the ALICA App Designer (backend + frontend).
#
# ─── Launch Options ───────────────────────────────────────────────────
#
#   ./start_designer.sh [ALICA_ROOT_PATH]
#
#   ALICA_ROOT_PATH  (optional)  Absolute path to the root of your ALICA
#                    application directory (the folder containing plans/,
#                    behaviours/, conditions/, tasks/, etc.).
#                    If omitted the backend falls back to its built-in
#                    default: supplementary/alica_turtlesim/etc (this repo)
#
#   Environment overrides (all optional):
#     BACKEND_HOST   Host the backend binds to      (default: 0.0.0.0)
#     BACKEND_PORT   Port the backend listens on     (default: 8090)
#     FRONTEND_HOST  Host the frontend dev server    (default: 0.0.0.0)
#     FRONTEND_PORT  Port the frontend dev server    (default: 5173)
#
#   Examples:
#     # Use default ALICA root
#     ./start_designer.sh
#
#     # Point at a custom ALICA application
#     ./start_designer.sh /home/user/my_robot/alica/etc
#
#     # Custom ports
#     BACKEND_PORT=9000 FRONTEND_PORT=3000 ./start_designer.sh
#
# ──────────────────────────────────────────────────────────────────────
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BACKEND_DIR="$SCRIPT_DIR/backend"
FRONTEND_DIR="$SCRIPT_DIR/frontend"

BACKEND_HOST="${BACKEND_HOST:-0.0.0.0}"
BACKEND_PORT="${BACKEND_PORT:-8090}"
FRONTEND_HOST="${FRONTEND_HOST:-0.0.0.0}"
FRONTEND_PORT="${FRONTEND_PORT:-5173}"

# ── Kill previous instances ───────────────────────────────────────────
STALE_PROCS=""

# Detect backend on configured port
if backend_pids=$(lsof -ti "tcp:${BACKEND_PORT}" 2>/dev/null); then
  for pid in $backend_pids; do
    cmd=$(ps -p "$pid" -o args= 2>/dev/null || echo "(unknown)")
    STALE_PROCS+="  PID ${pid}  port ${BACKEND_PORT}  ${cmd}"$'\n'
  done
fi

# Detect frontend on configured port
if frontend_pids=$(lsof -ti "tcp:${FRONTEND_PORT}" 2>/dev/null); then
  for pid in $frontend_pids; do
    cmd=$(ps -p "$pid" -o args= 2>/dev/null || echo "(unknown)")
    STALE_PROCS+="  PID ${pid}  port ${FRONTEND_PORT}  ${cmd}"$'\n'
  done
fi

# Detect leftover uvicorn / vite by name
for pid in $(pgrep -f "uvicorn src.main:app.*--port ${BACKEND_PORT}" 2>/dev/null || true); do
  if [[ ! "$STALE_PROCS" == *"PID ${pid}"* ]]; then
    cmd=$(ps -p "$pid" -o args= 2>/dev/null || echo "(unknown)")
    STALE_PROCS+="  PID ${pid}  (orphan)  ${cmd}"$'\n'
  fi
done
for pid in $(pgrep -f "vite --host.*--port ${FRONTEND_PORT}" 2>/dev/null || true); do
  if [[ ! "$STALE_PROCS" == *"PID ${pid}"* ]]; then
    cmd=$(ps -p "$pid" -o args= 2>/dev/null || echo "(unknown)")
    STALE_PROCS+="  PID ${pid}  (orphan)  ${cmd}"$'\n'
  fi
done

if [[ -n "$STALE_PROCS" ]]; then
  echo "Found running designer processes:"
  echo "$STALE_PROCS"
  read -rp "Kill these processes and continue? [Y/n] " answer
  answer="${answer:-Y}"
  if [[ "$answer" =~ ^[Yy]$ ]]; then
    [[ -n "${backend_pids:-}" ]]  && echo "$backend_pids"  | xargs kill -9 2>/dev/null || true
    [[ -n "${frontend_pids:-}" ]] && echo "$frontend_pids" | xargs kill -9 2>/dev/null || true
    pkill -9 -f "uvicorn src.main:app.*--port ${BACKEND_PORT}" 2>/dev/null || true
    pkill -9 -f "vite --host.*--port ${FRONTEND_PORT}" 2>/dev/null || true
    sleep 0.5
    echo "Previous instances killed."
  else
    echo "Aborted." >&2
    exit 1
  fi
else
  echo "No previous designer instances detected."
fi

# ── Resolve ALICA root ────────────────────────────────────────────────
if [[ -n "${1:-}" ]]; then
  ALICA_ROOT="$(cd "$1" && pwd)"  # resolve to absolute path
  if [[ ! -d "$ALICA_ROOT" ]]; then
    echo "Error: ALICA_ROOT path does not exist: $ALICA_ROOT" >&2
    exit 1
  fi
  export ALICA_ROOT
  echo "Using ALICA_ROOT=$ALICA_ROOT"
else
  echo "No ALICA_ROOT argument supplied — using backend default."
fi

# ── Cleanup on exit ──────────────────────────────────────────────────
BACKEND_PID=""
FRONTEND_PID=""

cleanup() {
  echo ""
  echo "Shutting down..."
  [[ -n "$FRONTEND_PID" ]] && kill "$FRONTEND_PID" 2>/dev/null && wait "$FRONTEND_PID" 2>/dev/null
  [[ -n "$BACKEND_PID" ]]  && kill "$BACKEND_PID"  2>/dev/null && wait "$BACKEND_PID"  2>/dev/null
  echo "Done."
}
trap cleanup EXIT INT TERM

# ── Start backend ────────────────────────────────────────────────────
echo "Starting backend on ${BACKEND_HOST}:${BACKEND_PORT} ..."
(
  cd "$BACKEND_DIR"
  uvicorn src.main:app \
    --host "$BACKEND_HOST" \
    --port "$BACKEND_PORT" \
    --reload
) &
BACKEND_PID=$!

# Wait briefly for backend to initialise
sleep 2

if ! kill -0 "$BACKEND_PID" 2>/dev/null; then
  echo "Error: backend failed to start." >&2
  exit 1
fi

# ── Start frontend ───────────────────────────────────────────────────
echo "Starting frontend on ${FRONTEND_HOST}:${FRONTEND_PORT} ..."
(
  cd "$FRONTEND_DIR"
  npx vite --host "$FRONTEND_HOST" --port "$FRONTEND_PORT"
) &
FRONTEND_PID=$!

echo ""
echo "════════════════════════════════════════════════════════"
echo "  ALICA Designer is running"
echo "  Frontend  →  http://localhost:${FRONTEND_PORT}/"
echo "  Backend   →  http://localhost:${BACKEND_PORT}/docs"
echo "  Press Ctrl+C to stop both servers."
echo "════════════════════════════════════════════════════════"
echo ""

# Keep script alive until a child exits or we get a signal
wait
