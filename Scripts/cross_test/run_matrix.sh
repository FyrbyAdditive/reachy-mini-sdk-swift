#!/bin/bash
# Cross-implementation matrix: {Python SDK, Swift SDK} x {Python daemon --sim,
# Swift daemon --sim}, identical deterministic session, behavior compared by
# compare.py. Both daemons run MuJoCo headless on libmujoco 3.3.0 with the
# same vendored MJCF. Each cell gets a FRESH daemon so all four sessions share
# the identical from-sleep physics history (slow settling otherwise skews the
# first session against each daemon).
#
# Usage (from the repo root, after Scripts/setup_mujoco.sh and the venv setup):
#   Scripts/cross_test/run_matrix.sh
set -euo pipefail

REPO="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$REPO"
ART="$REPO/artifacts/cross_test"
mkdir -p "$ART"
PORT=18320

echo "== building swift binaries =="
swift build >/dev/null

DAEMON_PID=""
cleanup() {
    [[ -n "$DAEMON_PID" ]] && kill "$DAEMON_PID" 2>/dev/null || true
    wait 2>/dev/null || true
}
trap cleanup EXIT

start_daemon() {
    local daemon=$1 cell=$2
    if [[ "$daemon" == py ]]; then
        .venv/bin/reachy-mini-daemon --sim --headless --no-media --no-preload-datasets \
            --no-wake-up-on-start --no-goto-sleep-on-stop --localhost-only \
            --fastapi-port $PORT > "$ART/$cell-daemon.log" 2>&1 &
        DAEMON_PID=$!
        for i in $(seq 1 30); do
            OK=$(curl -s -m 1 "http://127.0.0.1:$PORT/api/daemon/status" | grep -c '"state":"running"' || true)
            [[ "$OK" == 1 ]] && return 0
            sleep 1
        done
    else
        .build/debug/reachy-mini-daemon --sim --host 127.0.0.1 --port $PORT \
            > "$ART/$cell-daemon.log" 2>&1 &
        DAEMON_PID=$!
        for i in $(seq 1 30); do
            OK=$(curl -s -m 1 "http://127.0.0.1:$PORT/health" | grep -c ok || true)
            [[ "$OK" == 1 ]] && return 0
            sleep 1
        done
    fi
    echo "daemon $daemon failed to start"; exit 1
}

stop_daemon() {
    [[ -n "$DAEMON_PID" ]] && kill "$DAEMON_PID" 2>/dev/null || true
    wait "$DAEMON_PID" 2>/dev/null || true
    DAEMON_PID=""
    sleep 1
}

run_cell() {
    local client=$1 daemon=$2
    local cell="${client}-client_${daemon}-daemon"
    echo "== cell: $cell (fresh daemon) =="
    start_daemon "$daemon" "$cell"
    if [[ "$client" == py ]]; then
        .venv/bin/python Scripts/cross_test/session.py 127.0.0.1 $PORT "$ART/$cell.json"
    else
        .build/debug/cross-test-client 127.0.0.1 $PORT "$ART/$cell.json"
    fi
    stop_daemon
}

run_cell py py
run_cell sw py
run_cell py sw
run_cell sw sw

echo "== comparing =="
.venv/bin/python Scripts/cross_test/compare.py "$ART"
