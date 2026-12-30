#!/usr/bin/env bash
set -u

DIR="$(cd "$(dirname "$0")" && pwd)"
PREFERRED="$DIR/camerad"
FALLBACK="$DIR/camerad-src"

log() {
  echo "[webcam] $*" >&2
}

child_pid=""
on_signal() {
  if [ -n "$child_pid" ]; then
    kill -TERM "$child_pid" 2>/dev/null || true
    wait "$child_pid" 2>/dev/null || true
  fi
  exit 0
}
trap on_signal TERM INT

run_with_fallback() {
  local bin="$1"
  shift
  log "starting preferred webcam binary: camerad"
  "$bin" "$@" &
  child_pid=$!
  wait "$child_pid"
  local rc=$?
  child_pid=""
  return "$rc"
}

if [ -n "${CAMERAD_BIN:-}" ]; then
  if [ -x "$CAMERAD_BIN" ]; then
    log "using explicit webcam binary: $CAMERAD_BIN"
    exec "$CAMERAD_BIN" "$@"
  fi
  log "explicit webcam binary is not executable: $CAMERAD_BIN"
  exit 127
fi

# Prefer the shipped camerad binary (its dual-camera stream is time-aligned and
# avoids modeld frame drops); fall back to source-built camerad-src.
if [ -x "$PREFERRED" ]; then
  run_with_fallback "$PREFERRED" "$@"
  rc=$?
  if [ "$rc" -eq 0 ]; then
    exit 0
  fi
  log "camerad exited with status $rc; falling back to source-built camerad-src"
else
  log "camerad unavailable or not executable; using source-built camerad-src"
fi

if [ -x "$FALLBACK" ]; then
  log "starting fallback webcam binary: camerad-src"
  exec "$FALLBACK" "$@"
fi

log "no usable webcam binary found in $DIR"
exit 127
