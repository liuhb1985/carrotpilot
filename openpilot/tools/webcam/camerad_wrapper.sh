#!/usr/bin/env bash
set -u

DIR="$(cd "$(dirname "$0")" && pwd)"
SRC="$DIR/camerad-src"
DIST="$DIR/camerad"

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
  log "starting source-built webcam binary: camerad-src"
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

# Long-term source of truth: compiled from webcam .cc files.
# The shipped binary remains only as a rollback fallback.
if [ -x "$SRC" ]; then
  run_with_fallback "$SRC" "$@"
  rc=$?
  if [ "$rc" -eq 0 ]; then
    exit 0
  fi
  log "camerad-src exited with status $rc; falling back to shipped camerad"
elif [ -x "$DIST" ]; then
  log "camerad-src unavailable; using shipped camerad"
fi

if [ -x "$DIST" ]; then
  exec "$DIST" "$@"
fi

log "no usable webcam binary found in $DIR"
exit 127
