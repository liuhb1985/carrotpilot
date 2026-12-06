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

if [ -x "$PREFERRED" ]; then
  log "starting preferred webcam binary: camerad"
  "$PREFERRED" "$@" &
  child_pid=$!
  wait "$child_pid"
  rc=$?
  child_pid=""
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
