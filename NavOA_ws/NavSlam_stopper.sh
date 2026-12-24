#!/usr/bin/env bash
#===============================================================================
# NavSlam_stopper.sh — stop a running NavSlam_starter.sh cleanly.
#
# Sends SIGINT to the starter process (which then shuts down roslaunch and its
# nodes gracefully), then sweeps up any leftovers as a safety net.
#===============================================================================

set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PIDFILE="$ROOT/.navslam_starter.pid"

info() { printf '\033[1;34m[stopper]\033[0m %s\n' "$*"; }
ok()   { printf '\033[1;32m[stopper]\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m[stopper]\033[0m %s\n' "$*" >&2; }

stop_pid() {
  local pid="$1" label="$2"
  if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
    info "Stopping $label (pid $pid) ..."
    kill -INT "$pid" 2>/dev/null || true
    for _ in $(seq 1 20); do kill -0 "$pid" 2>/dev/null || break; sleep 0.5; done
    if kill -0 "$pid" 2>/dev/null; then
      warn "$label still alive; sending SIGTERM."
      kill -TERM "$pid" 2>/dev/null || true
      sleep 2
      kill -KILL "$pid" 2>/dev/null || true
    fi
    ok "$label stopped."
  fi
}

# 1) Stop the starter (and any private roscore) recorded in the pid file.
if [[ -f "$PIDFILE" ]]; then
  read -r SPID MODE RPID < "$PIDFILE" 2>/dev/null || SPID=""
  stop_pid "$SPID" "NavSlam_starter ($MODE)"
  if [[ -n "${RPID:-}" ]] && (( RPID > 0 )); then
    stop_pid "$RPID" "private roscore"
  fi
  rm -f "$PIDFILE"
else
  warn "No $PIDFILE found (starter may not be running, or it was launched from a copy elsewhere)."
fi

# 2) Safety net: any leftover runner full.launch process.
if pgrep -f 'roslaunch.*runner.*full.launch' >/dev/null 2>&1; then
  warn "Found leftover roslaunch 'runner full.launch'; stopping it."
  pkill -INT -f 'roslaunch.*runner.*full.launch' 2>/dev/null || true
  sleep 2
  pkill -TERM -f 'roslaunch.*runner.*full.launch' 2>/dev/null || true
fi

# 3) Last resort: kill remaining ROS nodes if the master is reachable.
if timeout 3 rostopic list >/dev/null 2>&1; then
  info "Killing any remaining ROS nodes (rosnode kill -a) ..."
  rosnode kill -a 2>/dev/null || true
fi

ok "Stopped."
