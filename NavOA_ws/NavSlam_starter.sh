#!/usr/bin/env bash
#===============================================================================
# NavSlam_starter.sh — one-command bring-up for the humanoid SlamNav robot.
#
# A non-expert should be able to run ONE command and have the whole system come
# up (sensors -> localization -> navigation -> web bridge), with clear feedback
# on whether it is alive, and a clean Ctrl+C / stopper shutdown with no orphans.
#
# Examples:
#   ./NavSlam_starter.sh                          # boot idle; app sends load_map/mode cmds
#   ./NavSlam_starter.sh --mode localization --map meeting_room   # direct localize (debug)
#   ./NavSlam_starter.sh --mode mapping           # direct mapping (debug)
#   ./NavSlam_starter.sh --list-maps              # show saved maps and exit
#   ./NavSlam_starter.sh --check                 # pre-flight "doctor" only
#
# Canonical backend: roslaunch runner full.launch (mode-selectable).
#===============================================================================

set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SCRIPT_NAME="$(basename "$0")"

# ---- defaults ---------------------------------------------------------------
MODE="manager"
MAP_NAME=""
USE_CAMERA="true"
USE_ULTRASONIC="true"
LAUNCH_RVIZ="false"
WITH_ROSCORE="false"
LIST_MAPS="false"
CHECK_ONLY="false"
DRY_RUN="false"

LAUNCH_PID=""
ROSCORE_PID=""
PBSTREAM_FILE=""
MAP_YAML_FILE=""

# Map search roots, highest priority first. A "complete" map has both a
# .pbstream (Cartographer) and a sibling .yaml (map_server for navigation).
MAP_ROOTS=(
  "$ROOT/install_isolated/share/nav_maps/maps"
  "$ROOT/src/nav_maps/maps"
)

PIDFILE="$ROOT/.navslam_starter.pid"

# ---- helpers ----------------------------------------------------------------
info() { printf '\033[1;34m[starter]\033[0m %s\n' "$*"; }
ok()   { printf '\033[1;32m[starter]\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m[starter]\033[0m %s\n' "$*" >&2; }
die()  { printf '\033[1;31m[starter]\033[0m %s\n' "$*" >&2; exit 1; }

usage() {
  cat <<EOF
Usage: $SCRIPT_NAME [options]

Bring up the whole SlamNav system with one command.

Options:
  --map <name>          Map name for direct localization boot (with --mode localization).
                        <name> is a map basename (e.g. meeting_room) — see --list-maps.
  --list-maps, --maps   List available saved maps (need .pbstream + .yaml) and exit.
  --mode <mode>         manager (default, idle boot) | localization | mapping | sensors | auto_mapping
  --use-camera <bool>   Enable the HP60C depth camera.        Default: true
  --use-ultrasonic <b>  Enable ultrasonic sensors.            Default: true
  --launch-rviz         Launch RViz (requires a display).     Default: off (headless)
  --with-roscore        Start a private roscore if no ROS master is reachable.
  --check               Run pre-flight checks only, do not launch.
  --dry-run             Print the launch command without running it.
  -h, --help            Show this help.

Examples:
  $SCRIPT_NAME                          # boot idle, wait for app commands
  $SCRIPT_NAME --mode localization --map meeting_room   # direct localize (debug)
  $SCRIPT_NAME --mode mapping           # direct mapping (debug)
  $SCRIPT_NAME --list-maps

Stop: press Ctrl+C here, or run ./NavSlam_stopper.sh from another terminal.
EOF
}

# ---- map discovery ----------------------------------------------------------
# Print "<pbstream>\t<yaml>" for each complete map, de-duplicated by basename.
list_complete_maps() {
  local root pb yml base
  local -A seen=()
  for root in "${MAP_ROOTS[@]}"; do
    [[ -d "$root" ]] || continue
    while IFS= read -r -d '' pb; do
      yml="${pb%.pbstream}.yaml"
      [[ -f "$yml" ]] || continue
      base="$(basename "$pb" .pbstream)"
      [[ -n "${seen[$base]:-}" ]] && continue
      seen[$base]=1
      printf '%s\t%s\n' "$pb" "$yml"
    done < <(find "$root" -type f -name '*.pbstream' -print0 2>/dev/null)
  done
}

print_maps() {
  local pb yml base dir rel stamp found=0
  echo ""
  info "Available saved maps (need both .pbstream and .yaml):"
  while IFS=$'\t' read -r pb yml; do
    [[ -z "$pb" ]] && continue
    found=1
    base="$(basename "$pb" .pbstream)"
    dir="$(dirname "$pb")"
    rel="${dir#"$ROOT"/}"
    stamp="$(date -d @"$(stat -c %Y "$pb" 2>/dev/null || echo 0)" '+%Y-%m-%d %H:%M' 2>/dev/null || echo '?')"
    printf '  %-28s %s  (%s)\n' "$base" "$rel" "$stamp"
  done < <(list_complete_maps | sort -t $'\t' -k1,1)
  (( found )) || echo "  (no complete maps found)"
  echo ""
  echo "Run with: $SCRIPT_NAME --map <name>"
}

# Resolve a map name to PBSTREAM_FILE + MAP_YAML_FILE.
# Returns 0 on success, 1 if not found, 2 if pbstream found but yaml missing.
resolve_map_name() {
  local name="${1%.pbstream}"; name="${name%.yaml}"
  local root pb yml newest newest_t t
  PBSTREAM_FILE=""; MAP_YAML_FILE=""
  for root in "${MAP_ROOTS[@]}"; do
    [[ -d "$root" ]] || continue
    newest=""; newest_t=0
    while IFS= read -r -d '' pb; do
      t="$(stat -c %Y "$pb" 2>/dev/null || echo 0)"
      if (( t >= newest_t )); then newest="$pb"; newest_t="$t"; fi
    done < <(find "$root" -type f -name "${name}.pbstream" -print0 2>/dev/null)
    if [[ -n "$newest" ]]; then
      yml="${newest%.pbstream}.yaml"
      PBSTREAM_FILE="$newest"
      [[ -f "$yml" ]] && { MAP_YAML_FILE="$yml"; return 0; }
    fi
  done
  [[ -n "$PBSTREAM_FILE" ]] && return 2
  return 1
}

# ---- environment / preflight ------------------------------------------------
preflight() {
  [[ -f "$ROOT/install_isolated/setup.bash" ]] \
    || die "No build found at install_isolated/. Build first: ./build_release_cpp.sh"
  [[ -f /opt/ros/noetic/setup.bash ]] \
    || die "ROS Noetic not found at /opt/ros/noetic."
  [[ -f "$ROOT/src/NavOA_ros/device_profile.sh" ]] \
    || die "Missing src/NavOA_ros/device_profile.sh."
}

source_env() {
  # shellcheck disable=SC1091
  source /opt/ros/noetic/setup.bash
  # shellcheck disable=SC1091
  source "$ROOT/install_isolated/setup.bash"
  # shellcheck disable=SC1091
  source "$ROOT/src/NavOA_ros/device_profile.sh"
}

# ---- ROS master -------------------------------------------------------------
ros_master_up() { timeout 10 rostopic list >/dev/null 2>&1; }

ensure_rosmaster() {
  if ros_master_up; then
    info "ROS master reachable (${ROS_MASTER_URI:-http://localhost:11311})."
    return 0
  fi
  if [[ -z "${ROS_MASTER_URI:-}" ]]; then
    export ROS_MASTER_URI=http://localhost:11311
    if ros_master_up; then
      info "ROS master reachable at localhost:11311."
      return 0
    fi
  fi
  if [[ "$WITH_ROSCORE" == "true" ]]; then
    warn "No ROS master found; starting a private roscore ..."
    roscore >"$ROOT/.navslam_roscore.log" 2>&1 &
    ROSCORE_PID=$!
    for _ in $(seq 1 120); do
      ros_master_up && { info "roscore is up."; return 0; }
      sleep 0.5
    done
    die "roscore failed to start (see $ROOT/.navslam_roscore.log)."
  fi
  die "No ROS master reachable. Start one with: sudo systemctl start rosmaster.service  (or re-run with --with-roscore)."
}

# ---- readiness --------------------------------------------------------------
topic_present() { rostopic list 2>/dev/null | grep -qx "$1"; }
node_present()  { rosnode list 2>/dev/null | grep -qx "/$1"; }

wait_for() {
  local kind="$1" target="$2" timeout="${3:-90}" t=0
  while (( t < timeout )); do
    if [[ "$kind" == "topic" ]] && topic_present "$target"; then ok "  $target present"; return 0; fi
    if [[ "$kind" == "node" ]]  && node_present  "$target"; then ok "  /$target present"; return 0; fi
    if ! kill -0 "${LAUNCH_PID:-0}" 2>/dev/null; then
      warn "  roslaunch exited while waiting for $target."
      return 1
    fi
    sleep 1; t=$((t+1))
  done
  warn "  timed out waiting for $target (${timeout}s)."
  return 1
}

readiness_gate() {
  local -a topics=() nodes=()
  case "$MODE" in
    localization) topics=("/scan" "/map" "/runner/status"); nodes=("move_base");;
    mapping)      topics=("/scan");           nodes=("cartographer_node");;
    manager)      topics=("/scan" "/runner/status"); nodes=("move_base");;
    sensors)      topics=("/scan");           nodes=();;
    auto_mapping) topics=("/scan");           nodes=("move_base");;
  esac

  local t n fail=0
  for t in "${topics[@]:-}"; do
    info "Waiting for topic $t ..."
    wait_for topic "$t" 90 || fail=1
  done
  for n in "${nodes[@]:-}"; do
    info "Waiting for node /$n ..."
    wait_for node "$n" 90 || fail=1
  done

  if (( fail )); then
    warn "Some components did not become ready in time."
    warn "The system is still running — inspect with:"
    warn "  rosnode list ; rostopic list ; rostopic echo /localization_status"
  else
    print_ready_banner
  fi
}

print_ready_banner() {
  echo ""
  ok "SYSTEM READY"
  echo "  Mode        : $MODE"
  [[ "$MODE" == "localization" ]] && echo "  Map         : ${PBSTREAM_FILE#"$ROOT"/}"
  echo "  Camera      : $USE_CAMERA"
  echo "  Web bridge  : ws://<robot-ip>:9090"
  echo "  App control : /runner/command + /runner/status + /relocalization_trigger"
  echo "  Status      : rostopic echo /localization_status"
  echo "  Stop        : Ctrl+C here, or ./NavSlam_stopper.sh from another terminal"
  echo ""
  if [[ "$MODE" == "localization" ]]; then
    info "Localization is converging — watch: rostopic echo /matching_score"
  fi
}

# ---- cleanup ----------------------------------------------------------------
cleanup() {
  if [[ -n "${LAUNCH_PID:-}" ]] && kill -0 "$LAUNCH_PID" 2>/dev/null; then
    info "Stopping roslaunch ..."
    kill -INT "$LAUNCH_PID" 2>/dev/null || true
    for _ in $(seq 1 20); do kill -0 "$LAUNCH_PID" 2>/dev/null || break; sleep 0.5; done
    if kill -0 "$LAUNCH_PID" 2>/dev/null; then
      warn "roslaunch still alive; sending SIGTERM."
      kill -TERM "$LAUNCH_PID" 2>/dev/null || true
      sleep 2
      kill -KILL "$LAUNCH_PID" 2>/dev/null || true
    fi
  fi
  if [[ -n "${ROSCORE_PID:-}" ]] && (( ROSCORE_PID > 0 )) && kill -0 "$ROSCORE_PID" 2>/dev/null; then
    info "Stopping private roscore ..."
    kill -INT "$ROSCORE_PID" 2>/dev/null || true
  fi
  wait "${LAUNCH_PID:-0}" 2>/dev/null || true
  rm -f "$PIDFILE"
}

# ---- argument parsing -------------------------------------------------------
parse_args() {
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --mode)
        MODE="$2"; shift 2 ;;
      --map)
        if [[ -z "${2:-}" || "${2:0:2}" == "--" ]]; then
          LIST_MAPS=true; shift 1
        else
          MAP_NAME="$2"; shift 2
        fi ;;
      --list-maps|--maps)
        LIST_MAPS=true; shift ;;
      --use-camera)
        USE_CAMERA="$2"; shift 2 ;;
      --use-ultrasonic)
        USE_ULTRASONIC="$2"; shift 2 ;;
      --launch-rviz)
        LAUNCH_RVIZ=true; shift ;;
      --with-roscore)
        WITH_ROSCORE=true; shift ;;
      --check)
        CHECK_ONLY=true; shift ;;
      --dry-run)
        DRY_RUN=true; shift ;;
      -h|--help)
        usage; exit 0 ;;
      *)
        die "Unknown argument: $1  (run '$SCRIPT_NAME --help')" ;;
    esac
  done

  case "$MODE" in
    localization|mapping|manager|sensors|auto_mapping) ;;
    *) die "Unknown mode '$MODE' (localization | mapping | manager | sensors | auto_mapping)." ;;
  esac

  if [[ "$MODE" != "localization" && -n "$MAP_NAME" ]]; then
    warn "Ignoring --map '$MAP_NAME' (only used in localization mode)."
    MAP_NAME=""
  fi
}

# ---- main -------------------------------------------------------------------
main() {
  parse_args "$@"

  if [[ "$LIST_MAPS" == "true" ]]; then
    print_maps
    exit 0
  fi

  preflight
  source_env

  # Resolve the map up front when given (only actually required to launch).
  if [[ "$MODE" == "localization" && -n "$MAP_NAME" ]]; then
    resolve_map_name "$MAP_NAME"
    case $? in
      0) ;;
      2) warn "Found '$MAP_NAME.pbstream' but no matching .yaml (map_server needs it for navigation)."; exit 1 ;;
      *) warn "No map named '$MAP_NAME' found (need both .pbstream and .yaml)."; print_maps; exit 1 ;;
    esac
    info "Map  : ${PBSTREAM_FILE#"$ROOT"/}"
    info "Yaml : ${MAP_YAML_FILE#"$ROOT"/}"
  fi

  local -a LAUNCH_ARGS=( mode:="$MODE" use_camera:="$USE_CAMERA" use_ultrasonic:="$USE_ULTRASONIC" launch_rviz:="$LAUNCH_RVIZ" )
  if [[ "$MODE" == "localization" && -n "$PBSTREAM_FILE" ]]; then
    LAUNCH_ARGS+=( pbstream_file:="$PBSTREAM_FILE" map_yaml:="$MAP_YAML_FILE" )
  fi

  if [[ "$DRY_RUN" == "true" ]]; then
    echo "roslaunch runner full.launch ${LAUNCH_ARGS[*]}"
    exit 0
  fi

  if [[ "$CHECK_ONLY" == "true" ]]; then
    if ros_master_up; then
      ok "ROS master reachable (${ROS_MASTER_URI:-http://localhost:11311})."
    else
      warn "ROS master NOT reachable (${ROS_MASTER_URI:-http://localhost:11311})."
    fi
    ok "Pre-flight checks passed."
    echo "  Ready to launch: $SCRIPT_NAME --map ${MAP_NAME:-<name>}   (or --mode mapping / --mode manager)"
    exit 0
  fi

  ensure_rosmaster

  # An actual localization launch needs a map.
  if [[ "$MODE" == "localization" && -z "$PBSTREAM_FILE" ]]; then
    warn "localization mode needs a map. Choose one with --map <name>:"
    print_maps
    exit 1
  fi

  info "Launching mode '$MODE' ..."
  roslaunch runner full.launch "${LAUNCH_ARGS[@]}" &
  LAUNCH_PID=$!

  echo "$$ $MODE ${ROSCORE_PID:-0}" > "$PIDFILE"

  trap cleanup EXIT
  trap 'exit 130' INT
  trap 'exit 143' TERM

  readiness_gate

  wait "$LAUNCH_PID"
  local rc=$?
  info "System stopped (roslaunch exit $rc)."
  exit "$rc"
}

main "$@"
