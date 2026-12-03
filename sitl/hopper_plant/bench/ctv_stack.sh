#!/usr/bin/env bash
# Starts, stops and inspects the simulated CTV stack the GUI connects to:
# servo, the EC logic (sil_ec), the plant bridge and the flight computer.
#
#   ./ctv_stack.sh start
#   ./ctv_stack.sh status | stop | restart | logs [servo|ec|bridge|fc] | gui
#
# After `start`, open the GUI: connect to servo at 127.0.0.1, pick the Umbilical
# telemetry source, open Views > CTV. One flight per start: the simulated vehicle
# is not reset after landing, so `restart` before the next one.
#
# Environment (all optional):
#   HOPPER_PLANT_CODE  the plant folder to use (default: this repo's sitl/hopper_plant/plants/plant_strut)
#   GAINS_DIR          the gains flown first (default: this repo's sitl/hopper_plant/hops/4m/gains);
#                      the other hops' gains are loaded too, to pick on the CTV page
#   CTV_STACK_DIR      where per-run logs, pid files and sil_ec builds go (default: $HOME/ctv_stack)
#   CARGO_TARGET_DIR   where cargo builds (default: $HOME/ctv-sil-target; building under
#                      /mnt/c is slow on WSL)
#   SIL_TRUTH_NAV=1    fly on the plant's true state instead of the navigation filter
#   SKIP_BUILD=1       do not run cargo/make first
#
# Linux or WSL with a C compiler, make, cargo and python3. Nothing here touches hardware.

set -u

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LUNA="$(cd "$HERE/../../.." && pwd)"
export PATH="$HOME/.cargo/bin:$PATH"
# Every path is made absolute here, from the caller's folder: the script changes
# folder later, and a relative path would then point somewhere else
abspath() { realpath -m -- "$1"; }
export CARGO_TARGET_DIR="$(abspath "${CARGO_TARGET_DIR:-$HOME/ctv-sil-target}")"
STACK_DIR="$(abspath "${CTV_STACK_DIR:-$HOME/ctv_stack}")"
D="$STACK_DIR"
T="$CARGO_TARGET_DIR/release"
PIDS="$D/pids"
SERVO_PORT=7200
BOOT_ID="$(cat /proc/sys/kernel/random/boot_id)" || exit 2

die() { echo "ctv_stack: $*" >&2; exit 2; }

recorded_run() {
  local active
  read -r active < "$STACK_DIR/$1" || return 1
  [[ "$active" =~ ^run\.[a-zA-Z0-9]+$ && -d "$STACK_DIR/$active" && ! -L "$STACK_DIR/$active" ]] || return 1
  printf '%s/%s\n' "$STACK_DIR" "$active"
}

current_run() {
  if [ ! -e "$STACK_DIR/current" ]; then
    printf '%s\n' "$STACK_DIR"
  else
    recorded_run current
  fi
}

record_run() {
  local slot="$1" run="$2" marker
  marker="$(mktemp "$STACK_DIR/.$slot.XXXXXXXX")" || return 1
  if ! printf '%s\n' "${run##*/}" > "$marker" || ! mv -T -- "$marker" "$STACK_DIR/$slot"; then
    rm -f -- "$marker"
    return 1
  fi
}

use_run() {
  D="$1"
  PIDS="$D/pids"
}

lock_stack() {
  exec {stack_lock}<"$STACK_DIR" || die "cannot open $STACK_DIR"
  flock -x "$stack_lock" || die "cannot lock $STACK_DIR"
}

record_plant_build() (
  set -o pipefail
  local plant="$1"
  printf 'plant %s\n' "$plant" || exit 1
  sha256sum -- "$T/ctv-flight-computer" || exit 1
  cd "$plant" || exit 1
  sha256sum -- plant.json sources.txt defines.txt || exit 1
  find -L src -type f -print0 | LC_ALL=C sort -z | xargs -0 -r sha256sum --
)

process_start() {
  local stat
  local -a fields
  [[ "$1" =~ ^[1-9][0-9]*$ ]] || return 1
  { IFS= read -r stat < "/proc/$1/stat"; } 2>/dev/null || return 1
  # Fields after the closing parenthesis start at field 3 (process state).
  read -r -a fields <<< "${stat##*) }"
  [[ "${fields[0]}" != Z && -n "${fields[19]:-}" ]] || return 1
  printf '%s\n' "${fields[19]}"
}

tracked_pid() {
  local pid boot started actual
  { read -r pid boot started < "$PIDS/$1"; } 2>/dev/null || return 1
  [[ "$boot" == "$BOOT_ID" && -n "$started" ]] || return 1
  actual="$(process_start "$pid")" || return 1
  [[ "$actual" == "$started" ]] || return 1
  printf '%s\n' "$pid"
}

# Record the child while it still holds the stack lock, then detach in place.
# A later stop can find it even if the launcher exits as it is being spawned.
launch() {
  local name="$1" log="$2" pid started; shift 2
  if ! read -r < <(
    pid="$BASHPID"
    started="$(process_start "$pid")" || exit 1
    printf '%s %s %s\n' "$pid" "$BOOT_ID" "$started" > "$PIDS/$name" || exit 1
    printf '\n' || exit 1
    exec setsid nohup "$@" > "$log" 2>&1 < /dev/null {stack_lock}<&-
  ); then
    stop_starting_run >/dev/null
    die "cannot record $name process"
  fi
}

stop_stack() {
  local name pid stopped=0
  for name in fc bridge ec servo; do
    if pid="$(tracked_pid "$name")"; then
      kill "$pid" 2>/dev/null
      for _ in 1 2 3 4 5 6 7 8 9 10; do
        [ "$(tracked_pid "$name")" = "$pid" ] || break
        sleep 0.3
      done
      if [ "$(tracked_pid "$name")" = "$pid" ]; then kill -KILL "$pid" 2>/dev/null; fi
      stopped=$((stopped + 1))
    fi
    rm -f "$PIDS/$name"
  done
  echo "stopped ($stopped tracked processes)"
}

stop_starting_run() (
  [ -e "$STACK_DIR/starting" ] || return 0
  local run
  run="$(recorded_run starting)" || die "invalid starting run in $STACK_DIR"
  use_run "$run"
  stop_stack
  rm -f -- "$STACK_DIR/starting" || die "cannot clear starting run"
)

servo_ready() {
  grep -Fq 'Connected to servo successfully.' "$D/fc.log" 2>/dev/null || return 1
  python3 - "$SERVO_PORT" <<'PY'
import json
import sys
import urllib.request

try:
    url = f"http://127.0.0.1:{sys.argv[1]}/data/telemetry-stats"
    with urllib.request.urlopen(url, timeout=0.5) as response:
        age = json.load(response)["umbilical"]["time_since_update_ms"]
    sys.exit(0 if age is not None and age <= 1000 else 1)
except (OSError, ValueError, KeyError, TypeError):
    sys.exit(1)
PY
}

status_stack() {
  local name pid up=0
  for name in servo ec bridge fc; do
    if pid="$(tracked_pid "$name")"; then printf '%-8s running  (pid %s)\n' "$name" "$pid"; up=$((up + 1))
    else printf '%-8s not running\n' "$name"; fi
  done
  if [ "$up" = 4 ] && servo_ready; then
    echo "stack is up: GUI -> connect to 127.0.0.1, source Umbilical, Views > CTV (servo on port $SERVO_PORT)"
    [ -f "$D/fc.log" ] && echo "last flight computer line: $(tail -n 1 "$D/fc.log" | cut -c1-120)"
    return 0
  fi
  [ "$up" = 4 ] && echo "waiting for fresh flight computer telemetry"
  return 1
}

# Start creates run directories inside $D, so first make sure $D is this launcher's folder and
# not some folder of yours that happens to have a logs/ or home/ in it. It is ours if
# it does not exist or is empty, carries our marker file, or (a folder made before the
# marker existed) holds our pids/ and nothing but names this script creates.
MARKER=".ctv_stack_dir"
claim_dir() {
  local entry name ours=
  if [ ! -e "$D" ] || [ -z "$(ls -A "$D" 2>/dev/null)" ]; then ours=1
  elif [ -f "$D/$MARKER" ]; then ours=1
  elif [ -d "$D/pids" ]; then
    ours=1
    for entry in "$D"/* "$D"/.[!.]*; do
      [ -e "$entry" ] || continue
      name="$(basename "$entry")"
      case "$name" in
        home|logs|ec|pids|servo.log|ec.log|bridge.log|fc.log|bridge.csv|nav.json|vehicle.json) ;;
        *) ours= ;;
      esac
    done
  fi
  [ -n "$ours" ] || die "$D has files that are not this launcher's, so start will not clear it. Point CTV_STACK_DIR at a new or empty folder."
  mkdir -p "$D" && : > "$D/$MARKER"
}

start_stack() {
  local plant
  plant="$(abspath "${HOPPER_PLANT_CODE:-$HERE/../plants/plant_strut}")"
  [ -f "$plant/plant.json" ] || die "no plant.json in $plant (set HOPPER_PLANT_CODE)"
  local gains
  gains="$(abspath "${GAINS_DIR:-$HERE/../hops/4m/gains}")"
  [ -d "$gains" ] || die "no gains folder at $gains"
  command -v cargo >/dev/null || die "cargo not found (install Rust, see rust-toolchain.toml)"

  claim_dir
  lock_stack
  local previous run
  previous="$(current_run)" || die "invalid active run in $STACK_DIR"
  stop_starting_run >/dev/null || return 1
  run="$(mktemp -d "$STACK_DIR/run.XXXXXXXX")" || die "cannot create a run directory"
  mkdir -p "$run/home" "$run/logs" "$run/ec" "$run/pids" || die "cannot prepare $run"
  export HOPPER_PLANT_CODE="$plant"
  echo "plant:  $plant"
  echo "gains:  $gains"
  echo "dir:    $run"

  if [ -z "${SKIP_BUILD:-}" ]; then
    echo "building (the first time takes a few minutes)..."
    cp -r "$LUNA/firmware/fc_ec_link/." "$run/ec/" || die "cannot copy EC sources"
    (cd "$run/ec" && make sil_ec >/dev/null) || die "sil_ec did not build"
    (cd "$LUNA" && cargo build -q --release -p ctv-flight-computer --features sim-plant \
      && cargo build -q --release -p servo) || die "cargo build failed"
  elif [ -x "$previous/ec/sil_ec" ]; then
    cp "$previous/ec/sil_ec" "$run/ec/" || die "cannot copy cached sil_ec"
  fi
  [ -x "$T/servo" ] && [ -x "$T/ctv-flight-computer" ] && [ -x "$run/ec/sil_ec" ] \
    || die "binaries missing (run once without SKIP_BUILD)"
  record_plant_build "$plant" > "$run/plant.build" || die "cannot record the plant build"
  if [ -n "${SKIP_BUILD:-}" ] && ! cmp -s "$previous/plant.build" "$run/plant.build"; then
    die "cached binary or plant differs from the active build (run without SKIP_BUILD)"
  fi

  python3 "$HERE/nav_config.py" "$plant/plant.json" > "$run/nav.json" || die "nav_config.py failed"
  # the vehicle config the flight computer flies with: sil.json with this plant's
  # IMU lever (imu_lever_m), where the IMU sits relative to the CG
  python3 "$HERE/nav_config.py" "$plant/plant.json" --vehicle-config "$HERE/sil.json" > "$run/vehicle.json" \
    || die "nav_config.py --vehicle-config failed"

  use_run "$previous"
  stop_stack >/dev/null
  use_run "$run"
  cd "$D" || exit 2
  record_run starting "$run" || die "cannot record starting run"

  HOME="$D/home" launch servo "$D/servo.log" "$T/servo" serve --volatile --quiet --loopback
  launch ec "$D/ec.log" ./ec/sil_ec -p 8378 --applied-udp 127.0.0.1:5601 --speed 100
  launch bridge "$D/bridge.log" "$T/ctv-flight-computer" --sil-bridge --sil-feed-to 127.0.0.1:5600 \
    --sil-applied-port 5601 --sil-roll-port 5602 --sil-stay \
    --sim-config "$HERE/sil.json" --sim-log "$D/bridge.csv"
  sleep 1
  # The flight computer finds every hop under hops/ itself (and GAINS_DIR, if it
  # is somewhere else); GAINS_DIR's hop is the one selected at start, and the
  # operator picks another on the CTV page
  local hop_name
  hop_name="$(basename "$gains")"
  [ "$hop_name" = gains ] && hop_name="$(basename "$(dirname "$gains")")"
  local gain_args=(--gnc-gains "$gains" --gnc-gains "$(abspath "$HERE/../hops")" --gnc-hop "$hop_name")
  FC_SEQUENCE_DIR="$D" FC_EC_ADDRESS=127.0.0.1:8378 FC_SERVO_ADDRESS=127.0.0.1:5025 \
  launch fc "$D/fc.log" "$T/ctv-flight-computer" desktop --sil-feed 5600 --sil-roll-to 127.0.0.1:5602 \
    "${gain_args[@]}" --gnc-vehicle-config "$D/vehicle.json" --gnc-allow-dirty \
    ${SIL_TRUTH_NAV:+--sil-truth-nav} --shadow-nav-config nav.json \
    --disable-file-logging --log-dirs "$D/logs"

  # Up when all four are alive and servo answers; the filter then needs a few
  # more seconds to level before the page shows READY
  local i n summary
  for i in $(seq 1 40); do
    sleep 0.5
    for n in servo ec bridge fc; do
      tracked_pid "$n" >/dev/null || { echo "ctv_stack: $n exited at start-up; its log:" >&2; tail -n 15 "$D/$n.log" >&2; stop_starting_run >/dev/null; exit 1; }
    done
    if summary="$(status_stack)"; then
      record_run current "$run" || { stop_starting_run; die "cannot record active run"; }
      rm -f -- "$STACK_DIR/starting" || die "cannot clear starting run"
      printf '%s\n' "$summary"
      echo "the navigation filter needs a few seconds to level before the page shows READY"
      return 0
    fi
  done
  echo "ctv_stack: startup timed out waiting for flight computer telemetry" >&2
  stop_starting_run >/dev/null
  return 1
}

action="${1:-start}"
if [[ "$action" == stop || "$action" == status || "$action" == logs ]]; then
  if [[ "$action" == stop && -d "$STACK_DIR" ]]; then lock_stack; fi
  active="$(current_run)" || die "invalid active run in $STACK_DIR"
  use_run "$active"
fi

case "$action" in
  start)   start_stack ;;
  stop)    stop_starting_run && stop_stack ;;
  restart) start_stack ;;
  status)  status_stack ;;
  logs)
    f="$D/${2:-fc}.log"
    [ -f "$f" ] || die "no log $f (is the stack started?)"
    tail -n "${3:-40}" -f "$f" ;;
  gui)
    cd "$LUNA/gui" || exit 2
    command -v npm >/dev/null || die "npm not found (install Node.js)"
    npm install && exec npm run tauri dev ;;
  *) die "usage: $0 start|stop|restart|status|logs [servo|ec|bridge|fc]|gui" ;;
esac
