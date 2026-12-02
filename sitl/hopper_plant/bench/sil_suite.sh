#!/usr/bin/env bash
# The CTV software-in-the-loop suite: the flight logic (Gnc), the generated
# hopper plant and the real engine-controller firmware logic (sil_ec), over the
# real FC-EC link, one flight per scenario, scored.
#
#   ./sil_suite.sh [name-filter]
#
# Everything it flies is in this repo: the plant (sitl/hopper_plant/plants/plant,
# hopper's generated C, no ground) and the gains (sitl/hopper_plant/hops/4m/gains;
# the hop scenarios name their own). HOPPER_PLANT_CODE and GAINS_DIR fly another
# plant or gain set instead. Linux or WSL, with a C compiler, make and cargo.
# Nothing here touches hardware.
#
# Each scenario says how it should end. A scenario listed as KNOWN-FAIL is a
# gap the suite documents: it must still fail, so that fixing the gap shows up
# as a change here. The exit status is 0 only if every scenario ended as listed.

set -u

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LUNA="$(cd "$HERE/../../.." && pwd)"
PLANT="${HOPPER_PLANT_CODE:-$HERE/../plants/plant}"
[ -f "$PLANT/plant.json" ] || { echo "no plant.json in $PLANT" >&2; exit 2; }
GAINS="${GAINS_DIR:-$HERE/../hops/4m/gains}"
CONFIG="${SIL_CONFIG:-$HERE/sil.json}"
FILTER="${1:-}"
WORK="$(mktemp -d)"
cleanup() {
  if [ -n "${KEEP_LOGS:-}" ]; then
    local output
    mkdir -p "$KEEP_LOGS" && output="$(mktemp -d "$KEEP_LOGS/sil-suite.XXXXXXXX")" &&
      cp -r "$WORK"/run-* "$output/" && echo "logs: $output"
  fi
  rm -rf "$WORK"
}
trap cleanup EXIT

# Scenarios named "GMEKF: ..." fly on the navigation filter, fed the plant's own
# sensors on the plant's clock; the others fly on the plant's true state
python3 "$HERE/nav_config.py" "$PLANT/plant.json" > "$WORK/nav.json" || exit 2
# The filter's origin is the IMU; the flight logic transforms its state to the
# controller's reference point (the CG) by this lever
LEVER="$(python3 "$HERE/nav_config.py" "$PLANT/plant.json" --lever)" || exit 2

echo "plant:  $PLANT"
echo "gains:  $GAINS"
echo "config: $CONFIG"
[ -n "${IGNORE_PLANT_COMMIT:-}" ] && echo "WARNING: IGNORE_PLANT_COMMIT is set: the gains need not come from the plant's hopper commit"

# The host EC: the firmware's own logic with simulated hardware
cp -r "$LUNA/firmware/fc_ec_link" "$WORK/ec"
(cd "$WORK/ec" && make sil_ec >/dev/null) || { echo "sil_ec did not build" >&2; exit 2; }

# The flight computer with the SIL bench, linked to the generated plant
export HOPPER_PLANT_CODE="$PLANT"
(cd "$LUNA" && cargo build -q -p ctv-flight-computer --features sim-plant) || exit 2
BIN="${CARGO_TARGET_DIR:-$LUNA/target}/debug/ctv-flight-computer"

pass=0 gaps=0 fail=0 total=0

# name | flight computer args | EC args | expected verdict [| gains [| fault]]
# The optional last field flies the scenario on another gain set, a folder under
# sitl/hopper_plant/hops (in this repo) instead of $GAINS.
scenarios=(
  "nominal hop||| PASS"
  "nav frame offsets (heading 137 deg, origin shifted, IMU lever)|--sim-heading-offset-deg 137 --sim-origin-offset 35,-12,-3 --sim-imu-lever=-0.3,0.02,-0.01|| PASS"
  "with the roll torque given to the plant|--sim-rcs|| PASS"
  "nav estimate 50 ms stale at 5 s|--sim-fault nav-stale:5:0.05|| PASS"
  "nav lost for 100 ms at 5 s|--sim-fault nav-loss:5:0.1|| PASS"
  "nav lost for good at 5 s: terminate|--sim-fault nav-loss:5 --sim-expect safed|| PASS"
  "NaN estimate for good at 5 s: terminate|--sim-fault nav-nan:5 --sim-expect safed|| PASS"
  "operator terminate at 5 s|--sim-fault terminate:5 --sim-expect safed|| PASS"
  "operator abort at 3 s (ascending): land|--sim-fault abort:3 --sim-expect abort-land|| PASS"
  "operator abort at 9 s (descending): land|--sim-fault abort:9 --sim-expect abort-land|| PASS"
  "EC stops answering 4.5 s into flight|--sim-expect safed|--drop-after-ms 10000| PASS||EcLost"
  "PA-12 A1 stops answering 4.5 s into flight|--sim-expect safed|--pa12-silent a1 --inject-at-ms 10000| PASS||EcLost"
  "attitude estimate biased 30 deg at 5 s|--sim-fault tilt-bias:5:30 --sim-expect abort-land|| KNOWN-FAIL||Tilt"
  # On the GMEKF: the real filter, fed the plant's sensors on the plant's clock. The
  # roll torque is given to the plant (see README); the flight logic sees the
  # vehicle down on its own and cuts the engine.
  "GMEKF: nominal hop|--sim-rcs|| PASS"
  "GMEKF: command path 10 ms late|--sim-rcs --sim-command-delay-periods 1|| PASS"
  "GMEKF: command path 30 ms late|--sim-rcs --sim-command-delay-periods 3|| PASS"
  # At 50 ms the vehicle lands but tips over on its legs after the touchdown (the
  # tilt misses its 2 degrees). It looked like a pass for a while only because the
  # simulated delay did not apply to the first commands of the flight.
  "GMEKF: command path 50 ms late|--sim-rcs --sim-command-delay-periods 5|| KNOWN-FAIL"
  # The PA-12 at 36 mm/s moves the gimbal about 45 deg/s on this geometry (hopper
  # assumes 200 deg/s): the hop flies, but any added delay loses the vehicle
  "GMEKF: gimbal limited to 45 deg/s|--sim-rcs --sim-tvc-rate-dps 45|| PASS"
  "GMEKF: gimbal limited to 45 deg/s, command path 10 ms late|--sim-rcs --sim-tvc-rate-dps 45 --sim-command-delay-periods 1|| KNOWN-FAIL"
  # The 1, 2 and 4 m hops, each on its own gain set (hops/<h>m/gains, exported
  # from hopper ef5c7fb: apex h, t_up = t_down = 6*sqrt(h/4) s; see hops/README.md)
  "GMEKF: 1 m hop on its own gains|--sim-rcs|| PASS|1m/gains"
  "GMEKF: 2 m hop on its own gains|--sim-rcs|| PASS|2m/gains"
  "GMEKF: 4 m hop on its own gains|--sim-rcs|| PASS|4m/gains"
)

run_one() {
  local name="$1" fc_args="$2" ec_args="$3" gains="${4:-$GAINS}"
  local gmekf_args=""
  [[ "$name" == GMEKF:* ]] && gmekf_args="--sim-gmekf $WORK/nav.json --sim-imu-lever=$LEVER"
  local dir="$WORK/run-$total"
  mkdir -p "$dir"
  ( cd "$dir"
    "$WORK/ec/sil_ec" -p 8378 $ec_args > ec.log 2>&1 &
    local ec=$!
    sleep 0.5
    FC_EC_ADDRESS=127.0.0.1:8378 timeout 120 "$BIN" --sim-plant "$gains" --sim-allow-dirty --sim-auto \
      --sim-log "$dir/run.csv" --sim-config "$CONFIG" ${IGNORE_PLANT_COMMIT:+--sim-ignore-plant-commit} $gmekf_args $fc_args < /dev/null > fc.log 2>&1
    echo $? > code
    kill "$ec" 2>/dev/null; wait "$ec" 2>/dev/null )
}

for entry in "${scenarios[@]}"; do
  IFS='|' read -r name fc_args ec_args want hop_gains expected_fault <<< "$entry"
  want="${want# }"
  want="${want% }"
  [ -n "$FILTER" ] && [[ "$name" != *"$FILTER"* ]] && continue
  total=$((total + 1))
  run_one "$name" "$fc_args" "$ec_args" ${hop_gains:+"$HERE/../hops/$hop_gains"}
  dir="$WORK/run-$total"
  code="$(cat "$dir/code" 2>/dev/null || echo 99)"
  raw="$(grep -F 'SIL RESULT:' "$dir/fc.log" | tail -1)"
  result="$(sed -E 's/.*mode=Some\(([A-Za-z]*)\).*time_s=([0-9.]+).*apex_m=([0-9.]+).*landing_offset_m=([0-9.na/]+) impact_speed_mps=([0-9.na/]+).*faults=(\[.*\])/\1 t=\2 apex=\3 off=\4 impact=\5 \6/' <<< "$raw")"
  got=ERROR
  if [ -n "$raw" ] && { [ -z "$expected_fault" ] || [[ "$raw" == *"faults=["*"$expected_fault"* ]]; }; then
    if [ "$code" = 0 ] && grep -Fq 'SIL VERDICT: PASS' "$dir/fc.log"; then got=PASS
    elif [ "$code" = 2 ] && grep -Fq 'SIL VERDICT: FAIL' "$dir/fc.log" &&
      [[ "$want" != KNOWN-FAIL || "$raw" != *"faults=["*"EcLost"* ]]; then got=FAIL
    fi
  fi
  [ -z "$result" ] && result="(no result: exit $code)"
  if [ "$want" = PASS ] && [ "$got" = PASS ]; then verdict="ok"; pass=$((pass + 1))
  elif [ "$want" = KNOWN-FAIL ] && [ "$got" = FAIL ]; then verdict="known gap"; gaps=$((gaps + 1))
  elif [ "$want" = KNOWN-FAIL ] && [ "$got" = PASS ]; then verdict="NOW PASSES: update the suite"; fail=$((fail + 1))
  else verdict="UNEXPECTED $got"; fail=$((fail + 1)); fi
  printf '%-62s %-10s %s\n' "$name" "[$verdict]" "$result"
  [ "$verdict" != ok ] && [ "$verdict" != "known gap" ] && grep -E "SIL VERDICT|rror|panick" "$dir/fc.log" | head -3 | sed 's/^/    /'
done

echo
echo "$pass passed, $gaps known gaps, $fail unexpected of $total"
[ "$total" -gt 0 ] && [ "$fail" = 0 ]
