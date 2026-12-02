#!/usr/bin/env bash
# Fly the CTV's 1 m, 2 m and 4 m hops on the GMEKF, each on its own gain set
# (sitl/hopper_plant/hops/<h>m/gains, kept in this repo), in the same
# configuration as sil_suite.sh's "GMEKF: nominal hop" scenario.
#
#   bench/sil_hops.sh [out-dir] [hop ...]          # hops default: 1 2 4
#
# The plant is this repo's plants/plant_strut (HOPPER_PLANT_CODE flies another).
# The gains were exported from hopper ef5c7fb, so the plant must be from that
# commit too (or set IGNORE_PLANT_COMMIT=1). Writes, per hop,
# <out-dir>/<h>m/sitl_gmekf.csv (the --sim-log) and sitl_gmekf.txt (what the run
# printed). Linux or WSL, with a C compiler, make and cargo.

set -u

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LUNA="$(cd "$HERE/../../.." && pwd)"
HOPS="$HERE/../hops"
PLANT="$(realpath -m -- "${HOPPER_PLANT_CODE:-$HERE/../plants/plant_strut}")" || exit 2
[ -f "$PLANT/plant.json" ] || { echo "no plant.json in $PLANT" >&2; exit 2; }
CONFIG="$(realpath -m -- "${SIL_CONFIG:-$HERE/sil.json}")" || exit 2
OUT="$(realpath -m -- "${1:-sil_hops}")" || exit 2
export CARGO_TARGET_DIR="$(realpath -m -- "${CARGO_TARGET_DIR:-$LUNA/target}")"
shift $(( $# > 0 ? 1 : 0 ))
LIST="${*:-1 2 4}"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

python3 "$HERE/nav_config.py" "$PLANT/plant.json" > "$WORK/nav.json" || exit 2
LEVER="$(python3 "$HERE/nav_config.py" "$PLANT/plant.json" --lever)" || exit 2

cp -r "$LUNA/firmware/fc_ec_link" "$WORK/ec"
(cd "$WORK/ec" && make sil_ec >/dev/null) || { echo "sil_ec did not build" >&2; exit 2; }

export HOPPER_PLANT_CODE="$PLANT"
(cd "$LUNA" && cargo build -q -p ctv-flight-computer --features sim-plant) || exit 2
BIN="$CARGO_TARGET_DIR/debug/ctv-flight-computer"

echo "plant:  $PLANT"
echo "config: $CONFIG"
echo "out:    $OUT"
status=0

for h in $LIST; do
  gains="$HOPS/${h}m/gains"
  [ -d "$gains" ] || { echo "no gains for a ${h} m hop at $gains" >&2; status=2; continue; }
  dir="$OUT/${h}m"
  mkdir -p "$dir"
  cp "$WORK/nav.json" "$dir/nav.json"
  ( cd "$WORK"
    "$WORK/ec/sil_ec" -p 8378 > "$dir/ec.log" 2>&1 &
    ec=$!
    sleep 0.5
    FC_EC_ADDRESS=127.0.0.1:8378 timeout 120 "$BIN" --sim-plant "$gains" --sim-allow-dirty --sim-auto \
      --sim-log "$dir/sitl_gmekf.csv" --sim-config "$CONFIG" ${IGNORE_PLANT_COMMIT:+--sim-ignore-plant-commit} \
      --sim-gmekf "$WORK/nav.json" --sim-imu-lever="$LEVER" --sim-rcs < /dev/null > "$dir/sitl_gmekf.txt" 2>&1
    code=$?
    echo "sim-plant: exit code $code" >> "$dir/sitl_gmekf.txt"
    kill "$ec" 2>/dev/null; wait "$ec" 2>/dev/null
    exit "$code" )
  code=$?
  [ "$code" = 0 ] || status=1
  printf '%-5s %s\n' "${h} m" "$(grep -E 'SIL RESULT' "$dir/sitl_gmekf.txt" | tail -1 | sed 's/.*SIL RESULT: //')"
  [ "$code" = 0 ] || grep -E "SIL VERDICT|rror|panick" "$dir/sitl_gmekf.txt" | head -3 | sed 's/^/    /'
done

exit "$status"
