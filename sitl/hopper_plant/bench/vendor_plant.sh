#!/usr/bin/env bash
# Copy a hopper build_plant_c output folder into this repo, keeping only what the
# plant's build uses: plant.json, sources.txt, defines.txt, the sources it lists
# and the headers they (and csrc/plant_shim.c) include. build_plant_c's folder
# also carries MATLAB SDK headers the build never reads; those are left out.
#
#   bench/vendor_plant.sh <build_plant_c folder> <name>     # -> sitl/hopper_plant/plants/<name>
#
# Run it only to take a new plant from hopper; nothing else here needs hopper.
# Linux or WSL, with gcc (for the include list).

set -eu

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
FROM="${1:?usage: vendor_plant.sh <build_plant_c folder> <name>}"
NAME="${2:?usage: vendor_plant.sh <build_plant_c folder> <name>}"
TO="$ROOT/plants/$NAME"

for f in plant.json sources.txt defines.txt; do
  [ -f "$FROM/$f" ] || { echo "no $f in $FROM" >&2; exit 2; }
done

defines=()
while IFS= read -r d; do
  d="${d//$'\r'/}"
  [ -n "$d" ] && defines+=("-D$d")
done < "$FROM/defines.txt"
# every PLANT_HAS_* the shim may be built with, so every header it can include is kept
defines+=(-DPLANT_HAS_SENSORS -DPLANT_HAS_B -DPLANT_HAS_X -DPLANT_HAS_XDIS -DPLANT_HAS_DW)

files=()
while IFS= read -r s; do
  s="${s//$'\r'/}"
  [ -n "$s" ] && files+=("$FROM/src/$s")
done < "$FROM/sources.txt"
files+=("$ROOT/csrc/plant_shim.c")

# the sources and every header under src/ that they include
mapfile -t keep < <(
  for f in "${files[@]}"; do gcc -MM "${defines[@]}" -I"$FROM/src" "$f"; done |
    tr ' \\' '\n\n' | grep -F "$FROM/src/" | sed "s#^$FROM/src/##; s#:\$##" | sort -u
)

rm -rf "$TO"
mkdir -p "$TO/src"
cp "$FROM/plant.json" "$FROM/sources.txt" "$FROM/defines.txt" "$TO/"
for f in "${keep[@]}"; do cp "$FROM/src/$f" "$TO/src/"; done

echo "plants/$NAME: ${#keep[@]} files from $FROM ($(grep -o '"git_commit": "[^"]*"' "$TO/plant.json"))"
