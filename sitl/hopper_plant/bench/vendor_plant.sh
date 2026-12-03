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

set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
FROM="$(realpath -e -- "${1:?usage: vendor_plant.sh <build_plant_c folder> <name>}")"
NAME="${2:?usage: vendor_plant.sh <build_plant_c folder> <name>}"
[[ "$NAME" =~ ^[a-zA-Z0-9][a-zA-Z0-9_.-]*$ ]] || {
  echo "expected a single plant folder name" >&2; exit 2;
}
PLANTS="$ROOT/plants"
TO="$PLANTS/$NAME"

for f in plant.json sources.txt defines.txt; do
  [ -f "$FROM/$f" ] || { echo "no $f in $FROM" >&2; exit 2; }
done

defines=()
while IFS= read -r d || [ -n "$d" ]; do
  d="${d//$'\r'/}"
  [ -n "$d" ] && defines+=("-D$d")
done < "$FROM/defines.txt"
# every PLANT_HAS_* the shim may be built with, so every header it can include is kept
defines+=(-DPLANT_HAS_SENSORS -DPLANT_HAS_B -DPLANT_HAS_X -DPLANT_HAS_XDIS -DPLANT_HAS_DW)

files=()
while IFS= read -r s || [ -n "$s" ]; do
  s="${s//$'\r'/}"
  [ -z "$s" ] && continue
  [[ "$s" =~ ^[a-zA-Z0-9_.-]+\.c$ ]] || { echo "invalid source name: $s" >&2; exit 2; }
  files+=("src/$s")
done < "$FROM/sources.txt"
[ "${#files[@]}" -gt 0 ] || { echo "no sources listed in $FROM/sources.txt" >&2; exit 2; }

# Use relative source names so the dependency list works even when FROM contains spaces.
dependencies="$(cd "$FROM" && gcc -MM "${defines[@]}" -Isrc "${files[@]}" "$ROOT/csrc/plant_shim.c")"
mapfile -t keep < <(
  { printf '%s\n' "${files[@]}"; printf '%s\n' "$dependencies" | tr ' \\' '\n\n'; } |
    sed -n 's#^src/##p' | sort -u
)

mkdir -p "$PLANTS"
exec {plant_lock}<"$PLANTS"
flock -x "$plant_lock"
[[ ! -L "$TO" && ( ! -e "$TO" || -d "$TO" ) ]] || {
  echo "cannot replace $TO: expected a plant directory" >&2; exit 2;
}
stage="$(mktemp -d "$PLANTS/.vendor.XXXXXXXX")"
cleanup() {
  if [ -d "$stage/previous" ] && ! mv -T -- "$stage/previous" "$TO"; then
    echo "previous plant preserved in $stage/previous" >&2
    return
  fi
  rm -rf -- "$stage"
}
trap cleanup EXIT
trap 'exit 2' HUP INT TERM
mkdir -p "$stage/new/src"
cp -- "$FROM/plant.json" "$FROM/sources.txt" "$FROM/defines.txt" "$stage/new/"
for f in "${keep[@]}"; do
  source_file="$(realpath -e -- "$FROM/src/$f")"
  [[ "$source_file" == "$FROM/src/"* ]] || { echo "source outside src: $f" >&2; exit 2; }
  mkdir -p -- "$stage/new/src/$(dirname -- "$f")"
  cp -- "$source_file" "$stage/new/src/$f"
done

if [ -d "$TO" ]; then mv -T -- "$TO" "$stage/previous"; fi
mv -T -- "$stage/new" "$TO"
trap 'rm -rf -- "$stage"' EXIT

echo "plants/$NAME: ${#keep[@]} files from $FROM ($(grep -o '"git_commit": "[^"]*"' "$TO/plant.json"))"
