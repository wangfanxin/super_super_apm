#!/usr/bin/env bash
# Build the pinned SITL with its model-state export and Guided tilt feed-forward.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
. "$here/env.sh"

patches=(
  "$SIM_ROOT/legacy/apm-0001-sitl-truth-tap.patch"
  "$SIM_ROOT/patches/ardupilot-guided-tilt-lead.patch"
)
binary="$ARDUPILOT_ROOT/build/sitl/bin/arducopter"
destination="$binary.tap-patched"
if [[ ! -e "$ARDUPILOT_ROOT/.git" ]]; then
  [[ ${1:---build} == --check ]] || echo "Fetch the pinned ArduPilot checkout first: bash setup/fetch_ardupilot.sh --build" >&2
  exit 1
fi
cd "$ARDUPILOT_ROOT"
revision=$(git rev-parse HEAD)
if [[ "$revision" != "$DSH_ARDUPILOT_COMMIT" ]]; then
  echo "ArduPilot HEAD must match $DSH_ARDUPILOT_COMMIT; run bash setup/fetch_ardupilot.sh --build" >&2
  exit 1
fi
signature=$( { printf '%s\n' "$revision"; cat "${patches[@]}"; } | sha256sum | cut -d ' ' -f 1)

if [[ ${1:---build} = --check ]]; then
  [[ -x "$destination" && -f "$destination.sha256" && $(< "$destination.sha256") = "$signature" ]]
  exit
fi
[[ ${1:---build} = --build ]] || { echo "Usage: $0 [--build|--check]" >&2; exit 2; }

applied=()
backup=
restore() {
  if [[ -n "$backup" ]]; then
    mv -f -- "$backup" "$binary"
  fi
  for ((i = ${#applied[@]} - 1; i >= 0; --i)); do
    git apply -R "${applied[i]}"
  done
}
trap restore EXIT

for patch in "${patches[@]}"; do
  if git apply -R --check "$patch" 2>/dev/null; then
    continue
  fi
  git apply "$patch"
  applied+=("$patch")
done

if [[ -x "$binary" ]]; then
  backup_file=$(mktemp "${binary}.backup.XXXXXX")
  if ! cp -p -- "$binary" "$backup_file"; then
    rm -f -- "$backup_file"
    exit 1
  fi
  backup="$backup_file"
fi

log="$ARDUPILOT_ROOT/build/sitl-native.log"
mkdir -p "$(dirname "$log")"
echo "Building native-state ArduCopter SITL at ${revision:0:12}"
if ! { ./waf configure --board sitl && ./waf copter -j "${JOBS:-4}"; } > "$log" 2>&1; then
  tail -30 "$log" >&2
  exit 1
fi
install -m 755 "$binary" "$destination.new"
mv -f -- "$destination.new" "$destination"
printf '%s\n' "$signature" > "$destination.sha256"
