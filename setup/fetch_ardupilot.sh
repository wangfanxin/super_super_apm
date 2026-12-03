#!/usr/bin/env bash
# Fetch and optionally build the pinned, unpatched ArduPilot SITL.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
. "$here/env.sh"

case ${1:-} in
    ""|--build) ;;
    *) printf 'Usage: %s [--build]\n' "$0" >&2; exit 2 ;;
esac

repo=${ARDUPILOT_REPO:-$DSH_ARDUPILOT_REPO}
pin=$DSH_ARDUPILOT_COMMIT
if [ ! -e "$ARDUPILOT_ROOT/.git" ]; then
    mkdir -p "$ARDUPILOT_ROOT"
    if [ -n "$(ls -A -- "$ARDUPILOT_ROOT")" ]; then
        printf 'ArduPilot directory is not an empty directory or a Git checkout: %s\n' "$ARDUPILOT_ROOT" >&2
        exit 1
    fi
    git -C "$ARDUPILOT_ROOT" init
    git -C "$ARDUPILOT_ROOT" remote add origin "$repo"
fi
cd "$ARDUPILOT_ROOT"
if ! git diff --quiet || ! git diff --cached --quiet; then
    printf 'ArduPilot checkout has uncommitted changes: %s\n' "$ARDUPILOT_ROOT" >&2
    exit 1
fi
if ! git cat-file -e "$pin^{commit}" 2>/dev/null; then
    git fetch --depth 1 origin "$pin"
fi
git checkout --detach "$pin"
git submodule update --init --recursive --depth 1 --jobs "${JOBS:-4}"
[[ $(git rev-parse HEAD) == "$pin" ]]

if [ "${1:-}" = "--build" ]; then
    ./waf configure --board sitl
    ./waf copter -j "${JOBS:-4}"
    test -x build/sitl/bin/arducopter
fi
printf 'ArduPilot %s in %s\n' "$(git rev-parse --short HEAD)" "$ARDUPILOT_ROOT"
