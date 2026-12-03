#!/usr/bin/env bash
# Fetch and optionally build the pinned, unpatched ArduPilot SITL.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
. "$here/env.sh"

repo=${ARDUPILOT_REPO:-https://github.com/ArduPilot/ardupilot.git}
pin=${ARDUPILOT_COMMIT:-dbe792162d06cab66c3475fd5556bf7a120f119e}
if [ ! -d "$ARDUPILOT_ROOT/.git" ]; then
    mkdir -p "$ARDUPILOT_ROOT"
    git -C "$ARDUPILOT_ROOT" init
    git -C "$ARDUPILOT_ROOT" remote add origin "$repo"
fi
cd "$ARDUPILOT_ROOT"
if ! git cat-file -e "$pin^{commit}" 2>/dev/null; then
    git fetch --depth 1 origin "$pin"
fi
git checkout --detach "$pin"
git submodule update --init --recursive --depth 1 --jobs "${JOBS:-4}"

if [ "${1:-}" = "--build" ]; then
    ./waf configure --board sitl
    ./waf copter -j "${JOBS:-4}"
    test -x build/sitl/bin/arducopter
fi
printf 'ArduPilot %s in %s\n' "$(git rev-parse --short HEAD)" "$ARDUPILOT_ROOT"
