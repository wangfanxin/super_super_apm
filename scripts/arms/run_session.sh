#!/usr/bin/env bash
# Run the same SUPER/PVA setup on each requested sortie.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
. "$root/setup/env.sh"
export WORLD_NAME=${WORLD_NAME:-forest_hex20_dense.yaml}
if [[ -n ${WAYPOINTS:-} ]]; then
    WAYPOINTS=$(realpath -e -- "$WAYPOINTS")
    export WAYPOINTS
fi
tag=${TAG_PREFIX:-demo}
sorties=${SORTIES:-1}
attempts=${ATTEMPTS:-1}
if [[ ${DRY_RUN:-0} = 1 ]]; then
    printf 'world=%s config=%s sorties=%s attempts=%s\n' "$WORLD_NAME" "${SUPER_CONFIG:-super_planner_sitl_4ms.yaml}" "$sorties" "$attempts"
    if [[ -n ${WAYPOINTS:-} ]]; then printf 'waypoints=%s\n' "$WAYPOINTS"; fi
    exit 0
fi
rc=0
for ((i = 1; i <= sorties; ++i)); do
    printf -v sortie '%s-%02d' "$tag" "$i"
    bash "$root/scripts/fly_hex.sh" "$sortie" "$attempts" || rc=1
done
exit "$rc"
