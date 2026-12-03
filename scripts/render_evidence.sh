#!/usr/bin/env bash
# Regenerate the current figure gallery in the recorded run directory.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
. "$root/setup/env.sh"
tag=${1:-demo-01-01}
python3 "$root/scripts/plot_sitl.py" --run "$LIO_LOGS/missionA-$tag"
