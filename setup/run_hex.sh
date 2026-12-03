#!/usr/bin/env bash
# Run and grade the default hexagon avoidance world.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
cd "$root"
bash scripts/check_static.sh
export TAG_PREFIX="${1:-hex}" SORTIES="${2:-2}" ATTEMPTS="${3:-2}"
exec bash scripts/arms/run_session.sh
