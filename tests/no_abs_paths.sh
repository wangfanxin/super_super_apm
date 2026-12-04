#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
pattern='/mnt/d/distill_self|/home/fanxin'
if grep -Ern "$pattern" setup bridge_nodes sim/src scripts tests \
        --include="*.py" --include="*.sh" --exclude="no_abs_paths.sh" | awk '!/:[0-9]+:[[:space:]]*#/ { print; found=1 } END { exit !found }'; then
    echo 'PATH POLICY: FAIL'
    exit 1
fi
echo 'PATH POLICY: PASS'
