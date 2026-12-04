#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source_kind="${1:?choose lio or mocap}"
shift
case "$source_kind" in
    lio|mocap) ;;
    *) echo "Choose the lio or mocap real deployment." >&2; exit 2 ;;
esac
site="${REAL_ENV:-$root/${source_kind}_real_deploy/site.env}"
if [[ ! -r "$site" ]]; then
    echo "Copy ${source_kind}_real_deploy/site.env.example to site.env and set the site inputs." >&2
    exit 2
fi
set -a
. "$site"
set +a
export MODE=real REAL_SOURCE="$source_kind"
. "$root/setup/env.sh"
export ROS_DOMAIN_ID="${REAL_ROS_DOMAIN_ID:-31}" ROS_LOCALHOST_ONLY=1 MAVLINK20=1
if [[ -r "$WS_SUPER/install/setup.bash" ]]; then
    . "$WS_SUPER/install/setup.bash"
fi
if [[ -r "$LIO_WS/install/setup.bash" ]]; then
    . "$LIO_WS/install/setup.bash"
fi
if [[ "${1:-}" == --check ]]; then
    exec python3 "$root/setup/real_session.py" "$source_kind" "$@"
fi
mkdir -p "$LIO_LOGS"
exec flock --no-fork -n -E 73 "$LIO_LOGS/.session.lock" python3 "$root/setup/real_session.py" "$source_kind" "$@"
