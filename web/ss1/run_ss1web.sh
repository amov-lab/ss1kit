#!/bin/bash
# [ss1] Start the FAST-LIVO2 web console on the SS1 (S1).  Open http://<S1 IP>:8000/ in a browser on the wired PC.
# Layout: ~/ss1web/{backend/{app,ss1,static}, pylib (offline-installed Python packages), run_ss1web.sh}
# Runs on the little cores 0-3 (FAST-LIVO2 uses 4-7); listens on the wired interface only (SS1WEB_HOST, default eth0's IPv4).
D=$(cd "$(dirname "$0")" && pwd)
source /opt/ros/humble/setup.bash
[ -f "$HOME/livo_ws/env.sh" ] && source "$HOME/livo_ws/env.sh"
export PYTHONPATH="$D/pylib${PYTHONPATH:+:$PYTHONPATH}"
HOST=${SS1WEB_HOST:-$(ip -4 -o addr show eth0 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | head -1)}
HOST=${HOST:-0.0.0.0}; PORT=${SS1WEB_PORT:-8000}
cd "$D/backend"
echo "ss1web: http://$HOST:$PORT/  ($(date '+%F %T'))"
exec taskset -c 0-3 python3 -m uvicorn app.main:app --host "$HOST" --port "$PORT" --log-level warning
