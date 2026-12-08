#!/bin/bash
# [ss1] Install the FAST-LIVO2 web console on an SS1 (S1) without internet access, then start it.
# Needs on the PC: frontend/dist (npm run build) and ss1/wheels-aarch64/*.whl (Python 3.10 aarch64 wheels, see README).
# Needs on the S1: FAST-LIVO2 deployed (~/livo_ws), ~/ss1_record_bag.py, ~/.venvs/spirecv (provides pip).
# Result on the S1: ~/ss1web/{backend, pylib, run_ss1web.sh}; old ~/ss1web moved to ~/ss1web.bak_<time>.
# usage: ss1/install_s1.sh [host=192.168.166.10]
set -e
R=$(cd "$(dirname "$0")/.." && pwd); HOST=${1:-${SS1_HOST:-192.168.166.10}}; W=${WHEELS:-$R/ss1/wheels-aarch64}
[ -f "$R/frontend/dist/index.html" ] || { echo "build the frontend first (cd frontend && npm run build)"; exit 1; }
ls $W/*.whl >/dev/null 2>&1 || { echo "no wheels in $W"; exit 1; }
T=$(mktemp -d); mkdir -p $T/ss1web/backend $T/ss1web/wheels
cp -r $R/backend/app $R/backend/ss1 $T/ss1web/backend/; cp -r $R/frontend/dist $T/ss1web/backend/static
cp $R/ss1/run_ss1web.sh $T/ss1web/; cp $W/*.whl $T/ss1web/wheels/; find $T -name __pycache__ -prune -exec rm -rf {} +
tar czf $T/ss1web.tgz -C $T ss1web
python3 - "$HOST" "$T/ss1web.tgz" <<'PY'
import os, paramiko, sys, time
c = paramiko.SSHClient(); c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect(sys.argv[1], username=os.environ.get('SS1_USER', 'amov'), password=os.environ.get('SS1_PASS', 'amov'), look_for_keys=False, allow_agent=False, timeout=8)
run = lambda cmd, t=300: (lambda r: r[1].read().decode() + r[2].read().decode())(c.exec_command(cmd, timeout=t))
c.open_sftp().put(sys.argv[2], '/tmp/ss1web.tgz')
run("kill -INT $(pgrep -f '[u]vicorn app.main:app') 2>/dev/null; sleep 2; true")
print(run("""cd ~ && { [ -d ss1web ] && mv ss1web ss1web.bak_$(date +%m%d_%H%M%S) || true; } && tar xzmf /tmp/ss1web.tgz && rm /tmp/ss1web.tgz &&
~/.venvs/spirecv/bin/python -m pip install -q --no-index --find-links ~/ss1web/wheels --target ~/ss1web/pylib \
  fastapi uvicorn[standard] websockets pydantic-settings psutil 2>&1 | tail -2 && rm -rf ~/ss1web/wheels &&
bash -c 'source /opt/ros/humble/setup.bash; PYTHONPATH=~/ss1web/pylib:$PYTHONPATH python3 -c "import fastapi, uvicorn, pydantic_settings, psutil, rclpy, numpy; print(\\"python deps ok\\")"'"""))
if run("systemctl is-enabled ss1web.service 2>/dev/null").strip() == 'enabled':
    # ss1web.service has Restart=always: ending the server process makes systemd start the new code (no sudo needed)
    run("kill -INT $(pgrep -f '[u]vicorn app.main:app') 2>/dev/null; true"); time.sleep(8)
    print(run("systemctl is-active ss1web.service"))
else:
    c.exec_command('cd ~/ss1web; setsid nohup ./run_ss1web.sh > ~/ss1web/ss1web.log 2>&1 < /dev/null &')
time.sleep(8)
print(run("ss -ltn | grep -q ':8000 ' && echo \"web console: http://$(ip -4 -o addr show eth0 | awk '{print $4}' | cut -d/ -f1):8000/\" || tail -5 ~/ss1web/ss1web.log"))
PY
rm -rf $T
