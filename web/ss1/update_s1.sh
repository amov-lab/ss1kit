#!/bin/bash
# [ss1] Push backend (app, ss1 accumulator, built frontend) to an S1 that already has ~/ss1web (pylib installed) and
# restart the web console. usage: ss1/update_s1.sh [host=192.168.166.10]   (run after `npm run build` in frontend/)
set -e
R=$(cd "$(dirname "$0")/.." && pwd); HOST=${1:-${SS1_HOST:-192.168.166.10}}; T=$(mktemp -d)
mkdir -p $T/ss1web/backend; cp -r $R/backend/app $R/backend/ss1 $T/ss1web/backend/; cp -r $R/frontend/dist $T/ss1web/backend/static
cp $R/ss1/run_ss1web.sh $T/ss1web/; find $T -name __pycache__ -prune -exec rm -rf {} +
tar czf $T/u.tgz -C $T ss1web
python3 - "$HOST" "$T/u.tgz" <<'PY'
import os, paramiko, sys, time
c = paramiko.SSHClient(); c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect(sys.argv[1], username=os.environ.get('SS1_USER', 'amov'), password=os.environ.get('SS1_PASS', 'amov'), look_for_keys=False, allow_agent=False, timeout=8)
run = lambda cmd, t=120: (lambda r: r[1].read().decode() + r[2].read().decode())(c.exec_command(cmd, timeout=t))
c.open_sftp().put(sys.argv[2], '/tmp/ss1web_update.tgz')
print(run("cd ~ && rm -rf ss1web/backend/app ss1web/backend/static ss1web/backend/ss1 && tar xzmf /tmp/ss1web_update.tgz && rm /tmp/ss1web_update.tgz && echo files-updated"))
if run("systemctl is-enabled ss1web.service 2>/dev/null").strip() == 'enabled':
    # ss1web.service has Restart=always: ending the server process makes systemd start the new code (no sudo needed)
    run("kill -INT $(pgrep -f '[u]vicorn app.main:app') 2>/dev/null; true"); time.sleep(8)
    print(run("systemctl is-active ss1web.service"))
else:
    run("kill -INT $(pgrep -f '[u]vicorn app.main:app') 2>/dev/null; sleep 3; kill -9 $(pgrep -f '[u]vicorn app.main:app') 2>/dev/null; true")
    c.exec_command('cd ~/ss1web; setsid nohup ./run_ss1web.sh > ~/ss1web/ss1web.log 2>&1 < /dev/null &')
time.sleep(6)
print(run("ss -ltn | grep ':8000 ' >/dev/null && echo 'web console up on :8000' || tail -5 ~/ss1web/ss1web.log"))
PY
rm -rf $T
