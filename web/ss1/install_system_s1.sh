#!/bin/bash
# [ss1] System part of the web console on an SS1 (needs sudo on the S1; run after ss1/install_s1.sh):
#   ss1web.service        start the web console at boot (KillMode=process: a running FAST-LIVO2 survives restarts)
#   ss1-dds-guard.service restart the driver automatically when the cable is plugged in after the driver started
#   /etc/sudoers.d/ss1web lets the web page's "重启驱动" button run `systemctl restart ss_camera.service` (only that)
# usage: ss1/install_system_s1.sh [host=192.168.166.10]
# undo:  sudo systemctl disable --now ss1web ss1-dds-guard; sudo rm /etc/systemd/system/{ss1web,ss1-dds-guard}.service \
#        /etc/sudoers.d/ss1web /usr/local/sbin/ss1_dds_guard.sh; sudo rm -r /usr/local/lib/ss1; sudo systemctl daemon-reload
set -e
D=$(cd "$(dirname "$0")" && pwd); HOST=${1:-${SS1_HOST:-192.168.166.10}}
python3 - "$HOST" "$D" <<'PY'
import os, paramiko, sys, time
host, d = sys.argv[1], sys.argv[2]
c = paramiko.SSHClient(); c.set_missing_host_key_policy(paramiko.AutoAddPolicy())
c.connect(host, username=os.environ.get('SS1_USER', 'amov'), password=os.environ.get('SS1_PASS', 'amov'), look_for_keys=False, allow_agent=False, timeout=8)
run = lambda cmd, t=120: (lambda r: (r[1].read().decode() + r[2].read().decode()).replace(f"[sudo] password for {os.environ.get('SS1_USER', 'amov')}: ", ''))(c.exec_command(cmd, timeout=t))
s = c.open_sftp()
for f in ('ss1web.service', 'ss1-dds-guard.service', 'ss1_dds_guard.sh', 'ss1_hostid_check.sh', 'ss1web.sudoers'):
    s.put(f'{d}/{f}', f'/tmp/{f}')
S = f"echo {os.environ.get('SS1_PASS', 'amov')} | sudo -S"
print(run(f"""set -e
{S} visudo -cf /tmp/ss1web.sudoers && {S} install -o root -g root -m 440 /tmp/ss1web.sudoers /etc/sudoers.d/ss1web
{S} install -o root -g root -m 755 /tmp/ss1_dds_guard.sh /usr/local/sbin/ss1_dds_guard.sh
{S} install -o root -g root -m 755 -D /tmp/ss1_hostid_check.sh /usr/local/lib/ss1/ss1_hostid_check.sh
{S} install -o root -g root -m 644 /tmp/ss1web.service /tmp/ss1-dds-guard.service /etc/systemd/system/
{S} systemctl daemon-reload
pkill -INT -f '[u]vicorn app.main:app' || true; sleep 2
{S} systemctl enable --now ss1web.service ss1-dds-guard.service 2>&1 | tail -2
rm -f /tmp/ss1web.service /tmp/ss1-dds-guard.service /tmp/ss1_dds_guard.sh /tmp/ss1_hostid_check.sh /tmp/ss1web.sudoers"""))
time.sleep(30)
print(run("systemctl is-active ss1web ss1-dds-guard | tr '\\n' ' '; echo; journalctl -u ss1-dds-guard --no-pager -n 3 -o cat | grep -v pam_unix"))
PY
