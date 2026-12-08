#!/usr/bin/env bash
# Stop the recording started by ss1_record_start.sh and download it to ~/livo_ws/bags/<name>
set -u
cd "$(dirname "$0")"
NAME=$(cat "$HOME/livo_ws/bags/.ss1_recording"); OUT=$HOME/livo_ws/bags/$NAME
echo "stop $NAME at $(date +%H:%M:%S)"
python3 - <<PY
import paramiko, time, os;c=paramiko.SSHClient();c.set_missing_host_key_policy(paramiko.AutoAddPolicy());c.connect(os.environ.get('SS1_HOST', '192.168.166.10'),username=os.environ.get('SS1_USER', 'amov'),password=os.environ.get('SS1_PASS', 'amov'),look_for_keys=False,allow_agent=False,timeout=10)
B='/home/amov/bags/${NAME}'
c.exec_command(f'touch {B}.stop')
for _ in range(120):
    _,o,_=c.exec_command(f"grep -c '^done' {B}.log")
    if o.read().decode().strip() not in ('', '0'): break
    time.sleep(1)
_,o,_=c.exec_command(f'tail -2 {B}.log'); print(o.read().decode())
s=c.open_sftp(); os.makedirs('$OUT', exist_ok=True)
for f in s.listdir(B): s.get(B+'/'+f, '$OUT/'+f)
PY
rm -f "$HOME/livo_ws/bags/.ss1_recording"
set +u; source /opt/ros/humble/setup.bash; set -u
ros2 bag info "$OUT" | grep -E "Duration|Count"; du -sh "$OUT"; echo "bag: $OUT"
