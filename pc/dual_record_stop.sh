#!/usr/bin/env bash
# Stop the recording started by dual_record_start.sh, download the SS1 bag, print bag info.
set -u
cd "$(dirname "$0")"
WS=$HOME/livo_ws; NAME=$(cat "$WS/bags/.dual_recording"); OUT=$WS/bags/$NAME
set +u; source /opt/ros/humble/setup.bash; set -u
echo "stop $NAME at $(date +%H:%M:%S)"
pkill -INT -f "[r]os2 bag record -s sqlite3 -o $OUT/odin1"
python3 - <<PY
import paramiko, time, os;c=paramiko.SSHClient();c.set_missing_host_key_policy(paramiko.AutoAddPolicy());c.connect(os.environ.get('SS1_HOST', '192.168.166.10'),username=os.environ.get('SS1_USER', 'amov'),password=os.environ.get('SS1_PASS', 'amov'),look_for_keys=False,allow_agent=False,timeout=10)
B='/home/amov/bags/${NAME}_ss1'
c.exec_command(f'touch {B}.stop')
for _ in range(120):   # wait until the recorder closed the bag
    _,o,_=c.exec_command(f"grep -c '^done' {B}.log"); 
    if o.read().decode().strip() not in ('', '0'): break
    time.sleep(1)
_,o,_=c.exec_command(f'tail -2 {B}.log'); print(o.read().decode())
s=c.open_sftp(); d='$OUT/ss1'; os.makedirs(d,exist_ok=True)
for f in s.listdir(B): s.get(B+'/'+f, d+'/'+f)
PY
for i in $(seq 30); do pgrep -f "[r]os2 bag record -s sqlite3 -o $OUT/odin1" >/dev/null || break; sleep 1; done
rm -f "$WS/bags/.dual_recording"
ros2 bag info "$OUT/odin1" | grep -E "Duration|Count"; ros2 bag info "$OUT/ss1" | grep -E "Duration|Count"
du -sh "$OUT"/*; echo "bags: $OUT"
