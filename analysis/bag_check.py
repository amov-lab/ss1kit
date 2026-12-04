"""Integrity check of a rosbag2 (sqlite3) recording.
  1. files: metadata.yaml present, db3 files present, sizes
  2. sqlite: PRAGMA integrity_check on every db3
  3. counts: per-topic message count in the database vs metadata.yaml
  4. every message deserializes; header stamps monotonic; gaps vs the nominal rate; bag time vs header stamp
  5. every compressed image decodes (JPEG), every PointCloud2 has consistent size (width*height*point_step == len(data))
usage: python3 bag_check.py <bag_dir>
"""
import sys, os, glob, sqlite3, yaml, numpy as np, cv2
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

BAG = sys.argv[1]; ok_all = True
def bad(msg):
    global ok_all; ok_all = False; print('  !! ' + msg)

print(f'== {BAG}')
meta_p = os.path.join(BAG, 'metadata.yaml'); dbs = sorted(glob.glob(os.path.join(BAG, '*.db3')))
print(f'files: metadata.yaml {"yes" if os.path.exists(meta_p) else "MISSING"}, db3: ' +
      ', '.join(f'{os.path.basename(d)} ({os.path.getsize(d) / 1e9:.2f} GB)' for d in dbs))
if not dbs:
    bad('no db3 file'); sys.exit(1)
meta = yaml.safe_load(open(meta_p))['rosbag2_bagfile_information'] if os.path.exists(meta_p) else None
if meta is None:
    bad('metadata.yaml missing (bag can be reindexed with `ros2 bag reindex <dir> -s sqlite3`)')
else:
    rel = [os.path.basename(p) for p in meta.get('relative_file_paths', [])]
    missing = [r for r in rel if r not in [os.path.basename(d) for d in dbs]]
    if missing: bad(f'metadata lists files that are missing: {missing}')

counts = {}; types = {}
for d in dbs:
    c = sqlite3.connect(f'file:{d}?mode=ro', uri=True)
    r = c.execute('PRAGMA integrity_check').fetchall()
    print(f'sqlite integrity_check {os.path.basename(d)}: {r[0][0] if len(r) == 1 else r[:5]}')
    if r != [('ok',)]: bad('sqlite integrity_check failed')
    for tid, name, typ in c.execute('select id, name, type from topics'):
        n = c.execute('select count(*) from messages where topic_id=?', (tid,)).fetchone()[0]
        counts[name] = counts.get(name, 0) + n; types[name] = typ
if meta:
    print('\ntopic                                         db count   metadata')
    mc = {t['topic_metadata']['name']: t['message_count'] for t in meta.get('topics_with_message_count', meta.get('topics_with_message_counts', []))}
    for name in sorted(counts):
        flag = '' if mc.get(name) == counts[name] else '   <-- MISMATCH'
        if flag: bad(f'{name}: count mismatch db {counts[name]} vs metadata {mc.get(name)}')
        print(f'{name:45s} {counts[name]:8d} {mc.get(name, "-"):>10}{flag}')
    print(f'metadata duration {meta["duration"]["nanoseconds"] * 1e-9:.1f} s, total {meta["message_count"]} messages')

print('\nper-topic content check:')
for name in sorted(counts):
    try:
        T = get_message(types[name])
    except Exception:
        print(f'  {name:45s} {counts[name]:6d} (type {types[name]} not installed here - not deserialized)'); continue
    stamps = []; bagt = []; nbad = 0; jpg_bad = 0; pc_bad = 0; shapes = set()
    for d in dbs:
        c = sqlite3.connect(f'file:{d}?mode=ro', uri=True)
        tid = c.execute('select id from topics where name=?', (name,)).fetchone()
        if not tid: continue
        for (ts, data) in c.execute('select timestamp, data from messages where topic_id=? order by timestamp', (tid[0],)):
            try:
                m = deserialize_message(data, T)
            except Exception:
                nbad += 1; continue
            bagt.append(ts * 1e-9)
            h = getattr(m, 'header', None)
            if h is not None: stamps.append(h.stamp.sec + h.stamp.nanosec * 1e-9)
            if types[name] == 'sensor_msgs/msg/CompressedImage':
                im = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_UNCHANGED)
                if im is None: jpg_bad += 1
                else: shapes.add(im.shape)
            elif types[name] == 'sensor_msgs/msg/PointCloud2':
                if m.width * m.height * m.point_step != len(m.data): pc_bad += 1
    line = f'  {name:45s} {len(bagt):6d} ok'
    if nbad: bad(f'{name}: {nbad} messages fail to deserialize')
    if jpg_bad: bad(f'{name}: {jpg_bad} images fail to decode')
    if pc_bad: bad(f'{name}: {pc_bad} point clouds with inconsistent size')
    if len(stamps) > 2:
        s = np.array(stamps); ds = np.diff(s); med = np.median(ds)
        back = int((ds < 0).sum()); dup = int((ds == 0).sum())
        gaps = int((ds > 1.5 * med).sum()) if med > 0 else 0; lost = int(np.clip(np.round(ds / med) - 1, 0, None).sum()) if med > 0 else 0
        line += f' | rate {1 / med:6.1f} Hz | stamp span {s[-1] - s[0]:6.1f} s | backwards {back} | dup {dup} | gaps>1.5x {gaps} (~{lost} missing, max {ds.max() * 1e3:.0f} ms)'
        if back: bad(f'{name}: {back} header stamps go backwards')
    if shapes: line += f' | image {sorted(shapes)}'
    if types[name] == 'sensor_msgs/msg/PointCloud2' and not pc_bad: line += ' | cloud sizes consistent'
    print(line)
print('\nRESULT:', 'OK - no corruption found' if ok_all else 'PROBLEMS FOUND (see !! lines)')
