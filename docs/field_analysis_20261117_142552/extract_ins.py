"""Read DETA100 JSON records offline and inspect the actual 0x50/0x53 gates."""
from collections import Counter
import json
from pathlib import Path
import sqlite3

from rclpy.serialization import deserialize_message
from std_msgs.msg import String

OUT = Path(__file__).resolve().parent
BAG = OUT.parent.parent / 'bags/navigation_20261117_142552'
records = []
counts = Counter()
for db in sorted(BAG.glob('*.db3')):
    with sqlite3.connect(db.resolve().as_uri() + '?mode=ro', uri=True) as conn:
        topic = conn.execute("SELECT id FROM topics WHERE name='/ins/raw'").fetchone()[0]
        for timestamp, data in conn.execute(
                'SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp', (topic,)):
            x = json.loads(deserialize_message(data, String).data)
            name = x['msg']
            counts[name] += 1
            if name not in ('MSG_SYS_STATE', 'MSG_STATUS'):
                continue
            f = x['fields']
            rec = {'t': timestamp / 1e9, 'ts': x['ts'], 'name': name,
                   'system': f['SYSTEM_STATUS'] & 65535, 'filter': f['FILTER_STATUS'] & 65535}
            if name == 'MSG_SYS_STATE':
                rec.update(heading=f['HEADING'], vn=f['VELOCITY_NORTH'], ve=f['VELOCITY_EAST'],
                           unix=f['UNIX_TIME'], microseconds=f['MICROSECONDS'],
                           gnss_fix=(rec['filter'] >> 4) & 15)
            records.append(rec)
    print('Read raw INS', db.name, flush=True)
(OUT / 'ins_status_records.json').write_text(json.dumps(records, separators=(',', ':')))
status = None
gate_counts = Counter()
changes = []
previous = None
for x in records:
    if x['name'] == 'MSG_STATUS':
        status = x
        ready = bool(x['filter'] & 4)
        if ready != previous:
            changes.append({'t': x['t'], 'ready': ready, 'filter': x['filter']})
            previous = ready
        continue
    reasons = []
    if x['system']:
        reasons.append('system')
    if x['filter'] & 3 != 3:
        reasons.append('filter')
    if x['gnss_fix'] != 6:
        reasons.append('gnss')
    if status is None:
        reasons.append('unknown_initial_status')
    elif not 0 <= x['ts'] - status['ts'] <= 1:
        reasons.append('status_age')
    elif not status['filter'] & 4:
        reasons.append('heading_uninitialized')
    gate_counts['+'.join(reasons) if reasons else 'pass'] += 1
result = {'raw_message_counts': dict(counts), 'counts': dict(gate_counts), 'bit2_changes': changes,
          'limitation': 'Reconstructed from recorder ordering, not the actual postprocessor callback ordering.'}
(OUT / 'ins_gate_summary.json').write_text(json.dumps(result, indent=2) + '\n')
print(json.dumps(result, indent=2))
