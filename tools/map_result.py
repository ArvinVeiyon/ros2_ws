#!/usr/bin/env python3
"""Store map_eval.sh results beside the map, for `rover-map list` / G-Control (which applies the pass rule).

    tools/map_result.py <map.db> <eval dir>=<bag name> [...] [--operator-accepted]

Refuses results of another map file. --operator-accepted only after the operator said so."""
import json
import os
import subprocess
import sys
import time

args = [a for a in sys.argv[1:] if a != '--operator-accepted']
mp, now = os.path.expanduser(args[0]), time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())
sha, runs = subprocess.check_output(['sha256sum', mp], text=True).split()[0], []
for a in args[1:]:
    d, bag = a.rsplit('=', 1)
    if open(f'{d}/inputs.sha256').readline().split()[0] != sha:
        sys.exit(f'{d}: judged another map file')
    if 'INCOMPLETE' in open(f'{d}/summary.txt').read():
        sys.exit(f'{d}: incomplete')
    r = json.load(open(f'{d}/summary.json'))['runs']['reloc_visicp']
    runs.append({'test_bag': bag, 'accepted': r['fixes'], 'total': r['frames_after_first'],
                 'first_fix_s': r['first_fix_s'], 'longest_gap_s': r['gap_after_first_s']})
if not runs:
    sys.exit(__doc__)
out = {'mode': 'visicp', 'db_size': os.path.getsize(mp), 'db_sha256': sha, 'runs': runs, 'checked_utc': now,
       'operator_accepted_utc': now if '--operator-accepted' in sys.argv else None}
f = os.path.splitext(mp)[0] + '.reloc.json'
with open(f + '.tmp', 'w') as h:
    json.dump(out, h, indent=1)
os.replace(f + '.tmp', f)
print(f, json.dumps(out))
