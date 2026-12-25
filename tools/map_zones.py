#!/usr/bin/env python3
"""rover-map zones-get / zones-put, the ROZ-NAV2 half: the no-go zones the operator draws in G-Control.

    map_zones.py get <map>            ONE JSON line on stdout
    map_zones.py put <map> < json     {"sha256", "zones": [{"id", "name", "polygon": [[x, y], ...]}], "no_glass": bool}

Contract: ~/pxlabs_docs/codex/outbox/2026-12-25_map_create_contract{,_final}.md. Saved as EXPORT/<map>/nogo.json (what
rover_nav_manager checks) with nogo_mask.{png,yaml} (what Nav2 loads) made first: in between, the manager refuses Start
because the planner does not show the zones. A bad request changes nothing."""
import fcntl
import hashlib
import json
import math
import os
import re
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import loc_job as J  # noqa: E402
import nogo_mask  # noqa: E402  (also puts rover_nav_manager on the path)
from rover_nav_manager.nogo import Zones, distance  # noqa: E402

NAME = re.compile(r'^[A-Za-z0-9_-]{1,40}$')
MAX_BYTES, MAX_ZONES = 256 * 1024, 50
CELL_TOUCH_M = 0.036                             # half a cell's diagonal: the zone reaches into the cell


def refuse(why, code=1, **kw):
    J.say(code, ok=False, error='refused', reason=why, **kw)


def image_sha(name):
    try:
        return hashlib.sha256(open(f'{J.EXPORT}/{name}/{name}.png', 'rb').read()).hexdigest()
    except OSError:
        return None


def crossing(poly):
    """Does the outline cross or touch itself? Neighbouring edges share their corner; they may not fold back."""
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    def on(p, q, r):
        return min(p[0], q[0]) <= r[0] <= max(p[0], q[0]) and min(p[1], q[1]) <= r[1] <= max(p[1], q[1])

    def meet(a, b, c, d):
        s = side(a, b, c), side(a, b, d), side(c, d, a), side(c, d, b)
        if s[0] * s[1] < 0 and s[2] * s[3] < 0:
            return True
        return any(v == 0 and on(*e) for v, e in zip(s, ((a, b, c), (a, b, d), (c, d, a), (c, d, b))))
    n = len(poly)
    for i in range(n):
        a, b, c = poly[i], poly[(i + 1) % n], poly[(i + 2) % n]
        if a == b or side(a, b, c) == 0 and (b[0] - a[0]) * (c[0] - b[0]) + (b[1] - a[1]) * (c[1] - b[1]) < 0:
            return True
        for k in range(i + 2, n):
            if (k + 1) % n != i and meet(a, b, poly[k], poly[(k + 1) % n]):
                return True
    return False


def check(doc):
    """-> list of clean zones; refuses with the reason and the zone's id."""
    zs = doc.get('zones')
    if not isinstance(zs, list) or len(zs) > MAX_ZONES or not isinstance(doc.get('no_glass', False), bool):
        refuse('bad_request', 2, detail=f'"zones" = a list of at most {MAX_ZONES}, "no_glass" = true or false')
    out, seen = [], set()
    for z in zs:
        i = z.get('id') if isinstance(z, dict) else None
        if not isinstance(i, str) or not 1 <= len(i) <= 64:
            refuse('bad_request', 2, detail='every zone needs an "id", text of 1-64 characters')
        if i in seen:
            refuse('duplicate_id', zone=i)
        seen.add(i)
        name, poly = z.get('name', ''), z.get('polygon')
        if not isinstance(name, str) or len(name) > 100:
            refuse('bad_request', 2, zone=i, detail='"name" = text of at most 100 characters')
        if not isinstance(poly, list) or not 3 <= len(poly) <= 50 or not all(
                isinstance(p, list) and len(p) == 2 and all(isinstance(v, (int, float)) and not isinstance(v, bool)
                                                            and math.isfinite(v) and abs(v) < 1e4 for v in p) for p in poly):
            refuse('bad_polygon', zone=i, detail='3 to 50 points [x, y] in map metres')
        poly = [[round(float(x), 4), round(float(y), 4)] for x, y in poly]
        if crossing(poly):
            refuse('bad_polygon', zone=i, detail='crosses or touches itself, or the last point repeats the first')
        out.append({'id': i, 'name': name, 'polygon': poly})
    return out


def file_id(name):
    """Names exactly this version of the zones: map-accept takes it back, so nobody accepts zones they have not seen."""
    try:
        return hashlib.sha256(open(f'{J.EXPORT}/{name}/nogo.json', 'rb').read()).hexdigest()
    except OSError:
        return None


def get(name):
    sha = image_sha(name)
    if sha is None:
        refuse('map_not_exported')
    f = f'{J.EXPORT}/{name}/nogo.json'
    try:
        raw = open(f, 'rb').read()               # shown and named: the same bytes
    except OSError:
        raw = None
    try:
        d = json.loads(raw) if raw is not None else {}
    except ValueError:
        d = {}
    if raw is not None and not (isinstance(d, dict) and isinstance(d.get('zones'), list)):
        refuse('zones_unreadable')
    # saved = the operator has answered for THIS image; other_image = these zones belong to an older picture
    here = d.get('map_sha256') == sha
    J.say(0, ok=True, map=name, sha256=sha, saved=here, other_image=bool(d) and not here,
          zones_id=raw and hashlib.sha256(raw).hexdigest(), zones_sha256=d.get('map_sha256'), zones=d.get('zones', []),
          no_glass=bool(d.get('no_glass')), updated_utc=d.get('updated_utc'))


def put(name):
    raw = sys.stdin.read(MAX_BYTES + 1)
    try:
        doc = json.loads(raw) if len(raw) <= MAX_BYTES else None
    except ValueError:
        doc = None
    if not isinstance(doc, dict):
        refuse('bad_request', 2, detail=f'stdin must be a JSON object of at most {MAX_BYTES} bytes')
    zones, no_glass = check(doc), doc.get('no_glass', False)
    if not zones and not no_glass:
        refuse('no_glass_needed', detail='no zones: the operator has to say that there is no glass here')
    d = f'{J.EXPORT}/{name}'
    if not os.path.isdir(d):
        refuse('map_not_exported')
    with open(d + '/.zones.lock', 'w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        sha = image_sha(name)
        if sha is None:
            refuse('map_not_exported')
        if doc.get('sha256') != sha:
            refuse('sha_mismatch', sha256=sha)
        s = J.read(J.SPOOL + '/status.json')
        if s.get('state') in ('running', 'waiting', 'waiting_position') and time.time() - s.get('stamp_utc', 0) < 5:
            refuse('navigation_running')
        job = J.read(f'{J.MAPS}/{name}.job.json')
        cells = (job.get('cleaned') or {}).get('cells') or []
        for z in zones:
            hit = [c for c in cells if distance(c, z['polygon']) < CELL_TOUCH_M]
            if hit:                              # the rover drove there: the zone or the recording is wrong
                refuse('zone_on_cleaned_cell', zone=z['id'], cells=hit)
        old = J.read(d + '/nogo.json')
        new = {'map': name, 'map_sha256': sha, 'zones': zones, 'no_glass': no_glass}
        try:
            mask, meta, count = nogo_mask.make(d, Zones(new))
        except nogo_mask.Refused as e:
            refuse('map_unusable', detail=str(e))
        for i, n in count.items():
            if n == 0:
                refuse('bad_polygon', zone=i, detail='blocks no cell of the map: outside the picture')
        nogo_mask.save(d, mask, meta)
        same = all(old.get(k) == new[k] for k in ('map_sha256', 'zones')) and bool(old.get('no_glass')) == no_glass
        if not same:                             # unchanged zones stay confirmed
            new['updated_utc'] = time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())
            J.write(d + '/nogo.json', new)
            os.sync()
        zid = file_id(name)
    J.say(0, ok=True, map=name, sha256=sha, zones_id=zid, count=len(zones), changed=not same, blocked_cells=mask.histogram()[0],
          updated_utc=(old if same else new).get('updated_utc'))


if __name__ == '__main__':
    if len(sys.argv) != 3 or sys.argv[1] not in ('get', 'put') or not NAME.match(sys.argv[2]):
        refuse('bad_request', 2, detail='map_zones.py get|put <map>')
    {'get': get, 'put': put}[sys.argv[1]](sys.argv[2])
