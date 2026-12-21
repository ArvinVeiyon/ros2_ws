"""QGC <-> companion NDJSON wire contract v1 for PREVIEW_ONLY. Pure Python.

Agreed as written by Windows Codex (inbox/2026-12-22_preview_service_design.md, step 3)
plus two reasons I added (outbox reply sec. 3.5): HEADING_UNTRUSTED, ALREADY_AT_GOAL.
Strict: unknown fields, duplicate keys, other operations, malformed or oversized input
are REJECTED. Every event carries the same envelope.
"""

import json
import math
from datetime import datetime, timezone

VERSION = 1
MAX_REQUEST_BYTES = 64 * 1024
MAX_EVENT_BYTES = 1024 * 1024
MAX_VERTICES = 512
MAX_CLOCK_SKEW_S = 30.0          # proposed; QGC and Terra are both NTP-synced

STATUSES = ('REJECTED', 'ACK', 'PLANNING', 'READY', 'PARTIAL', 'BLOCKED', 'INVALIDATED')
PREFLIGHT_REASONS = ('INVALID_REQUEST', 'UNSUPPORTED_VERSION', 'STALE_REQUEST', 'DUPLICATE_ID',
                     'INVALID_POLYGON', 'OUTSIDE_BOUNDARY', 'EXCLUSION', 'POSE_INVALID',
                     'GPS_DEGRADED', 'SENSOR_STALE', 'RC_TAKEOVER', 'PLANNER_UNAVAILABLE',
                     'HEADING_UNTRUSTED', 'ALREADY_AT_GOAL', 'GOAL_OCCUPIED', 'START_OCCUPIED',
                     'START_OUTSIDE_MAP')
RESULT_REASONS = ('OK', 'TERRAIN_UNASSESSED', 'UNKNOWN_COVERAGE', 'GOAL_OUTSIDE_MAP', 'NO_VALID_PATH',
                  'FOOTPRINT_CONFLICT', 'UNSAFE_TERRAIN', 'GOAL_OCCUPIED', 'START_OCCUPIED',
                  'ENDPOINT_MISMATCH', 'KINEMATIC_LIMIT')
REVOKE_REASONS = ('ESTIMATOR_RESET', 'ALIGNMENT_JUMP', 'CLOCK_ERROR', 'LINK_LOST', 'SUPERSEDED',
                  'MAP_CHANGED', 'CANCELLED', 'INVALID_RESULT', 'TIMEOUT', 'ACTION_REJECTED',
                  'UNMAPPED_NAV2_ERROR', 'TF_ERROR', 'INVALID_PLANNER', 'UNKNOWN', 'GPS_DEGRADED',
                  'SENSOR_STALE', 'HEADING_UNTRUSTED', 'INTERNAL_ERROR', 'START_OUTSIDE_MAP')
REQUEST_KEYS = {'version', 'operation', 'request_id', 'timestamp_utc', 'frame', 'goal',
                'boundary', 'exclusions'}


class RequestError(Exception):
    def __init__(self, reason, detail, request_id=None):
        super().__init__(f'{reason}: {detail}')
        self.reason, self.detail, self.request_id = reason, detail, request_id


def _no_dupes(pairs):
    d = {}
    for k, v in pairs:
        if k in d:
            raise RequestError('INVALID_REQUEST', f'duplicate key {k!r}')
        d[k] = v
    return d


def _point(o, where):
    if not isinstance(o, dict) or set(o) != {'lat', 'lon'}:
        raise RequestError('INVALID_REQUEST', f'{where}: need exactly lat, lon')
    lat, lon = o['lat'], o['lon']
    if isinstance(lat, bool) or isinstance(lon, bool) or not isinstance(lat, (int, float)) \
            or not isinstance(lon, (int, float)):
        raise RequestError('INVALID_REQUEST', f'{where}: lat/lon must be numbers')
    if not (math.isfinite(lat) and math.isfinite(lon) and -90 <= lat <= 90 and -180 <= lon <= 180):
        raise RequestError('INVALID_REQUEST', f'{where}: out of range')
    return float(lat), float(lon)


def parse_utc(s):
    if not isinstance(s, str) or not s.endswith('Z'):
        raise RequestError('INVALID_REQUEST', 'timestamp_utc must be ISO-8601 UTC ending in Z')
    try:
        return datetime.fromisoformat(s[:-1] + '+00:00').timestamp()
    except ValueError:
        raise RequestError('INVALID_REQUEST', 'timestamp_utc unparseable') from None


def parse_request(line, now_utc_s):
    """One NDJSON line (bytes or str) -> validated dict. Raises RequestError.
    Geometry here is only syntactic; planar checks happen after projection."""
    raw = line.encode() if isinstance(line, str) else line
    if len(raw) > MAX_REQUEST_BYTES:
        raise RequestError('INVALID_REQUEST', f'{len(raw)} bytes > {MAX_REQUEST_BYTES}')
    try:
        req = json.loads(raw, object_pairs_hook=_no_dupes, parse_constant=lambda c: math.nan)
    except RequestError:
        raise
    except (ValueError, UnicodeDecodeError) as e:
        raise RequestError('INVALID_REQUEST', f'not JSON: {e}') from None
    if not isinstance(req, dict):
        raise RequestError('INVALID_REQUEST', 'top level must be an object')
    rid = req.get('request_id') if isinstance(req.get('request_id'), str) else None
    try:
        if req.get('version') != VERSION:
            raise RequestError('UNSUPPORTED_VERSION', f"version {req.get('version')!r}")
        extra = set(req) - REQUEST_KEYS
        missing = REQUEST_KEYS - set(req)
        if extra or missing:
            raise RequestError('INVALID_REQUEST', f'unknown {sorted(extra)} / missing {sorted(missing)}')
        if req['operation'] != 'PREVIEW_ONLY':
            raise RequestError('INVALID_REQUEST', f"operation {req['operation']!r}")
        if not isinstance(rid, str) or not (1 <= len(rid) <= 64) or not rid.isprintable():
            raise RequestError('INVALID_REQUEST', 'request_id must be 1-64 printable chars')
        if req['frame'] != 'WGS84':
            raise RequestError('INVALID_REQUEST', f"frame {req['frame']!r}")
        t = parse_utc(req['timestamp_utc'])
        if abs(now_utc_s - t) > MAX_CLOCK_SKEW_S:
            raise RequestError('STALE_REQUEST', f'{now_utc_s - t:+.1f} s from companion UTC')
        goal = _point(req['goal'], 'goal')
        if not isinstance(req['boundary'], list) or not isinstance(req['exclusions'], list):
            raise RequestError('INVALID_REQUEST', 'boundary and exclusions must be lists')
        boundary = [_point(p, f'boundary[{i}]') for i, p in enumerate(req['boundary'])]
        exclusions = []
        for k, ring in enumerate(req['exclusions']):
            if not isinstance(ring, list):
                raise RequestError('INVALID_REQUEST', f'exclusions[{k}] must be a list')
            exclusions.append([_point(p, f'exclusions[{k}][{i}]') for i, p in enumerate(ring)])
        n = len(boundary) + sum(len(r) for r in exclusions)
        if n > MAX_VERTICES:
            raise RequestError('INVALID_REQUEST', f'{n} vertices > {MAX_VERTICES}')
        if len(boundary) < 3:
            raise RequestError('INVALID_POLYGON', 'boundary needs >= 3 vertices')
    except RequestError as e:
        e.request_id = rid
        raise
    return {'request_id': rid, 'timestamp_utc': t, 'goal': goal, 'boundary': boundary,
            'exclusions': exclusions}


def utc_iso(t):
    return datetime.fromtimestamp(t, tz=timezone.utc).strftime('%Y-%m-%dT%H:%M:%S.%f')[:-3] + 'Z'


def event(request_id, seq, now_utc_s, status, reason, *, ttl_ms=None, origin_id=None,
          session_id=None, epoch=None, snapshot_id=None, nav2_code=None, source=None, pose=None,
          coverage=None, route=None, terrain_cells=None, detail=None):
    """The one envelope every event uses. Unavailable metadata = null; no geometry = []."""
    if status not in STATUSES:
        raise ValueError(f'status {status}')
    e = {'version': VERSION, 'request_id': request_id, 'seq': seq, 'timestamp_utc': utc_iso(now_utc_s),
         'ttl_ms': ttl_ms, 'origin_id': origin_id, 'session_id': session_id,
         'epoch': None if epoch is None else str(epoch),          # decimal string for Qt
         'snapshot_id': snapshot_id, 'status': status, 'reason': reason, 'nav2_code': nav2_code,
         'source': source, 'pose': pose, 'heading_policy': 'START_TO_PIN',
         'coverage': coverage or {'lidar': 'UNKNOWN', 'terrain': 'UNASSESSED', 'oldest_age_ms': None},
         'route': route or {'verified': [], 'provisional': []},
         'terrain_cells': terrain_cells or [], 'detail': detail}
    s = json.dumps(e, separators=(',', ':'), allow_nan=False)
    if len(s.encode()) > MAX_EVENT_BYTES:
        raise ValueError('event too large')
    return s


# Installed ComputePathToPose codes (Nav2 1.3.12) -> what the service does with them.
NAV2_NAMES = {0: 'NONE', 200: 'UNKNOWN', 201: 'INVALID_PLANNER', 202: 'TF_ERROR',
              203: 'START_OUTSIDE_MAP', 204: 'GOAL_OUTSIDE_MAP', 205: 'START_OCCUPIED',
              206: 'GOAL_OCCUPIED', 207: 'TIMEOUT', 208: 'NO_VALID_PATH'}


def map_nav2(code, planner_pass):
    """(action, status, reason) for a planner result code after ACK.
    action: 'VALIDATE' (code 0) | 'TRY_PERMISSIVE' | 'FINAL'."""
    if code == 0:
        return 'VALIDATE', None, None
    if code == 208:
        return ('TRY_PERMISSIVE', None, None) if planner_pass == 'PreviewStrict' \
            else ('FINAL', 'BLOCKED', 'NO_VALID_PATH')
    if code in (205, 206):
        return 'FINAL', 'BLOCKED', NAV2_NAMES[code]
    if code == 204:
        return 'FINAL', 'INVALIDATED', 'MAP_CHANGED'     # pre-check already confirmed the window
    if code == 207:
        return 'FINAL', 'INVALIDATED', 'TIMEOUT'         # never infer an obstruction
    if code in (200, 201, 202, 203):
        return 'FINAL', 'INVALIDATED', NAV2_NAMES[code] if code != 200 else 'UNKNOWN'
    if code == 'ACTION_REJECTED':
        return 'FINAL', 'INVALIDATED', 'ACTION_REJECTED'
    if code == 'DEADLINE':
        return 'FINAL', 'INVALIDATED', 'TIMEOUT'
    return 'FINAL', 'INVALIDATED', 'UNMAPPED_NAV2_ERROR'
