"""PREVIEW_ONLY request logic (step 3). Pure Python; ROS sits behind `ports`.

One request in, a sequence of NDJSON events out (wire.event). Order of checks follows
the Codex design (inbox/2026-12-22_preview_service_design.md) as amended by my reply
(outbox/2026-12-22_reply_preview_service_design.md) and planner v2:

  preflight (REJECTED, no ACK):  parse -> duplicate ID -> alignment fresh + ALIGNED ->
      project to map -> polygons simple / nested / disjoint -> start + pin inside the
      boundary, outside exclusions -> ALREADY_AT_GOAL -> mask applied -> frozen snapshot
      -> start pre-check (205/203) -> goal pre-check (206, ZERO planner calls)
  ACK -> PLANNING
  goal outside the window -> PARTIAL GOAL_OUTSIDE_MAP, pin only, no path
  PreviewStrict (unless the goal is unknown) -> on 208 PreviewPermissive -> map_nav2 table
  validate (kinematics, endpoint) -> swept footprint vs the SAME snapshot -> swept footprint
  vs the boundary/exclusion polygons (continuous geometry, not cells) -> fresh snapshot
  (MAP_CHANGED) -> alignment epoch unchanged -> PARTIAL (never READY: no terrain layer).

ports must provide:
  alignment()      -> status dict from projection_node (state, reason, epoch, session_id,
                      origin_id, eph, stamp[utc s]) or None
  base_map()       -> (x, y, yaw) of the rover in map NOW, or None
  set_mask(boundary_map, exclusions_map, (request_id, epoch, session_id))
                   -> generation ID once the costmap has applied THAT mask, else None
  snapshot(gen)    -> core.Grid (frozen copy of /preview/global_costmap/costmap) received
                      after generation `gen` was applied, with a fresh stamp; else None
  plan(planner_id, start_xyyaw, goal_xyyaw) -> (poses | None, code)   code int or
                      'ACTION_REJECTED' | 'DEADLINE'
  now_utc()        -> float seconds
"""

import math

from . import core, polygons, wire

ALIGNMENT_MAX_AGE_S = 2.0       # projection node heartbeat is 1 Hz; also the max FUTURE skew
TTL_MS = 2000
ALIGN_TO_PREFLIGHT = {'HEADING_UNTRUSTED': 'HEADING_UNTRUSTED', 'GPS_DEGRADED': 'GPS_DEGRADED',
                      'SENSOR_STALE': 'SENSOR_STALE'}


class PreviewService:
    def __init__(self, origin, ports, seen_ids=None):
        self.origin, self.ports = origin, ports
        self.seen = seen_ids if seen_ids is not None else set()

    # ------------------------------------------------------------------ helpers
    def _align_fresh(self, a):
        """The status's own heartbeat stamp is within ALIGNMENT_MAX_AGE_S of now, in EITHER
        direction: an old latched message and a stamp from a stepped clock both fail. (The
        ROS port also drops anything not RECEIVED within that time on a monotonic clock.)"""
        st = a.get('stamp') if isinstance(a, dict) else None
        return isinstance(st, (int, float)) and not isinstance(st, bool) and math.isfinite(st) \
            and abs(self.ports.now_utc() - st) <= ALIGNMENT_MAX_AGE_S

    def _ev(self, ctx, status, reason, **kw):
        ctx['seq'] += 1
        a = ctx.get('align') or {}
        return wire.event(ctx['rid'], ctx['seq'], self.ports.now_utc(), status, reason,
                          ttl_ms=TTL_MS if status in ('READY', 'PARTIAL') else None,
                          origin_id=a.get('origin_id'), session_id=a.get('session_id'),
                          epoch=a.get('epoch'), snapshot_id=ctx.get('snapshot_id'),
                          pose=ctx.get('pose'), **kw)

    def _to_wgs84(self, pts):
        out = []
        for x, y, *_ in pts:
            lat, lon, _ = self.origin.reverse(x, y, 0.0)
            out.append({'lat': round(lat, 7), 'lon': round(lon, 7)})
        return out

    def _footprint_vs_polygons(self, path, boundary, exclusions, grid_res):
        """Continuous check, independent of the costmap: every footprint from core.samples(),
        grown by its motion bound so the samples cover the whole interval, must lie
        strictly inside the boundary and touch no exclusion."""
        for k, px, py, a, grow in core.samples(path, grid_res / 2.0):
            fp = core.footprint_polygon(px, py, a, grow)
            if not polygons.ring_inside(fp, boundary):
                return k, f'boundary at ({px:.2f}, {py:.2f})'
            for j, ex in enumerate(exclusions):
                if polygons.rings_intersect(fp, ex):
                    return k, f'exclusion {j} at ({px:.2f}, {py:.2f})'
        return None, None

    # ------------------------------------------------------------------ main
    def run(self, line):
        """Generator of NDJSON event strings for one request."""
        ctx = {'rid': None, 'seq': 0}
        try:
            req = wire.parse_request(line, self.ports.now_utc())
        except wire.RequestError as e:
            ctx['rid'] = e.request_id
            yield self._ev(ctx, 'REJECTED', e.reason, detail=e.detail)
            return
        ctx['rid'] = rid = req['request_id']
        if rid in self.seen:
            yield self._ev(ctx, 'REJECTED', 'DUPLICATE_ID')
            return
        self.seen.add(rid)

        # -- alignment -------------------------------------------------------
        a = self.ports.alignment()
        if not self._align_fresh(a):
            st = a.get('stamp') if isinstance(a, dict) else None
            why = 'none received within 2 s' if a is None else \
                f'stamp {st!r}' if not isinstance(st, (int, float)) else f'stamp age {self.ports.now_utc() - st:+.2f} s'
            yield self._ev(ctx, 'REJECTED', 'POSE_INVALID', detail=f'no fresh alignment status ({why})')
            return
        ctx['align'] = a
        if a.get('origin_id') != self.origin.origin_id:
            yield self._ev(ctx, 'REJECTED', 'POSE_INVALID', detail='origin_id mismatch')
            return
        if a['state'] != 'ALIGNED':
            yield self._ev(ctx, 'REJECTED', ALIGN_TO_PREFLIGHT.get(a['reason'], 'POSE_INVALID'),
                           detail=f"alignment {a['state']}/{a['reason']}")
            return
        start = self.ports.base_map()
        if start is None:
            yield self._ev(ctx, 'REJECTED', 'POSE_INVALID',
                           detail=f"no rover pose in map ({getattr(self.ports, 'last_pose_error', None)})")
            return
        ctx['pose'] = {'valid': True, 'age_ms': None, 'horizontal_error_m': a.get('eph'),
                       'yaw_error_rad': None}

        # -- projection + polygons --------------------------------------------
        try:
            gx, gy, _ = self.origin.forward(*req['goal'])
            boundary = [self.origin.forward(*p)[:2] for p in req['boundary']]
            exclusions = [[self.origin.forward(*p)[:2] for p in r] for r in req['exclusions']]
        except ValueError as e:
            yield self._ev(ctx, 'REJECTED', 'INVALID_REQUEST', detail=f'projection: {e}')
            return
        for name, ring in [('boundary', boundary)] + [(f'exclusion {i}', r) for i, r in enumerate(exclusions)]:
            prob = polygons.simple_ring_problem(ring)
            if prob:
                yield self._ev(ctx, 'REJECTED', 'INVALID_POLYGON', detail=f'{name}: {prob}')
                return
        for i, r in enumerate(exclusions):
            if not polygons.ring_inside(r, boundary):
                yield self._ev(ctx, 'REJECTED', 'INVALID_POLYGON', detail=f'exclusion {i} not strictly inside boundary')
                return
            for j in range(i):
                if polygons.rings_intersect(r, exclusions[j]):
                    yield self._ev(ctx, 'REJECTED', 'INVALID_POLYGON', detail=f'exclusions {j} and {i} touch')
                    return
        for what, (px, py) in (('pin', (gx, gy)), ('rover', start[:2])):
            if not polygons.point_in_ring((px, py), boundary):
                yield self._ev(ctx, 'REJECTED', 'OUTSIDE_BOUNDARY', detail=what)
                return
            if any(polygons.point_in_ring((px, py), r) for r in exclusions):
                yield self._ev(ctx, 'REJECTED', 'EXCLUSION', detail=what)
                return
        # Within the pin tolerance = already there. (A pin 2 cm away would otherwise send a
        # forward-only DUBIN search round a pointless loop.)
        yaw = core.terminal_yaw(start[:2], (gx, gy))
        if yaw is None or math.hypot(gx - start[0], gy - start[1]) <= core.PIN_TOLERANCE:
            yield self._ev(ctx, 'REJECTED', 'ALREADY_AT_GOAL')
            return

        # -- costmap ------------------------------------------------------------
        gen = self.ports.set_mask(boundary, exclusions, (rid, a['epoch'], a.get('session_id')))
        if gen is None:
            yield self._ev(ctx, 'REJECTED', 'PLANNER_UNAVAILABLE', detail='exclusion mask not applied')
            return
        snap = self.ports.snapshot(gen)
        if snap is None:
            yield self._ev(ctx, 'REJECTED', 'PLANNER_UNAVAILABLE',
                           detail=f"no fresh costmap ({getattr(self.ports, 'last_snapshot_error', None)})")
            return
        # cells (Grid.snapshot_id) AND the mask generation (request, epoch, polygons)
        ctx['snapshot_id'] = f'{snap.snapshot_id}-{gen[:8]}'
        sr, sc = core.start_precheck(snap, *start)
        if sr != 'OK':
            yield self._ev(ctx, 'REJECTED', sr, nav2_code=sc, source='PRECHECK')
            return
        gr, gc = core.goal_precheck(snap, gx, gy, yaw)
        if gr == 'GOAL_OCCUPIED':
            yield self._ev(ctx, 'REJECTED', 'GOAL_OCCUPIED', nav2_code=206, source='PRECHECK')
            return

        yield self._ev(ctx, 'ACK', 'OK')
        yield self._ev(ctx, 'PLANNING', 'OK')
        pin = self._to_wgs84([(gx, gy)])
        if gr == 'GOAL_OUTSIDE_MAP':
            yield self._ev(ctx, 'PARTIAL', 'GOAL_OUTSIDE_MAP', nav2_code=204, source='PRECHECK',
                           route={'verified': [], 'provisional': pin})
            return

        # -- planning -----------------------------------------------------------
        passes = ['PreviewPermissive'] if gr == 'GOAL_UNKNOWN' else ['PreviewStrict', 'PreviewPermissive']
        path, used = None, None
        for pid in passes:
            poses, code = self.ports.plan(pid, start, (gx, gy, yaw))
            action, st, rs = wire.map_nav2(code, pid)
            if action == 'VALIDATE':
                if not poses:
                    yield self._ev(ctx, 'INVALIDATED', 'INVALID_RESULT', nav2_code=0, source='NAV2',
                                   detail='success with an empty path')
                    return
                path, used = poses, pid
                break
            if action == 'TRY_PERMISSIVE':
                continue
            yield self._ev(ctx, st, rs, nav2_code=code if isinstance(code, int) else None, source='NAV2',
                           detail=f'{pid}: {wire.NAV2_NAMES.get(code, code)}')
            return

        # -- validation -----------------------------------------------------------
        fails, _ = core.validate_path(path, (gx, gy), yaw, start_pose=start)
        if fails:
            yield self._ev(ctx, 'INVALIDATED', fails[0][0], source='VALIDATION', detail=fails[0][1])
            return
        sw = core.sweep(snap, path)      # grows each segment by its primitive error (core.samples)
        if sw['conflict'] is not None:
            yield self._ev(ctx, 'BLOCKED', 'FOOTPRINT_CONFLICT', source='VALIDATION',
                           detail=f"pose {sw['conflict']}: {sw['reason']}")
            return
        k, where = self._footprint_vs_polygons(path, boundary, exclusions, snap.resolution)
        if k is not None:
            yield self._ev(ctx, 'BLOCKED', 'FOOTPRINT_CONFLICT', source='VALIDATION',
                           detail=f'pose {k}: footprint touches {where}')
            return
        fresh = self.ports.snapshot(gen)
        if fresh is None or (fresh.origin_x, fresh.origin_y, fresh.resolution) != \
                (snap.origin_x, snap.origin_y, snap.resolution) or core.sweep(fresh, path)['conflict'] is not None:
            yield self._ev(ctx, 'INVALIDATED', 'MAP_CHANGED')
            return
        a2 = self.ports.alignment()
        # Same epoch is not enough: a restarted projection node starts a NEW session whose
        # epoch counts from 0 again and can land on the same number.
        if not self._align_fresh(a2) or a2.get('state') != 'ALIGNED' or \
                any(a2.get(k) != a.get(k) for k in ('epoch', 'session_id', 'origin_id')):
            ctx['align'] = a2 or a
            yield self._ev(ctx, 'INVALIDATED', (a2 or {}).get('reason') if (a2 or {}).get('reason') in
                           wire.REVOKE_REASONS else 'ESTIMATOR_RESET', detail='alignment changed during planning')
            return

        # -- result (no terrain layer => never READY, nothing solid) ----------------
        observed = sw['first_unknown'] is None
        lidar = 'LIDAR_OBSERVED' if observed else ('UNKNOWN' if sw['first_unknown'] == 0 else 'MIXED')
        yield self._ev(ctx, 'PARTIAL', 'TERRAIN_UNASSESSED' if observed else 'UNKNOWN_COVERAGE',
                       nav2_code=0, source='NAV2', detail=f'planner {used}',
                       coverage={'lidar': lidar, 'terrain': 'UNASSESSED', 'oldest_age_ms': None},
                       route={'verified': [], 'provisional': self._to_wgs84(path)})
