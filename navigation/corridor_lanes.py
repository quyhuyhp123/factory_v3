"""Keep-right corridor lanes and rounded corners for free trips.

The free-space planner returns the shortest collision-free polyline. Inside the
corridor segments configured in configs/semantic_zones.json ("corridor_lanes")
it is reshaped so the robot walks like traffic:

  * along the RIGHT-hand lane for its travel direction, straight along the
    corridor axis; the lane centre keeps body_radius + step_sway + pose_error +
    wall_gap from the right wall (the body keeps >= wall_gap even while swaying);
  * onto / off the lane perpendicularly (short moves are side-steps that keep
    the lane heading), never diagonally;
  * diagonal moves elsewhere in the corridor zone become L-shaped.

Every new segment is checked with the same exact footprint test as the planner
(`check(a, b)`); a lane stretch that is blocked (a person, a box) or would make
a short trip much longer falls back to the planner's own path for that stretch.

`round_corners` then replaces corners with short collision-checked arcs so the
robot turns while it keeps walking instead of stopping to turn in place.
"""
import json
import math
from itertools import pairwise
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
ZONES = ROOT / 'configs/semantic_zones.json'


def _heading(a, b): return math.atan2(b[1] - a[1], b[0] - a[0])


def _wrap(v): return (v + math.pi) % (2 * math.pi) - math.pi


def _in_rect(p, r, eps=1e-6): return r[0] - eps <= p[0] <= r[2] + eps and r[1] - eps <= p[1] <= r[3] + eps


class CorridorLanes:
    def __init__(self, cfg, free_space, footprint, zone_rects=()):
        self.fs = free_space
        self.gap = float(cfg.get('wall_gap_m', .10))
        self.centre = (float(footprint['body_radius_m']) + float(footprint['step_sway_m'])
                       + float(footprint['pose_error_m']) + self.gap)
        self.segments = [dict(rect=[float(v) for v in s['rect']], axis=0 if s['axis'] == 'x' else 1,
                              name=s.get('name', '')) for s in cfg.get('segments', ())]
        self.zone_rects = [list(map(float, r)) for r in zone_rects] or [s['rect'] for s in self.segments]
        self.min_run = float(cfg.get('min_run_m', 1.5))
        self.max_ratio = float(cfg.get('max_extra_ratio', 2.))
        self.max_extra = float(cfg.get('max_extra_m', 4.))
        self.sidestep_max = float(cfg.get('sidestep_max_m', .8))
        # Faster walking sways more and brakes later: the wall gap grows with
        # the operator speed above `gap_speed_m_s` (wall_gap at walking pace).
        self.gap_speed = float(cfg.get('gap_speed_m_s', .35))
        self.gap_per_speed = float(cfg.get('gap_per_speed_s', .25))
        self.gap_extra_max = float(cfg.get('gap_extra_max_m', .15))
        self.base_centre = self.centre
        self.window = float(cfg.get('lookaround_m', .3))   # lane shifts finish this far before a protrusion
        self.merge = float(cfg.get('merge_m', .2))          # wall wiggles smaller than this keep one straight line
        self._profiles = {}

    # ------------------------------------------------------------ geometry
    def segment_of(self, p):
        return next((i for i, s in enumerate(self.segments) if _in_rect(p, s['rect'])), None)

    def in_zone(self, p): return any(_in_rect(p, r) for r in self.zone_rects)

    @staticmethod
    def _pt(ax, along, cross): return (along, cross) if ax == 0 else (cross, along)

    def for_speed(self, speed, gait_gap=0.):
        """Set the lane centre distance for this walking speed (m/s). gait_gap: extra wall
        gap for a locomotion controller that sways more than the footprint allows for."""
        extra = 0. if speed is None else min(self.gap_extra_max, max(0., self.gap_per_speed * (speed - self.gap_speed)))
        self.centre = round(self.base_centre + extra + max(0., float(gait_gap)), 3)
        return self

    def profile(self, s, direction, start, end):
        """Right-hand lane of segment s for travel `direction` (+1/-1 along its
        axis) from along-coordinate `start` to `end`, hugging the right wall:
        a list of straight stretches [(a0, a1, cross)] in travel order, or None."""
        key = (s, direction, round(start, 2), round(end, 2), self.centre)
        if key in self._profiles: return self._profiles[key]
        seg = self.segments[s]; x0, y0, x1, y1 = seg['rect']; ax = seg['axis']
        # Right-hand side: +y travel -> +x wall; -y -> -x; +x travel -> -y wall; -x -> +y.
        if ax == 1: wall, far, inward = (x1, x0, -1.) if direction > 0 else (x0, x1, 1.)
        else: wall, far, inward = (y0, y1, 1.) if direction > 0 else (y1, y0, -1.)
        n = max(2, int(round(abs(end - start) / .1)) + 1)
        along = np.linspace(start, end, n)
        # Never closer to the corridor's own boundary line than the lane centre
        # distance, so open doorways / side openings do not pull the lane in.
        cands = np.arange(wall + inward * self.centre, far + .01 * inward, .02 * inward)
        clear = np.empty((len(cands), n), dtype=bool)
        for i, c in enumerate(cands):
            cross = np.full(n, c)
            xs, ys = (along, cross) if ax == 0 else (cross, along)
            clear[i] = self.fs.clear_mask(xs, ys, self.centre)
        k = max(1, int(round(self.window / .1)))
        ok = clear.copy()
        for sh in range(1, k + 1):   # clear over a window around each sample
            ok[:, sh:] &= clear[:, :-sh]; ok[:, :-sh] &= clear[:, sh:]
        if not ok.any(axis=0).all():
            self._profiles[key] = None; return None
        best = cands[np.argmax(ok, axis=0)]          # nearest-to-wall clear lane per sample
        stretches = []                                # [i0, i1, cross]
        for i, c in enumerate(best):
            if stretches:
                cur = stretches[-1][2]
                deeper = c if (c - cur) * inward > 0 else cur
                if abs(c - cur) <= self.merge and all(ok[np.argmin(abs(cands - deeper)), stretches[-1][0]:i + 1]):
                    stretches[-1][1] = i; stretches[-1][2] = deeper; continue
            stretches.append([i, i, c])
        # Very short stretches (a door frame, a pillar) join their deeper neighbour.
        changed = True
        while changed and len(stretches) > 1:
            changed = False
            for j, st in enumerate(stretches):
                if abs(along[st[1]] - along[st[0]]) < .6:
                    nb = [m for m in (j - 1, j + 1) if 0 <= m < len(stretches)]
                    m = max(nb, key=lambda m: (stretches[m][2] - st[2]) * inward)
                    deeper = st[2] if (st[2] - stretches[m][2]) * inward > 0 else stretches[m][2]
                    lo, hi = min(st[0], stretches[m][0]), max(st[1], stretches[m][1])
                    stretches[min(j, m)] = [lo, hi, deeper]; del stretches[max(j, m)]
                    changed = True; break
        out = [(float(along[a]), float(along[b]), round(float(c), 3)) for a, b, c in stretches]
        self._profiles[key] = out
        return out

    def _lane_points(self, ax, d, prof, end):
        """Points along a lane profile; shifts are short 45-degree ramps that end
        before a protrusion (moving out) or start after it (moving back)."""
        pts = []
        for j, (a0, a1, c) in enumerate(prof):
            if j == 0:
                pts.append(self._pt(ax, a0, c))
                continue
            pc = prof[j - 1][2]; delta = abs(c - pc)
            inward = (c - pc) * (1 if ax == 1 and d < 0 or ax == 0 and d > 0 else -1) > 0
            b = a0                                   # boundary between stretches
            if inward: r0, r1 = b - d * delta, b    # be out of the way before it
            else: r0, r1 = b, b + d * delta         # come back after it
            pts.append(self._pt(ax, r0, pc)); pts.append(self._pt(ax, r1, c))
        pts.append(self._pt(ax, end, prof[-1][2]))
        return pts

    # ------------------------------------------------------------- reshape
    def apply(self, points, check):
        """points: planner polyline (start ... goal). check(a, b) -> bool exact
        footprint test. Returns (points, meta) with one meta dict per segment."""
        points = [tuple(map(float, p)) for p in points]
        plain = [points, [{} for _ in points[1:]]]
        if len(points) < 2 or not self.segments: return plain
        dense = []
        for a, b in pairwise(points):
            n = max(1, math.ceil(math.dist(a, b) / .1))
            dense += [(a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n) for i in range(n)]
        dense.append(points[-1])
        labels = [self.segment_of(p) for p in dense]
        runs = []
        for i, lab in enumerate(labels):
            if runs and runs[-1][0] == lab: runs[-1][2] = i
            else: runs.append([lab, i, i])
        pieces = []
        for lab, i0, i1 in runs:
            raw = dense[i0:i1 + 1]
            piece = dict(kind='raw', raw=raw)
            if lab is not None:
                ax = self.segments[lab]['axis']; A, B = raw[0], raw[-1]
                along = B[ax] - A[ax]
                if abs(along) >= self.min_run:
                    d = 1 if along > 0 else -1
                    prof = self.profile(lab, d, A[ax], B[ax])
                    if prof is not None:
                        piece = dict(kind='lane', raw=raw, seg=lab, ax=ax, dir=d, A=A, B=B, c0=prof[0][2],
                                     yaw=_heading((0, 0), self._pt(ax, d, 0.)))
            pieces.append(piece)
        disabled = set()
        for _ in range(len(pieces) + 1):
            out, meta, owner = self._assemble(pieces, disabled, points[0], points[-1], check)
            bad = next((k for k, (a, b) in enumerate(pairwise(out)) if not check(a, b)), None)
            if bad is None: return out, meta
            culprit = owner[bad]
            if culprit is None or culprit in disabled: break
            disabled.add(culprit)
        return plain

    def _assemble(self, pieces, disabled, start, goal, check):
        out = [start]; meta = []; owner = []

        def emit(p, m=None, who=None):
            if math.dist(p, out[-1]) < .03: return
            out.append(p); meta.append(m or {}); owner.append(who)

        for k, pc in enumerate(pieces):
            lane = pc['kind'] == 'lane' and k not in disabled
            is_last = k == len(pieces) - 1
            if lane:
                ax, d, seg = pc['ax'], pc['dir'], pc['seg']
                Q = out[-1]
                end = pc['B'][ax]
                nxt = pieces[k + 1] if k + 1 < len(pieces) else None
                junction = nxt is not None and nxt['kind'] == 'lane' and k + 1 not in disabled and nxt['ax'] != ax
                if junction: end = nxt['c0']         # stop exactly where the next lane crosses
                prof = None if (end - Q[ax]) * d < self.min_run * .5 else self.profile(seg, d, Q[ax], end)
                if prof is None: lane = False
                else:
                    body = self._lane_points(ax, d, prof, end)
                    tail = [] if junction else [goal if is_last else pc['B']]
                    lane_len = path_len([Q] + body + tail)
                    raw_len = path_len([Q] + pc['raw'])
                    if not junction and lane_len > raw_len * self.max_ratio and lane_len - raw_len > self.max_extra:
                        disabled.add(k); lane = False
            if not lane:
                for p in self._l_shape(out, pc['raw'], check, goal if is_last else None):
                    emit(p, None, k if pc['kind'] == 'lane' else None)
                continue
            side = {'hold_heading': pc['yaw']}
            entry = body[0]
            if math.dist(Q, entry) > .03:
                # Join: a short move is a side-step keeping the lane heading, a
                # longer one is a straight perpendicular crossing. Carrying on
                # straight (previous lane continues to this crossing) is neither.
                straight = len(out) >= 2 and abs(_wrap(_heading(out[-2], Q) - _heading(Q, entry))) < .1
                short = math.dist(Q, entry) <= self.sidestep_max
                emit(entry, dict(side) if short and not straight else {}, k)
            for p in body[1:]: emit(p, {}, k)
            if is_last and math.dist(out[-1], goal) > .03:
                emit(goal, dict(side) if math.dist(out[-1], goal) <= self.sidestep_max else {}, k)
        if math.dist(out[-1], goal) > .03: emit(goal)
        # Drop collinear interior points (same heading within 2 degrees).
        i = 1
        while i < len(out) - 1:
            if (not meta[i - 1] and not meta[i] and
                    abs(_wrap(_heading(out[i - 1], out[i]) - _heading(out[i], out[i + 1]))) < .035):
                del out[i]; del meta[i]
                owner[i - 1] = owner[i - 1] if owner[i - 1] is not None else owner[i]; del owner[i]
            else: i += 1
        # A short last move across the travel direction is a side-step too:
        # arrive facing the way we walked, then turn once to the goal heading.
        if len(out) >= 3 and not meta[-1] and math.dist(out[-2], out[-1]) <= self.sidestep_max:
            h_prev = _heading(out[-3], out[-2]); h_last = _heading(out[-2], out[-1])
            if abs(abs(_wrap(h_last - h_prev)) - math.pi / 2) < .3 and self.in_zone(out[-1]):
                meta[-1] = {'hold_heading': h_prev}
        return out, meta, owner

    def _l_shape(self, out, raw, check, goal=None):
        """Planner stretch continuing from out[-1]. Inside the corridor zone,
        greedily jump to the farthest raw point reachable straight along an
        axis, or by one axis-aligned elbow (continuing the current heading
        first); outside the zone, follow the planner's own hops."""
        q = out[-1]
        pts = [p for p in raw if math.dist(p, q) > .03]
        if goal is not None and (not pts or math.dist(pts[-1], goal) > .03): pts.append(goal)
        if not pts: return []
        simple = [q]                                  # turning points of the dense stretch
        for p in pts:
            if len(simple) >= 2 and abs(_wrap(_heading(simple[-2], simple[-1]) - _heading(simple[-1], p))) < .05: simple[-1] = p
            else: simple.append(p)
        pts = simple[1:]
        res = []; cur = q
        h = _heading(out[-2], q) if len(out) >= 2 else None
        idx = 0
        while idx < len(pts):
            chosen = None
            for j in range(len(pts) - 1, idx - 1, -1):
                p = pts[j]
                if not (self.in_zone(cur) and self.in_zone(p)):
                    if j == idx: chosen = (j, [p])
                    continue
                off = min(abs(_wrap(_heading(cur, p) - m * math.pi / 2)) for m in range(4))
                if off < .03 and check(cur, p): chosen = (j, [p]); break
                opts = [(p[0], cur[1]), (cur[0], p[1])]
                if h is not None: opts.sort(key=lambda e: abs(_wrap(_heading(cur, e) - h)) if math.dist(cur, e) > .03 else 0)
                e = next((e for e in opts if math.dist(cur, e) > .03 and math.dist(e, p) > .03 and check(cur, e) and check(e, p)), None)
                if e is not None: chosen = (j, [e, p]); break
                if j == idx: chosen = (j, [p])
            j, seq = chosen
            res += seq
            h = _heading(seq[-2] if len(seq) > 1 else cur, seq[-1])
            cur = pts[j]; idx = j + 1
        return res


def path_len(pts): return sum(math.dist(a, b) for a, b in pairwise(pts))


def round_corners(points, meta, check, cfg):
    """Replace corners by collision-checked arcs walked without stopping.
    Returns (points, meta); arc segments carry a speed cap."""
    R0 = float(cfg.get('arc_radius_m', .6)); Rmin = float(cfg.get('arc_min_radius_m', .3))
    step = float(cfg.get('arc_step_rad', .3)); yaw_rate = float(cfg.get('yaw_rate_rad_s', .9))
    vmax = float(cfg.get('arc_speed_m_s', .45))
    pts = list(points); mt = list(meta)
    i = 1
    while i < len(pts) - 1:
        a, b, c = pts[i - 1], pts[i], pts[i + 1]
        h1, h2 = _heading(a, b), _heading(b, c); theta = _wrap(h2 - h1)
        if (abs(theta) < .5 or abs(theta) > 2.2 or mt[i - 1].get('hold_heading') is not None
                or mt[i].get('hold_heading') is not None):
            i += 1; continue
        l1, l2 = math.dist(a, b), math.dist(b, c)
        # The first/last legs may be used almost fully; shared legs only half.
        m1 = l1 - .05                                   # earlier corners are already done
        m2 = l2 - .25 if i + 1 == len(pts) - 1 else l2 / 2  # leave the next corner its half
        done = False
        R = R0
        while R >= Rmin - 1e-9:
            t = R * math.tan(abs(theta) / 2)
            if t <= min(m1, m2):
                T1 = (b[0] - t * math.cos(h1), b[1] - t * math.sin(h1))
                T2 = (b[0] + t * math.cos(h2), b[1] + t * math.sin(h2))
                sgn = 1 if theta > 0 else -1
                ctr = (T1[0] - sgn * R * math.sin(h1), T1[1] + sgn * R * math.cos(h1))
                n = max(2, math.ceil(abs(theta) / step))
                a0 = math.atan2(T1[1] - ctr[1], T1[0] - ctr[0])
                arc = [(ctr[0] + R * math.cos(a0 + theta * k / n), ctr[1] + R * math.sin(a0 + theta * k / n)) for k in range(n + 1)]
                arc[0], arc[-1] = T1, T2
                chain = [a] + arc + [c]
                if all(check(p, q) for p, q in pairwise(chain)):
                    cap = round(min(vmax, .85 * yaw_rate * R), 3)
                    new_meta = [dict(mt[i - 1])] + [{'arc': R, 'speed_cap': cap} for _ in range(n)] + [dict(mt[i])]
                    pts[i:i + 1] = arc; mt[i - 1:i + 1] = new_meta
                    i += n + 1; done = True; break
            R -= .1
        if not done: i += 1
    return pts, mt


_CACHE = {}


def lanes_for(lane_map):
    """CorridorLanes for this map's scan/footprint (None when disabled)."""
    fs = getattr(lane_map, 'free_space', None)
    if fs is None or not ZONES.exists(): return None
    key = (id(fs), tuple(sorted((k, float(v)) for k, v in lane_map.config['footprint'].items())))
    if key not in _CACHE:
        data = json.loads(ZONES.read_text(encoding='utf-8-sig'))
        cfg = data.get('corridor_lanes') or {}
        if not cfg.get('enabled', False): _CACHE[key] = None
        else:
            corridor = next((z for z in data.get('zones', ()) if z.get('zone_id') == data.get('corridor_id', 'Hanh_Lang')), {})
            _CACHE[key] = CorridorLanes(cfg, fs, lane_map.config['footprint'], corridor.get('rects', ()))
    return _CACHE[key]
