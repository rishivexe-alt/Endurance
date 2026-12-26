"""Decentralised wind-turbine inspection (pure Python, no ROS, testable offline).

There is NO master drone and no central allocator. Every drone runs this same class and
only uses what it hears from the others on /inspect/state (10 Hz):

    claim        the segment I am working on (or None), with my cost and whether I am scanning it
    done         every segment I know to be finished (the union of all sets I have heard, gossiped
                 every beat, so it converges even with packet loss)

Allocation rule: every idle drone claims the unclaimed segment that it can reach soonest (flying time
of its safe route there). A tower ring can be entered at any of its waypoints and a blade pass flown
from either end, whichever is nearer. If two drones claim the same segment (or two segments too close
together to be scanned at the same time), the one already scanning wins, then the cheaper claim, then
the lower id; the loser simply picks another.
A drone that stops broadcasting loses its claim after `timeout` seconds, so its segment is
re-claimed by someone else (it restarts from the beginning: partial scans do not count).

Safety layers, in order: (1) the planned routes keep >= 1 m from the turbine (turbine.py);
(2) 3D separation from every neighbour; a neighbour that went silent is remembered as a
stationary hazard; (3) a clearance guard that removes any velocity component pushing a drone
toward the turbine when it is already close.
"""
import math
from turbine import Turbine, _dist_point_segment


class Params:
    def __init__(self, **kw):
        self.v_transit = 0.8      # m/s between segments
        self.v_scan = 0.5         # m/s while inspecting
        self.vup, self.vdn = 0.5, 0.4   # vertical limits
        self.kp = 0.8
        self.tol_transit = 0.5    # m, waypoint reached
        self.tol_scan = 0.3
        self.r_sep = 2.0          # m, 3D separation zone
        self.r_hard = 1.0
        self.w_sep = 2.0
        self.w_hard = 6.0
        self.sep_tau = 0.6        # s, converts separation acceleration to a velocity offset
        self.v_sep_max = 0.7
        self.guard = 0.9          # m, clearance below which motion toward the turbine is removed
        self.timeout = 1.0        # s without a heartbeat = silent
        self.detour_d = 1.7       # m, waypoints are moved so the path stays this far from a silent drone
        self.v_corner = 0.4       # m/s, slowest speed through a waypoint that is not the last one
        self.d_conflict = 1.2     # m, segments closer than this are never scanned at the same time
        self.t_stuck = 5.0        # s without progress next to another drone before giving way
        self.d_stuck = 0.1        # m, moving less than this in t_stuck = no progress. Small on purpose: the
                                  # node's clock is wall time, and Gazebo may run at 20 % of real time
        for k, v in kw.items():
            if not hasattr(self, k):
                raise AttributeError(k)
            setattr(self, k, v)


def _clip(v, lim):
    return max(-lim, min(lim, v))


def _clip_vec2(x, y, lim):
    n = math.hypot(x, y)
    return (x * lim / n, y * lim / n) if n > lim and n > 1e-9 else (x, y)


class Inspector:
    def __init__(self, my_id, turbine=None, params=None, home=None):
        self.id = my_id
        self.turb = turbine or Turbine()
        self.p = params or Params()
        self.segs = {s.id: s for s in self.turb.segments()}
        self.near = self.turb.conflicts(self.segs.values(), self.p.d_conflict)
        self._stuck_ref = None                # (position, time) of the last real progress
        self.home = home                      # (x, y, z) parking / return point
        self.peers = {}                       # id -> {'pos','vel','seen','claim','cost','scanning'}
        self.done = set()
        self.cur = None                       # segment id I am working on
        self.cost = 0.0
        self.scanning = False
        self.path = []                        # [(point, speed, tol, tag)]
        self.phase = 'IDLE'                   # IDLE | INSPECT | WAIT | DONE
        self.events = []                      # human-readable log lines, drained by the node
        self.covered = set()                  # (segment, waypoint index) flown by me
        self.blocked = set()
        self._retry_at = 0.0
        self._travel_to = None                # target of travel() while holding / landing
        self._travel_path = []
        self._announced_partial = False
        self.cur_pts = []
        self._plan_cache = {}
        self._hz_now = []
        self._hz_sig = ()

    # ---- input -----------------------------------------------------------
    def hear(self, msg, now):
        if msg['id'] == self.id:
            return
        self.peers[msg['id']] = {'pos': tuple(msg['pos']), 'vel': tuple(msg['vel']), 'seen': now,
                                 'claim': msg.get('claim'), 'cost': msg.get('cost', 0.0),
                                 'scanning': bool(msg.get('scanning'))}
        for s in msg.get('done', ()):
            self.done.add(s)

    def live(self, now):
        return {i: q for i, q in self.peers.items() if now - q['seen'] <= self.p.timeout}

    def silent(self, now):
        return {i: q for i, q in self.peers.items() if now - q['seen'] > self.p.timeout}

    def state_msg(self, pos):
        return {'id': self.id, 'pos': [round(c, 3) for c in pos], 'vel': [round(c, 3) for c in self._v],
                'claim': self.cur,
                'cost': self.cost, 'scanning': self.scanning,
                'done': sorted(self.done), 'blocked': sorted(self.blocked), 'phase': self.phase}

    _v = (0.0, 0.0, 0.0)

    # ---- allocation --------------------------------------------------------
    @staticmethod
    def _priority(scanning, cost, who):
        return (0 if scanning else 1, cost, who)

    def _hazards(self, now):
        return [q['pos'] for q in self.silent(now).values()]

    @staticmethod
    def _signature(hz):
        return tuple(sorted((round(h[0], 1), round(h[1], 1), round(h[2], 1)) for h in hz))

    def _segment_points(self, seg):
        """The waypoints to fly for `seg`. If a silent drone hovers near the path, waypoints close to it
        are moved sideways (outward from the turbine, or inward for rings if that is the only way)
        until the path keeps `detour_d` from it. Returns None if there is no safe detour."""
        if not self._hz_now:
            return seg.pts
        key = (seg.id, self._hz_sig)
        if key not in self._plan_cache:
            self._plan_cache[key] = self._plan_segment(seg, self._hz_now)
        return self._plan_cache[key]

    def _plan_segment(self, seg, hz):
        if all(self._min_dist_poly(seg.pts, h) >= self.p.detour_d for h in hz):
            return seg.pts
        D = self.p.detour_d
        T = self.turb

        def outward(q):
            if seg.kind == 'ring':
                r = math.hypot(q[0], q[1])
                return (q[0] / r, q[1] / r, 0.0)
            return (1.0, 0.0, 0.0) if seg.side == 'front' else (-1.0, 0.0, 0.0)

        pts = []
        for q in seg.pts:
            u = outward(q)
            chosen = None
            for k in range(0, 21):                         # 0, +0.2, -0.2, +0.4, -0.4 ... up to 2 m
                o = (k + 1) // 2 * 0.2 * (1 if k % 2 else -1) if k else 0.0
                c = tuple(q[j] + u[j] * o for j in range(3))
                if min(math.dist(c, h) for h in hz) >= D and T.clearance(c) >= T.min_clear:
                    chosen = c
                    break
            if chosen is None:
                return None
            pts.append(chosen)
        # the straight pieces between moved waypoints must also keep clear
        if any(self._min_dist_poly(pts, h) < D - 0.35 for h in hz) or T.polyline_clearance(pts) < T.min_clear - 0.05:
            return None
        return pts

    @staticmethod
    def _min_dist_poly(pts, h):
        return min(_dist_point_segment(h, a, b) for a, b in zip(pts, pts[1:]))

    def _candidates(self, now):
        """(segment, its waypoints) for everything not done, not claimed by a live drone and not blocked."""
        taken = {q['claim'] for q in self.live(now).values() if q['claim'] is not None}
        taken = taken.union(*(self.near.get(c, ()) for c in taken))
        out = []
        for sid, seg in self.segs.items():
            if sid in self.done or sid in taken:
                continue
            pts = self._segment_points(seg)
            if pts is None:
                self.blocked.add(sid)
                continue
            self.blocked.discard(sid)
            out.append((seg, pts))
        return out

    @staticmethod
    def _orders(seg, pts, pos):
        """The orders (lists of waypoint indices) in which the segment may be flown from `pos`."""
        n = len(pts)
        if seg.kind == 'ring':                                 # closed loop: start at the nearest waypoint
            k = min(range(n - 1), key=lambda i: math.dist(pos, pts[i]))
            return [[(k + i) % (n - 1) for i in range(n)]]
        return [list(range(n)), list(range(n - 1, -1, -1))]    # root to tip, or tip to root

    def _leg_time(self, a, b, speed):
        dz = b[2] - a[2]
        return max(math.hypot(b[0] - a[0], b[1] - a[1]) / speed, dz / self.p.vup, -dz / self.p.vdn)

    def _path_time(self, pts, speed):
        return sum(self._leg_time(a, b, speed) for a, b in zip(pts, pts[1:]))

    def _route(self, a, b):
        return self.turb.transit_path(a, b, avoid=self._hz_now, avoid_d=self.p.detour_d)

    def _claim_next(self, now, pos):
        best = None
        for seg, pts in self._candidates(now):
            for order in self._orders(seg, pts, pos):
                route = self._route(pos, pts[order[0]])
                key = (round(self._path_time([pos] + route, self.p.v_transit), 2), seg.id)
                if best is None or key < best[0]:
                    best = (key, seg, pts, order, route)
        if best is None:
            return False
        (self.cost, self.cur), seg, self.cur_pts, order, route = best     # the rounded cost is what everyone compares
        self.scanning = False
        self._set_path(route, order)
        if self.cur_pts != seg.pts:
            self.events.append(f'detouring around a silent drone on {seg.name}')
        self.events.append(f'claimed {seg.name} (cost {self.cost:.1f} s)')
        return True

    def _set_path(self, route, order):
        p = self.p
        self.path = [(q, p.v_transit, p.tol_transit, ('transit',)) for q in route[:-1]]
        self.path.append((route[-1], p.v_transit, p.tol_scan, ('scan', self.cur, order[0])))
        self.path += [(self.cur_pts[k], p.v_scan, p.tol_scan, ('scan', self.cur, k)) for k in order[1:]]

    def _build_path(self, pos):
        """(Re)plan the way to the claimed segment, from its start."""
        plans = [(self._route(pos, self.cur_pts[o[0]]), o)
                 for o in self._orders(self.segs[self.cur], self.cur_pts, pos)]
        self._set_path(*min(plans, key=lambda r: self._path_time([pos] + r[0], self.p.v_transit)))

    def _drop_claim(self, why):
        if self.cur is not None:
            self.events.append(f'released {self.segs[self.cur].name} ({why})')
        self.cur, self.scanning, self.path = None, False, []

    # ---- one control step --------------------------------------------------
    def step(self, now, pos):
        """Returns the commanded velocity (vx, vy, vz)."""
        p = self.p
        if self.phase == 'IDLE':
            self._v = (0.0, 0.0, 0.0)
            return self._v
        self._travel_to = None
        hz_changed = self._update_hazards(now)

        # 1) conflicts: someone else holds my segment and outranks me -> give it up
        if self.cur is not None:
            me = self._priority(self.scanning, self.cost, self.id)
            for i, q in self.live(now).items():
                if (q['claim'] == self.cur or q['claim'] in self.near[self.cur]) and self._priority(q['scanning'], q['cost'], i) < me:
                    self._drop_claim(f'drone{i} has priority')
                    break

        if self.cur is not None and self.cur in self.done:        # someone else finished it first
            self._drop_claim('already done by another drone')
        if self.cur is not None and hz_changed:                   # a drone went silent (or came back) after I claimed
            newpts = self._segment_points(self.segs[self.cur])
            if newpts is None:
                self.blocked.add(self.cur)
                self._drop_claim('a silent drone is on its path and there is no safe detour')
                self._go_home(pos)
            elif not self.scanning:
                self.cur_pts = newpts
                self._build_path(pos)
                self.events.append(f're-planned {self.segs[self.cur].name} around a silent drone')
            elif newpts != self.cur_pts:
                # keep scanning, but fly the remaining waypoints on the detoured line
                self.path = [(newpts[t[2]], sp, tol, t) for (_, sp, tol, t) in self.path]
                self.cur_pts = newpts
                self.events.append(f're-planned the rest of {self.segs[self.cur].name} around a silent drone')

        if hz_changed and self.cur is None and self.path and self.phase in ('WAIT', 'DONE'):
            self._go_home(pos)                                 # re-plan the way home around the new hazard

        if self.path and self._stuck(now, pos):
            self._drop_claim('giving way to another drone')
            self.phase, self._retry_at = 'WAIT', now + 5.0
            self._go_home(pos)

        # 2) finished everything?
        if len(self.done) >= len(self.segs):
            if self.phase != 'DONE':
                self._drop_claim('all done')
                self.phase = 'DONE'
                self.events.append('INSPECTION COMPLETE (all segments done), returning home')
                self._go_home(pos)
        elif self.cur is None and now >= self._retry_at:
            if self._claim_next(now, pos):
                self.phase = 'INSPECT'
            else:
                self._retry_at = now + 1.0                # do not recompute every cycle
                if self.phase != 'WAIT':
                    self.phase = 'WAIT'
                    self.events.append('nothing to claim right now, parking')
                    self._go_home(pos)
                rest = set(self.segs) - self.done
                if rest and rest <= self.blocked and not self._announced_partial:
                    self._announced_partial = True
                    self.events.append('INSPECTION COMPLETE EXCEPT BLOCKED SEGMENTS: ' +
                                       ', '.join(self.segs[k].name for k in sorted(rest)))

        # 3) follow the path
        if self.path:
            tgt, _, tol, tag = self.path[0]
            if math.dist(pos, tgt) < tol:
                self.path.pop(0)
                if tag[0] == 'scan':
                    self._scanned(tag[2])
        path = self.path
        if not path and self.home is not None and self.phase in ('DONE', 'WAIT'):
            path = [(self.home, p.v_transit, p.tol_transit, ('transit',))]
        return self._fly(now, pos, path)

    def _stuck(self, now, pos):
        """True if this drone has made no progress for a while because of a drone next to it. The higher
        id gives way first; the lower one only if that did not help."""
        ref = self._stuck_ref
        if ref is None or math.dist(pos, ref[0]) > self.p.d_stuck:
            self._stuck_ref = (pos, now)
            return False
        if now - ref[1] < self.p.t_stuck:
            return False
        near = [i for i, q in self.peers.items() if math.dist(pos, q['pos']) < self.p.r_sep]
        if not near or (self.id < min(near) and now - ref[1] < 2 * self.p.t_stuck):
            return False
        self._stuck_ref = None
        return True

    def _update_hazards(self, now):
        """Refresh the list of silent drones; True if it changed."""
        self._hz_now = self._hazards(now)
        sig = self._signature(self._hz_now)
        changed, self._hz_sig = sig != self._hz_sig, sig
        return changed

    def travel(self, now, pos, target):
        """Velocity to fly to `target` outside the inspection (hold, take-off, landing), on a safe route
        and with the same separation and clearance guard. Does not touch the claim or its path."""
        target = tuple(target)
        if self._update_hazards(now) or target != self._travel_to:
            self._travel_to, self._travel_path = target, self._route(pos, target)
        path = self._travel_path
        if len(path) > 1 and math.dist(pos, path[0]) < self.p.tol_transit:
            path.pop(0)
        return self._fly(now, pos, [(q, self.p.v_transit, self.p.tol_transit, ('transit',)) for q in path])

    def resume(self, pos, not_before=0.0):
        """(Re)start the inspection after a hold. The drone may have been moved, so the way back to its
        path is planned again, and an unfinished scan starts over (partial scans do not count).
        not_before: claim nothing until then (a recovered drone first listens to what is done)."""
        self.phase, self._retry_at = 'INSPECT', not_before
        self._stuck_ref = None
        if self.cur is not None:
            self.scanning = False
            self._build_path(pos)

    def _cruise(self, pos, path):
        """Velocity along the straight line to path[0]: the planned line is what was checked for
        clearance, so horizontal and vertical speed are scaled together. The drone slows down for a
        waypoint only as much as the turn there needs, and stops only at the last one."""
        p = self.p
        tgt, speed = path[0][0], path[0][1]
        e = (tgt[0] - pos[0], tgt[1] - pos[1], tgt[2] - pos[2])
        d = math.hypot(*e)
        if d < 1e-6:
            return 0.0, 0.0, 0.0
        v = min(speed * d / max(math.hypot(e[0], e[1]), 1e-9),
                (p.vup if e[2] > 0 else p.vdn) * d / max(abs(e[2]), 1e-9))
        through = 0.0
        if len(path) > 1:
            nxt = path[1][0]
            n = (nxt[0] - tgt[0], nxt[1] - tgt[1], nxt[2] - tgt[2])
            cos = (e[0] * n[0] + e[1] * n[1] + e[2] * n[2]) / (d * max(math.hypot(*n), 1e-9))
            through = max(p.v_corner, min(speed, path[1][1]) * cos)
        v = min(v, max(p.kp * d, through))
        return e[0] * v / d, e[1] * v / d, e[2] * v / d

    def _fly(self, now, pos, path):
        """Path following plus the two reactive safety layers. Returns the commanded velocity."""
        p = self.p
        vx, vy, vz = self._cruise(pos, path) if path else (0.0, 0.0, 0.0)

        # 4) separation from neighbours (live ones extrapolated, silent ones as static hazards)
        sx = sy = sz = 0.0
        for q in self.peers.values():
            age, qp, qv = now - q['seen'], q['pos'], q['vel']
            if age <= p.timeout:
                qp = (qp[0] + qv[0] * age, qp[1] + qv[1] * age, qp[2] + qv[2] * age)
            d = math.dist(pos, qp)
            if d >= p.r_sep:
                continue
            if d < 1e-3:
                ang = 2.399963 * (self.id + 1)
                u = (math.cos(ang), math.sin(ang), 0.0)
                d = 1e-3
            else:
                u = tuple((pos[k] - qp[k]) / d for k in range(3))
            mag = p.w_sep * (p.r_sep - d) / max(d, 0.15)
            if d < p.r_hard:
                mag += p.w_hard * (p.r_hard - d) / max(d, 0.15)
            sx, sy, sz = sx + u[0] * mag, sy + u[1] * mag, sz + u[2] * mag
            if math.hypot(u[0], u[1]) < 0.35:        # nearly on top of each other: add a sideways push,
                ang = 2.399963 * (self.id + 1)       # different for every drone, so they can slip past
                sx, sy = sx + math.cos(ang) * 0.6 * mag, sy + math.sin(ang) * 0.6 * mag
        ox, oy = _clip_vec2(sx * p.sep_tau, sy * p.sep_tau, p.v_sep_max)
        oz = _clip(sz * p.sep_tau, p.v_sep_max)
        vx, vy = _clip_vec2(vx + ox, vy + oy, max(p.v_transit, p.v_scan) + p.v_sep_max)
        vz = _clip(vz + oz, p.vup if vz + oz > 0 else p.vdn)

        # 5) clearance guard: never push toward the turbine when already close to it
        c0 = self.turb.clearance(pos)
        if c0 < p.guard:
            h = 0.3
            g = [(self.turb.clearance(tuple(pos[j] + (h if j == k else 0.0) for j in range(3))) -
                  self.turb.clearance(tuple(pos[j] - (h if j == k else 0.0) for j in range(3)))) / (2 * h)
                 for k in range(3)]
            gn = math.sqrt(sum(c * c for c in g)) or 1.0
            n = [c / gn for c in g]                      # points away from the turbine
            into = -(vx * n[0] + vy * n[1] + vz * n[2])  # speed toward the turbine
            if into > 0:
                vx, vy, vz = vx + n[0] * into, vy + n[1] * into, vz + n[2] * into

        self._v = (vx, vy, vz)
        return self._v

    def _scanned(self, k):
        """Waypoint k of the claimed segment has been flown."""
        seg = self.segs[self.cur]
        self.covered.add((seg.id, k))
        if seg.kind == 'ring' and k == 0:
            self.covered.add((seg.id, len(seg.pts) - 1))       # a ring's first and last waypoint are the same point
        if not self.scanning:
            self.scanning = True
            self.events.append(f'scanning {seg.name}')
        if not self.path:                                      # that was the last one
            self.done.add(seg.id)
            self.events.append(f'DONE {seg.name}')
            self.cur, self.scanning = None, False

    def _go_home(self, pos):
        self.path = []
        if self.home is not None:
            self.path = [(q, self.p.v_transit, self.p.tol_transit, ('transit',)) for q in self._route(pos, self.home)]

    # ---- reporting ---------------------------------------------------------
    def progress(self):
        return len(self.done), len(self.segs)

    def settled(self):
        """True when nothing is left that this drone can do: everything is done, or what remains is
        blocked by silent drones."""
        rest = set(self.segs) - self.done
        return not rest or (rest <= self.blocked and self.cur is None)

