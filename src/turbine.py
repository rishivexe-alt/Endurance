"""Wind-turbine geometry and inspection plan (pure Python, no ROS, testable offline).

A scaled-down turbine, in metres, tower axis at the origin, rotor facing +x, blades parked
(a real inspection stops the rotor): one blade straight up, two at 120 degrees.

    tower      vertical cylinder, radius 0.6, 0 .. 11.7 m
    nacelle    box on top of the tower
    hub        sphere at the front of the nacelle
    blades     3 thin boxes in the rotor plane (x = hub x), 6 m long

The inspection plan is a list of SEGMENTS. Each segment is a polyline of waypoints flown at a
fixed stand-off from the surface (the simulated camera is assumed to look at the surface from
there; no camera is simulated, so "inspected" means "all waypoints of the segment flown"):

    ring k      one full circle around the tower at height z_k            (7 segments)
    blade b front   pass along blade b, root to tip, in front of the rotor  (3 segments)
    blade b back    pass along blade b, root to tip, behind the rotor       (3 segments)

`transit_path` gives a collision-free route between any two points: straight there if the line is
clear, otherwise out to a transit circle that clears every part of the turbine, around it while
climbing or descending, and back in, with every corner that can safely be cut removed.
"""
import itertools
import math


class Turbine:
    def __init__(self, **kw):
        self.tower_r = 0.6
        self.tower_h = 11.7
        self.nacelle = (-1.5, 2.5, -0.8, 0.8, 11.7, 13.1)   # xmin, xmax, ymin, ymax, zmin, zmax
        self.hub = (3.0, 0.0, 12.4)
        self.hub_r = 0.5
        self.blade_len = 6.0                 # from the hub surface to the tip
        self.blade_w = 0.5                   # blade chord (width)
        self.blade_t = 0.12                  # blade thickness
        self.blade_deg = (0.0, 120.0, 240.0)  # from straight up, in the rotor (y-z) plane
        self.standoff = 2.0                  # inspection distance from the surface
        self.ring_z0, self.ring_dz, self.ring_zmax = 1.5, 1.5, 10.5
        self.ring_points = 16
        self.pass_points = 5
        self.transit_r = 8.5                 # transit circle radius (clears blade tips by > 1.5 m)
        self.min_clear = 1.0                 # a waypoint closer than this to the turbine is a plan error
        self.route_clear = 1.5               # transit routes keep this distance (less only next to an end point
                                             # that is itself closer, e.g. the top tower ring)
        for k, v in kw.items():
            if not hasattr(self, k):
                raise AttributeError(k)
            setattr(self, k, v)
        # (sin, cos) of every blade angle: clearance() is the hot spot, so do the trigonometry once
        self._blade_sc = tuple((math.sin(math.radians(a)), math.cos(math.radians(a))) for a in self.blade_deg)

    # ---- blade geometry --------------------------------------------------
    def blade_dir(self, b):
        a = math.radians(self.blade_deg[b])
        return (0.0, math.sin(a), math.cos(a))

    def blade_point(self, b, r):
        """Point on blade b's centre line at distance r from the hub centre."""
        d = self.blade_dir(b)
        return (self.hub[0], self.hub[1] + r * d[1], self.hub[2] + r * d[2])

    @property
    def blade_r0(self):
        return self.hub_r

    @property
    def blade_r1(self):
        return self.hub_r + self.blade_len

    # ---- clearance: distance from a point to the nearest turbine surface ---
    def clearance(self, p):
        x, y, z = p
        # tower: vertical cylinder from the ground to tower_h
        dr = max(math.hypot(x, y) - self.tower_r, 0.0)
        best = math.hypot(dr, z - self.tower_h) if z > self.tower_h else dr
        # nacelle: box
        x0, x1, y0, y1, z0, z1 = self.nacelle
        dx = x0 - x if x < x0 else (x - x1 if x > x1 else 0.0)
        dy = y0 - y if y < y0 else (y - y1 if y > y1 else 0.0)
        dz = z0 - z if z < z0 else (z - z1 if z > z1 else 0.0)
        best = min(best, math.sqrt(dx * dx + dy * dy + dz * dz))
        # hub: sphere
        hx, hy, hz = x - self.hub[0], y - self.hub[1], z - self.hub[2]
        best = min(best, math.sqrt(hx * hx + hy * hy + hz * hz) - self.hub_r)
        # blades: capsule around each centre line (conservative radius = half the chord)
        r0, r1, rad = self.hub_r, self.hub_r + self.blade_len, self.blade_w / 2
        for sn, cs in self._blade_sc:
            t = hy * sn + hz * cs                       # position along the blade, from the hub centre
            t = r0 if t < r0 else (r1 if t > r1 else t)
            ey, ez = hy - t * sn, hz - t * cs
            best = min(best, math.sqrt(hx * hx + ey * ey + ez * ez) - rad)
        return best

    def line_clear(self, a, b):
        """True if the straight line a-b keeps `route_clear` from the turbine. Next to an end point that
        is itself closer than that, the requirement is relaxed to the end point's own clearance and
        grows back with the distance from it.
        Clearance changes by at most 1 m per metre flown, so the check jumps ahead by what is to spare
        instead of sampling at a fixed step: faster, and it cannot step over a thin blade."""
        L = math.dist(a, b)
        ca, cb = self.clearance(a) - 0.02, self.clearance(b) - 0.02
        s = 0.0
        while s < L:
            t = s / L
            c = self.clearance((a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t))
            spare = c - min(self.route_clear, ca + 0.3 * s, cb + 0.3 * (L - s))
            if spare < 0.0:
                return False
            s += max(spare / 1.3, 0.05)
        return True

    def polyline_clearance(self, pts, step=0.25):
        """Minimum clearance along a polyline, sampled every `step` metres."""
        best = float('inf')
        for a, b in zip(pts, pts[1:]):
            n = max(1, int(math.dist(a, b) / step))
            for k in range(n + 1):
                t = k / n
                best = min(best, self.clearance(tuple(a[i] + (b[i] - a[i]) * t for i in range(3))))
        if len(pts) == 1:
            best = self.clearance(pts[0])
        return best

    # ---- inspection segments --------------------------------------------
    def segments(self):
        segs = []
        r_ring = self.tower_r + self.standoff
        z = self.ring_z0
        k = 0
        while z <= self.ring_zmax + 1e-9:
            pts = []
            for i in range(self.ring_points + 1):          # closed loop, starts on the back side (x < 0)
                a = math.pi + 2 * math.pi * i / self.ring_points
                pts.append((r_ring * math.cos(a), r_ring * math.sin(a), z))
            segs.append(Segment(len(segs), f'tower ring {k + 1} (z={z:.1f})', 'ring', pts, side='back'))
            z += self.ring_dz
            k += 1
        for b in range(len(self.blade_deg)):
            for side, sx in (('front', self.hub[0] + self.standoff), ('back', self.hub[0] - self.standoff)):
                r_start = self.blade_r0 + 0.5
                # the back pass starts further out, where it clears the nacelle and the tower
                while self.clearance((sx, *self.blade_point(b, r_start)[1:])) < self.min_clear + 0.5 \
                        and r_start < self.blade_r1 - 1.0:
                    r_start += 0.25
                pts = []
                for i in range(self.pass_points):
                    r = r_start + (self.blade_r1 - r_start) * i / (self.pass_points - 1)
                    p = self.blade_point(b, r)
                    pts.append((sx, p[1], p[2]))
                segs.append(Segment(len(segs), f'blade {b + 1} {side} pass', f'blade-{side}', pts, side=side))
        return segs

    @staticmethod
    def conflicts(segs, d):
        """{segment id: ids of the OTHER segments that come closer than d to it}: two drones cannot scan
        such a pair at the same time (e.g. the top tower ring and the root of a rear blade pass)."""
        def apart(a, b):                                       # bounding boxes further apart than d: cheap reject
            return any(min(q[k] for q in a.pts) - max(q[k] for q in b.pts) > d or
                       min(q[k] for q in b.pts) - max(q[k] for q in a.pts) > d for k in range(3))

        def near(a, b):
            return any(_dist_point_segment(q, u, v) < d for q in a.pts for u, v in zip(b.pts, b.pts[1:]))
        out = {s.id: set() for s in segs}
        for a, b in itertools.combinations(segs, 2):
            if not apart(a, b) and (near(a, b) or near(b, a)):
                out[a.id].add(b.id)
                out[b.id].add(a.id)
        return out

    # ---- safe transit ------------------------------------------------------
    def _gates(self, p, side=None):
        """Points on the transit circle, at p's height, that p can be left to / entered from in a
        straight line: in front of the rotor, behind it, and radially outward. With `side` ('front' /
        'back') only that side is used. A point already outside the circle is its own gate."""
        R = self.transit_r
        if math.hypot(p[0], p[1]) >= R:
            return [tuple(p)]
        cand = []
        if abs(p[1]) < R - 1.0:
            x = math.sqrt(R * R - p[1] * p[1])
            cand = [(x if s == 'front' else -x, p[1], p[2]) for s in ('front', 'back') if side in (None, s)]
        if side is None or not cand:
            az = math.atan2(p[1], p[0])
            cand.append((R * math.cos(az), R * math.sin(az), p[2]))
        return [g for g in cand if self.line_clear(p, g)] or [max(cand, key=lambda g: self.polyline_clearance([p, g]))]

    def _line_ok(self, a, b, avoid, avoid_d):
        return all(_dist_point_segment(h, a, b) >= avoid_d for h in avoid) and self.line_clear(a, b)

    def transit_path(self, p0, p1, side0=None, side1=None, avoid=(), avoid_d=1.7):
        """Waypoints (excluding p0, including p1) to fly from p0 to p1 without touching the turbine.
        side0 / side1: force the rotor side ('front' / 'back') p0 is left / p1 is entered on; by default
        the shortest safe one is used.
        avoid: points (e.g. silent drones) the route must keep avoid_d away from."""
        p0, p1 = tuple(p0), tuple(p1)
        if self._line_ok(p0, p1, avoid, avoid_d):
            return [p1]
        best = None
        for e in self._gates(p0, side0):                       # 1. out to the transit circle
            for f in self._gates(p1, side1):                   # 3. the circle point to enter from
                az0 = math.atan2(e[1], e[0])
                d = (math.atan2(f[1], f[0]) - az0 + math.pi) % (2 * math.pi) - math.pi     # shortest way round
                r0, r1 = math.hypot(e[0], e[1]), math.hypot(f[0], f[1])
                length = math.dist(p0, e) + math.hypot(abs(d) * (r0 + r1) / 2, f[2] - e[2]) + math.dist(f, p1)
                if best is None or length < best[0]:
                    best = (length, e, f, az0, d, r0, r1)
        _, e, f, az0, d, r0, r1 = best
        path = [e]
        steps = max(1, int(abs(d) / math.radians(20)))         # 2. around, changing height on the way
        for i in range(1, steps + 1):
            t = i / steps
            a, r = az0 + d * t, r0 + (r1 - r0) * t
            path.append((r * math.cos(a), r * math.sin(a), e[2] + (f[2] - e[2]) * t))
        path = _dedupe([p0] + path + [p1])[1:]                 # 4. in to the target
        if not path or path[-1] != p1:
            path = path[:-1] + [p1]
        if avoid:
            path = self._push_out(p0, path, avoid, avoid_d)
        return self._cut_corners(p0, path, avoid, avoid_d)

    def _cut_corners(self, p0, path, avoid, avoid_d):
        """Skip every waypoint that a safe straight line makes unnecessary."""
        out, at, i = [], p0, 0
        while i < len(path):
            j = next((k for k in range(len(path) - 1, i, -1) if self._line_ok(at, path[k], avoid, avoid_d)), i)
            at = path[j]
            out.append(at)
            i = j + 1
        return out

    def _push_out(self, p0, path, avoid, d):
        """Move circle waypoints that lie near a silent drone radially outward (nothing else is out there)
        until every leg keeps `d` from it. The last waypoint (the target) is never moved."""
        path = list(path)
        for _ in range(4):
            moved = False
            pts = [p0] + path
            for i in range(len(pts) - 1):
                a, b = pts[i], pts[i + 1]
                if any(_dist_point_segment(h, a, b) < d for h in avoid):
                    for j in (i, i + 1):                       # indices into pts; path index = j - 1
                        k = j - 1
                        if 0 <= k < len(path) - 1:
                            x, y, z = path[k]
                            r = math.hypot(x, y)
                            if r > 1e-6 and r < self.transit_r + 3.0:
                                path[k] = (x * (r + 1.2) / r, y * (r + 1.2) / r, z)
                                moved = True
            if not moved:
                break
        return path

    def path_length(self, p0, p1, side0=None, side1=None, avoid=(), avoid_d=1.7):
        pts = [p0] + self.transit_path(p0, p1, side0, side1, avoid, avoid_d)
        return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


class Segment:
    def __init__(self, sid, name, kind, pts, side='back'):
        self.id, self.name, self.kind, self.pts, self.side = sid, name, kind, pts, side

    @property
    def start(self):
        return self.pts[0]

    @property
    def end(self):
        return self.pts[-1]

    def length(self):
        return sum(math.dist(a, b) for a, b in zip(self.pts, self.pts[1:]))


def _dedupe(path):
    out = []
    for p in path:
        if not out or math.dist(out[-1], p) > 0.05:
            out.append(p)
    return out


def _dist_point_segment(p, a, b):
    ab = [b[i] - a[i] for i in range(3)]
    ap = [p[i] - a[i] for i in range(3)]
    L2 = sum(c * c for c in ab)
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, sum(ap[i] * ab[i] for i in range(3)) / L2))
    c = [a[i] + ab[i] * t for i in range(3)]
    return math.dist(p, c)
