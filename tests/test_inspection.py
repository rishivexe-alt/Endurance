#!/usr/bin/env python3
"""Offline verification of the wind-turbine inspection (no ROS, no Gazebo).

The simulation has the same imperfections as the real system: vehicles that lag their commands
(0.4 s), 10 Hz broadcasts with random packet loss, noisy broadcast positions. Every drone runs the
identical Inspector class; there is no leader and no allocator.

python3 tests/test_inspection.py          quick suite (about 5 s)
python3 tests/test_inspection.py --full   adds the full failure matrix (36 runs) and 60 more seeds (about 30 s more)
"""
import sys
from inspect_sim import Sim, COLLISION_R, TURBINE_R     # also puts ../src on the path
from turbine import Turbine
from inspection import Inspector


def not_covered(s):
    cov = set()
    for i in s.ins:
        cov |= s.ins[i].covered
    want = {(sg.id, k) for sg in s.turb.segments() for k in range(len(sg.pts))}
    return want - cov


def test_geometry():
    T = Turbine()
    segs = T.segments()
    assert len(segs) == 13, len(segs)
    wp = min(T.clearance(p) for sg in segs for p in sg.pts)
    pl = min(T.polyline_clearance(sg.pts) for sg in segs)
    assert wp >= T.min_clear and pl >= T.min_clear - 0.05, (wp, pl)
    worst = min(T.polyline_clearance([a.end] + T.transit_path(a.end, b.start, a.side, b.side))
                for a in segs for b in segs if a.id != b.id)
    assert worst >= T.min_clear, worst
    print(f'PASS geometry: 13 segments (7 tower rings, 3 blades x front/back), every waypoint >= {wp:.2f} m '
          f'from the turbine, all 156 segment-to-segment transits >= {worst:.2f} m')


def test_no_master_in_code():
    names = [n.lower() for n in dir(Inspector(0))]
    assert not any(b in n for n in names for b in ('leader', 'master', 'follower', 'allocator')), names
    print('PASS no leader / master / follower / allocator concept exists in the Inspector class')


def test_complete_inspections():
    worst_pair = worst_clear = float('inf')
    for n in (3, 4, 5):
        times = []
        for seed in (1, 2, 3):
            s = Sim(n=n, seed=seed)
            ok = s.run(2500, until=lambda s: s.all_home())
            assert ok and len(s.union_done()) == 13, (n, seed, len(s.union_done()))
            assert not not_covered(s), (n, seed, not_covered(s))
            assert s.min_pair >= COLLISION_R and s.min_clear >= TURBINE_R, (n, seed, s.min_pair, s.min_clear)
            worst_pair, worst_clear = min(worst_pair, s.min_pair), min(worst_clear, s.min_clear)
            times.append(s.t)
        print(f'PASS {n} drones x 3 seeds: 13/13 segments, every waypoint flown, back home after '
              f'{min(times):.0f} to {max(times):.0f} s simulated')
    print(f'     closest drone-to-drone {worst_pair:.2f} m (limit {COLLISION_R}), closest to the turbine '
          f'{worst_clear:.2f} m (limit {TURBINE_R})')


def test_single_drone_and_loss():
    s = Sim(n=1, seed=1)
    assert s.run(1500, until=lambda s: s.all_home()) and len(s.union_done()) == 13
    t1 = s.t
    s = Sim(n=4, seed=2, loss=0.5)
    assert s.run(2500, until=lambda s: s.all_home()) and len(s.union_done()) == 13
    assert s.min_pair >= COLLISION_R and s.min_clear >= TURBINE_R
    print(f'PASS one drone alone inspects the whole turbine ({t1:.0f} s); 4 drones with 50% packet loss: '
          f'13/13, closest pair {s.min_pair:.2f} m')


def failure_run(n, victim, tkill, seed=3):
    s = Sim(n=n, seed=seed)
    s.run(tkill)
    s.failed.add(victim)
    s.min_pair = s.min_clear = float('inf')
    ok = s.run(2500, until=lambda s: s.all_home())
    return s, ok


def test_drone_failure_quick():
    cases = [(4, 1, 20), (4, 2, 60), (4, 0, 100), (5, 3, 60), (5, 0, 100)]
    full = 0
    for n, v, t in cases:
        s, ok = failure_run(n, v, t)
        assert ok, (n, v, t, sorted(set(range(13)) - s.union_done()))
        assert s.min_pair >= COLLISION_R and s.min_clear >= TURBINE_R, (n, v, t, s.min_pair, s.min_clear)
        rest = set(range(13)) - s.union_done()
        blocked = set()
        for i in s.alive():
            blocked |= s.ins[i].blocked
        assert rest <= blocked, (n, v, t, rest, blocked)           # only blocked segments may be left
        full += not rest
    print(f'PASS a drone fails at a random moment ({len(cases)} cases, 4 and 5 drones): the survivors re-claim '
          f'its segment and finish ({full}/{len(cases)} complete 13/13; any leftover is reported as blocked), no collision')


def test_no_standoff():
    """The top tower ring and the rear passes of blades 2 and 3 come within 0.5 m of each other. Two drones
    scanning them at the same time used to push each other away for ever (seen with these seeds)."""
    T = Turbine()
    assert T.conflicts(T.segments(), 1.2)[6] == {10, 12}
    for n, seed in ((5, 110), (5, 100), (4, 100)):
        s = Sim(n=n, seed=seed)
        assert s.run(600, until=lambda s: s.all_home()) and len(s.union_done()) == 13, (n, seed)
    print('PASS segments too close together are never scanned at the same time; no standoff')


def test_many_seeds():
    pair = clear = float('inf')
    for n in (3, 4, 5):
        for seed in range(200, 220):
            s = Sim(n=n, seed=seed)
            assert s.run(600, until=lambda s: s.all_home()) and len(s.union_done()) == 13, (n, seed)
            assert s.min_pair >= COLLISION_R and s.min_clear >= TURBINE_R, (n, seed, s.min_pair, s.min_clear)
            pair, clear = min(pair, s.min_pair), min(clear, s.min_clear)
    print(f'PASS 60 more missions (3, 4, 5 drones x 20 seeds): all 13/13, closest pair {pair:.2f} m, '
          f'closest to turbine {clear:.2f} m')


def test_failure_matrix():
    res = []
    for n in (4, 5):
        for v in range(n):
            for t in (20, 60, 100, 140):
                s, ok = failure_run(n, v, t)
                rest = set(range(13)) - s.union_done()
                blocked = set()
                for i in s.alive():
                    blocked |= s.ins[i].blocked
                assert ok and rest <= blocked, (n, v, t, rest)
                assert s.min_pair >= COLLISION_R and s.min_clear >= TURBINE_R, (n, v, t)
                res.append((len(rest), s.min_pair, s.min_clear))
    print(f'PASS full failure matrix: {len(res)} runs (every drone killed at 4 times, 4 and 5 drones): '
          f'{sum(1 for r in res if r[0] == 0)} finish 13/13, {sum(1 for r in res if r[0])} end with one blocked segment; '
          f'closest pair {min(r[1] for r in res):.2f} m, closest to turbine {min(r[2] for r in res):.2f} m')


if __name__ == '__main__':
    tests = [test_geometry, test_no_master_in_code, test_complete_inspections,
             test_single_drone_and_loss, test_no_standoff, test_drone_failure_quick]
    if '--full' in sys.argv:
        tests += [test_failure_matrix, test_many_seeds]
    for f in tests:
        f()
    print('\nALL INSPECTION TESTS PASSED')
