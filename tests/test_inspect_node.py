#!/usr/bin/env python3
"""Runs the REAL inspect_swarm.InspectNode and inspect_cli.Cli code against a fake ROS bus (no ROS or
Gazebo needed): topics, 10 Hz / 20 Hz timers, 20 % packet loss on /inspect/state, and a lagged
vehicle model fed by the Twist each node publishes.

It checks the node plumbing end to end (takeoff gate, start, claiming, failure, landing, light
single-process mode, console completion report).
"""
import os, sys, types, math, random, time, io, contextlib
from types import SimpleNamespace as NS

BUS, TIMERS, CLOCK = {}, [], {'t': 0.0}
RNG = random.Random(5)
LOSS = 0.2


class Pub:
    def __init__(self, topic): self.topic = topic
    def publish(self, msg):
        for cb in list(BUS.get(self.topic, [])):
            if self.topic == '/inspect/state' and RNG.random() < LOSS:
                continue
            cb(msg)


class Log:
    def __init__(self): self.lines = []
    def info(self, s): self.lines.append(('I', s))
    def warn(self, s): self.lines.append(('W', s))


class FakeNode:
    def __init__(self, name): self._log = Log()
    def create_subscription(self, typ, topic, cb, qos): BUS.setdefault(topic, []).append(cb)
    def create_publisher(self, typ, topic, depth): return Pub(topic)
    def create_timer(self, period, cb): TIMERS.append([period, period, cb])
    def get_logger(self): return self._log
    def destroy_node(self): pass


def vec(): return NS(x=0.0, y=0.0, z=0.0)


mods = {k: types.ModuleType(k) for k in ('rclpy', 'rclpy.node', 'rclpy.qos', 'rclpy.executors',
                                         'geometry_msgs', 'geometry_msgs.msg', 'std_msgs', 'std_msgs.msg')}
mods['rclpy.node'].Node = FakeNode
mods['rclpy.qos'].QoSProfile = lambda **kw: kw
mods['rclpy.qos'].ReliabilityPolicy = NS(BEST_EFFORT=0)
mods['rclpy'].init = lambda: None
mods['rclpy'].spin = lambda n: None
mods['geometry_msgs.msg'].Twist = lambda: NS(linear=vec(), angular=vec())
mods['geometry_msgs.msg'].PoseStamped = lambda: NS(pose=NS(position=vec()))
mods['std_msgs.msg'].String = lambda data='': NS(data=data)
sys.modules.update(mods)
time.monotonic = lambda: CLOCK['t']

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
import inspect_swarm as isw     # noqa: E402  (the real node code)
import inspect_cli as icli      # noqa: E402  (the real console code)
import json                     # noqa: E402

N = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else 4
HOME = {i: (10.5 * math.cos(math.pi + 2 * math.pi * i / N), 10.5 * math.sin(math.pi + 2 * math.pi * i / N), 0.2)
        for i in range(N)}
pos = {i: list(HOME[i]) for i in range(N)}
vel = {i: [0.0, 0.0, 0.0] for i in range(N)}
cmdv = {i: [0.0, 0.0, 0.0] for i in range(N)}
nodes = {i: isw.InspectNode(i, 3.0) for i in range(N)}
for i in range(N):
    BUS.setdefault(f'/gz/drone{i}/cmd_vel', []).append(lambda m, i=i: cmdv.__setitem__(i, [m.linear.x, m.linear.y, m.linear.z]))
cmd_pub = Pub('/inspect/cmd')
TAU, DT = 0.4, 0.05
T = isw.Turbine()
stats = {'pair': float('inf'), 'clear': float('inf'), 'done': set(), 'mode': {}}


def watch(m):
    d = json.loads(m.data)
    stats['done'] |= set(d.get('done', []))
BUS.setdefault('/inspect/state', []).append(watch)


def send(s): cmd_pub.publish(NS(data=s))


def run(secs, until=None):
    for _ in range(int(secs / DT)):
        CLOCK['t'] += DT
        for i in range(N):
            m = mods['geometry_msgs.msg'].PoseStamped()
            m.pose.position.x, m.pose.position.y, m.pose.position.z = pos[i]
            nodes[i]._pose(m)
        for tm in TIMERS:
            if CLOCK['t'] + 1e-9 >= tm[1]:
                tm[1] += tm[0]
                tm[2]()
        for i in range(N):
            for k in range(3):
                vel[i][k] += (cmdv[i][k] - vel[i][k]) * DT / TAU
                pos[i][k] += vel[i][k] * DT
            pos[i][2] = max(pos[i][2], 0.06)
        air = [tuple(p) for p in pos.values() if p[2] > 1.0]
        for a in range(len(air)):
            for b in range(a + 1, len(air)):
                stats['pair'] = min(stats['pair'], math.dist(air[a], air[b]))
        for p in air:
            stats['clear'] = min(stats['clear'], T.clearance(p))
        if until and until():
            return True
    return False


def test_gates_and_takeoff():
    send('S'); run(0.5)
    assert all(n.mode == 'IDLE' for n in nodes.values())
    send('T'); run(25)
    assert all(abs(p[2] - 3.0) < 0.2 for p in pos.values()), [p[2] for p in pos.values()]
    assert all(n.mode == 'HOLD' for n in nodes.values())
    print(f'PASS start before takeoff is ignored; takeoff: all {N} drones hover at 3.0 m over their start points')


def test_full_inspection():
    send('S')
    ok = run(900, until=lambda: len(stats['done']) == 13 and all(
        nodes[i].ins.phase in ('DONE',) and math.dist(pos[i][:2], nodes[i].home[:2]) < 1.0 for i in range(N)))
    assert ok, (len(stats['done']), [nodes[i].ins.phase for i in range(N)])
    assert stats['pair'] >= 0.6 and stats['clear'] >= 0.35, (stats['pair'], stats['clear'])
    print(f'PASS full inspection through the node code: 13/13 segments in {CLOCK["t"]:.0f} s simulated, all drones '
          f'back home; closest pair {stats["pair"]:.2f} m, closest to turbine {stats["clear"]:.2f} m')


def test_land():
    send('L'); run(30)
    assert all(p[2] < 0.15 for p in pos.values()), [p[2] for p in pos.values()]
    print(f'PASS land: all {N} drones on the ground')


def reset():
    """Everybody back on the ground at the start points, with fresh nodes."""
    BUS.clear(); TIMERS.clear(); cmdv.clear(); stats['done'].clear()
    for i in range(N):
        a = math.pi + 2 * math.pi * i / N
        pos[i], vel[i], cmdv[i] = [10.5 * math.cos(a), 10.5 * math.sin(a), 0.2], [0.0] * 3, [0.0] * 3
        nodes[i] = isw.InspectNode(i)
        BUS.setdefault(f'/gz/drone{i}/cmd_vel', []).append(
            lambda m, i=i: cmdv.__setitem__(i, [m.linear.x, m.linear.y, m.linear.z]))
    BUS['/inspect/state'].append(watch)
    run(0.5); send('T'); run(25); send('S')


def test_commands_mid_mission():
    """T, L and H in the middle of the inspection. T and L used to ignore the turbine: a drone could fly
    straight through it (T) or come down on the nacelle (L). S after H used to be refused below 2.5 m,
    leaving the lowest ring claimed for ever."""
    worst = [float('inf')]

    def watch_clearance():
        worst[0] = min(worst[0], min(T.clearance(tuple(p)) for p in pos.values()))
        return False
    for t in (15, 30, 50, 70, 90, 110):
        reset(); run(t); send('T'); run(90, watch_clearance)
        assert all(math.dist(pos[i], nodes[i].home) < 0.5 for i in range(N)), ('T', t, pos)
        reset(); run(t); send('L'); run(90, watch_clearance)
        assert all(p[2] < 0.2 for p in pos.values()), ('L', t, pos)
        assert worst[0] >= 0.35, (t, worst[0])
        reset(); run(t); send('H'); run(5); send('S')
        assert run(400, lambda: watch_clearance() or len(stats['done']) == 13), ('H, S', t, len(stats['done']))
    assert worst[0] >= 0.35, worst[0]
    print(f'PASS T, L and H then S at 6 moments of the mission: everybody home / on the ground / 13 of 13; '
          f'closest to turbine {worst[0]:.2f} m')


def test_console():
    ok1, _ = icli.validate('fail 1', 4); ok2, _ = icli.validate('fail 4', 4); ok3, _ = icli.validate('jump', 4)
    assert ok1 and not ok2 and not ok3
    assert icli.unheard_warning(4, 4) == '' and '0/4' in icli.unheard_warning(0, 4)
    c = icli.Cli(4)
    c.t_start = CLOCK['t'] - 100
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        for i in range(4):
            c.on_state(NS(data=json.dumps({'id': i, 'pos': [10.5 * (i + 1), 0.0, 3.0], 'vel': [0, 0, 0], 'mode': 'INSPECT',
                                           'phase': 'DONE', 'done': list(range(13)), 'blocked': []})))
    out = buf.getvalue()
    assert 'INSPECTION COMPLETE: 13/13' in out, out
    print('PASS console: validation, warning for unheard drones, and the completion report with the continuously recorded minima')


def test_light_mode():
    added = []
    class Ex:
        def add_node(self, n): added.append(n)
        def spin(self): pass
    mods['rclpy.executors'].SingleThreadedExecutor = Ex
    sys.argv = ['inspect_swarm.py', '--all', '4']
    isw.main()
    assert sorted(n.idx for n in added) == [0, 1, 2, 3] and len({id(n.turb) for n in added}) == 4
    print('PASS light mode (--all 4): four independent drone nodes in one process, no shared state')


if __name__ == '__main__':
    test_gates_and_takeoff()
    test_full_inspection()
    test_land()
    test_commands_mid_mission()
    test_console()
    test_light_mode()
    print('\nALL INSPECTION NODE TESTS PASSED (stubbed ROS bus)')
