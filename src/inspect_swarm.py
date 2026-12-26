#!/usr/bin/env python3
"""Wind-turbine inspection swarm: NO master drone.

Every drone runs this SAME program:   inspect_swarm.py <id> [--zhome 3.0]
Light mode for slow machines:         inspect_swarm.py --all N [--zhome 3.0]   (N drones, one process)

Each drone
  * reads its own pose from /droneN/ground_truth/pose,
  * broadcasts {id, pos, vel, claim, cost, scanning, done, blocked, phase, mode} at 10 Hz on /inspect/state,
  * listens to the other drones' /inspect/state, claims the cheapest unclaimed inspection segment
    (inspection.py), flies a safe route to it, scans it, and claims the next one,
  * publishes its own Twist to /gz/droneN/cmd_vel.

The operator console (inspect_cli.py) sends the SAME command to every drone on /inspect/cmd:
T take off to the hover height, S start the inspection, H hold, L land, fail N / recover N.
The console assigns no work; allocation happens between the drones.
"""
import json, time, math, argparse, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist, PoseStamped
from std_msgs.msg import String
from turbine import Turbine
from inspection import Inspector

GROUND = 0.06
LATEST_ONLY = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)     # never act on a queued, old pose


class InspectNode(Node):
    def __init__(self, idx, zhome=3.0):
        super().__init__(f'inspect_drone{idx}')
        self.idx, self.pos, self.zhome = idx, None, zhome
        self.turb = Turbine()
        self.ins = None                       # created at takeoff, when the home position is known
        self.mode, self.hold, self.home = 'IDLE', None, None   # IDLE | HOLD | INSPECT | LANDING
        self.failed = False
        self.last_log, self.tick = 0.0, 0
        self.create_subscription(PoseStamped, f'/drone{idx}/ground_truth/pose', self._pose, LATEST_ONLY)
        self.vel_pub = self.create_publisher(Twist, f'/gz/drone{idx}/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/inspect/state', 10)
        self.create_subscription(String, '/inspect/state', self.on_state, 10)
        self.create_subscription(String, '/inspect/cmd', self.on_cmd, 10)
        self.create_timer(0.05, self.on_timer)  # 20 Hz control, and 10 Hz broadcast on every second tick
        self.get_logger().info(f'drone{idx} up (wind-turbine inspection), hover height {zhome:.1f} m')

    # ---- inputs ----------------------------------------------------------
    def _pose(self, m):
        p = m.pose.position
        self.pos = (p.x, p.y, p.z)

    def on_state(self, m):
        if self.failed or self.ins is None:
            return
        d = json.loads(m.data)
        if d['id'] != self.idx:
            self.ins.hear(d, time.monotonic())

    def _new_inspector(self):
        self.ins = Inspector(self.idx, self.turb, home=self.home)

    def on_cmd(self, m):
        a = m.data.split()
        if not a:
            return
        k = a[0].upper()
        try:
            if k == 'FAIL' and int(a[1]) == self.idx:
                self.failed = True
                self.get_logger().warn(f'drone{self.idx}: SIMULATED FAILURE (silent, hovering)')
                return
            if k == 'RECOVER' and int(a[1]) == self.idx:
                self.failed = False
                if self.home is not None:
                    self._new_inspector()
                    if self.mode == 'INSPECT':
                        self.ins.resume(self.pos, not_before=time.monotonic() + 0.5)
                self.get_logger().info(f'drone{self.idx}: recovered, rejoining')
                return
            if k in ('FAIL', 'RECOVER') or self.pos is None:
                return
            if k in ('T', 'TAKEOFF'):
                if self.home is None:
                    self.home = (self.pos[0], self.pos[1], self.zhome)
                    r = math.hypot(self.pos[0], self.pos[1])
                    if r < self.turb.transit_r + 0.5:
                        self.get_logger().warn(f'drone{self.idx}: start position is only {r:.1f} m from the '
                                               f'turbine axis; it should be beyond {self.turb.transit_r + 0.5:.1f} m')
                    self._new_inspector()
                self.mode = 'HOLD'
                self.hold = (self.home[0], self.home[1], self.zhome)
            elif k in ('S', 'START'):
                if self.mode == 'INSPECT':
                    return                     # already running: do not restart the scan in progress
                # first start: wait for the hover height; after a hold the drone may be lower (ring 1 is at 1.5 m)
                started = self.ins is not None and self.ins.phase != 'IDLE'
                if self.mode == 'HOLD' and self.pos[2] > (1.0 if started else self.zhome - 0.5):
                    self.mode = 'INSPECT'
                    self.ins.resume(self.pos)
                    self.get_logger().info(f'drone{self.idx}: INSPECTION STARTED')
                else:
                    self.get_logger().warn(f'drone{self.idx}: not airborne yet, start ignored')
            elif k in ('H', 'HOLD'):
                if self.mode == 'INSPECT':
                    self.mode = 'HOLD'
                    self.hold = self.pos
            elif k in ('L', 'LAND'):
                if self.ins is None:
                    return                     # never took off
                self.mode = 'LANDING'
                below = (self.pos[0], self.pos[1], GROUND)
                # straight down if nothing is underneath (e.g. the nacelle), otherwise land at the start point
                self.hold = below if self.turb.line_clear(self.pos, below) else self.home
        except (IndexError, ValueError):
            self.get_logger().warn(f'bad command: {m.data}')

    # ---- outputs ---------------------------------------------------------
    def beat(self):
        if self.failed or self.pos is None or self.mode == 'IDLE':
            return
        d = self.ins.state_msg(self.pos)
        d['mode'] = self.mode
        self.state_pub.publish(String(data=json.dumps(d, separators=(',', ':'))))

    def drive(self, v):
        m = Twist()
        m.linear.x, m.linear.y, m.linear.z = v
        self.vel_pub.publish(m)

    def on_timer(self):
        self.loop()
        self.tick += 1
        if self.tick % 2 == 0:
            self.beat()

    def loop(self):
        if self.pos is None:
            return
        now = time.monotonic()
        if self.failed:
            self.vel_pub.publish(Twist())          # dead drone: hover, say nothing
            return
        if self.mode == 'IDLE':
            return
        if self.mode in ('HOLD', 'LANDING'):
            if self.mode == 'LANDING' and self.hold == self.home and math.dist(self.pos, self.home) < 0.5:
                self.hold = (self.home[0], self.home[1], GROUND)
            self.drive(self.ins.travel(now, self.pos, self.hold))
            return
        self.drive(self.ins.step(now, self.pos))
        for e in self.ins.events:
            self.get_logger().info(e)
        self.ins.events.clear()
        if now - self.last_log > 5:
            self.last_log = now
            n, tot = self.ins.progress()
            c = self.turb.clearance(self.pos)
            self.get_logger().info(f'phase={self.ins.phase} segments done {n}/{tot} '
                                   f'claim={self.ins.cur} turbine clearance {c:.2f} m')


def run_all(n, zhome):
    """Light mode: N independent InspectNode objects (one per drone, no shared state, no leader) in ONE
    process: one program and one DDS participant instead of N, for a machine short of CPU and memory."""
    from rclpy.executors import SingleThreadedExecutor
    ex = SingleThreadedExecutor()
    nodes = [InspectNode(i, zhome) for i in range(n)]
    for nd in nodes:
        ex.add_node(nd)
    try:
        ex.spin()
    finally:
        for nd in nodes:
            nd.destroy_node()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('id', type=int, nargs='?', help='drone number (every drone runs this same program)')
    ap.add_argument('--zhome', type=float, default=3.0, help='hover height after takeoff (m)')
    ap.add_argument('--all', type=int, metavar='N', help='light mode: run drones 0..N-1 inside this one process')
    a = ap.parse_args()
    if a.all is None and a.id is None:
        ap.error('give a drone id, or --all N')
    rclpy.init()
    if a.all is not None:
        run_all(a.all, a.zhome)
    else:
        rclpy.spin(InspectNode(a.id, a.zhome))


if __name__ == '__main__':
    main()
