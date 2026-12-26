"""Offline simulation harness shared by the inspection tests (no ROS)."""
import math, os, random, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src'))
from turbine import Turbine
from inspection import Inspector

DT, BEAT, TAU = 0.05, 0.10, 0.4
COLLISION_R = 0.6          # two drones closer than this = collision
TURBINE_R = 0.35           # a drone closer than this to the turbine surface = collision (airframe radius)


class Sim:
    def __init__(self, n=4, seed=1, loss=0.2, noise=0.05, params=None, home_r=10.5):
        self.rng = random.Random(seed)
        self.t = 0.0
        self.turb = Turbine()
        self.loss, self.noise = loss, noise
        self.ins, self.pos, self.vel, self.cmd, self.home = {}, {}, {}, {}, {}
        for i in range(n):
            a = math.pi + 2 * math.pi * i / n
            h = (home_r * math.cos(a), home_r * math.sin(a), 3.0)
            self.home[i] = h
            self.pos[i] = h
            self.vel[i] = (0.0, 0.0, 0.0)
            self.cmd[i] = (0.0, 0.0, 0.0)
            self.ins[i] = Inspector(i, self.turb, params, home=h)
            self.ins[i].phase = 'INSPECT'
        self.failed = set()
        self.min_pair = float('inf')
        self.min_clear = float('inf')
        self.log = []                  # (time, drone, event)
        self._beat_t = 0.0

    def step(self):
        self.t += DT
        if self.t - self._beat_t >= BEAT - 1e-9:
            self._beat_t = self.t
            for i, ins in self.ins.items():
                if i in self.failed:
                    continue
                m = ins.state_msg(tuple(self.pos[i][k] + self.rng.gauss(0, self.noise) for k in range(3)))
                m['vel'] = list(self.cmd[i])
                for j, o in self.ins.items():
                    if j != i and j not in self.failed and self.rng.random() > self.loss:
                        o.hear(m, self.t)
        for i, ins in self.ins.items():
            if i in self.failed:
                self.cmd[i] = (0.0, 0.0, 0.0)
            else:
                self.cmd[i] = ins.step(self.t, self.pos[i])
                for e in ins.events:
                    self.log.append((round(self.t, 1), i, e))
                ins.events.clear()
            a = DT / TAU
            self.vel[i] = tuple(self.vel[i][k] + (self.cmd[i][k] - self.vel[i][k]) * a for k in range(3))
            self.pos[i] = tuple(self.pos[i][k] + self.vel[i][k] * DT for k in range(3))
        ids = list(self.pos)
        for a in range(len(ids)):
            for b in range(a + 1, len(ids)):
                self.min_pair = min(self.min_pair, math.dist(self.pos[ids[a]], self.pos[ids[b]]))
        for p in self.pos.values():
            self.min_clear = min(self.min_clear, self.turb.clearance(p))

    def alive(self):
        return [i for i in self.ins if i not in self.failed]

    def union_done(self):
        u = set()
        for i in self.alive():
            u |= self.ins[i].done
        return u

    def all_home(self):
        """Every surviving drone is parked at home and nothing is left that it can do."""
        return all(self.ins[i].settled() and self.ins[i].cur is None and not self.ins[i].path
                   and math.dist(self.pos[i], self.home[i]) < 1.0 for i in self.alive())

    def run(self, secs, until=None):
        for _ in range(int(secs / DT)):
            self.step()
            if until and until(self):
                return True
        return False
