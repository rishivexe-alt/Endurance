#!/usr/bin/env python3
"""Operator console for the wind-turbine inspection swarm (any swarm size).

Usage: inspect_cli.py [N]        N = number of drones (default 5)

It only broadcasts the SAME command to every drone and watches; it assigns no work (the drones
allocate the segments between themselves). It waits until all N drones are listening, warns if a
command is sent while some are not, rejects malformed commands, and from the first drone's takeoff
it records CONTINUOUSLY the closest drone-to-drone distance and the closest approach to the turbine.
Commands:
  T takeoff to the hover height | S start the inspection | H hold | L land
  fail N | recover N | status | q
"""
import os, sys, json, time, math, threading, rclpy
from rclpy.node import Node
from std_msgs.msg import String
from turbine import Turbine
from inspect_commands import validate

SAFE_PAIR, SAFE_TURBINE = 1.0, 0.8       # warning thresholds, m


def unheard_warning(have, n):
    if have >= n:
        return ''
    return (f'  warning: only {have}/{n} drones are listening; this command will not reach the other '
            f'{n - have}. Type status, or wait.')


class Cli(Node):
    def __init__(self, n):
        super().__init__('inspect_cli')
        self.n = n
        self.turb = Turbine()
        self.names = {s.id: s.name for s in self.turb.segments()}
        self.total = len(self.names)
        self.pub = self.create_publisher(String, '/inspect/cmd', 10)
        self.st = {}
        self.min_pair = self.min_clear = float('inf')
        self.t_start = None
        self.announced = False
        self.lock = threading.Lock()
        self.create_subscription(String, '/inspect/state', self.on_state, 10)

    def on_state(self, m):
        d = json.loads(m.data)
        now = time.monotonic()
        d['t'] = now
        with self.lock:
            self.st[d['id']] = d
            if d.get('mode') in ('HOLD', 'INSPECT') and d['pos'][2] > 1.0:     # airborne: start recording
                self.min_clear = min(self.min_clear, self.turb.clearance(tuple(d['pos'])))
                for j, o in self.st.items():
                    if j != d['id'] and now - o['t'] < 0.5 and o['pos'][2] > 1.0:
                        self.min_pair = min(self.min_pair, math.dist(d['pos'], o['pos']))
            self._check_complete(now)

    def union(self, key, now):
        u = set()
        for d in self.st.values():
            if now - d['t'] <= 2.0:
                u |= set(d.get(key, ()))
        return u

    def _check_complete(self, now):
        if self.t_start is None or self.announced:
            return
        done = self.union('done', now)
        blocked = self.union('blocked', now) - done
        live = [d for d in self.st.values() if now - d['t'] <= 2.0]
        parked = all(d.get('phase') in ('DONE', 'WAIT') for d in live) if live else False
        if len(done) >= self.total or (parked and done | blocked >= set(self.names) and blocked):
            self.announced = True
            el = now - self.t_start
            if len(done) >= self.total:
                print(f'\n*** INSPECTION COMPLETE: {len(done)}/{self.total} segments, {len(live)} drones, '
                      f'{el:.0f} s wall clock since start ***')
            else:
                print(f'\n*** INSPECTION COMPLETE EXCEPT {len(blocked)} BLOCKED SEGMENT(S): '
                      + ', '.join(self.names[k] for k in sorted(blocked)) + f' ({len(done)}/{self.total} done) ***')
            print(f'    closest drone-to-drone {self.min_pair:.2f} m, closest to the turbine {self.min_clear:.2f} m '
                  f'(recorded continuously)')

    def wait_for_drones(self, timeout=None):
        timeout = float(os.environ.get('INSPECT_WAIT', 120)) if timeout is None else timeout
        t0 = started = time.monotonic()
        last, last_print = -1, t0
        while True:
            have = self.pub.get_subscription_count()
            now = time.monotonic()
            if have >= self.n:
                print(f'all {self.n} drones are listening.')
                return True
            if have != last or now - last_print >= 20:
                print(f'waiting for drones: {have}/{self.n} listening ({now - started:.0f} s) ...')
                last, last_print = have, now
            if now - t0 > timeout:
                try:
                    ans = input(f'only {have}/{self.n} drones are listening after {now - started:.0f} s. Keep waiting? [Y/n] ')
                except EOFError:
                    ans = 'n'
                if ans.strip().lower().startswith('n'):
                    print('continuing WITHOUT all drones. Check /tmp/inspect*.log.')
                    return False
                t0 = time.monotonic()
            time.sleep(0.5)

    def status(self):
        now = time.monotonic()
        with self.lock:
            live = {i: d for i, d in self.st.items() if now - d['t'] <= 1.5}
            done = self.union('done', now)
            blocked = self.union('blocked', now) - done
            print(' drone mode      x      y      z   claim                       turbine  nearest')
            for i in range(self.n):
                d = live.get(i)
                if d is None:
                    print(f' {i}     DEAD/SILENT')
                    continue
                near = min((math.dist(d['pos'], o['pos']) for j, o in live.items() if j != i), default=float('nan'))
                c = self.turb.clearance(tuple(d['pos']))
                claim = self.names.get(d.get('claim'), '-') if d.get('claim') is not None else '-'
                print(f' {i}     {d.get("mode", "?"):8s} {d["pos"][0]:6.1f} {d["pos"][1]:6.1f} {d["pos"][2]:5.1f}   '
                      f'{claim:26s} {c:6.2f}  {near:6.2f}')
            def tally(kind):
                ids = {k for k, name in self.names.items() if name.startswith(kind)}
                return f'{len(ids & done)}/{len(ids)}'
            print(f' inspected: {len(done)}/{self.total} segments  (tower rings {tally("tower")}, blade passes {tally("blade")})'
                  + (f'   blocked: {len(blocked)}' if blocked else ''))
            if self.min_pair < float('inf'):
                print(f' recorded since takeoff: closest pair {self.min_pair:.2f} m '
                      f'{"(OK)" if self.min_pair >= SAFE_PAIR else "(!! CLOSE)"}, closest to turbine {self.min_clear:.2f} m '
                      f'{"(OK)" if self.min_clear >= SAFE_TURBINE else "(!! CLOSE)"}')


def main():
    n_drones = int(sys.argv[1]) if len(sys.argv) > 1 else 5
    rclpy.init()
    n = Cli(n_drones)
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    print(__doc__)
    n.wait_for_drones()
    while True:
        try:
            c = input('inspect > ').strip()
        except EOFError:
            break
        if not c:
            continue
        if c.lower() == 'q':
            break
        if c.lower() == 'status':
            n.status()
            continue
        ok, text = validate(c, n_drones)
        if not ok:
            print('  not sent:', text)
            continue
        msg = unheard_warning(n.pub.get_subscription_count(), n_drones)
        if msg:
            print(msg)
        if text.split()[0].upper() in ('S', 'START') and n.t_start is None:
            with n.lock:
                n.t_start = time.monotonic()
                n.min_pair = n.min_clear = float('inf')  # measure from the start of the inspection
        n.pub.publish(String(data=text))
    rclpy.shutdown()


if __name__ == '__main__':
    main()
