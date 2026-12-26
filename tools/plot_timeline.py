#!/usr/bin/env python3
"""Draws who inspected what, and when, from a drone log saved during a Gazebo run.

Usage: python3 tools/plot_timeline.py results/run3_failure_drones.log docs/media/failure_timeline.png
Needs matplotlib.
"""
import re, sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch

BG, INK, MUTED, GRID = '#191919', '#f2f2f2', '#a8a8a8', '#333333'
RING, BLADE, FAIL = '#338ced', '#e76624', '#eb6263'
EVENT = re.compile(r'\[(\d+\.\d+)\] \[inspect_drone(\d+)\]: (claimed|released|DONE|drone\d+: SIMULATED FAILURE|drone\d+: recovered)(?: (.*))?')


def read(path):
    """Returns (bars, failures, recoveries); a bar is (drone, segment, start, end, finished)."""
    t0, now, bars, fails, recs = None, {}, [], [], []
    for line in open(path):
        m = EVENT.search(line)
        if not m:
            continue
        t, d, what, text = float(m[1]), int(m[2]), m[3], m[4] or ''
        t0 = t if t0 is None else t0
        t -= t0
        if what == 'claimed':
            now[d] = (re.split(r' \(', text)[0], t)
        elif what == 'released':
            now.pop(d, None)
        elif what == 'DONE' and d in now:
            bars.append((d, *now.pop(d), t, True))
        elif 'FAILURE' in what:
            if d in now:
                bars.append((d, *now.pop(d), t, False))
            fails.append((d, t))
        elif 'recovered' in what:
            recs.append((d, t))
    return bars, fails, recs


def label(name):
    if name.startswith('tower ring'):
        return 'ring ' + name.split()[2]
    _, b, side, _ = name.split()
    return f'blade {b}\n{side}'


def main(src, out):
    bars, fails, recs = read(src)
    n = max(b[0] for b in bars) + 1
    end = max(b[3] for b in bars if b[4])
    plt.rcParams['font.family'] = 'DejaVu Sans'
    fig, ax = plt.subplots(figsize=(12, 1.6 + 0.95 * n), dpi=150, facecolor=BG)
    ax.set_facecolor(BG)
    for d, name, a, b, ok in bars:
        col = RING if 'ring' in name else BLADE
        ax.barh(d, b - a - 1.2, left=a, height=0.56, color=col if ok else BG, edgecolor=col if ok else FAIL,
                hatch=None if ok else '////', linewidth=0 if ok else 1.2, zorder=3)
        if ok:
            ax.text((a + b) / 2, d, label(name), ha='center', va='center', color='white',
                    fontsize=8.5 if b - a > 22 else 6.5, zorder=4)
    for d, t in fails:
        stop = next((r for q, r in recs if q == d), end)
        ax.plot([t, stop], [d, d], color=MUTED, lw=1.5, ls=(0, (2, 3)), zorder=2)
        ax.text(t + 6, d - 0.2, f'✕ goes silent at {t:.0f} s, hovers', color=INK, fontsize=9.5, va='center')
        lost = next((b[1] for b in bars if b[0] == d and not b[4]), None)
        heir = next((b for b in bars if b[1] == lost and b[4]), None)
        if heir:
            ax.annotate('', xy=(heir[2] + 1, heir[0] + 0.3), xytext=(t, d - 0.3),
                        arrowprops=dict(arrowstyle='->', color=INK, lw=1.3), zorder=5)
    for d, t in recs:
        ax.plot([t], [d], 'o', ms=8, color=INK, zorder=4)
        ax.text(t - 6, d + 0.25, 'recovers', color=INK, fontsize=9.5, ha='right', va='center')
    ax.axvline(end, color=MUTED, lw=1, zorder=1)
    ax.text(end + 4, n - 0.52, f'13/13 at {end:.0f} s', color=INK, fontsize=10, va='center')
    ax.set_yticks(range(n), [f'drone {i}' for i in range(n)], color=INK, fontsize=11)
    ax.set_ylim(n - 0.35, -0.6)
    ax.set_xlim(0, max([end] + [r[1] for r in recs]) + 12)
    ax.set_xlabel('seconds since the first claim (wall clock)', color=MUTED)
    ax.tick_params(colors=MUTED, length=0)
    ax.tick_params(axis='y', labelcolor=INK)
    ax.xaxis.grid(True, color=GRID, lw=0.8, zorder=0)
    for s in ax.spines.values():
        s.set_visible(False)
    fig.legend(handles=[Patch(color=RING, label='tower ring'), Patch(color=BLADE, label='blade pass'),
                        Patch(facecolor=BG, edgecolor=FAIL, hatch='////', label='abandoned')],
               loc='upper right', bbox_to_anchor=(0.985, 0.985), ncol=3, frameon=False, labelcolor=INK, fontsize=10)
    fig.text(0.015, 0.93, 'One drone lost, nothing left undone', color=INK, fontsize=14, weight='bold', va='center')
    fig.tight_layout(rect=(0, 0, 1, 0.9))
    fig.savefig(out, facecolor=BG)
    print('wrote', out)


if __name__ == '__main__':
    main(*sys.argv[1:3])
