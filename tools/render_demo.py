#!/usr/bin/env python3
"""Renders an animated GIF of a mission in the offline simulation, with one drone failing on the way.

Usage: python3 tools/render_demo.py [out.gif]      (default: docs/media/mission.gif)
Needs matplotlib, numpy and Pillow.
"""
import os, sys
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'tests'))
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image
from inspect_sim import Sim, DT

BG, INK, MUTED = '#0b0e14', '#f2f2f2', '#8b93a3'
COLORS = ['#338ced', '#e76624', '#00a888', '#d28e05', '#e24d8b']
N, VICTIM, T_FAIL, EVERY, FPS = 5, 2, 42.0, 1.0, 14


def fly():
    s = Sim(n=N, seed=1)
    frames, scans, last = [], [], {}
    while True:
        s.step()
        if s.t >= T_FAIL:
            s.failed.add(VICTIM)
        for i, ins in s.ins.items():                       # the stretches actually scanned
            if i in s.failed:
                last.pop(i, None)
            elif ins.scanning:
                if i in last:
                    scans.append((s.t, i, last[i], s.pos[i]))
                last[i] = s.pos[i]
            else:
                last.pop(i, None)
        if int(round(s.t / DT)) % int(EVERY / DT) == 0:
            frames.append((s.t, dict(s.pos), len(s.union_done()), len(s.failed)))
        if s.all_home() or s.t > 600:
            return s.turb, frames, scans, len(s.union_done())


def draw_turbine(ax, T):
    a, z = np.meshgrid(np.linspace(0, 2 * np.pi, 24), [0, T.tower_h])
    kw = dict(color='#c9d1dc', shade=True, linewidth=0, antialiased=False)
    ax.plot_surface(T.tower_r * np.cos(a), T.tower_r * np.sin(a), z, **kw)
    x0, x1, y0, y1, z0, z1 = T.nacelle
    ax.bar3d(x0, y0, z0, x1 - x0, y1 - y0, z1 - z0, color='#9aa4b2', shade=True)
    u, v = np.meshgrid(np.linspace(0, 2 * np.pi, 16), np.linspace(0, np.pi, 9))
    ax.plot_surface(T.hub[0] + T.hub_r * np.cos(u) * np.sin(v), T.hub_r * np.sin(u) * np.sin(v),
                    T.hub[2] + T.hub_r * np.cos(v), **kw)
    for b in range(3):
        p, q = T.blade_point(b, T.blade_r0), T.blade_point(b, T.blade_r1)
        ax.plot(*zip(p, q), color='#dfe5ee', lw=5, solid_capstyle='round')


def main(out):
    T, frames, scans, done = fly()
    fig = plt.figure(figsize=(8, 6.4), dpi=90, facecolor=BG)
    ax = fig.add_axes([-0.12, -0.16, 1.24, 1.24], projection='3d', computed_zorder=False)
    ax.set_facecolor(BG)
    ax.set_axis_off()
    ax.set(xlim=(-9, 9), ylim=(-9, 9), zlim=(0, 18))
    ax.set_box_aspect((1, 1, 1))
    for r in (3, 6, 9, 12):
        c = np.linspace(0, 2 * np.pi, 80)
        ax.plot(r * np.cos(c), r * np.sin(c), 0 * c, color='#222a36', lw=1)
    draw_turbine(ax, T)
    dots = [ax.plot([], [], [], 'o', ms=9, color=COLORS[i], mec=BG, mew=1.2, zorder=10)[0] for i in range(N)]
    names = [fig.text(0.04, 0.80 - 0.045 * i, f'● drone {i}', color=COLORS[i], fontsize=11) for i in range(N)]
    fig.text(0.04, 0.93, 'ENDURANCE', color=INK, fontsize=20, weight='bold')
    fig.text(0.04, 0.885, 'offline simulation', color=MUTED, fontsize=10)
    count = fig.text(0.96, 0.93, '', color=INK, fontsize=20, weight='bold', ha='right')
    clock = fig.text(0.96, 0.885, '', color=MUTED, fontsize=10, ha='right')
    note = fig.text(0.5, 0.05, '', color=INK, fontsize=12, ha='center')
    k, images = 0, []
    for n, (t, pos, nd, nf) in enumerate(frames):
        new = {}
        while k < len(scans) and scans[k][0] <= t:
            new.setdefault(scans[k][1], []).append(scans[k])
            k += 1
        for i, pieces in new.items():
            pts = [pieces[0][2]] + [q[3] for q in pieces]
            ax.plot(*zip(*pts), color=COLORS[i], lw=2.4, alpha=0.9, zorder=5)
        for i, d in enumerate(dots):
            d.set_data_3d(*[[c] for c in pos[i]])
        if nf:
            dots[VICTIM].set(color='#555c68', mec='#e66767', mew=2)
            names[VICTIM].set(color='#e66767', text=f'✕ drone {VICTIM} silent')
        count.set_text(f'{nd}/13')
        clock.set_text(f't = {t:.0f} s')
        if nf and t < T_FAIL + 40:
            note.set_text(f'drone {VICTIM} fails: the others take over its work')
        elif nd == 13:
            note.set_text('inspection complete, flying home')
        else:
            note.set_text('no leader: every drone picks its own work')
        ax.view_init(elev=14, azim=-62 + 100 * n / len(frames))
        fig.canvas.draw()
        images.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[..., :3].copy()))
    w, h = images[0].size                                  # one palette for all frames, with every drone's colour in it
    sheet = Image.new('RGB', (w, 2 * h))
    sheet.paste(images[int(T_FAIL / EVERY) - 4], (0, 0))
    sheet.paste(images[-1], (0, h))
    pal = sheet.quantize(160, dither=Image.Dither.NONE)
    q = [im.quantize(palette=pal, dither=Image.Dither.NONE) for im in images]
    q[0].save(out, save_all=True, append_images=q[1:], duration=[1000 // FPS] * (len(q) - 1) + [2500], loop=0)
    print(f'wrote {out}: {len(q)} frames, {done}/13 segments, {os.path.getsize(out) / 1e6:.1f} MB')


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, 'docs', 'media', 'mission.gif'))
