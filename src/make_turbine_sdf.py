#!/usr/bin/env python3
"""Writes the Gazebo model of the wind turbine, generated from the SAME geometry the inspection
planner uses (turbine.py), so the simulated turbine and the planner cannot disagree.

Usage: python3 src/make_turbine_sdf.py [output.sdf]      (default: models/wind_turbine.sdf)

Static model, rotor parked: tower + nacelle + hub + three blades (one pointing straight up), rotor
facing +x. Red markers at the blade tips are visual only.
"""
import os, sys, math
from turbine import Turbine


def pose(x, y, z, roll=0.0):
    return f'{x:.4f} {y:.4f} {z:.4f} {roll:.6f} 0 0'


def part(name, pose_s, geom, rgba, collide=True):
    amb = f'{rgba[0]} {rgba[1]} {rgba[2]} 1'
    out = f'''      <visual name="{name}_v">
        <pose>{pose_s}</pose>
        <geometry>{geom}</geometry>
        <material><ambient>{amb}</ambient><diffuse>{amb}</diffuse><specular>0.3 0.3 0.3 1</specular></material>
      </visual>
'''
    if collide:
        out += f'''      <collision name="{name}_c">
        <pose>{pose_s}</pose>
        <geometry>{geom}</geometry>
      </collision>
'''
    return out


def build(T=None):
    T = T or Turbine()
    white, grey, red = (0.92, 0.92, 0.95), (0.75, 0.77, 0.80), (0.9, 0.1, 0.1)
    body = ''
    body += part('tower', pose(0, 0, T.tower_h / 2),
                 f'<cylinder><radius>{T.tower_r}</radius><length>{T.tower_h}</length></cylinder>', white)
    x0, x1, y0, y1, z0, z1 = T.nacelle
    body += part('nacelle', pose((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2),
                 f'<box><size>{x1 - x0} {y1 - y0} {z1 - z0}</size></box>', grey)
    body += part('hub', pose(*T.hub), f'<sphere><radius>{T.hub_r}</radius></sphere>', grey)
    for b in range(len(T.blade_deg)):
        a = math.radians(T.blade_deg[b])
        mid = T.blade_point(b, T.hub_r + T.blade_len / 2)
        # rotating about x by roll maps +z to (0, -sin(roll), cos(roll)); we want (0, sin a, cos a): roll = -a
        body += part(f'blade{b + 1}', pose(*mid, roll=-a),
                     f'<box><size>{T.blade_t} {T.blade_w} {T.blade_len}</size></box>', white)
        tip = T.blade_point(b, T.blade_r1)
        body += part(f'tip{b + 1}', pose(*tip), '<sphere><radius>0.15</radius></sphere>', red, collide=False)
    return f'''<?xml version="1.0" ?>
<sdf version="1.8">
  <model name="wind_turbine">
    <static>true</static>
    <pose>0 0 0 0 0 0</pose>
    <link name="body">
{body}    </link>
  </model>
</sdf>
'''


if __name__ == '__main__':
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.path.dirname(os.path.abspath(__file__)), '..', 'models', 'wind_turbine.sdf')
    open(out, 'w').write(build())
    print('wrote', out)
