#!/usr/bin/env python3
"""Generate z1_ext_gazebo/urdf/rail.xacro.

Geometry : cad/whole12/*.stl at the placements in cad/whole12_placements.json (mm).
           Parts that exist only in the newer design (rack B, gear B, motor, limit switches)
           have no STL here yet and are drawn as boxes/cylinders.
Inertia  : cad/mass_properties/mass_properties.json (the built design: beech/birch/PETG,
           computed by cad/mass_properties/compute_mass_properties.py), plus:
             - the MDF base board (kept on purpose; not in that design), from its mesh,
             - the steel plate as a stand-in for the Unitree fixed plate,
             - the motor swapped for MOTOR below,
             - the motor rotor + gear reflected to the carriage as extra mass.
Output   : rail.xacro on stdout; a summary on stderr.
Needs    : numpy only.

The pp assembly frame (z = 0 on the table) and the whole12 frame (z = 0 on the board top)
place every shared part identically, so the new design simply sits on top of the board.
"""
import json, os, struct, sys
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))  # cad/
PARTS = os.path.join(ROOT, 'whole12')
PL = json.load(open(os.path.join(ROOT, 'whole12_placements.json')))
MP = json.load(open(os.path.join(ROOT, 'mass_properties', 'mass_properties.json')))

# ---- Motor: 57HD6013-03 on a TB6600 (open loop). -------------------------------------
# Seller spec: 1.8 deg, 3 A/phase, 0.9 ohm, 3.5 mH, 2.7 V rated. If these change, regenerate
# and update rail_joint effort/velocity in z1_on_rail.xacro.
MOTOR = dict(mass=1.050,             # kg
             length=0.076,           # m, body
             side=0.057,             # m, NEMA 23 frame
             hold_torque=1.8,        # N*m  -> rail force limit = hold_torque / PITCH_R
             rotor_inertia=480e-7)   # kg*m^2 (480 g*cm^2)
PITCH_R = 0.024                      # m, gear B m3 16T pitch radius (150.8 mm per turn)
GEAR_J = 1.48147e-05                 # kg*m^2, gear B about its axis (mass_properties.json)
MOTOR_XY = (0.0, -0.150)             # motor/gear axis
PLATE_TOP = 0.062                    # top of carriage plate

MDF = 750.0                          # kg/m^3, base board

# ---- mesh helpers (exact polyhedral integration, as in compute_mass_properties.py) --------
def load_stl(fn):
    d = open(fn, 'rb').read(); n = struct.unpack('<I', d[80:84])[0]
    dt = np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')])
    return np.frombuffer(d[84:], dtype=dt, count=n)['v'].reshape(-1, 3, 3).astype(float)

_CAN = np.array([[2, 1, 1], [1, 2, 1], [1, 1, 2]]) / 120.0
def mesh_props(T, rho):
    V = 0.0; S = np.zeros(3); C = np.zeros((3, 3))
    for a, b, c in T:
        A = np.column_stack([a, b, c]); det = np.linalg.det(A)
        V += det / 6; S += det / 24 * (a + b + c); C += det * A @ _CAN @ A.T
    assert V > 0, 'inverted mesh'
    com = S / V; m = rho * V
    Cc = rho * C - m * np.outer(com, com)
    return dict(mass=m, com=com, I=np.trace(Cc) * np.eye(3) - Cc)

def box_props(m, lo, hi):
    lo, hi = np.array(lo, float), np.array(hi, float); a, b, c = hi - lo
    return dict(mass=m, com=(lo + hi) / 2,
                I=np.diag([m / 12 * (b*b + c*c), m / 12 * (a*a + c*c), m / 12 * (a*a + b*b)]))

def point(m, com): return dict(mass=m, com=np.array(com, float), I=np.zeros((3, 3)))

def from_json(d):
    return dict(mass=d['mass_kg'], com=np.array(d['com_m']), I=np.array(d['inertia_com_kg_m2']))

def combine(items, sign=None):
    sign = sign or [1] * len(items)
    m = sum(s * i['mass'] for s, i in zip(sign, items))
    c = sum(s * i['mass'] * i['com'] for s, i in zip(sign, items)) / m
    I = np.zeros((3, 3))
    for s, i in zip(sign, items):
        d = i['com'] - c
        I += s * (i['I'] + i['mass'] * (np.dot(d, d) * np.eye(3) - np.outer(d, d)))
    return dict(mass=m, com=c, I=I)

# ---- inertials ----------------------------------------------------------------------------
inst = MP['instances']
t_board = np.array(PL['01_base_board.stl'][0]['t_mm']) * 1e-3
board = mesh_props(load_stl(os.path.join(PARTS, '01_base_board.stl')) * 1e-3 + t_board, MDF)
base = combine([from_json(MP['fixed_base']), board])

mx, my = MOTOR_XY; h = MOTOR['side'] / 2
motor_lo = (mx - h, my - h, PLATE_TOP); motor_hi = (mx + h, my + h, PLATE_TOP + MOTOR['length'])
new_motor = box_props(MOTOR['mass'], motor_lo, motor_hi)
# Rotor + gear spin with the carriage: (J_rotor + J_gear) / r^2 acts as extra mass along x.
# ODE has no armature for prismatic joints, so it is lumped (a point mass on the motor axis).
reflected = (MOTOR['rotor_inertia'] + GEAR_J) / PITCH_R**2
carriage = combine([from_json(MP['moving_carriage']), from_json(inst['motor_nema23']),
                    new_motor, from_json(inst['steel_plate']),
                    point(reflected, (mx, my, PLATE_TOP))],
                   sign=[1, -1, 1, 1, 1])

# ---- visuals / collisions -----------------------------------------------------------------
# Old-design parts left out: 07_rack and the 09/10 pin-wheel pinion (replaced by rack B and
# gear B), 15_brake_block (not in either assembly).
DROP = {'07_rack', '09_pinion_disc', '10_pinion_pin'}
MOVING = {'04_runner', '05_carriage_plate', '06_steel_plate'}
def is_moving(name, t): return name in MOVING or (name == '13_chain_block' and t[2] == 24.0)
# No collision: runners (ride the dovetails with ~0.3 mm clearance; the joint guides) and
# the carriage chain block (intersects rail #1 in the CAD).
def has_collision(name, t): return name != '04_runner' and not (name == '13_chain_block' and is_moving(name, t))

COLOR = {'01_base_board': (0.55, 0.42, 0.28),            # MDF
         '06_steel_plate': (0.45, 0.47, 0.50),
         '13_chain_block': (0.80, 0.66, 0.46), '14_hard_stop': (0.80, 0.15, 0.10)}
BEECH, BIRCH = (0.86, 0.72, 0.52), (0.90, 0.80, 0.62)
for n in ('02_rail_strip', '03_rail', '04_runner', '08_rack_spacer'): COLOR[n] = BEECH
for n in ('05_carriage_plate', '11_trough_floor', '12_trough_side'): COLOR[n] = BIRCH

f6 = lambda x: f'{x:.6g}'
xyz_s = lambda v: ' '.join(f6(x) for x in v)
def visual(name, origin, geo, col, collide):
    s = [f'    <visual name="{name}">', f'      <origin xyz="{xyz_s(origin)}" rpy="0 0 0"/>', f'      {geo}',
         f'      <material name="{name}"><color rgba="{" ".join(str(c) for c in col)} 1"/></material>', '    </visual>']
    if collide:
        s += [f'    <collision name="{name}">', f'      <origin xyz="{xyz_s(origin)}" rpy="0 0 0"/>', f'      {geo}', '    </collision>']
    return s
def box_visual(name, lo, hi, col, collide=False):
    lo, hi = np.array(lo, float), np.array(hi, float)
    return visual(name, (lo + hi) / 2, f'<geometry><box size="{xyz_s(hi - lo)}"/></geometry>', col, collide)
def cyl_visual(name, xy, r, z0, z1, col):
    return visual(name, (xy[0], xy[1], (z0 + z1) / 2),
                  f'<geometry><cylinder radius="{f6(r)}" length="{f6(z1 - z0)}"/></geometry>', col, False)

geo = {'rail_base': [], 'carriage': []}
for f, insts in sorted(PL.items()):
    name = f[:-4]
    if name in DROP: continue
    for k, o in enumerate(insts):
        assert np.allclose(o['R'], np.eye(3)), f'{f}: only pure translations are expected'
        t = o['t_mm']
        mesh = f'<geometry><mesh filename="package://z1_ext_gazebo/meshes/{name}.stl" scale="0.001 0.001 0.001"/></geometry>'
        geo['carriage' if is_moving(name, t) else 'rail_base'] += visual(
            f'{name}_{k}', [v / 1000 for v in t], mesh, COLOR.get(name, BIRCH), has_collision(name, t))

# Newer-design parts without STLs (visual only; their mass is in the inertials above).
DARK, PETG, BLACK = (0.25, 0.25, 0.27), (0.15, 0.35, 0.75), (0.08, 0.08, 0.08)
# Rack B (birch, m3): on the rack spacer, teeth up to the pitch line at y = -0.150 + 0.024.
geo['rail_base'] += box_visual('rack_B', (-0.67, -0.21387, 0.010), (0.67, my + PITCH_R, 0.028), BIRCH)
for s, x in (('minus', -0.615), ('plus', 0.615)):            # roller-lever limit switches
    geo['rail_base'] += box_visual(f'limit_switch_{s}', (x - 0.010, -0.124, 0.013), (x + 0.010, -0.114, 0.033), BLACK)
    geo['carriage'] += box_visual(f'switch_dog_{s}', (np.sign(x) * 0.112 - 0.006, -0.125, 0.030),
                                  (np.sign(x) * 0.112 + 0.006, -0.113, 0.044), BEECH)
geo['carriage'] += cyl_visual('gear_B', MOTOR_XY, PITCH_R, 0.010, 0.028, PETG)
geo['carriage'] += cyl_visual('gear_B_hub', MOTOR_XY, 0.011, 0.028, 0.044, PETG)
geo['carriage'] += box_visual('motor', motor_lo, motor_hi, DARK)

# ---- write --------------------------------------------------------------------------------
out = ['<?xml version="1.0"?>',
       '<!-- GENERATED by cad/tools/gen_rail_xacro.py. Do not edit by hand. -->',
       '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">',
       '  <!-- Link frames = CAD assembly frame (x along the rail, z up, z=0 = top of the base board).',
       '       rail_joint = 0 is mid-travel. -->',
       f'  <!-- Motor 57HD6013-03 (see MOTOR in the generator): force limit',
       f'       {MOTOR["hold_torque"]} N*m / {PITCH_R} m = {MOTOR["hold_torque"] / PITCH_R:.1f} N; reflected rotor+gear mass {reflected:.3f} kg. -->']
for link, p in (('rail_base', base), ('carriage', carriage)):
    c, I = p['com'], p['I']
    out += [f'  <link name="{link}">', '    <inertial>',
            f'      <origin xyz="{xyz_s(c)}" rpy="0 0 0"/>', f'      <mass value="${{mass_scale*{f6(p["mass"])}}}"/>',
            '      <inertia ' + ' '.join(f'{n}="${{mass_scale*{f6(I[a, b])}}}"' for n, a, b in
                                         (('ixx', 0, 0), ('ixy', 0, 1), ('ixz', 0, 2), ('iyy', 1, 1), ('iyz', 1, 2), ('izz', 2, 2))) + '/>',
            '    </inertial>'] + geo[link] + ['  </link>']
    print(f'{link}: mass {p["mass"]:.3f} kg, com {np.round(c, 4)}', file=sys.stderr)
print(f'board {board["mass"]:.3f} kg, reflected {reflected:.4f} kg, '
      f'force limit {MOTOR["hold_torque"] / PITCH_R:.1f} N', file=sys.stderr)
out.append('</robot>')
print('\n'.join(out))
