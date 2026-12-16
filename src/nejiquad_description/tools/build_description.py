"""Fusion export -> nejiquad_description meshes/*.stl + urdf/inertial.xacro.

Usage: python3 build_description.py <export_dir> <nejiquad_description dir>

<export_dir> holds the JSON results of fusion_export_bodies.ts (FL.json, RL.json, BODY.json,
PLAT.json: one per occurrence group, see README.md) and fusion_export_servos.ts (tr.json), run
read-only on the assembly Quadruped_v1_assembly_C2. Right legs are mirrored from the left ones
(FR = mirror of FL, RR = mirror of RL; the Fusion parts are mirror images, same volumes).
Needs: numpy scipy trimesh shapely mapbox_earcut fast-simplification.
"""
import base64, json, math, os, sys
import numpy as np, trimesh, fast_simplification


def load_export(path):
    """Fusion tool output (JSON with 'result') -> {occurrence/body: dict(V=mm, I=indices, ...)}."""
    d = json.load(open(path))
    r = d['result'] if isinstance(d, dict) and 'result' in d else d
    res = {}
    for k, v in r.items():
        if not isinstance(v, dict):
            continue
        e = dict(v)
        if 'v' in v:  # int16, 0.01 cm units, world coordinates
            e['V'] = (np.frombuffer(base64.b64decode(v['v']), dtype='<i2').astype(float).reshape(-1, 3) / 10.0).tolist()
            if 'i' in v:
                e['I'] = np.frombuffer(base64.b64decode(v['i']), dtype='<u2').tolist()
            del e['v']
            e.pop('i', None)
        res[k] = e
    return res


EXP, OUT = sys.argv[1], sys.argv[2]
d = {}
for n in ['FL', 'RL', 'BODY', 'PLAT']:
    d.update(load_export(os.path.join(EXP, n + '.json')))
tr = json.load(open(os.path.join(EXP, 'tr.json')))

RHO_PLA = 0.95e-3      # kg/cm^3 effective (printed, ~77 % of solid PLA 1.24)
M_SERVO = 0.060
M_HORN = 0.005
NEUTRAL_PITCH = math.radians(38.0)
NEUTRAL_KNEE = math.radians(-72.1)
PITCH_Z = 181.6; ROLL_Z = 191.6; ROLL_Y = 50.0; HIP_X = 101.2
FOOT_Y = 123.2   # foot cylinder centre (Tibia_L, z<14)
THIGH = 100.0

def Ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])

def frames(fx, sy):
    """world (mm) origin + rotation of each link frame at the neutral pose."""
    f = {}
    f['base'] = (np.array([0, 0, PITCH_Z]), np.eye(3))
    f['hip'] = (np.array([fx * HIP_X, sy * ROLL_Y, ROLL_Z]), np.eye(3))
    po = np.array([fx * HIP_X, sy * FOOT_Y, PITCH_Z])
    R1 = Ry(NEUTRAL_PITCH)
    f['thigh'] = (po, R1)
    R2 = R1 @ Ry(NEUTRAL_KNEE)
    f['shank'] = (po + R1 @ np.array([0, 0, -THIGH]), R2)
    return f

def body_items(occ, mirror):
    out = []
    for k, e in d.items():
        if not k.startswith(occ + '/'):
            continue
        out.append((k, e, mirror))
    return out

def mesh_of(e, mirror):
    V = np.array(e['V'], float)
    I = np.array(e['I'], int).reshape(-1, 3) if 'I' in e else np.arange(len(V)).reshape(-1, 3)
    if mirror:
        V = V * np.array([1, -1, 1]); I = I[:, ::-1]
    return V, I

def inertia_world(e, mirror):
    """mass [kg], com [mm], inertia about com [kg m^2] in world axes, PLA density."""
    m = RHO_PLA * e['vol']
    k = m / e['mass']
    c = np.array(e['com']) * 10.0  # mm
    x = e['xyz'][1:]  # xx yy zz xy yz xz about origin, kg cm^2, steel
    Io = np.array([[x[0], x[3], x[5]], [x[3], x[1], x[4]], [x[5], x[4], x[2]]]) * k * 1e-4
    cm = c * 1e-3
    Ic = Io - m * (cm.dot(cm) * np.eye(3) - np.outer(cm, cm))
    if mirror:
        c = c * np.array([1, -1, 1]); S = np.diag([1, -1, 1]); Ic = S @ Ic @ S
    return m, c, Ic

def check_inertia_sign():  # Fusion products of inertia are tensor entries (sign +1)
    e = d['Tibia_FL_h12:1/Tibia_L']
    pr = sorted(e['pr'][1:4])
    for sgn in (1, -1):
        x = e['xyz'][1:]
        Io = np.array([[x[0], sgn*x[3], sgn*x[5]], [sgn*x[3], x[1], sgn*x[4]], [sgn*x[5], sgn*x[4], x[2]]])
        c = np.array(e['com']); m = e['mass']
        Ic = Io - m * (c.dot(c) * np.eye(3) - np.outer(c, c))
        print('sign', sgn, sorted(np.linalg.eigvalsh(Ic)), pr)
check_inertia_sign()

# ---------- simple servo / horn meshes (own shapes, DS3218 dimensions only) ----------
A20 = math.radians(20)
U = np.array([math.cos(A20), 0, math.sin(A20)]); W = np.array([-math.sin(A20), 0, math.cos(A20)]); Y = np.array([0, 1, 0])
def box_uyw(u0, u1, y0, y1, w0, w1):
    b = trimesh.creation.box(extents=[u1 - u0, y1 - y0, w1 - w0])
    b.apply_translation([(u0 + u1) / 2, (y0 + y1) / 2, (w0 + w1) / 2])
    M = np.eye(4); M[:3, 0] = U; M[:3, 1] = Y; M[:3, 2] = W
    b.apply_transform(M); return b
def cyl_y(r, y0, y1, x=0, z=0, sections=24):
    c = trimesh.creation.cylinder(radius=r, height=y1 - y0, sections=sections)
    c.apply_transform(trimesh.transformations.rotation_matrix(-math.pi / 2, [1, 0, 0]))
    c.apply_translation([x, (y0 + y1) / 2, z]); return c
servo = trimesh.util.concatenate([
    box_uyw(-30, 10, -41, -13.5, -10, 10),       # case
    box_uyw(-36.4, 16.4, -13.5, -10.3, -10, 10),  # mounting ears
    box_uyw(-30, 10, -10.3, 0.5, -10, 10),        # upper case
    cyl_y(6.5, 0.5, 1.0),                         # boss
    cyl_y(3.0, 0.5, 4.9),                         # output spline
])
# horn: boss + arm plate (hull of r7.2 at origin and r3.5 at z=24.8)
ang = np.linspace(0, 2 * math.pi, 33)[:-1]
pts = np.vstack([np.c_[7.2 * np.cos(ang), 7.2 * np.sin(ang)], np.c_[3.5 * np.cos(ang), 24.8 + 3.5 * np.sin(ang)]])
from scipy.spatial import ConvexHull
hull = pts[ConvexHull(pts).vertices]
import shapely.geometry as sg
arm = trimesh.creation.extrude_polygon(sg.Polygon(hull), height=2.5)  # along +z
# polygon xy -> horn (x, z); extrusion z -> horn y in [2.4, 4.9]
M = np.array([[1, 0, 0, 0], [0, 0, 1, 2.4], [0, 1, 0, 0], [0, 0, 0, 1]], float)
arm.apply_transform(M)
horn = trimesh.util.concatenate([cyl_y(4.5, -1.1, 4.9), arm])
for mm, nm in ((servo, 'ds3218_simple'), (horn, 'servo_horn_simple')):
    mm.export(os.path.join(OUT, 'meshes', nm + '.stl'))

def T_of(name):
    a = np.array(tr[name]).reshape(4, 4); a = a.copy(); a[:3, 3] *= 10.0; return a  # mm

# servo case inertia in its frame (box 20 x 41.5 x 40, centre at u=-10, y=-20.25)
def servo_inertial(T):
    cl = -10 * U + -20.25 * Y
    c = T[:3, :3] @ cl + T[:3, 3]
    a, b, h = 0.040, 0.0415, 0.020
    Il = M_SERVO / 12 * np.diag([b*b + h*h, a*a + h*h, a*a + b*b])  # in (u,y,w)
    Rl = np.c_[U, Y, W]
    R = T[:3, :3] @ Rl
    return M_SERVO, c, R @ Il @ R.T
def horn_inertial(T):
    c = T[:3, :3] @ np.array([0, 2.0, 8.0]) + T[:3, 3]
    return M_HORN, c, np.eye(3) * M_HORN * 0.012**2 / 3

# ---------- links ----------
LEGS = {'fl': (1, 1, 'FL', False, 1), 'fr': (1, -1, 'FL', True, 4),
        'rl': (-1, 1, 'RL', False, 7), 'rr': (-1, -1, 'RL', True, 10)}
links = {}  # name -> dict(parts=[(V,I)], inert=[(m,c,I)], servos=[T], horns=[T], frame)
def add(link, frame):
    links.setdefault(link, dict(parts=[], inert=[], servos=[], horns=[], frame=frame))
    return links[link]

fb = frames(1, 1)['base']
B = add('base_link', fb)
for k, e in d.items():
    if k.startswith('Body_Shell_C2:1/'):
        B['parts'].append(mesh_of(e, False)); B['inert'].append(inertia_world(e, False))
for leg, (fx, sy, src, mir, s0) in LEGS.items():
    for k, e in d.items():
        if k.startswith(f'Roll_Holder_{src}:1/'):
            B['parts'].append(mesh_of(e, mir)); B['inert'].append(inertia_world(e, mir))
    T = T_of(f'DS3218:{s0}'); B['servos'].append(T); B['inert'].append(servo_inertial(T))
    F = frames(fx, sy)
    groups = {'hip': (f'HipStage_{src}_h12_ext20:1', [s0 + 1], [s0]),
              'thigh': (f'Femur_{src}_h12:1', [s0 + 2], [s0 + 1]),
              'shank': (f'Tibia_{src}_h12:1', [], [s0 + 2])}
    for ln, (occ, sv, hn) in groups.items():
        L = add(f'{leg}_{ln}_link', F[ln])
        for k, e in d.items():
            if k.startswith(occ + '/'):
                L['parts'].append(mesh_of(e, mir)); L['inert'].append(inertia_world(e, mir))
        for s in sv:
            T = T_of(f'DS3218:{s}'); L['servos'].append(T); L['inert'].append(servo_inertial(T))
        for h in hn:
            T = T_of(f'Servo_Horn:{h}'); L['horns'].append(T); L['inert'].append(horn_inertial(T))

# electronics (Pi 5, PCA9685 + mount, XIAO board, wiring) on the platform
B['inert'].append((0.13, np.array([0, 0, 190.0]), np.eye(3) * 0.13 * 0.05**2 / 6))
# M3 hardware per leg ~53 g: split body 10 / hip 20 / thigh 15 / shank 8 g, body extra 20 g
HW = {'hip': 0.020, 'thigh': 0.015, 'shank': 0.008}

def rpy_of(R):
    # URDF fixed-axis rpy (R = Rz(y) Ry(p) Rx(r))
    p = math.asin(max(-1, min(1, -R[2, 0])))
    if abs(math.cos(p)) > 1e-9:
        r = math.atan2(R[2, 1], R[2, 2]); y = math.atan2(R[1, 0], R[0, 0])
    else:
        r = math.atan2(-R[1, 2], R[1, 1]); y = 0.0
    return r, p, y

meshdir = os.path.join(OUT, 'meshes')
xacro = ['<?xml version="1.0"?>',
         '<!-- GENERATED by tools/build_description.py from the Fusion assembly Quadruped_v1_assembly_C2.',
         '     Do not edit by hand. Mass: printed parts at PLA %.2f g/cm3 (effective), DS3218 %d g, horn %d g,' % (RHO_PLA * 1e3, M_SERVO * 1e3, M_HORN * 1e3),
         '     M3 hardware and electronics estimated. -->',
         '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">']
summary = {}
total = 0
for ln, L in links.items():
    o, R = L['frame']
    # printed mesh in link frame (mm)
    Vs, Is, off = [], [], 0
    for V, I in L['parts']:
        Vs.append(V); Is.append(I + off); off += len(V)
    V = np.vstack(Vs); I = np.vstack(Is)
    Vl = (V - o) @ R
    tm = trimesh.Trimesh(Vl, I, process=True)
    target = 0.45 if len(tm.faces) > 6000 else 0.0
    if target > 0:
        v2, f2 = fast_simplification.simplify(tm.vertices.astype(np.float32), tm.faces.astype(np.int32), target_reduction=target)
        tm = trimesh.Trimesh(v2, f2)
    tm.export(os.path.join(meshdir, ln.replace('_link', '') + '.stl'))
    # inertial
    items = list(L['inert'])
    key = ln.split('_')[1] if ln != 'base_link' else None
    if key in HW:
        cs = [c for _, c, _ in items]; mm_ = [m for m, _, _ in items]
        items.append((HW[key], np.average(cs, axis=0, weights=mm_), np.zeros((3, 3))))
    if ln == 'base_link':
        items.append((0.040, np.array([0, 0, 190.0]), np.zeros((3, 3))))
    M = sum(m for m, _, _ in items)
    C = sum(m * c for m, c, _ in items) / M
    Iw = np.zeros((3, 3))
    for m, c, Ic in items:
        r = (c - C) * 1e-3
        Iw += Ic + m * (r.dot(r) * np.eye(3) - np.outer(r, r))
    Cl = R.T @ (C - o) * 1e-3
    Il = R.T @ Iw @ R
    total += M
    summary[ln] = (M, Cl)
    nm = ln.replace('_link', '')
    xacro.append(f'  <xacro:macro name="inertial_{nm}">')
    xacro.append(f'    <inertial>')
    xacro.append(f'      <origin xyz="{Cl[0]:.5f} {Cl[1]:.5f} {Cl[2]:.5f}"/>')
    xacro.append(f'      <mass value="{M:.4f}"/>')
    xacro.append(f'      <inertia ixx="{Il[0,0]:.4e}" ixy="{Il[0,1]:.4e}" ixz="{Il[0,2]:.4e}" iyy="{Il[1,1]:.4e}" iyz="{Il[1,2]:.4e}" izz="{Il[2,2]:.4e}"/>')
    xacro.append(f'    </inertial>')
    xacro.append(f'  </xacro:macro>')
    # servo + horn visuals
    xacro.append(f'  <xacro:macro name="servo_visuals_{nm}">')
    for kind, Ts in (('ds3218_simple', L['servos']), ('servo_horn_simple', L['horns'])):
        for T in Ts:
            Rl = R.T @ T[:3, :3]; pl = R.T @ (T[:3, 3] - o) * 1e-3
            r, p, y = rpy_of(Rl)
            mat = 'servo_black' if kind == 'ds3218_simple' else 'horn_silver'
            xacro.append(f'    <visual><origin xyz="{pl[0]:.5f} {pl[1]:.5f} {pl[2]:.5f}" rpy="{r:.5f} {p:.5f} {y:.5f}"/>'
                         f'<geometry><mesh filename="package://nejiquad_description/meshes/{kind}.stl" scale="0.001 0.001 0.001"/></geometry>'
                         f'<material name="{mat}"/></visual>')
    xacro.append(f'  </xacro:macro>')
xacro.append('</robot>')
open(os.path.join(OUT, 'urdf', 'inertial.xacro'), 'w').write('\n'.join(xacro) + '\n')
for k, (m, c) in summary.items():
    print(f'{k:16s} {m*1000:7.1f} g  com {np.round(c*1000,1)}')
print('total', round(total * 1000), 'g')
