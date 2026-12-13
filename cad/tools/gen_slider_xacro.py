# Run INSIDE FreeCAD with the camera-slider document ("Slider") open:
#     exec(open('/home/luke/Desktop/projects/z1_ext/cad/tools/gen_slider_xacro.py').read())
#
# Writes
#   z1_ext_gazebo/meshes/slider/*.stl        visual meshes (one per link x material) + collision meshes
#   z1_ext_gazebo/urdf/slider.xacro           links slider_base + carriage, joint rail_joint
#   cad/slider/slider_mass_properties.json    masses / COM / inertia per link and per material
#
# Frames (metres, z up, x along the rails):
#   slider_base : on the floor (underside of the foot boards), under the arm mount at mid-travel
#   carriage    : centre of the top face of Body001 (the 4-hole plate) at mid-travel
#   rail_joint  : prismatic along x, 0 = mid-travel
import json, math, os
import FreeCAD as App
import Part, MeshPart

REPO = '/home/luke/Desktop/projects/z1_ext'
MESH_DIR = os.path.join(REPO, 'z1_ext_gazebo/meshes/slider')
XACRO = os.path.join(REPO, 'z1_ext_gazebo/urdf/slider.xacro')
PROPS = os.path.join(REPO, 'cad/slider/slider_mass_properties.json')

doc = App.getDocument('Slider')
TOP = doc.getObject('DIY_Camera_Slider')
CARRIAGE_GROUPS = ['Slider_base_assembly', 'Part__Feature080', 'Part__Feature081']
MOUNT_PLATE = 'Body001'

# Free carriage travel measured in FreeCAD by sweeping the carriage along x until it touches the
# end supports (copper tubes excluded: the rollers ride on them): -271.6 mm / +518.2 mm from the
# position saved in the model. Mid-travel is the joint zero; keep 5 mm off each end support.
TRAVEL_NEG, TRAVEL_POS = 271.6, 518.2
MID_SHIFT = (TRAVEL_POS - TRAVEL_NEG) / 2.0                 # mm, +x from saved position
HALF_TRAVEL = (TRAVEL_POS + TRAVEL_NEG) / 2.0 - 5.0         # mm

# Material per part, matched on the label. kg/m^3, or a fixed mass in kg.
MATERIALS = [  # (name, label substrings, density, fixed_mass, rgba)
    ('copper', ['Copper Tubes'], 8960.0, None, '0.72 0.45 0.20 1'),
    ('steel', ['Hexagon Nut', 'DIN 988', 'DIN 625'], 7850.0, None, '0.75 0.75 0.78 1'),
    ('motor', ['Stepper NEMA 17'], None, 0.28, '0.15 0.15 0.15 1'),   # typical 40 mm NEMA 17
    ('aluminium', ['GT2 Pulley'], 2700.0, None, '0.80 0.80 0.82 1'),
    ('wood', [''], 700.0, None, '0.90 0.73 0.39 1'),                  # Wood-Generic, everything else
]


def material_of(label):
    for m in MATERIALS:
        if any(s in label for s in m[1]):
            return m
    raise ValueError(label)


def gshape(o):
    s = o.Shape.copy()
    if o.TypeId == 'PartDesign::Body':          # Body.Shape already contains the body placement
        s.Placement = o.getParentGeoFeatureGroup().getGlobalPlacement().multiply(s.Placement)
    else:
        s.Placement = o.getGlobalPlacement()
    return s


def leaves(o):
    if o.TypeId == 'App::Part':
        return [l for c in o.Group for l in leaves(c)]
    if o.TypeId in ('Part::Feature', 'Part::Box', 'PartDesign::Body') and o.Visibility \
            and not o.Shape.isNull():
        return [o]
    return []


carriage_objs = [l for n in CARRIAGE_GROUPS for l in leaves(doc.getObject(n))]
carr_names = {o.Name for o in carriage_objs}
base_objs = [l for c in TOP.Group for l in leaves(c) if l.Name not in carr_names]

# ---- frames (mm, FreeCAD global) ----
plate = gshape(doc.getObject(MOUNT_PLATE))
top_face = max((f for f in plate.Faces if f.Surface.__class__.__name__ == 'Plane'
                and f.normalAt(0, 0).z > 0.99), key=lambda f: f.BoundBox.ZMax)
mount = top_face.CenterOfMass                      # saved position
floor_z = min(gshape(o).BoundBox.ZMin for o in base_objs)
CARR_ORIGIN = App.Vector(mount.x, mount.y, mount.z)            # carriage frame, saved position
BASE_ORIGIN = App.Vector(mount.x + MID_SHIFT, mount.y, floor_z)


def link_props(objs, origin):
    """Mass properties (SI) in a frame at `origin` with global axes; parts translated by -origin."""
    groups, total_m, mc = {}, 0.0, App.Vector()
    parts = []
    for o in objs:
        s = gshape(o)
        s.translate(-origin)
        m = material_of(o.Label)
        vol = s.Volume * 1e-9
        mass = m[3] if m[3] is not None else m[2] * vol
        com = s.CenterOfMass if hasattr(s, 'CenterOfMass') else s.Solids[0].CenterOfMass
        parts.append((o, s, m, mass))
        groups.setdefault(m[0], {'mass': 0.0, 'shapes': [], 'rgba': m[4]})
        groups[m[0]]['mass'] += mass
        groups[m[0]]['shapes'].append(s)
        total_m += mass
        mc += com * mass
    com = mc * (1.0 / total_m)                    # mm
    # inertia about link COM: each solid as uniform density (fixed-mass parts: mass / volume)
    I = [[0.0] * 3 for _ in range(3)]
    for o, s, m, mass in parts:
        rho = mass / (s.Volume * 1e-9)            # kg/m^3
        for so in s.Solids:
            M = so.MatrixOfInertia                # mm^5 about the solid's COM (unit density)
            v = so.Volume
            c = (so.CenterOfMass - com) * 1e-3    # m
            ms = rho * v * 1e-9
            Ic = [[M.A[4 * i + j] * 1e-15 * rho for j in range(3)] for i in range(3)]
            d = [c.x, c.y, c.z]
            r2 = c.x ** 2 + c.y ** 2 + c.z ** 2
            for i in range(3):
                for j in range(3):
                    I[i][j] += Ic[i][j] + ms * ((r2 if i == j else 0.0) - d[i] * d[j])
    return {'mass': total_m, 'com_m': [com.x * 1e-3, com.y * 1e-3, com.z * 1e-3],
            'inertia': {'ixx': I[0][0], 'ixy': I[0][1], 'ixz': I[0][2],
                        'iyy': I[1][1], 'iyz': I[1][2], 'izz': I[2][2]},
            'by_material_kg': {k: round(v['mass'], 4) for k, v in groups.items()}}, groups, parts


def write_mesh(shapes, path, lin, ang):
    comp = Part.makeCompound(shapes)
    mesh = MeshPart.meshFromShape(Shape=comp, LinearDeflection=lin, AngularDeflection=ang,
                                  Relative=False)
    mesh.write(path)
    return mesh.CountFacets


os.makedirs(MESH_DIR, exist_ok=True)
os.makedirs(os.path.dirname(PROPS), exist_ok=True)

base_p, base_g, base_parts = link_props(base_objs, BASE_ORIGIN)
carr_p, carr_g, carr_parts = link_props(carriage_objs, CARR_ORIGIN)

visuals = {'slider_base': [], 'carriage': []}
facets = {}
for link, groups in (('slider_base', base_g), ('carriage', carr_g)):
    for mat, g in sorted(groups.items()):
        fn = '%s_%s.stl' % (link, mat)
        facets[fn] = write_mesh(g['shapes'], os.path.join(MESH_DIR, fn), 0.2, 0.3)
        visuals[link].append((fn, g['rgba']))
# Collision: coarse meshes. Foot boards get boxes (clean contact with the floor when not anchored).
feet = [(o, s) for o, s, m, _ in base_parts if o.TypeId == 'Part::Box']
base_coll = [s for o, s, m, _ in base_parts if o.TypeId != 'Part::Box']
facets['slider_base_collision.stl'] = write_mesh(base_coll, os.path.join(MESH_DIR, 'slider_base_collision.stl'), 1.0, 0.6)
facets['carriage_collision.stl'] = write_mesh([s for _, s, _, _ in carr_parts], os.path.join(MESH_DIR, 'carriage_collision.stl'), 1.0, 0.6)


def f(x):
    return '%.6g' % x


def inertial(p):
    I = p['inertia']
    return ('    <inertial>\n      <origin xyz="%s %s %s" rpy="0 0 0"/>\n'
            '      <mass value="${mass_scale*%s}"/>\n'
            '      <inertia ixx="${mass_scale*%s}" ixy="${mass_scale*%s}" ixz="${mass_scale*%s}" '
            'iyy="${mass_scale*%s}" iyz="${mass_scale*%s}" izz="${mass_scale*%s}"/>\n    </inertial>\n'
            % (f(p['com_m'][0]), f(p['com_m'][1]), f(p['com_m'][2]), f(p['mass']),
               f(I['ixx']), f(I['ixy']), f(I['ixz']), f(I['iyy']), f(I['iyz']), f(I['izz'])))


def mesh_geom(fn):
    return ('<geometry><mesh filename="package://z1_ext_gazebo/meshes/slider/%s" '
            'scale="0.001 0.001 0.001"/></geometry>' % fn)


def link_xml(name, p, vis, coll_mesh, boxes):
    out = '  <link name="%s">\n' % name + inertial(p)
    for fn, rgba in vis:
        n = fn[:-4]
        out += ('    <visual name="%s">\n      <origin xyz="0 0 0" rpy="0 0 0"/>\n      %s\n'
                '      <material name="%s"><color rgba="%s"/></material>\n    </visual>\n'
                % (n, mesh_geom(fn), n, rgba))
    out += ('    <collision name="%s">\n      <origin xyz="0 0 0" rpy="0 0 0"/>\n      %s\n'
            '    </collision>\n' % (coll_mesh[:-4], mesh_geom(coll_mesh)))
    for i, (o, s) in enumerate(boxes):
        b = s.BoundBox
        out += ('    <collision name="foot_%d">\n      <origin xyz="%s %s %s" rpy="0 0 0"/>\n'
                '      <geometry><box size="%s %s %s"/></geometry>\n    </collision>\n'
                % (i, f((b.XMin + b.XMax) / 2e3), f((b.YMin + b.YMax) / 2e3), f((b.ZMin + b.ZMax) / 2e3),
                   f(b.XLength / 1e3), f(b.YLength / 1e3), f(b.ZLength / 1e3)))
    return out + '  </link>\n'


joint_z = (CARR_ORIGIN.z - BASE_ORIGIN.z) * 1e-3
xml = '''<?xml version="1.0"?>
<!-- GENERATED by cad/tools/gen_slider_xacro.py from %s. Do not edit by hand. -->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <!-- slider_base: floor under the arm mount at mid-travel. carriage: centre of the top face of
       Body001 (4-hole plate). rail_joint = 0 is mid-travel, free travel +-%.1f mm.
       Moving mass (carriage only, no arm): %.3f kg. -->
''' % (os.path.basename(doc.FileName), HALF_TRAVEL + 5.0, carr_p['mass'])
xml += link_xml('slider_base', base_p, visuals['slider_base'], 'slider_base_collision.stl', feet)
xml += link_xml('carriage', carr_p, visuals['carriage'], 'carriage_collision.stl', [])
xml += '''  <xacro:property name="slider_joint_z" value="%s"/>
  <xacro:property name="slider_half_travel" value="%s"/>
</robot>
''' % (f(joint_z), f(HALF_TRAVEL * 1e-3))
with open(XACRO, 'w') as fh:
    fh.write(xml)

# Carriage geometry is expressed relative to its own frame, and the base frame sits under the
# mid-travel mount point, so rail_joint origin = (0, 0, slider_joint_z) puts q = 0 at mid-travel.
summary = {
    'source': doc.FileName,
    'frames_mm_freecad_global': {'slider_base': list(BASE_ORIGIN), 'carriage_saved': list(CARR_ORIGIN)},
    'rail_joint_origin_m': [0.0, 0.0, joint_z],
    'travel_m': {'free_neg': TRAVEL_NEG * 1e-3, 'free_pos': TRAVEL_POS * 1e-3,
                 'mid_shift': MID_SHIFT * 1e-3, 'hard_limit': HALF_TRAVEL * 1e-3},
    'slider_base': base_p, 'carriage': carr_p, 'mesh_facets': facets,
}
with open(PROPS, 'w') as fh:
    json.dump(summary, fh, indent=2)
print(json.dumps(summary, indent=2))
