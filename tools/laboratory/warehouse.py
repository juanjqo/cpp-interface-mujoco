"""
Makes the asset environment_warehouse_a in Blender: a hall of 16 x 12 x 6 m with racks, pallets and boxes, and the light on them,
that Cycles computes.

    python3 textures.py OUT concrete
    blender -b -P warehouse.py -- OUT [quick]
    python3 light.py OUT warehouse
    python3 environment.py OUT ../../assets/files warehouse
    python3 compact.py ../../assets/files/warehouse_*.obj

It writes the contacts of the racks, etc. in OUT/warehouse_contacts.xml, for assets/environment_warehouse_a.xml.
"""
import math
import os
import random
import sys
import bpy
import bmesh
import numpy as np
from mathutils import Matrix, Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from cycles_light import bake, material, panorama, start  # noqa: E402
from shapes import OUT, box, export, join, lathe, new_object, rounded, smooth, tube, uv_box  # noqa: E402

args = sys.argv[sys.argv.index('--') + 1:]
QUICK = 'quick' in args
X, Y, Z = 8.0, 6.0, 6.0          # the hall: from -X to X, from -Y to Y, from 0 to Z
LOW = 2.4                        # where the blocks end, and the panels start
FRAMES = (-4.0, 0.0, 4.0)        # x of the frames of steel
GATE = (-1.6, 1.6, 3.6)          # y and height, in the wall of +X
DOOR = (3.1, 4.0, 2.1)
scene = start(QUICK)
random.seed(3)


# ------------------------------------------------------------------------------------------------ Materials
def patterned(m, build):
    """Adds to a material a color factor and a relief, from the position in the world."""
    t = m.node_tree
    b = t.nodes['Principled BSDF']
    position = t.nodes.new('ShaderNodeNewGeometry').outputs['Position']
    factor, height, distance = build(t, position)
    if factor:
        mix = t.nodes.new('ShaderNodeMix')
        mix.data_type, mix.blend_type = 'RGBA', 'MULTIPLY'
        mix.inputs[0].default_value = 1
        mix.inputs[6].default_value = b.inputs['Base Color'].default_value
        t.links.new(factor, mix.inputs[7])
        t.links.new(mix.outputs[2], b.inputs['Base Color'])
    if height:
        bump = t.nodes.new('ShaderNodeBump')
        bump.inputs['Distance'].default_value = distance
        t.links.new(height, bump.inputs['Height'])
        t.links.new(bump.outputs[0], b.inputs['Normal'])
    return m


def calculate(t, operation, *values):
    n = t.nodes.new('ShaderNodeMath')
    n.operation = operation
    for i, v in enumerate(values):
        if isinstance(v, (int, float)):
            n.inputs[i].default_value = v
        else:
            t.links.new(v, n.inputs[i])
    return n.outputs[0]


def noise(t, position, scale, low, high, stretch=(1, 1, 1)):
    """A gray between low and high."""
    m = t.nodes.new('ShaderNodeMapping')
    m.inputs['Scale'].default_value = stretch
    t.links.new(position, m.inputs[0])
    n = t.nodes.new('ShaderNodeTexNoise')
    n.inputs['Scale'].default_value, n.inputs['Detail'].default_value = scale, 5
    t.links.new(m.outputs[0], n.inputs['Vector'])
    r = t.nodes.new('ShaderNodeMapRange')
    r.inputs[1].default_value, r.inputs[2].default_value = 0.3, 0.7
    r.inputs[3].default_value, r.inputs[4].default_value = low, high
    t.links.new(n.outputs[0], r.inputs[0])
    return r.outputs[0]


def along_wall(t, position):
    """The horizontal position on any of the four walls, and the height."""
    s = t.nodes.new('ShaderNodeSeparateXYZ')
    t.links.new(position, s.inputs[0])
    return calculate(t, 'ADD', s.outputs[0], s.outputs[1]), s.outputs[2]


def blocks(t, position):
    u, z = along_wall(t, position)
    c = t.nodes.new('ShaderNodeCombineXYZ')
    t.links.new(u, c.inputs[0])
    t.links.new(z, c.inputs[1])
    n = t.nodes.new('ShaderNodeTexBrick')
    for k, v in {'Scale': 1.0, 'Brick Width': 0.40, 'Row Height': 0.20, 'Mortar Size': 0.008, 'Mortar Smooth': 0.6,
                 'Color1': (1, 1, 1, 1), 'Color2': (0.95, 0.95, 0.95, 1), 'Mortar': (0.70, 0.70, 0.70, 1)}.items():
        n.inputs[k].default_value = v
    t.links.new(c.outputs[0], n.inputs['Vector'])
    return n.outputs['Color'], calculate(t, 'SUBTRACT', 1, n.outputs['Fac']), 0.006


def ribs(period, depth, vertical=True, seam=0.0):
    """A folded sheet of steel: flat, with a rib each period."""
    def build(t, position):
        u, z = along_wall(t, position)
        w = calculate(t, 'PINGPONG', u if vertical else z, period/2)
        height = calculate(t, 'SMOOTH_MIN', calculate(t, 'DIVIDE', w, period*0.22), 1, 0.3)
        shade = noise(t, position, 0.7, 0.90, 1.05)
        if seam:
            line = calculate(t, 'GREATER_THAN', calculate(t, 'PINGPONG', u, seam/2), 0.008)
            shade = calculate(t, 'MULTIPLY', shade, calculate(t, 'ADD', 0.72, calculate(t, 'MULTIPLY', line, 0.28)))
        return shade, height, depth
    return build


def worn(low, high, scale=2.0, stretch=(1, 1, 1)):
    return lambda t, position: (noise(t, position, scale, low, high, stretch), None, 0)


COLORS = {'wall': (0.80, 0.80, 0.78), 'panel': (0.055, 0.24, 0.29), 'steel': (0.42, 0.44, 0.45), 'roof': (0.50, 0.52, 0.53),
          'gate': (0.66, 0.68, 0.69), 'rack': (0.03, 0.10, 0.34), 'beam': (0.80, 0.20, 0.02), 'wood': (0.52, 0.36, 0.20),
          'cardboard': (0.48, 0.31, 0.17), 'tape': (0.62, 0.47, 0.29), 'tote': (0.05, 0.33, 0.16), 'gray': (0.30, 0.31, 0.32),
          'yellow': (0.85, 0.56, 0.02), 'red': (0.62, 0.03, 0.02)}
M = {name: material(name, color, 0.6) for name, color in COLORS.items()}
patterned(M['wall'], blocks)
patterned(M['panel'], ribs(0.25, 0.035, seam=2.0))
patterned(M['gate'], ribs(0.12, 0.015, vertical=False))
patterned(M['roof'], ribs(0.30, 0.03))
patterned(M['wood'], worn(0.62, 1.15, 3.0, (4, 9, 9)))
patterned(M['cardboard'], worn(0.82, 1.12, 1.6))
patterned(M['steel'], worn(0.90, 1.06))
CONCRETE = material('concrete', roughness=0.4, texture='concrete_color')
LAMP = material('lamp', (1.0, 0.97, 0.92), emission=80.0)


# ------------------------------------------------------------------------------------------------ The hall
def quad(name, corners, mat):
    bm = bmesh.new()
    bm.faces.new([bm.verts.new(c) for c in corners])
    return new_object(name, bm, mat)


def wall(a, b, z0, z1, mat):
    """Only the side that is seen, at the left of the way from a to b."""
    return quad('w', ((*b, z0), (*a, z0), (*a, z1), (*b, z1)), mat)


contacts = []


def contact(center, half):
    contacts.append((tuple(center), tuple(half)))


W, E_, S, N = -X, X, -Y, Y
shell = []
for z0, z1, mat in ((0, LOW, 'wall'), (LOW, Z, 'panel')):
    shell += [wall((E_, N), (W, N), z0, z1, M[mat]), wall((W, N), (W, S), z0, z1, M[mat]), wall((W, S), (E_, S), z0, z1, M[mat])]
y0, y1, top = GATE
d0, d1, dtop = DOOR
shell += [wall((E_, S), (E_, y0), 0, LOW, M['wall']), wall((E_, y1), (E_, d0), 0, LOW, M['wall']),
          wall((E_, d1), (E_, N), 0, LOW, M['wall']), wall((E_, d0), (E_, d1), dtop, LOW, M['wall']),
          wall((E_, S), (E_, y0), LOW, Z, M['panel']), wall((E_, y1), (E_, N), LOW, Z, M['panel']),
          wall((E_, y0), (E_, y1), top, Z, M['panel']), wall((E_ + 0.10, y0), (E_ + 0.10, y1), 0, top, M['gate']),
          box('g', (E_ + 0.09, (d0 + d1)/2, dtop/2), (0.03, (d1 - d0)/2, dtop/2), M['gray']),
          box('g', (E_ + 0.045, d0 + 0.10, 1.05), (0.03, 0.05, 0.012), M['steel'])]
# The guides of the gate, its box, the frame of the door, and what covers the end of the blocks and their base
for y in (y0, y1):
    shell.append(box('f', (E_ - 0.01, y, top/2), (0.12, 0.06, top/2), M['yellow'], 0.004))
shell.append(box('f', (E_ - 0.17, 0, top + 0.20), (0.17, (y1 - y0)/2 + 0.10, 0.20), M['gate'], 0.01))
for y in (d0, d1):
    shell.append(box('f', (E_ + 0.02, y, dtop/2), (0.05, 0.03, dtop/2), M['steel'], 0.003))
shell.append(box('f', (E_ + 0.02, (d0 + d1)/2, dtop), (0.05, (d1 - d0)/2 + 0.03, 0.03), M['steel'], 0.003))
for z, h, out in ((LOW, 0.05, 0.03), (0.06, 0.06, 0.012)):
    shell += [box('f', (0, s*(Y - out), z), (X, out, h), M['steel']) for s in (-1, 1)]
    shell.append(box('f', (-X + out, 0, z), (out, Y, h), M['steel']))
    for a, b in (((-Y, y0 - 0.06), (y1 + 0.06, d0 - 0.03), (d1 + 0.03, Y)) if z < 1 else ((-Y, y0 - 0.06), (y1 + 0.06, Y))):
        shell.append(box('f', (X - out, (a + b)/2, z), (out, (b - a)/2, h), M['steel']))


def beam(a, b, height, width, side):
    """A profile I, from a to b, with its web along side."""
    a, b, side = Vector(a), Vector(b), Vector(side)
    x = (b - a).normalized()
    y = side.cross(x)
    frame = Matrix((x, y, side)).transposed().to_4x4()
    frame.translation = (a + b)/2
    half = (b - a).length/2
    parts = [box('i', (0, 0, s*(height/2 - 0.008)), (half, width/2, 0.008), M['steel']) for s in (-1, 1)]
    parts.append(box('i', (0, 0, 0), (half, 0.006, height/2 - 0.016), M['steel']))
    for p in parts:
        p.data.transform(frame)
    return parts


COLUMN = 0.26
overhead = [quad('r', ((-X, -Y, Z), (-X, Y, Z), (X, Y, Z), (X, -Y, Z)), M['roof'])]
for x in FRAMES:
    for s in (-1, 1):
        y = s*(Y - COLUMN/2)
        shell += beam((x, y, 0), (x, y, Z - 0.35), COLUMN, 0.20, (0, 1, 0))
        shell.append(box('p', (x, y, 0.012), (0.17, COLUMN/2, 0.012), M['steel']))
        contact((x, y, 1.5), (0.10, COLUMN/2, 1.5))
    overhead += beam((x, -Y, Z - 0.30), (x, Y, Z - 0.30), 0.36, 0.18, (0, 0, 1))
for y in np.arange(-Y + 1.0, Y, 2.0):
    overhead += beam((-X, y, Z - 0.06), (X, y, Z - 0.06), 0.12, 0.07, (0, 0, 1))
# Electricity, and a fire extinguisher, on the wall of -X
shell += [box('c', (-X + 0.13, -3.2, 1.45), (0.13, 0.30, 0.45), M['gray'], 0.008),
          box('c', (-X + 0.10, -2.55, 1.35), (0.08, 0.10, 0.15), M['gray'], 0.006),
          tube('c', (-X + 0.05, -3.2, 1.9), (-X + 0.05, -3.2, Z - 0.1), 0.022, M['gray'], 12),
          tube('c', (-X + 0.05, -2.55, 1.5), (-X + 0.05, -2.55, Z - 0.1), 0.014, M['gray'], 12)]
contact((-X + 0.13, -3.2, 1.45), (0.13, 0.30, 0.45))
bottle = lathe('e', rounded([(0, 0), (0.075, 0), (0.075, 0.44), (0.025, 0.50), (0.025, 0.55), (0, 0.55)], 0.03, 3), M['red'],
               (-X + 0.13, -1.7, 0.75), 24)
smooth(bottle)
shell += [bottle, box('e', (-X + 0.13, -1.7, 1.33), (0.02, 0.05, 0.02), M['gray']),
          box('e', (-X + 0.012, -1.7, 1.75), (0.006, 0.13, 0.13), M['red'])]

# The lamps, below the beams
housings, lights = [], []
for x in (-6.0, -2.0, 2.0, 6.0):
    for y in (-3.0, 0.6, 3.6):
        housings.append(box('h', (x, y, 5.02), (0.75, 0.075, 0.035), M['gray']))
        housings += [tube('h', (x + s*0.6, y, 5.05), (x + s*0.6, y, Z - 0.02), 0.004, M['gray'], 6) for s in (-1, 1)]
        lights.append(box('lamp', (x, y, 4.978), (0.73, 0.06, 0.006), LAMP))


def open_above(objects):
    """Without the faces that look up, which nobody sees: the light of the lamps, which comes from above, goes through."""
    for o in objects:
        bm = bmesh.new()
        bm.from_mesh(o.data)
        bmesh.ops.delete(bm, geom=[f for f in bm.faces if f.normal.z > 0.01], context='FACES')
        bm.to_mesh(o.data)
        bm.free()


open_above(overhead + housings + lights)
lamps = join('lamps', lights)
shell = join('shell', shell + overhead + housings)

# ------------------------------------------------------------------------------------------------ The racks and what they hold
goods = []
BAY, DEPTH, RACK_Y = 2.7, 1.0, Y - 0.85
LEVELS = (1.55, 3.05)
START = -5.8
BAYS = 4


def pallet(x, y, z, turned=False):
    """The center of its base, 1.2 x 0.8 x 0.144 m."""
    a, b = (0.4, 0.6) if turned else (0.6, 0.4)
    put = lambda u, v, w, du, dv, dw: goods.append(
        box('w', (x + (v if turned else u), y + (u if turned else v), z + w), (dv if turned else du, du if turned else dv, dw), M['wood']))
    for v in (-0.35, 0, 0.35):
        put(0, v, 0.011, 0.6, 0.05, 0.011)
        for u in (-0.53, 0, 0.53):
            put(u, v, 0.061, 0.07, 0.05, 0.039)
    for u in (-0.53, 0, 0.53):
        put(u, 0, 0.111, 0.07, 0.4, 0.011)
    for v in np.linspace(-0.35, 0.35, 5):
        put(0, v, 0.133, 0.6, 0.055, 0.011)
    return a, b


def carton(x, y, z, a, b, h, turn=0.0, kind='cardboard'):
    parts = [box('b', (0, 0, h/2), (a, b, h/2), M[kind], 0.004, 1)]
    if kind == 'cardboard':
        parts.append(box('b', (0, 0, h/2), (a + 0.001, 0.028, h/2 + 0.001), M['tape']))
    else:   # the rim of a tote, and its lid
        parts.append(box('b', (0, 0, h - 0.03), (a + 0.012, b + 0.012, 0.022), M[kind], 0.004, 1))
    for p in parts:
        p.data.transform(Matrix.Translation((x, y, z)) @ Matrix.Rotation(turn, 4, 'Z'))
    goods.extend(parts)


def load(x, y, z, kind, turned=False):
    """A pallet with something on it."""
    a, b = pallet(x, y, z, turned)
    base, height = z + 0.144, 0.0
    if kind == 'big':      # four big boxes on each of two rows
        for row in range(random.choice((1, 2))):
            for i in (-1, 1):
                for j in (-1, 1):
                    carton(x + i*a*0.49, y + j*b*0.49, base + 0.42*row, a*0.475, b*0.475, 0.415, random.uniform(-0.02, 0.02))
            height = 0.42*(row + 1)
    elif kind == 'small':
        rows = random.choice((2, 3))
        n = (3, 2) if a > b else (2, 3)
        for row in range(rows):
            for i in range(n[0]):
                for j in range(n[1]):
                    if row == rows - 1 and random.random() < 0.35:
                        continue
                    carton(x + a*(2*i + 1 - n[0])/n[0], y + b*(2*j + 1 - n[1])/n[1], base + 0.27*row, a/n[0]*0.95, b/n[1]*0.95, 0.265,
                           random.uniform(-0.03, 0.03))
        height = 0.27*rows
    elif kind == 'totes':
        for row in range(2):
            for i in (-1, 1):
                for j in (-1, 1):
                    carton(x + i*a*0.49, y + j*b*0.49, base + 0.32*row, a*0.45, b*0.45, 0.315, 0, 'tote' if (i*j > 0) else 'gray')
        height = 0.64
    contact((x, y, z + (0.144 + height)/2), (a, b, (0.144 + height)/2))


for k in range(BAYS + 1):
    x = START + k*BAY
    for s in (-1, 1):
        goods.append(box('u', (x, RACK_Y + s*DEPTH/2, 2.1), (0.045, 0.035, 2.1), M['rack']))
        goods.append(box('u', (x, RACK_Y + s*DEPTH/2, 0.006), (0.075, 0.07, 0.006), M['rack']))
    zs = np.linspace(0.25, 3.95, 7)
    for i, (a, b) in enumerate(zip(zs, zs[1:])):
        s = 1 if i % 2 else -1
        goods.append(tube('u', (x, RACK_Y - s*DEPTH/2, a), (x, RACK_Y + s*DEPTH/2, b), 0.014, M['rack'], 6))
    contact((x, RACK_Y, 2.1), (0.045, DEPTH/2 + 0.035, 2.1))
    goods.append(box('y', (x, RACK_Y - DEPTH/2 - 0.10, 0.2), (0.07, 0.05, 0.2), M['yellow'], 0.008))   # it protects the rack
    contact((x, RACK_Y - DEPTH/2 - 0.10, 0.2), (0.07, 0.05, 0.2))
for k in range(BAYS):
    x = START + (k + 0.5)*BAY
    for z in LEVELS:
        goods += [box('t', (x, RACK_Y + s*DEPTH/2, z - 0.055), (BAY/2 - 0.045, 0.025, 0.055), M['beam']) for s in (-1, 1)]
        contact((x, RACK_Y, z - 0.055), (BAY/2 - 0.045, DEPTH/2 + 0.025, 0.055))
    plan = (('small', 'big'), ('big', 'totes'), ('totes', None), ('small', 'small'))[k]
    high = (('big', None), ('small', 'big'), ('big', 'small'), (None, 'totes'))[k]
    ground = (('big', 'small'), (None, 'big'), ('small', 'empty'), ('totes', 'big'))[k]
    for z, kinds in zip((0.0, *LEVELS), (ground, plan, high)):
        for s, kind in zip((-1, 1), kinds):
            if kind:
                load(x + s*0.65, RACK_Y, z, kind)
for i in range(6):   # empty pallets, one over the other
    pallet(-7.0, -4.9, 0.144*i, True)
contact((-7.0, -4.9, 0.432), (0.4, 0.6, 0.432))
load(-5.7, -5.2, 0, 'big')
for y in (GATE[0] - 0.35, GATE[1] + 0.35):   # beside the gate
    post = lathe('y', rounded([(0, 0), (0.08, 0), (0.08, 1.0), (0, 1.0)], 0.03, 3), M['yellow'], (X - 0.45, y, 0), 24)
    smooth(post)
    goods.append(post)
    contact((X - 0.45, y, 0.5), (0.07, 0.07, 0.5))
goods = join('goods', goods)

# The lines on the floor: along the racks, and to the gate
lines = []
for a, b in (((START - 0.4, 3.55), (START + BAYS*BAY + 0.4, 3.55)), ((START - 0.4, 3.55), (START - 0.4, Y - 0.1)),
             ((START + BAYS*BAY + 0.4, 3.55), (START + BAYS*BAY + 0.4, Y - 0.1)), ((3.4, GATE[0]), (X - 0.05, GATE[0])),
             ((3.4, GATE[1]), (X - 0.05, GATE[1])), ((3.4, GATE[0]), (3.4, GATE[1]))):
    x0, x1, u, v = min(a[0], b[0]) - 0.04, max(a[0], b[0]) + 0.04, min(a[1], b[1]) - 0.04, max(a[1], b[1]) + 0.04
    lines.append(quad('l', ((x0, u, 0.001), (x1, u, 0.001), (x1, v, 0.001), (x0, v, 0.001)), M['yellow']))
lines = join('lines', lines)
uv_box(lines, (1, 1))
export(lines, 'warehouse_lines')


# ------------------------------------------------------------------------------------------------ Their light
def unfold(o, margin, coarse=()):
    """A place for each face in the image: smaller for the materials whose details are not seen."""
    bpy.ops.object.select_all(action='DESELECT')
    o.select_set(True)
    bpy.context.view_layer.objects.active = o
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.mesh.select_all(action='SELECT')
    bpy.ops.uv.smart_project(angle_limit=math.radians(60), island_margin=0, area_weight=0.0, scale_to_bounds=False)
    bpy.ops.object.mode_set(mode='OBJECT')
    layer = o.data.uv_layers[0].data
    for p in o.data.polygons:
        if o.data.materials[p.material_index].name in coarse:
            for i in p.loop_indices:
                layer[i].uv *= 0.45
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.mesh.select_all(action='SELECT')
    bpy.ops.uv.select_all(action='SELECT')
    bpy.ops.uv.pack_islands(margin=margin, margin_method='FRACTION', rotate=True)
    bpy.ops.object.mode_set(mode='OBJECT')


unfold(shell, 0.0012, ('roof',))
unfold(goods, 0.0012)
floor = quad('floor', ((-X, -Y, 0), (X, -Y, 0), (X, Y, 0), (-X, Y, 0)), CONCRETE)
uv_box(floor, (3, 3))
CONCRETE.node_tree.nodes['Principled BSDF'].inputs['Specular IOR Level'].default_value = 0.3
uv_box(lamps, (1, 1))
export(lamps, 'warehouse_lamps')
k = 2 if QUICK else 1
parts = []
for o in (shell, goods):   # each color is a mesh, and those of an object share its image
    copy = o.copy()
    copy.data = o.data.copy()
    scene.collection.objects.link(copy)
    bpy.ops.object.select_all(action='DESELECT')
    copy.select_set(True)
    bpy.context.view_layer.objects.active = copy
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.mesh.separate(type='MATERIAL')
    bpy.ops.object.mode_set(mode='OBJECT')
    for part in list(bpy.context.selected_objects):
        name = part.data.materials[part.data.polygons[0].material_index].name
        export(part, 'warehouse_' + o.name + '_' + name)
        parts.append(part)
for part in parts:
    bpy.data.objects.remove(part)
with open(os.path.join(OUT, 'warehouse_contacts.xml'), 'w') as f:
    number = lambda x: ('%.3f' % x).rstrip('0').rstrip('.').replace('-0', '-0') if abs(x) > 5e-4 else '0'
    for center, half in contacts:
        f.write('      <geom class="collision" size="%s" pos="%s"/>\n' % (' '.join(map(number, half)), ' '.join(map(number, center))))
print('CONTACTS', len(contacts), 'FACES', len(shell.data.polygons), len(goods.data.polygons))
if 'meshes' not in args:
    options = {'pass_filter': {'DIRECT', 'INDIRECT', 'COLOR'}}
    bake(shell, 'warehouse_shell', 2048//k, 'DIFFUSE', **options)
    bake(goods, 'warehouse_goods', 2048//k, 'DIFFUSE', **options)
    panorama((0, -1.0, 1.5), QUICK)
    if 'view' in args:   # as Cycles draws it
        camera = bpy.data.cameras.new('view')
        camera.lens = 20
        o = bpy.data.objects.new('view', camera)
        o.location = (6.8, -5.2, 1.9)
        o.rotation_euler = (Vector((-3.5, 3.5, 1.5)) - o.location).to_track_quat('-Z', 'Y').to_euler()
        scene.collection.objects.link(o)
        scene.camera = o
        scene.render.resolution_x, scene.render.resolution_y = 1280, 720
        scene.cycles.samples = 256
        scene.render.image_settings.file_format = 'PNG'
        scene.render.image_settings.color_depth = '8'
        scene.render.filepath = os.path.join(OUT, 'view.png')
        bpy.ops.render.render(write_still=True)
