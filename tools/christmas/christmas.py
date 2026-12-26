"""
Makes in Blender the objects of the example christmas: the reindeer, the hat, the sled and the presents. Each one is in the frame of the
body that has it: the trunk of the quadruped, the head of the humanoid, and the sled.

    blender -b -P christmas.py -- OUT
"""
import math
import os
import random
import sys
import bpy
import bmesh
from mathutils import Matrix, Vector, noise

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'laboratory'))
from shapes import box, export, join, lathe, new_object, rounded, smooth, tube, uv_box  # noqa: E402

bpy.ops.wm.read_factory_settings(use_empty=True)
random.seed(24)


# ------------------------------------------------------------------------------------------------ Shapes
def spline(points, steps):
    """Points and radii (x, y, z, r) of a smooth curve through some of them (Catmull-Rom)."""
    p = [Vector(q) for q in points]
    p = [2*p[0] - p[1]] + p + [2*p[-1] - p[-2]]
    out = []
    for a, b, c, d in zip(p, p[1:], p[2:], p[3:]):
        for i in range(steps):
            t = i/steps
            out.append(0.5*(2*b + (c - a)*t + (2*a - 5*b + 4*c - d)*t*t + (3*b - a - 3*c + d)*t**3))
    return out + [p[-2]]


def swept(name, points, steps=6, segments=12, flat=1.0, closed=False, open_start=False):
    """A tube along a curve of points (x, y, z, radius), with round ends. flat scales it across."""
    curve = spline(points, steps)
    if not closed:   # the round ends
        for end, inner in ((0, 1), (-1, -2))[open_start:]:
            r, out = curve[end].w, (curve[end].xyz - curve[inner].xyz).normalized()
            cap = [Vector((*(curve[end].xyz + out*r*math.sin(a)), r*math.cos(a))) for a in (0.5, 1.0, 1.45)]
            curve = cap[::-1] + curve if end == 0 else curve + cap
    bm, rings = bmesh.new(), []
    n = len(curve)
    direction = lambda i: ((curve[(i + 1) % n] - curve[i - 1]).xyz if closed or 0 < i < n - 1
                           else (curve[1] - curve[0]).xyz if i == 0 else (curve[-1] - curve[-2]).xyz).normalized()
    t = direction(0)
    side = t.orthogonal().normalized() if abs(t.y) > 0.9 else (Vector((0, 1, 0)) - t*t.y).normalized()
    for i, q in enumerate(curve):
        t = direction(i)
        side = (side - t*side.dot(t)).normalized()
        up = t.cross(side)
        rings.append([bm.verts.new(q.xyz + q.w*(math.cos(a)*side*flat + math.sin(a)*up))
                      for a in (2*math.pi*k/segments for k in range(segments))])
    pairs = list(zip(rings, rings[1:])) + ([(rings[-1], rings[0])] if closed else [])
    for a, b in pairs:
        for k in range(segments):
            bm.faces.new((a[k], a[(k + 1) % segments], b[(k + 1) % segments], b[k]))
    if not closed:
        bm.faces.new(rings[0][::-1])
        bm.faces.new(rings[-1])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    o = new_object(name, bm, None)
    smooth(o, 50)
    return o


def blob(name, parts, faces):
    """A soft body from ellipsoids (center, half sizes[, rotation about y]) that melt together."""
    data = bpy.data.metaballs.new(name)
    data.resolution = 0.009
    data.threshold = 0.6
    ball = bpy.data.objects.new(name, data)
    bpy.context.scene.collection.objects.link(ball)
    for center, half, *turn in parts:
        e = data.elements.new(type='ELLIPSOID')
        e.co = center
        e.radius = 1
        e.size_x, e.size_y, e.size_z = (h/0.62 for h in half)
        e.rotation = Matrix.Rotation(turn[0] if turn else 0, 3, 'Y').to_quaternion()
    bpy.context.view_layer.update()
    bpy.ops.object.select_all(action='DESELECT')
    ball.select_set(True)
    bpy.context.view_layer.objects.active = ball
    bpy.ops.object.convert(target='MESH')
    o = bpy.context.view_layer.objects.active
    if len(o.data.polygons) > faces:
        m = o.modifiers.new('less', 'DECIMATE')
        m.ratio = faces/len(o.data.polygons)
        bpy.ops.object.modifier_apply(modifier='less')
    smooth(o, 180)
    return o


def shag(name, o, count, length, width, pull=(0, 0, 0), where=lambda p, n: True):
    """Locks of hair on an object: thin spikes, along its normals and the pull."""
    mesh = o.data
    mesh.calc_loop_triangles()
    triangles = [t for t in mesh.loop_triangles if where(t.center, t.normal)]
    weights = [t.area for t in triangles]
    bm = bmesh.new()
    for t in random.choices(triangles, weights, k=count):
        a, b, c = (mesh.vertices[i].co for i in t.vertices)
        u, v = sorted((random.random(), random.random()))
        root = u*a + (v - u)*b + (1 - v)*c
        d = (t.normal + Vector(pull) + 0.35*Vector((random.gauss(0, 1), random.gauss(0, 1), random.gauss(0, 1)))).normalized()
        s = d.orthogonal().normalized()
        k = d.cross(s)
        l = length*random.uniform(0.6, 1.2)
        base = [bm.verts.new(root - 0.3*l*t.normal*0.3 + width*(math.cos(x)*s + math.sin(x)*k)) for x in (0, 2.1, 4.2)]
        middle = [bm.verts.new(root + 0.5*l*d + 0.7*width*(math.cos(x)*s + math.sin(x)*k)) for x in (0, 2.1, 4.2)]
        tip = bm.verts.new(root + l*(d + 0.35*Vector(pull)).normalized())
        for i in range(3):
            j = (i + 1) % 3
            bm.faces.new((base[i], base[j], middle[j], middle[i]))
            bm.faces.new((middle[i], middle[j], tip))
    out = new_object(name, bm, None)
    smooth(out, 180)
    return out


def sphere(name, center, radius, segments=20, scale=(1, 1, 1)):
    bm = bmesh.new()
    bmesh.ops.create_uvsphere(bm, u_segments=segments, v_segments=segments//2, radius=radius)
    bmesh.ops.transform(bm, matrix=Matrix.Translation(center) @ Matrix.Diagonal((*scale, 1)), verts=bm.verts)
    o = new_object(name, bm, None)
    smooth(o, 180)
    return o


def ring(name, center, radii, r, tilt=0.0, count=24, segments=10, flat=1.0):
    """A closed tube around the x axis, turned about y."""
    turn = Matrix.Rotation(tilt, 3, 'Y')
    points = []
    for k in range(count + 1):
        a = 2*math.pi*k/count
        points.append((*(Vector(center) + turn @ Vector((0, radii[0]*math.cos(a), radii[1]*math.sin(a)))), r))
    o = swept(name, points[:-1] + points[:1], 2, segments, flat)
    return o


def save(name, objects, uv=None):
    o = join(name, objects)
    if uv:
        while o.data.uv_layers:
            o.data.uv_layers.remove(o.data.uv_layers[0])
        uv_box(o, uv)
    export(o)
    print('SAVED', name, len(o.data.polygons), 'faces')


# ------------------------------------------------------------------------------------------------ The reindeer
mirror = lambda p, s: (p[0], s*p[1], *p[2:])

body = blob('reindeer', [
    ((0.115, 0, 0.005), (0.115, 0.108, 0.092)), ((-0.115, 0, 0.012), (0.118, 0.106, 0.088)),     # the chest and the rump
    ((0.0, 0, 0.0), (0.16, 0.104, 0.078)),
    *(((x, y, 0.006), (0.056, 0.036, 0.062)) for x in (0.168, -0.168) for y in (0.103, -0.103)),    # the shoulders and the haunches
    ((0.190, 0, 0.055), (0.060, 0.056, 0.080), 0.5), ((0.235, 0, 0.115), (0.046, 0.044, 0.070), 0.5),   # the neck
    ((0.283, 0, 0.190), (0.050, 0.042, 0.042)), ((0.335, 0, 0.178), (0.050, 0.030, 0.030), 0.25),       # the head
    ((0.383, 0, 0.165), (0.030, 0.024, 0.022), 0.15)], 5200)
ears = []
for s in (1, -1):
    ears.append(swept('ear', [mirror(p, s) for p in ((0.262, 0.030, 0.212, 0.007), (0.250, 0.055, 0.226, 0.013),
                                                     (0.238, 0.082, 0.232, 0.011), (0.230, 0.102, 0.230, 0.003))], 5, 10))
coat = shag('coat', body, 1500, 0.020, 0.0022, (-0.9, 0, -0.35), lambda p, n: p.x < 0.27)
save('reindeer_fur', [body] + ears + [coat], (0.16, 0.16))

ruff = blob('ruff', [((0.205, 0, 0.020), (0.050, 0.060, 0.075), 0.4), ((0.232, 0, 0.075), (0.030, 0.040, 0.050), 0.4)], 900)
tail = blob('tail', [((-0.226, 0, 0.045), (0.024, 0.020, 0.030), -0.6)], 300)
save('reindeer_ruff', [ruff, shag('hair', ruff, 900, 0.040, 0.0030, (-0.1, 0, -1.4), lambda p, n: n.x > -0.4), tail,
                       shag('hair', tail, 260, 0.022, 0.0028, (-0.6, 0, 0.3))])

antlers = []
for s in (1, -1):
    for points in (((0.272, 0.020, 0.218, 0.0085), (0.250, 0.055, 0.262, 0.0080), (0.222, 0.098, 0.318, 0.0072),
                    (0.226, 0.128, 0.372, 0.0062), (0.262, 0.136, 0.418, 0.0050), (0.300, 0.124, 0.446, 0.0022)),   # the beam
                   ((0.262, 0.036, 0.238, 0.0062), (0.292, 0.050, 0.268, 0.0052), (0.326, 0.052, 0.300, 0.0020)),   # the tines
                   ((0.238, 0.074, 0.288, 0.0060), (0.262, 0.084, 0.324, 0.0050), (0.296, 0.082, 0.356, 0.0020)),
                   ((0.223, 0.108, 0.334, 0.0055), (0.196, 0.126, 0.356, 0.0044), (0.176, 0.136, 0.390, 0.0018)),
                   ((0.238, 0.133, 0.394, 0.0050), (0.226, 0.142, 0.430, 0.0040), (0.234, 0.144, 0.466, 0.0016))):
        antlers.append(swept('beam', [mirror(p, s) for p in points], 5, 9))
save('reindeer_antlers', antlers, (0.05, 0.05))

save('reindeer_harness', [ring('collar', (0.186, 0, 0.050), (0.071, 0.098), 0.0075, 0.62, segments=10, flat=2.0),
                          ring('girth', (0.045, 0, 0.0), (0.106, 0.092), 0.006, 0.0, segments=10, flat=2.0)]
     + [swept('trace', [(0.18, 0.074*s, 0.030, 0.0045), (0.05, 0.1075*s, 0.020, 0.0045), (-0.10, 0.103*s, 0.020, 0.0045),
                        (-0.200, 0.055*s, 0.012, 0.0045)], 6, 8) for s in (1, -1)])
bells = []
for k in range(7):
    a = math.pi*(1.5 + (k - 3)*0.145)
    p = Matrix.Rotation(0.62, 3, 'Y') @ Vector((0.012, 0.078*math.cos(a), 0.108*math.sin(a)))
    bells.append(sphere('bell', Vector((0.186, 0, 0.050)) + p, 0.0115, 14))
save('reindeer_bells', bells)

save('reindeer_dark', [sphere('eye', (0.312, s*0.0335, 0.200), 0.0085, 14) for s in (1, -1)])
save('reindeer_nose', [sphere('nose', (0.411, 0, 0.170), 0.0135, 16, (0.9, 1.15, 0.9))])
save('rudolph_nose', [sphere('nose', (0.412, 0, 0.171), 0.0210, 24)])


# The legs, from the hip and from the knee. They go down
thigh = blob('thigh', [((0, 0, -0.012), (0.040, 0.036, 0.050)), ((-0.003, 0, -0.060), (0.033, 0.030, 0.055)), ((0, 0, -0.115), (0.024, 0.024, 0.050))], 700)
save('leg_thigh', [thigh, shag('hair', thigh, 260, 0.018, 0.0022, (0, 0, -1.6))], (0.16, 0.16))
calf = swept('calf', [(0, 0, 0.002, 0.0235), (-0.004, 0, -0.030, 0.0215), (-0.003, 0, -0.075, 0.0165), (0, 0, -0.115, 0.0165), (0, 0, -0.135, 0.0190)], 4, 14)
save('leg_calf', [calf, shag('hair', calf, 120, 0.013, 0.0018, (0, 0, -1.8))], (0.16, 0.16))
hoof = lathe('hoof', rounded([(0, -0.122), (0.0195, -0.122), (0.0225, -0.140), (0.0250, -0.1715), (0, -0.1715)], 0.003), None, segments=20)
save('leg_hoof', [hoof])


# ------------------------------------------------------------------------------------------------ The hat
curve = []
for n in range(9):
    s = n/8
    curve.append((-0.115*s*s, 0.075*s*s, 0.036 + 0.215*s - 0.115*s**2.4, 0.071*(1 - s)**0.85 + 0.010))
hat = swept('hat', curve, 6, 32, open_start=True)
for v in hat.data.vertices:   # the folds of the cloth
    s = max(0.0, min(1.0, (v.co.z - 0.05)/0.10))
    v.co += 0.0075*s*noise.noise(Vector((v.co.x*22, v.co.y*22, v.co.z*48)))*v.normal
save('hat_cloth', [hat], (0.06, 0.06))
fluffy = []
brim = swept('brim', [(0.066*math.cos(a), 0.066*math.sin(a), 0.044, 0.019) for a in (2*math.pi*k/20 for k in range(21))], 2, 12)
ball = sphere('ball', (curve[-1][0] - 0.012, curve[-1][1] + 0.008, curve[-1][2] - 0.012), 0.027, 20)
save('hat_fluff', [brim, ball, shag('hair', brim, 2200, 0.010, 0.0014), shag('hair', ball, 700, 0.012, 0.0014)])


# ------------------------------------------------------------------------------------------------ The sled
FLOOR = -0.20
WIDTH = 0.285   # of a half


def panel(name, outline, thickness, y):
    """A board with an outline (x, z), across y."""
    bm = bmesh.new()
    face = bm.faces.new([bm.verts.new((x, y - thickness/2, z)) for x, z in outline])
    out = bmesh.ops.extrude_face_region(bm, geom=[face])
    bmesh.ops.translate(bm, vec=(0, thickness, 0), verts=[v for v in out['geom'] if isinstance(v, bmesh.types.BMVert)])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    o = new_object(name, bm, None)
    m = o.modifiers.new('round', 'BEVEL')
    m.width, m.segments, m.angle_limit = 0.004, 3, math.radians(50)
    bpy.context.view_layer.objects.active = o
    bpy.ops.object.modifier_apply(modifier='round')
    smooth(o, 40)
    return o


top = [(p.x, p.y) for p in spline([(-0.74, 0.50, 0, 0), (-0.69, 0.475, 0, 0), (-0.60, 0.36, 0, 0), (-0.42, 0.255, 0, 0),
                                   (-0.15, 0.215, 0, 0), (0.15, 0.225, 0, 0), (0.40, 0.29, 0, 0), (0.56, 0.40, 0, 0),
                                   (0.66, 0.47, 0, 0), (0.74, 0.455, 0, 0), (0.755, 0.385, 0, 0), (0.70, 0.355, 0, 0)], 8)]
bottom = [(p.x, p.y) for p in spline([(0.70, 0.355, 0, 0), (0.685, 0.25, 0, 0), (0.66, 0.10, 0, 0), (0.58, 0.01, 0, 0), (0.42, -0.02, 0, 0),
                                      (0.0, -0.025, 0, 0), (-0.45, -0.02, 0, 0), (-0.60, 0.02, 0, 0), (-0.68, 0.16, 0, 0),
                                      (-0.72, 0.34, 0, 0), (-0.74, 0.50, 0, 0)], 8)][1:-1]
paint, gold, wood, leather = [], [], [], []
for s in (1, -1):
    y = s*WIDTH
    paint.append(panel('side', top + bottom, 0.024, y))
    gold.append(swept('edge', [(x, y, z, 0.0125) for x, z in (top + bottom)[::4]] + [(*top[0][:1], y, top[0][1], 0.0125)], 3, 10))
    # The scrolls on the side
    for cx, cz, size, turn in ((-0.40, 0.10, 0.060, 1), (0.34, 0.12, 0.070, -1), (-0.03, 0.095, 0.045, 1), (0.10, 0.095, 0.045, -1)):
        scroll = [(cx + turn*size*(1 - k/15)*math.cos(0.55*k + 1.0), y + s*0.013, cz + size*(1 - k/15)*math.sin(0.55*k + 1.0),
                   0.0052*(1 - 0.4*k/14)) for k in range(14)]
        gold.append(swept('scroll', scroll, 3, 8))
    # A runner: it goes up at the front, and ends in a curl
    runner = [(-0.80, 0.24*s, FLOOR + 0.06, 0.016), (-0.74, 0.24*s, FLOOR + 0.015, 0.019), (-0.66, 0.24*s, FLOOR, 0.0205),
              (-0.2, 0.24*s, FLOOR, 0.0205), (0.25, 0.24*s, FLOOR, 0.0205), (0.68, 0.24*s, FLOOR, 0.0205)]
    for k in range(1, 19):
        a = -math.pi/2 + 0.42*k
        r = 0.19*(1 - 0.043*k)
        runner.append((0.70 + r*math.cos(a), 0.24*s, FLOOR + 0.19 + r*math.sin(a) - 0.05*(k/18), 0.0200 - 0.00055*k))
    gold.append(swept('runner', runner, 5, 14))
    for x in (-0.46, 0.0, 0.46):   # the posts
        for d in (-0.09, 0.09):
            gold.append(swept('post', [(x + d*1.25, 0.24*s, FLOOR + 0.005, 0.010), (x + 0.55*d, 0.24*s, FLOOR + 0.05, 0.009),
                                       (x + 0.25*d, 0.245*s, FLOOR + 0.12, 0.009), (x + 0.6*d, 0.25*s, -0.005, 0.010)], 5, 10))
for x in (-0.46, 0.0, 0.46):
    gold.append(tube('beam', (x, -0.24, FLOOR + 0.125), (x, 0.24, FLOOR + 0.125), 0.009, None, 16))
for x0, x1, z0, z1 in ((0.655, 0.735, 0.095, 0.44),):   # the front, which curves
    front = swept('front', [(0.60, 0, 0.0, 0.012), (0.655, 0, 0.095, 0.012), (0.683, 0, 0.24, 0.012), (0.70, 0, 0.35, 0.012)], 6, 8)
    front.data.transform(Matrix.Diagonal((1, 23, 1, 1)))
    paint.append(front)
for k in range(5):
    y = -0.224 + 0.112*k
    wood.append(box('plank', (-0.03, y, 0.009), (0.60, 0.054, 0.012), None, 0.003))
save('sled_paint', paint)
save('sled_gold', gold)

# The bench: a cushion, and a padded back with buttons
base = box('base', (0.05, 0, 0.115), (0.165, 0.265, 0.105), None, 0.006)
wood.append(base)
save('sled_wood', wood, (0.6, 0.3))


def pad(name, half, buttons, depth, rows=60):
    """A cushion in the plane xy, with its buttons."""
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=2)
    bmesh.ops.subdivide_edges(bm, edges=bm.edges[:], cuts=26, use_grid_fill=True)
    for v in bm.verts:
        x, y, z = v.co
        edge = (1 - abs(x)**5)*(1 - abs(y)**5)
        soft = max(0.0, edge)**0.4
        p = Vector((x*half[0], y*half[1], z*half[2]*(0.30 + 0.70*soft)))
        if z > 0.5:
            dent = sum(math.exp(-((p.x - bx)**2 + (p.y - by)**2)/(2*0.022**2)) for bx, by in buttons)
            p.z -= depth*min(1.0, dent)
        v.co = p
    o = new_object(name, bm, None)
    smooth(o, 180)
    return o


seat = pad('seat', (0.180, 0.268, 0.034), [], 0)
seat.data.transform(Matrix.Translation((0.05, 0, 0.246)))
buttons = [(0.13*i + (0.065 if j % 2 else 0) - 0.13, 0.135*(k - 1.5)) for j, i in enumerate(range(3)) for k in range(4)]
back = pad('back', (0.270, 0.268, 0.034), buttons, 0.020)
place = Matrix.Translation((-0.195, 0, 0.425)) @ Matrix.Rotation(-0.13, 4, 'Y') @ Matrix.Rotation(math.pi/2, 4, 'Y') @ Matrix.Rotation(math.pi, 4, 'Z')
back.data.transform(place)
leather += [seat, back]
save('sled_leather', leather, (0.45, 0.45))
frame = []
corner = lambda y, x: tuple(place @ Vector((x, y, -0.034)))
loop = [(0.27, -0.262), (0.0, -0.275), (-0.24, -0.270), (-0.300, -0.17), (-0.335, 0.0), (-0.300, 0.17), (-0.24, 0.270), (0.0, 0.275),
        (0.27, 0.262)]
trim = [swept('trim', [(*corner(y, x), 0.013) for x, y in loop], 6, 12)]
trim += [sphere('button', place @ Vector((x, y, 0.016)), 0.0075, 12) for x, y in buttons]
trim += [sphere('knob', corner(y, -0.262), 0.026, 20) for y in (-0.268, 0.268)]
save('sled_trim', trim)
shell = box('shell', (0, 0, 0), (0.290, 0.272, 0.010), None, 0.006)
shell.data.transform(place @ Matrix.Translation((-0.01, 0, -0.045)))
save('sled_back', [shell])

# A lantern at each side of the front
metal, flame = [], []
for s in (1, -1):
    at = Matrix.Translation((0.60, s*(WIDTH + 0.055), 0.40))
    for o in (lathe('cap', rounded([(0, 0.112), (0.012, 0.108), (0.016, 0.092), (0.040, 0.066), (0.040, 0.060), (0, 0.060)], 0.003), None, segments=6),
              lathe('foot', rounded([(0, -0.012), (0.030, -0.010), (0.040, 0.0), (0.040, 0.006), (0, 0.006)], 0.002), None, segments=6)):
        o.data.transform(at)
        metal.append(o)
    for k in range(6):
        a = 2*math.pi*k/6
        x, y = 0.036*math.cos(a), 0.036*math.sin(a)
        metal.append(tube('bar', at @ Vector((x, y, 0.0)), at @ Vector((x, y, 0.064)), 0.0025, None, 8))
    metal.append(swept('arm', [(0.60, s*WIDTH, 0.36, 0.006), (0.60, s*(WIDTH + 0.040), 0.352, 0.006), (0.60, s*(WIDTH + 0.055), 0.388, 0.006)], 5, 8))
    light = sphere('flame', (0, 0, 0.030), 0.012, 14, (1, 1, 1.9))
    light.data.transform(at)
    flame.append(light)
save('lantern_metal', metal)
save('lantern_flame', flame)


# ------------------------------------------------------------------------------------------------ The presents
def bow(center, size):
    parts = []
    for k in range(6):
        a = 2*math.pi*k/6 + 0.3
        d = Vector((math.cos(a), math.sin(a), 0))
        q = [(0, 0), (0.45, 0.42), (0.95, 0.62), (1.10, 0.38), (0.75, 0.10), (0, 0.02)]
        parts.append(swept('loop', [(*(Vector(center) + size*(r*d + Vector((0, 0, z)))), 0.0095) for r, z in q], 5, 8, 0.24 if k % 3 else 0.3))
    return parts + [sphere('knot', Vector(center) + Vector((0, 0, 0.2*size)), 0.26*size, 12)]


# center and half sizes, the turn, and the names of the paper and of the ribbon
PRESENTS = [((-0.385, 0.135, 0.112), (0.105, 0.105, 0.100), 0.10, 'green', 'gold'), ((-0.375, -0.130, 0.127), (0.110, 0.115, 0.115), -0.08, 'blue', 'silver'),
            ((-0.575, 0.115, 0.082), (0.080, 0.125, 0.070), 0.0, 'white', 'red'), ((-0.570, -0.135, 0.097), (0.075, 0.105, 0.085), 0.05, 'red', 'gold'),
            ((-0.440, 0.040, 0.322), (0.095, 0.125, 0.075), 0.30, 'red', 'silver'), ((-0.565, -0.110, 0.245), (0.060, 0.085, 0.060), -0.25, 'green', 'red'),
            ((-0.430, 0.030, 0.452), (0.060, 0.060, 0.052), -0.35, 'white', 'gold')]
paper, ribbon = {}, {}
for p, h, turn, color, tie in PRESENTS:
    at = Matrix.Translation(p) @ Matrix.Rotation(turn, 4, 'Z')
    b = box('paper', (0, 0, 0), h, None, 0.004)
    b.data.transform(at)
    smooth(b)
    paper.setdefault(color, []).append(b)
    w = 0.16*min(h[0], h[1])
    for half in ((w, h[1] + 0.0018, h[2] + 0.0018), (h[0] + 0.0018, w, h[2] + 0.0018)):
        b = box('ribbon', (0, 0, 0), half, None, 0.002, 2)
        b.data.transform(at)
        smooth(b)
        ribbon.setdefault(tie, []).append(b)
    ribbon[tie] += bow((p[0], p[1], p[2] + h[2]), 0.42*min(h[0], h[1]) + 0.012)
for color, objects in paper.items():
    save('paper_' + color, objects, (0.10, 0.10))
for color, objects in ribbon.items():
    save('ribbon_' + color, objects)
