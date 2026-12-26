"""
Makes the meshes of the assets of the library (assets/files/*.obj) in Blender. The center of the base of each one is its
origin.

    blender -b -P assets.py -- ../../assets/files; python3 compact.py ../../assets/files/*.obj
"""
import math
import os
import sys
import bpy
import bmesh
from mathutils import Matrix, Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from shapes import box, export, join, lathe, new_object, rounded, smooth, tube, uv_box, uv_round, uv_unique  # noqa: E402

bpy.ops.wm.read_factory_settings(use_empty=True)


def finish(name, parts, size=None, along='x', angle=35, offset=(0, 0)):
    o = join(name, parts)
    smooth(o, angle)
    if size:
        uv_box(o, size, along, offset)
    export(o)
    return o


def bar(center, half, bevel=0.004):
    return box('b', center, half, None, bevel)


# ------------------------------------------------------------------------------------------------ Tables: oak and steel
def table(name, length, width, height, shelf):
    x, y, top = length/2, width/2, height - 0.044
    finish(name + '_top', [bar((0, 0, height - 0.022), (x, y, 0.022))], (2.0, 0.8), offset=(0.5, 0.5))
    lx, ly = x - 0.07, y - 0.07
    parts = []
    for sx in (-1, 1):
        parts += [bar((sx*lx, sy*ly, top/2), (0.025, 0.025, top/2)) for sy in (-1, 1)]
        parts.append(bar((sx*lx, 0, top - 0.02), (0.02, ly - 0.025, 0.02)))
        if shelf:
            parts.append(bar((sx*lx, 0, 0.18), (0.02, ly - 0.025, 0.02)))
    parts += [bar((0, sy*ly, top - 0.02), (lx - 0.025, 0.02, 0.02)) for sy in (-1, 1)]
    if shelf:
        parts.append(bar((0, 0, 0.21), (lx + 0.02, ly - 0.03, 0.010), 0.003))
    finish(name + '_frame', parts, (0.4, 0.4), 'z')


table('table', 1.4, 0.7, 0.74, False)
table('workbench', 2.0, 0.8, 0.90, True)

# ------------------------------------------------------------------------------------------------ Chair: it looks to x
seat = bar((0, 0, 0.445), (0.21, 0.21, 0.012), 0.009)
back = box('b', (0, 0, 0), (0.009, 0.20, 0.11), None, 0.007)
bm = bmesh.new()
bm.from_mesh(back.data)
bmesh.ops.subdivide_edges(bm, edges=[e for e in bm.edges if abs(e.verts[0].co.y - e.verts[1].co.y) > 0.2], cuts=16)
for v in bm.verts:   # curved around the back
    v.co.x += 0.035*(v.co.y/0.20)**2
bm.to_mesh(back.data)
bm.free()
back.data.transform(Matrix.Translation((-0.232, 0, 0.74)) @ Matrix.Rotation(math.radians(-9), 4, 'Y'))
finish('chair_wood', [seat, back], (2.0, 0.8), 'y', offset=(0.3, 0.3))
parts = []
for s in (-1, 1):
    parts += [tube('t', (0.175, 0.17*s, 0.434), (0.205, 0.19*s, 0), 0.011, None, 20),
              tube('t', (-0.185, 0.17*s, 0.434), (-0.225, 0.19*s, 0), 0.011, None, 20),
              tube('t', (-0.185, 0.17*s, 0.42), (-0.222, 0.165*s, 0.82), 0.011, None, 20),
              tube('t', (0.175, 0.17*s, 0.424), (-0.185, 0.17*s, 0.424), 0.009, None, 16)]
parts += [tube('t', (x, -0.17, 0.424), (x, 0.17, 0.424), 0.009, None, 16) for x in (0.175, -0.185)]
finish('chair_frame', parts)

# ------------------------------------------------------------------------------------------------ Stool: leather and steel
seat = lathe('stool_seat', rounded([(0, 0.585), (0.165, 0.585), (0.19, 0.60), (0.19, 0.655), (0.155, 0.675), (0.0, 0.668)], 0.02, 3),
             None, segments=48)
smooth(seat, 80)
uv_box(seat, (0.15, 0.15))
for p in seat.data.polygons:
    if abs(p.normal.z) < 0.7:
        points = [seat.data.vertices[seat.data.loops[i].vertex_index].co for i in p.loop_indices]
        a = [math.atan2(v.y, v.x) for v in points]
        a = [x + 2*math.pi*round((a[0] - x)/(2*math.pi)) for x in a]
        for i, x, v in zip(p.loop_indices, a, points):
            seat.data.uv_layers[0].data[i].uv = (8*x/(2*math.pi), v.z/0.15)
export(seat)
stool = [lathe('c', rounded([(0, 0), (0.20, 0), (0.20, 0.010), (0.05, 0.028), (0.03, 0.06), (0.03, 0.33), (0.020, 0.335),
                             (0.020, 0.56), (0.12, 0.575), (0.12, 0.586), (0, 0.586)], 0.008, 3), None, segments=48)]
n1, n2, R, r = 48, 10, 0.155, 0.009
ring = bmesh.new()
grid = [[ring.verts.new(((R + r*math.cos(2*math.pi*j/n2))*math.cos(2*math.pi*i/n1),
                         (R + r*math.cos(2*math.pi*j/n2))*math.sin(2*math.pi*i/n1),
                         0.23 + r*math.sin(2*math.pi*j/n2))) for j in range(n2)] for i in range(n1)]
for i in range(n1):
    for j in range(n2):
        ring.faces.new((grid[i][j], grid[(i + 1) % n1][j], grid[(i + 1) % n1][(j + 1) % n2], grid[i][(j + 1) % n2]))
stool.append(new_object('r', ring, None))
stool += [tube('t', (0, 0, 0.23), (R*math.cos(a), R*math.sin(a), 0.23), 0.007, None, 10)
          for a in (0.3, 0.3 + 2*math.pi/3, 0.3 + 4*math.pi/3)]
stool = join('stool_frame', stool)
smooth(stool)
uv_round(stool, (0.4, 0.4))
export(stool)

# ------------------------------------------------------------------------------------------------ Shelf: its back is at -y
SHELF_Z = (0.12, 0.60, 1.08, 1.56)   # the top of the boards
finish('shelf_boards', [bar((0, 0, z - 0.0125), (0.47, 0.16, 0.0125), 0.003) for z in SHELF_Z], (2.0, 0.8), offset=(0.4, 0.3))
parts = [bar((0.485*sx, 0.145*sy, 0.80), (0.015, 0.015, 0.80), 0.003) for sx in (-1, 1) for sy in (-1, 1)]
for z in SHELF_Z:
    parts += [bar((0.485*sx, 0, z - 0.035), (0.010, 0.131, 0.010), 0.002) for sx in (-1, 1)]
    parts += [bar((0, 0.145*sy, z - 0.035), (0.471, 0.010, 0.010), 0.002) for sy in (-1, 1)]
finish('shelf_frame', parts)

# ------------------------------------------------------------------------------------------------ Pedestal: brick and stone
pedestal = box('pedestal_bricks', (0, 0, 0.43), (0.25, 0.25, 0.43), None, 0.004)
smooth(pedestal)
uv_box(pedestal, (1.0, 1.0))
for p in pedestal.data.polygons:   # the courses are horizontal on the four sides, and continue around the corners
    if abs(p.normal.z) < 0.6:
        for i in p.loop_indices:
            v = pedestal.data.vertices[pedestal.data.loops[i].vertex_index].co
            u = v.x + 0.25 if abs(p.normal.y) > abs(p.normal.x) else 0.25 - v.y
            if p.normal.y < -0.5 or p.normal.x > 0.5:
                u = v.x + 0.25 if p.normal.y < -0.5 else 0.5 + v.y + 0.25
            pedestal.data.uv_layers[0].data[i].uv = (u, v.z)
export(pedestal)
finish('pedestal_slab', [bar((0, 0, 0.885), (0.285, 0.285, 0.025))])

# ------------------------------------------------------------------------------------------------ Glassware
flask = [(0, 0.0), (0.050, 0.0), (0.056, 0.008), (0.021, 0.095), (0.0185, 0.105), (0.0185, 0.145), (0.023, 0.150)]
inner = [(0.021, 0.150), (0.0165, 0.143), (0.0165, 0.104), (0.0185, 0.094), (0.0525, 0.010), (0.048, 0.003), (0, 0.003)]
beaker = [(0, 0), (0.038, 0), (0.040, 0.004), (0.040, 0.105), (0.043, 0.110), (0.0405, 0.110), (0.0375, 0.104), (0.0375, 0.006),
          (0.035, 0.003), (0, 0.003)]
finish('flask', [lathe('g', rounded(flask, 0.006, 3) + rounded(inner, 0.005, 3), None, segments=48)])
finish('beaker', [lathe('g', beaker, None, segments=48)])
finish('flask_liquid', [lathe('q', [(0, 0.0035), (0.0475, 0.0035), (0.0515, 0.010), (0.034, 0.055), (0, 0.055)], None, segments=48)])
finish('beaker_liquid', [lathe('q', [(0, 0.0035), (0.0345, 0.0035), (0.037, 0.007), (0.037, 0.060), (0, 0.060)], None, segments=48)])

# ------------------------------------------------------------------------------------------------ Suzanne: it looks to -y
bpy.ops.mesh.primitive_monkey_add(size=1, calc_uvs=False)
suzanne = bpy.context.active_object
suzanne.name = 'suzanne'
sub = suzanne.modifiers.new('s', 'SUBSURF')
sub.levels = sub.render_levels = 2
bpy.ops.object.modifier_apply(modifier='s')
suzanne.data.transform(Matrix.Rotation(math.radians(-36), 4, 'X') @ Matrix.Diagonal((0.36, 0.36, 0.36, 1)))
suzanne.data.transform(Matrix.Translation((0, 0, -min(v.co.z for v in suzanne.data.vertices))))
bpy.ops.object.shade_smooth()
uv_unique(suzanne, 0.006)   # as in laboratory.py, which makes its maps
export(suzanne)
