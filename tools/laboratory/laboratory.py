"""
Makes the laboratory in Blender: its meshes, and what Cycles computes for them (the light on the walls, the glow of the amber,
the maps of the small monkeys, and what the metals reflect).

    python3 textures.py OUT; blender -b -P laboratory.py -- OUT [quick]; python3 light.py OUT
"""
import math
import os
import sys
import bpy
import bmesh
import numpy as np
from mathutils import Matrix, Vector

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from shapes import (OUT, box, export, join, lathe, new_object, rounded, smooth, tube, uv_box, uv_round,  # noqa: E402
                    uv_unique)

args = sys.argv[sys.argv.index('--') + 1:]
QUICK = 'quick' in args
SAMPLES = 64 if QUICK else 1024

X, Y, Z = 3.5, 3.0, 3.2                      # the room: from -X to X, from -Y to Y, from 0 to Z
WINDOW = (-1.9, 1.7, 0.95, 2.75)             # y and z, in the wall of -X
WALL = 0.28
SUN = Vector((0.86, 0.20, -0.46)).normalized()   # where it goes
SUN_STRENGTH = 7.0                           # in the units of the images: what is white is 1
HERO = Vector((-1.12, 0.74, 0.902))           # on the bench
PEDESTAL = Vector((-2.75, 2.15, 0.0))
BENCH = Vector((-0.75, 0.75, 0.0))

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.engine = 'CYCLES'
prefs = bpy.context.preferences.addons['cycles'].preferences
for kind in ('OPTIX', 'CUDA', 'NONE'):
    try:
        prefs.compute_device_type = kind
        prefs.get_devices()
        break
    except TypeError:
        continue
for d in prefs.devices:
    d.use = d.type != 'CPU'
scene.cycles.device = 'GPU' if any(d.use for d in prefs.devices) else 'CPU'
print('Cycles:', scene.cycles.device, [d.name for d in prefs.devices if d.use])
scene.cycles.samples = SAMPLES
scene.cycles.max_bounces = 12
scene.cycles.diffuse_bounces = 8
scene.cycles.caustics_reflective = scene.cycles.caustics_refractive = False
scene.cycles.sample_clamp_indirect = 4
scene.view_settings.view_transform = 'Standard'


# ------------------------------------------------------------------------------------------------ Materials
def material(name, color=(0.8, 0.8, 0.8), roughness=0.5, metallic=0.0, emission=0.0, texture=None, specular=0.5):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    b = m.node_tree.nodes['Principled BSDF']
    b.inputs['Base Color'].default_value = (*color, 1)
    b.inputs['Roughness'].default_value = roughness
    b.inputs['Metallic'].default_value = metallic
    b.inputs['Specular IOR Level'].default_value = specular
    if emission:
        b.inputs['Emission Color'].default_value = (*color, 1)
        b.inputs['Emission Strength'].default_value = emission
    if texture:
        t = m.node_tree.nodes.new('ShaderNodeTexImage')
        t.image = bpy.data.images.load(os.path.join(OUT, texture + '.png'), check_existing=True)
        m.node_tree.links.new(t.outputs['Color'], b.inputs['Base Color'])
    return m


WHITE = material('white', (0.86, 0.855, 0.84), 0.75)
CEILING = material('ceiling', (0.88, 0.88, 0.875), 0.9)
FRAME = material('frame', (0.62, 0.63, 0.64), 0.5)
CONCRETE = material('concrete', roughness=0.35, texture='concrete_color')
OAK = material('oak', roughness=0.45, texture='oak_color')
DOOR = material('door', roughness=0.4, texture='door_color')
BRICK = material('brick', roughness=0.9, texture='brick_color')
STEEL = material('steel', (0.62, 0.62, 0.63), 0.35, 1.0)
BLACK = material('black', (0.025, 0.025, 0.028), 0.45)
DUCT = material('duct', roughness=0.4, metallic=1.0, texture='galvanized_color')
LEATHER = material('leather', roughness=0.5, texture='leather_color')
STONE = material('stone', (0.80, 0.79, 0.77), 0.3)
LAMP = material('lamp', (1.0, 0.97, 0.92), emission=9.0)
SKY = material('sky', (0.80, 0.90, 1.0), emission=3.2)


# ------------------------------------------------------------------------------------------------ The room
y0, y1, z0, z1 = WINDOW
xw = -X - WALL/2
shell = [box('w', (xw, (y0 - Y)/2, Z/2), (WALL/2, (y0 + Y)/2, Z/2), WHITE),
         box('w', (xw, (y1 + Y)/2, Z/2), (WALL/2, (Y - y1)/2, Z/2), WHITE),
         box('w', (xw, (y0 + y1)/2, z0/2), (WALL/2, (y1 - y0)/2, z0/2), WHITE),
         box('w', (xw, (y0 + y1)/2, (z1 + Z)/2), (WALL/2, (y1 - y0)/2, (Z - z1)/2), WHITE),
         box('w', (0, Y + 0.05, Z/2), (X, 0.05, Z/2), WHITE),
         box('w', (0, -Y - 0.05, Z/2), (X, 0.05, Z/2), WHITE),
         box('w', (X + 0.05, 0, Z/2), (0.05, Y, Z/2), WHITE),
         box('w', (0, 0, Z + 0.05), (X, Y, 0.05), CEILING)]
DOOR_X = (1.55, 2.45)
for x, half in (((-X + DOOR_X[0] - 0.07)/2, (DOOR_X[0] - 0.07 + X)/2), ((X + DOOR_X[1] + 0.07)/2, (X - DOOR_X[1] - 0.07)/2)):
    shell.append(box('b', (x, Y - 0.008, 0.05), (half, 0.008, 0.05), WHITE, 0.003))
shell += [box('b', (-X + 0.008, 0, 0.05), (0.008, Y, 0.05), WHITE, 0.003), box('b', (0, -Y + 0.008, 0.05), (X, 0.008, 0.05), WHITE),
          box('b', (X - 0.008, 0, 0.05), (0.008, Y, 0.05), WHITE),
          box('s', (-X + 0.02, (y0 + y1)/2, z0 - 0.015), (0.07, (y1 - y0)/2 + 0.06, 0.015), WHITE, 0.004)]
# The frame of the window
xf, t = -X - 0.16, 0.028
for y in np.linspace(y0 + t, y1 - t, 4):
    shell.append(box('f', (xf, y, (z0 + z1)/2), (0.035, t, (z1 - z0)/2), FRAME, 0.004))
for z in (z0 + t, z0 + 0.72*(z1 - z0), z1 - t):
    shell.append(box('f', (xf, (y0 + y1)/2, z), (0.035, (y1 - y0)/2, t), FRAME, 0.004))
# The frame of the door
for x in (DOOR_X[0] - 0.035, DOOR_X[1] + 0.035):
    shell.append(box('d', (x, Y - 0.012, 1.05), (0.035, 0.012, 1.05), WHITE, 0.003))
shell.append(box('d', (sum(DOOR_X)/2, Y - 0.012, 2.135), ((DOOR_X[1] - DOOR_X[0])/2 + 0.07, 0.012, 0.035), WHITE, 0.003))
room = join('room', shell)
# What is never seen has no pixels
bm = bmesh.new()
bm.from_mesh(room.data)
bm.faces.ensure_lookup_table()
hidden = []
for f in bm.faces:
    c, n = f.calc_center_median(), f.normal
    if (c.x > X + 0.04 or abs(c.y) > Y + 0.04 or c.z > Z + 0.04 or c.z < 1e-4 or c.x < -X - WALL + 0.001
            or (abs(c.y) > Y - 1e-3 and abs(n.x) > 0.5) or (c.x < -X - 1e-3 and abs(n.y) > 0.5 and not y0 - 1e-3 < c.y < y1 + 1e-3)
            or (abs(c.x) > X + 1e-3 and c.x > 0)):
        hidden.append(f)
outside = bm.copy()
outside.faces.ensure_lookup_table()
kept = {f.index for f in hidden}
bmesh.ops.delete(outside, geom=[f for f in outside.faces if f.index not in kept], context='FACES')
bmesh.ops.delete(bm, geom=hidden, context='FACES')
bm.to_mesh(room.data)
bm.free()
outside = new_object('outside', outside, WHITE)
uv_box(outside, (1, 1))
smooth(room)
uv_unique(room, 0.003)

floor = box('floor', (0, 0, -0.05), (X, Y, 0.05), CONCRETE)
uv_box(floor, (3, 3))

# ------------------------------------------------------------------------------------------------ The furniture
doors = [box('door', (sum(DOOR_X)/2, Y - 0.006, 1.05), ((DOOR_X[1] - DOOR_X[0])/2, 0.006, 1.045), DOOR, 0.002)]
for x in (DOOR_X[0] + 0.25, DOOR_X[1] - 0.25):
    for zc, zh in ((0.55, 0.36), (1.52, 0.44)):
        doors.append(box('p', (x, Y - 0.016, zc), (0.155, 0.007, zh), DOOR, 0.006))
door = join('door', doors)
smooth(door)
uv_box(door, (1.0, 0.5), 'z')

top = box('bench_top', BENCH + Vector((0, 0, 0.88)), (1.0, 0.40, 0.022), OAK, 0.004)
smooth(top)
uv_box(top, (2.0, 0.8), 'x', (0.5 - BENCH.x/2.0, 0.5 - BENCH.y/0.8))

legs = []
for sx in (-1, 1):
    for sy in (-1, 1):
        legs.append(box('l', BENCH + Vector((0.93*sx, 0.33*sy, 0.429)), (0.025, 0.025, 0.429), STEEL, 0.004))
    legs.append(box('l', BENCH + Vector((0.93*sx, 0, 0.18)), (0.02, 0.305, 0.02), STEEL, 0.004))
    legs.append(box('l', BENCH + Vector((0.93*sx, 0, 0.838)), (0.02, 0.305, 0.02), STEEL, 0.004))
legs += [box('l', BENCH + Vector((0, 0.33*sy, 0.838)), (0.905, 0.02, 0.02), STEEL, 0.004) for sy in (-1, 1)]
legs.append(box('l', BENCH + Vector((0, 0, 0.21)), (0.95, 0.30, 0.010), STEEL, 0.003))
legs = join('bench_frame', legs)
smooth(legs)
uv_box(legs, (0.4, 0.4), 'z')

SHELVES = (1.30, 1.78)
SHELF_X = (-2.65, 0.55)
planks = [box('s', (sum(SHELF_X)/2, Y - 0.14, z), ((SHELF_X[1] - SHELF_X[0])/2, 0.14, 0.017), OAK, 0.003) for z in SHELVES]
shelf = join('shelf', planks)
smooth(shelf)
uv_box(shelf, (2.0, 0.8), 'x', (0.1, 0.03))
brackets = []
for z in SHELVES:
    for x in (SHELF_X[0] + 0.3, sum(SHELF_X)/2, SHELF_X[1] - 0.3):
        brackets += [box('k', (x, Y - 0.12, z - 0.022), (0.012, 0.12, 0.005), BLACK, 0.001),
                     box('k', (x, Y - 0.006, z - 0.08), (0.012, 0.006, 0.062), BLACK, 0.001)]
brackets = join('brackets', brackets)
smooth(brackets)
uv_box(brackets, (1, 1))

pedestal = box('pedestal', PEDESTAL + Vector((0, 0, 0.43)), (0.25, 0.25, 0.43), BRICK, 0.004)
smooth(pedestal)
uv_box(pedestal, (1.0, 1.0), 'x', (0.0, 0.0))
for p in pedestal.data.polygons:   # the courses are horizontal on the four sides, and continue around the corners
    if abs(p.normal.z) < 0.6:
        for i in p.loop_indices:
            v = pedestal.data.vertices[pedestal.data.loops[i].vertex_index].co - PEDESTAL
            u = v.x + 0.25 if abs(p.normal.y) > abs(p.normal.x) else 0.25 - v.y
            if p.normal.y < -0.5 or p.normal.x > 0.5:
                u = v.x + 0.25 if p.normal.y < -0.5 else 0.5 + v.y + 0.25
            pedestal.data.uv_layers[0].data[i].uv = (u, v.z)
slab = box('slab', PEDESTAL + Vector((0, 0, 0.885)), (0.285, 0.285, 0.025), STONE, 0.004)
smooth(slab)
uv_box(slab, (0.6, 0.6))

# A stool: a leather seat on a steel column
STOOL = (-1.45, -0.05)
seat = lathe('stool_seat', rounded([(0, 0.585), (0.165, 0.585), (0.19, 0.60), (0.19, 0.655), (0.155, 0.675), (0.0, 0.668)], 0.02),
             LEATHER, (*STOOL, 0))
smooth(seat, 80)
uv_box(seat, (0.15, 0.15))
for p in seat.data.polygons:
    if abs(p.normal.z) < 0.7:
        a = [math.atan2(seat.data.vertices[seat.data.loops[i].vertex_index].co.y - STOOL[1],
                        seat.data.vertices[seat.data.loops[i].vertex_index].co.x - STOOL[0]) for i in p.loop_indices]
        a = [x + 2*math.pi*round((a[0] - x)/(2*math.pi)) for x in a]
        for i, x in zip(p.loop_indices, a):
            seat.data.uv_layers[0].data[i].uv = (8*x/(2*math.pi), seat.data.vertices[seat.data.loops[i].vertex_index].co.z/0.15)
stool = [lathe('c', rounded([(0, 0), (0.20, 0), (0.20, 0.010), (0.05, 0.028), (0.03, 0.06), (0.03, 0.33), (0.020, 0.335),
                             (0.020, 0.56), (0.12, 0.575), (0.12, 0.586), (0, 0.586)], 0.008), STEEL, (*STOOL, 0))]
ring = bmesh.new()
n1, n2, R, r = 64, 16, 0.155, 0.009
grid = [[ring.verts.new((STOOL[0] + (R + r*math.cos(2*math.pi*j/n2))*math.cos(2*math.pi*i/n1),
                         STOOL[1] + (R + r*math.cos(2*math.pi*j/n2))*math.sin(2*math.pi*i/n1),
                         0.23 + r*math.sin(2*math.pi*j/n2))) for j in range(n2)] for i in range(n1)]
for i in range(n1):
    for j in range(n2):
        ring.faces.new((grid[i][j], grid[(i + 1) % n1][j], grid[(i + 1) % n1][(j + 1) % n2], grid[i][(j + 1) % n2]))
stool.append(new_object('r', ring, STEEL))
stool += [tube('t', (*STOOL, 0.23), (STOOL[0] + R*math.cos(a), STOOL[1] + R*math.sin(a), 0.23), 0.007, STEEL, 16)
          for a in (0.3, 0.3 + 2*math.pi/3, 0.3 + 4*math.pi/3)]
stool = join('stool', stool)
smooth(stool)
uv_round(stool, (0.4, 0.4), STOOL)

# The duct, along x, and its rings
DUCT_Y, DUCT_Z, DUCT_R = 1.75, 2.78, 0.19
parts = [tube('d', (-X, DUCT_Y, DUCT_Z), (X, DUCT_Y, DUCT_Z), DUCT_R, DUCT, 64)]
for x in np.arange(-X + 0.55, X, 1.2):
    parts += [tube('d', (x - 0.03, DUCT_Y, DUCT_Z), (x + 0.03, DUCT_Y, DUCT_Z), DUCT_R + 0.006, DUCT, 64),
              tube('d', (x - 0.004, DUCT_Y, DUCT_Z), (x + 0.004, DUCT_Y, DUCT_Z), DUCT_R + 0.018, DUCT, 64)]
for x in np.arange(-X + 0.2, X, 0.15):   # the spiral of the sheet, as rings
    ring = lathe('d', [(DUCT_R - 0.001, -0.004), (DUCT_R + 0.003, -0.0015), (DUCT_R + 0.003, 0.0015), (DUCT_R - 0.001, 0.004)], DUCT, segments=64)
    ring.data.transform(Matrix.Translation((x, DUCT_Y, DUCT_Z)) @ Vector((1, 0, 0)).to_track_quat('Z', 'Y').to_matrix().to_4x4())
    parts.append(ring)
duct = join('duct', parts)
smooth(duct)
uv_round(duct, (0.8, 0.8), (DUCT_Y, DUCT_Z), 'x')
hangers = [box('h', (x, DUCT_Y + s*(DUCT_R + 0.02), (Z + DUCT_Z)/2), (0.012, 0.002, (Z - DUCT_Z)/2), BLACK)
           for x in np.arange(-X + 0.55, X, 1.2) for s in (-1, 1)]
# Two long lamps
LAMPS = ((-0.75, 0.55), (0.75, -1.15))
housings, lights = [], []
for x, y in LAMPS:
    housings += [box('h', (x, y, 2.565), (0.85, 0.045, 0.030), BLACK, 0.004)]
    housings += [tube('h', (x + s*0.7, y, 2.59), (x + s*0.7, y, Z), 0.002, BLACK, 8) for s in (-1, 1)]
    lights.append(box('lamp', (x, y, 2.532), (0.84, 0.036, 0.004), LAMP))
housings = join('housings', housings + hangers)
smooth(housings)
uv_box(housings, (1, 1))
lamps = join('lamps', lights)
uv_box(lamps, (1, 1))

# Glassware on the bench: only their shape here, since the glass is drawn by Filament
glass = []
gx, gy, gz = 0.02, 0.98, 0.902
flask = [(0, 0.0), (0.050, 0.0), (0.056, 0.008), (0.021, 0.095), (0.0185, 0.105), (0.0185, 0.145), (0.023, 0.150)]
inner = [(0.021, 0.150), (0.0165, 0.143), (0.0165, 0.104), (0.0185, 0.094), (0.0525, 0.010), (0.048, 0.003), (0, 0.003)]
glass.append(lathe('g', rounded(flask, 0.006) + rounded(inner, 0.005), WHITE, (gx, gy, gz)))
beaker = [(0, 0), (0.038, 0), (0.040, 0.004), (0.040, 0.105), (0.043, 0.110), (0.0405, 0.110), (0.0375, 0.104), (0.0375, 0.006),
          (0.035, 0.003), (0, 0.003)]
glass.append(lathe('g', beaker, WHITE, (gx - 0.14, gy + 0.05, gz)))
glass = join('glassware', glass)
smooth(glass)
liquid = join('liquid', [lathe('q', [(0, 0.0035), (0.0475, 0.0035), (0.0515, 0.010), (0.034, 0.055), (0, 0.055)], WHITE, (gx, gy, gz)),
                         lathe('q', [(0, 0.0035), (0.0345, 0.0035), (0.037, 0.007), (0.037, 0.060), (0, 0.060)], WHITE,
                               (gx - 0.14, gy + 0.05, gz))])
smooth(liquid)
for o in (glass, liquid):
    uv_box(o, (1, 1))

# ------------------------------------------------------------------------------------------------ Suzanne
bpy.ops.mesh.primitive_monkey_add(size=1, calc_uvs=False)
suzanne = bpy.context.active_object
suzanne.name = 'suzanne'
sub = suzanne.modifiers.new('s', 'SUBSURF')
sub.levels = sub.render_levels = 2
bpy.ops.object.modifier_apply(modifier='s')
suzanne.data.transform(Matrix.Rotation(math.radians(-36), 4, 'X') @ Matrix.Diagonal((0.36, 0.36, 0.36, 1)))
co = np.array([v.co for v in suzanne.data.vertices])
low = co[co[:, 2] < co[:, 2].min() + 0.004]
print('Suzanne', co.min(0), co.max(0), 'touches in y', low[:, 1].min(), low[:, 1].max())
suzanne.data.transform(Matrix.Translation((0, 0, -co[:, 2].min())))
bpy.ops.object.shade_smooth()
uv_unique(suzanne, 0.006)
export(suzanne)

EYE = Vector((0.95, -1.05, 1.42))   # where the camera is


def facing(position, turn=0.0):
    """The pose of a monkey (it looks to -y) that looks at the camera."""
    d = EYE - Vector(position)
    return Matrix.Translation(position) @ Matrix.Rotation(math.atan2(d.x, -d.y) + turn, 4, 'Z')


AMBER = bpy.data.materials.new('amber')
AMBER.use_nodes = True
b = AMBER.node_tree.nodes['Principled BSDF']
b.inputs['Base Color'].default_value = (0.95, 0.27, 0.012, 1)
b.inputs['Roughness'].default_value = 0.1
b.inputs['Subsurface Weight'].default_value = 1.0
b.inputs['Subsurface Radius'].default_value = (1.0, 0.30, 0.03)
b.inputs['Subsurface Scale'].default_value = 0.075
b.inputs['Specular IOR Level'].default_value = 0.0
hero = suzanne.copy()
hero.data = suzanne.data.copy()
hero.name = 'hero'
hero.data.materials.clear()
hero.data.materials.append(AMBER)
scene.collection.objects.link(hero)
hero.matrix_world = facing(HERO, 0.30)
print('POSE hero', *[round(x, 4) for x in hero.matrix_world.translation], round(hero.matrix_world.to_euler().z, 4))

# ------------------------------------------------------------------------------------------------ The light
sun = bpy.data.lights.new('sun', 'SUN')
sun.energy = SUN_STRENGTH
sun.color = (1.0, 0.93, 0.82)
sun.angle = math.radians(0.6)
sun_object = bpy.data.objects.new('sun', sun)
sun_object.rotation_euler = SUN.to_track_quat('-Z', 'Y').to_euler()
scene.collection.objects.link(sun_object)
bm = bmesh.new()   # only a face, that the sun does not see: it makes no shadow in Filament
bm.faces.new([bm.verts.new(v) for v in ((-X - 2.2, -6, -1.6), (-X - 2.2, 6, -1.6), (-X - 2.2, 6, 4.8), (-X - 2.2, -6, 4.8))])
sky = new_object('sky', bm, SKY)
uv_box(sky, (1, 1))
sky.visible_shadow = False
world = bpy.data.worlds.new('world')
scene.world = world
world.use_nodes = True
world.node_tree.nodes['Background'].inputs[0].default_value = (0.75, 0.87, 1.0, 1)
world.node_tree.nodes['Background'].inputs[1].default_value = 2.4

for o in (door, top, legs, shelf, brackets, pedestal, slab, seat, stool, duct, housings, lamps, glass, liquid, room, outside, sky):
    export(o)
if 'meshes' in args:
    sys.exit()
glass.hide_render = liquid.hide_render = suzanne.hide_render = outside.hide_render = True


# ------------------------------------------------------------------------------------------------ What Cycles computes
def bake(o, name, size, kind, samples=SAMPLES, **options):
    image = bpy.data.images.new(name, size, size, float_buffer=True, alpha=False, is_data=True)
    nodes = []
    for m in o.data.materials:
        node = m.node_tree.nodes.new('ShaderNodeTexImage')
        node.image = image
        m.node_tree.nodes.active = node
        nodes.append((m, node))
    bpy.ops.object.select_all(action='DESELECT')
    o.select_set(True)
    bpy.context.view_layer.objects.active = o
    scene.cycles.samples = samples
    bpy.ops.object.bake(type=kind, margin=max(4, size//128), margin_type='EXTEND', use_clear=True, **options)
    for m, node in nodes:
        m.node_tree.nodes.remove(node)
    pixels = np.empty(size*size*4, np.float32)
    image.pixels.foreach_get(pixels)
    pixels = pixels.reshape(size, size, 4)[::-1, :, :3].copy()
    np.save(os.path.join(OUT, name + '.npy'), pixels)
    print('BAKED', name, pixels.mean((0, 1)), np.percentile(pixels, 99))
    return pixels


if 'nobake' not in args:
    k = 2 if QUICK else 1
    bake(room, 'room_light', 2048//k, 'DIFFUSE', pass_filter={'DIRECT', 'INDIRECT', 'COLOR'})
    bake(hero, 'amber_light', 1024//k, 'COMBINED', pass_filter={'DIRECT', 'INDIRECT', 'DIFFUSE', 'TRANSMISSION', 'EMIT'})
    sun_object.hide_render = True    # Filament draws the sun on the floor, with the shadows of what moves
    uv = floor.data.uv_layers.new(name='plan')
    floor.data.uv_layers.active = uv
    for l in floor.data.loops:
        v = floor.data.vertices[l.vertex_index].co
        uv.data[l.index].uv = ((v.x + X)/(2*X), (v.y + Y)/(2*Y)) if v.z > -0.01 else (0.0, 0.0)
    bake(floor, 'floor_light', 512//k, 'DIFFUSE', pass_filter={'DIRECT', 'INDIRECT'})
    sun_object.hide_render = False

    # The materials of the small monkeys, carved from a block: their images have no seams
    def carved(name, build, maps, size=1024):
        m = bpy.data.materials.new(name)
        m.use_nodes = True
        build(m.node_tree, m.node_tree.nodes['Principled BSDF'])
        suzanne.data.materials.clear()
        suzanne.data.materials.append(m)
        suzanne.hide_render = False
        for kind in maps:
            bake(suzanne, name + '_' + kind.lower().replace('diffuse', 'color'), size, kind, 16,
                 **({'pass_filter': {'COLOR'}} if kind == 'DIFFUSE' else {}))
        suzanne.hide_render = True

    def node(tree, kind, **values):
        n = tree.nodes.new(kind)
        for k, v in values.items():
            if k in n.inputs:
                n.inputs[k].default_value = v
            else:
                setattr(n, k, v)
        return n

    def ramp(tree, stops):
        n = tree.nodes.new('ShaderNodeValToRGB')
        e = n.color_ramp.elements
        while len(e) < len(stops):
            e.new(0.5)
        for s, (p, c) in zip(e, stops):
            s.position, s.color = p, (*c, 1)
        return n

    def marble(t, b):
        c = node(t, 'ShaderNodeTexCoord')
        warp = node(t, 'ShaderNodeTexNoise', Scale=6.0, Detail=8.0)
        add = node(t, 'ShaderNodeVectorMath', operation='MULTIPLY_ADD')
        add.inputs[1].default_value = (0.16, 0.16, 0.16)
        veins = node(t, 'ShaderNodeTexNoise', Scale=5.0, Detail=6.0, Roughness=0.55)
        ridge = node(t, 'ShaderNodeMath', operation='SUBTRACT')
        ridge.inputs[1].default_value = 0.5
        absolute = node(t, 'ShaderNodeMath', operation='ABSOLUTE')
        r = ramp(t, [(0.0, (0.13, 0.135, 0.15)), (0.010, (0.34, 0.345, 0.36)), (0.035, (0.68, 0.68, 0.68)), (0.16, (0.84, 0.835, 0.82))])
        l = t.links.new
        l(c.outputs['Object'], warp.inputs['Vector'])
        l(warp.outputs['Color'], add.inputs[0])
        l(c.outputs['Object'], add.inputs[2])
        l(add.outputs[0], veins.inputs['Vector'])
        l(veins.outputs[0], ridge.inputs[0])
        l(ridge.outputs[0], absolute.inputs[0])
        l(absolute.outputs[0], r.inputs[0])
        l(r.outputs[0], b.inputs['Base Color'])

    def walnut(t, b):
        c = node(t, 'ShaderNodeTexCoord')
        m = node(t, 'ShaderNodeMapping')
        m.inputs['Rotation'].default_value = (1.35, 0.25, 0.0)
        m.inputs['Location'].default_value = (0.05, 0.03, 0)
        rings = node(t, 'ShaderNodeTexWave', wave_type='RINGS', rings_direction='Z', Scale=13.0, Distortion=2.2, Detail=3.0)
        rings.inputs['Detail Scale'].default_value = 1.2
        fine = node(t, 'ShaderNodeMapping')
        fine.inputs['Scale'].default_value = (420, 420, 14)
        fibers = node(t, 'ShaderNodeTexNoise', Scale=1.0, Detail=3.0)
        r = ramp(t, [(0.0, (0.085, 0.036, 0.016)), (0.45, (0.19, 0.088, 0.040)), (1.0, (0.33, 0.175, 0.085))])
        f = ramp(t, [(0.30, (0.45, 0.42, 0.40)), (0.55, (1, 1, 1))])
        mix = node(t, 'ShaderNodeMix', data_type='RGBA', blend_type='MULTIPLY')
        mix.inputs[0].default_value = 1
        l = t.links.new
        l(c.outputs['Object'], m.inputs[0])
        l(m.outputs[0], rings.inputs['Vector'])
        l(m.outputs[0], fine.inputs[0])
        l(fine.outputs[0], fibers.inputs['Vector'])
        l(rings.outputs[0], r.inputs[0])
        l(fibers.outputs[0], f.inputs[0])
        l(r.outputs[0], mix.inputs[6])
        l(f.outputs[0], mix.inputs[7])
        l(mix.outputs[2], b.inputs['Base Color'])

    def bumped(scale, distance, stops, feature='F1'):
        def build(t, b):
            c = node(t, 'ShaderNodeTexCoord')
            v = node(t, 'ShaderNodeTexVoronoi', feature=feature, Scale=scale)
            r = ramp(t, stops)
            r.color_ramp.interpolation = 'EASE'
            bump = node(t, 'ShaderNodeBump', Strength=1.0, Distance=distance)
            l = t.links.new
            l(c.outputs['Object'], v.inputs['Vector'])
            l(v.outputs['Distance'], r.inputs[0])
            l(r.outputs[0], bump.inputs['Height'])
            l(bump.outputs[0], b.inputs['Normal'])
        return build

    carved('marble', marble, ['DIFFUSE'])
    carved('walnut', walnut, ['DIFFUSE'])
    carved('hammered', bumped(42, 0.0022, [(0.0, (0, 0, 0)), (0.75, (1, 1, 1))]), ['NORMAL'])
    carved('hide', bumped(150, 0.0011, [(0.0, (0, 0, 0)), (0.22, (1, 1, 1))], 'DISTANCE_TO_EDGE'), ['NORMAL'])

# What is around the objects, for the reflections and the light on them
hero.hide_render = True
camera = bpy.data.cameras.new('panorama')
camera.type = 'PANO'
camera.panorama_type = 'EQUIRECTANGULAR'
camera_object = bpy.data.objects.new('panorama', camera)
camera_object.location = (-0.45, 0.45, 1.22)
camera_object.rotation_euler = (math.pi/2, 0, -math.pi/2)   # the center of the image looks to +x
scene.collection.objects.link(camera_object)
scene.camera = camera_object
r = scene.render
r.resolution_x, r.resolution_y = (1024, 512) if QUICK else (2048, 1024)
scene.cycles.samples = SAMPLES
scene.cycles.use_denoising = True
r.image_settings.file_format = 'OPEN_EXR'
r.image_settings.color_depth = '32'
r.filepath = os.path.join(OUT, 'panorama.exr')
bpy.ops.render.render(write_still=True)
image = bpy.data.images.load(r.filepath)
pixels = np.empty(r.resolution_x*r.resolution_y*4, np.float32)
image.pixels.foreach_get(pixels)
np.save(os.path.join(OUT, 'panorama.npy'), pixels.reshape(r.resolution_y, r.resolution_x, 4)[::-1, :, :3])

# The same view, as Cycles draws it: to compare
for o in (hero, pedestal, slab, seat, stool):
    o.hide_render = False
eye = bpy.data.cameras.new('eye')
eye.sensor_fit = 'VERTICAL'
eye.angle_y = math.radians(45)
eye_object = bpy.data.objects.new('eye', eye)
eye_object.location = EYE
eye_object.rotation_euler = (Vector((-0.92, 0.95, 1.04)) - EYE).to_track_quat('-Z', 'Y').to_euler()
scene.collection.objects.link(eye_object)
scene.camera = eye_object
r.resolution_x, r.resolution_y = 1280, 720
scene.cycles.samples = 128
r.image_settings.file_format = 'PNG'
r.image_settings.color_depth = '8'
r.filepath = os.path.join(OUT, '..', 'cycles.png')
bpy.ops.render.render(write_still=True)
bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT, '..', 'laboratory.blend'))
