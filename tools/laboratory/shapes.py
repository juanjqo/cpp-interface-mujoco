"""The shapes of laboratory.py and assets.py, which run in Blender with the output folder as their first argument."""
import math
import os
import sys
import bpy
import bmesh
from mathutils import Matrix, Vector

OUT = os.path.abspath(sys.argv[sys.argv.index('--') + 1])


def new_object(name, bm, mat):
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    o = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(o)
    if mat:
        mesh.materials.append(mat)
    return o


def box(name, center, half, mat, bevel=0.0, segments=3):
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=2)
    bmesh.ops.transform(bm, matrix=Matrix.Translation(center) @ Matrix.Diagonal((*half, 1)), verts=bm.verts)
    if bevel:
        bmesh.ops.bevel(bm, geom=bm.edges[:], offset=bevel, segments=segments, profile=0.5, affect='EDGES', clamp_overlap=True)
    return new_object(name, bm, mat)


def lathe(name, profile, mat, center=(0, 0, 0), segments=64):
    """A profile (radius, height), from below, turned around z."""
    bm = bmesh.new()
    rings = []
    for r, z in profile:
        if r < 1e-6:
            rings.append([bm.verts.new((0, 0, z))])
        else:
            rings.append([bm.verts.new((r*math.cos(2*math.pi*k/segments), r*math.sin(2*math.pi*k/segments), z))
                          for k in range(segments)])
    for a, b in zip(rings, rings[1:]):
        for k in range(segments):
            n = (k + 1) % segments
            if len(a) == 1:
                bm.faces.new((a[0], b[n], b[k]))
            elif len(b) == 1:
                bm.faces.new((a[k], a[n], b[0]))
            else:
                bm.faces.new((a[k], a[n], b[n], b[k]))
    bmesh.ops.transform(bm, matrix=Matrix.Translation(center), verts=bm.verts)
    return new_object(name, bm, mat)


def rounded(points, radius, steps=5):
    """A profile with its inner corners rounded."""
    out = [points[0]]
    for a, b, c in zip(points, points[1:], points[2:]):
        a, b, c = Vector(a), Vector(b), Vector(c)
        r = min(radius, 0.45*(a - b).length, 0.45*(c - b).length)
        p, q = b + (a - b).normalized()*r, b + (c - b).normalized()*r
        for i in range(steps + 1):
            t = i/steps
            out.append(tuple((1 - t)**2*p + 2*t*(1 - t)*b + t*t*q))
    return out + [points[-1]]


def tube(name, a, b, r, mat, segments=48):
    """A cylinder with its ends, from a to b."""
    a, b = Vector(a), Vector(b)
    o = lathe(name, rounded([(0, 0), (r, 0), (r, (b - a).length), (0, (b - a).length)], min(0.002, 0.3*r), 2), mat,
              segments=segments)
    o.data.transform(Matrix.Translation(a) @ (b - a).to_track_quat('Z', 'Y').to_matrix().to_4x4())
    return o


def join(name, objects):
    bpy.ops.object.select_all(action='DESELECT')
    for o in objects:
        o.select_set(True)
    bpy.context.view_layer.objects.active = objects[0]
    if len(objects) > 1:
        bpy.ops.object.join()
    objects[0].name = name
    return objects[0]


def smooth(o, angle=35):
    bpy.ops.object.select_all(action='DESELECT')
    o.select_set(True)
    bpy.context.view_layer.objects.active = o
    bpy.ops.object.shade_smooth_by_angle(angle=math.radians(angle))


def uv_box(o, size, along='x', offset=(0, 0)):
    """The coordinates of a texture whose image has size (width, height) in meters, whose columns go along an axis."""
    mesh = o.data
    layer = mesh.uv_layers.new(name='UV') if not mesh.uv_layers else mesh.uv_layers[0]
    for p in mesh.polygons:
        n = [abs(x) for x in p.normal]
        axis = n.index(max(n))
        axes = [i for i in range(3) if i != axis]
        k = 'xyz'.index(along)
        if k in axes:
            axes = [k, axes[0] if axes[1] == k else axes[1]]
        for i in p.loop_indices:
            v = mesh.vertices[mesh.loops[i].vertex_index].co
            layer.data[i].uv = (v[axes[0]]/size[0] + offset[0], v[axes[1]]/size[1] + offset[1])


def uv_round(o, size, center=(0, 0), axis='z'):
    """Around an axis (the columns), and along it."""
    mesh = o.data
    layer = mesh.uv_layers.new(name='UV') if not mesh.uv_layers else mesh.uv_layers[0]
    a, b, c = {'z': (0, 1, 2), 'x': (1, 2, 0)}[axis]
    for p in mesh.polygons:
        cap = abs(p.normal[c]) > 0.75
        angles = []
        for i in p.loop_indices:
            v = mesh.vertices[mesh.loops[i].vertex_index].co
            u, w = v[a] - center[0], v[b] - center[1]
            if cap:
                layer.data[i].uv = (u/size[0], w/size[1])
                continue
            t = math.atan2(w, u)
            if angles:
                t += 2*math.pi*round((angles[0] - t)/(2*math.pi))
            angles.append(t)
            r = round(2*math.pi*max(0.05, math.hypot(u, w))/size[0]) or 1
            layer.data[i].uv = (t/(2*math.pi)*r, v[c]/size[1])


def uv_unique(o, margin=0.004):
    bpy.ops.object.select_all(action='DESELECT')
    o.select_set(True)
    bpy.context.view_layer.objects.active = o
    bpy.ops.object.mode_set(mode='EDIT')
    bpy.ops.mesh.select_all(action='SELECT')
    bpy.ops.uv.smart_project(angle_limit=math.radians(60), island_margin=margin, area_weight=0.0, scale_to_bounds=False)
    bpy.ops.object.mode_set(mode='OBJECT')


def export(o, name=None, matrix=None):
    bpy.ops.object.select_all(action='DESELECT')
    o.select_set(True)
    bpy.context.view_layer.objects.active = o
    keep = o.matrix_world.copy()
    if matrix is not None:
        o.matrix_world = matrix
    bpy.ops.wm.obj_export(filepath=os.path.join(OUT, (name or o.name) + '.obj'), export_selected_objects=True,
                          forward_axis='Y', up_axis='Z', export_materials=False, export_triangulated_mesh=True)
    o.matrix_world = keep
