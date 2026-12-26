"""What Cycles computes for laboratory.py and warehouse.py, which run in Blender with the output folder as their first argument."""
import math
import os
import bpy
import numpy as np
from shapes import OUT

SAMPLES = 1024


def start(quick=False):
    """An empty scene, rendered in the GPU if there is one."""
    global SAMPLES
    if quick:
        SAMPLES = 64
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
    return scene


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


def bake(o, name, size, kind, samples=None, **options):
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
    bpy.context.scene.cycles.samples = samples or SAMPLES
    bpy.ops.object.bake(type=kind, margin=max(4, size//128), margin_type='EXTEND', use_clear=True, **options)
    for m, node in nodes:
        m.node_tree.nodes.remove(node)
    pixels = np.empty(size*size*4, np.float32)
    image.pixels.foreach_get(pixels)
    pixels = pixels.reshape(size, size, 4)[::-1, :, :3].copy()
    np.save(os.path.join(OUT, name + '.npy'), pixels)
    print('BAKED', name, pixels.mean((0, 1)), np.percentile(pixels, 99))
    return pixels


def panorama(position, quick=False):
    """What is seen from a position, all around: for the reflections of the objects, and the light on them."""
    scene = bpy.context.scene
    camera = bpy.data.cameras.new('panorama')
    camera.type = 'PANO'
    camera.panorama_type = 'EQUIRECTANGULAR'
    camera_object = bpy.data.objects.new('panorama', camera)
    camera_object.location = position
    camera_object.rotation_euler = (math.pi/2, 0, -math.pi/2)   # the center of the image looks to +x
    scene.collection.objects.link(camera_object)
    scene.camera = camera_object
    r = scene.render
    r.resolution_x, r.resolution_y = (1024, 512) if quick else (2048, 1024)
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
