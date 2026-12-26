# The laboratory

The model of the example [`laboratory`](../../laboratory.cpp): a room of 7 x 6 x 3.2 m for the realistic images (Filament). MuJoCo's
renderer also opens it, without the maps, the metals and most of the light.

Everything is made with the scripts of [`tools/laboratory`](../../../tools/laboratory), without files of others, except Suzanne,
the monkey of [Blender](https://www.blender.org). It has the license of cpp-interface-mujoco (LGPL-3.0-or-later).

How it looks real:

- The light on the walls (`room_light.png`) and the glow inside the amber monkey (`amber_light.png`) were computed by Cycles, the
  path tracer of Blender. They are the emission of their materials.
- `laboratory.ktx` is what is around the bench, also from Cycles, which lights the objects and is reflected in them.
- The sun, its shadows, the reflections and the shading of the corners are computed by Filament in each image, so what moves, e.g.,
  a robot, has them too.
- The materials have maps of color, relief and roughness.

If the walls, the window or the sun move, their light has to be computed again:

```bash
cd tools/laboratory
python3 textures.py OUT                      # the maps (NumPy and Pillow)
blender -b -P laboratory.py -- OUT           # the meshes and the light (about 4 minutes with a GPU). Quick: add quick
python3 light.py OUT                         # room_light.png, amber_light.png, floor_shade.png and laboratory.ktx
python3 compact.py OUT/*.obj                 # smaller files
```

The objects of `DQ_MujocoSceneBuilder::add_asset()` are made with the same maps (`assets.py` and `assets_textures.py`).
