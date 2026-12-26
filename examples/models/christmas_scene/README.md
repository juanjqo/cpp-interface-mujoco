# The Christmas scene

The files of the example [`christmas`](../../christmas.cpp): a forest at night, with snow and a Christmas tree, and what is added to the
robots: the bodies of the reindeer, the hat, the sled and the presents. They are for the realistic images (Filament). MuJoCo's
renderer also shows them, without the relief, the metals, the light of the sky and most of the glow.

Everything is made with the scripts of [`tools/christmas`](../../../tools/christmas), without files of others. It has the license of
cpp-interface-mujoco (LGPL-3.0-or-later).

- `forest.xml` has the snow, the pines, the Christmas tree and the lights: the moon, those of the tree, and `night.ktx`, the light
  of the sky, which is also reflected in the metals.
- The snow is only seen. The sled and the reindeer touch a flat floor just under it, so its relief is only outside their path.
- `sky_*.png` is the sky: the stars, the moon, an aurora and what is left of the sunset.
- The meshes are MSH files (binary, of MuJoCo), which are smaller than OBJ files.
- The wood and the leather of the sled use the maps of [`laboratory_scene`](../laboratory_scene).

To make them again (some seconds each one):

```bash
cd tools/christmas
python3 landscape.py OUT              # the forest, the snow and the sky (NumPy and Pillow)
blender -b -P christmas.py -- OUT     # the reindeer, the hat, the sled and the presents
python3 msh.py OUT/*.obj              # OBJ to MSH
```
