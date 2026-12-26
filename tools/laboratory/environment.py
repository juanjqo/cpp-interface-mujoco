"""
Writes the files of the asset environment_laboratory, from an empty laboratory:

    python3 textures.py OUT
    blender -b -P laboratory.py -- OUT empty
    python3 light.py OUT empty
    python3 environment.py OUT ../../assets/files
    python3 compact.py ../../assets/files/laboratory_*.obj

With the option warehouse, those of environment_warehouse_a, from the output of warehouse.py.
"""
import glob
import os
import shutil
import sys
from PIL import Image

source, output = sys.argv[1:3]
if 'warehouse' in sys.argv:
    for file in glob.glob(os.path.join(source, 'warehouse_*.obj')) + [
            os.path.join(source, 'warehouse' + name) for name in ('.ktx', '_shell.png', '_goods.png')]:
        shutil.copy(file, output)
    sys.exit()
for name in ('room', 'outside', 'door', 'sky', 'duct', 'housings', 'lamps'):
    shutil.copyfile(os.path.join(source, name + '.obj'), os.path.join(output, 'laboratory_' + name + '.obj'))
shutil.copyfile(os.path.join(source, 'laboratory.ktx'), os.path.join(output, 'laboratory.ktx'))
shutil.copyfile(os.path.join(source, 'room_light.png'), os.path.join(output, 'laboratory_light.png'))
for name, width in {'door_color': 512, 'door_normal': 512, 'door_roughness': 512, 'galvanized_color': 512,
                    'galvanized_roughness': 512}.items():   # as assets_textures.py
    image = Image.open(os.path.join(source, name + '.png')).convert('RGB')
    if image.width > width:
        image = image.resize((width, round(image.height*width/image.width)), Image.LANCZOS)
    if name.endswith('_color'):
        image = image.quantize(256, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE)
    elif name.endswith('_roughness'):
        image = image.convert('L')
    image.save(os.path.join(output, name + '.png'), optimize=True)
