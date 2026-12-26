"""
Writes the textures of the assets of the library, smaller than those of the laboratory (the output of textures.py, laboratory.py
and light.py).

    python3 assets_textures.py OUT ../../assets/files
"""
import os
import sys
from PIL import Image

WIDTHS = {'oak_color': 1024, 'oak_normal': 1024, 'oak_roughness': 1024, 'concrete_color': 1024, 'concrete_roughness': 1024,
          'brushed_normal': 512, 'brushed_roughness': 512, 'brick_color': 512, 'brick_normal': 512, 'brick_roughness': 512,
          'leather_color': 512, 'leather_normal': 512, 'leather_roughness': 512, 'hammered_normal': 512, 'hide_normal': 512,
          'marble_color': 512, 'walnut_color': 512}
source, output = sys.argv[1:]
for name, width in WIDTHS.items():
    image = Image.open(os.path.join(source, name + '.png')).convert('RGB')
    if image.width != width:
        image = image.resize((width, round(image.height*width/image.width)), Image.LANCZOS)
    if name.endswith('_color'):   # 256 colors are enough, and the file is much smaller
        image = image.quantize(256, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE)
    elif name.endswith('_roughness'):
        image = image.convert('L')
    image.save(os.path.join(output, name + '.png'), optimize=True)
