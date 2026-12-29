#!/usr/bin/env python3
"""
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

Makes the paper cup of the example free_flying_robot with NumPy and Pillow: its three meshes (the cup, its sleeve of cardboard
and its lid) and the images of the sleeve, which says mujoco_stage, and of the lid, which has the logo (drawn with Inkscape).
The letters are Roboto, the font of the GUI, from the sources of Dear ImGui that CMake downloads.

    python3 coffee_cup.py ../../examples/models/coffee_cup ../../build/_deps/imgui-src/misc/fonts/Roboto-Medium.ttf
"""
import os
import subprocess
import sys
import tempfile

import numpy as np
from PIL import Image, ImageDraw, ImageFont

OUT, FONT = sys.argv[1], sys.argv[2]
LOGO = os.path.join(os.path.dirname(os.path.abspath(__file__)), '../../docs/images/logo.svg')
TEXT = 'mujoco_stage'
SIDES = 96
os.makedirs(OUT, exist_ok=True)

# In meters. The origin is in the center of the cup, whose axis is z
HEIGHT, LID_RADIUS = 0.120, 0.056
BOTTOM, TOP = -HEIGHT/2, HEIGHT/2


def wall(z):
    """The radius of the cup at a height."""
    return 0.040 + (0.052 - 0.040)*(z - BOTTOM)/(0.045 - BOTTOM)


def arc(center, radius, start, end, n=6):
    """The points of an arc of a profile, between two angles in degrees."""
    a = np.radians(np.linspace(start, end, n))
    return [(center[0] + radius*np.cos(t), center[1] + radius*np.sin(t)) for t in a]


def revolve(name, profile, uv):
    """Turns a profile, (radius, z) from the bottom to the top by the outside, about z. uv(angle, radius, z) gives the point of the
    image, with its origin in the bottom-left corner. The normals are smooth, except in the edges of the profile."""
    p = np.array(profile)
    d = np.diff(p, axis=0)
    n = np.stack([d[:, 1], -d[:, 0]], -1)/np.linalg.norm(d, axis=1)[:, None]
    angles = np.linspace(0, 2*np.pi, SIDES + 1)
    lines, faces, count = [], [], 0
    for k in range(len(d)):
        ends = []
        for point, other in ((k, k - 1), (k + 1, k + 1)):
            normal = n[k]
            if 0 <= other < len(d) and n[k]@n[other] > np.cos(np.radians(35)):
                normal = (n[k] + n[other])/np.linalg.norm(n[k] + n[other])
            ends.append((p[point], normal))
        for (r, z), (nr, nz) in ends:
            for a in angles:
                u, v = uv(a, r, z)
                lines += [f'v {r*np.cos(a):.6f} {r*np.sin(a):.6f} {z:.6f}', f'vt {u:.5f} {v:.5f}',
                          f'vn {nr*np.cos(a):.4f} {nr*np.sin(a):.4f} {nz:.4f}']
        low, high = count + 1, count + 1 + len(angles)
        for i in range(SIDES):
            a, b, c, e = low + i, low + i + 1, high + i + 1, high + i
            if p[k][0] > 1e-9:
                faces.append((a, b, c))
            if p[k + 1][0] > 1e-9:
                faces.append((a, c, e))
        count += 2*len(angles)
    with open(os.path.join(OUT, name + '.obj'), 'w') as f:
        f.write(f'# {name}, made by tools/coffee_cup/coffee_cup.py\n' + '\n'.join(lines) + '\n')
        f.write('\n'.join('f ' + ' '.join(f'{i}/{i}/{i}' for i in face) for face in faces) + '\n')


def centered(draw, xy, text, font, fill):
    draw.text(xy, text, font=font, fill=fill, anchor='mm')


# The cup, with a small edge at the bottom. It is closed under the lid
revolve('cup', [(0, BOTTOM + 0.003), (0.037, BOTTOM + 0.003), (0.037, BOTTOM)] + arc((wall(BOTTOM) - 0.001, BOTTOM + 0.001), 0.001, -90, 0)
        + [(wall(0.045), 0.045), (0, 0.045)], lambda a, r, z: (a/(2*np.pi), 0.5))

# The sleeve, around it. Its image goes around too: the text is towards x and towards -x
LOW, HIGH, THICK = -0.036, 0.020, 0.0016
revolve('sleeve', [(wall(LOW) - 0.0005, LOW), (wall(LOW) + THICK, LOW), (wall(HIGH) + THICK, HIGH), (wall(HIGH) - 0.0005, HIGH),
                   (wall(LOW) - 0.0005, LOW)], lambda a, r, z: (a/(2*np.pi) + 0.25, (z - LOW)/(HIGH - LOW)))

# The lid, seen from above in its image: a ring that holds the cup, a slope, and a top with an edge around it
lid = [(0, 0.040), (LID_RADIUS - 0.002, 0.040)] + arc((LID_RADIUS - 0.0035, 0.0435), 0.0035, -90, 90, 10)
lid += arc((LID_RADIUS - 0.0062, 0.049), 0.002, 200, 180, 3)
lid += arc((LID_RADIUS - 0.0105, TOP - 0.0025), 0.0025, 20, 160, 10) + [(LID_RADIUS - 0.014, TOP - 0.006), (0, TOP - 0.006)]
revolve('lid', lid, lambda a, r, z: (0.5 + r*np.cos(a)/(2*LID_RADIUS), 0.5 + r*np.sin(a)/(2*LID_RADIUS)))

# The image of the sleeve: cardboard, with its waves and its fibers
W, H = 2048, 384
rng = np.random.default_rng(4)
x = np.arange(W)
fibers = rng.normal(0, 1, (H, W//16)).repeat(16, 1) + rng.normal(0, 1, (H, W))
shade = 1 + 0.035*np.sin(2*np.pi*x/16)[None, :] + 0.015*fibers
color = np.array([0.70, 0.51, 0.33])*shade[..., None]
sleeve = Image.fromarray(np.uint8(np.clip(color, 0, 1)*255))
draw = ImageDraw.Draw(sleeve)
size = 10
while ImageFont.truetype(FONT, size).getlength(TEXT) < 0.27*W:
    size += 1
for center in (0.25, 0.75):  # towards x, and towards -x
    centered(draw, (center*W, 0.47*H), TEXT, ImageFont.truetype(FONT, size), (32, 24, 20))
sleeve.quantize(64).save(os.path.join(OUT, 'sleeve.png'), optimize=True)

# The image of the lid: the logo, and the name under it. Read from -x, so its top is towards x
S = 1024
image = Image.new('RGB', (S, S), (238, 238, 236))
with tempfile.TemporaryDirectory() as folder:
    png = os.path.join(folder, 'logo.png')
    subprocess.run(['inkscape', LOGO, '-w', str(S//2), '-h', str(S//2), '-o', png], check=True, capture_output=True)
    logo = Image.open(png).convert('RGBA')
    image.paste(logo, (S//4, int(0.16*S)), logo)
centered(ImageDraw.Draw(image), (S/2, 0.74*S), TEXT, ImageFont.truetype(FONT, 78), (32, 24, 20))
image.rotate(-90).quantize(64).save(os.path.join(OUT, 'lid.png'), optimize=True)
