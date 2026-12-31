#!/usr/bin/env python3
"""
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

Makes the logo with NumPy and Pillow: the capybara of capybara.webp, designed by Camila Andrea Quiroz Omana, between the
curtains of a stage.
The drawing and the logo are licensed under CC BY 4.0: see docs/_static/capybaras/LICENSE.txt.
It writes these files. Run it after changing the drawing or the curtains:

    docs/images/logo.png        512 x 512: the lid of tools/coffee_cup
    docs/images/logo_small.png  192 x 192, closer to the face, for small sizes: the web page
    apps/macos/mujoco_stage.icns   the icon of the editor on macOS, which is square
    apps/linux/mujoco_stage.png    512 x 512: that of the Linux desktops, with a smaller margin
    resources/logo_192.rgba     the square one of the About window and of the icon of the windows. CMakeLists.txt embeds its pixels in
                                the library (rows from top to bottom, 4 bytes per pixel)
    resources/logo_96.rgba      the same closer to the face, for the small icons of the windows

    python3 tools/logo/logo.py
"""
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, '../..')
N = 1024  # the logo is made with this size, and then reduced
RED, DARK_RED, GOLD = (188, 32, 40, 255), (142, 18, 28, 255), (222, 170, 70, 255)
LIGHT, BRIGHT = (255, 224, 150, 255), (255, 240, 196, 255)


def load(file):
    """The drawing, without the loose specks around it: only what is joined to the capybara."""
    image = Image.open(file).convert('RGBA')
    alpha = np.asarray(image.getchannel('A'))
    mask = Image.fromarray(np.uint8(alpha > 30)*255).resize((500, 500)).filter(ImageFilter.MaxFilter(5))
    ImageDraw.floodfill(mask, (260, 250), 128)
    kept = np.asarray(Image.fromarray(np.uint8(np.asarray(mask) == 128)*255).resize(image.size)) > 100
    pixels = np.asarray(image).copy()
    pixels[..., 3] = np.where(kept, alpha, 0)
    return Image.fromarray(pixels)


def shape(kind, points, **options):
    """The opacity of a shape of ImageDraw, with smooth edges."""
    mask = Image.new('L', (2*N, 2*N), 0)
    getattr(ImageDraw.Draw(mask), kind)([(2*x, 2*y) for x, y in points], **options)
    return mask.resize((N, N), Image.LANCZOS)


def paint(image, color, mask):
    layer = Image.new('RGBA', (N, N), color[:3] + (0,))
    layer.putalpha(mask)
    image.alpha_composite(layer)


def stage(drawing, center, size, curtain, valance, folds):
    """The square of the drawing with that center and size, between two curtains of that width, under a valance of that height."""
    (cx, cy), half = center, size//2
    image = Image.new('RGBA', (N, N), LIGHT)
    paint(image, BRIGHT, shape('ellipse', [(120, 60), (904, 1000)], fill=255).filter(ImageFilter.GaussianBlur(60)))
    image.alpha_composite(drawing.crop((cx - half, cy - half, cx + half, cy + half)).resize((N, N), Image.LANCZOS))

    t = np.linspace(0, 1, 40)  # from the top to the bottom. The curtains are tied at t = 0.72
    width = 1.25 - 0.75*np.sin(np.pi/2*np.minimum(t/0.72, 1))**2 + 0.25*np.maximum(t - 0.72, 0)/0.28
    for side in (1, -1):
        for k in range(folds):
            edges = [N/2 - side*(N/2 - curtain*width*fold/folds) for fold in (k, k + 1)]
            outline = list(zip(edges[0], t*N)) + list(zip(edges[1], t*N))[::-1]
            paint(image, RED if k % 2 else DARK_RED, shape('polygon', outline, fill=255))
    for k in range(6):
        paint(image, RED if k % 2 else DARK_RED, shape('ellipse', [(k*N/6 - 8, -valance), ((k + 1)*N/6 + 8, valance)], fill=255))
    return image


def logo(*options):
    """The stage in a circle, with a golden border."""
    image = stage(*options)
    circle = [(3, 3), (N - 3, N - 3)]
    paint(image, GOLD, shape('ellipse', circle, outline=255, width=72))
    image.putalpha(shape('ellipse', circle, fill=255))
    return image


def save(image, size, file):
    """A PNG, or the pixels of a .rgba"""
    image, path = image.resize((size, size), Image.LANCZOS), os.path.join(ROOT, file)
    if file.endswith('.png'):
        image.save(path, optimize=True)
    else:
        with open(path, 'wb') as pixels:
            pixels.write(image.tobytes())


def square_icon(image, size=N):
    """The stage in a square of that size with round corners. If it is smaller than N, with a margin around it."""
    image = image.copy()
    image.putalpha(shape('rounded_rectangle', [(0, 0), (N - 0.5, N - 0.5)], fill=255, radius=2*230))
    icon = Image.new('RGBA', (N, N))
    icon.paste(image.resize((size, size), Image.LANCZOS), ((N - size)//2, (N - size)//2))
    return icon


if __name__ == '__main__':
    capybara = load(os.path.join(HERE, 'capybara.webp'))
    square = stage(capybara, (1062, 490), 1080, 185, 100, 3)
    # The icons of macOS have this size. It makes those with another shape smaller, on a gray square
    square_icon(square, 824).save(os.path.join(ROOT, 'apps/macos/mujoco_stage.icns'))
    save(square_icon(square, 928), 512, 'apps/linux/mujoco_stage.png')
    save(square_icon(square), 192, 'resources/logo_192.rgba')
    save(square_icon(stage(capybara, (1062, 480), 1010, 185, 85, 2)), 96, 'resources/logo_96.rgba')
    save(logo(capybara, (1062, 520), 1250, 222, 110, 3), 512, 'docs/images/logo.png')
    save(logo(capybara, (1062, 480), 1010, 185, 85, 2), 192, 'docs/images/logo_small.png')
