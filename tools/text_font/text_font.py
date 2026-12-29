#!/usr/bin/env python3
"""
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

Makes the letters of the texts of the 3D view (Simulator::add_text()) with NumPy and Pillow, from Roboto (Apache-2.0, see
cmake/third_party/roboto/NOTICE). They do not depend on the GUI, which can be left out of the library.
It writes resources/text_font.bin, which CMakeLists.txt embeds in the library. Its numbers are little-endian:

    uint32  height of the capital letters, height of a line, and number of letters
    each letter, sorted by its code:
        uint32  its Unicode code
        uint16  x, y, width and height of its rectangle in the image, with its outline
        int16   where the rectangle starts, from the pen (to the right) and from the baseline (downwards)
        uint16  how much the pen advances, in 1/64 of a pixel
        uint16  0
    a PNG image of gray and opacity: the letters are white, and their outline, black

    python3 tools/text_font/text_font.py build/_deps/imgui-src/misc/fonts/Roboto-Medium.ttf
"""
import io
import os
import struct
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '../..')
SIZE = 42        # of the font, in pixels
OUTLINE = 3.0    # pixels
MARGIN = 5       # around each letter, for its outline and the smaller versions of the image
IMAGE_SIZE = 1024
# Latin, Greek and Cyrillic, punctuation, and a few symbols
RANGES = [(0x20, 0x7f), (0xa0, 0x180), (0x384, 0x3ce), (0x400, 0x460), (0x2010, 0x203b), (0x20ac, 0x20ad), (0x2200, 0x2270)]


def outlined(gray):
    """The opacity of the letter with its outline: the greatest value around each pixel, with a soft border."""
    n = int(np.ceil(OUTLINE)) + 1
    padded = np.pad(gray, n)
    result = np.zeros_like(gray, dtype=float)
    for dy in range(-n, n + 1):
        for dx in range(-n, n + 1):
            weight = np.clip(OUTLINE + 0.5 - np.hypot(dx, dy), 0, 1)
            if weight > 0:
                moved = padded[n + dy:n + dy + gray.shape[0], n + dx:n + dx + gray.shape[1]]
                result = np.maximum(result, weight*moved)
    return np.uint8(np.round(result))


def main(font_file):
    font = ImageFont.truetype(font_file, SIZE, layout_engine=ImageFont.Layout.BASIC)
    missing = bytes(font.getmask('\uffff'))  # what is drawn if the font does not have the letter
    image = Image.new('LA', (IMAGE_SIZE, IMAGE_SIZE))
    letters, drawn = [], []
    for code in (c for first, last in RANGES for c in range(first, last)):
        letter = chr(code)
        if bytes(font.getmask(letter)) == missing:
            continue
        left, top, right, bottom = font.getbbox(letter, anchor='ls')
        advance = round(64*font.getlength(letter))
        if right <= left or bottom <= top:  # a space
            letters.append((code, 0, 0, 0, 0, 0, 0, advance, 0))
            continue
        width, height = right - left + 2*MARGIN, bottom - top + 2*MARGIN
        gray = Image.new('L', (width, height))
        ImageDraw.Draw(gray).text((MARGIN - left, MARGIN - top), letter, 255, font, anchor='ls')
        drawn.append((code, gray, left - MARGIN, top - MARGIN, advance))

    # In rows, from the tallest letter
    x = y = row = 0
    for code, gray, left, top, advance in sorted(drawn, key=lambda d: (-d[1].height, d[0])):
        width, height = gray.size
        if x + width > IMAGE_SIZE:
            x, y, row = 0, y + row, 0
        if y + height > IMAGE_SIZE:
            sys.exit('The letters do not fit in the image.')
        image.paste(Image.merge('LA', (gray, Image.fromarray(outlined(np.asarray(gray))))), (x, y))
        letters.append((code, x, y, width, height, left, top, advance, 0))
        x, row = x + width, max(row, height)

    ascent, descent = font.getmetrics()
    png = io.BytesIO()
    image.save(png, 'PNG', optimize=True)
    data = struct.pack('<3I', -font.getbbox('H', anchor='ls')[1], ascent + descent, len(letters))
    data += b''.join(struct.pack('<I4H2h2H', *letter) for letter in sorted(letters)) + png.getvalue()
    with open(os.path.join(ROOT, 'resources/text_font.bin'), 'wb') as file:
        file.write(data)
    print(f'{len(letters)} letters, {len(data)/1024:.0f} kB, {y + row} rows of {IMAGE_SIZE}')
    return image


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    main(sys.argv[1])
