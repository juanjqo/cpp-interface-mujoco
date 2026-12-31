#!/usr/bin/env python3
"""
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

Makes the image of the assistant of the GUI with NumPy and Pillow: the capybaras of docs/_static/capybaras, designed by Camila Andrea
Quiroz Omana. It writes resources/assistant.rgba, which CMakeLists.txt embeds in the library (rows from top to bottom, 4 bytes
per pixel): the drawings of 120 x 200 pixels, one beside the other, in the order of Simulator::CAPPY without CELEBRATING. The next one
has only the closed eyes, which are drawn over any of them (eyelids.webp, cut from another drawing of hers: the faces are the same in
all). The last two are 192 pixels wide: the one that celebrates, whose body begins 32 pixels after its left side, and the one that sleeps.
The drawings and the image are licensed under CC BY 4.0: see docs/_static/capybaras/LICENSE.txt.

    python3 tools/assistant/assistant.py
"""
import os

from PIL import Image

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '../..')
WIDTH, HEIGHT = 120, 200
SCALE = 9.6  # of the original drawings
# The first and the last row that each one has in them, so that the bodies are in the same place in all
POSES = (('coffee', 0, 1923), ('tip', 3, 1902), ('notes', 233, 1844), ('warning', 251, 1844), ('newton', 16, 1902),
         ('gauss', 33, 1910), ('mozart', 34, 1910), ('beethoven', 53, 1910))

WIDE = 192
SLEEPING_HEIGHT = 158

left = (len(POSES) + 1)*WIDTH
image = Image.new('RGBA', (left + 2*WIDE, HEIGHT))


def paste(file, size, corner):
    drawing = Image.open(os.path.join(ROOT, file)).convert('RGBA')
    image.paste(drawing.resize(size, Image.LANCZOS), corner)


for i, (name, top, bottom) in enumerate(POSES):
    paste('docs/_static/capybaras/' + name + '.webp', (WIDTH, round((bottom - top)/SCALE)), (i*WIDTH, round(top/SCALE)))
paste('tools/assistant/eyelids.webp', (WIDTH, HEIGHT), (len(POSES)*WIDTH, 0))
paste('docs/_static/capybaras/celebrating.webp', (WIDE, HEIGHT), (left, 0))
paste('docs/_static/capybaras/sleeping.webp', (WIDE, SLEEPING_HEIGHT), (left + WIDE, HEIGHT - SLEEPING_HEIGHT))
with open(os.path.join(ROOT, 'resources/assistant.rgba'), 'wb') as file:
    file.write(image.tobytes())
