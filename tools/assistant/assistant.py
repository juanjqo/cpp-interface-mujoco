#!/usr/bin/env python3
"""
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

Makes the image of the assistant of the GUI with NumPy and Pillow: the capybaras of docs/_static/capybaras, designed by Camila Andrea
Quiroz Omana. It writes resources/assistant.rgba, which CMakeLists.txt embeds in the library (rows from top to bottom, 4 bytes
per pixel): the drawings of 120 x 200 pixels, one beside the other, in the order of Simulator::CAPPY. The last
one has only the closed eyes, which are drawn over any of them: eyelids.webp, made for these drawings, whose faces are the same.
The drawings and the image are licensed under CC BY 4.0: see docs/_static/capybaras/LICENSE.txt.

    python3 tools/assistant/assistant.py
"""
import os

from PIL import Image

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '../..')
WIDTH, HEIGHT = 120, 200
SCALE = 9.6  # of the original drawings
# The first and the last row that each one has in them, so that the bodies are in the same place in all
POSES = (('coffee', 0, 1923), ('tip', 3, 1902), ('notes', 233, 1844), ('warning', 251, 1844), ('newton', 16, 1902))

image = Image.new('RGBA', ((len(POSES) + 1)*WIDTH, HEIGHT))
for i, (name, top, bottom) in enumerate(POSES):
    drawing = Image.open(os.path.join(ROOT, 'docs/_static/capybaras', name + '.webp')).convert('RGBA')
    image.paste(drawing.resize((WIDTH, round((bottom - top)/SCALE)), Image.LANCZOS), (i*WIDTH, round(top/SCALE)))
eyelids = Image.open(os.path.join(ROOT, 'tools/assistant/eyelids.webp')).convert('RGBA')
image.paste(eyelids.resize((WIDTH, HEIGHT), Image.LANCZOS), (len(POSES)*WIDTH, 0))
with open(os.path.join(ROOT, 'resources/assistant.rgba'), 'wb') as file:
    file.write(image.tobytes())
