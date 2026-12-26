"""Writes OBJ files as MSH files of MuJoCo (binary), which measure about a fifth, and removes the OBJ files: python3 msh.py FILES"""
import os
import struct
import sys
import numpy as np

for file in sys.argv[1:]:
    v, vt, vn, corners = [], [], [], {}
    faces = []
    for line in open(file):
        key, *values = line.split() or ['']
        if key in ('v', 'vt', 'vn'):
            {'v': v, 'vt': vt, 'vn': vn}[key].append([float(x) for x in values])
        elif key == 'f':
            polygon = [corners.setdefault(c, len(corners)) for c in values]
            faces += [(polygon[0], a, b) for a, b in zip(polygon[1:], polygon[2:])]
    # The normals are only needed at the edges: without them, MuJoCo computes those of a smooth surface
    smooth = not vt and len(corners) <= len(v)
    keys = [[int(x) - 1 if x else -1 for x in (c + '//').split('/')[:3]] for c in corners]
    position = np.array([v[k[0]] for k in keys], '<f4')
    uv = np.array([vt[k[1]] for k in keys], '<f4') if vt else np.zeros((0, 2), '<f4')
    normal = np.array([vn[k[2]] for k in keys], '<f4') if vn and not smooth else np.zeros((0, 3), '<f4')
    if len(uv):
        uv[:, 1] = 1 - uv[:, 1]   # MuJoCo does it with the OBJ files
    with open(os.path.splitext(file)[0] + '.msh', 'wb') as f:
        f.write(struct.pack('<4i', len(position), len(normal), len(uv), len(faces)))
        for a in (position, normal, uv, np.array(faces, '<i4')):
            f.write(a.tobytes())
    os.remove(file)
