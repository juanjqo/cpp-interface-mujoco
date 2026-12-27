"""
Makes the cardboard boxes of the library (assets/cardboard_box_*.xml), with their meshes and their textures. It does not need
Blender. The center of the base of each one is its origin, and its longest side is along x.

    python3 cardboard.py ../../assets
"""
import os
import sys
import numpy as np
from PIL import Image

# name: size (m), mass (kg, with something light inside)
BOXES = {'small': ((0.20, 0.15, 0.10), 0.3), 'medium': ((0.40, 0.30, 0.25), 1.5),
         'large': ((0.60, 0.40, 0.40), 4), 'extra_large': ((0.80, 0.60, 0.60), 8)}
TILE = 0.4      # m, of the texture
PIXELS = 512
ROUND = 0.003   # m, of the edges


class Mesh:
    """Convex polygons, each one with the normals and the texture coordinates of its corners."""
    def __init__(self):
        self.v, self.vt, self.vn, self.faces = [], [], [], []

    def add(self, points, normals, uvs):
        points, normals = np.asarray(points, float), np.asarray(normals, float)
        # Counterclockwise from the outside
        if np.dot(np.cross(points[1] - points[0], points[2] - points[0]), normals.sum(0)) < 0:
            points, normals, uvs = points[::-1], normals[::-1], uvs[::-1]
        self.faces.append([(self._index(self.v, p), self._index(self.vt, t), self._index(self.vn, n))
                           for p, n, t in zip(points, normals, uvs)])

    @staticmethod
    def _index(values, value):
        value = tuple(round(float(x), 5) + 0.0 for x in value)
        if value not in values:
            values.append(value)
        return values.index(value) + 1

    def save(self, file):
        with open(file, 'w') as out:
            for key, values in (('v', self.v), ('vt', self.vt), ('vn', self.vn)):
                for value in values:
                    out.write(key + ''.join(f' {x:g}' for x in value) + '\n')
            for face in self.faces:
                out.write('f' + ''.join(f' {a}/{b}/{c}' for a, b, c in face) + '\n')


def uv(point, axis):
    """The texture on the plane whose normal is that axis. The corrugation is vertical on the sides."""
    a, b = {0: (1, 2), 1: (0, 2), 2: (0, 1)}[axis]
    return point[a] / TILE, point[b] / TILE


def body(size):
    """A box with rounded edges."""
    half = np.array(size) / 2
    mesh = Mesh()
    unit = np.eye(3)

    def corner(signs, axis):  # that of a flat face, whose normal is that axis
        p = signs * (half - ROUND)
        p[axis] = signs[axis] * half[axis]
        return p + [0, 0, half[2]]

    for axis in range(3):
        a, b = [k for k in range(3) if k != axis]
        for s in (-1, 1):
            corners = []
            for sa, sb in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                signs = np.zeros(3)
                signs[axis], signs[a], signs[b] = s, sa, sb
                corners.append(corner(signs, axis))
            mesh.add(corners, [s * unit[axis]] * 4, [uv(p, axis) for p in corners])
        # The edges along this axis
        for sa in (-1, 1):
            for sb in (-1, 1):
                corners, normals = [], []
                for along, face in ((-1, a), (1, a), (1, b), (-1, b)):
                    signs = np.zeros(3)
                    signs[axis], signs[a], signs[b] = along, sa, sb
                    corners.append(corner(signs, face))
                    normals.append(signs[face] * unit[face])
                mesh.add(corners, normals, [uv(p, a) for p in corners])
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                signs = np.array([sx, sy, sz], float)
                corners = [corner(signs, k) for k in range(3)]
                mesh.add(corners, [signs[k] * unit[k] for k in range(3)], [uv(p, 0) for p in corners])
    return mesh


def strip(size, width, height, down):
    """A strip along x, over the middle of the top and of the bottom, which goes down (up) on the ends."""
    hx, h, r = size[0] / 2, size[2], ROUND
    mesh = Mesh()
    e = height
    profile = [((hx + e, h - down), (1, 0)), ((hx + e, h - r), (1, 0)), ((hx - r, h + e), (0, 1)),
               ((-hx + r, h + e), (0, 1)), ((-hx - e, h - r), (-1, 0)), ((-hx - e, h - down), (-1, 0))]
    length = 0
    for ((x1, z1), n1), ((x2, z2), n2) in zip(profile, profile[1:]):
        step = float(np.hypot(x2 - x1, z2 - z1))
        u1, u2 = length / TILE, (length + step) / TILE
        length += step
        for flip in (False, True):
            f = (lambda z: h - z) if flip else (lambda z: z)
            s = -1 if flip else 1
            mesh.add([(x1, -width / 2, f(z1)), (x2, -width / 2, f(z2)), (x2, width / 2, f(z2)), (x1, width / 2, f(z1))],
                     [(n1[0], 0, s * n1[1]), (n2[0], 0, s * n2[1]), (n2[0], 0, s * n2[1]), (n1[0], 0, s * n1[1])],
                     [(u1, 0), (u2, 0), (u2, 1), (u1, 1)])
    return mesh


def ink(size):
    """Two arrows up, over a line, on the two long sides."""
    a = min(0.09, 0.3 * size[2])  # their height
    shapes = [[(0, 0), (1.0, 0), (1.0, 0.07), (0, 0.07)]]
    for x in (0.25, 0.75):
        shapes += [[(x - 0.07, 0.17), (x + 0.07, 0.17), (x + 0.07, 0.65), (x - 0.07, 0.65)],
                   [(x - 0.2, 0.65), (x + 0.2, 0.65), (x, 1.0)]]
    mesh = Mesh()
    margin = 0.35 * a
    for side in (-1, 1):
        for shape in shapes:
            points = [(side * -1 * (size[0] / 2 - margin - a + a * x), side * (size[1] / 2 + 0.0006), size[2] - margin - a + a * y)
                      for x, y in shape]
            mesh.add(points, [(0, side, 0)] * len(points), [(0, 0)] * len(points))
    return mesh


def noise(rng, scale_x, scale_y):
    """Smooth noise that repeats, with mean 0 and deviation 1. The scales are in pixels."""
    fx, fy = np.meshgrid(np.fft.fftfreq(PIXELS), np.fft.fftfreq(PIXELS))
    spectrum = np.fft.fft2(rng.standard_normal((PIXELS, PIXELS))) * np.exp(-2 * np.pi**2 * ((fx * scale_x)**2 + (fy * scale_y)**2))
    spectrum[0, 0] = 0
    values = np.real(np.fft.ifft2(spectrum))
    return values / values.std()


def textures(folder):
    rng = np.random.default_rng(7)
    x = np.arange(PIXELS) / PIXELS
    flutes = np.cos(2 * np.pi * 64 * x)[None, :]  # each 6 mm
    fibers = 0.5 * noise(rng, 5, 0.7) + 0.5 * noise(rng, 0.8, 4)
    stains = noise(rng, 45, 45)
    light = 1 + 0.02 * flutes + 0.03 * fibers + 0.01 * stains
    specks = np.clip(noise(rng, 0.7, 0.7) - 2.6, 0, 1)  # darker fibers
    color = np.array([184, 143, 98])[None, None, :] * (light - 0.25 * specks)[:, :, None]
    Image.fromarray(np.clip(color, 0, 255).astype(np.uint8)).save(os.path.join(folder, 'cardboard_color.png'), optimize=True)

    height = 0.35 * flutes + 0.12 * fibers + 0.5 * noise(rng, 30, 30)
    dx = (np.roll(height, -1, 1) - np.roll(height, 1, 1)) / 2
    dy = (np.roll(height, -1, 0) - np.roll(height, 1, 0)) / 2
    normal = np.dstack([-0.35 * dx, 0.35 * dy, np.ones_like(dx)])
    normal /= np.linalg.norm(normal, axis=2, keepdims=True)
    Image.fromarray(np.round(127.5 + 127.5 * normal).astype(np.uint8)).save(os.path.join(folder, 'cardboard_normal.png'), optimize=True)


XML = '''<!-- A closed cardboard box: {x:g} x {y:g} x {z:g} m, {mass:g} kg -->
<mujoco model="{name}">
  <default>
    <default class="visual">
      <geom type="mesh" contype="0" conaffinity="0" group="2" mass="0"/>
    </default>
    <default class="collision">
      <geom group="3" rgba="0.5 0.6 0.8 0.3"/>
    </default>
  </default>

  <asset>
    <texture name="cardboard_color" type="2d" file="files/cardboard_color.png" colorspace="sRGB"/>
    <texture name="cardboard_normal" type="2d" file="files/cardboard_normal.png" colorspace="linear"/>
    <material name="cardboard" metallic="0" roughness="0.85">
      <layer role="rgb" texture="cardboard_color"/>
      <layer role="normal" texture="cardboard_normal"/>
    </material>
    <material name="tape" rgba="0.62 0.43 0.24 1" metallic="0" roughness="0.3"/>
    <material name="ink" rgba="0.12 0.09 0.07 1" metallic="0" roughness="0.8"/>
    <mesh name="{name}" file="files/{name}.obj" inertia="shell"/>
    <mesh name="{name}_tape" file="files/{name}_tape.obj" inertia="shell"/>
    <mesh name="{name}_ink" file="files/{name}_ink.obj" inertia="shell"/>
  </asset>

  <worldbody>
    <body name="object">
      <freejoint/>
      <geom class="visual" mesh="{name}" material="cardboard"/>
      <geom class="visual" mesh="{name}_tape" material="tape"/>
      <geom class="visual" mesh="{name}_ink" material="ink"/>
      <geom class="collision" type="box" size="{hx:g} {hy:g} {hz:g}" pos="0 0 {hz:g}" mass="{mass:g}"/>
    </body>
  </worldbody>
</mujoco>
'''


def main():
    folder = sys.argv[1]
    files = os.path.join(folder, 'files')
    textures(files)
    for kind, (size, mass) in BOXES.items():
        name = 'cardboard_box_' + kind
        body(size).save(os.path.join(files, name + '.obj'))
        width = min(0.05, 0.25 * size[1])
        strip(size, width, 0.0006, min(0.06, 0.3 * size[2])).save(os.path.join(files, name + '_tape.obj'))
        ink(size).save(os.path.join(files, name + '_ink.obj'))
        with open(os.path.join(folder, name + '.xml'), 'w') as out:
            out.write(XML.format(name=name, x=size[0], y=size[1], z=size[2], hx=size[0] / 2, hy=size[1] / 2, hz=size[2] / 2, mass=mass))


main()
