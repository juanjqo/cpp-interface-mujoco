"""
Turns what Cycles computed (.npy) into the images of the model, and the panorama into the light around the objects (.ktx).

    python3 light.py OUT [empty | warehouse]
"""
import os
import struct
import sys
import numpy as np
from PIL import Image

OUT = sys.argv[1]
EMPTY = 'empty' in sys.argv   # as in laboratory.py
WAREHOUSE = 'warehouse' in sys.argv   # the output of warehouse.py
load = lambda name: np.load(os.path.join(OUT, name + '.npy')).astype(np.float64)
rng = np.random.default_rng(0)


def srgb(x):
    x = np.clip(x, 0, 1)
    return np.where(x <= 0.0031308, 12.92*x, 1.055*x**(1/2.4) - 0.055)


def save(name, x, dither=0.0):
    x = x*255 + (rng.uniform(-0.5, 0.5, x.shape[:2] + (1,)*(x.ndim - 2))*dither if dither else 0)
    Image.fromarray(np.round(np.clip(x, 0, 255)).astype(np.uint8)).save(os.path.join(OUT, name + '.png'), optimize=True)


def denoise(x, radius=2, strength=0.10):
    """A bilateral filter, in the logarithm of the light: it keeps the edges of the sun and of the islands."""
    l = np.log(x.mean(-1) + 0.02)
    total, weights = np.zeros_like(x), np.zeros(x.shape[:2])
    for dy in range(-radius, radius + 1):
        for dx in range(-radius, radius + 1):
            y = np.roll(x, (dy, dx), (0, 1))
            w = np.exp(-(np.roll(l, (dy, dx), (0, 1)) - l)**2/(2*strength**2) - (dx*dx + dy*dy)/(2*(radius/1.5)**2))
            total += w[..., None]*y
            weights += w
    return total/weights[..., None]


# The materials divide them by what an image can hold: see the attribute emission of the materials
if WAREHOUSE:
    for name, passes in (('warehouse_shell', ((2, 0.10), (3, 0.05))), ('warehouse_goods', ((2, 0.10),))):
        image = load(name)
        for radius, strength in passes:
            image = denoise(image, radius, strength)
        save(name, srgb(image/1.6))
else:
    room = load('room_light')
    for radius, strength in ((2, 0.25), (4, 0.10), (5, 0.05)):
        room = denoise(room, radius, strength)
    save('room_light', srgb(room/1.6), 0.5)
if not EMPTY and not WAREHOUSE:
    amber = denoise(load('amber_light'), 1)
    red = amber[..., 0]
    amber[..., 1] = np.minimum(1.75*amber[..., 1], (0.36 + 0.20*np.clip(red, 0, 1))*red)   # golden, and brown in the shade
    amber = 0.72*amber**1.3
    save('amber_light', srgb(amber/1.25), 1)
    for name in ('marble_color', 'walnut_color'):
        save(name, srgb(load(name)))
    for name in ('hammered_normal', 'hide_normal'):
        save(name, load(name))

# ---------------------------------------------------------------------------------------------- The light around
panorama = load('panorama')
H, W = panorama.shape[:2]


def received(image):
    """The light that the floor receives (its irradiance), without shadows."""
    angle = (np.arange(H) + 0.5)/H*np.pi
    weight = np.maximum(np.cos(angle), 0)*np.sin(angle)*(np.pi/H)*(2*np.pi/W)
    return (image*weight[:, None, None]).sum((0, 1))


if WAREHOUSE:   # what is left out of the lamps comes from a light of the model, which makes shadows
    lamps = received(panorama)
    panorama = np.minimum(panorama, 40)
    print('The intensity of the light with shadows:', 52456*(lamps - received(panorama)), 'of', 52456*lamps)
panorama = np.minimum(panorama, 60)


def pyramid(image):
    out = [image]
    while out[-1].shape[0] > 4:
        i = out[-1]
        out.append((i[0::2, 0::2] + i[1::2, 0::2] + i[0::2, 1::2] + i[1::2, 1::2])/4)
    return out


MIPS = pyramid(panorama)


def sample(d, lod=0.0):
    """The light from the directions d (z up): the center of the panorama is x, and its left is y."""
    out = 0
    low = int(lod)
    for level, weight in ((low, 1 - (lod - low)), (low + 1, lod - low)):
        if weight == 0:
            continue
        image = MIPS[min(level, len(MIPS) - 1)]
        h, w = image.shape[:2]
        x = (0.5 - np.arctan2(d[..., 1], d[..., 0])/(2*np.pi))*w - 0.5
        y = np.arccos(np.clip(d[..., 2], -1, 1))/np.pi*h - 0.5
        x0, y0 = np.floor(x).astype(int), np.floor(y).astype(int)
        fx, fy = (x - x0)[..., None], (y - y0)[..., None]
        ya, yb = np.clip(y0, 0, h - 1), np.clip(y0 + 1, 0, h - 1)
        out = out + weight*((image[ya, x0 % w]*(1 - fx) + image[ya, (x0 + 1) % w]*fx)*(1 - fy)
                            + (image[yb, x0 % w]*(1 - fx) + image[yb, (x0 + 1) % w]*fx)*fy)
    return out


def cube(face, size):
    s = 2*(np.arange(size) + 0.5)/size - 1
    t, s = np.meshgrid(s, s, indexing='ij')
    o = np.ones_like(s)
    d = np.stack([(o, -t, -s), (-o, -t, s), (s, o, t), (s, -o, -t), (s, -t, o), (-s, -t, -o)][face], -1)
    return d/np.linalg.norm(d, axis=-1, keepdims=True)


to_world = lambda d: np.stack([d[..., 0], -d[..., 2], d[..., 1]], -1)   # Filament has y up


def reflection(d, roughness, samples):
    """The mean of the lobe GGX of a roughness, around the directions d."""
    if roughness == 0:
        return sample(to_world(d), max(0.0, np.log2(W/(4*SIZE))))
    alpha = roughness**2
    a = np.cross(np.where(np.abs(d[..., 1:2]) < 0.9, [[0, 1, 0]], [[1, 0, 0]]), d)
    a /= np.linalg.norm(a, axis=-1, keepdims=True)
    b = np.cross(d, a)
    total, weights = 0, 0
    for i in range(samples):
        u, angle = (i + 0.5)/samples, 2*np.pi*((i*0.61803399) % 1)
        cos2 = (1 - u)/(1 + (alpha**2 - 1)*u)
        cos, sin, z = np.sqrt(cos2), np.sqrt(1 - cos2), 2*cos2 - 1
        if z <= 0:
            continue
        density = alpha**2/(np.pi*(cos2*(alpha**2 - 1) + 1)**2)/4
        lod = max(0.0, 0.5*np.log2(1/(samples*density)/(4*np.pi/(W*H))) + 0.5)
        total = total + z*sample(to_world(2*cos*sin*np.cos(angle)*a + 2*cos*sin*np.sin(angle)*b + z*d), lod)
        weights += z
    return total/weights


def harmonics():
    out = np.zeros((9, 3))
    size = 64
    for face in range(6):
        d = cube(face, size)
        solid = 4/size**2*np.abs(d).max(-1)**3
        x, y, z = d[..., 0], d[..., 1], d[..., 2]
        basis = [np.ones_like(x), y, z, x, x*y, y*z, 3*z*z - 1, x*z, x*x - y*y]
        light = sample(to_world(d), 3)
        for i, scale in enumerate([1/4, 1/2, 1/2, 1/2, 15/16, 15/16, 5/64, 15/16, 15/64]):
            out[i] += scale/np.pi*((basis[i]*solid)[..., None]*light).sum((0, 1))
    return out


def pack(color):
    def small(v, bits):
        b = np.minimum(v, 60000).astype(np.float32).view(np.uint32)
        return np.where(v > 6.2e-5, (b - (112 << 23)) >> (23 - bits), 0).astype(np.uint32)
    return small(color[..., 0], 6) | small(color[..., 1], 6) << 11 | small(color[..., 2], 5) << 22


SIZE, LEVELS = 128 if WAREHOUSE else 256, 6
sh = harmonics()
entry = b'sh\0' + ''.join('%.6g %.6g %.6g\n' % tuple(c) for c in sh).encode() + b'\0'
length = len(entry)
entry += b'\0'*(-length % 4)
with open(os.path.join(OUT, 'warehouse.ktx' if WAREHOUSE else 'laboratory.ktx'), 'wb') as f:
    f.write(b'\xabKTX 11\xbb\r\n\x1a\n')
    f.write(struct.pack('<13I', 0x04030201, 0x8C3A, 1, 0x1907, 0x8C3A, 0x8C3A, SIZE, SIZE, 0, 0, 6, LEVELS, 4 + len(entry)))
    f.write(struct.pack('<I', length) + entry)
    for level in range(LEVELS):
        size = SIZE >> level
        roughness = 1 - np.sqrt(1 - level/(LEVELS - 1))
        f.write(struct.pack('<I', 4*size*size))
        for face in range(6):
            f.write(pack(reflection(cube(face, size), roughness, 48 << min(level, 3)).astype(np.float32)).tobytes())
print('The light that the floor receives, over pi:', sh[0] + sh[2]*0 + sh[1] - sh[6])

if EMPTY or WAREHOUSE:
    sys.exit()

# The shadows of the furniture on the floor: a veil over it, since the light around is the same everywhere
light = denoise(load('floor_light'), 3, 0.3).mean(-1)
print('floor light', np.percentile(light, [1, 25, 50, 75, 99]))
veil = 1 - np.clip(light/np.percentile(light, 85), 0.12, 1)
save('floor_shade', veil, 1)
