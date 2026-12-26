"""
Turns what Cycles computed (.npy) into the images of the model, and the panorama into the light around the objects (.ktx).

    python3 light.py OUT [empty | warehouse]
"""
import os
import sys
import numpy as np
from PIL import Image
from ktx import write_ktx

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


sh = write_ktx(os.path.join(OUT, 'warehouse.ktx' if WAREHOUSE else 'laboratory.ktx'), panorama, 128 if WAREHOUSE else 256)
print('The light that the floor receives, over pi:', sh[0] + sh[2]*0 + sh[1] - sh[6])

if EMPTY or WAREHOUSE:
    sys.exit()

# The shadows of the furniture on the floor: a veil over it, since the light around is the same everywhere
light = denoise(load('floor_light'), 3, 0.3).mean(-1)
print('floor light', np.percentile(light, [1, 25, 50, 75, 99]))
veil = 1 - np.clip(light/np.percentile(light, 85), 0.12, 1)
save('floor_shade', veil, 1)
