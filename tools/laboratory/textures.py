"""The maps of the materials of the laboratory, made with periodic noise: they repeat without seams."""
import os
import numpy as np


def noise(shape, scale, seed, power=1.0, stretch=(1.0, 1.0)):
    """Smooth periodic noise (mean 0, deviation 1): scale is the size of its details, in pixels, along (rows, columns)."""
    rng = np.random.default_rng(seed)
    f = np.fft.rfft2(rng.standard_normal(shape))
    y = np.fft.fftfreq(shape[0])[:, None]*scale*stretch[0]
    x = np.fft.rfftfreq(shape[1])[None, :]*scale*stretch[1]
    f *= np.exp(-2*(np.pi*np.hypot(x, y)*0.5)**2*power)
    f[0, 0] = 0
    n = np.fft.irfft2(f, shape)
    return n/n.std()


def fractal(shape, scale, seed, octaves=5, gain=0.5, stretch=(1.0, 1.0)):
    n = sum(gain**i*noise(shape, scale/2**i, seed + 17*i, stretch=stretch) for i in range(octaves))
    return n/n.std()


def cells(shape, count, seed, jitter=0.9):
    """Periodic cells: the distances to the nearest and the second nearest points, and the number of the nearest one."""
    rng = np.random.default_rng(seed)
    ny, nx = count
    py = rng.uniform(0.5 - jitter/2, 0.5 + jitter/2, (ny, nx))
    px = rng.uniform(0.5 - jitter/2, 0.5 + jitter/2, (ny, nx))
    y, x = np.meshgrid((np.arange(shape[0]) + 0.5)/shape[0]*ny, (np.arange(shape[1]) + 0.5)/shape[1]*nx, indexing='ij')
    cy, cx = y.astype(int), x.astype(int)
    f1, f2, index = np.full(shape, 9.0), np.full(shape, 9.0), np.zeros(shape, int)
    for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
            iy, ix = (cy + dy) % ny, (cx + dx) % nx
            d = np.hypot(cy + dy + py[iy, ix] - y, cx + dx + px[iy, ix] - x)
            near = d < f1
            f2 = np.where(near, f1, np.minimum(f2, d))
            index = np.where(near, iy*nx + ix, index)
            f1 = np.where(near, d, f1)
    return f1, f2, index


def smoothstep(a, b, x):
    t = np.clip((x - a)/(b - a), 0, 1)
    return t*t*(3 - 2*t)


def normal_map(height, meters_per_pixel):
    """OpenGL kind (green is up) from heights in meters."""
    dx = (np.roll(height, -1, 1) - np.roll(height, 1, 1))/(2*meters_per_pixel)
    dy = (np.roll(height, 1, 0) - np.roll(height, -1, 0))/(2*meters_per_pixel)
    n = np.stack([-dx, -dy, np.ones_like(dx)], -1)
    return n/np.linalg.norm(n, axis=-1, keepdims=True)*0.5 + 0.5


def mix(a, b, t):
    return np.asarray(a, float)*(1 - t[..., None]) + np.asarray(b, float)*t[..., None]


def concrete(n=2048):
    """Polished concrete, 3 x 3 m, with a saw-cut joint around it."""
    s = (n, n)
    cloud, stain, fine = fractal(s, 700, 1), fractal(s, 260, 2, 4), noise(s, 3, 3)
    tone = 0.60 + 0.030*cloud + 0.022*stain + 0.010*fine
    f1, _, index = cells(s, (330, 330), 4)   # the aggregate, about 9 mm
    size = np.random.default_rng(5).uniform(-0.25, 0.42, 330*330)[index]
    shade = np.random.default_rng(6).normal(0, 0.055, 330*330)[index]
    tone += shade*smoothstep(0.06, -0.06, f1 - size)
    pores = smoothstep(2.9, 3.6, noise(s, 5, 7))
    tone -= 0.10*pores
    warm = 0.5 + 0.25*np.clip(fractal(s, 500, 8), -2, 2)
    color = tone[..., None]*mix([0.985, 1.0, 1.01], [1.02, 1.0, 0.965], warm)
    rough = 0.30 + 0.045*fractal(s, 300, 9) + 0.03*cloud + 0.25*pores
    e = np.minimum(np.arange(n), n - 1 - np.arange(n))*3/n   # meters to the edge
    joint = np.maximum(smoothstep(0.0035, 0.0015, e)[None, :], smoothstep(0.0035, 0.0015, e)[:, None])
    color *= (1 - 0.72*joint)[..., None]
    rough = rough*(1 - joint) + 0.9*joint
    return {'concrete_color': color, 'concrete_roughness': rough}


def wood(shape, meters, seed, tones, planks, rows):
    """Planks along the columns: the color, the roughness and the heights."""
    h, w = shape
    y = (np.arange(h) + 0.5)/h*rows
    row = y.astype(int)
    color, height, rough = np.zeros((h, w, 3)), np.zeros(shape), np.zeros(shape)
    rng = np.random.default_rng(seed)
    v = (np.arange(h)/h*meters[0])[:, None]
    u = (np.arange(w)/w*meters[1])[None, :]
    px = meters[1]/w
    warp = noise(shape, 0.5/px, seed + 1, stretch=(0.25, 1))
    warp2 = noise(shape, 0.12/px, seed + 2, stretch=(0.18, 1))
    pore = noise(shape, 0.0016/px, seed + 3, stretch=(1, 22))
    fiber = noise(shape, 0.004/px, seed + 4, stretch=(1, 40))
    for r in range(rows):
        here = row == r
        length = 1.0/planks
        offset = rng.uniform(0, length)
        plank = np.floor((np.arange(w)/w + offset)/length).astype(int) % planks
        for p in range(planks):
            columns = plank == p
            where = np.ix_(here, columns)
            center, freq = rng.uniform(-0.25, 0.25), rng.uniform(70, 120)
            shift = rng.integers(0, w)
            wp, wp2 = np.roll(warp, shift, 1)[where], np.roll(warp2, shift, 1)[where]
            rings = np.hypot((v[here] - center) + 0.016*wp + 0.0025*wp2, 0.05 + 0.02*np.sin(3*u[:, columns] + rng.uniform(0, 6)))
            grain = 0.5 + 0.5*np.sin(2*np.pi*freq*rings + 0.4*wp2)
            grain = grain**2.2
            pr, fb = np.roll(pore, shift, 1)[where], np.roll(fiber, shift, 1)[where]
            holes = smoothstep(1.1, 2.3, pr)*(0.35 + 0.65*grain)
            tone = np.clip(0.42 + 0.24*grain + 0.07*fb + rng.uniform(-0.16, 0.16), 0, 1)
            c = mix(tones[0], tones[1], tone)*(1 - 0.30*holes)[..., None]
            color[where] = c*rng.uniform(0.92, 1.06)
            height[where] = -0.00018*holes + 0.00003*fb - 0.00006*grain
            rough[where] = 0.40 + 0.10*grain + 0.18*holes + 0.02*fb
        if planks > 1:
            ends = np.abs(np.diff(plank, prepend=plank[-1])) > 0
            for k in np.flatnonzero(ends):
                color[here, k] *= 0.5
                height[here, k] -= 0.0006
    edge = np.abs(y - np.round(y))*meters[0]/rows
    gap = smoothstep(0.0012, 0.0004, edge)[:, None]
    if rows > 1:
        color *= 1 - 0.55*gap[..., None]
        height -= 0.0006*gap
    return color, rough, height


def oak():
    m = (0.8, 2.0)
    s = (820, 2048)
    color, rough, height = wood(s, m, 20, ([0.86, 0.68, 0.47], [0.62, 0.41, 0.235]), 2, 8)
    return {'oak_color': color, 'oak_roughness': rough, 'oak_normal': normal_map(height, m[1]/s[1])}


def door():
    m = (0.5, 1.0)
    s = (512, 1024)
    color, rough, height = wood(s, m, 60, ([0.66, 0.34, 0.15], [0.40, 0.165, 0.065]), 1, 1)
    return {'door_color': color, 'door_roughness': rough*0.75, 'door_normal': normal_map(height, m[1]/s[1])}


def brushed(n=1024):
    """Brushed steel, 0.4 x 0.4 m, along the columns."""
    s = (n, n)
    lines = 0.7*noise(s, 2.0, 30, stretch=(1, 90)) + 0.5*noise(s, 5, 31, stretch=(1, 60))
    rough = 0.33 + 0.035*lines + 0.03*fractal(s, 300, 32)
    return {'brushed_roughness': rough, 'brushed_normal': normal_map(4.0e-6*lines, 0.4/n)}


def galvanized(n=1024):
    """The spangles of galvanized steel, 0.8 x 0.8 m."""
    s = (n, n)
    f1, f2, index = cells(s, (44, 44), 40)
    rng = np.random.default_rng(41)
    tone = rng.uniform(0.60, 0.80, 44*44)[index] + 0.02*fractal(s, 60, 42)
    rough = rng.uniform(0.30, 0.52, 44*44)[index] + 0.02*noise(s, 4, 43)
    return {'galvanized_color': tone[..., None]*np.array([0.985, 1.0, 1.02]), 'galvanized_roughness': rough}


def leather(n=512):
    """0.15 x 0.15 m."""
    s = (n, n)
    f1, f2, index = cells(s, (48, 48), 50)
    a = smoothstep(0.0, 0.34, f2 - f1)
    g1, g2, _ = cells(s, (15, 15), 51)
    b = smoothstep(0.0, 0.10, g2 - g1)
    height = 0.00016*a + 0.00010*b + 0.00005*noise(s, 5, 52)
    tone = np.clip(0.35 + 0.45*a*b + 0.09*fractal(s, 200, 53), 0, 1)
    return {'leather_color': mix([0.17, 0.075, 0.04], [0.40, 0.20, 0.115], tone),
            'leather_roughness': 0.62 - 0.17*a*b + 0.03*noise(s, 60, 54), 'leather_normal': normal_map(height, 0.15/n)}


def brick(shape=(512, 512)):
    """1 x 1 m: 14 courses of 4 bricks."""
    h, w = shape
    rows, columns = 14, 4
    s = shape
    wobble = 0.0012
    y, x = np.meshgrid((np.arange(h) + 0.5)/h, (np.arange(w) + 0.5)/w, indexing='ij')
    y = (y + wobble*noise(s, 40, 70)) % 1
    x = (x + wobble*noise(s, 40, 71)) % 1
    r = np.minimum((y*rows).astype(int), rows - 1)
    xs = (x*columns + 0.5*(r % 2)) % columns
    c = np.minimum(xs.astype(int), columns - 1)
    dy = np.minimum(y*rows - r, 1 - (y*rows - r))/rows
    dx = np.minimum(xs - c, 1 - (xs - c))/columns
    inside = smoothstep(0.0045, 0.0085, np.minimum(dx, dy) + 0.0010*noise(s, 7, 72))
    rng = np.random.default_rng(73)
    tone = np.clip(rng.uniform(0, 1, (rows, columns))[r, c] + 0.12*fractal(s, 60, 74), 0, 1)
    pits = smoothstep(1.3, 2.4, noise(s, 6, 75))
    body = mix([0.66, 0.30, 0.20], [0.42, 0.165, 0.115], tone)*(1 + 0.07*noise(s, 3, 76) - 0.35*pits)[..., None]
    mortar = np.array([0.68, 0.655, 0.61])*(1 + 0.05*noise(s, 3, 77))[..., None]
    height = inside*(0.006 + 0.0007*fractal(s, 40, 78) - 0.0016*pits) + 0.0004*noise(s, 5, 79)
    return {'brick_color': mortar*(1 - inside[..., None]) + body*inside[..., None],
            'brick_roughness': 0.88 + 0.03*noise(s, 8, 80), 'brick_normal': normal_map(height, 1.0/w)}


def save(folder, only=None):
    from PIL import Image
    for make in (concrete, oak, door, brushed, galvanized, leather, brick):
        if only and make.__name__ not in only:
            continue
        for name, image in make().items():
            pixels = np.round(np.clip(image, 0, 1)*255).astype(np.uint8)
            image = Image.fromarray(pixels)
            if name.endswith('_color'):   # 256 colors are enough for them, and the file is much smaller
                image = image.quantize(256, method=Image.Quantize.MEDIANCUT, dither=Image.Dither.NONE)
            image.save(os.path.join(folder, name + '.png'), optimize=True)


if __name__ == '__main__':
    import sys
    save(sys.argv[1], sys.argv[2:])
