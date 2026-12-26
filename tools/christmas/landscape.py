"""
Makes what is around the sled in the example christmas: the pines, the hills, the relief of the snow and the sky, with NumPy and Pillow, and
the model that places them (forest.xml).

    python3 landscape.py OUT
"""
import os
import sys
import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'laboratory'))
from ktx import write_ktx  # noqa: E402
from textures import fractal, noise, normal_map, smoothstep  # noqa: E402

OUT = sys.argv[1]
RADIUS = 6.0           # of the path of the sled, as in christmas.cpp
TREE = 3.6             # the height of the Christmas tree
TURN = -2.0            # of all the sky, about the vertical axis
MOON = np.array([np.cos(0.40)*np.cos(2.2 + TURN), np.cos(0.40)*np.sin(2.2 + TURN), np.sin(0.40)])   # where it is
rng = np.random.default_rng(24)


def write_obj(name, vertices, faces, uv=None):
    with open(os.path.join(OUT, name + '.obj'), 'w') as f:
        number = lambda x: ('%.4f' % x).rstrip('0').rstrip('.').replace('-0', '-0') or '0'
        f.writelines('v %s %s %s\n' % tuple(map(number, v)) for v in vertices)
        if uv is not None:
            f.writelines('vt %s %s\n' % tuple(map(number, t)) for t in uv)
            f.writelines('f %d/%d %d/%d %d/%d\n' % tuple(np.repeat(t, 2) + 1) for t in faces)
        else:
            f.writelines('f %d %d %d\n' % tuple(t + 1) for t in faces)
    print(name, len(faces), 'faces')


def unit(v):
    return v/np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-9)


def spikes(roots, tips, widths, flat=1.0):
    """Thin pyramids of three sides, from the roots to the tips."""
    d = unit(tips - roots)
    side = unit(np.cross(d, [0, 0, 1.0]) + 1e-6)
    up = np.cross(side, d)
    corners = [roots + widths[:, None]*(np.cos(a)*side + flat*np.sin(a)*up) for a in (-np.pi/6, np.pi/2, 7*np.pi/6)]
    v = np.stack(corners + [tips], 1).reshape(-1, 3)
    f = np.array([(0, 1, 3), (1, 2, 3), (2, 0, 3)])[None] + 4*np.arange(len(roots))[:, None, None]
    return v, f.reshape(-1, 3)


# ------------------------------------------------------------------------------------------------ The pines (1 m high)
def pine(name, whorls, branches, twigs, needles, snow, spread=0.27):
    """Whorls of branches that bend under the snow, with twigs at both sides, and needles in the twigs."""
    green, white, tips = [], [], []
    for w in range(whorls):
        s = (w + 0.3*rng.uniform())/whorls
        height = 0.10 + 0.86*s
        reach = spread*(1 - s)**0.80 + 0.030
        count = max(5, round(branches*(1 - 0.45*s)))
        for b in range(count):
            a = 2*np.pi*(b + 0.5*(w % 2) + 0.25*rng.normal())/count
            length = reach*rng.uniform(0.82, 1.10)
            out = np.array([np.cos(a), np.sin(a), 0])
            side = np.array([-np.sin(a), np.cos(a), 0])
            rise, bend = 0.10 + 0.75*s, rng.uniform(0.45, 0.70)*(1 - 0.6*s)
            curve = lambda u: np.array([0, 0, height]) + length*(u[..., None]*out + (rise*u - bend*u**1.7)[..., None]*np.array([0, 0, 1]))
            tips.append((curve(np.array(0.97)), s))
            u = np.repeat(np.linspace(0.12, 1.0, twigs), 2)
            u = np.clip(u + rng.normal(0, 0.02, u.shape), 0.05, 1)
            hand = np.tile([1, -1], twigs)
            forward = unit(curve(np.minimum(u + 0.05, 1.05)) - curve(u - 0.05))
            direction = unit(forward*0.75 + hand[:, None]*side*(0.95 - 0.55*u[:, None]) + rng.normal(0, 0.10, (len(u), 3)) - [0, 0, 0.10])
            size = length*(0.40*(1 - 0.72*u) + 0.10)*rng.uniform(0.85, 1.15, len(u))
            root = curve(u)
            for k in range(needles):   # around the twig, from its root to its end
                along = k/needles
                start = root + direction*(size*along*0.75)[:, None]
                turn = 0.0 if k == 0 else 0.34
                d = unit(direction + turn*rng.normal(0, 1, direction.shape))
                l = size*(1.0 if k == 0 else 0.55*(1.15 - 0.5*along))
                green.append((start, start + d*l[:, None], np.maximum(l*0.11, 0.0022), 0.6))
            keep = rng.uniform(size=len(u)) < snow
            lift = np.array([0, 0, 1.0])*0.0045
            white.append(((root + lift)[keep], (root + direction*size[:, None]*0.86 + lift*0.7)[keep], np.maximum(size*0.17, 0.004)[keep], 0.45))
            axis = np.linspace(0.25, 0.92, 4)
            white.append((curve(axis) + lift, curve(axis + 0.16) + lift, np.full(4, length*0.075), 0.5))
    # The top
    for parts, share in ((green, 1.0), (white, 0.5)):
        n = 9
        a = rng.uniform(0, 2*np.pi, n)
        root = np.stack([0*a, 0*a, rng.uniform(0.90, 0.965, n)], 1)
        end = root + np.stack([0.018*np.cos(a), 0.018*np.sin(a), np.full(n, 0.035)], 1)*share
        parts.append((root, end, np.full(n, 0.0045), 1.0))
    for kind, parts in (('', green), ('_snow', white)):
        v, f, n = [], [], 0
        for roots, ends, widths, flat in parts:
            a, b = spikes(roots, ends, widths, flat)
            v.append(a)
            f.append(b + n)
            n += len(a)
        write_obj(name + kind, np.concatenate(v), np.concatenate(f))
    return tips


tips = pine('pine_big', 21, 13, 8, 3, 0.50, 0.29)
pine('pine_1', 19, 10, 6, 2, 0.80)
pine('pine_2', 17, 9, 6, 2, 0.90, 0.23)
pine('pine_far', 13, 7, 4, 1, 0.9, 0.25)

a = 2*np.pi*np.arange(9)/9
trunk = np.concatenate([np.stack([r*np.cos(a), r*np.sin(a), np.full(9, z)], 1) for r, z in ((0.022, -0.03), (0.016, 0.03), (0.002, 0.95))])
write_obj('pine_trunk', trunk, [t for i in (0, 9) for k in range(9) for t in
                               (np.array([i + k, i + (k + 1) % 9, i + 9 + k]), np.array([i + (k + 1) % 9, i + 9 + (k + 1) % 9, i + 9 + k]))])


# ------------------------------------------------------------------------------------------------ The Christmas tree, in meters
def balls(name, centers, radius, n=10):
    theta, phi = np.pi*np.arange(n + 1)/n, 2*np.pi*np.arange(2*n)/(2*n)
    v = np.stack([np.outer(np.sin(theta), np.cos(phi)), np.outer(np.sin(theta), np.sin(phi)), np.outer(np.cos(theta), np.ones(2*n))], -1).reshape(-1, 3)
    f = []
    for i in range(n):
        for k in range(2*n):
            p, q = i*2*n + k, i*2*n + (k + 1) % (2*n)
            f += ([(p, p + 2*n, q + 2*n)] if i < n - 1 else []) + ([(p, q + 2*n, q)] if i > 0 else [])
    f = np.array(f)
    write_obj(name, np.concatenate([c + radius*v for c in centers]), np.concatenate([f + i*len(v) for i in range(len(centers))]))


places = [TREE*p for p, s in tips if s < 0.90]
rng.shuffle(places)
hang = lambda points, down: [p*[1.02, 1.02, 1] + 0.035*unit(p*[1, 1, 0]) - [0, 0, down] for p in points]
balls('balls_red', hang(places[:26], 0.055), 0.052)
balls('balls_gold', hang(places[26:50], 0.050), 0.046)
balls('balls_silver', hang(places[50:66], 0.045), 0.040)
points = []
for k in range(330):   # a string of lights around it
    s = ((k + 0.5)/330)**0.80
    turn = 2*np.pi*13*s
    r = TREE*(0.29*(1 - s)**0.80*0.86 + 0.018)*rng.uniform(0.80, 1.0)
    points.append((r*np.cos(turn), r*np.sin(turn), TREE*(0.085 + 0.87*s) + rng.normal(0, 0.02)))
balls('tree_lights', np.array(points), 0.016, 4)
angle = np.pi/2 + np.pi*np.arange(10)/5
rim = np.stack([np.where(np.arange(10) % 2 == 0, 0.17, 0.070)*np.cos(angle), 0*angle, np.where(np.arange(10) % 2 == 0, 0.17, 0.070)*np.sin(angle)], 1)
star = np.concatenate([rim, [(0, 0.045, 0), (0, -0.045, 0)]])
write_obj('star', star + [0, 0, TREE + 0.10], np.array([t for k in range(10) for t in ((k, 10, (k + 1) % 10), (k, (k + 1) % 10, 11))]))


# ------------------------------------------------------------------------------------------------ The hills
def ground(x, y):
    """The height of the snow: almost flat where the sled goes, just over the floor of the physics."""
    r, t = np.hypot(x, y), np.arctan2(y, x)
    hills = 1.6 + 0.9*np.sin(3*t + 0.6) + 0.6*np.sin(5*t + 2.1) + 0.35*np.sin(11*t + 0.13*r) + 0.25*np.sin(0.9*x + 0.4*y)
    far = smoothstep(9.0, 34.0, r)*(hills*1.7 + 1.3) + smoothstep(8.2, 12.0, r)*0.28*(1.2 + np.sin(9*t + 0.8*r)*0.6 + 0.4*np.sin(0.8*y - 1.3*x))
    near = 0.16*(1 - smoothstep(0.3, 2.8, r))
    return far + near + 0.004 + 0.002*np.sin(2.1*x + 0.7*y)*np.sin(1.7*y - 0.4*x)


def rings(name, radii, count):
    t = 2*np.pi*np.arange(count)/count
    x, y = np.outer(radii, np.cos(t)).ravel(), np.outer(radii, np.sin(t)).ravel()
    f = []
    for i in range(len(radii) - 1):
        for k in range(count):
            a, b = i*count + k, i*count + (k + 1) % count
            f += [(a, a + count, b + count), (a, b + count, b)]
    write_obj(name, np.stack([x, y, ground(x, y)], 1), np.array(f), np.stack([x, y], 1)/4)


rings('snow', np.concatenate([[0.02], np.arange(0.4, 8.3, 0.4), 8.3*(62/8.3)**(np.arange(1, 40)/39)]), 160)

n = 1024
relief = 0.0085*fractal((n, n), 260, 3, 4, 0.45, (1.0, 0.55)) + 0.0022*noise((n, n), 34, 5) + 0.00042*noise((n, n), 5, 9)
Image.fromarray(np.round(normal_map(relief, 4/n)*255).astype(np.uint8)).save(os.path.join(OUT, 'snow_normal.png'), optimize=True)
fur = np.clip(0.0016*noise((256, 256), 9, 11, stretch=(1.0, 7.0)) + 0.0005*noise((256, 256), 3, 12, stretch=(1, 4)), -0.004, 0.004)
Image.fromarray(np.round(normal_map(fur, 0.16/256)*255).astype(np.uint8)).save(os.path.join(OUT, 'fur_normal.png'), optimize=True)
yy, xx = np.meshgrid(np.arange(256), np.arange(256), indexing='ij')
cloth = 0.00022*(np.sin(2*np.pi*xx/8) + np.sin(2*np.pi*yy/8)) + 0.0001*noise((256, 256), 4, 13)
Image.fromarray(np.round(normal_map(cloth, 0.06/256)*255).astype(np.uint8)).save(os.path.join(OUT, 'cloth_normal.png'), optimize=True)


# ------------------------------------------------------------------------------------------------ The sky, after the sunset
stars = unit(rng.normal(size=(2600, 3)))
stars = stars[stars[:, 2] > 0.02]
strength = 0.10 + 0.9*rng.uniform(size=len(stars))**7
tint = np.stack([1 + 0*strength, 0.95 + 0*strength, 0.9 + 0.3*rng.uniform(size=len(stars))], 1)


def sky(d):
    """The color (linear) towards the directions d."""
    z = np.clip(d[..., 2:3], 0, 1)
    t = np.arctan2(d[..., 1:2], d[..., 0:1]) - TURN
    color = np.array([0.007, 0.020, 0.075]) + np.array([0.060, 0.125, 0.255])*np.exp(-z/0.20)
    west = np.clip(np.cos(t + 1.1), 0, 1)**2
    color = color + west*(np.array([0.60, 0.21, 0.075])*np.exp(-z/0.055) + np.array([0.16, 0.055, 0.10])*np.exp(-z/0.17))
    # The aurora: curtains, whose lower side is sharp
    for phase, base, height, power in ((0.0, 0.17, 0.16, 0.115), (1.7, 0.28, 0.20, 0.075)):
        fold = base + 0.045*np.sin(3*t + phase) + 0.028*np.sin(6*t + 2.2*phase + 0.7) + 0.010*np.sin(17*t + phase)
        above = z - fold
        shape = np.where(above > 0, np.exp(-np.maximum(above, 0)/height*1.6), np.exp(-(above/0.016)**2))
        rays = 0.62 + 0.24*np.sin(43*t + 6*np.sin(3*t + phase)) + 0.14*np.sin(97*t + phase)
        place = np.clip(np.cos(0.8*(np.mod(t - 2.0 + np.pi, 2*np.pi) - np.pi)), 0, 1)**2
        green = np.array([0.10, 1.0, 0.45]) + np.array([0.55, -0.55, 0.50])*np.clip(np.maximum(above, 0)/height*0.9, 0, 1)
        color = color + power*shape*rays*place*green
    m = (d*MOON).sum(-1, keepdims=True)
    angle = np.arccos(np.clip(m, -1, 1))
    return color + np.array([0.75, 0.82, 1.0])*(0.22*np.exp(-angle/0.055) + 0.05*np.exp(-angle/0.25)), angle


def face(name, size):
    """A side of the sky box (the names of DQ_MujocoSceneBuilder::set_sky())."""
    s = 2*(np.arange(size) + 0.5)/size - 1
    v, u = np.meshgrid(-s, s, indexing='ij')   # up, and to the right, as seen from the center
    o = np.ones_like(u)
    d = unit(np.stack({'front': (-u, -o, v), 'back': (u, o, v), 'right': (-o, u, v), 'left': (o, -u, v), 'up': (-u, v, o),
                       'down': (-u, -v, -o)}[name], -1))
    color, angle = sky(d)
    # The stars: only the pixels around each one
    right, down, axis = (unit(a) for a in (d[size//2, -1] - d[size//2, 0], d[-1, size//2] - d[0, size//2], d[size//2, size//2]))
    for p, k, c in zip(stars, strength, tint):
        if p @ axis < 0.5:
            continue
        x, y = (int((p @ a/(p @ axis) + 1)/2*size) for a in (right, down))
        q = (slice(max(0, y - 6), max(0, y + 7)), slice(max(0, x - 6), max(0, x + 7)))
        color[q] += (0.85*k*c)*np.exp(-((d[q] - p)**2).sum(-1, keepdims=True)/(2*(0.0010 + 0.0006*k)**2))
    disc = 1 - smoothstep(0.0195, 0.0215, angle)
    marks = 0.86 + 0.14*np.sin(170*d[..., 0:1] + 2.0)*np.sin(150*d[..., 2:3] + 1.0)
    color = color*(1 - disc) + disc*marks*np.array([0.98, 0.97, 0.92])
    color = np.where(d[..., 2:3] < 0, sky(unit(d*[1, 1, 0] + [0, 0, 1e-4]))[0], color)
    color = np.clip(color, 0, 1)
    color = np.where(color <= 0.0031308, 12.92*color, 1.055*color**(1/2.4) - 0.055)
    Image.fromarray(np.round(color*255).astype(np.uint8)).save(os.path.join(OUT, 'sky_' + name + '.png'), optimize=True)


for name in ('front', 'back', 'right', 'left', 'up', 'down'):
    face(name, 1024)

h, w = 256, 512
theta, phi = np.meshgrid((np.arange(h) + 0.5)/h*np.pi, np.pi - (np.arange(w) + 0.5)/w*2*np.pi, indexing='ij')
d = np.stack([np.sin(theta)*np.cos(phi), np.sin(theta)*np.sin(phi), np.cos(theta)], -1)
panorama = sky(d)[0] + np.array([0.02, 0.03, 0.05])
panorama = np.where(d[..., 2:3] < 0, np.array([0.13, 0.17, 0.26]), panorama)   # the snow
print('light around:', write_ktx(os.path.join(OUT, 'night.ktx'), panorama, 128)[0])


# ------------------------------------------------------------------------------------------------ The model
xml = open(os.path.join(HERE, 'forest_template.xml')).read()
meshes, geoms = set(), []
number = 0
for k in range(74):
    near = k < 30
    t = 2*np.pi*(k + 0.7*rng.uniform())/30 if near else 2*np.pi*(k + 0.8*rng.uniform())/44
    r = RADIUS + (5.2 + 6.5*rng.uniform() if near else 14 + 22*rng.uniform())
    x, y = r*np.cos(t), r*np.sin(t)
    kind = rng.choice(['pine_1', 'pine_2']) if near else 'pine_far'
    size = float(rng.choice([2.2, 3.0, 3.9] if near else [3.5, 5.0]))
    turn = rng.uniform(0, 2*np.pi)
    place = 'pos="%.2f %.2f %.2f" quat="%.4f 0 0 %.4f"' % (x, y, ground(x, y) - 0.03*size, np.cos(turn/2), np.sin(turn/2))
    for part, material in ((kind, 'pine'), (kind + '_snow', 'snow_soft'), ('pine_trunk', 'bark')):
        mesh = '%s_%d' % (part, round(10*size))
        meshes.add('<mesh name="%s" file="%s.msh" scale="%g %g %g" inertia="shell"/>' % (mesh, part, size, size, size))
        geoms.append('<geom mesh="%s" material="%s" %s/>' % (mesh, material, place))
xml = xml.replace('MOON_POS', '%.3f %.3f %.3f' % tuple(10*MOON)).replace('MOON_DIR', '%.4f %.4f %.4f' % tuple(-MOON))
xml = xml.replace('<!-- meshes -->', '\n    '.join(sorted(meshes))).replace('<!-- trees -->', '\n      '.join(geoms))
open(os.path.join(OUT, 'forest.xml'), 'w').write(xml)
