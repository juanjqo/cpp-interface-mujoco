#!/usr/bin/env python3
"""
SPDX-License-Identifier: LGPL-3.0-or-later
Copyright (C) 2025-2026 Juan Jose Quiroz Omana

Makes the images of the examples sun_earth_moon and solar_system with NumPy and Pillow, without files of others: the Sun, the planets,
the Moon and the stars, and the mesh of the rings of Saturn. The coasts of the Earth are drawn by hand, and roughly.

    python3 solar_system.py ../../examples/models/solar_system_scene
"""
import os
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

OUT = sys.argv[1] if len(sys.argv) > 1 else '.'
os.makedirs(OUT, exist_ok=True)
rng = np.random.default_rng(9)

# The coasts: longitude and latitude, in degrees
LAND = {
    'north_america': [(-166, 68), (-156, 71), (-140, 70), (-128, 70), (-115, 68), (-108, 68), (-96, 68), (-94, 72), (-86, 69),
                      (-82, 67), (-87, 64), (-94, 60), (-92, 57), (-82, 55), (-80, 51), (-79, 55), (-77, 60), (-73, 62), (-68, 58),
                      (-62, 57), (-56, 52), (-65, 49), (-61, 46), (-66, 44), (-70, 43), (-74, 40), (-76, 35), (-81, 31), (-80, 25),
                      (-82, 28), (-84, 30), (-90, 29), (-97, 27), (-97, 21), (-94, 18), (-91, 19), (-87, 21), (-88, 16), (-83, 15),
                      (-83, 10), (-79, 9), (-81, 8), (-86, 11), (-92, 14), (-97, 16), (-105, 20), (-109, 25), (-113, 31), (-115, 30),
                      (-110, 23), (-115, 28), (-117, 33), (-121, 35), (-124, 40), (-124, 48), (-130, 54), (-138, 59), (-150, 60),
                      (-158, 56), (-163, 55), (-157, 59), (-165, 62)],
    'arctic_islands': [(-120, 72), (-105, 73), (-95, 75), (-85, 74), (-78, 72), (-68, 67), (-64, 63), (-72, 64), (-80, 70), (-90, 73),
                       (-100, 71), (-115, 70)],
    'ellesmere': [(-90, 77), (-80, 77), (-65, 82), (-80, 83), (-92, 81)],
    'greenland': [(-73, 78), (-58, 76), (-54, 70), (-50, 64), (-43, 60), (-40, 65), (-24, 70), (-19, 76), (-14, 81), (-32, 83),
                  (-60, 82)],
    'cuba': [(-85, 22), (-80, 23), (-75, 20), (-78, 20), (-82, 22)],
    'hispaniola': [(-74, 20), (-69, 20), (-69, 18), (-74, 18)],
    'south_america': [(-77, 8), (-72, 12), (-62, 10), (-52, 5), (-50, 0), (-44, -3), (-37, -5), (-35, -8), (-39, -13), (-39, -18),
                      (-42, -23), (-48, -26), (-52, -33), (-57, -35), (-57, -38), (-62, -39), (-65, -43), (-66, -47), (-69, -51),
                      (-66, -55), (-72, -54), (-75, -50), (-73, -42), (-73, -37), (-71, -30), (-70, -20), (-76, -14), (-81, -6),
                      (-80, 0), (-77, 4)],
    'africa': [(-6, 35), (-10, 31), (-13, 27), (-17, 21), (-17, 14), (-13, 9), (-8, 4), (2, 6), (8, 4), (10, 1), (9, -1), (13, -6),
               (12, -16), (15, -27), (18, -34), (25, -34), (32, -28), (35, -22), (40, -15), (39, -6), (43, 0), (51, 11), (43, 12),
               (37, 19), (33, 29), (30, 31), (20, 32), (19, 30), (11, 34), (10, 37), (0, 36)],
    'madagascar': [(44, -25), (47, -25), (50, -15), (49, -12), (44, -17)],
    'eurasia': [(-9, 43), (-9, 37), (-5, 36), (0, 39), (3, 42), (9, 44), (12, 42), (16, 38), (18, 40), (13, 45), (19, 42), (22, 37),
                (24, 40), (27, 37), (36, 36), (35, 32), (33, 30), (35, 28), (39, 21), (43, 13), (52, 16), (59, 22), (56, 26), (50, 27),
                (48, 30), (54, 27), (61, 25), (67, 25), (72, 21), (73, 16), (77, 8), (80, 13), (87, 21), (91, 22), (94, 17), (98, 15),
                (99, 9), (103, 2), (104, 2), (101, 7), (100, 13), (105, 9), (109, 12), (106, 20), (113, 22), (121, 28), (121, 32),
                (119, 36), (122, 40), (126, 38), (127, 35), (129, 37), (128, 40), (135, 44), (141, 52), (137, 54), (150, 59),
                (156, 57), (157, 51), (163, 57), (164, 61), (175, 62), (180, 65), (180, 69), (160, 70), (140, 72), (128, 73),
                (113, 74), (104, 77), (90, 75), (80, 72), (72, 72), (68, 68), (55, 68), (44, 67), (40, 66), (41, 68), (28, 71),
                (15, 68), (10, 63), (5, 61), (7, 58), (11, 59), (13, 56), (17, 59), (18, 62), (22, 66), (25, 65), (22, 61), (28, 60),
                (22, 57), (20, 54), (11, 54), (10, 57), (8, 56), (8, 53), (4, 52), (-1, 49), (-4, 48), (-1, 46), (-2, 43)],
    'britain': [(-5, 50), (1, 51), (2, 53), (-2, 56), (-3, 58), (-6, 57), (-3, 54), (-5, 52)],
    'ireland': [(-10, 52), (-6, 52), (-6, 55), (-9, 54)],
    'iceland': [(-24, 65), (-18, 63), (-14, 65), (-16, 66), (-22, 66)],
    'novaya_zemlya': [(52, 71), (57, 71), (68, 76), (62, 76)],
    'japan': [(130, 32), (135, 34), (140, 35), (142, 40), (145, 43), (141, 45), (140, 41), (137, 37), (131, 34)],
    'sri_lanka': [(80, 6), (82, 7), (80, 10)],
    'taiwan': [(120, 22), (122, 25), (121, 25)],
    'sumatra': [(95, 5), (104, -2), (106, -6), (102, -4), (97, 1)],
    'java': [(105, -6), (114, -7), (115, -9), (106, -7)],
    'borneo': [(109, 1), (113, 3), (117, 7), (119, 5), (116, -4), (111, -3)],
    'sulawesi': [(119, -5), (120, 1), (125, 1), (121, -1), (123, -5)],
    'philippines': [(120, 18), (122, 18), (124, 12), (126, 6), (122, 7), (121, 13)],
    'new_guinea': [(131, -1), (141, -3), (147, -6), (150, -10), (143, -9), (138, -8), (133, -4)],
    'australia': [(114, -22), (122, -18), (130, -12), (137, -12), (140, -17), (142, -11), (146, -19), (153, -26), (150, -37),
                  (144, -38), (138, -35), (131, -31), (118, -35), (115, -34)],
    'tasmania': [(145, -41), (148, -41), (147, -43)],
    'new_zealand_n': [(173, -35), (178, -38), (175, -41), (174, -39)],
    'new_zealand_s': [(173, -41), (174, -42), (169, -47), (167, -46)],
    'antarctica': [(-180, -78), (-160, -78), (-140, -75), (-110, -74), (-80, -73), (-68, -67), (-58, -63), (-62, -73), (-50, -78),
                   (-30, -77), (-10, -71), (20, -70), (50, -67), (80, -68), (110, -66), (140, -67), (170, -71), (165, -78), (180, -78),
                   (180, -90), (-180, -90)],
}
WATER = {
    'black_sea': [(28, 42), (32, 41), (41, 41), (38, 44), (33, 46), (30, 46)],
    'caspian': [(47, 45), (52, 46), (54, 41), (53, 37), (49, 38), (50, 41)],
    'great_lakes': [(-92, 47), (-85, 48), (-80, 45), (-79, 43), (-83, 42), (-83, 45), (-87, 42), (-87, 46)],
    'victoria': [(32, 0), (34, 0), (33, -3)],
    'baikal': [(104, 51), (109, 54), (109, 56), (107, 53)],
}


def directions(h, w):
    """The unit vectors of the pixels of a map of the whole sphere: the center is towards +x, and the east is at the right.
    (MuJoCo puts the center of the image towards -x of the sphere.)"""
    lat = np.pi*(0.5 - (np.arange(h) + 0.5)/h)
    lon = 2*np.pi*((np.arange(w) + 0.5)/w - 0.5)
    lon, lat = np.meshgrid(lon, lat)
    return np.stack([np.cos(lat)*np.cos(lon), np.cos(lat)*np.sin(lon), np.sin(lat)], -1), np.degrees(lat), np.degrees(lon)


def noise(p, frequency, octaves, gain=0.5):
    """Smooth noise in the points p of the space, so it has no seams on a sphere. About -1 to 1."""
    total, size, amplitude = 0, 0, 1.0
    for _ in range(octaves):
        q = p*frequency + 37.0
        c = np.floor(q).astype(int)
        t = q - c
        t = t*t*(3 - 2*t)
        value = 0
        for i in range(8):
            corner = np.array([i & 1, i >> 1 & 1, i >> 2 & 1])
            weight = np.prod(np.where(corner, t, 1 - t), -1)
            value = value + weight*table[tuple(np.moveaxis((c + corner) % 64, -1, 0))]
        total, size = total + amplitude*value, size + amplitude
        frequency, amplitude = 2.03*frequency, gain*amplitude
    return total/size


table = rng.uniform(-1, 1, (64, 64, 64))


def step(a, b, x):
    t = np.clip((x - a)/(b - a), 0, 1)
    return t*t*(3 - 2*t)


def mix(a, b, t):
    return a + (np.asarray(b) - a)*t[..., None]


def save(name, color):
    Image.fromarray(np.round(np.clip(color, 0, 1)*255).astype(np.uint8)).save(os.path.join(OUT, name + '.png'), optimize=True)


def earth(h=1024):
    w = 2*h
    p, lat, lon = directions(h, w)
    mask = Image.new('L', (w, h), 0)
    draw = ImageDraw.Draw(mask)
    for shapes, value in ((LAND, 255), (WATER, 0)):
        for points in shapes.values():
            draw.polygon([((x + 180)/360*w, (90 - y)/180*h) for x, y in points], fill=value)
    # The straight lines become coasts: blurred, and cut at a level that changes with some noise
    height = np.asarray(mask.filter(ImageFilter.GaussianBlur(h/170)), float)/255
    height = height + 0.33*noise(p, 9, 6, 0.6)
    land = step(0.47, 0.53, height)
    detail = noise(p, 7, 7, 0.6)

    sea = mix(np.full(p.shape, (0.010, 0.050, 0.150)), (0.030, 0.165, 0.270), step(0.15, 0.50, height)*0.8)
    green, sand, forest = np.array([0.135, 0.205, 0.065]), np.array([0.62, 0.48, 0.28]), np.array([0.045, 0.125, 0.045])
    # The deserts are around 25 degrees, not in the east of the continents. The jungle is at the equator
    a = np.abs(lat + 4*detail)
    dry = np.exp(-((a - 24)/8.5)**2)
    dry *= 1 - 0.85*step(95, 110, lon)*(lat > 0) - 0.8*step(-100, -92, lon)*(1 - step(-32, -22, lon))*(lat > 0)
    dry *= 1 - 0.8*step(-66, -60, lon)*(1 - step(-20, -10, lon))*(lat < 0)
    inner_asia = np.exp(-((lat - 42)/7)**2)*step(50, 60, lon)*(1 - step(108, 118, lon))
    dry = np.clip(dry*1.25 + 0.9*inner_asia + 0.35*detail, 0, 1)
    ground = mix(np.full(p.shape, green), forest, np.exp(-(a/11)**2)*0.9)
    ground = mix(ground, (0.115, 0.165, 0.080), step(48, 60, a)*0.9)
    ground = mix(ground, sand, dry)
    ground = ground*(1 + 0.35*detail[..., None])
    color = mix(sea, ground, land)
    # The ice: Antarctica, Greenland, the Arctic ocean and the north of the continents
    greenland = (lon > -75) & (lon < -12) & (lat > 60)
    ice = np.maximum(step(70, 78, lat + 5*detail), step(62, 67, -lat + 3*detail))
    ice = np.maximum(ice, land*greenland)
    ice = np.maximum(ice, land*step(64, 74, lat + 9*detail)*0.8)
    color = mix(color, (0.83, 0.87, 0.91), ice)
    # The clouds: bands, stretched along the parallels and twisted by other noise
    twist = np.stack([noise(p + k, 3, 3) for k in (0, 5, 9)], -1)
    clouds = noise((p + 0.16*twist)*[1, 1, 2.1], 4.5, 7, 0.58)
    bands = 0.10*np.cos(np.radians(lat*6)) + 0.10*step(35, 60, np.abs(lat))
    color = mix(color, (0.93, 0.94, 0.96), 0.88*step(0.02, 0.42, clouds + bands - 0.02))
    save('earth', color**(1/2.2))


def moon(h=512):
    p, lat, lon = directions(h, 2*h)
    # The face that looks at the Earth, at the center, has the seas
    seas = step(-0.05, 0.30, noise(p + 3, 2.1, 5) + 0.42*p[..., 0] + 0.10*p[..., 2] - 0.18)
    color = 0.34 + 0.10*noise(p, 12, 6, 0.65)
    color = color*(1 - 0.52*seas)
    # The craters: a dark floor, a bright edge and, in a few young ones, rays
    for k in range(900):
        c = rng.normal(size=3)
        c /= np.linalg.norm(c)
        size = 0.010 + 0.10*rng.uniform()**7
        d = np.arccos(np.clip(p @ c, -1, 1))/size
        depth = 0.10 + 0.14*rng.uniform()
        color = color*(1 - depth*(d < 0.9) + depth*1.3*np.exp(-((d - 1.0)/0.16)**2))
    for x, y, size in ((-11, -43, 0.024), (-20, 10, 0.022), (-38, 8, 0.012), (61, 16, 0.010)):
        c = np.array([np.cos(np.radians(y))*np.cos(np.radians(x)), np.cos(np.radians(y))*np.sin(np.radians(x)), np.sin(np.radians(y))])
        d = np.arccos(np.clip(p @ c, -1, 1))/size
        east = np.cross([0, 0, 1], c)
        angle = np.arctan2(p @ np.cross(c, east), p @ east)
        rays = np.clip(np.sin(7*angle + y) + 0.6*np.sin(17*angle), 0, 2)
        color = color + 0.20*np.exp(-d/2.0) + 0.085*rays*np.exp(-d/11)
    save('moon', np.clip(1.75*color, 0, 1)[..., None]*np.array([1.0, 0.98, 0.94]))


def sun(h=512):
    p, lat, lon = directions(h, 2*h)
    grains = noise(p, 26, 4, 0.7)
    twist = np.stack([noise(p + k, 4, 4) for k in (0, 5, 9)], -1)
    plasma = noise(p + 0.18*twist, 6, 6, 0.62)
    heat = np.clip(0.62 + 0.42*plasma + 0.24*grains, 0, 1)
    for _ in range(9):  # the spots, near the equator
        y, x = np.radians(rng.choice([-1, 1])*rng.uniform(8, 30)), rng.uniform(0, 2*np.pi)
        c = np.array([np.cos(y)*np.cos(x), np.cos(y)*np.sin(x), np.sin(y)])
        d = np.arccos(np.clip(p @ c, -1, 1))/(0.02 + 0.03*rng.uniform())*(1 + 0.3*plasma)
        heat = heat*(1 - 0.65*np.exp(-d**2))
    color = np.stack([0.55 + 0.45*step(0.05, 0.5, heat), 0.10 + 0.72*heat**1.3, 0.02 + 0.33*heat**2.6], -1)
    save('sun', color)


def stars(size=1024):
    """The six sides of the sky, with the names of DQ_MujocoSceneBuilder::set_sky()."""
    count = 9000
    pole = np.array([0.45, -0.30, 0.84])  # of the plane of the Milky Way, where there are more stars
    pole /= np.linalg.norm(pole)
    p = rng.normal(size=(3*count, 3))
    p /= np.linalg.norm(p, axis=1, keepdims=True)
    p = p[rng.uniform(size=len(p)) < 0.22 + 0.78*np.exp(-((p @ pole)/0.20)**2)][:count]
    light = 0.10 + 0.95*rng.uniform(size=len(p))**9
    heat = rng.uniform(size=(len(p), 1))
    tint = np.where(heat < 0.5, [1, 0.86, 0.70] + (np.ones(3) - [1, 0.86, 0.70])*2*heat, 1 + ([0.72, 0.84, 1] - np.ones(3))*(2*heat - 1))
    s = 2*(np.arange(size) + 0.5)/size - 1
    v, u = np.meshgrid(-s, s, indexing='ij')   # up, and to the right, as seen from the center
    o = np.ones_like(u)
    for name, d in {'front': (-u, -o, v), 'back': (u, o, v), 'right': (-o, u, v), 'left': (o, -u, v), 'up': (-u, v, o),
                    'down': (-u, -v, -o)}.items():
        d = np.stack(d, -1)
        d /= np.linalg.norm(d, axis=-1, keepdims=True)
        right, down, axis = (a/np.linalg.norm(a) for a in (d[size//2, -1] - d[size//2, 0], d[-1, size//2] - d[0, size//2],
                                                           d[size//2, size//2]))
        band = np.exp(-((d @ pole)/0.17)**2)*np.clip(0.55 + 0.75*noise(d, 5, 5, 0.6), 0, 1)
        color = band[..., None]*np.array([0.020, 0.021, 0.030])
        for q, k, c in zip(p, light, tint):
            if q @ axis < 0.5:
                continue
            x, y = (int((q @ a/(q @ axis) + 1)/2*size) for a in (right, down))
            place = (slice(max(0, y - 4), max(0, y + 5)), slice(max(0, x - 4), max(0, x + 5)))
            color[place] += k*c*np.exp(-((d[place] - q)**2).sum(-1, keepdims=True)/(2*(0.0009 + 0.0006*k)**2))
        save('sky_' + name, np.clip(color, 0, 1)**(1/2.2))


def craters(p, color, count, largest):
    """Many small ones and a few large ones: a dark floor and a bright edge."""
    for _ in range(count):
        c = rng.normal(size=3)
        c /= np.linalg.norm(c)
        d = np.arccos(np.clip(p @ c, -1, 1))/(0.010 + largest*rng.uniform()**6)
        depth = 0.08 + 0.12*rng.uniform()
        color = color*(1 - depth*(d < 0.9) + depth*1.3*np.exp(-((d - 1.0)/0.16)**2))
    return color


def mercury(h=384):
    p, _, _ = directions(h, 2*h)
    color = craters(p, 0.52 + 0.22*noise(p, 3, 7, 0.65), 700, 0.12)
    save('mercury', color[..., None]*np.array([1.0, 0.92, 0.83]))


def venus(h=384):
    """Its clouds, which hide the ground."""
    p, lat, _ = directions(h, 2*h)
    twist = np.stack([noise(p + k, 2, 3) for k in (0, 5, 9)], -1)
    # They are like a V: later in the equator
    clouds = noise((p + 0.25*twist)*[1, 1, 3.5] + 0.6*np.abs(p[..., 2:]), 2.5, 6, 0.55)
    save('venus', mix(np.full(p.shape, (0.80, 0.60, 0.34)), (0.98, 0.90, 0.70), step(-0.40, 0.40, clouds)))


def mars(h=384):
    p, lat, _ = directions(h, 2*h)
    detail = noise(p, 5, 7, 0.62)
    dark = step(0.02, 0.28, noise(p + 7, 2.0, 6, 0.55) - 0.10*np.abs(lat + 10)/40)
    color = mix(np.full(p.shape, (0.76, 0.40, 0.21)), (0.36, 0.20, 0.14), 0.85*dark)*(1 + 0.30*detail[..., None])
    color = craters(p, color.mean(-1), 250, 0.05)[..., None]*color/color.mean(-1, keepdims=True)
    ice = np.maximum(step(79, 82, lat + 6*detail), step(83, 86, -lat + 6*detail))
    save('mars', mix(color, (0.95, 0.94, 0.92), ice))


def bands(name, levels, turbulence, spot=None, h=384):
    """A planet of gas: colors at some latitudes, mixed by the wind."""
    p, lat, lon = directions(h, 2*h)
    twist = np.stack([noise(p*[1, 1, 3] + k, 6, 5, 0.6) for k in (0, 5)], -1)
    where = lat + turbulence*(twist[..., 0] + 0.5*noise(p*[1, 1, 7], 9, 5, 0.6))
    if spot:  # the clouds go around it
        x, y, a, b, spot_color = spot
        d = np.hypot((lon - x)/a, (lat - y)/b)
        where = where + 9*np.sign(lat - y)*np.exp(-(d/1.6)**2)*(d > 0.2)
    latitudes = [level[0] for level in levels]
    color = np.stack([np.interp(where, latitudes, [level[1][k] for level in levels]) for k in range(3)], -1)
    color = color*(1 + 0.012*turbulence*twist[..., 1:])
    if spot:
        color = mix(color, (0.93, 0.86, 0.76), 0.8*np.exp(-((d - 1.15)/0.18)**2))
        color = mix(color, np.array(spot_color)*(1 + 0.10*np.sin(9*d)[..., None]), 1 - step(0.85, 1.08, d))
    save(name, color)


def gas_planets():
    white, cream, tan, brown, rust = (0.92, 0.88, 0.80), (0.86, 0.76, 0.62), (0.76, 0.60, 0.44), (0.58, 0.40, 0.28), (0.66, 0.38, 0.24)
    grey = (0.56, 0.53, 0.50)
    bands('jupiter', [(-90, grey), (-60, tan), (-50, cream), (-44, tan), (-38, white), (-33, brown), (-29, cream), (-24, white),
                      (-19, rust), (-9, brown), (-6, white), (0, cream), (6, white), (8, rust), (17, brown), (20, white), (27, cream),
                      (31, tan), (36, white), (44, tan), (52, cream), (62, tan), (90, grey)],
          3.0, (-60, -22, 15, 7.5, (0.72, 0.31, 0.19)))
    bands('saturn', [(-90, (0.62, 0.55, 0.42)), (-60, (0.80, 0.70, 0.50)), (-42, (0.88, 0.79, 0.58)), (-30, (0.80, 0.68, 0.47)),
                     (-18, (0.92, 0.84, 0.64)), (0, (0.96, 0.90, 0.73)), (14, (0.90, 0.81, 0.60)), (26, (0.82, 0.70, 0.49)),
                     (40, (0.88, 0.78, 0.57)), (60, (0.74, 0.66, 0.50)), (78, (0.60, 0.58, 0.50)), (90, (0.50, 0.52, 0.50))], 0.8)
    bands('uranus', [(-90, (0.58, 0.80, 0.84)), (0, (0.62, 0.85, 0.89)), (45, (0.70, 0.90, 0.92)), (90, (0.82, 0.95, 0.95))], 0.5)
    bands('neptune', [(-90, (0.16, 0.28, 0.62)), (-55, (0.22, 0.40, 0.80)), (-30, (0.18, 0.34, 0.76)), (0, (0.26, 0.48, 0.88)),
                      (30, (0.20, 0.38, 0.80)), (60, (0.24, 0.42, 0.80)), (90, (0.15, 0.27, 0.60))],
          4.0, (40, -21, 11, 5, (0.10, 0.18, 0.46)))


def rings(sides=180):
    """The rings of Saturn, for a planet of radius 1: a flat mesh with two faces, and its image, from the inside to the outside."""
    inside, outside = 1.24, 2.27
    x = inside + (outside - inside)*(np.arange(1024) + 0.5)/1024
    fine = noise(np.stack([x, 0*x, 0*x], -1), 30, 5, 0.75)
    # The rings C, B, A, and the dark division of Cassini between the last two
    light = np.interp(x, [1.24, 1.26, 1.51, 1.53, 1.65, 1.94, 1.95, 2.02, 2.03, 2.21, 2.214, 2.219, 2.224, 2.26, 2.27],
                      [0.02, 0.16, 0.24, 0.66, 0.84, 0.88, 0.05, 0.08, 0.62, 0.58, 0.05, 0.05, 0.56, 0.54, 0.02])
    light = np.clip(light*(1 + 0.45*fine), 0, 1)
    save('rings', np.repeat((light[:, None]*np.array([1.0, 0.90, 0.74]))[None], 8, 0))
    with open(os.path.join(OUT, 'rings.obj'), 'w') as f:
        angles = 2*np.pi*np.arange(sides)/sides
        for z in (0.002, -0.002):
            for radius in (inside, outside):
                f.writelines('v %.5f %.5f %.3f\n' % (radius*np.cos(a), radius*np.sin(a), z) for a in angles)
        f.write('vt 0 0.5\nvt 1 0.5\n')
        for k in range(sides):
            n = (k + 1) % sides
            for base, order in ((0, 1), (2*sides, -1)):
                a, b, c, d = (base + i + 1 for i in (k, k + sides, n + sides, n))
                for face in (((a, 1), (b, 2), (c, 2)), ((a, 1), (c, 2), (d, 1))):
                    f.write('f ' + ' '.join('%d/%d' % corner for corner in face[::order]) + '\n')


earth()
moon()
sun()
stars()
mercury()
venus()
mars()
gas_planets()
rings()
