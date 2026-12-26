"""An image of all that is around (a panorama) as the light of a scene: a cube map of Filament (.ktx)."""
import struct
import numpy as np


def pyramid(image):
    out = [image]
    while out[-1].shape[0] > 4:
        i = out[-1]
        out.append((i[0::2, 0::2] + i[1::2, 0::2] + i[0::2, 1::2] + i[1::2, 1::2])/4)
    return out


def cube(face, size):
    s = 2*(np.arange(size) + 0.5)/size - 1
    t, s = np.meshgrid(s, s, indexing='ij')
    o = np.ones_like(s)
    d = np.stack([(o, -t, -s), (-o, -t, s), (s, o, t), (s, -o, -t), (s, -t, o), (-s, -t, -o)][face], -1)
    return d/np.linalg.norm(d, axis=-1, keepdims=True)


to_world = lambda d: np.stack([d[..., 0], -d[..., 2], d[..., 1]], -1)   # Filament has y up


def pack(color):
    def small(v, bits):
        b = np.minimum(v, 60000).astype(np.float32).view(np.uint32)
        return np.where(v > 6.2e-5, (b - (112 << 23)) >> (23 - bits), 0).astype(np.uint32)
    return small(color[..., 0], 6) | small(color[..., 1], 6) << 11 | small(color[..., 2], 5) << 22


class Around:
    """The light of a panorama, whose center is x, and whose left is y."""

    def __init__(self, panorama):
        self.mips = pyramid(panorama)
        self.height, self.width = panorama.shape[:2]

    def sample(self, d, lod=0.0):
        """The light from the directions d (z up)."""
        out = 0
        low = int(lod)
        for level, weight in ((low, 1 - (lod - low)), (low + 1, lod - low)):
            if weight == 0:
                continue
            image = self.mips[min(level, len(self.mips) - 1)]
            h, w = image.shape[:2]
            x = (0.5 - np.arctan2(d[..., 1], d[..., 0])/(2*np.pi))*w - 0.5
            y = np.arccos(np.clip(d[..., 2], -1, 1))/np.pi*h - 0.5
            x0, y0 = np.floor(x).astype(int), np.floor(y).astype(int)
            fx, fy = (x - x0)[..., None], (y - y0)[..., None]
            ya, yb = np.clip(y0, 0, h - 1), np.clip(y0 + 1, 0, h - 1)
            out = out + weight*((image[ya, x0 % w]*(1 - fx) + image[ya, (x0 + 1) % w]*fx)*(1 - fy)
                                + (image[yb, x0 % w]*(1 - fx) + image[yb, (x0 + 1) % w]*fx)*fy)
        return out

    def reflection(self, d, roughness, samples, size):
        """The mean of the lobe GGX of a roughness, around the directions d."""
        if roughness == 0:
            return self.sample(to_world(d), max(0.0, np.log2(self.width/(4*size))))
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
            lod = max(0.0, 0.5*np.log2(1/(samples*density)/(4*np.pi/(self.width*self.height))) + 0.5)
            total = total + z*self.sample(to_world(2*cos*sin*np.cos(angle)*a + 2*cos*sin*np.sin(angle)*b + z*d), lod)
            weights += z
        return total/weights

    def harmonics(self):
        out = np.zeros((9, 3))
        size = 64
        for face in range(6):
            d = cube(face, size)
            solid = 4/size**2*np.abs(d).max(-1)**3
            x, y, z = d[..., 0], d[..., 1], d[..., 2]
            basis = [np.ones_like(x), y, z, x, x*y, y*z, 3*z*z - 1, x*z, x*x - y*y]
            light = self.sample(to_world(d), 3)
            for i, scale in enumerate([1/4, 1/2, 1/2, 1/2, 15/16, 15/16, 5/64, 15/16, 15/64]):
                out[i] += scale/np.pi*((basis[i]*solid)[..., None]*light).sum((0, 1))
        return out


def write_ktx(file, panorama, size, levels=6):
    """Writes the cube map, and returns its spherical harmonics."""
    around = Around(panorama)
    sh = around.harmonics()
    entry = b'sh\0' + ''.join('%.6g %.6g %.6g\n' % tuple(c) for c in sh).encode() + b'\0'
    length = len(entry)
    entry += b'\0'*(-length % 4)
    with open(file, 'wb') as f:
        f.write(b'\xabKTX 11\xbb\r\n\x1a\n')
        f.write(struct.pack('<13I', 0x04030201, 0x8C3A, 1, 0x1907, 0x8C3A, 0x8C3A, size, size, 0, 0, 6, levels, 4 + len(entry)))
        f.write(struct.pack('<I', length) + entry)
        for level in range(levels):
            n = size >> level
            roughness = 1 - np.sqrt(1 - level/(levels - 1))
            f.write(struct.pack('<I', 4*n*n))
            for face in range(6):
                f.write(pack(around.reflection(cube(face, n), roughness, 48 << min(level, 3), size).astype(np.float32)).tobytes())
    return sh
