"""Offline AUBO-i5 scene geometry. Metres and radians, base_link frame."""

from functools import lru_cache
from math import ceil, floor
import numpy as np
from numba import njit
from scipy.spatial.transform import Rotation
from scipy.ndimage import maximum_filter, minimum_filter

LINKS = (
    "base_link",
    "shoulder_Link",
    "upperArm_Link",
    "foreArm_Link",
    "wrist1_Link",
    "wrist2_Link",
    "wrist3_Link",
)
JOINTS = tuple(link.replace("_Link", "_joint") for link in LINKS[1:])
# Fixed transforms from arm.xacro, in the same precision as the planner's FastFK.
ORIGINS = (
    ((0, 0, 0.122), (0, 0, 3.1416)),
    ((0, 0.1215, 0), (-1.5708, -1.5708, 0)),
    ((0.408, 0, 0), (-3.1416, 0, 0)),
    ((0.376, 0, 0), (3.1416, 0, 1.5708)),
    ((0, 0.1025, 0), (-1.5708, 0, 0)),
    ((0, -0.094, 0), (1.5708, 0, 0)),
)


def fk(q):
    """Return N x 11 x 4 x 4 transforms. Last frame is gripper_link."""
    q = np.asarray(q, float)
    T = np.tile(np.eye(4), (len(q), 1, 1))
    frames = [T]
    for angle, (xyz, rpy) in zip(q.T, ORIGINS):
        step = np.tile(np.eye(4), (len(q), 1, 1))
        step[:, :3, :3] = (
            Rotation.from_euler("xyz", rpy) * Rotation.from_euler("z", angle)
        ).as_matrix()
        step[:, :3, 3] = xyz
        T = T @ step
        frames.append(T)
    frames.append(T)
    for xyz, rpy in [
        ((0, -0.029, 0.0892), (0, -0.2284, 1.5708)),
        ((0, 0.029, 0.0892), (0, -0.2525, -1.5708)),
        ((0, 0, 0.12), (0, 0, 0)),
    ]:
        step = np.eye(4)
        step[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
        step[:3, 3] = xyz
        frames.append(T @ step)
    return np.stack(frames, axis=1)


def camera(azim, elev):
    a, e = np.deg2rad([azim, elev])
    x, y, u, v = np.cos(a), np.sin(a), np.cos(e), np.sin(e)
    return np.array([[-y, x, 0], [-v * x, -v * y, u], [u * x, u * y, v]])


@lru_cache(None)
def mesh(file):
    fmt = np.dtype([("n", "<3f4"), ("v", "<9f4"), ("tag", "<u2")])
    with file.open("rb") as src:
        src.seek(80)
        count = int.from_bytes(src.read(4), "little")
        if file.stat().st_size != 84 + 50 * count:
            raise ValueError(f"Expected binary STL: {file}")
        return np.fromfile(src, dtype=fmt)["v"].reshape(-1, 3, 3).astype(float)


def robot(folder, pose):
    files = [folder / "aubo_i5" / "collision" / (link + ".STL") for link in LINKS]
    files += [folder / "jiazhua" / (link + ".STL") for link in ("base_link", "Link1", "Link2")]
    for i, (path, T) in enumerate(zip(files, pose)):
        yield mesh(path) @ T[:3, :3].T + T[:3, 3], (1 if i in (0, 6, 8, 9) else 2)


def primitive(row):
    kind, x, y, z, a, b, c = row
    center = np.array([x, y, z])
    if kind == 0:
        verts = np.array([[i, j, k] for i in (-1, 1) for j in (-1, 1) for k in (-1, 1)])
        faces = [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]]
        grid = center + verts[np.array(faces)] * (np.array([a, b, c]) / 2)
    else:
        t = np.linspace(0, 2 * np.pi, 97)
        if kind == 1:
            phi = np.linspace(-np.pi / 2, np.pi / 2, 49)
            r, h = a * np.cos(phi), a * np.sin(phi)
        else:
            r, h = [0, b, b, 0], np.array([-1, -1, 1, 1]) * a / 2
        v = center + np.stack(
            [np.outer(r, np.cos(t)), np.outer(r, np.sin(t)), np.outer(h, np.ones_like(t))], axis=-1
        )
        grid = np.stack([v[:-1, :-1], v[:-1, 1:], v[1:, 1:], v[1:, :-1]], axis=2).reshape(-1, 4, 3)
    return grid[:, [[0, 1, 2], [0, 2, 3]]].reshape(-1, 3, 3)


def obstacles(rows):
    for row in rows:
        k, x, y, z, a, b, c = row
        floor_disk = k == 2 and x == y == 0 and abs(z + a / 2) < 1e-6 and b >= 0.9
        yield primitive(row), 3 if floor_disk else 4


@njit
def raster(tris, depth, material, light, kind):
    # Orthographic z-buffer with a fixed upper-left area light.
    n = len(depth)
    for tri in tris:
        x, y, z = tri[0]
        a, b, c = tri[1] - tri[0]
        d, e, f = tri[2] - tri[0]
        det = a * e - b * d
        if abs(det) < 1e-9:
            continue
        nx, ny = (b * f - c * e) / det, (c * d - a * f) / det
        length = (1 + nx * nx + ny * ny) ** 0.5
        diffuse = max(0.0, (-0.42 * nx + 0.72 * ny + 0.55) / length)
        lum = 0.64 * diffuse + 0.36 / length
        for j in range(max(0, ceil(y + min(0.0, b, e))), min(n, 1 + floor(y + max(0.0, b, e)))):
            for i in range(max(0, ceil(x + min(0.0, a, d))), min(n, 1 + floor(x + max(0.0, a, d)))):
                u = ((i - x) * e - (j - y) * d) / det
                v = ((j - y) * a - (i - x) * b) / det
                if min(u, v, 1 - u - v) < -1e-7:
                    continue
                h = z + c * u + f * v
                if h > depth[j, i]:
                    depth[j, i], material[j, i], light[j, i] = h, kind, lum


def layer(items, cam, center, span, n):
    depth = np.full((n, n), -np.inf, np.float32)
    material = np.zeros((n, n), np.uint8)
    light = np.zeros((n, n), np.float32)
    for tris, kind in items:
        pts = (tris @ cam.T - [*center, 0]) * (n / span)
        pts[:, :, :2] += (n - 1) / 2
        raster(pts, depth, material, light, kind)
    dark = np.array(
        [[255] * 3, [28, 42, 55], [51, 78, 96], [224, 232, 237], [173, 188, 201]], np.float32
    )
    bright = np.array(
        [[255] * 3, [123, 148, 164], [198, 216, 224], [247, 249, 251], [239, 244, 246]], np.float32
    )
    rgb = dark[material]
    rgb += light[:, :, None] * (bright[material] - rgb)
    # Reinforce silhouettes at print size.
    w = 1 + 2 * max(1, round(n / 1600))
    edge = maximum_filter(depth, size=w) > minimum_filter(depth, size=w) + n * 0.07
    rgb[edge & (material != 0)] *= 0.86
    return rgb.astype(np.uint8), material, depth


def combine(bg, arm):
    # Keep the arm legible through pale foreground geometry.
    rgb, mat, depth = arm
    behind = (mat != 0) & (bg[2] > depth)
    rgb[behind] = 0.72 * rgb[behind] + 0.28 * bg[0][behind]
    rgb[mat == 0] = bg[0][mat == 0]
    return rgb
