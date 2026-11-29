"""Offline renderer of the belly camera (numpy ray casting) for the detector tests and the offline NumpyRobot camera.
NOT Gazebo's renderer: it is an independent scene model (real 3D ray-box intersections, so box sides, occlusion by the
claw housing and fingers, perspective and the image border are real effects here), with Lambert shading, a textured
floor and pixel noise. The detector only assumes "the box top is a plane at the known height"; the renderer does not
share that assumption. The Gazebo check (scripts/claw_vision_test.sh) is the physics/rendering test.

Scene (world frame, floor z = 0): grey checker floor; the box (oriented, red, diffuse 0.9 0.2 0.1 as box_80g.sdf);
body-fixed: the yellow claw housing (robot.yaml claw / URDF claw_base visual) and the two black fingers at the current
opening.
"""
from __future__ import annotations

import numpy as np

from .box_vision import Camera, rot_rpy

LIGHT = np.array([0.3, 0.2, 1.0]) / np.linalg.norm([0.3, 0.2, 1.0])
BOX_RGB = np.array([0.9, 0.2, 0.1])
HOUSING_RGB = np.array([0.85, 0.7, 0.1])
FINGER_RGB = np.array([0.05, 0.05, 0.05])


def _ray_obb(o, d, c, half, R):
    """Entry distance t (inf if missed) and world normal of an oriented box, for N rays o (3,), d (N, 3)."""
    ol = (o - c) @ R
    dl = d @ R
    with np.errstate(divide="ignore", invalid="ignore"):
        t1 = (-half - ol) / dl
        t2 = (half - ol) / dl
    tmin = np.minimum(t1, t2)
    tmax = np.maximum(t1, t2)
    tmin = np.where(np.isnan(tmin), -np.inf, tmin)
    tmax = np.where(np.isnan(tmax), np.inf, tmax)
    tn = tmin.max(1)
    tf = tmax.min(1)
    hit = (tf >= np.maximum(tn, 0.0)) & (tn > 0)
    ax = tmin.argmax(1)
    nl = np.zeros_like(dl)
    nl[np.arange(len(d)), ax] = -np.sign(dl[np.arange(len(d)), ax])
    return np.where(hit, tn, np.inf), nl @ R.T


def render(rcfg, base_xyz, rpy, box=None, opening=0.09, rng=None, noise=3.0, floor_grey=0.55):
    """RGB uint8 (H, W, 3) of the belly camera. box: dict(x, y, yaw, size=(w, d, h)) in the world, or None."""
    cam = Camera.from_robot(rcfg)
    H, W = cam.height, cam.width
    V, U = np.mgrid[0:H, 0:W]
    d_b = cam.rays_body(U.ravel().astype(float), V.ravel().astype(float))
    R = rot_rpy(*rpy)
    o = np.asarray(base_xyz, float) + R @ cam.xyz_body
    d = d_b @ R.T
    n = len(d)
    t_best = np.full(n, np.inf)
    col = np.zeros((n, 3))
    # floor
    with np.errstate(divide="ignore", invalid="ignore"):
        tf = np.where(d[:, 2] < 0, -o[2] / d[:, 2], np.inf)
    p = o + tf[:, None] * d
    chk = ((np.floor(p[:, 0] / 0.02) + np.floor(p[:, 1] / 0.02)) % 2) * 0.05
    g = floor_grey + chk - 0.025
    fcol = np.stack([g, g, g * 0.97], 1) * (0.35 + 0.65 * LIGHT[2])
    sel = tf < t_best
    t_best[sel], col[sel] = tf[sel], fcol[sel]
    objs = []
    if box is not None:
        w, dd, h = box.get("size", (0.05, 0.05, 0.04))
        Rb = rot_rpy(0.0, 0.0, box.get("yaw", 0.0))
        objs.append((np.array([box["x"], box["y"], h / 2]), np.array([w, dd, h]) / 2, Rb, BOX_RGB))
    C = rcfg["claw"]
    hh = C["housing_height"]
    objs.append((np.asarray(base_xyz) + R @ np.array([0.0, 0.0, C["mount_z"] - hh / 2]),
                 np.array([0.02, (C["max_opening"] + 0.02) / 2, hh / 2]), R, HOUSING_RGB))
    pad = C.get("pad", {"width": 0.02, "thickness": 0.008})     # robot.yaml claw.pad (the URDF finger box)
    for sgn in (1, -1):                                          # finger_length: the variant's (claw_palm_stop: 36 mm)
        fc = np.array([0.0, sgn * (opening / 2 + pad["thickness"] / 2), C["mount_z"] - hh - C["finger_length"] / 2])
        objs.append((np.asarray(base_xyz) + R @ fc, np.array([pad["width"], pad["thickness"], C["finger_length"]]) / 2,
                     R, FINGER_RGB))
    for c, half, Rb, rgb in objs:
        t, nrm = _ray_obb(o, d, c, half, Rb)
        sel = t < t_best
        shade = 0.35 + 0.65 * np.clip(nrm[sel] @ LIGHT, 0.0, 1.0)
        t_best[sel], col[sel] = t[sel], rgb[None, :] * shade[:, None]
    img = col.reshape(H, W, 3) * 255.0
    if noise:
        rng = rng or np.random.default_rng(0)
        img = img + rng.normal(0.0, noise, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)
