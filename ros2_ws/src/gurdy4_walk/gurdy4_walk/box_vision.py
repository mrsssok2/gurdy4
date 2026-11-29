"""Belly-camera box detector (flag belly_camera): colour segmentation -> box pose relative to the claw / in the world.
numpy only (runs on the host, in the ROS image and in the offline NumpyRobot). Thresholds: modes.yaml `vision`.

Pipeline (one RGB frame, 320 x 240):
1. HSV segmentation of the box colour (vectorised RGB -> HSV and the saturation / value floors reuse Gurdy 3.0's
   gurdy_core/vision/colors.py `_hsv`; Gurdy 3.0's YOLO detector does not fit: its classes do not include this box and
   at 5-30 cm a colour blob is enough), then the largest 4-connected blob, with a size and squareness check.
2. Every blob pixel's ray (pinhole from robot.yaml sensors.down_camera: xyz, hfov, size; the camera link is pitched
   +90 deg, gz convention: looks along link +x, image right = link -y, image down = link -z) is intersected with the
   plane of the box TOP (known box height from the world model) in a gravity-aligned body frame (the robot's roll /
   pitch / yaw / base height come from the robot state).
3. Centre per horizontal axis from the box's FAR edge (away from the camera nadir) minus half its known width. Side
   faces seen at an angle project TOWARD the nadir on the top plane, so the far edge is exact and a plain centroid is
   not. If the far edge is hidden (claw housing / fingers = yellow / black pixels next to the blob, or the image
   border), the opposite edge is used, else the midpoint. The box is assumed roughly aligned with the body (|yaw| <~
   20 deg, the tests measure the error); its yaw (mod 90 deg) is reported from the blob's principal axes.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import numpy as np

R_CAM_BODY = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])    # link rpy (0, pi/2, 0)

DEFAULT_CFG = dict(hue_deg=[340.0, 20.0], sat_min=0.45, val_min=0.25, min_pixels=12, max_aspect=2.5,
                   occluder_hue_deg=[35.0, 75.0], occluder_sat_min=0.35, dark_val_max=0.12, edge_px=2,
                   fresh_s=0.5, seen_radius_m=0.03, min_extent_frac=0.35)


def hsv(rgb):
    """RGB uint8 (H, W, 3) -> hue deg, saturation, value (Gurdy 3.0 colors._hsv, vectorised over an image)."""
    px = np.asarray(rgb, np.float64) / 255.0
    mx, mn = px.max(-1), px.min(-1)
    d = mx - mn
    s = np.where(mx > 0, d / np.maximum(mx, 1e-9), 0.0)
    r, g, b = px[..., 0], px[..., 1], px[..., 2]
    dd = np.maximum(d, 1e-9)
    h = np.where(mx == r, ((g - b) / dd) % 6, np.where(mx == g, (b - r) / dd + 2, (r - g) / dd + 4)) * 60.0
    return np.where(d > 0, h, 0.0), s, mx


def _hue_in(h, rng):
    lo, hi = rng
    return (h >= lo) & (h <= hi) if lo <= hi else (h >= lo) | (h <= hi)


@dataclass
class Camera:
    xyz_body: np.ndarray
    width: int
    height: int
    hfov: float

    @classmethod
    def from_robot(cls, rcfg):
        c = rcfg["sensors"]["down_camera"]
        return cls(np.asarray(c["xyz"], float), int(c["width"]), int(c["height"]), float(c["hfov"]))

    @property
    def f(self):
        return self.width / 2.0 / math.tan(self.hfov / 2.0)

    def rays_body(self, u, v):
        """Body-frame ray directions (not normalised) through pixel centres u (column), v (row)."""
        cx, cy = (self.width - 1) / 2.0, (self.height - 1) / 2.0
        d_cam = np.stack([np.ones_like(u, float), -(u - cx) / self.f, -(v - cy) / self.f], -1)
        return d_cam @ R_CAM_BODY.T


def rot_rpy(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


@dataclass
class BoxEstimate:
    xy_world: tuple            # box centre (m)
    offset_body: tuple         # box centre - claw TCP, body frame (m)
    yaw_mod90: float | None    # rad, from the blob's principal axes (None if too truncated)
    pixels: int
    truncated: tuple           # (x_far_hidden, y_far_hidden) per body axis
    reliable: bool = True      # visible extent >= min_extent_frac x width on both axes (offline: 30-42 mm error below)
    t: float = 0.0
    visible_frac: float = 1.0  # mean visible extent / width over both axes (clipped at 1): how much of the box was seen


class BoxDetector:
    def __init__(self, rcfg, vcfg=None, box_size=(0.05, 0.05, 0.04)):
        self.cam = Camera.from_robot(rcfg)
        self.c = {**DEFAULT_CFG, **(vcfg or {})}
        self.w, self.h = float(box_size[0]), float(box_size[2])
        H, W = self.cam.height, self.cam.width
        self.V, self.U = np.mgrid[0:H, 0:W]

    # ------------------------------------------------------------- 2D
    def segment(self, rgb):
        """(box mask of the largest blob, occluder mask) or (None, occ)."""
        h, s, v = hsv(rgb)
        c = self.c
        m = _hue_in(h, c["hue_deg"]) & (s >= c["sat_min"]) & (v >= c["val_min"])
        occ = (_hue_in(h, c["occluder_hue_deg"]) & (s >= c["occluder_sat_min"])) | (v <= c["dark_val_max"])
        blob = _largest_blob(m)
        if blob is None or blob.sum() < c["min_pixels"]:
            return None, occ
        return blob, occ

    # ------------------------------------------------------------- 3D
    def estimate(self, rgb, base_xyz, rpy, tcp_body_xy=(0.0, 0.0), t=0.0):
        blob, occ = self.segment(rgb)
        if blob is None:
            return None
        R = rot_rpy(rpy[0], rpy[1], rpy[2])
        Rlvl = rot_rpy(rpy[0], rpy[1], 0.0)            # body -> gravity-aligned body (yaw removed)
        cam_l = Rlvl @ self.cam.xyz_body
        ys, xs = np.nonzero(blob)
        d = self.cam.rays_body(xs.astype(float), ys.astype(float)) @ Rlvl.T
        z_cam = base_xyz[2] + cam_l[2]                  # camera height above the floor (world z = 0 floor)
        dz = self.h - z_cam
        ok = d[:, 2] < -1e-6
        if dz >= 0 or ok.sum() < self.c["min_pixels"]:
            return None
        tpar = dz / d[ok, 2]
        P = cam_l[:2] + tpar[:, None] * d[ok, :2]       # top-plane points, levelled body frame (m)
        # which blob pixels touch an occluder / the border (truncated edges)
        e = self.c["edge_px"]
        H, W = blob.shape
        near_occ = _dilate(occ, e) & blob
        border = np.zeros_like(blob)
        border[:e, :], border[-e:, :], border[:, :e], border[:, -e:] = True, True, True, True
        trunc_px = (near_occ | (border & blob))[ys, xs][ok]
        if not trunc_px.any() and len(xs) >= 5:          # squareness only for a fully visible blob (a truncated box is a strip)
            ev = np.linalg.eigvalsh(np.cov(np.stack([xs, ys]).astype(float)))
            if ev[0] > 0 and math.sqrt(ev[1] / ev[0]) > self.c["max_aspect"]:
                return None                             # a long thin red thing is not the box
        nadir = cam_l[:2]
        centre, hidden = [], []
        ext = P.max(0) - P.min(0)
        reliable = bool(np.all(ext >= self.c["min_extent_frac"] * self.w))
        vis = float(np.mean(np.minimum(ext / self.w, 1.0)))
        for k in range(2):
            lo, hi = np.percentile(P[:, k], 2), np.percentile(P[:, k], 98)
            lo_t = bool(np.any(trunc_px & (P[:, k] <= lo + 0.003)))
            hi_t = bool(np.any(trunc_px & (P[:, k] >= hi - 0.003)))
            far_is_hi = (lo + hi) / 2.0 >= nadir[k]
            far_hidden = hi_t if far_is_hi else lo_t
            if not far_hidden:
                cxk = hi - self.w / 2 if far_is_hi else lo + self.w / 2
            elif not (lo_t if far_is_hi else hi_t):
                # the near edge; if the camera nadir is beyond it, the near side face is visible and its floor edge
                # projects onto the top plane at xc + (x - xc) (zc - h) / zc: invert that (exact for a vertical face)
                xn = lo if far_is_hi else hi
                if (far_is_hi and nadir[k] < lo) or (not far_is_hi and nadir[k] > hi):
                    xn = nadir[k] + (xn - nadir[k]) * z_cam / (z_cam - self.h)
                cxk = xn + self.w / 2 if far_is_hi else xn - self.w / 2
            else:
                cxk = (lo + hi) / 2.0
            centre.append(cxk)
            hidden.append(far_hidden)
        c_lvl = np.array([centre[0], centre[1]])
        cy_, sy_ = math.cos(rpy[2]), math.sin(rpy[2])
        xy_w = (base_xyz[0] + cy_ * c_lvl[0] - sy_ * c_lvl[1], base_xyz[1] + sy_ * c_lvl[0] + cy_ * c_lvl[1])
        tcp_l = (Rlvl @ np.array([tcp_body_xy[0], tcp_body_xy[1], 0.0]))[:2]
        off = c_lvl - tcp_l
        yaw = None
        if not any(trunc_px):
            Q = P - P.mean(0)
            ev, evec = np.linalg.eigh(np.cov(Q.T))
            a = evec[:, 1]
            yaw = (math.atan2(a[1], a[0]) + math.pi / 4) % (math.pi / 2) - math.pi / 4 + rpy[2]
        return BoxEstimate((float(xy_w[0]), float(xy_w[1])), (float(off[0]), float(off[1])), yaw, int(ok.sum()),
                           tuple(hidden), reliable, t, vis)


class VisionTracker:
    """What the robot believes about the box from its camera (flag belly_camera).
    * object_xy(): the best RELIABLE world estimate. The box does not move until grasped, so an estimate is replaced
      only by one that saw at least `keep_frac` (0.9) as much of the box (visible_frac). The hover / land-pose estimates
      (whole top visible) are kept while the claw hides most of the box in the crouch, where a "reliable" estimate can
      still be 18 mm off (offline, yawed box); the robot's own pose (odometry) then carries the offset, as before.
    * seen(now, claw_xy): the box is in the CURRENT view (a detection younger than fresh_s, reliable or not) and the
      believed position is within seen_radius_m of the claw."""

    def __init__(self, detector: BoxDetector):
        self.det = detector
        self.last = None             # latest detection (any)
        self.best = None             # latest reliable detection
        self.last_reliable = None    # the newest reliable detection, whatever its visible_frac (Locate samples these)
        self.last_t = None           # capture time of the newest frame processed (Locate's settled-hover watermark)
        self.located = None          # what Locate put into the world model (diag only)
        self.n_frames = self.n_det = self.n_rel = 0
        self.n_skipped = 0           # frames with no pose at their capture time (outside the pose buffer)
        self.lags: list = []         # arrival - capture (s) per frame, measured by the Gazebo backend

    def update(self, rgb, base_xyz, rpy, tcp_body_xy, t):
        """t = the frame's CAPTURE time; base_xyz / rpy = the robot pose at that time (INC-2026-11-29-04)."""
        self.n_frames += 1
        self.last_t = t if self.last_t is None else max(self.last_t, t)
        e = self.det.estimate(rgb, base_xyz, rpy, tcp_body_xy, t)
        if e is not None:
            self.n_det += 1
            self.last = e
            if e.reliable:
                self.n_rel += 1
                self.last_reliable = e
                if self.best is None or e.visible_frac >= 0.9 * self.best.visible_frac:
                    self.best = e
        return e

    def object_xy(self):
        return None if self.best is None else self.best.xy_world

    def seen(self, now, claw_xy):
        c = self.det.c
        if self.last is None or now - self.last.t > c["fresh_s"] or self.best is None:
            return False
        return math.hypot(self.best.xy_world[0] - claw_xy[0], self.best.xy_world[1] - claw_xy[1]) < c["seen_radius_m"]

    def stats(self):
        lag = {}
        if self.lags:
            ls = sorted(self.lags)
            lag = {"lag_ms": {"n": len(ls), "mean": round(1000 * sum(ls) / len(ls), 1),
                              "p50": round(1000 * ls[len(ls) // 2], 1), "max": round(1000 * ls[-1], 1)}}
        return {"frames": self.n_frames, "detections": self.n_det, "reliable": self.n_rel, "skipped": self.n_skipped,
                **lag, "located": None if self.located is None else [round(v, 4) for v in self.located],
                "last": None if self.last is None else {"xy": [round(v, 4) for v in self.last.xy_world],
                                                       "reliable": self.last.reliable, "pixels": self.last.pixels}}


def _dilate(m, r):
    out = m.copy()
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx or dy:
                out |= np.roll(np.roll(m, dy, 0), dx, 1)
    return out


def _largest_blob(m):
    """Largest 4-connected component of a boolean mask (BFS over the mask pixels only)."""
    if not m.any():
        return None
    H, W = m.shape
    lab = np.zeros(m.shape, np.int32)
    best, best_n, cur = 0, 0, 0
    for y0, x0 in zip(*np.nonzero(m)):
        if lab[y0, x0]:
            continue
        cur += 1
        n = 0
        q = deque([(y0, x0)])
        lab[y0, x0] = cur
        while q:
            y, x = q.popleft()
            n += 1
            for yy, xx in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
                if 0 <= yy < H and 0 <= xx < W and m[yy, xx] and not lab[yy, xx]:
                    lab[yy, xx] = cur
                    q.append((yy, xx))
        if n > best_n:
            best, best_n = cur, n
    return lab == best
