"""A 3D world model from a ground-truth JSON (e.g. lab4_air): rooms, doors, walls (with height ranges), floor holes,
platforms (shelf / table tops), objects (footprint + top), people. It plans a WALKING path and a FLYING path
(at fixed altitude levels) on a 2D grid and fills the `LegInfo` that `decision.decide()` reads.
It also implements the MockWorld interface (room_of / allowed / ground_clear / ...) for the mode manager.

The grid is 5 cm; obstacles are inflated analytically (distance from each cell centre to the rect / circle):
  walking:  walls, floor holes, platforms, objects taller than a step, people (+ walk person distance), avoided rooms;
            inflation = walk width / 2 (0.275 m) -> any gap the planner passes is >= 0.55 m wide.
  flying at level L: walls (z range overlapping 0..L), objects / platforms whose top + clearance > L, people
            (+ 1.5 m), avoided rooms; inflation = footprint radius + 0.15 m (0.40 m) -> 1.0 m doors pass, the
            0.99 m width rule is checked on the doors the path crosses.
Shortest paths: scipy csgraph Dijkstra on the 8-connected grid (milliseconds).
Known simplifications (honest): flights are one constant level per leg (no climbing over just one obstacle),
2D distance only (climb / descent costed in decide() via the takeoff/landing time), people are static.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

from .decision import LegInfo

RES = 0.05
FLY_LEVELS = (0.6, 0.9, 1.2, 1.5)


def _rect_dist(X, Y, r):
    x0, y0, x1, y1 = r
    dx = np.maximum(np.maximum(x0 - X, 0), X - x1)
    dy = np.maximum(np.maximum(y0 - Y, 0), Y - y1)
    return np.hypot(dx, dy)


def _fp_dist(X, Y, o):
    fp = o["footprint"]
    if fp["shape"] == "cyl":
        return np.maximum(np.hypot(X - o["x"], Y - o["y"]) - fp["r"], 0)
    sx, sy = fp["size"]
    return _rect_dist(X, Y, (o["x"] - sx / 2, o["y"] - sy / 2, o["x"] + sx / 2, o["y"] + sy / 2))


@dataclass
class Path2D:
    points: list            # [(x, y)]
    length: float
    level: float | None = None
    doors: list = field(default_factory=list)
    min_person_m: float = math.inf
    obstacle_top_m: float = 0.0


class World3D:
    def __init__(self, gt: dict, cfg: dict, avoid=(), speeds=None):
        self.gt, self.cfg = gt, cfg
        self.speeds = speeds or {"fly_mps": 0.8, "climb_mps": 0.4}
        self.rooms = {k: tuple(v) for k, v in gt["rooms"].items()}
        self.avoid = set(avoid)
        self.ceiling_m = gt["ceiling_m"]
        self.people = [(p["x"], p["y"]) for p in gt["people"]]
        x0, x1, y0, y1 = gt["bounds"]
        m = 0.1
        self.xs = np.arange(x0 - m, x1 + m + 1e-9, RES)
        self.ys = np.arange(y0 - m, y1 + m + 1e-9, RES)
        self.X, self.Y = np.meshgrid(self.xs, self.ys, indexing="ij")
        self._cache: dict = {}

    @classmethod
    def from_gt(cls, path, cfg, **kw):
        return cls(json.loads(Path(path).read_text()), cfg, **kw)

    def with_avoid(self, avoid):
        return World3D(self.gt, self.cfg, avoid, self.speeds)

    # ------------------------------------------------------------------ queries
    def room_of(self, x, y):
        for k, (a, b, c, d) in self.rooms.items():
            if a <= x <= c and b <= y <= d:
                return k
        return None

    def in_geofence(self, x, y):
        return self.room_of(x, y) is not None

    def allowed(self, x, y):
        r = self.room_of(x, y)
        return r is not None and r not in self.avoid

    def ceiling_at(self, x, y):
        return self.ceiling_m

    def cap(self):
        f = self.cfg["flight"]
        return min(f["max_altitude_indoor_m"], self.ceiling_m - f["ceiling_margin_m"])

    def nearest_person(self, x, y):
        return min([math.hypot(px - x, py - y) for px, py in self.people] or [math.inf])

    def surface(self, x, y):
        """-> ('platform', name, top) | ('floor', None, 0.0) | ('hole', name, -depth)."""
        for p in self.gt["platforms"]:
            a, b, c, d = p["rect"]
            if a <= x <= c and b <= y <= d:
                return ("platform", p["name"], p["top"])
        for h in self.gt["floor_holes"]:
            a, b, c, d = h["rect"]
            if a <= x <= c and b <= y <= d:
                return ("hole", h["name"], -h["depth"])
        return ("floor", None, 0.0)

    def obstacle_top(self, x, y, radius=0.0):
        tops = [o["top"] for o in self.gt["objects"] if self._pt_fp_dist(x, y, o) < radius]
        tops += [p["top"] for p in self.gt["platforms"] if _rect_dist(np.array(x), np.array(y), p["rect"]) < radius]
        return max(tops or [0.0])

    def _pt_fp_dist(self, x, y, o):
        return float(_fp_dist(np.array(x), np.array(y), o))

    def object(self, name):
        return next(o for o in self.gt["objects"] if o["name"] == name)

    def landing_clear(self, x, y, target: str | None = None, radius=None) -> tuple[bool, str]:
        """Clear landing / standing spot: inside the allowed area, a surface (floor or platform top) at least `radius`
        from its edges, holes, walls, platforms (when on the floor), objects (a small target object straddled under the
        body is allowed) and >= the flight person distance from people."""
        L, f = self.cfg["landing"], self.cfg["flight"]
        rad = L["clear_radius_m"] if radius is None else radius
        if not self.allowed(x, y):
            return False, "outside the allowed area or in an avoided room"
        kind, name, top = self.surface(x, y)
        if kind == "hole":
            return False, f"over the {name}"
        P, Qx = np.array(x), np.array(y)
        if kind == "platform":
            a, b, c, d = next(p["rect"] for p in self.gt["platforms"] if p["name"] == name)
            if min(x - a, c - x, y - b, d - y) < rad - 1e-9:
                return False, f"too close to the edge of the {name}"
        else:
            for h in self.gt["floor_holes"]:
                if float(_rect_dist(P, Qx, h["rect"])) < rad:
                    return False, f"too close to the {h['name']}"
            for p in self.gt["platforms"]:
                if float(_rect_dist(P, Qx, p["rect"])) < rad:
                    return False, f"too close to the {p['name']}"
        for w in self.gt["walls"]:
            if w["z0"] <= top + 0.5 and float(_rect_dist(P, Qx, w["rect"])) < rad:
                return False, "too close to a wall"
        for o in self.gt["objects"]:
            if abs(o["z0"] - top) > 0.05:
                continue                                  # on another level
            if o["name"] == target and o.get("pickable") and max(o["footprint"].get("size", [0.2])) <= 0.15:
                continue                                  # straddled under the body
            if self._pt_fp_dist(x, y, o) < rad:
                return False, f"{o['name']} is in the way"
        d = self.nearest_person(x, y)
        if d < f["person_min_distance_m"]:
            return False, f"a person is {d:.1f} m away"
        return True, ""

    # MockWorld interface for the mode manager (floor level)
    def ground_clear(self, x, y, radius, max_slope_deg):
        return self.landing_clear(x, y, radius=radius)

    def nearest_clear(self, x, y, radius, max_slope_deg, search_m, step=0.1):
        if self.landing_clear(x, y, radius=radius)[0]:
            return (x, y)
        r = step
        while r <= search_m + 1e-9:
            n = max(8, int(2 * math.pi * r / step))
            for k in range(n):
                a = 2 * math.pi * k / n
                px, py = x + r * math.cos(a), y + r * math.sin(a)
                if self.landing_clear(px, py, radius=radius)[0]:
                    return (px, py)
            r += step
        return None

    # ------------------------------------------------------------------ grids
    def _avoid_mask(self, infl):
        m = np.zeros(self.X.shape, bool)
        for r in self.avoid:
            m |= _rect_dist(self.X, self.Y, self.rooms[r]) <= infl
        return m

    def walk_mask(self, ignore=()):
        key = ("walk", tuple(sorted(self.avoid)), tuple(sorted(ignore)))
        if key in self._cache:
            return self._cache[key]
        w = self.cfg["walk"]
        infl = w["min_width_m"] / 2
        X, Y = self.X, self.Y
        m = ~np.vectorize(lambda x, y: self.room_of(x, y) is not None)(X, Y)
        for wl in self.gt["walls"]:
            if wl["z0"] < 0.3:
                m |= _rect_dist(X, Y, wl["rect"]) <= infl
        for h in self.gt["floor_holes"]:
            m |= _rect_dist(X, Y, h["rect"]) <= infl
        for p in self.gt["platforms"]:
            m |= _rect_dist(X, Y, p["rect"]) <= infl
        for o in self.gt["objects"]:
            if o["name"] in ignore or o["z0"] > 0.01:
                continue
            if o["top"] - o["z0"] > w["max_step_m"]:
                m |= _fp_dist(X, Y, o) <= infl
        for px, py in self.people:
            m |= np.hypot(X - px, Y - py) <= w["person_min_distance_m"]
        m |= self._avoid_mask(0.0)
        self._cache[key] = m
        return m

    def fly_mask(self, level, ignore=()):
        key = ("fly", level, tuple(sorted(self.avoid)), tuple(sorted(ignore)))
        if key in self._cache:
            return self._cache[key]
        f = self.cfg["flight"]
        infl = f["footprint_radius_m"] + 0.15
        clr = f["obstacle_clearance_m"]
        X, Y = self.X, self.Y
        m = ~np.vectorize(lambda x, y: self.room_of(x, y) is not None)(X, Y)
        for wl in self.gt["walls"]:
            if wl["z0"] < level + clr:
                m |= _rect_dist(X, Y, wl["rect"]) <= infl
        for p in self.gt["platforms"]:
            if p["name"] not in ignore and p["top"] + clr > level:
                m |= _rect_dist(X, Y, p["rect"]) <= infl
        for o in self.gt["objects"]:
            if o["name"] not in ignore and o["top"] + clr > level:
                m |= _fp_dist(X, Y, o) <= infl
        for px, py in self.people:
            m |= np.hypot(X - px, Y - py) < f["person_min_distance_m"]
        m |= self._avoid_mask(f["footprint_radius_m"])
        self._cache[key] = m
        return m

    # ------------------------------------------------------------------ search
    def _cell(self, x, y):
        return int(round((x - self.xs[0]) / RES)), int(round((y - self.ys[0]) / RES))

    def shortest(self, mask, start, goal, snap_m=0.3) -> Path2D | None:
        nx, ny = mask.shape
        free = ~mask
        s, g = self._cell(*start), self._cell(*goal)
        s, g = self._snap(free, s, snap_m), self._snap(free, g, snap_m)
        if s is None or g is None:
            return None
        idx = -np.ones(mask.shape, int)
        idx[free] = np.arange(free.sum())
        rows, cols, wts = [], [], []
        for dx, dy, w in ((1, 0, 1.0), (0, 1, 1.0), (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2))):
            a = idx[max(0, -dx):nx - max(0, dx), max(0, -dy):ny - max(0, dy)]
            b = idx[max(0, dx):max(0, dx) + a.shape[0], max(0, dy):max(0, dy) + a.shape[1]]
            ok = (a >= 0) & (b >= 0)
            rows.append(a[ok]); cols.append(b[ok]); wts.append(np.full(ok.sum(), w * RES))
        n = int(free.sum())
        G = coo_matrix((np.concatenate(wts), (np.concatenate(rows), np.concatenate(cols))), shape=(n, n)).tocsr()
        dist, pred = dijkstra(G, directed=False, indices=idx[s], return_predecessors=True)
        gi = idx[g]
        if not np.isfinite(dist[gi]):
            return None
        cells = np.argwhere(free)
        chain, k = [], gi
        while k >= 0:
            chain.append(k)
            k = pred[k]
        pts = [(float(self.xs[cells[c][0]]), float(self.ys[cells[c][1]])) for c in reversed(chain)]
        L = float(dist[gi]) + math.hypot(start[0] - pts[0][0], start[1] - pts[0][1]) + math.hypot(goal[0] - pts[-1][0], goal[1] - pts[-1][1])
        return Path2D([tuple(start[:2])] + pts + [tuple(goal[:2])], L)

    @staticmethod
    def _snap(free, c, snap_m):
        i, j = c
        if 0 <= i < free.shape[0] and 0 <= j < free.shape[1] and free[i, j]:
            return c
        r = int(snap_m / RES)
        best = None
        for di in range(-r, r + 1):
            for dj in range(-r, r + 1):
                a, b = i + di, j + dj
                if 0 <= a < free.shape[0] and 0 <= b < free.shape[1] and free[a, b]:
                    d = di * di + dj * dj
                    if best is None or d < best[0]:
                        best = (d, (a, b))
        return best[1] if best else None

    def _annotate(self, p: Path2D, ignore=()):
        dpts = {k: v["xy"] for k, v in self.gt["doors"].items()}
        doors = set()
        top = 0.0
        for x, y in p.points[::2]:
            for k, (dx, dy) in dpts.items():
                if math.hypot(x - dx, y - dy) < 0.3:
                    doors.add(k)
            p.min_person_m = min(p.min_person_m, self.nearest_person(x, y))
            for o in self.gt["objects"]:
                if o["name"] not in ignore and self._pt_fp_dist(x, y, o) < self.cfg["flight"]["footprint_radius_m"]:
                    top = max(top, o["top"])
            for pl in self.gt["platforms"]:
                if pl["name"] not in ignore and float(_rect_dist(np.array(x), np.array(y), pl["rect"])) < self.cfg["flight"]["footprint_radius_m"]:
                    top = max(top, pl["top"])
        p.doors, p.obstacle_top_m = sorted(doors), top
        return p

    # ------------------------------------------------------------------ legs
    def walk_path(self, start, goal, target=None):
        if self.surface(*start[:2])[0] != "floor" or self.surface(*goal[:2])[0] != "floor":
            return None                                   # the legs cannot climb onto / off a platform
        p = self.shortest(self.walk_mask(ignore=(target,) if target else ()), start, goal)
        return self._annotate(p, ignore=(target,) if target else ()) if p else None

    def fly_path(self, start, goal, target=None):
        """Best constant-level flight: shortest time over the allowed levels (>= start / goal surface + clearance)."""
        f, sp = self.cfg["flight"], self.speeds
        clr = f["obstacle_clearance_m"]
        s_top = self.surface(*start[:2])[2]
        kind, gname, g_top = self.surface(*goal[:2])
        ignore = tuple(n for n in (target, gname) if n)
        s_name = self.surface(*start[:2])[1]
        if s_name:
            ignore += (s_name,)
        need = max(f["takeoff_altitude_m"], s_top + clr, g_top + clr)
        best = None
        for lev in FLY_LEVELS:
            if lev < need - 1e-9 or lev > self.cap() + 1e-9:
                continue
            p = self.shortest(self.fly_mask(lev, ignore=ignore), start, goal)
            if p is None:
                continue
            t = p.length / sp["fly_mps"] + 2 * lev / sp["climb_mps"]
            if best is None or t < best[0]:
                p.level = lev
                best = (t, p)
        if best is None:
            return None
        p = self._annotate(best[1], ignore=tuple(n for n in (target, s_name) if n))
        p.obstacle_top_m = max(p.obstacle_top_m, g_top, s_top)
        return p

    def leg(self, start, goal, target=None, user_pref=None, home=None):
        """-> (LegInfo, walk Path2D | None, fly Path2D | None). home: (x, y) for the walk-home reserve rule."""
        w = self.walk_path(start, goal, target)
        fl = self.fly_path(start, goal, target)
        goal_room = self.room_of(*goal[:2])
        via_avoid = goal_room in self.avoid or self.room_of(*start[:2]) in self.avoid
        ok, _ = self.landing_clear(goal[0], goal[1], target=target)
        door_w = {k: v["width"] for k, v in self.gt["doors"].items()}
        fly_len = fl.length if fl else None
        fly_top = fl.obstacle_top_m if fl else 0.0
        if fl is None:
            # no level works: if the reason is the height cap, say so (decide() reports the altitude limit)
            top = max(self.surface(*start[:2])[2], self.surface(*goal[:2])[2])
            if top + self.cfg["flight"]["obstacle_clearance_m"] > self.cap() + 1e-9:
                fly_len = math.hypot(goal[0] - start[0], goal[1] - start[1])
                fly_top = top
        info = LegInfo(
            walk_length_m=w.length if w else None,
            fly_length_m=fly_len,
            walk_min_width_m=min([door_w[d] for d in w.doors] or [10.0]) if w else 10.0,
            fly_min_width_m=min([door_w[d] for d in fl.doors] or [10.0]) if fl else 10.0,
            fly_obstacle_top_m=fly_top,
            fly_ceiling_m=self.ceiling_m,
            fly_min_person_dist_m=fl.min_person_m if fl else 1e9,
            landing_clear=ok,
            via_avoided_room=via_avoid,
            user_pref=user_pref)
        if home is not None:
            hp = self.walk_path(goal, home)
            info.home_walk_m = hp.length if hp else None
        return info, w, fl
