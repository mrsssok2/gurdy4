#!/usr/bin/env python3
"""Generate `lab4_air` (Gurdy 4.0): Gurdy 3.0's lab4 room layout (same rooms, doors, 1.0 m doorways) with features
that make FLYING NEEDED or faster. Gurdy 3.0's lab4 itself is not touched (this script only copies its layout numbers;
it imports nothing from ~/projects/gurdy3).

    .venv/bin/python scripts/gen_world_lab4_air.py           # writes the SDF, places, ground truth
    .venv/bin/python scripts/gen_world_lab4_air.py --check   # exit 1 if the committed files are out of date

Layout (metres; robot spawns at the origin in room A facing +x; map frame = world frame):

    y=6  +------------------------+---------------------------+
         | room C                 | room D        [ SHELF 1.0 m, can on top ]
         |  yellow box   [TABLE]  |   red barrel  (corridor y 4.4-5.2)
         |  extinguisher  0.75 m  : ##### floor clutter ######|lane     clutter 0.2-0.25 m boxes, gaps 0.25 m:
         |   red box on the table : ##### (x 2.15-5.0) ######| x 5-6  -> not walkable, blocks door D-C for walking
    y=2  +-- door C-A (-0.7, 2) --+------ door B-D (4, 2) ----+
         |  mannequin (-1.3, 1.0) |  blue barrel   ||TRENCH|| toolbox (mini, 80 g)
         |  R-> red box           |  (B west)      || 0.4 m|| blue box  (B east: walkable only
    y=-2 +------------------------+----------------++------++-+            from B east itself)
        x=-2                     x=2             x=4.2  x=4.6  x=6

* Walls are 2.5 m high (a real room) with 1.0 m x 2.0 m doorways (lintel 2.0-2.5 m). The flight cap is
  min(1.5, 2.5 - 0.4) = 1.5 m. In lab4 (1.0 m walls) it was 0.6 m.
* The trench: x 4.2-4.6 across all of room B, 0.3 deep. The legs cannot cross it (0.4 m gap). The 2D LiDAR does NOT
  see it: walking has to know it from the map / ground truth or the down camera (honest limit).
* The shelf (top 1.0 m) and the table (top 0.75 m) can only be reached by flying. Their tops are big enough to land on
  (clear radius 0.35 m).
* The mannequin stands for a person. It is 1.17 m from door C-A: walking through is allowed (>= 1.0 m), flying through
  is not (>= 1.5 m).
"""
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OUT_SDF = ROOT / "ros2_ws/src/gurdy4_bringup/worlds/lab4_air.sdf"
OUT_PLACES = ROOT / "maps/lab4_air.places.yaml"
OUT_GT = ROOT / "docs/data/lab4_air/lab4_air_gt.json"
# VARIANT lab4_air_fetch: the same world + ONE floor box the body can land over (VLN "pick up the green box"). The base
# lab4_air files stay byte-identical (--check); the worlds of the queued walk / vision checks and held-out claw v2
# (empty.sdf) are not touched.
OUT_FETCH_SDF = ROOT / "ros2_ws/src/gurdy4_bringup/worlds/lab4_air_fetch.sdf"
OUT_FETCH_GT = ROOT / "docs/data/lab4_air_fetch/lab4_air_fetch_gt.json"
# (name, class, colour, x, y, on, size, mass): the claw-mission box (50 x 50 x 40 mm, 80 g; <= 4.4 cm straddle height)
FETCH_EXTRA = [("box_fetch", "small_box", "green", 0.8, 0.8, "floor", (0.05, 0.05, 0.04), 0.080)]
# VARIANT lab4_air_landing (VLM landing check, flag vlm_landing_check): lab4_air + hazards that are in the Gazebo world
# ONLY, never in a ground truth / map (the robot plans on lab4_air's): only the camera check can catch them. They come
# from mission_tests.yaml vlm_landing_dev.hazards (committed before any run).
OUT_LANDING_SDF = ROOT / "ros2_ws/src/gurdy4_bringup/worlds/lab4_air_landing.sdf"
OUT_FRAMES_SDF = ROOT / "ros2_ws/src/gurdy4_bringup/worlds/lab4_air_frames.sdf"   # held-out VLM frames (vlm_frames_heldout)
TESTS_YAML = ROOT / "ros2_ws/src/gurdy4_modes/config/mission_tests.yaml"


def landing_hazards(key="vlm_landing_dev"):
    import yaml
    return yaml.safe_load(TESTS_YAML.read_text())[key]["hazards"]

X0, X1, Y0, Y1 = -2.0, 6.0, -2.0, 6.0
DIV_X, DIV_Y = 2.0, 2.0
WALL_T, WALL_H = 0.10, 2.5
DOOR_W, DOOR_H = 1.0, 2.0
FLOOR_T = 0.30                         # floor slabs: top at z = 0, the trench is FLOOR_T deep
DOORS = {"A-B": ("x", -0.7), "B-D": ("y", 4.0), "D-C": ("x", 4.2), "C-A": ("y", -0.7)}   # same as Gurdy 3.0 lab4
ROOMS = {"room A": (X0, Y0, DIV_X, DIV_Y), "room B": (DIV_X, Y0, X1, DIV_Y),
         "room C": (X0, DIV_Y, DIV_X, Y1), "room D": (DIV_X, DIV_Y, X1, Y1)}
ROOM_GOALS = {"room A": (0.0, 0.0), "room B": (3.3, 0.0), "room C": (0.0, 3.2), "room D": (5.5, 2.5)}   # free points
TRENCH = (4.2, -2.0, 4.6, 2.0)
SPAWN = (0.0, 0.0, 0.0)

# platforms: (name, class, rect, top z)
PLATFORMS = [
    ("shelf", "shelf", (4.0, 5.15, 5.0, 5.85), 1.0),
    ("table", "table", (0.0, 4.15, 1.2, 5.05), 0.75),
]
# big static objects: (name, class, colour, x, y, shape, size, height) shape box: size = (sx, sy); cyl: size = r
BIG = [
    ("red_box", "box", "red", -1.2, -1.3, "box", (0.35, 0.35), 0.35),
    ("blue_barrel", "barrel", "blue", 3.0, 1.2, "cyl", 0.25, 0.9),
    ("blue_box", "box", "blue", 5.3, -1.3, "box", (0.4, 0.4), 0.4),
    ("yellow_box", "box", "yellow", -1.3, 5.0, "box", (0.35, 0.35), 0.35),
    ("extinguisher", "fire_extinguisher", "red", -1.4, 3.0, "cyl", 0.08, 0.5),
    ("red_barrel", "barrel", "red", 2.8, 5.45, "cyl", 0.25, 0.9),
]
# clutter field in room D: low boxes in a grid; gaps < 0.55 m walking width; tops > 0.05 m step
CLUTTER_RECT = (2.15, 2.8, 5.0, 4.4)
CLUTTER_BOX, CLUTTER_GAP = 0.30, 0.25
# small pickable objects (dynamic): (name, class, colour, x, y, on, size (w, d, h), mass)
SMALL = [
    ("can_shelf", "can", "red", 4.5, 5.5, "shelf", (0.066, 0.066, 0.12), 0.060),
    ("box_table", "small_box", "red", 0.6, 4.6, "table", (0.05, 0.05, 0.05), 0.050),
    ("toolbox_trench", "mini_toolbox", "yellow", 5.3, 0.3, "floor", (0.12, 0.05, 0.095), 0.080),
    ("cone_a", "mini_cone", "orange", 1.2, -1.2, "floor", (0.08, 0.08, 0.10), 0.030),
]
PEOPLE = [("mannequin", -1.3, 1.0, 0.20, 1.7)]

COL = {"green": (0.15, 0.70, 0.20), "red": (0.85, 0.10, 0.10), "blue": (0.10, 0.25, 0.85), "yellow": (0.90, 0.80, 0.10), "orange": (0.95, 0.5, 0.1),
       "grey": (0.6, 0.6, 0.6), "wood": (0.55, 0.38, 0.22), "wall": (0.85, 0.85, 0.80), "floor": (0.7, 0.7, 0.7),
       "skin": (0.93, 0.80, 0.68), "brown": (0.60, 0.45, 0.28)}


def room_of(x, y):
    for n, (a, b, c, d) in ROOMS.items():
        if a <= x <= c and b <= y <= d:
            return n
    return None


def door_points():
    return {k: ((DIV_X, c) if axis == "x" else (c, DIV_Y)) for k, (axis, c) in DOORS.items()}


def walls():
    """[(name, rect (x0, y0, x1, y1), z0, z1)]: full-height pieces + lintels over the doorways."""
    w = WALL_T / 2
    out = [("wall_south", (X0 - w, Y0 - w, X1 + w, Y0 + w), 0, WALL_H), ("wall_north", (X0 - w, Y1 - w, X1 + w, Y1 + w), 0, WALL_H),
           ("wall_west", (X0 - w, Y0, X0 + w, Y1), 0, WALL_H), ("wall_east", (X1 - w, Y0, X1 + w, Y1), 0, WALL_H)]
    for tag, lo, hi, door in (("low", Y0, DIV_Y, DOORS["A-B"][1]), ("high", DIV_Y, Y1, DOORS["D-C"][1])):
        g0, g1 = door - DOOR_W / 2, door + DOOR_W / 2
        out += [(f"div_x_{tag}_1", (DIV_X - w, lo, DIV_X + w, g0), 0, WALL_H), (f"div_x_{tag}_2", (DIV_X - w, g1, DIV_X + w, hi), 0, WALL_H),
                (f"lintel_x_{tag}", (DIV_X - w, g0, DIV_X + w, g1), DOOR_H, WALL_H)]
    for tag, lo, hi, door in (("left", X0, DIV_X, DOORS["C-A"][1]), ("right", DIV_X, X1, DOORS["B-D"][1])):
        g0, g1 = door - DOOR_W / 2, door + DOOR_W / 2
        out += [(f"div_y_{tag}_1", (lo, DIV_Y - w, g0, DIV_Y + w), 0, WALL_H), (f"div_y_{tag}_2", (g1, DIV_Y - w, hi, DIV_Y + w), 0, WALL_H),
                (f"lintel_y_{tag}", (g0, DIV_Y - w, g1, DIV_Y + w), DOOR_H, WALL_H)]
    return out


def clutter():
    out, x0, y0, x1, y1 = [], *CLUTTER_RECT
    step = CLUTTER_BOX + CLUTTER_GAP
    nx, ny = int((x1 - x0 + CLUTTER_GAP) // step), int((y1 - y0 + CLUTTER_GAP) // step)
    for i in range(nx):
        for j in range(ny):
            cx, cy = x0 + CLUTTER_BOX / 2 + i * step, y0 + CLUTTER_BOX / 2 + j * step
            h = 0.20 + 0.05 * ((i + j) % 2)
            out.append((f"clutter_{i}_{j}", cx, cy, h))
    return out


def floor_slabs():
    """Floor = slabs with top at z = 0 everywhere except the trench."""
    tx0, ty0, tx1, ty1 = TRENCH
    e = WALL_T
    return [("floor_west", (X0 - e, Y0 - e, tx0, Y1 + e)), ("floor_east", (tx1, Y0 - e, X1 + e, Y1 + e)),
            ("floor_trench_north", (tx0, ty1, tx1, Y1 + e))]


def validate():
    errs = []
    dp = door_points()
    for name, cls, col, x, y, shape, size, h in BIG:
        r = room_of(x, y)
        rad = size if shape == "cyl" else 0.5 * max(size)
        if r is None:
            errs.append(f"{name}: outside every room")
            continue
        a, b, c, d = ROOMS[r]
        if min(x - a, c - x, y - b, d - y) < 0.2 + rad:
            errs.append(f"{name}: too close to a wall")
        for k, (px, py) in dp.items():
            if math.hypot(x - px, y - py) < 0.8 + rad:
                errs.append(f"{name}: too close to doorway {k}")
    for name, cls, col, x, y, on, size, m in SMALL:
        if on != "floor":
            rect = {p[0]: p[2] for p in PLATFORMS}[on]
            if not (rect[0] + 0.1 <= x <= rect[2] - 0.1 and rect[1] + 0.1 <= y <= rect[3] - 0.1):
                errs.append(f"{name}: not on its platform")
        if m > 0.100:
            errs.append(f"{name}: heavier than the 100 g flight limit")
    tx0, _, tx1, _ = TRENCH
    if tx1 - tx0 < 0.3:
        errs.append("trench narrower than 0.3 m: legs might cross it")
    for n, x, y, r, h in PEOPLE:
        if math.hypot(x - SPAWN[0], y - SPAWN[1]) < 1.5:
            errs.append(f"{n}: within 1.5 m of the spawn (takeoff at spawn would be refused)")
    return errs


# ------------------------------------------------------------------ SDF
def _static(name, cx, cy, z, geom, rgb):
    r, g, b = rgb
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{cx:.3f} {cy:.3f} {z:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry>{geom}</geometry></collision>
        <visual name="visual"><geometry>{geom}</geometry>
          <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material></visual>
      </link>
    </model>
"""


def _box(sx, sy, sz):
    return f"<box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box>"


def _dynamic(name, cx, cy, z, size, mass, rgb, cyl=False):
    w, d, h = size
    if cyl:
        geom = f"<cylinder><radius>{w / 2:.4f}</radius><length>{h:.4f}</length></cylinder>"
        ixx = iyy = mass * (3 * (w / 2) ** 2 + h * h) / 12
        izz = mass * (w / 2) ** 2 / 2
    else:
        geom = _box(w, d, h)
        ixx, iyy, izz = mass * (d * d + h * h) / 12, mass * (w * w + h * h) / 12, mass * (w * w + d * d) / 12
    r, g, b = rgb
    return f"""    <model name="{name}">
      <pose>{cx:.3f} {cy:.3f} {z:.4f} 0 0 0</pose>
      <link name="link">
        <inertial><mass>{mass}</mass><inertia><ixx>{ixx:.3e}</ixx><iyy>{iyy:.3e}</iyy><izz>{izz:.3e}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
        <collision name="collision"><geometry>{geom}</geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
        <visual name="visual"><geometry>{geom}</geometry>
          <material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material></visual>
      </link>
    </model>
"""


HEADER = """<?xml version="1.0"?>
<!-- GENERATED by scripts/gen_world_lab4_air.py - edit the script, not this file. -->
<!-- lab4_air (Gurdy 4.0): lab4 rooms with 2.5 m walls, a floor trench, a shelf and a table only reachable by flying,
     floor clutter that is faster to fly over, a mannequin near door C-A. NOT RUN in Gazebo yet. -->
<sdf version="1.10">
  <world name="lab4_air">
    <physics name="1ms" type="dart">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher"/>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
"""


def build(variant=None):
    note = {"fetch": f"+ {FETCH_EXTRA[0][0]} (5 cm box on the floor, VLN fetch target).",
            "landing": "+ landing hazards that are NOT in the map (VLM landing check; mission_tests.yaml vlm_landing_dev).",
            "frames": "+ held-out VLM frame hazards (mission_tests.yaml vlm_frames_heldout); never in the map."}
    parts = [HEADER if variant is None else HEADER.replace('<world name="lab4_air">', f'<world name="lab4_air_{variant}">')
             .replace("NOT RUN in Gazebo yet. -->", f"NOT RUN in Gazebo yet. -->\n<!-- VARIANT {variant}: {note[variant]} -->")]
    parts.append(_static("pit_floor", 2.0, 2.0, -FLOOR_T - 0.05, _box(X1 - X0 + 1, Y1 - Y0 + 1, 0.1), COL["grey"]))
    for name, (a, b, c, d) in floor_slabs():
        parts.append(_static(name, (a + c) / 2, (b + d) / 2, -FLOOR_T / 2, _box(c - a, d - b, FLOOR_T), COL["floor"]))
    for name, (a, b, c, d), z0, z1 in walls():
        parts.append(_static(name, (a + c) / 2, (b + d) / 2, (z0 + z1) / 2, _box(c - a, d - b, z1 - z0), COL["wall"]))
    for name, cls, (a, b, c, d), top in PLATFORMS:
        parts.append(_static(name, (a + c) / 2, (b + d) / 2, top / 2, _box(c - a, d - b, top), COL["wood"]))
    for name, cls, col, x, y, shape, size, h in BIG:
        geom = _box(size[0], size[1], h) if shape == "box" else f"<cylinder><radius>{size}</radius><length>{h}</length></cylinder>"
        parts.append(_static(name, x, y, h / 2, geom, COL[col]))
    for name, cx, cy, h in clutter():
        parts.append(_static(name, cx, cy, h / 2, _box(CLUTTER_BOX, CLUTTER_BOX, h), COL["grey"]))
    for name, x, y, r, h in PEOPLE:
        parts.append(_static(name, x, y, h / 2, f"<cylinder><radius>{r}</radius><length>{h}</length></cylinder>", COL["skin"]))
    tops = {p[0]: p[3] for p in PLATFORMS}
    for name, cls, col, x, y, on, size, m in SMALL:
        base = tops.get(on, 0.0)
        parts.append(_dynamic(name, x, y, base + size[2] / 2, size, m, COL[col], cyl=cls == "can"))
    if variant == "fetch":
        for name, cls, col, x, y, on, size, m in FETCH_EXTRA:
            od = ('      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">\n'
                  '        <odom_topic>/box/odom</odom_topic><odom_publish_frequency>20</odom_publish_frequency>'
                  '<dimensions>3</dimensions>\n      </plugin>\n    </model>\n')
            parts.append(_dynamic(name, x, y, size[2] / 2, size, m, COL[col]).replace("    </model>\n", od))
    if variant in ("landing", "frames"):
        for h in landing_hazards("vlm_landing_dev" if variant == "landing" else "vlm_frames_heldout"):
            if h["kind"] == "disc":
                geom, z = f"<cylinder><radius>{h['r']}</radius><length>{h['h']}</length></cylinder>", h["h"] / 2
            elif h["kind"] == "cyl":
                geom, z = f"<cylinder><radius>{h['r']}</radius><length>{h['h']}</length></cylinder>", h["h"] / 2
            elif h["kind"] == "sphere":
                geom, z = f"<sphere><radius>{h['r']}</radius></sphere>", h["r"]
            else:
                geom, z = _box(*h["size"]), h["size"][2] / 2
            parts.append(_static(f"hazard_{h['name']}", h["x"], h["y"], z, geom, COL[h["color"]]))
    parts.append("  </world>\n</sdf>\n")
    return "".join(parts)


def ground_truth(variant=None):
    tops = {p[0]: p[3] for p in PLATFORMS}
    objects = []
    for name, cls, col, x, y, shape, size, h in BIG:
        fp = {"shape": "cyl", "r": size} if shape == "cyl" else {"shape": "box", "size": list(size)}
        objects.append({"name": name, "class": cls, "color": col, "x": x, "y": y, "z0": 0.0, "top": h, "footprint": fp,
                        "room": room_of(x, y), "pickable": False, "on": "floor"})
    for name, cx, cy, h in clutter():
        objects.append({"name": name, "class": "clutter", "color": "grey", "x": round(cx, 4), "y": round(cy, 4), "z0": 0.0, "top": h,
                        "footprint": {"shape": "box", "size": [CLUTTER_BOX, CLUTTER_BOX]}, "room": room_of(cx, cy), "pickable": False, "on": "floor"})
    for name, cls, col, x, y, on, size, m in SMALL + (FETCH_EXTRA if variant == "fetch" else []):
        z0 = tops.get(on, 0.0)
        objects.append({"name": name, "class": cls, "color": col, "x": x, "y": y, "z0": z0, "top": round(z0 + size[2], 4),
                        "footprint": {"shape": "box", "size": [size[0], size[1]]}, "size": list(size), "mass": m,
                        "room": room_of(x, y), "pickable": True, "on": on})
    return {
        "world": "lab4_air" if variant is None else f"lab4_air_{variant}", "note": "GENERATED by scripts/gen_world_lab4_air.py",
        "bounds": [X0, X1, Y0, Y1], "spawn": list(SPAWN),
        "wall_height": WALL_H, "door_height": DOOR_H, "ceiling_m": WALL_H, "wall_thickness": WALL_T,
        "rooms": {k: list(v) for k, v in ROOMS.items()}, "room_goals": {k: list(v) for k, v in ROOM_GOALS.items()},
        "doors": {k: {"xy": list(door_points()[k]), "width": DOOR_W, "axis": a} for k, (a, _) in DOORS.items()},
        "walls": [{"name": n, "rect": [round(v, 4) for v in r], "z0": z0, "z1": z1} for n, r, z0, z1 in walls()],
        "floor_holes": [{"name": "trench", "rect": list(TRENCH), "depth": FLOOR_T}],
        "platforms": [{"name": n, "class": c, "rect": list(r), "top": t, "room": room_of((r[0] + r[2]) / 2, (r[1] + r[3]) / 2)}
                      for n, c, r, t in PLATFORMS],
        "objects": objects,
        "people": [{"name": n, "x": x, "y": y, "r": r, "h": h} for n, x, y, r, h in PEOPLE],
    }


def places():
    lines = ["# Named places for lab4_air (Gurdy 4.0; map frame = world frame, spawn at the origin in room A).",
             "# GENERATED by scripts/gen_world_lab4_air.py. Rooms are rectangles [xmin, ymin, xmax, ymax]; goal = a free floor point.",
             "map_id: lab4_air", "places:", "  home: {x: 0.0, y: 0.0, kind: waypoint}"]
    for n, r in ROOMS.items():
        g = ROOM_GOALS[n]
        lines.append(f"  {n}: {{rect: [{r[0]}, {r[1]}, {r[2]}, {r[3]}], kind: room, goal: [{g[0]}, {g[1]}]}}")
    for n, c, r, t in PLATFORMS:
        lines.append(f"  {n}: {{rect: [{r[0]}, {r[1]}, {r[2]}, {r[3]}], kind: platform, top: {t}}}")
    return "\n".join(lines) + "\n"


def outputs():
    return [(OUT_SDF, build()), (OUT_PLACES, places()), (OUT_GT, json.dumps(ground_truth(), indent=1) + "\n"),
            (OUT_FETCH_SDF, build("fetch")), (OUT_FETCH_GT, json.dumps(ground_truth("fetch"), indent=1) + "\n"),
            (OUT_LANDING_SDF, build("landing")), (OUT_FRAMES_SDF, build("frames"))]


if __name__ == "__main__":
    errs = validate()
    if errs:
        print("\n".join(errs))
        sys.exit(2)
    pairs = outputs()
    if "--check" in sys.argv:
        bad = [str(p) for p, t in pairs if not p.exists() or p.read_text() != t]
        print("up to date" if not bad else f"out of date: {bad}")
        sys.exit(1 if bad else 0)
    for p, t in pairs:
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(t)
        print(f"wrote {p.relative_to(ROOT)} ({len(t)} bytes)")
