#!/usr/bin/env python3
"""Generate worlds/track_open_world.sdf  (Gazebo Harmonic, SDF 1.9).

Track + open ground only: no walls, no robot.
World frame: origin (0, 0) = centre of the yellow start line,
+x = driving direction across the start line, +y = towards the top of the track.

Usage:  python3 scripts/generate_track_world.py > worlds/track_open_world.sdf
"""
import sys
import xml.etree.ElementTree as ET

SCALE = 1.0  # resizes the whole layout (positions/lengths), not buoy or line sizes

# ---- layout in metres at SCALE = 1 (measured from the reference image) -----
OUTER_W, OUTER_H = 10.0, 6.0   # outer white rectangle
SIDE = 1.25                    # left / right corridor width
BOTTOM = 2.10                  # bottom corridor width (the start line spans it)
TOP = 1.10                     # top corridor width
GAP_W = 1.25                   # opening in the inner box (bottom-left corner)

LINE_W, LINE_T = 0.10, 0.006   # painted line width / thickness
START_T = 0.008                # yellow line sits slightly above the white ones
BUOY_R, GATE_R = 0.08, 0.10
WP_R, WP_H = 0.20, 0.02
GROUND_SIZE = 100.0            # wide open ground, nothing around the track

# Object positions: x right, y up, measured from the OUTER-BOTTOM-CENTRE.
RED = [
    (-4.70, 5.85), (-4.70, 5.50),
    (-4.85, 4.00), (-4.65, 4.00),
    (-4.85, 3.20),
    (-4.80, 2.40), (-4.65, 2.20), (-4.45, 2.05),
    (-4.00, 1.90), (-3.70, 1.70),
    (-2.85, 0.95), (-2.85, 0.65), (-2.85, 0.40),
    (3.55, 5.90), (3.45, 5.70),
    (4.75, 5.25), (4.70, 4.95),
    (4.30, 4.15), (4.40, 2.70), (4.25, 1.40), (2.70, 0.60),
]
WHITE = [(-3.40, 5.85), (4.55, 5.90)]
GATES = [(0.0, 0.0), (0.0, BOTTOM), (4.75, 5.75)]
WAYPOINTS = [(4.375, 5.45), (0.0, 3.50), (-4.375, 5.45)]  # WP1, WP2, WP3

C_GROUND = (0.10, 0.45, 0.80)
C_WHITE = (1.0, 1.0, 1.0)
C_YELLOW = (1.0, 0.85, 0.0)
C_RED = (0.90, 0.05, 0.05)
C_BLUE = (0.15, 0.40, 1.0)
C_BLACK = (0.05, 0.05, 0.05)


def P(x, y):
    """Track coords (from outer-bottom-centre) -> world coords (start-line centre)."""
    return x * SCALE, (y - BOTTOM / 2) * SCALE


def f(*v):
    return " ".join(f"{x:.4f}" for x in v)


def material(rgb):
    return (f"<material><ambient>{f(*rgb)} 1</ambient><diffuse>{f(*rgb)} 1</diffuse>"
            f"<specular>0.1 0.1 0.1 1</specular></material>")


def static_model(name, body, pose=None):
    p = f"\n      <pose>{f(*pose)} 0 0 0</pose>" if pose else ""
    return (f'    <model name="{name}">\n      <static>true</static>{p}\n'
            f"{body}\n    </model>")


def box_link(name, cx, cy, sx, sy, sz, rgb):
    return (f'        <link name="{name}">\n'
            f"          <pose>{f(cx, cy, sz / 2)} 0 0 0</pose>\n"
            f'          <visual name="visual">\n'
            f"            <geometry><box><size>{f(sx, sy, sz)}</size></box></geometry>\n"
            f"            {material(rgb)}\n"
            f"          </visual>\n        </link>")


def hstrip(name, y, x1, x2, ext1=True, ext2=True):
    a = x1 - (LINE_W / 2 if ext1 else 0)
    b = x2 + (LINE_W / 2 if ext2 else 0)
    return box_link(name, (a + b) / 2, y, b - a, LINE_W, LINE_T, C_WHITE)


def vstrip(name, x, y1, y2, ext1=True, ext2=True):
    a = y1 - (LINE_W / 2 if ext1 else 0)
    b = y2 + (LINE_W / 2 if ext2 else 0)
    return box_link(name, x, (a + b) / 2, LINE_W, b - a, LINE_T, C_WHITE)


def sphere_model(name, x, y, r, rgb):
    geom = f"<geometry><sphere><radius>{r:.3f}</radius></sphere></geometry>"
    body = (f'      <link name="link">\n'
            f'        <collision name="collision">{geom}</collision>\n'
            f'        <visual name="visual">{geom}{material(rgb)}</visual>\n'
            f"      </link>")
    return static_model(name, body, (x, y, r))


def waypoint_model(name, x, y):
    """Flat black pad, visual only so the rover can drive over it."""
    body = (f'      <link name="link">\n'
            f'        <visual name="visual"><geometry><cylinder><radius>{WP_R:.3f}</radius>'
            f"<length>{WP_H:.3f}</length></cylinder></geometry>{material(C_BLACK)}</visual>\n"
            f"      </link>")
    return static_model(name, body, (x, y, WP_H / 2))


def build():
    # --- key lines (world coords) ---
    ox0, oy0 = P(-OUTER_W / 2, 0)
    ox1, oy1 = P(OUTER_W / 2, OUTER_H)
    ix0, iy0 = P(-OUTER_W / 2 + SIDE, BOTTOM)
    ix1, iy1 = P(OUTER_W / 2 - SIDE, OUTER_H - TOP)
    gap_end = ix0 + GAP_W * SCALE  # right end of the opening

    strips = [
        hstrip("outer_bottom", oy0, ox0, ox1),
        hstrip("outer_top", oy1, ox0, ox1),
        vstrip("outer_left", ox0, oy0, oy1),
        vstrip("outer_right", ox1, oy0, oy1),
        hstrip("inner_top", iy1, ix0, ix1),
        vstrip("inner_left", ix0, iy0, iy1),
        vstrip("inner_right", ix1, iy0, iy1),
        hstrip("inner_bottom", iy0, gap_end, ix1, ext1=False),  # left part is the opening
    ]

    models = []

    ground = (f'      <link name="link">\n'
              f'        <collision name="collision"><geometry><plane><normal>0 0 1</normal>'
              f"<size>{GROUND_SIZE:.1f} {GROUND_SIZE:.1f}</size></plane></geometry>"
              f"<surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>"
              f"</collision>\n"
              f'        <visual name="visual"><geometry><plane><normal>0 0 1</normal>'
              f"<size>{GROUND_SIZE:.1f} {GROUND_SIZE:.1f}</size></plane></geometry>"
              f"{material(C_GROUND)}</visual>\n      </link>")
    models.append(static_model("ground_plane", ground))
    models.append(static_model("track_borders", "\n".join(strips)))

    sx, sy0 = P(0, 0)
    _, sy1 = P(0, BOTTOM)
    start = box_link("link", sx, (sy0 + sy1) / 2, LINE_W, sy1 - sy0, START_T, C_YELLOW)
    models.append(static_model("start_line", start))

    for i, (x, y) in enumerate(GATES, 1):
        models.append(sphere_model(f"gate_marker_{i:02d}", *P(x, y), GATE_R, C_BLUE))
    for i, (x, y) in enumerate(WAYPOINTS, 1):
        models.append(waypoint_model(f"waypoint_{i}", *P(x, y)))
    for i, (x, y) in enumerate(RED, 1):
        models.append(sphere_model(f"red_buoy_{i:02d}", *P(x, y), BUOY_R, C_RED))
    for i, (x, y) in enumerate(WHITE, 1):
        models.append(sphere_model(f"white_buoy_{i:02d}", *P(x, y), BUOY_R, C_WHITE))

    return f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="track_open_world">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.62 0.78 0.95 1</background>
      <shadows>true</shadows>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.2 -1.0</direction>
    </light>

{chr(10).join(models)}
  </world>
</sdf>
"""


if __name__ == "__main__":
    sdf = build()
    root = ET.fromstring(sdf)  # well-formedness check
    names = [m.get("name") for m in root.iter("model")]
    assert len(names) == len(set(names)), "duplicate model names"
    print(f"{len(names)} models written", file=sys.stderr)
    print(sdf)