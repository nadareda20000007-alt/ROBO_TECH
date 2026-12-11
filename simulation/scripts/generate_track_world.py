#!/usr/bin/env python3
"""Generate worlds/track_open_world.sdf  (Gazebo Harmonic, SDF 1.9).

TRACK + OPEN GROUND ONLY: no robot, no walls, no enclosure.
Every position below was measured (in pixels) from the plan image of the track
and is converted to metres with PX_PER_M.

World frame: origin (0, 0) = centre of the yellow start line,
+x = image right (driving direction across the start line), +y = image up.

Usage:  python3 scripts/generate_track_world.py > worlds/track_open_world.sdf
"""
import math
import sys
import xml.etree.ElementTree as ET

# ---- scale: the plan image has no dimensions, so this is the one assumption ----
PX_PER_M = 60.0               # 60 px = 1 m  ->  track ~19 m long, bottom corridor ~1.45 m
ORIGIN_PX = (635.5, 858.0)    # centre of the start line in the image

# ---- sizes in metres ----
LINE_W, LINE_T = 0.08, 0.006  # painted white line width / thickness
START_W, START_T = 0.06, 0.008
DASH_LEN = 18.0 / PX_PER_M    # yellow dash length
BUOY_R, GATE_R = 0.10, 0.12
BUOY_H, GATE_H = 0.30, 0.40
WP_R, WP_H = 0.15, 0.02
GROUND_SIZE = 100.0           # wide open ground around the track

# ---- white lines: ordered pixel polylines (both are OPEN: the top is open) ----
OUTER_PX = [
    (418, 489), (223, 492), (160, 510), (128, 525), (110, 538), (98, 552), (88, 571),
    (86, 659), (77, 732), (78, 753), (88, 788), (97, 802), (116, 821), (186, 862),
    (241, 903), (635, 902), (1117, 903), (1135, 900), (1177, 863), (1187, 849),
    (1196, 826), (1197, 793), (1185, 755), (1184, 737), (1183, 667), (1188, 663),
    (1208, 626), (1215, 601), (1215, 583), (1207, 554), (1175, 503), (1141, 471),
    (1118, 464), (1058, 465), (1027, 461), (954, 476),
]
INNER_PX = [
    (418, 541), (313, 538), (296, 542), (260, 540), (224, 546), (194, 555), (168, 568),
    (151, 584), (143, 605), (149, 662), (153, 693), (153, 733), (161, 762), (172, 780),
    (186, 794), (221, 813), (543, 815), (1097, 815), (1112, 808), (1125, 796),
    (1130, 782), (1129, 768), (1123, 756), (1123, 669), (1140, 630), (1140, 609),
    (1128, 576), (1115, 557), (1099, 541), (1070, 526), (1047, 524), (996, 533),
    (971, 533), (958, 529),
]

# ---- objects (pixel centres) ----
RED_PX = [
    (88, 723), (101, 712), (101, 603), (105, 792), (112, 551), (113, 723), (119, 785),
    (120, 659), (132, 779), (136, 660), (180, 811), (193, 822), (214, 541), (214, 822),
    (214, 525), (248, 875), (248, 890), (248, 859), (275, 503), (1073, 513),
    (1083, 500), (1097, 856), (1137, 737), (1146, 643), (1161, 534), (1164, 819),
    (1174, 527), (1174, 686),
]
WHITE_PX = [(343, 516), (1012, 497), (1171, 598)]
WAYPOINTS_PX = [(950, 503), (695, 604), (419, 516)]            # No.1, No.2, No.3
START_GATES_PX = {"top": (635.5, 792), "bottom": (635.5, 924)}  # ends of the start line
WP1_MARKER_PX = (987, 488)                                      # blue marker next to No.1
DASH_Y_PX = [800.0, 828.5, 857.5, 886.5, 914.5]                 # yellow dash centres

C_GROUND = (0.35, 0.35, 0.38)   # asphalt grey; use (0.10, 0.45, 0.80) for the blue "pool" look
C_WHITE = (1.0, 1.0, 1.0)
C_YELLOW = (1.0, 0.85, 0.0)
C_RED = (0.90, 0.05, 0.05)
C_BLUE = (0.15, 0.40, 1.0)
C_BLACK = (0.05, 0.05, 0.05)


def W(p):
    """pixel -> world metres (origin at the start-line centre, y up)."""
    return ((p[0] - ORIGIN_PX[0]) / PX_PER_M, (ORIGIN_PX[1] - p[1]) / PX_PER_M)


def f(*v):
    return " ".join(f"{x:.4f}" for x in v)


def material(rgb):
    return (f"<material><ambient>{f(*rgb)} 1</ambient><diffuse>{f(*rgb)} 1</diffuse>"
            f"<specular>0.1 0.1 0.1 1</specular></material>")


def static_model(name, body, pose=None):
    p = f"\n      <pose>{f(*pose)} 0 0 0</pose>" if pose else ""
    return (f'    <model name="{name}">\n      <static>true</static>{p}\n'
            f"{body}\n    </model>")


def box_link(name, cx, cy, sx, sy, sz, rgb, yaw=0.0):
    return (f'      <link name="{name}">\n'
            f"        <pose>{f(cx, cy, sz / 2)} 0 0 {yaw:.6f}</pose>\n"
            f'        <visual name="visual"><geometry><box><size>{f(sx, sy, sz)}</size></box>'
            f"</geometry>{material(rgb)}</visual>\n      </link>")


def disc_link(name, cx, cy, r, h, rgb):
    return (f'      <link name="{name}">\n'
            f"        <pose>{f(cx, cy, h / 2)} 0 0 0</pose>\n"
            f'        <visual name="visual"><geometry><cylinder><radius>{r:.4f}</radius>'
            f"<length>{h:.4f}</length></cylinder></geometry>{material(rgb)}</visual>\n"
            f"      </link>")


def polyline_links(prefix, pts_px):
    """Chain of box segments + a disc at every vertex, so corners have no gaps."""
    pts = [W(p) for p in pts_px]
    links = []
    for i, ((x1, y1), (x2, y2)) in enumerate(zip(pts, pts[1:])):
        length = math.hypot(x2 - x1, y2 - y1)
        assert length > 1e-3, f"zero-length segment in {prefix} at {i}"
        links.append(box_link(f"{prefix}_seg_{i:02d}", (x1 + x2) / 2, (y1 + y2) / 2,
                              length, LINE_W, LINE_T, C_WHITE, math.atan2(y2 - y1, x2 - x1)))
    for i, (x, y) in enumerate(pts):
        links.append(disc_link(f"{prefix}_pt_{i:02d}", x, y, LINE_W / 2, LINE_T, C_WHITE))
    return links


def cone_model(name, p_px, r, h, rgb):
    x, y = W(p_px)
    geom = f"<geometry><cone><radius>{r:.3f}</radius><length>{h:.3f}</length></cone></geometry>"
    body = (f'      <link name="link">\n'
            f'        <collision name="collision">{geom}</collision>\n'
            f'        <visual name="visual">{geom}{material(rgb)}</visual>\n'
            f"      </link>")
    return static_model(name, body, (x, y, h / 2))


def waypoint_model(name, p_px):
    """Flat black pad, visual only, so anything can drive over it."""
    x, y = W(p_px)
    body = (f'      <link name="link">\n'
            f'        <visual name="visual"><geometry><cylinder><radius>{WP_R:.3f}</radius>'
            f"<length>{WP_H:.3f}</length></cylinder></geometry>{material(C_BLACK)}</visual>\n"
            f"      </link>")
    return static_model(name, body, (x, y, WP_H / 2))


def build():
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

    lines = polyline_links("outer", OUTER_PX) + polyline_links("inner", INNER_PX)
    models.append(static_model("track_white_lines", "\n".join(lines)))

    dashes = []
    for i, y_px in enumerate(DASH_Y_PX):
        x, y = W((ORIGIN_PX[0], y_px))
        dashes.append(box_link(f"dash_{i + 1}", x, y, START_W, DASH_LEN, START_T, C_YELLOW))
    models.append(static_model("start_line", "\n".join(dashes)))

    for where, p in START_GATES_PX.items():
        models.append(cone_model(f"start_line_buoy_{where}", p, GATE_R, GATE_H, C_BLUE))
    for i, p in enumerate(WAYPOINTS_PX, 1):
        models.append(waypoint_model(f"waypoint_no_{i}", p))
    models.append(cone_model("waypoint_no_1_marker_blue", WP1_MARKER_PX, GATE_R, GATE_H, C_BLUE))
    for i, p in enumerate(RED_PX, 1):
        models.append(cone_model(f"red_buoy_{i:02d}", p, BUOY_R, BUOY_H, C_RED))
    for i, p in enumerate(WHITE_PX, 1):
        models.append(cone_model(f"white_buoy_{i:02d}", p, BUOY_R, BUOY_H, C_WHITE))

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
    for m in root.iter("model"):
        links = [l.get("name") for l in m.iter("link")]
        assert len(links) == len(set(links)), f"duplicate link names in {m.get('name')}"
    print(f"{len(names)} models written", file=sys.stderr)
    print(sdf)