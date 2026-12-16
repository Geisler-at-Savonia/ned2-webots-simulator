"""What lies on the table: vision sheets, conveyor belts and parts. It can be changed while the simulation runs.

The same texts describe the objects here and in the world files (tools/make_world.py).
All places are seen from the robot's base: x and y in metres, turn in degrees.

    sheet 1    node SHEET       workspace W1     sheet 2    node SHEET_2       workspace W2    ...
    belt 1     node CONVEYOR    ID_1, input DI5  belt 2     node CONVEYOR_2    ID_2, input DI4

A belt can carry the four clip-on markers of the real conveyor (node CLIPS, CLIPS_2). They make the place in front of
its sensor a workspace for the camera, C1 or C2, as the printed markers do for a sheet. Sensor and clips can be slid
along the belt together.
"""
from math import cos, degrees, radians, sin

import numpy as np

COLOURS = {"red": "0.80 0.06 0.06", "green": "0.05 0.50 0.16", "blue": "0.05 0.20 0.75"}
SHAPES = ("square", "circle")
MOST = {"sheet": 4, "belt": 2, "part": 12}
LYING = 0.006                               # height of a part's middle on the table
TABLE = (-0.30, 0.60, -0.40, 0.40)          # x from, to, y from, to
BASE = (-0.115, 0.105, -0.10, 0.10)         # the robot's foot
SHEET = (-0.105, 0.105, -0.105, 0.105)
BELT = (-0.41, 0.37, -0.105, 0.105)         # the whole conveyor with its motor, sensor and clips
BAND = (-0.35, 0.35, -0.065, 0.065)         # where a part can lie on it
PART = (-0.015, 0.015, -0.015, 0.015)
DOT = np.array([(-0.001, -0.001), (0.001, -0.001), (0.001, 0.001), (-0.001, 0.001)])
BELT_TOP = 0.060
# Marker centres, measured in the picture of the sheet (metres from its middle)
MARKERS = [(0.08724, 0.08726), (0.08725, -0.08702), (-0.08701, -0.08702), (-0.08701, 0.08726)]
SENSOR_AT = 0.12                            # the IR sensor's usual place along the belt, from its middle
# The clips on a belt, with the sensor between them: the distances between them along and across the belt, and which one
# is marker 1 (0 = in front on the sensor's side, then clockwise from above). Estimated from photos of our lab.
CLIPS = [0.11, 0.176, 0]
CLIP_TOP = 0.065                            # height of the markers: a little above the belt's surface


def node_name(kind, n):
    return f"PART_{n}" if kind == "part" else {"sheet": "SHEET", "belt": "CONVEYOR", "clips": "CLIPS", "eye": "EYE"}[kind] + (f"_{n}" if n > 1 else "")


def clip_spots(clips):
    """The centres of the four markers, seen from the sensor's place on the belt: marker 1 first, then clockwise from above."""
    along, across, first = clips
    spots = [(along / 2, -across / 2), (-along / 2, -across / 2), (-along / 2, across / 2), (along / 2, across / 2)]
    return spots[int(first):] + spots[:int(first)]


# ---------------------------------------------------------------------- the objects as Webots text
def sheet_text(n, at, turn, height=0.0):
    """The sheet with its printed markers. With a height it is a board: the paper lies on top of a box."""
    board = (f"""    DEF BOARD Pose {{ translation 0 0 {-height / 2 - 0.0005:.4f} children [ Shape {{ appearance PBRAppearance {{ baseColor 0.10 0.10 0.11 roughness 0.7 metalness 0 }}
      geometry Box {{ size 0.21 0.21 {height:.4f} }} }} ] }}
""" if height else "")
    body = (f"""
  boundingObject Pose {{ translation 0 0 {-height / 2 - 0.0005:.4f} children [ Box {{ size 0.21 0.21 {height:.4f} }} ] }}""" if height else "")
    return f"""DEF {node_name("sheet", n)} Solid {{
  translation {at}
  rotation 0 0 1 {turn}
  children [
{board}    Shape {{
      appearance PBRAppearance {{ baseColorMap ImageTexture {{ url "textures/workspace_1.jpg" repeatS FALSE repeatT FALSE filtering 4 }} roughness 1 metalness 0 }}
      geometry IndexedFaceSet {{
        coord Coordinate {{ point [ -0.105 0.105 0, -0.105 -0.105 0, 0.105 -0.105 0, 0.105 0.105 0 ] }}
        texCoord TextureCoordinate {{ point [ 0 0, 1 0, 1 1, 0 1 ] }}
        coordIndex [ 0 1 2 3 -1 ]
        texCoordIndex [ 0 1 2 3 -1 ]
      }}
      castShadows FALSE
    }}
  ]
  name "vision sheet W{n}"{body}
}}"""


def part_text(n, at, turn, colour, shape):
    form = "Box { size 0.03 0.03 0.012 }" if shape == "square" else "Cylinder { radius 0.015 height 0.012 subdivision 48 }"
    return f"""DEF PART_{n} Solid {{
  translation {at}
  rotation 0 0 1 {turn}
  children [
    DEF SHAPE_{n} Shape {{
      appearance PBRAppearance {{ baseColor {COLOURS[colour]} roughness 0.6 metalness 0 }}
      geometry {form}
    }}
  ]
  name "{n} {colour} {shape}"
  contactMaterial "part"
  boundingObject USE SHAPE_{n}
  physics Physics {{ density 1200 }}
}}"""


def belt_shapes(band):
    """The boxes and rods a belt and its sensor are made of: place, size or turn, and look. For the page's 3D view too."""
    black = "PBRAppearance { baseColor 0.05 0.05 0.06 roughness 0.6 metalness 0 }"
    metal = "PBRAppearance { baseColor 0.42 0.43 0.45 roughness 0.4 metalness 0.6 }"
    blue = "PBRAppearance { baseColor 0.04 0.22 0.72 roughness 0.6 metalness 0 }"
    yellow = "PBRAppearance { baseColor 0.95 0.62 0.02 roughness 0.5 metalness 0 }"
    boxes = [("0 0 0.0295", "0.69 0.138 0.059", black), ("0 0 0.0595", "0.70 0.14 0.001", band),
             ("0 0.0725 0.034", "0.66 0.005 0.030", metal), ("0 -0.0725 0.034", "0.66 0.005 0.030", metal),
             *((f"{x} {y} 0.031", "0.07 0.010 0.050", blue) for x in (-0.335, 0.335) for y in (-0.078, 0.078)),
             ("-0.39 0.045 0.040", "0.04 0.055 0.070", black)]
    rods = [(f"{x} 0 0.0315", "1 0 0 1.5708", 0.0275, 0.14, black) for x in (-0.345, 0.345)]
    eye_boxes = [("0 -0.087 0.045", "0.026 0.018 0.030", black), ("0 -0.094 0.066", "0.026 0.004 0.040", black)]
    eye_rods = [("0 -0.107 0.071", "1 0 0 1.40", 0.009, 0.050, yellow), ("0 -0.098 0.0695", "1 0 0 1.40", 0.013, 0.006, black)]
    return boxes, rods, eye_boxes, eye_rods


def belt_text(n, at, turn, sensor=SENSOR_AT, clips=None):
    """The belt runs along the node's x axis: forward = +x, away from the motor. Sizes are assumed, not measured."""
    band = (f'PBRAppearance {{ baseColorMap ImageTexture {{ url "textures/belt.png" }} textureTransform DEF BELT_TEXTURE'
            f'{f"_{n}" if n > 1 else ""} TextureTransform {{ scale 7 1 }} roughness 0.9 metalness 0 }}')
    boxes, rods, eye_boxes, eye_rods = belt_shapes(band)
    draw = lambda boxes, rods, gap: "\n".join(
        [f"{gap}Pose {{ translation {place} children [ Shape {{ appearance {look} geometry Box {{ size {size} }} }} ] }}"
         for place, size, look in boxes]
        + [f"{gap}Pose {{ translation {place} rotation {way} children [ Shape {{ appearance {look} geometry "
           f"Cylinder {{ radius {radius} height {length} }} }} ] }}" for place, way, radius, length, look in rods])
    return f"""DEF {node_name("belt", n)} Solid {{
  translation {at}
  rotation 0 0 1 {turn}
  children [
{draw(boxes, rods, "    ")}
    DEF {node_name("eye", n)} Pose {{
      translation {sensor:g} 0 0
      children [
{draw(eye_boxes, eye_rods, "        ")}
      ]
    }}{chr(10) + clips_text(n, sensor, clips) if clips else ""}
  ]
  name "conveyor belt {n} with IR sensor"
  contactMaterial "belt"
  boundingObject Pose {{ translation 0 0 0.03 children [ Box {{ size 0.74 0.15 0.06 }} ] }}
}}"""


def clips_text(n, sensor, clips):
    """The four clip-on markers as one object inside the belt. Its description keeps the numbers they were made from."""
    black = "PBRAppearance { baseColor 0.05 0.05 0.06 roughness 0.7 metalness 0 }"
    shapes, solid = [], []
    for k, (x, y) in enumerate(clip_spots(clips)):
        side = 0.074 if y > 0 else -0.074
        picture = "clip_marker_first.png" if k == 0 else "clip_marker.png"
        shapes += [f"Pose {{ translation {x:.4f} {side} 0.030 children [ Shape {{ appearance {black} geometry Box {{ size 0.030 0.022 0.022 }} }} ] }}",
                   f"Pose {{ translation {x:.4f} {y:.4f} 0.048 children [ Shape {{ appearance {black} geometry Box {{ size 0.010 0.012 0.026 }} }} ] }}",
                   f"Pose {{ translation {x:.4f} {y:.4f} {CLIP_TOP - 0.0022:.4f} children [ Shape {{ appearance {black} geometry Cylinder {{ radius 0.017 height 0.0042 }} }} ] }}",
                   f"Pose {{ translation {x:.4f} {y:.4f} {CLIP_TOP - 0.002:.4f} children [ Shape {{ appearance PBRAppearance {{ baseColorMap ImageTexture {{ "
                   f'url "textures/{picture}" filtering 4 }} roughness 1 metalness 0 }} geometry Cylinder {{ radius 0.0165 height 0.004 side FALSE bottom FALSE }} castShadows FALSE }} ] }}']
        solid.append(f"Pose {{ translation {x:.4f} {y:.4f} {CLIP_TOP - 0.0022:.4f} children [ Cylinder {{ radius 0.017 height 0.0042 }} ] }}")
    joined = "\n        "
    return f"""    DEF {node_name("clips", n)} Solid {{
      translation {sensor:g} 0 0
      children [
        {joined.join(shapes)}
      ]
      name "clip-on markers C{n}"
      description "{' '.join(f'{v:g}' for v in clips)}"
      boundingObject Group {{ children [
        {joined.join(solid)}
      ] }}
    }}"""


# ---------------------------------------------------------------------- rectangles on the table
def corners(box, x=0.0, y=0.0, turn=0.0):
    c, s = cos(radians(turn)), sin(radians(turn))
    return np.array([(x + c * a - s * b, y + s * a + c * b)
                     for a, b in ((box[0], box[2]), (box[1], box[2]), (box[1], box[3]), (box[0], box[3]))])


def overlap(one, two, gap=0.0):
    """Do two rectangles (four corners each) overlap, or come closer than `gap`?"""
    for shape in (one, two):
        for n in range(2):
            side = shape[n + 1] - shape[n]
            normal = np.array([-side[1], side[0]]) / np.hypot(*side)
            a, b = one @ normal, two @ normal
            if a.max() + gap <= b.min() or b.max() + gap <= a.min():
                return False
    return True


def flat_turn(m):
    return degrees(np.arctan2(m[1, 0], m[0, 0]))


class Scene:
    """The objects on the table, by kind and number: scene.nodes["sheet"][1]"""

    def __init__(self, robot):
        self.robot = robot
        me = robot.getSelf()
        self.base, self.spot = np.array(me.getOrientation()).reshape(3, 3), np.array(me.getPosition())
        self.nodes = {kind: {n: node for n in range(1, most + 1) if (node := robot.getFromDef(node_name(kind, n)))}
                      for kind, most in MOST.items()}
        self.looks = {n: tuple(node.getField("name").getSFString().split()[1:3]) for n, node in self.nodes["part"].items()}
        self.clips = {n: [float(v) for v in node.getField("description").getSFString().split()]
                      for n in self.nodes["belt"] if (node := robot.getFromDef(self.on_belt(n, "clips")))}
        self.sensors = {n: round(robot.getFromDef(self.on_belt(n, "eye")).getField("translation").getSFVec3f()[0], 4) for n in self.nodes["belt"]}
        self.heights = {n: max(0.0, round(node.getPosition()[2] - self.spot[2] - 0.0005, 4)) for n, node in self.nodes["sheet"].items()}
        self.names = {}                     # ("sheet", 1): the name of its workspace, when it is not the usual one

    @staticmethod
    def on_belt(n, what):
        return node_name("belt", n) + "." + node_name(what, n)

    # ------------------------------------------------------------------ where things are
    def place(self, kind, n):
        """x, y, z in metres and turn in degrees, seen from the robot's base."""
        node = self.nodes[kind][n]
        at = self.base.T @ (np.array(node.getPosition()) - self.spot)
        return (*map(float, at), flat_turn(self.base.T @ np.array(node.getOrientation()).reshape(3, 3)))

    def outline(self, kind, n, box=None):
        x, y, _, turn = self.place(kind, n)
        return corners(box or {"sheet": SHEET, "belt": BELT, "part": PART}[kind], x, y, turn)

    def targets(self):
        """Everything with four markers on it: the sheets, and the belts with clips."""
        return [("sheet", n) for n in sorted(self.nodes["sheet"])] + [("belt", n) for n in sorted(self.clips)]

    def name(self, kind, n):
        """The name of its workspace: W1, W2, … for sheets and C1, C2 for conveyors, unless it was given another one."""
        return self.names.get((kind, n)) or f"{'W' if kind == 'sheet' else 'C'}{n}"

    def markers(self, kind, n):
        """Where the four markers really are, seen from the robot's base."""
        x, y, _, turn = self.place(kind, n)
        c, s = cos(radians(turn)), sin(radians(turn))
        spots, height = (MARKERS, self.heights[n]) if kind == "sheet" else ([(a + self.sensors[n], b) for a, b in clip_spots(self.clips[n])], CLIP_TOP)
        return [np.array([x + c * a - s * b, y + s * a + c * b, height]) for a, b in spots]

    def layout(self):
        """Everything on the table, as it is kept in a file."""
        rows = {}
        for kind, nodes in self.nodes.items():
            rows[kind + "s"] = []
            for n in sorted(nodes):
                x, y, _, turn = self.place(kind, n)
                row = {"n": n, "x": round(x, 4), "y": round(y, 4), "turn": round(turn, 1)}
                if kind == "part":
                    row["colour"], row["shape"] = self.looks[n]
                if kind == "sheet" and self.heights[n]:
                    row["height"] = self.heights[n]
                if kind == "belt":
                    row["sensor"] = self.sensors[n]
                    row["markers"] = False if n not in self.clips else True if self.clips[n] == CLIPS else self.clips[n]
                if (kind, n) in self.names:
                    row["name"] = self.names[kind, n]
                rows[kind + "s"].append(row)
        return rows

    # ------------------------------------------------------------------ may it lie there?
    @staticmethod
    def box(kind, x, y, turn):
        return corners({"sheet": SHEET, "belt": BELT, "part": PART}[kind], x, y, turn)

    def off_table(self, kind, x, y, turn):
        """Why this kind of object can't lie there on an empty table, or an empty text."""
        me, name = self.box(kind, x, y, turn), {"sheet": "sheet", "belt": "conveyor", "part": "part"}[kind]
        if kind == "belt":                  # a conveyor may stand over the edge of the table, but not fall off
            inside = TABLE[0] + 0.05 <= x <= TABLE[1] - 0.05 and TABLE[2] + 0.05 <= y <= TABLE[3] - 0.05
        else:
            inside = (me.min(0) >= (TABLE[0] - 0.001, TABLE[2] - 0.001)).all() and (me.max(0) <= (TABLE[1] + 0.001, TABLE[3] + 0.001)).all()
        if not inside:
            return f"The {name} would not be on the table."
        return f"The robot stands there. Move the {name} further away from it." if overlap(me, corners(BASE)) else ""

    def problem(self, kind, n, x, y, turn):
        """Why this object can't be put there, or an empty text. `n` is left out of the comparison (None for a new one)."""
        me, why = self.box(kind, x, y, turn), self.off_table(kind, x, y, turn)
        if why:
            return why
        for other in self.nodes["belt"]:
            if (kind, n) == ("belt", other):
                continue
            if kind == "part" and self.on_band(other, x, y):
                break                       # a part on the belt is fine
            if overlap(me, self.outline("belt", other)):
                return "A conveyor stands there." + (" A part can lie on the dark band in its middle." if kind == "part" else "")
        if kind != "part":
            for other in self.nodes["sheet"]:
                if (kind, n) != ("sheet", other) and overlap(me, self.outline("sheet", other)):
                    return "A sheet lies there."
        else:
            for other in self.nodes["part"]:
                if other != n and np.hypot(*np.subtract(self.place("part", other)[:2], (x, y))) < 0.034:
                    return "Another part lies there."
        return ""

    def on_band(self, belt, x, y):
        bx, by, _, turn = self.place("belt", belt)
        c, s = cos(radians(turn)), sin(radians(turn))
        along, across = c * (x - bx) + s * (y - by), -s * (x - bx) + c * (y - by)
        return BAND[0] <= along <= BAND[1] and BAND[2] <= across <= BAND[3]

    # ------------------------------------------------------------------ changing it
    def number(self, kind, n):
        if n not in self.nodes[kind]:
            raise self.robot.Error(f"There is no {'conveyor' if kind == 'belt' else kind} {n} on the table.")
        return n

    def check(self, kind, n, x, y, turn):
        why = self.problem(kind, n, x, y, turn)
        if why:
            raise self.robot.Error(why)

    def put(self, kind, n, x, y, turn, height=None):
        """Set an object down there, without asking whether it fits."""
        node = self.nodes[kind][n]
        if height is None:
            height = {"sheet": lambda: 0.0005 + self.heights[n], "belt": lambda: 0.0, "part": lambda: LYING + self.surface(x, y)}[kind]()
        at = self.base @ [x, y, height] + self.spot
        node.getField("translation").setSFVec3f([float(v) for v in at])
        node.getField("rotation").setSFRotation([0, 0, 1, self.world_turn(turn)])
        if kind == "part":
            node.resetPhysics()

    def surface(self, x, y):
        """How high above the table a part lies here: on a belt, on a sheet with a height, or on the table itself."""
        if any(self.on_band(belt, x, y) for belt in self.nodes["belt"]):
            return BELT_TOP
        return max([self.heights[n] for n in self.nodes["sheet"] if overlap(DOT + (x, y), self.outline("sheet", n))], default=0.0)

    def world_turn(self, turn):
        return radians((turn + flat_turn(self.base) + 180) % 360 - 180)

    def move(self, kind, n, x, y, turn):
        """Move an object. Parts that lie on a sheet or a belt move with it; parts in the way of a belt are put aside."""
        self.check(kind, self.number(kind, n), x, y, turn)
        riders = []
        if kind != "part":
            ox, oy, _, old = self.place(kind, n)
            c, s = cos(radians(turn - old)), sin(radians(turn - old))
            for part in self.nodes["part"]:
                px, py, pz, pt = self.place("part", part)
                if self.on_band(n, px, py) if kind == "belt" else pz < self.heights[n] + 0.02 and overlap(DOT + (px, py), self.outline("sheet", n)):
                    dx, dy = px - ox, py - oy
                    riders.append((part, x + c * dx - s * dy, y + s * dx + c * dy, pt + turn - old, pz))
        if kind == "belt":
            self.make_room(x, y, turn, [rider[0] for rider in riders])
        self.put(kind, n, x, y, turn)
        for part, *place, pz in riders:
            self.put("part", part, *place, pz)
        self.settle()

    def settle(self):
        """One simulation step after a change. The robot looks at the table before it (the step must not use an object
        that is gone, or not know a new one) and after it (only then are the new places true)."""
        self.robot.table_changed()
        self.robot.tick()
        self.robot.table_changed()

    def make_room(self, x, y, turn, riders=()):
        """Put parts aside that lie where a conveyor is about to stand."""
        belt = corners(BELT, x, y, turn)
        away = [n for n in self.nodes["part"] if n not in riders and self.place("part", n)[2] < 0.15
                and overlap(self.outline("part", n), belt)]
        for n, spot in zip(away, self.free_spots(len(away), away, [belt])):
            self.put("part", n, *spot, 0.0)

    def free_spots(self, count, leave_out=(), avoid=()):
        """Places for parts on the bare table, in a row when there is room for one."""
        steps = [round(0.05 * n, 3) for n in range(6)]
        rows = [[(0.10 + d, y) for d in steps] for y in (0.22, -0.22, 0.34, -0.34)] + [[(-0.22, d - 0.125) for d in steps]]
        bare = lambda spot: self.bare(*spot, leave_out, avoid)
        rows.sort(key=lambda row: not all(map(bare, row[:count])))          # rows with enough room first
        xs = [0.15 + 0.05 * n for n in range(9)] + [-0.25, -0.20, -0.15, 0.0, 0.05, 0.10]
        free = []
        for spot in [spot for row in rows for spot in row] + [(x, -0.35 + 0.05 * n) for x in xs for n in range(15)]:
            if len(free) < count and all(np.hypot(*np.subtract(spot, other)) > 0.045 for other in free) and bare(spot):
                free.append(spot)
        return free

    def bare(self, x, y, leave_out=(), avoid=()):
        me = corners(PART, x, y)
        fixed = [self.outline(kind, n) for kind in ("sheet", "belt") for n in self.nodes[kind]] + [corners(BASE), *avoid]
        return (not any(overlap(me, outline, 0.005) for outline in fixed)
                and all(part in leave_out or np.hypot(*np.subtract(self.place("part", part)[:2], (x, y))) > 0.045
                        for part in self.nodes["part"]))

    def set_clips(self, n, clips):
        """Clip the four markers onto a belt, or take them off (None)."""
        node = self.nodes["belt"][self.number("belt", n)]
        old = self.robot.getFromDef(self.on_belt(n, "clips"))
        if old:
            old.remove()
        self.clips.pop(n, None)
        if clips:
            clips = list(CLIPS) if clips is True else [float(v) for v in clips[:2]] + [int(clips[2])]
            if not (0.04 <= clips[0] <= 0.30 and 0.04 <= clips[1] <= 0.30 and clips[2] in (0, 1, 2, 3)):
                raise self.robot.Error("The four markers can't be clipped onto the conveyor like this.")
            node.getField("children").importMFNodeFromString(-1, clips_text(n, self.sensors[n], clips))
            self.clips[n] = clips

    def set_sensor(self, n, sensor):
        """Slide the IR sensor, and the clips with it, to another place along the belt."""
        if not abs(sensor) <= 0.28:
            raise self.robot.Error("The sensor can be slid along the belt from -0.28 to 0.28 m, seen from the belt's middle.")
        self.sensors[self.number("belt", n)] = round(float(sensor), 4)
        for what in ("eye", "clips"):
            node = self.robot.getFromDef(self.on_belt(n, what))
            if node:
                node.getField("translation").setSFVec3f([float(sensor), 0.0, 0.0])

    def set_height(self, n, height):
        """Make a sheet a board of this height, or flat paper again (0)."""
        if not 0 <= height <= 0.10:
            raise self.robot.Error("A sheet can lie up to 0.10 m above the table.")
        x, y, _, turn = self.place("sheet", self.number("sheet", n))
        riders = [(part, self.place("part", part)) for part in self.nodes["part"]
                  if overlap(DOT + self.place("part", part)[:2], self.outline("sheet", n)) and self.place("part", part)[2] < self.heights[n] + 0.02]
        self.nodes["sheet"].pop(n).remove()
        self.create("sheet", n, x, y, turn, height=round(float(height), 4))
        for part, (px, py, _, pt) in riders:
            self.put("part", part, px, py, pt)

    def create(self, kind, n, x, y, turn, colour=None, shape=None, height=0.0):
        at = " ".join(f"{v:.5f}" for v in self.base @ [x, y, 1.0 if kind == "part" else 0.0] + self.spot)
        angle = f"{self.world_turn(turn):.6f}"
        if kind == "sheet":
            self.heights[n] = height
        text = (part_text(n, at, angle, colour, shape) if kind == "part" else sheet_text(n, at, angle, height) if kind == "sheet"
                else belt_text(n, at, angle))
        self.robot.getRoot().getField("children").importMFNodeFromString(-1, text)
        node = self.robot.getFromDef(node_name(kind, n))
        if node is None:
            raise self.robot.Error("Webots did not accept the new object.")
        self.nodes[kind][n] = node
        if kind == "part":
            self.looks[n] = (colour, shape)
        if kind == "belt":
            self.sensors[n] = SENSOR_AT
        self.put(kind, n, x, y, turn)

    def add(self, kind, x=None, y=None, turn=0.0, colour="red", shape="square"):
        """Put a new object on the table. Without a place it goes to the first free one. Returns its number."""
        n = next((k for k in range(1, MOST[kind] + 1) if k not in self.nodes[kind]), None)
        if n is None:
            what = {"sheet": "sheets", "belt": "conveyors", "part": "parts"}[kind]
            raise self.robot.Error(f"There are {MOST[kind]} {what} already, more are not possible.")
        if x is None:
            x, y, turn = self.free_place(kind)
        self.check(kind, None, x, y, turn)
        if kind == "belt":
            self.make_room(x, y, turn)
        self.create(kind, n, x, y, turn, colour, shape)
        if kind == "belt":
            self.set_clips(n, True)
        self.settle()
        return n

    def free_place(self, kind):
        if kind == "part":
            spots = self.free_spots(1)
            if spots:
                return (*spots[0], 0.0)
        elif kind == "sheet":               # facing the robot, and away from other sheets: the camera should see one at a time
            others = [self.place("sheet", n)[:2] for n in self.nodes["sheet"]]
            spots = [(r * cos(radians(way)), r * sin(radians(way)), float(way)) for r in (0.28, 0.30, 0.32, 0.35)
                     for way in (0, -90, 90, -75, 75, -60, 60, -45, 45, -120, 120, -135, 135, -30, 30, -15, 15)]
            apart = lambda p: min([0.38, *(np.hypot(p[0] - x, p[1] - y) for x, y in others)])
            for x, y, turn in sorted(spots, key=lambda p: -round(apart(p), 2)):
                if not self.problem(kind, None, x, y, turn):
                    return round(x, 3), round(y, 3), turn
        else:
            spots = [(0.24, side * y, 180.0) for y in (0.30, 0.28, 0.26, 0.24, 0.22) for side in (1, -1)]
            spots += [(x, 0.02 * n, 90.0) for x in (0.45, 0.48, 0.42, 0.40) for n in range(6)]
            for x, y, turn in spots:
                if not self.problem(kind, None, x, y, turn):
                    return x, y, turn
        raise self.robot.Error("There is no free place left on the table. Move or remove something first.")

    def remove(self, kind, n):
        node = self.nodes[kind][self.number(kind, n)]
        if kind == "belt":                  # the parts on it come down to the table
            for part in self.nodes["part"]:
                x, y, z, turn = self.place("part", part)
                if z < 0.10 and self.on_band(n, x, y):
                    self.put("part", part, x, y, turn, LYING)
        self.forget(kind, n)
        node.remove()
        self.settle()

    def forget(self, kind, n):
        self.names.pop((kind, n), None)
        for known in {"part": (self.looks,), "belt": (self.clips, self.sensors), "sheet": (self.heights,)}[kind]:
            known.pop(n, None)
        return self.nodes[kind].pop(n)

    def fit(self, name, points):
        """What on the table has its four markers at these points? A row for a layout, with "kind" and "error" (mm), or None."""
        p = np.array(points, float)
        x, y, z = p.mean(axis=0)
        sides = [(np.linalg.norm(p[1] - p[0]) + np.linalg.norm(p[2] - p[3])) / 2, (np.linalg.norm(p[3] - p[0]) + np.linalg.norm(p[2] - p[1])) / 2]
        known = next((target for target in self.targets() if self.name(*target) == name), None)
        is_sheet = max(abs(side - 0.1743) for side in sides) < 0.012 and (z < 0.045 or known and known[0] == "sheet")
        if is_sheet and not (known and known[0] == "belt"):
            way = p[0] - p[3] + p[1] - p[2]
            turn = degrees(np.arctan2(way[1], way[0]))
            height = round(min(0.10, float(z)), 4) if z > 0.004 else 0.0
            c, s = cos(radians(turn)), sin(radians(turn))
            where = [np.array([x + c * a - s * b, y + s * a + c * b, height]) for a, b in MARKERS]
            row = {"kind": "sheet", "x": float(x), "y": float(y), "turn": turn, "height": height}
        else:
            belt = known[1] if known and known[0] == "belt" else next(iter(self.nodes["belt"]), None)
            usual, sensor = (self.place("belt", belt)[3], self.sensors[belt]) if belt else (180.0, SENSOR_AT)
            best = None
            for first in range(4):              # which of the four is in front on the sensor's side? Take what fits best
                q = [p[(j - first) % 4] for j in range(4)]
                way = q[0] - q[1] + q[3] - q[2]
                along, across, turn = np.linalg.norm(way) / 2, np.linalg.norm(q[3] - q[0] + q[2] - q[1]) / 2, degrees(np.arctan2(way[1], way[0]))
                if 0.04 <= along <= 0.30 and abs(across - CLIPS[1]) < 0.035:
                    odd = abs(across - CLIPS[1]) * 2000 + abs((turn - usual + 180) % 360 - 180)
                    if best is None or odd < best[0]:
                        best = (odd, along, across, turn, first)
            if best is None:
                return None
            _, along, across, turn, first = best
            clips = [round(float(along), 4), round(float(across), 4), first]
            if abs(clips[0] - CLIPS[0]) < 0.003 and abs(clips[1] - CLIPS[1]) < 0.003 and first == CLIPS[2]:
                clips = list(CLIPS)
            c, s = cos(radians(turn)), sin(radians(turn))
            where = [np.array([x + c * a - s * b, y + s * a + c * b, CLIP_TOP]) for a, b in clip_spots(clips)]
            row = {"kind": "belt", "x": float(x - c * sensor), "y": float(y - s * sensor), "turn": turn, "sensor": sensor, "markers": clips}
        return {**row, "error": round(float(np.linalg.norm(p - where, axis=1).max()) * 1000, 1)}

    def load(self, layout):
        """Make the table look like this layout: move what is there, add what is missing, remove the rest."""
        wanted = {kind: {int(row["n"]): (float(row["x"]), float(row["y"]), float(row["turn"]),
                                         *((row["colour"], row["shape"]) if kind == "part" else ()))
                         for row in layout.get(kind + "s", [])} for kind in MOST}
        if any(not 1 <= n <= MOST[kind] for kind in MOST for n in wanted[kind]) \
                or any(colour not in COLOURS or shape not in SHAPES for *_, colour, shape in wanted["part"].values()):
            raise self.robot.Error("This layout has objects the simulator does not know.")
        names = {(kind, int(row["n"])): str(row["name"]) for kind in ("sheet", "belt") for row in layout.get(kind + "s", []) if row.get("name")}
        if any(not name or not all(c.isalnum() or c in "_-" for c in name) for name in names.values()) or len(set(names.values())) < len(names):
            raise self.robot.Error("This layout has workspace names the simulator can't use.")
        clips = {int(row["n"]): (row.get("markers") or None, float(row.get("sensor", SENSOR_AT))) for row in layout.get("belts", [])}
        heights = {int(row["n"]): float(row.get("height", 0)) for row in layout.get("sheets", [])}
        if any(not 0 <= height <= 0.10 for height in heights.values()):
            raise self.robot.Error("This layout has a sheet at a height the simulator can't use.")
        for kind in ("part", "belt", "sheet"):
            for n in list(self.nodes[kind]):
                if n not in wanted[kind] or kind == "sheet" and self.heights[n] != heights[n] or kind == "part" and self.looks[n] != wanted[kind][n][3:]:
                    self.forget(kind, n).remove()
        self.names = names
        for kind in ("belt", "sheet", "part"):      # parts last: their height depends on the belts
            for n, row in wanted[kind].items():
                if n in self.nodes[kind]:
                    self.put(kind, n, *row[:3])
                else:
                    self.create(kind, n, *row, height=heights[n] if kind == "sheet" else 0.0)
                if kind == "belt":
                    markers, sensor = clips[n]
                    if sensor != self.sensors[n]:
                        self.set_sensor(n, sensor)
                    if markers != (None if n not in self.clips else True if self.clips[n] == CLIPS else self.clips[n]):
                        self.set_clips(n, markers)
            self.settle()
