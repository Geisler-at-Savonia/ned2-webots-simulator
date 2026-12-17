"""The tools the simulated Ned2 can carry, and what they are made of.

Names, numbers and tool points (TCP) come from Niryo's tools_definition.yaml (ned_ros v5.9.0). Niryo publishes a 3D model
only for the standard gripper. The other tools are drawn after Niryo's data sheets and photos: tools/make_tools.py.

Places are in metres in the frame of the last joint: z points out of the arm, the jaws open along y, the flange is at z = D.
"""
from dataclasses import dataclass, field
from math import atan2, hypot, pi, sqrt

D = 0.0285                                  # the flange, in front of joint 6
GAP = 0.01034                               # half of the opening between the jaws when their motors are at 0
FINGER = (0.00755, GAP, D + 0.0826)         # where the first finger's node is then; the second one is mirrored
# What surfaces look like: colour, roughness, metalness, after photos of a Ned2. The page has the same in LOOK (view3d.js).
LOOKS = {"blue": ("0.03 0.35 0.78", 0.45, 0), "dark": ("0.022 0.022 0.026", 0.5, 0), "metal": ("0.58 0.59 0.61", 0.35, 0.25),
         "light": ("0.75 0.75 0.72", 0.5, 0), "lamp": ("0.1 0.35 1", 0.4, 0), "jaw": ("0.12 0.12 0.13", 0.55, 0)}
SHORT = 0.0024                              # the tips end this much before the tool point, so z = 0 does not scratch the table


@dataclass
class Tool:
    key: str                                # as in PyNiryo's ToolID
    name: str                               # in the panel
    kind: str                               # jaws, vacuum or magnet
    tcp: float                              # the tool point, in front of the flange
    body_at: tuple                          # the box the tool's body collides with
    body_size: tuple
    body: list                              # what is seen of it: files in protos/meshes, named after their look
    numbers: tuple = (0, 0)                 # the motor's position when closed and when open, as the robot counts it
    torque: tuple = (-400, 400)
    opening: float = 0.0                    # how wide the jaws open
    speed: float = 0.02                     # of one jaw, in m/s
    jaw_at: tuple = (0, 0, 0)               # the box one jaw collides with, seen from the middle of its tip's inner edge
    jaw_size: tuple = (0.001, 0.001, 0.001)
    finger: list = field(default_factory=list)      # what is seen of a jaw, as `body`
    swing: tuple = None                     # the arms that carry a jaw turn: their length, the sine of their angle when closed,
    arms: list = field(default_factory=list)        # and how much of the jaw's way they make. Then (file, length, from, to)
    squash: tuple = (0.0, 0.0)              # holds a part whose top is this far beyond and before the tool point ...
    beside: float = 0.0                     # ... and whose middle is not further than this from the tool's axis

    @property
    def tip(self):
        return D + self.tcp - SHORT

    def widest(self):
        return self.opening / 2 - GAP       # the motors' position when the jaws are open

    closed = -0.0100                        # and when they are closed: they press on each other

    def lift(self, position):
        """How far the tips are drawn back when the jaws are this far open: they move on an arc."""
        if not self.swing:
            return 0.0
        length, start, share = self.swing
        now = min(0.999, start + max(0.0, GAP + position) * share / length)
        return length * (sqrt(1 - start ** 2) - sqrt(1 - now ** 2))

    def point(self, p, position):
        """One end of an arm for the first jaw, as (y, z). "base": fixed to the body. "jaw": on the jaw, seen from its tip.
        "between": moves from one place to another while the jaws open."""
        kind, *v = p
        if kind == "base":
            return v[0], D + v[1]
        if kind == "jaw":
            return GAP + position + v[0], self.tip - self.lift(position) + v[1]
        part = max(0.0, min(1.0, (GAP + position) / (self.opening / 2)))
        return v[0] + part * (v[2] - v[0]), D + v[1] + part * (v[3] - v[1])


GEARBOX = dict(body_at=(-0.010, 0, D + 0.022), body_size=(0.042, 0.042, 0.040))
TOOLS = {tool.key: tool for tool in (
    Tool("GRIPPER_1", "Standard gripper", "jaws", 0.085, (-0.007, 0, D + 0.025), (0.030, 0.058, 0.044),
         ["base_gripper_1"], (800, 2000), opening=0.0407, speed=0.02,
         jaw_at=(0.0018, 0.0045, -0.0150), jaw_size=(0.0215, 0.009, 0.030), finger=["mors_1"]),
    # opens 79 mm, 109.4 mm long, 16 mm thick: data sheet. The arms are measured in its drawing.
    Tool("GRIPPER_2", "Large gripper", "jaws", 0.110, **GEARBOX, body=["large_base_dark", "large_base_metal"],
         numbers=(1500, 2300), opening=0.079, speed=0.05,
         jaw_at=(0, 0.0050, -0.0160), jaw_size=(0.016, 0.010, 0.032), finger=["large_jaw_dark", "large_jaw_metal"],
         swing=(0.0393, 0.094, 0.885),
         arms=[("large_outer_dark", 0.0453, ("base", 0.0113, 0.016), ("jaw", 0.0213, -0.0494)),
               ("large_inner_dark", 0.0392, ("base", 0.0070, 0.038), ("jaw", 0.0106, -0.0324))]),
    # opens 97.5 mm, 113.8 mm long: data sheet
    Tool("GRIPPER_3", "Adaptive gripper", "jaws", 0.114, **GEARBOX, body=["large_base_dark", "large_base_metal"],
         numbers=(1859, 2840), opening=0.0975, speed=0.06,
         jaw_at=(0, 0.0050, -0.0160), jaw_size=(0.016, 0.010, 0.032), finger=["adaptive_jaw_dark", "adaptive_jaw_metal"],
         swing=(0.042, 0.0, 0.554),
         arms=[("adaptive_horn_dark", 0.0255, ("base", 0.0110, 0.016), ("between", 0.0290, 0.034, 0.0360, 0.0165)),
               ("adaptive_outer_dark", 0.0460, ("between", 0.0290, 0.034, 0.0360, 0.0165), ("jaw", 0.0190, -0.0348)),
               ("adaptive_inner_dark", 0.0420, ("base", 0.0068, 0.038), ("jaw", 0.0066, -0.0338))]),
    Tool("VACUUM_PUMP_1", "Vacuum cup", "vacuum", 0.045, (0, 0, D + 0.0165), (0.028, 0.028, 0.031),
         ["cup_dark", "cup_light"], (0, 1900), (-1000, 1000), squash=(0.007, 0.0015), beside=0.0075),
    Tool("ELECTROMAGNET_1", "Electromagnet", "magnet", 0.027, (0, 0, D + 0.0125), (0.028, 0.028, 0.023),
         ["magnet_dark", "magnet_metal"], squash=(0.0025, 0.0015), beside=0.0125),
)}


def arm_place(tool, arm, side, position):
    """Where an arm is now: its start, the turn about x that points it along itself, and how much longer it is drawn."""
    _, length, start, end = arm
    (y0, z0), (y1, z1) = tool.point(start, position), tool.point(end, position)
    return (0.0, side * y0, z0), atan2(-side * (y1 - y0), z1 - z0), hypot(y1 - y0, z1 - z0) / length


def jaw_place(tool, side, position):
    """Where a jaw's picture is, seen from its node in Webots, and its turn about z."""
    if tool.key == "GRIPPER_1":             # Niryo's own models are drawn around that node
        return (0.0, 0.0, 0.0), 0.0
    return (-FINGER[0], 0.0, tool.tip - tool.lift(position) - FINGER[2]), 0.0 if side > 0 else pi


def jaw_box(tool, side, position):
    """The middle of the box a jaw collides with, seen from its node."""
    if tool.kind != "jaws":                 # hidden in the tool's body
        return -FINGER[0], 0.0, D + 0.01 - FINGER[2]
    x, y, z = tool.jaw_at
    return x - FINGER[0], side * y, tool.tip + z - tool.lift(position) - FINGER[2]


# ---------------------------------------------------------------------- the same as Webots text
def look_of(file):
    return "dark" if file == "base_gripper_1" else "jaw" if file.startswith("mors") else file.split("_")[-1]


def shape(file, folder):
    colour, rough, metal = LOOKS[look_of(file)]
    return (f'Shape {{ appearance PBRAppearance {{ baseColor {colour} roughness {rough} metalness {metal} }} '
            f'geometry Mesh {{ url "{folder}/{file}.stl" }} }}')


def body_text(tool, folder="../protos/meshes"):
    """The tool's body, then its arms: for each one on the side of positive y and one on the other."""
    place = f"translation -0.007 0 {D + 0.003:g} rotation 1 0 0 {-pi / 2:.6g}" if tool.key == "GRIPPER_1" else ""
    texts = [f"Pose {{ {place} children [ {' '.join(shape(file, folder) for file in tool.body)} ] }}"]
    for arm in tool.arms:
        for side in (1, -1):
            at, turn, stretch = arm_place(tool, arm, side, tool.closed)
            texts.append(f"Transform {{ translation {at[0]:g} {at[1]:.5f} {at[2]:.5f} rotation 1 0 0 {turn:.5f} scale 1 1 {stretch:.4f} "
                         f"children [ Pose {{ rotation 0 0 1 {0 if side > 0 else pi:.6g} children [ {shape(arm[0], folder)} ] }} ] }}")
    return texts


def jaw_text(tool, n, folder="../protos/meshes"):
    if not tool.finger:
        return []
    side = 1 if n == 1 else -1
    at, turn = jaw_place(tool, side, tool.closed)
    files = [file.replace("mors_1", f"mors_{n}") for file in tool.finger]
    return [f"Pose {{ translation {at[0]:.5f} {at[1]:.5f} {at[2]:.5f} rotation 0 0 1 {turn:.6g} "
            f"children [ {' '.join(shape(file, folder) for file in files)} ] }}"]
