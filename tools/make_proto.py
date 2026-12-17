"""Writes ../protos/Ned2.proto from the numbers in Niryo's URDF (ned_ros v5.9.0, niryo_ned2.urdf.xacro).

Run it after changing a number here:  python tools/make_proto.py   (needs numpy)
"""
import numpy as np
from math import cos, sin, pi, radians, atan2, sqrt
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "controllers" / "ned2_pyniryo"))
from tool import D, FINGER, GAP, LOOKS, TOOLS, body_text, jaw_box, jaw_text

def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = cos(r), sin(r), cos(p), sin(p), cos(y), sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr], [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])
H = pi/2
def aa(r, p=None, y=None):
    R = r if p is None else rpy(r, p, y); a = np.arccos(np.clip((np.trace(R)-1)/2, -1, 1))
    if a < 1e-9: return "0 0 1 0"
    if abs(a-pi) < 1e-6:
        M = (R+np.eye(3))/2; i = int(np.argmax(np.diag(M))); v = M[i]/sqrt(M[i, i])
    else: v = np.array([R[2,1]-R[1,2], R[0,2]-R[2,0], R[1,0]-R[0,1]])/(2*np.sin(a))
    return " ".join(f"{x:.6g}" for x in (*v, a))
f3 = lambda v: " ".join(f"{x:.6g}" for x in v)
DARK = "0.05 0.05 0.06"
MESHES = Path(__file__).resolve().parents[1] / "protos" / "meshes"
def look(c, rough=0.55): return f"PBRAppearance {{ baseColor {c} roughness {rough} metalness 0 }}"
def mesh(file, r, c): return f'Pose {{ rotation {aa(*r)} children [ Shape {{ appearance {look(c)} geometry Mesh {{ url "meshes/{file}.stl" }} }} ] }}'
def colours(name):
    """The looks of a link: make_meshes.py wrote one file for each."""
    return [kind for kind in LOOKS if (MESHES / f"{name}_{kind}.stl").exists()]
def link(name, r):
    """All surfaces of a link. The base casts no shadow: it would lie on the sheet in the camera picture."""
    shapes = []
    for kind in colours(name):
        colour, rough, metal = LOOKS[kind]
        shapes.append(f'Shape {{ appearance PBRAppearance {{ baseColor {colour} roughness {rough} metalness {metal} }} geometry Mesh {{ url "meshes/{name}_{kind}.stl" }}{" castShadows FALSE" if name == "base" else ""} }}')
    return "\n".join([f"Pose {{ rotation {aa(*r)} children [", *shapes, "] }"])
def box(t, s): return f"Pose {{ translation {f3(t)} children [ Box {{ size {f3(s)} }} ] }}"
def cyl(t, r, h, rot=(0,0,0)): return f"Pose {{ translation {f3(t)} rotation {aa(*rot)} children [ Cylinder {{ radius {r} height {h} }} ] }}"
def phys(m, com): return f"physics Physics {{ density -1 mass {m} centerOfMass [ {f3(com)} ] }}"

# name, origin xyz, rpy, mass, centre of mass, mesh rpy, collision shapes, limits (deg), torque (Nm)
L = [
 ("shoulder", (0,0,.1013), (0,0,0), .351, (-.032,.008,.031), (0,0,-H), [cyl((0,0,.055), .062, .1)], (-171.88,171.88), 30),
 ("arm", (0,0,.065), (H,0,0), 1.084, (-.001,.086,.004), (0,pi,0), [box((0,.11,0), (.09,.3,.09))], (-105.0,34.96), 30),
 ("elbow", (.012,.221,0), (0,0,H), .221, (-.02,.037,0), (0,pi,-H), [box((-.01,.0,0), (.07,.07,.055))], (-76.78,85.5), 30),
 ("forearm", (.0325,-.065,0), (H,0,0), .357, (-.005,0,.081), (0,0,-H), [cyl((0,.0,.075), .03, .13)], (-119.75,119.75), 12),
 ("wrist", (0,0,.17), (-H,0,0), .42, (-.005,.01,0), (0,0,0), [box((-.01,0,-.003), (.05,.034,.048))], (-110.01,110.17), 12),
 ("hand", (.00925,-.0197,0), (H,0,0), .1, (0,0,.03), (0,0,-H), [], (-144.96,144.96), 12),
]
# The tool: the controller exchanges it while the simulation runs, through the PROTO's last fields. They start with the
# standard gripper. The two jaws stay in their places, also when the tool has none.
TOOL = TOOLS["GRIPPER_1"]

def finger(n, s):
    return f"""SliderJoint {{
  jointParameters JointParameters {{ axis 0 {s} 0 minStop -0.0103 maxStop 0.0398 }}
  device [
    LinearMotor {{ name "finger_{n}" maxVelocity 0.1 acceleration -1 maxForce 20 minPosition -0.0102 maxPosition 0.0397 controlPID 60 0 0 }}
    PositionSensor {{ name "finger_{n}_sensor" resolution -1 }}
  ]
  endPoint Solid {{
    translation {f3((FINGER[0], s*FINGER[1], FINGER[2]))}
    name "finger {n}"
    contactMaterial "jaw"
    children IS jaw{n}
    boundingObject Pose {{ translation IS jaw{n}At children [ Box {{ size IS jawSize }} ] }}
    {phys(.04, (-.005, s*.0067, -.024))}
  }}
}}"""

# On the real Ned2 "up" in the picture points away from the gripper, the wide side lies across the sheet
# (seen on a photo of NiryoStudio), so the view is turned a quarter turn against the URDF.
CAM = rpy(0,0,-H+radians(13)) @ rpy(-H,0,0)
assert (CAM[:,2] @ [1,0,0]) > 0.9
camera = f"""Pose {{
  translation 0.051 -0.008 0 rotation {aa(CAM)}
  children [
    Shape {{ appearance {look(DARK)} geometry Box {{ size 0.009 0.037 0.037 }} }}
    Pose {{ translation 0.005 0 0 rotation 0 1 0 1.5708 children [ Shape {{ appearance {look("0.02 0.02 0.03", .1)} geometry Cylinder {{ radius 0.008 height 0.003 }} }} ] }}
    Camera {{ translation 0.0075 0 0 name "camera" fieldOfView 1.21 width 640 height 480 near 0.01 far 2 antiAliasing TRUE noise IS cameraNoise }}
  ]
}}"""
gripper = ["Group { children IS tool }", finger(1, 1), finger(2, -1)]
grip_col = [box((0,0,.015), (.021,.021,.03)), "Pose { translation IS bodyAt children [ Box { size IS bodySize } ] }"]

def solid(i):
    n, xyz, r, m, com, mr, shapes, lim, tq = L[i]
    kids = [link(n, mr)]
    if n == "wrist": kids.append(camera)
    if n == "hand": kids += gripper; shapes = grip_col
    if i+1 < len(L): kids.append(solid(i+1))
    R = rpy(*r); ax = R[:, 2]
    body = "\n".join(kids)
    return f"""HingeJoint {{
  jointParameters HingeJointParameters {{ axis {f3(ax)} anchor {f3(xyz)} }}
  device [
    RotationalMotor {{ name "joint_{i+1}" maxVelocity 3.2 acceleration -1 maxTorque {tq} minPosition {radians(lim[0]):.4f} maxPosition {radians(lim[1]):.4f} controlPID 100 0 0 }}
    PositionSensor {{ name "joint_{i+1}_sensor" resolution -1 }}
  ]
  endPoint Solid {{
    translation {f3(xyz)}
    rotation {aa(*r)}
    name "{n}"
    children [
{body}
    ]
    boundingObject Group {{ children [ {" ".join(shapes)} ] }}
    {phys(m, com)}
  }}
}}"""

base = [link("base", (0,0,0)),
 f"""LED {{
  translation 0 0 0.0925 name "led_ring" gradual TRUE color [ ]
  children [ Shape {{ appearance PBRAppearance {{ baseColor 0.75 0.75 0.75 roughness 0.4 metalness 0 emissiveIntensity 1.5 }} geometry Cylinder {{ radius 0.0785 height 0.004 top FALSE bottom FALSE subdivision 64 }} }} ]
}}""", solid(0)]
out = f"""#VRML_SIM R2027a utf8
# license: GNU General Public License v3.0 (see ../LICENSE)
# license url: https://www.gnu.org/licenses/gpl-3.0.html
# Niryo Ned2 with camera (vision set) and, at the start, Gripper 1.
# Lengths, joint limits, weights and the 3D models come from Niryo's ned_ros v5.9.0
# (https://github.com/NiryoRobotics/ned_ros, GPL-3.0). The collision shapes are simplified boxes and cylinders.
# The camera sits where it is on a side-view photo of a Ned2 (42 mm from the gripper axis, tilted 13 degrees);
# Niryo's file has it 29 mm away, where the gripper would hide part of the sheet.
PROTO Ned2 [
  field SFVec3f    translation 0 0 0
  field SFRotation rotation    0 0 1 0
  field SFString   name        "Ned2"
  field SFString   controller  "ned2_pyniryo"
  field MFString   controllerArgs []
  field SFFloat    cameraNoise 0.008
  # the mounted tool: see controllers/ned2_pyniryo/tool.py
  field MFNode     tool [ """ + "\n".join(body_text(TOOL, "meshes")) + """ ]
  field MFNode     jaw1 [ """ + "\n".join(jaw_text(TOOL, 1, "meshes")) + """ ]
  field MFNode     jaw2 [ """ + "\n".join(jaw_text(TOOL, 2, "meshes")) + f""" ]
  field SFVec3f    jaw1At {f3(jaw_box(TOOL, 1, 0))}
  field SFVec3f    jaw2At {f3(jaw_box(TOOL, -1, 0))}
  field SFVec3f    jawSize {f3(TOOL.jaw_size)}
  field SFVec3f    bodyAt {f3(TOOL.body_at)}
  field SFVec3f    bodySize {f3(TOOL.body_size)}
]
{{
Robot {{
  translation IS translation
  rotation IS rotation
  name IS name
  controller IS controller
  controllerArgs IS controllerArgs
  supervisor TRUE
  window "ned2_panel"
  model "Niryo Ned2"
  children [
""" + "\n".join(base) + """
  ]
  boundingObject Pose { translation 0 0 0.049 children [ Box { size 0.185 0.18 0.098 } ] }
}
}
"""
depth, lines = 0, []
for line in out.split("\n"):
    s = line.strip()
    if s.startswith("#") or not s: lines.append(s); continue
    o, c = sum(s.count(x) for x in "{["), sum(s.count(x) for x in "}]")
    lead = len(s)-len(s.lstrip("}]"))
    lines.append("  "*max(0, depth-lead)+s); depth += o-c
assert depth == 0, depth
if __name__ == "__main__":             # make_view.py reads the numbers above too
    Path(__file__).parent.parent.joinpath("protos", "Ned2.proto").write_text("\n".join(lines))
