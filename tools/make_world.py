"""Writes ../worlds/ned2.wbt (table, sheet, six parts, robot) and ned2_conveyor.wbt (the same with a conveyor belt).

Sheet, parts and conveyor are described in controllers/ned2_pyniryo/scene.py, which also adds them at run time.

Run it after changing a number here:  python tools/make_world.py   (needs numpy)
"""
import sys
import numpy as np
from pathlib import Path
sys.path.insert(0, str(Path(__file__).parent.parent / "controllers" / "ned2_pyniryo"))
from scene import CLIPS, belt_text, part_text, sheet_text
def aa(R):
    a=np.arccos((np.trace(R)-1)/2); v=np.array([R[2,1]-R[1,2],R[0,2]-R[2,0],R[1,0]-R[0,1]])/(2*np.sin(a)); return " ".join(f"{x:.5f}" for x in (*v,a))
def view(p,t):
    x=np.array(t,float)-p; x/=np.linalg.norm(x); y=np.cross([0,0,1],x); y/=np.linalg.norm(y); z=np.cross(x,y); return aa(np.stack([x,y,z]).T)
eye=np.array([0.96,-0.60,0.62])
# on the sheet (x, y, turn) first, then the row beside it
PARTS=[("red","square",(.315,-.045,.35)),("green","square",(.10,.22,0)),("blue","square",(.245,.02,-.5)),
       ("red","circle",(.15,.22,0)),("green","circle",(.315,.05,0)),("blue","circle",(.20,.22,0))]
leg=lambda x,y:f"    Pose {{ translation {x} {y} -0.39 children [ Shape {{ appearance USE METAL geometry Box {{ size 0.04 0.04 0.72 }} }} ] }}"
def world(conveyor):
    return f"""#VRML_SIM R2027a utf8
# A Niryo Ned2 on a table with the vision sheet and six parts. See ../README.md

EXTERNPROTO "../protos/Ned2.proto"

WorldInfo {{
  info [
    "Simulated Niryo Ned2. It answers PyNiryo programs on 127.0.0.1."
  ]
  title "Niryo Ned2"
  basicTimeStep 8
  contactProperties [
    ContactProperties {{ material1 "jaw" material2 "part" coulombFriction [ 2 ] bounce 0 softCFM 0.001 }}
    ContactProperties {{ material1 "part" coulombFriction [ 0.6 ] bounce 0 softCFM 0.0001 }}
    ContactProperties {{ material1 "part" material2 "belt" coulombFriction [ 0 ] bounce 0 softCFM 0.0001 }}
  ]
}}
Viewpoint {{
  orientation {view(eye,(0.13,0.02,0.13))}
  position {' '.join(map(str,eye))}
  near 0.02
}}
Background {{ skyColor [ 0.80 0.84 0.88 ] luminosity 1.1 }}
DirectionalLight {{ ambientIntensity 0.6 direction 0.35 0.45 -1 intensity 1.6 castShadows TRUE }}
DEF TABLE Solid {{
  children [
    Pose {{ translation 0.15 0 -0.015 children [ DEF TOP Shape {{ appearance PBRAppearance {{ baseColor 0.62 0.56 0.48 roughness 0.8 metalness 0 }} geometry Box {{ size 0.9 0.8 0.03 }} }} ] }}
    Pose {{ translation 0.56 0.36 -0.39 children [ Shape {{ appearance DEF METAL PBRAppearance {{ baseColor 0.35 0.37 0.4 roughness 0.6 metalness 0 }} geometry Box {{ size 0.04 0.04 0.72 }} }} ] }}
{leg(.56,-.36)}
{leg(-.26,.36)}
{leg(-.26,-.36)}
  ]
  name "table"
  boundingObject Pose {{ translation 0.15 0 -0.015 children [ USE TOP ] }}
}}
Solid {{
  translation 0 0 -0.75
  children [ DEF FLOOR Shape {{ appearance PBRAppearance {{ baseColor 0.75 0.76 0.77 roughness 1 metalness 0 }} geometry Plane {{ size 6 6 }} }} ]
  name "floor"
  boundingObject USE FLOOR
}}
# The vision sheet. The markers' positions are saved in the robot as workspace "W1".
# Move or turn the sheet and the robot still believes it lies here, as on the real table.
{sheet_text(1, '0.28 0 0.0005', 0)}
"""+"\n".join(part_text(i+1,f"{p[0]} {-p[1] if conveyor and p[1]>0.2 else p[1]} 0.006",p[2],c,sh) for i,(c,sh,p) in enumerate(PARTS))+("\n" + belt_text(1, "0.24 0.30 0", 3.141593, clips=CLIPS) if conveyor else "")+"""
Ned2 {
}
"""
folder = Path(__file__).parent.parent / "worlds"
folder.joinpath("ned2.wbt").write_text(world(False))
folder.joinpath("ned2_conveyor.wbt").write_text(world(True).replace("six parts. See", "six parts, plus a conveyor belt with IR sensor and clip-on markers. See"))
