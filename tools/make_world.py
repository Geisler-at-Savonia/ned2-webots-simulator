"""Writes ../worlds/ned2.wbt (table, sheet, six parts, robot) and ned2_conveyor.wbt (the same with a conveyor belt).

Run it after changing a number here:  python tools/make_world.py   (needs numpy)
"""
import numpy as np
from pathlib import Path
def aa(R):
    a=np.arccos((np.trace(R)-1)/2); v=np.array([R[2,1]-R[1,2],R[0,2]-R[2,0],R[1,0]-R[0,1]])/(2*np.sin(a)); return " ".join(f"{x:.5f}" for x in (*v,a))
def view(p,t):
    x=np.array(t,float)-p; x/=np.linalg.norm(x); y=np.cross([0,0,1],x); y/=np.linalg.norm(y); z=np.cross(x,y); return aa(np.stack([x,y,z]).T)
eye=np.array([0.96,-0.60,0.62])
COL={"red":"0.80 0.06 0.06","green":"0.05 0.50 0.16","blue":"0.05 0.20 0.75"}
# on the sheet (x, y, turn) first, then the row beside it
PARTS=[("red","square",(.315,-.045,.35)),("green","square",(.10,.22,0)),("blue","square",(.245,.02,-.5)),
       ("red","circle",(.15,.22,0)),("green","circle",(.315,.05,0)),("blue","circle",(.20,.22,0))]
def part(i,c,s,p):
    g="Box { size 0.03 0.03 0.012 }" if s=="square" else "Cylinder { radius 0.015 height 0.012 subdivision 48 }"
    return f"""DEF PART_{i} Solid {{
  translation {p[0]} {p[1]} 0.006
  rotation 0 0 1 {p[2]}
  children [
    DEF SHAPE_{i} Shape {{
      appearance PBRAppearance {{ baseColor {COL[c]} roughness 0.6 metalness 0 }}
      geometry {g}
    }}
  ]
  name "{i} {c} {s}"
  contactMaterial "part"
  boundingObject USE SHAPE_{i}
  physics Physics {{ density 1200 }}
}}"""
leg=lambda x,y:f"    Pose {{ translation {x} {y} -0.39 children [ Shape {{ appearance USE METAL geometry Box {{ size 0.04 0.04 0.72 }} }} ] }}"
BELT = "PBRAppearance { baseColorMap ImageTexture { url \"textures/belt.png\" } textureTransform DEF BELT_TEXTURE TextureTransform { scale 7 1 } roughness 0.9 metalness 0 }"
GREY = "PBRAppearance { baseColor 0.30 0.31 0.33 roughness 0.5 metalness 0.2 }"
BLUE = "PBRAppearance { baseColor 0.05 0.25 0.80 roughness 0.6 metalness 0 }"
def cbox(t, size, look): return f"    Pose {{ translation {t} children [ Shape {{ appearance {look} geometry Box {{ size {size} }} }} ] }}"
# The belt runs along the node's x axis: forward = +x. The node is turned half round, so parts come towards the robot.
# Sizes are assumed (the lab's conveyor was not measured). Keep them in step with controllers/ned2_pyniryo/conveyor.py.
CONVEYOR = f"""
DEF CONVEYOR Solid {{
  translation 0.24 0.30 0
  rotation 0 0 1 3.141593
  children [
{cbox("0 0 0.0295", "0.74 0.20 0.059", GREY)}
{cbox("0 0 0.0595", "0.70 0.14 0.001", BELT)}
{cbox("0 0.08 0.064", "0.74 0.02 0.008", GREY)}
{cbox("0 -0.08 0.064", "0.74 0.02 0.008", GREY)}
{cbox("-0.39 0 0.035", "0.04 0.20 0.07", "PBRAppearance { baseColor 0.08 0.08 0.09 roughness 0.6 metalness 0 }")}
{cbox("0.12 0.097 0.075", "0.02 0.014 0.03", BLUE)}
{cbox("0.12 -0.097 0.075", "0.02 0.014 0.03", BLUE)}
  ]
  name "conveyor belt with IR sensor"
  contactMaterial "belt"
  boundingObject Group {{
    children [
      Pose {{ translation 0 0 0.03 children [ Box {{ size 0.74 0.20 0.06 }} ] }}
      Pose {{ translation 0 0.08 0.064 children [ Box {{ size 0.74 0.02 0.008 }} ] }}
      Pose {{ translation 0 -0.08 0.064 children [ Box {{ size 0.74 0.02 0.008 }} ] }}
    ]
  }}
}}"""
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
DEF SHEET Solid {{
  translation 0.28 0 0.0005
  children [
    Shape {{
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
  name "vision sheet W1"
}}
"""+"\n".join(part(i+1,c,sh,(p[0],-p[1],p[2]) if conveyor and p[1]>0.2 else p) for i,(c,sh,p) in enumerate(PARTS))+(CONVEYOR if conveyor else "")+"""
Ned2 {
}
"""
folder = Path(__file__).parent.parent / "worlds"
folder.joinpath("ned2.wbt").write_text(world(False))
folder.joinpath("ned2_conveyor.wbt").write_text(world(True).replace("six parts. See", "six parts, plus a conveyor belt with IR sensor. See"))
