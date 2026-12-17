"""Writes the robot and the belt for the page's 3D view: ../plugins/robot_windows/ned2_panel/view3d/model.json

The same numbers and 3D models as in Webots: from make_proto.py, scene.py, tool.py and ../protos/meshes. Corners that several
triangles share are stored once, with rounded edges where the surface is round, so the file is small and looks smooth.
Webots serves only files with well-known endings to the page, so the numbers are packed as base64 in a .json file.

Run it after changing one of those:  python tools/make_view.py   (needs numpy)
"""
import base64
import json
import re
import shutil
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "controllers" / "ned2_pyniryo")]
import kinematics as arm
from make_proto import CAM, L, colours, rpy
from scene import BELT_TOP, CLIP_TOP, belt_shapes
from tool import D, FINGER, GAP, TOOLS, arm_place, jaw_place, look_of

EDGE = np.cos(np.radians(38))               # surfaces that meet at a larger angle keep a sharp edge


def stl(name):
    data = (HERE.parent / "protos" / "meshes" / f"{name}.stl").read_bytes()
    count = int.from_bytes(data[80:84], "little")
    rows = np.frombuffer(data[84:], np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]), count)
    return rows["v"].astype(float)


def packed(name):
    """A mesh as lists of corners, directions and triangles, each as base64."""
    triangles = stl(name)
    normal = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])    # its length is twice the area
    size = np.linalg.norm(normal, axis=1)
    triangles, normal, size = triangles[size > 1e-12], normal[size > 1e-12], size[size > 1e-12]
    unit = normal / size[:, None]
    points, corner = np.unique(np.round(triangles.reshape(-1, 3), 6), axis=0, return_inverse=True)
    corner = corner.reshape(-1)
    face = np.repeat(np.arange(len(triangles)), 3)
    order = np.argsort(corner, kind="stable")
    starts = np.searchsorted(corner[order], np.arange(len(points) + 1))
    way = np.zeros((len(corner), 3))
    for a, b in zip(starts, starts[1:]):
        here = order[a:b]
        faces = face[here]
        near = unit[faces] @ unit[faces].T > EDGE
        way[here] = near @ normal[faces]
    way /= np.maximum(np.linalg.norm(way, axis=1), 1e-12)[:, None]
    way = np.round(way * 127).astype(np.int8)
    rows, index = np.unique(np.column_stack([corner, way]), axis=0, return_inverse=True)
    spots = points[rows[:, 0]]
    low, high = spots.min(0), spots.max(0)
    scale = float((high - low).max() / 65535)
    b64 = lambda array: base64.b64encode(array.tobytes()).decode()
    index = index.reshape(-1)
    return {"low": [round(float(v), 7) for v in low], "scale": scale, "points": b64(np.round((spots - low) / scale).astype("<u2")),
            "ways": b64(rows[:, 1:].astype(np.int8)), "wide": len(rows) > 65535,
            "triangles": b64(index.astype("<u4" if len(rows) > 65535 else "<u2"))}


def place(xyz=(0, 0, 0), turn=(0, 0, 0)):
    """A 4x4 pose, column by column, as three.js wants it."""
    m = np.eye(4)
    m[:3, :3] = turn if isinstance(turn, np.ndarray) else rpy(*turn)
    m[:3, 3] = xyz
    return [round(float(v), 6) for v in m.T.reshape(-1)]


def colour(look):
    return [float(v) for v in re.search(r"baseColor ([\d.]+) ([\d.]+) ([\d.]+)", look).groups()]


def numbers(text):
    return [float(v) for v in text.split()]


def surfaces(name, turn=(0, 0, 0)):
    return [{"mesh": f"{name}_{look}", "place": place(turn=turn), "look": look} for look in colours(name)]


links = [{"name": "base", "place": place(), "shapes": surfaces("base")}]
for (name, xyz, turn, _, _, mesh_turn, *_), (axis_xyz, axis_turn) in zip(L, arm.JOINTS):
    assert np.allclose(xyz, axis_xyz) and np.allclose(turn, axis_turn), "make_proto.py and kinematics.py disagree"
    links.append({"name": name, "place": place(xyz, turn), "shapes": surfaces(name, mesh_turn)})


def mounted(tool):
    """A tool for the page: its body, and the places of its jaws and arms at some openings. The page draws what is between them."""
    steps = np.linspace(tool.closed, tool.widest(), 15 if tool.swing else 2) if tool.kind == "jaws" else [0.0]
    pieces = []
    for side in (1, -1):
        for arm_ in tool.arms:
            at = [(*spot, turn, stretch) for spot, turn, stretch in (arm_place(tool, arm_, side, step) for step in steps)]
            pieces.append({"shapes": [arm_[0]], "half": side < 0, "side": side, "at": at})
        if tool.finger:
            spots = [np.add(jaw_place(tool, side, step)[0], (FINGER[0], side * (GAP + step), FINGER[2])) for step in steps]
            files = [file.replace("mors_1", "mors_1" if side > 0 else "mors_2") for file in tool.finger]
            pieces.append({"shapes": files, "half": jaw_place(tool, side, 0)[1] > 0, "side": side, "at": [(*spot, 0.0, 1.0) for spot in spots]})
    for piece in pieces:
        piece["shapes"] = [{"mesh": file, "look": look_of(file)} for file in piece["shapes"]]
        piece["at"] = [[round(float(v), 5) for v in at] for at in piece["at"]]
    body = place((-.007, 0, D + .003), (-np.pi / 2, 0, 0)) if tool.key == "GRIPPER_1" else place()
    return {"name": tool.name, "kind": tool.kind, "from": round(float(steps[0]), 5), "to": round(float(steps[-1]), 5),
            "body": [{"mesh": file, "look": look_of(file), "place": body} for file in tool.body], "pieces": pieces}


boxes, rods, eye_boxes, eye_rods = belt_shapes("band")
shapes = lambda boxes, rods: (
    [{"box": numbers(size), "at": numbers(at), "colour": colour(look)} for at, size, look in boxes if look != "band"]
    + [{"rod": [radius, length], "at": numbers(at), "turn": numbers(way), "colour": colour(look)} for at, way, radius, length, look in rods])

model = {
    "note": "Written by tools/make_view.py. The 3D models are Niryo's (ned_ros v5.9.0, GPL-3.0).",
    "links": links,
    "tools": {key: mounted(tool) for key, tool in TOOLS.items()},
    "camera": {"link": 5, "place": place((.051, -.008, 0), CAM)},
    "flange": place(*arm.FLANGE),
    "ring": {"height": 0.0925, "radius": 0.0785},
    "belt": {"top": BELT_TOP, "clip_top": CLIP_TOP, "shapes": shapes(boxes, rods), "eye": shapes(eye_boxes, eye_rods)},
}
used = [*links, *model["tools"].values(), *(piece for tool in model["tools"].values() for piece in tool["pieces"])]
model["meshes"] = {name: packed(name) for name in sorted({shape["mesh"] for thing in used for shape in thing.get("shapes", thing.get("body"))})}

if __name__ == "__main__":
    folder = HERE.parent / "plugins" / "robot_windows" / "ned2_panel" / "view3d"
    folder.mkdir(exist_ok=True)
    for name in ("workspace_1.jpg", "belt.png", "clip_marker.png", "clip_marker_first.png"):
        shutil.copyfile(HERE.parent / "worlds" / "textures" / name, folder / name)
    text = json.dumps(model, separators=(",", ":"))
    (folder / "model.json").write_text(text)
    print(f"model.json: {len(text) / 1000:.0f} kB,", sum(len(base64.b64decode(m["ways"])) // 3 for m in model["meshes"].values()), "corners")
