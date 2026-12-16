"""Writes the robot's links as 3D models, one file per colour: ../protos/meshes/<link>_<look>.stl

Niryo's coloured models are not in this repository (7 MB). Get them once from
https://github.com/NiryoRobotics/ned_ros/tree/v5.9.0/niryo_robot_description/meshes/ned2/collada  and then:

    python tools/make_meshes.py <folder with the .dae files>        (needs numpy)
    python tools/make_proto.py
    python tools/make_view.py

The surfaces are Niryo's, sorted by colour; only the many small holes in the base are simplified (Webots warns about a mesh
with more than 100,000 corners). What a look is painted with stands in LOOKS in make_proto.py.
"""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

NAMES = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
LINKS = ("base", "shoulder", "arm", "elbow", "forearm", "wrist", "hand")
LOOKS = ("blue", "dark", "lamp", "light", "metal")


def look(link, red, green, blue):
    """Niryo's colour as one of our looks."""
    if red < 0.3 and blue > 0.8 and green > 0.5:
        return "blue"                       # the painted shells
    if max(red, green, blue) < 0.3:
        return "dark"                       # plastic covers, motors
    if (red, green, blue) == (0, 0, 1):
        return "lamp"                       # the ring of the power button
    if link == "base" and red == 1 or link == "forearm" and red > blue:
        return "light"                      # the band of the LED ring; the sockets on the button panel
    return "metal"


def surfaces(file):
    """All triangles of a .dae file and the colour of each."""
    root = ET.parse(file).getroot()
    colours = {}
    for effect in root.iterfind(".//c:effect", NAMES):
        colour = effect.find(".//c:diffuse/c:color", NAMES)
        colours[effect.get("id")] = tuple(round(float(v), 3) for v in colour.text.split()[:3])
    materials = {m.get("id"): colours[m.find("c:instance_effect", NAMES).get("url")[1:]] for m in root.iterfind(".//c:material", NAMES)}
    geometries = {g.get("id"): g for g in root.iterfind(".//c:geometry", NAMES)}
    triangles, painted = [], []

    def walk(node, pose):
        matrix = node.find("c:matrix", NAMES)
        if matrix is not None:
            pose = pose @ np.array(matrix.text.split(), float).reshape(4, 4)
        for use in node.findall("c:instance_geometry", NAMES):
            geometry = geometries[use.get("url")[1:]]
            bound = {b.get("symbol"): b.get("target")[1:] for b in use.iterfind(".//c:instance_material", NAMES)}
            for group in geometry.iterfind(".//c:triangles", NAMES):
                inputs = group.findall("c:input", NAMES)
                step = max(int(i.get("offset")) for i in inputs) + 1
                vertex = next(i for i in inputs if i.get("semantic") == "VERTEX")
                corner = np.array(group.find("c:p", NAMES).text.split(), int).reshape(-1, step)[:, int(vertex.get("offset"))]
                source = geometry.find(f".//c:vertices[@id='{vertex.get('source')[1:]}']/c:input[@semantic='POSITION']", NAMES).get("source")[1:]
                points = np.array(geometry.find(f".//c:source[@id='{source}']/c:float_array", NAMES).text.split(), float).reshape(-1, 3)
                points = np.einsum("ij,kj->ki", pose[:3, :3], points) + pose[:3, 3]
                triangles.append(points[corner].reshape(-1, 3, 3))
                painted.extend([materials[bound[group.get("material")]]] * (len(corner) // 3))
        for child in node.findall("c:node", NAMES):
            walk(child, pose)

    for node in root.findall(".//c:visual_scene/c:node", NAMES):
        walk(node, np.eye(4))
    return np.concatenate(triangles), painted


def coarse(triangles, near=0.00035):
    """Corners closer than this become one. The base's two grilles have 36,000 triangles for holes of a millimetre."""
    corners, place = np.unique(np.round(triangles.reshape(-1, 3), 7), axis=0, return_inverse=True)
    kept, target = {}, np.zeros(len(corners), int)
    for n, corner in enumerate(corners):
        cell = np.floor(corner / near).astype(int)
        around = [m for d in np.ndindex(3, 3, 3) for m in kept.get(tuple(cell + d - 1), ())]
        close = [m for m in around if np.linalg.norm(corners[m] - corner) < near]
        target[n] = close[0] if close else n
        if not close:
            kept.setdefault(tuple(cell), []).append(n)
    index = target[place.reshape(-1)].reshape(-1, 3)
    whole = (index[:, 0] != index[:, 1]) & (index[:, 1] != index[:, 2]) & (index[:, 2] != index[:, 0])
    return corners[index[whole]]


def write(file, triangles):
    normal = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    size = np.linalg.norm(normal, axis=1)
    triangles, normal = triangles[size > 1e-12], (normal[size > 1e-12] / size[size > 1e-12, None])
    rows = np.zeros(len(triangles), np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    rows["n"], rows["v"] = normal, triangles
    file.write_bytes(b"Niryo, ned_ros v5.9.0, GPL-3.0; sorted by colour".ljust(80) + len(rows).to_bytes(4, "little") + rows.tobytes())
    return len(rows)


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    folder = Path(__file__).resolve().parents[1] / "protos" / "meshes"
    for link in LINKS:
        triangles, painted = surfaces(Path(sys.argv[1]) / f"{link}_link.dae")
        looks = np.array([look(link, *colour) for colour in painted])
        for name in LOOKS:
            file = folder / f"{link}_{name}.stl"
            if name in looks:
                shape = triangles[looks == name]
                print(file.name, write(file, coarse(shape) if len(shape) > 30000 else shape), "triangles")
            elif file.exists():
                file.unlink()
