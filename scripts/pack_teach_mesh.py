"""Developer-only reduction of Seeed RS visual STL files for offline display.

Usage: python scripts/pack_teach_mesh.py /path/to/reBot-DevArm/Rebot_Arm_description/RS
Build dependencies only: numpy, fast-simplification==0.2.0. No SDK or ROS.
"""
import base64
import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import fast_simplification
import numpy as np


LINKS = ["base_link", *(f"link{i}" for i in range(1, 7)), "gripper_end", "gripper_left", "gripper_right"]
NOTICE = """/*
    reBot Arm B601-RS hardware design © 2026 Seeed Studio Co., Ltd.
    SPDX-License-Identifier: CERN-OHL-W-2.0
    2026-12-19 BayHack modification: reduced, indexed and quantized visual
    geometry (in 0.01 mm units) for offline display only. Not for manufacture.
    Original source: https://github.com/Seeed-Projects/reBot-DevArm/tree/2ee1ab7526ef9ca1efc143666f9bc5298108d0e0/Rebot_Arm_description/RS
    Modified source: https://github.com/RoboXhub-Technology/BayHack-Agent-Robot-Assistant
    See scripts/pack_teach_mesh.py and bayhack/teach_ui/CERN-OHL-W-2.0.txt.
"""


def pack(path):
    # Binary STL: 80-byte header, 4-byte count, 50 bytes per triangle.
    triangles = np.fromfile(path, offset=84, dtype=[("normal", "<3f4"), ("points", "<9f4"), ("attr", "<u2")])
    pts, indices = np.unique(triangles["points"].reshape(-1, 3), axis=0, return_inverse=True)
    count = min(len(triangles), max(350, min(4300, int(len(triangles) * .085))))
    pts, indices = fast_simplification.simplify(pts.astype(float) * 1000, indices.reshape(-1, 3).astype("i4"),
                                               target_count=count)
    pts = np.rint(pts * 100)
    if np.max(np.abs(pts)) > 32767 or len(pts) > 65535:
        raise ValueError(f"{path} does not fit the offline encoding")
    raw = pts.astype("<i2").tobytes() + indices.astype("<u2").tobytes()
    return len(pts), base64.b64encode(raw).decode("ascii")


def build(rs):
    root = ET.parse(rs / "urdf/ReBot_Arm_RS.urdf")
    parts = []
    for frame, name in enumerate(LINKS):
        visuals = root.findall(f"./link[@name='{name}']/visual")
        if not visuals:
            raise ValueError(f"Missing visuals for {name}")
        for visual in visuals:
            origin = visual.find("origin")
            if origin is not None and any(float(x) for k in ("xyz", "rpy") for x in origin.get(k, "").split()):
                raise ValueError(f"Non-identity visual offset for {name}")
            mesh = visual.find("geometry/mesh")
            if any(float(x) != 1 for x in mesh.get("scale", "").split()):
                raise ValueError("Unexpected mesh scale")
            path = mesh.get("filename").split("meshes/")[-1]
            if Path(path).parent.name not in ("shared", "visual") or len(Path(path).parts) != 2:
                raise ValueError("Unexpected mesh location")
            finish = visual.find("material").get("name").removeprefix("rs_")
            parts.append([frame, finish, *pack(rs / "meshes" / path)])
    assets = Path(__file__).resolve().parents[1] / "bayhack/teach_ui"
    licence = (assets / "CERN-OHL-W-2.0.txt").read_text(encoding="utf-8")
    lines = [NOTICE, licence, "*/", "globalThis.RSMesh = [", *(json.dumps(p) + "," for p in parts), "];", ""]
    (assets / "mesh.js").write_text("\n".join(lines), encoding="utf-8", newline="\n")


if __name__ == "__main__":
    build(Path(sys.argv[1]))
