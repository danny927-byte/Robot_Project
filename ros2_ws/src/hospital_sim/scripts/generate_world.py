#!/usr/bin/env python3
"""Generate the small hospital world, its static map and QR textures from one layout.

    python3 ros2_ws/src/hospital_sim/scripts/generate_world.py          # from the repo root
    python3 ros2_ws/src/hospital_sim/scripts/generate_world.py --layout hospital_lobby_layout.yaml

Inputs : hospital_sim/config/<layout> (default hospital_layout.yaml), data/examples/prescription.json
Outputs: hospital_sim/worlds/<world_name>.sdf
         hospital_sim/maps/<world_name>.pgm + .yaml    (walls + furniture only, no people:
                                                        the map is built before people are placed)
         hospital_sim/models/qr_*/materials/textures/qr.png, model.config

Generated files are committed so the server does not need to run this; re-run
after editing the layout. Needs numpy, OpenCV and PyYAML (no ROS).
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path
from typing import Dict, List, Sequence, Tuple
from xml.sax.saxutils import escape

import argparse

import cv2
import numpy as np
import yaml

PKG = Path(__file__).resolve().parents[1]
SRC = PKG.parent
REPO = SRC.parent.parent
sys.path.insert(0, str(SRC / "delivery_mission"))
from delivery_mission.core.payloads import parse_bag, parse_prescription  # noqa: E402
from delivery_mission.core.qr import decode_qr, encode_qr  # noqa: E402



def rgba(c: Sequence[float]) -> str:
    return f"{c[0]:.3f} {c[1]:.3f} {c[2]:.3f} 1"


def material(c: Sequence[float]) -> str:
    return (f"<material><ambient>{rgba(c)}</ambient><diffuse>{rgba(c)}</diffuse>"
            f"<specular>0.1 0.1 0.1 1</specular></material>")


def box_link(name: str, size: Tuple[float, float, float], pose: Tuple[float, ...], color, collide=True) -> str:
    sx, sy, sz = size
    geo = f"<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>"
    col = f"<collision name='{name}_col'>{geo}</collision>" if collide else ""
    p = " ".join(f"{v:.4f}" for v in pose)
    return (f"<link name='{name}'><pose>{p}</pose>{col}"
            f"<visual name='{name}_vis'>{geo}{material(color)}</visual></link>")


def wall_boxes(layout) -> List[Tuple[float, float, float, float]]:
    """All walls (outer + inner) as axis-aligned rectangles [x1, y1, x2, y2]."""
    w, h = layout["size"]
    t = layout["wall_thickness"]
    segments = [[0, 0, w, 0], [w, 0, w, h], [0, h, w, h], [0, 0, 0, h]] + layout["walls"]
    rects = []
    for x1, y1, x2, y2 in segments:
        if x1 != x2 and y1 != y2:
            raise ValueError(f"walls must be axis-aligned: {[x1, y1, x2, y2]}")
        rects.append((min(x1, x2) - t / 2, min(y1, y2) - t / 2, max(x1, x2) + t / 2, max(y1, y2) + t / 2))
    return rects


def walls_model(layout) -> str:
    links = []
    hgt = layout["wall_height"]
    for i, (x1, y1, x2, y2) in enumerate(wall_boxes(layout)):
        links.append(box_link(f"wall_{i}", (x2 - x1, y2 - y1, hgt),
                              ((x1 + x2) / 2, (y1 + y2) / 2, hgt / 2, 0, 0, 0), (0.92, 0.92, 0.88)))
    for name, (x1, y1, x2, y2, fh) in layout["furniture"].items():
        spec = layout["public_furniture"][name]
        geo = f"<geometry><box><size>{x2-x1} {y2-y1} {fh}</size></box></geometry>"
        cx, cy = (x1+x2)/2, (y1+y2)/2
        pose = " ".join(str(v) for v in spec["mesh_pose"])
        scale = " ".join(str(v) for v in spec["scale"])
        links.append(f"<link name='{name}'><collision name='collision'><pose>{cx} {cy} {fh/2} 0 0 0</pose>{geo}</collision>"
                     f"<visual name='visual'><pose>{pose}</pose><geometry><mesh><uri>{spec['uri']}</uri>"
                     f"<scale>{scale}</scale></mesh></geometry></visual></link>")
    return f"<model name='building'><static>true</static>{''.join(links)}</model>"


def mannequin_model(name: str, spec) -> str:
    # Original public static human mesh, including its physical collision mesh.
    x, y, yaw = spec["pose"]
    return (f"<include><uri>model://{spec['asset']}</uri><name>{name}</name>"
            f"<static>true</static><pose>{x} {y} 0 0 0 {yaw}</pose></include>")


def texture_decodes(img: np.ndarray, text: str) -> bool:
    """True if the QR texture reads back as ``text``.

    OpenCV 4.6 (Ubuntu 24.04) fails on the full-size synthetic texture (12 px/module)
    but reads it once downscaled, so a half-size retry is allowed. Camera frames are
    decoded elsewhere (delivery_mission.core.qr) and are not affected.
    """
    if decode_qr(img) == [text]:
        return True
    half = cv2.resize(img, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
    return decode_qr(half) == [text]


def qr_payload(spec) -> str:
    if "payload_file" in spec:
        text = (REPO / spec["payload_file"]).read_text(encoding="utf-8")
        return parse_prescription(text).to_payload()  # validated, compact
    text = json.dumps(spec["payload"], separators=(",", ":"), sort_keys=True)
    parse_bag(text)
    return text


def qr_model(name: str, spec) -> str:
    x, y, z, yaw = spec["pose"]
    s = spec["size"]
    # A plane facing +x of the model frame; yaw turns it toward the robot.
    geo = f"<geometry><mesh><uri>model://{name}/meshes/board.obj</uri><scale>{s} {s} {s}</scale></mesh></geometry>"
    mat = ""  # OBJ/MTL diffuse texture works with Ogre1; no PBR-only material.
    # The dark backing box's front face sits 1 cm behind the code. With a 1 mm gap (before 2026-11-30)
    # the backing z-fought through half of the code for some camera poses (TurtleBot 4 tilt 0.32 rad).
    stand = box_link("stand", (0.04, 0.04, max(0.01, z - s / 2)), (0.03, 0, (z - s / 2) / 2, 0, 0, 0),
                     (0.3, 0.3, 0.3))
    return (f"<model name='{name}'><static>true</static><pose>{x} {y} 0 0 0 {yaw}</pose>"
            f"<link name='board'><pose>0 0 {z} 0 0 0</pose><visual name='qr'>{geo}{mat}</visual>"
            f"<visual name='back'><pose>-0.02 0 0 0 0 0</pose><geometry><box><size>0.02 {s + 0.04} {s + 0.04}"
            f"</size></box></geometry>{material((0.2, 0.2, 0.2))}</visual></link>{stand}</model>")


def partitions_model(layout) -> str:
    """Optional low screens ``partitions: {name: [x1, y1, x2, y2, height]}`` as one static model."""
    parts = layout.get("partitions") or {}
    if not parts:
        return ""
    color = layout.get("partition_color", (0.7, 0.7, 0.68))
    links = "".join(box_link(name, (x2 - x1, y2 - y1, hgt), ((x1 + x2) / 2, (y1 + y2) / 2, hgt / 2, 0, 0, 0), color)
                    for name, (x1, y1, x2, y2, hgt) in parts.items())
    return f"<model name='partitions'><static>true</static>{links}</model>"


DEFAULT_SIGN = (2, 0.08, 1.8)


def world_sdf(layout) -> str:
    name = layout["world_name"]
    # Passers-by are bystanders, not patients: kept apart from ``people`` (scenario, search, tests).
    humans = {**layout["people"], **layout.get("passersby", {})}
    people = "".join(mannequin_model(n, p) for n, p in humans.items()) + partitions_model(layout)
    sx, sy, sz = layout.get("sign", DEFAULT_SIGN)
    boards = "".join(qr_model(n, q) for n, q in layout["qr_boards"].items())
    w, h = layout["size"]
    return f"""<?xml version="1.0" ?>
<!-- GENERATED by hospital_sim/scripts/generate_world.py from config/hospital_layout.yaml. Do not edit. -->
<sdf version="1.9">
  <world name="{escape(name)}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre</render_engine>
    </plugin>
    <scene><ambient>0.7 0.7 0.7 1</ambient><background>0.8 0.8 0.8 1</background><shadows>false</shadows></scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows><pose>{w / 2} {h / 2} 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse><specular>0.1 0.1 0.1 1</specular><direction>-0.3 0.2 -0.9</direction>
    </light>
    <model name="ground_plane"><static>true</static><link name="link">
      <collision name="c"><geometry><plane><normal>0 0 1</normal><size>{w + 4} {h + 4}</size></plane></geometry></collision>
      <visual name="v"><pose>{w / 2} {h / 2} 0 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>{w} {h}</size></plane></geometry>{material((0.75, 0.75, 0.72))}</visual>
    </link></model>
    {walls_model(layout)}
    <model name="hospital_sign"><static>true</static><pose>{sx} {sy} {sz} 0 0 0</pose><link name="link">
      <visual name="visual"><geometry><mesh>
      <uri>model://aws_robomaker_hospital_hospitalsign_01/meshes/aws_robomaker_hospital_hospitalsign_01_visual.dae</uri>
      <scale>0.6 0.6 0.6</scale></mesh></geometry></visual></link></model>
    {people}
    {boards}
  </world>
</sdf>
"""


def occupancy(layout) -> np.ndarray:
    """uint8 PGM image: 0 = occupied, 254 = free (row 0 = top = max y)."""
    res = layout["map_resolution"]
    w, h = layout["size"]
    margin = 0.5
    W, H = int(round((w + 2 * margin) / res)), int(round((h + 2 * margin) / res))
    grid = np.full((H, W), 254, np.uint8)
    rects = wall_boxes(layout) + [tuple(v[:4]) for v in layout["furniture"].values()]
    rects += [tuple(v[:4]) for v in (layout.get("partitions") or {}).values()]
    for x1, y1, x2, y2 in rects:
        c1, c2 = int(math.floor((x1 + margin) / res)), int(math.ceil((x2 + margin) / res))
        r1, r2 = int(math.floor((y1 + margin) / res)), int(math.ceil((y2 + margin) / res))
        grid[H - r2:H - r1, c1:c2] = 0
    # outside the building is not free space
    out = np.ones_like(grid, bool)
    ox1, oy1 = int(round(margin / res)), int(round(margin / res))
    ox2, oy2 = int(round((w + margin) / res)), int(round((h + margin) / res))
    out[H - oy2:H - oy1, ox1:ox2] = False
    grid[out] = 205  # unknown
    return grid


def write_map(layout, out_dir: Path) -> Tuple[Path, Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    name = layout["world_name"]
    grid = occupancy(layout)
    pgm = out_dir / f"{name}.pgm"
    cv2.imwrite(str(pgm), grid)
    meta = {
        "image": pgm.name, "mode": "trinary", "resolution": layout["map_resolution"],
        "origin": [-0.5, -0.5, 0.0], "negate": 0, "occupied_thresh": 0.65, "free_thresh": 0.25,
    }
    yml = out_dir / f"{name}.yaml"
    yml.write_text("# GENERATED by scripts/generate_world.py (walls + furniture, no people)\n"
                   + yaml.safe_dump(meta, sort_keys=False), encoding="utf-8")
    return pgm, yml


def write_qr_models(layout, models_dir: Path) -> Dict[str, str]:
    payloads = {}
    for name, spec in layout["qr_boards"].items():
        text = qr_payload(spec)
        img = encode_qr(text, module_px=12, border_modules=4)
        if not texture_decodes(img, text):
            raise RuntimeError(f"generated QR for {name} does not decode")
        tex = models_dir / name / "materials" / "textures"
        tex.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(tex / "qr.png"), img)
        (models_dir / name / "model.config").write_text(
            f"<?xml version='1.0'?>\n<model><name>{name}</name><version>1.0</version>"
            f"<sdf version='1.9'>model.sdf</sdf><description>QR texture holder (generated)</description></model>\n",
            encoding="utf-8")
        meshes = models_dir / name / "meshes"
        meshes.mkdir(exist_ok=True)
        # Front normal +x, UV v points upward; no double-sided or PBR dependency.
        (meshes / "board.obj").write_text(
            "mtllib board.mtl\nv 0 -0.5 -0.5\nv 0 0.5 -0.5\nv 0 0.5 0.5\nv 0 -0.5 0.5\n"
            "vt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nusemtl qr\nf 1/1 2/2 3/3 4/4\n")
        (meshes / "board.mtl").write_text(
            "newmtl qr\nKa 1 1 1\nKd 1 1 1\nKs 0 0 0\nd 1\nillum 1\nmap_Kd ../materials/textures/qr.png\n")
        payloads[name] = text
    return payloads


def load_layout(path: Path) -> dict:
    return yaml.safe_load(Path(path).read_text(encoding="utf-8"))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--layout", default="hospital_layout.yaml", help="file name in hospital_sim/config/")
    args = parser.parse_args()
    layout = load_layout(PKG / "config" / args.layout)
    (PKG / "worlds").mkdir(exist_ok=True)
    sdf = PKG / "worlds" / f"{layout['world_name']}.sdf"
    sdf.write_text(world_sdf(layout), encoding="utf-8")
    pgm, yml = write_map(layout, PKG / "maps")
    payloads = write_qr_models(layout, PKG / "models")
    print(f"wrote {sdf.relative_to(REPO)}")
    print(f"wrote {pgm.relative_to(REPO)}, {yml.relative_to(REPO)}")
    for name, text in payloads.items():
        print(f"wrote models/{name}/materials/textures/qr.png  payload={text}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
