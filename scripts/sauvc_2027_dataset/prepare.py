#!/usr/bin/env python3
"""Generate randomized Stonefish capture scenes from the Mac Blender SAUVC 2027 package."""

from __future__ import annotations

import argparse
import copy
import importlib.util
import json
import random
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from labels import CLASS_NAMES, class_id_for_body

REPO = Path(__file__).resolve().parents[2]
ARENA = REPO / "sauvc_2027_mac_import" / "sauvc_2027"


def load_generator():
    spec = importlib.util.spec_from_file_location(
        "arena_generator", ARENA / "tools" / "generate_scene.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def split_gate(g, body, cfg):
    """Split navigation_gate into gate_red_stick (x<0), gate_green_stick (x>0), and gate_support."""
    groups = {
        name: g.Mesh()
        for name in ("gate_red_stick", "gate_green_stick", "gate_support")
    }
    width, thick = cfg["gate"]["clear_width"], cfg["gate"]["post_thickness"]
    for face, uv in zip(body.visual.f, body.visual.uv):
        verts = [body.visual.v[i] for i in face]
        xs = [v[0] for v in verts]
        ys = [v[1] for v in verts]
        # After generate_scene.py's (-y, x, z) rotation: posts are along X, thickness along Y
        is_post = (
            max(abs(y) for y in ys) <= thick / 2.0 + 1e-5
            and min(abs(x) for x in xs) >= width / 2.0 - 1e-5
            and max(xs) - min(xs) <= thick + 1e-5
            and min(xs) * max(xs) > 0
        )
        if is_post:
            name = "gate_red_stick" if sum(xs) < 0 else "gate_green_stick"
        else:
            name = "gate_support"
        mesh = groups[name]
        offset = len(mesh.v)
        mesh.v.extend(verts)
        mesh.face(tuple(range(offset, offset + len(face))), uv=copy.deepcopy(uv))
    return [
        g.Body(
            name,
            body.anchor,
            mesh,
            material=body.material,
            texture=body.texture,
            scenes=("finals",),
        )
        for name, mesh in groups.items()
        if mesh.v
    ]


def make_layout(out_dir: Path, index: int) -> dict:
    g = load_generator()
    rng = random.Random(20270401 + index)
    cfg = json.loads((ARENA / "config" / "arena.json").read_text(encoding="utf-8"))

    # Keep layout 00 close to default finals; randomize 01..09 within SAUVC 2027 rule bands
    if index > 0:
        cfg["gate"]["x"] = round(rng.uniform(22.0, 38.0), 2)
        cfg["gate"]["y"] = round(rng.uniform(-1.5, 1.5), 2)
        cfg["orange"]["x"] = round(rng.uniform(22.0, 36.0), 2)
        cfg["orange"]["y"] = round(rng.uniform(-8.5, -4.5), 2)
        for f in cfg["flares"]:
            f["x"] = round(rng.uniform(20.0, 45.0), 2)
            f["y"] = round(rng.uniform(1.0, 7.0), 2)
        mat_x = round(rng.uniform(24.0, 36.0), 2)
        cfg["mat"] = [mat_x, 10.0]
        offsets = [-3.0, -1.0, 1.0, 3.0]
        rng.shuffle(offsets)
        for d, dx in zip(cfg["drums"], offsets):
            d["x"] = round(mat_x + dx + rng.uniform(-0.2, 0.2), 2)
            d["y"] = round(10.0 + rng.uniform(-0.25, 0.25), 2)

    cfg["simulation"]["dynamic_golf_balls"] = False

    folder = out_dir / "scenes" / f"layout_{index:02d}"
    (folder / "meshes").mkdir(parents=True, exist_ok=True)

    bodies = []
    for b in g.build(cfg):
        if "finals" not in b.scenes:
            continue
        if b.name == "navigation_gate":
            bodies.extend(split_gate(g, b, cfg))
        else:
            bodies.append(b)

    root = ET.Element("scenario")
    template = ET.parse(ARENA / "data" / "scenarios" / "finals_environment.scn").getroot()
    for elem in template:
        if elem.tag != "include":
            root.append(copy.deepcopy(elem))

    root.find(".//sun").set("azimuth", f"{rng.uniform(0, 360):.1f}")
    root.find(".//sun").set("elevation", f"{rng.uniform(35, 80):.1f}")
    root.find(".//water").set("jerlov", f"{rng.uniform(0.0, 0.25):.3f}")

    looks = copy.deepcopy(
        ET.parse(ARENA / "data" / "scenarios" / "finals_assets.scn").getroot().find("looks")
    )
    for look in looks:
        if "texture" in look.attrib:
            look.set("texture", str(ARENA / "data" / look.get("texture")))
    root.append(looks)

    instances = []
    for i, body in enumerate(bodies):
        for suffix, mesh in (("visual", body.visual), ("collision", body.physical)):
            g.export_obj(folder / "meshes" / f"{body.name}_{suffix}.obj", mesh)
        element = g.static_xml(root, body)
        for mesh_el in element.iter("mesh"):
            mesh_el.set("filename", str(folder / mesh_el.get("filename")))
        cid = class_id_for_body(body.name)
        if cid is not None and body.visual.v:
            verts = np.array([g.ned(g.vec(body.anchor, v)) for v in body.visual.v])
            instances.append(
                {
                    "name": body.name,
                    "class_id": cid,
                    "class_name": CLASS_NAMES[cid],
                    "render_id": 2 * i + 2,
                    "center": ((verts.min(0) + verts.max(0)) / 2.0).tolist(),
                    "bounds": [verts.min(0).tolist(), verts.max(0).tolist()],
                }
            )

    # Kinematic camera rig matching XunYun front camera FOV (57.19 deg) & 640x480 capture
    rig = g.child(root, "animated", name="dataset_rig", type="empty", collisions="false")
    traj = g.child(rig, "trajectory", type="manual")
    g.child(traj, "keypoint", time="0", xyz="27 5 1.0", rpy="0 0 -1.5708")
    g.child(rig, "ros_subscriber", topic="/dataset/pose")
    for name, kind, topic in (
        ("rgb", "camera", "/dataset/rgb"),
        ("instance", "segmentation", "/dataset/instance"),
    ):
        sensor = g.child(rig, "sensor", name=name, type=kind, rate="20")
        g.child(sensor, "origin", xyz="0 0 0", rpy="0 0 0")
        g.child(sensor, "specs", resolution_x="640", resolution_y="480", horizontal_fov="62")
        g.child(sensor, "rendering", minimum_distance="0.03", maximum_distance="45")
        g.child(sensor, "ros_publisher", topic=topic)

    g.write_xml(folder / "capture.scn", root)
    split = "train" if index < 7 else ("val" if index < 9 else "test")
    info = {
        "layout": index,
        "seed": 20270401 + index,
        "split": split,
        "instances": instances,
        "config": cfg,
    }
    (folder / "instances.json").write_text(json.dumps(info, indent=2) + "\n", encoding="utf-8")
    return info


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=REPO / "datasets" / "sauvc_2027_blender_v1")
    parser.add_argument("--layouts", type=int, default=10)
    parser.add_argument("--force", action="store_true")
    args = parser.parse_args()

    if args.force and args.output.exists():
        shutil.rmtree(args.output)
    args.output.mkdir(parents=True, exist_ok=True)
    for split in ("train", "val", "test"):
        (args.output / "images" / split).mkdir(parents=True, exist_ok=True)
        (args.output / "labels" / split).mkdir(parents=True, exist_ok=True)

    for idx in range(args.layouts):
        info = make_layout(args.output, idx)
        print(f"Prepared layout_{idx:02d} ({info['split']}): {len(info['instances'])} labelled instances")

    data_yaml = (
        f"path: {args.output.resolve()}\n"
        f"train: images/train\n"
        f"val: images/val\n"
        f"test: images/test\n"
        f"nc: {len(CLASS_NAMES)}\n"
        f"names:\n"
        + "".join(f"  {i}: {n}\n" for i, n in enumerate(CLASS_NAMES))
    )
    (args.output / "data.yaml").write_text(data_yaml, encoding="utf-8")
    print("Wrote", args.output / "data.yaml")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
