#!/usr/bin/env python3
"""Train YOLO11n detect on the Mac Blender SAUVC 2027 dataset."""

from __future__ import annotations

import argparse
import json
import shutil
from pathlib import Path

from ultralytics import YOLO

from labels import CLASS_NAMES

REPO = Path(__file__).resolve().parents[2]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dataset", type=Path, default=REPO / "datasets" / "sauvc_2027_blender_v1")
    parser.add_argument("--epochs", type=int, default=150)
    parser.add_argument("--batch", type=int, default=24)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--patience", type=int, default=35)
    parser.add_argument("--out-name", default="SAUVC_2027_yolo11n.pt")
    args = parser.parse_args()

    data_yaml = args.dataset / "data.yaml"
    base_pt = args.dataset / "yolo11n.pt"
    model = YOLO(str(base_pt) if base_pt.is_file() else "yolo11n.pt")

    model.train(
        data=str(data_yaml),
        epochs=args.epochs,
        imgsz=args.imgsz,
        batch=args.batch,
        patience=args.patience,
        device=0,
        workers=4,
        project=str(args.dataset / "runs"),
        name="yolo11n_det",
        exist_ok=True,
        hsv_h=0.015,
        hsv_s=0.4,
        hsv_v=0.35,
        scale=0.5,
        fliplr=0.5,
        mosaic=0.8,
        close_mosaic=15,
    )

    best_pt = args.dataset / "runs" / "yolo11n_det" / "weights" / "best.pt"
    best = YOLO(str(best_pt))
    metrics = best.val(data=str(data_yaml), split="test", imgsz=args.imgsz, batch=args.batch, device=0)

    out_dir = REPO / "workspace_auv" / "src" / "datas"
    out_pt = out_dir / args.out_name
    shutil.copy2(best_pt, out_pt)

    per_class = {}
    if hasattr(metrics.box, "ap50") and metrics.box.ap50 is not None:
        for idx, ap50 in zip(metrics.box.ap_class_index, metrics.box.ap50):
            per_class[CLASS_NAMES[int(idx)]] = round(float(ap50), 4)

    report = {
        "weights": str(best_pt),
        "exported_pt": str(out_pt),
        "scene": "sauvc_2027_mac_import (Blender)",
        "epochs": args.epochs,
        "precision": round(float(metrics.box.mp), 4),
        "recall": round(float(metrics.box.mr), 4),
        "mAP50": round(float(metrics.box.map50), 4),
        "mAP50_95": round(float(metrics.box.map), 4),
        "per_class_mAP50": per_class,
        "class_names": {str(i): n for i, n in enumerate(CLASS_NAMES)},
    }
    out_json = out_pt.with_suffix(".json")
    out_json.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print("TRAINING REPORT:", json.dumps(report, indent=2, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
