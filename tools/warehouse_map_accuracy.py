#!/usr/bin/env python3
"""Compare a saved occupancy map with static collision geometry from an SDF."""
import argparse
import json
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np


def vec(text, n=6):
    # Accept both SDF whitespace vectors and YAML-style comma-separated values.
    number_pattern = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"
    values = [float(x) for x in re.findall(number_pattern, text or "")]
    return (values + [0.0] * n)[:n]


def compose(parent, child):
    px, py, pz, pr, pp, pyaw = parent
    cx, cy, cz, cr, cp, cyaw = child
    x = px + math.cos(pyaw) * cx - math.sin(pyaw) * cy
    y = py + math.sin(pyaw) * cx + math.cos(pyaw) * cy
    return x, y, pz + cz, pr + cr, pp + cp, pyaw + cyaw


def read_map_yaml(path):
    text = path.read_text(encoding="utf-8")
    resolution = float(re.search(r"^resolution:\s*([0-9.eE+-]+)", text, re.M).group(1))
    origin = re.search(r"^origin:\s*\[([^]]+)\]", text, re.M).group(1)
    return resolution, vec(origin, 3)


def reference_mask(sdf_path, x, y, resolution):
    root = ET.parse(sdf_path).getroot()
    mask = np.zeros(x.shape, dtype=bool)
    boxes = 0
    for model in root.findall(".//world/model"):
        if (model.findtext("static") or "").strip().lower() != "true":
            continue
        name = model.attrib.get("name", "")
        if name == "floor" or name.startswith("tile_"):
            continue
        model_pose = vec(model.findtext("pose"))
        for collision in model.findall("./link/collision"):
            size_node = collision.find("geometry/box/size")
            if size_node is None:
                continue
            sx, sy, sz = vec(size_node.text, 3)
            if sx <= 0 or sy <= 0 or sz <= 0:
                continue
            pose = compose(model_pose, vec(collision.findtext("pose")))
            cx, cy, _, _, _, yaw = pose
            dx = x - cx
            dy = y - cy
            local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
            local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
            mask |= (np.abs(local_x) <= sx / 2.0) & (np.abs(local_y) <= sy / 2.0)
            boxes += 1
    return mask, boxes


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--sdf", type=Path, required=True)
    parser.add_argument("--map-yaml", type=Path, required=True)
    parser.add_argument("--pgm", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    image = cv2.imread(str(args.pgm), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise SystemExit(f"cannot read {args.pgm}")
    resolution, origin = read_map_yaml(args.map_yaml)
    height, width = image.shape
    rows, cols = np.indices(image.shape)
    local_x = (cols + 0.5) * resolution
    local_y = (height - rows - 0.5) * resolution
    yaw = origin[2]
    world_x = origin[0] + math.cos(yaw) * local_x - math.sin(yaw) * local_y
    world_y = origin[1] + math.sin(yaw) * local_x + math.cos(yaw) * local_y

    reference, boxes = reference_mask(args.sdf, world_x, world_y, resolution)
    unknown = np.abs(image.astype(np.int16) - 205) <= 5
    predicted = image < 100
    evaluated = ~unknown

    tp = int((predicted & reference & evaluated).sum())
    fp = int((predicted & ~reference & evaluated).sum())
    fn = int((~predicted & reference & evaluated).sum())
    tn = int((~predicted & ~reference & evaluated).sum())
    precision = tp / max(1, tp + fp)
    recall = tp / max(1, tp + fn)
    f1 = 2 * precision * recall / max(1e-12, precision + recall)
    iou = tp / max(1, tp + fp + fn)

    result = {
        "sdf_file": str(args.sdf),
        "map_file": str(args.pgm),
        "static_collision_boxes": boxes,
        "evaluated_known_cells": int(evaluated.sum()),
        "true_positive": tp,
        "false_positive": fp,
        "false_negative": fn,
        "true_negative": tn,
        "precision": precision,
        "recall": recall,
        "f1": f1,
        "iou": iou,
        "note": "Metrics compare static SDF collision boxes against occupied known map cells; dynamic objects and unknown cells are excluded.",
    }
    args.output.write_text(json.dumps(result, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    print(json.dumps(result, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
