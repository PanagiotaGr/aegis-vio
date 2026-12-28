#!/usr/bin/env python3
"""Compute reproducible occupancy-map summary metrics from a saved ROS map."""
import argparse
import json
from pathlib import Path

import cv2
import numpy as np


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("pgm", type=Path)
    parser.add_argument("--output", type=Path, default=None)
    args = parser.parse_args()
    image = cv2.imread(str(args.pgm), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise SystemExit(f"cannot read map image: {args.pgm}")
    unknown = np.abs(image.astype(np.int16) - 205) <= 5
    occupied = image < 100
    free = image > 220
    cells = image.size
    result = {
        "map_file": str(args.pgm),
        "width": int(image.shape[1]),
        "height": int(image.shape[0]),
        "cells": int(cells),
        "known_cells": int((~unknown).sum()),
        "unknown_cells": int(unknown.sum()),
        "free_cells": int((free & ~unknown).sum()),
        "occupied_cells": int((occupied & ~unknown).sum()),
        "coverage_fraction": float((~unknown).mean()),
        "coverage_percent": float(100.0 * (~unknown).mean()),
        "free_fraction_of_known": float((free & ~unknown).sum() / max(1, (~unknown).sum())),
        "occupied_fraction_of_known": float((occupied & ~unknown).sum() / max(1, (~unknown).sum())),
    }
    text = json.dumps(result, indent=2, sort_keys=True) + "\n"
    if args.output:
        args.output.write_text(text, encoding="utf-8")
    print(text, end="")


if __name__ == "__main__":
    main()
