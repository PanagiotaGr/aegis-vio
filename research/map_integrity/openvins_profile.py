"""Documented OpenVINS configuration ablations; no estimator code changes."""
import argparse
import re
from pathlib import Path

PROFILES = {
    "fixed_calibration": {
        "calib_cam_extrinsics": False, "calib_cam_intrinsics": False, "calib_cam_timeoffset": False,
    },
    "dynamic_initialization": {"init_dyn_use": True},
    "fixed_calibration_dynamic_initialization": {
        "calib_cam_extrinsics": False, "calib_cam_intrinsics": False,
        "calib_cam_timeoffset": False, "init_dyn_use": True,
    },
}


def configure(text, profile):
    for key, value in PROFILES[profile].items():
        pattern = rf"^({key}:\s*)(true|false)([ \t]*(?:#.*)?)$"
        text, count = re.subn(pattern, lambda m, value=value: m[1]+str(value).lower()+m[3], text,
                              flags=re.MULTILINE)
        if count != 1:
            raise ValueError(f"Expected exactly one pinned boolean setting: {key}")
    return text


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--profile", choices=PROFILES, required=True)
    args = parser.parse_args()
    args.config.write_text(configure(args.config.read_text(), args.profile))


if __name__ == "__main__":
    main()
