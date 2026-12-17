"""Minimal ROS 2 Jazzy include compatibility for the pinned OpenVINS source.

Header changes follow the compatibility approach in upstream PR #500:
https://github.com/rpng/open_vins/pull/500. No filter math is modified.
"""
import argparse
from pathlib import Path


def patch(root):
    changes = {
        "ROS2Visualizer.h": {
            "image_transport/image_transport.h": "image_transport/image_transport.hpp",
            "tf2_geometry_msgs/tf2_geometry_msgs.h": "tf2_geometry_msgs/tf2_geometry_msgs.hpp",
            "cv_bridge/cv_bridge.h": "cv_bridge/cv_bridge.hpp",
        },
        "ROSVisualizerHelper.h": {
            "tf2_geometry_msgs/tf2_geometry_msgs.h": "tf2_geometry_msgs/tf2_geometry_msgs.hpp",
        },
    }
    for name, replacements in changes.items():
        path = root / "ov_msckf/src/ros" / name
        text = path.read_text()
        # Helper also supports ROS 1; retain its include when the newer one is absent.
        for old, new in replacements.items():
            line = f"#include <{old}>"
            if line not in text:
                raise ValueError(f"Expected pinned header not found: {name}: {old}")
            text = text.replace(line, f"#if __has_include(<{new}>)\n#include <{new}>\n"
                                f"#else\n{line}\n#endif")
        path.write_text(text)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    patch(parser.parse_args().source)
