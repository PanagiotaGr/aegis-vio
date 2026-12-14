"""Build controlled Gazebo world variants from the existing native world.

No trajectory or sensor samples are generated here. Gazebo renders the
cameras and integrates the physical robot, with native IMU noise where requested.
"""
from pathlib import Path
import xml.etree.ElementTree as ET

SCENARIOS = ("nominal", "blur", "low_light", "feature_poor", "feature_dropout", "imu_noise", "mixed")


def build_world(source, target, scenario):
    if scenario not in SCENARIOS:
        raise ValueError(f"Unknown scenario {scenario}")
    tree = ET.parse(source)
    world = tree.getroot().find("world")
    if world is None:
        raise ValueError("Missing world")
    if scenario in ("low_light", "mixed"):
        world.find("scene/ambient").text = "0.025 0.025 0.025 1"
        world.find("scene/background").text = "0.04 0.04 0.04 1"
        for light in world.findall("light"):
            light.find("diffuse").text = "0.06 0.06 0.06 1"
        for ambient in world.findall(".//material/ambient"):
            rgb = [float(x) for x in ambient.text.split()]
            ambient.text = " ".join(str(x*.06) for x in rgb[:3])+" 1"
    if scenario in ("feature_poor", "mixed"):
        # Remove visual-only landmarks; never remove a collision object.
        for model in list(world.findall("model")):
            if model.get("name", "").startswith(("tile_", "feature_")):
                if model.find(".//collision") is not None:
                    raise ValueError("Refusing to remove collision geometry")
                world.remove(model)
    if scenario in ("imu_noise", "mixed"):
        sensor = world.find(".//sensor[@type='imu']")
        if sensor is None or sensor.find("imu") is not None:
            raise ValueError("Unexpected baseline IMU configuration")
        imu = ET.SubElement(sensor, "imu")
        for name, sigma in (("angular_velocity", .02), ("linear_acceleration", .15)):
            group = ET.SubElement(imu, name)
            for axis in ("x", "y", "z"):
                noise = ET.SubElement(ET.SubElement(group, axis), "noise", {"type": "gaussian"})
                ET.SubElement(noise, "mean").text = "0"
                ET.SubElement(noise, "stddev").text = str(sigma)
    target = Path(target)
    target.parent.mkdir(parents=True, exist_ok=True)
    tree.write(target, encoding="utf-8", xml_declaration=True)
    return {"scenario": scenario, "dropout": scenario in ("feature_dropout", "mixed"),
            "blur_pixels": 9 if scenario in ("blur", "mixed") else 0,
            "native_imu_noise": scenario in ("imu_noise", "mixed")}
