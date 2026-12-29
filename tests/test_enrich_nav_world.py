import xml.etree.ElementTree as ET
from pathlib import Path

from scripts.enrich_nav_world import enrich


def test_native_scene_enrichment_preserves_physics(tmp_path):
    root = Path(__file__).resolve().parents[1]
    worlds = root / "ros2_ws/src/aegis_vio_ros/worlds"
    for filename in ("aegis_nav_lab.sdf", "aegis_nav_dynamic.sdf"):
        source = worlds / filename
        target = tmp_path / filename
        count = enrich(source, target)
        original = ET.parse(source)
        enriched = ET.parse(target)
        assert count == 568
        for tag in ("collision", "inertial", "joint", "sensor", "plugin"):
            assert [ET.tostring(x) for x in original.findall(f".//{tag}")] == [
                ET.tostring(x) for x in enriched.findall(f".//{tag}")]
        assert len(enriched.findall(".//visual")) == len(original.findall(".//visual")) + count
        other = tmp_path / ("repeat_" + filename)
        enrich(source, other)
        assert target.read_bytes() == other.read_bytes()


def test_moving_texture_is_opt_in_visual_only(tmp_path):
    source = Path(__file__).resolve().parents[1] / "ros2_ws/src/aegis_vio_ros/worlds/aegis_nav_dynamic.sdf"
    baseline, textured, repeat = (tmp_path / name for name in ("base.sdf", "texture.sdf", "repeat.sdf"))
    assert enrich(source, baseline) == 568
    assert enrich(source, textured, moving_texture=True) == 736
    enrich(source, repeat, moving_texture=True)
    assert textured.read_bytes() == repeat.read_bytes()
    a, b = ET.parse(baseline), ET.parse(textured)
    for tag in ("collision", "inertial", "joint", "sensor", "plugin"):
        assert [ET.tostring(x) for x in a.findall(f".//{tag}")] == [
            ET.tostring(x) for x in b.findall(f".//{tag}")]
    model = b.find(".//model[@name='crossing_obstacle']")
    assert len(model.findall("link/visual")) == 169
