"""The package description stays readable: colcon silently stops treating the package as a ROS one otherwise, and
``ros2 run`` / ``ros2 launch`` no longer find it."""
import ast
import importlib.util
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_package_xml_is_valid():
    root = ET.parse(ROOT / "package.xml").getroot()
    assert root.findtext("name") == "pawn_slam"
    assert root.findtext("export/build_type") == "ament_python"


def test_every_command_exists():
    text = (ROOT / "setup.py").read_text("utf-8")
    commands = [n.value for n in ast.walk(ast.parse(text)) if isinstance(n, ast.Constant)
                and isinstance(n.value, str) and " = pawn_slam." in n.value]
    assert len(commands) >= 9
    for c in commands:
        module, func = c.split(" = ")[1].split(":")
        source = Path(importlib.util.find_spec(module).origin).read_text("utf-8")
        assert any(isinstance(n, ast.FunctionDef) and n.name == func for n in ast.parse(source).body), c


def test_rviz_configs_show_the_topics():
    import yaml
    topics = {}
    for name in ("offline_slam", "two_drones"):
        d = yaml.safe_load((ROOT / "rviz" / f"{name}.rviz").read_text("utf-8"))["Visualization Manager"]
        assert d["Global Options"]["Fixed Frame"] == "world"
        topics[name] = {x["Topic"]["Value"] for x in d["Displays"] if "Topic" in x}
        assert "/global_map/pointcloud" in topics[name]
    assert {f"/{n}/slam/{t}" for n in ("drone_1", "drone_2") for t in ("path", "pose", "debug_image")} \
        < topics["two_drones"]
    assert {f"/drone_1/slam/{t}" for t in ("path", "map_points", "debug_image")} < topics["offline_slam"]


def test_each_drone_uses_its_own_calibration():
    from pawn_slam.common.camera_model import PinholeCamera
    from pawn_slam.offline.track import drone_config
    for drone, fx, own in (("tello1", 920.8, True), ("sim2", 690.0, True), ("tello9", 920.8, False)):
        path, found = drone_config(drone, "camera_info")
        assert found is own and abs(PinholeCamera.from_yaml(path).fx - fx) < 0.1
        assert drone_config(drone, "mount")[1] is own
