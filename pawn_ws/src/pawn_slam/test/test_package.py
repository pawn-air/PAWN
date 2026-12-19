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
