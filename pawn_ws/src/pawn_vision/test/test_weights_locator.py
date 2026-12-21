"""weights_locator must find weights after a plain (non-symlink) colcon install."""

import importlib.util
import os
import shutil
import tempfile
import unittest
from pathlib import Path

LOCATOR = Path(__file__).resolve().parents[1] / "pawn_vision" / "weights_locator.py"


def _load_copy(dst_dir: Path):
    dst_dir.mkdir(parents=True, exist_ok=True)
    dst = dst_dir / "weights_locator.py"
    shutil.copy2(LOCATOR, dst)
    spec = importlib.util.spec_from_file_location(f"wl_{abs(hash(dst))}", dst)
    mod = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(mod)
    return mod


class WeightsLocatorTest(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.ws = Path(self._tmp.name).resolve() / "pawn_ws"
        self.src_weights = self.ws / "src" / "pawn_vision" / "weights"
        self.src_weights.mkdir(parents=True)
        (self.src_weights / "yolo11s.pt").write_bytes(b"w")
        self._env = os.environ.pop("PAWN_VISION_WEIGHTS", None)

    def tearDown(self) -> None:
        if self._env is not None:
            os.environ["PAWN_VISION_WEIGHTS"] = self._env
        else:
            os.environ.pop("PAWN_VISION_WEIGHTS", None)
        self._tmp.cleanup()

    def test_finds_source_weights_from_colcon_install(self) -> None:
        site = self.ws / "install" / "pawn_vision" / "lib" / "python3.12" / "site-packages" / "pawn_vision"
        mod = _load_copy(site)
        self.assertEqual(mod.find_weight("yolo11s.pt"), self.src_weights / "yolo11s.pt")

    def test_env_var_wins(self) -> None:
        other = Path(self._tmp.name).resolve() / "elsewhere"
        other.mkdir()
        (other / "yolo11s.pt").write_bytes(b"e")
        os.environ["PAWN_VISION_WEIGHTS"] = str(other)
        mod = _load_copy(self.ws / "install" / "pawn_vision" / "lib" / "site-packages" / "pawn_vision")
        self.assertEqual(mod.find_weight("yolo11s.pt"), other / "yolo11s.pt")

    def test_missing_weight_returns_none(self) -> None:
        mod = _load_copy(self.ws / "install" / "pawn_vision" / "lib" / "site-packages" / "pawn_vision")
        self.assertIsNone(mod.find_weight("does_not_exist_123.pt"))


if __name__ == "__main__":
    unittest.main()
