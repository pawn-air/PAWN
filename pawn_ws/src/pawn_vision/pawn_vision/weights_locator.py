"""Locate PAWN vision model weights for every way the package is run.

The weights are not shipped inside the Python package. They live in
``pawn_ws/src/pawn_vision/weights`` (filled by ``weights/download_weights.sh``)
or, in Docker, in the image's ``weights/`` folder. A plain ``colcon build``
copies the modules into ``install/`` without the weights, so a path relative to
``__file__`` alone is not enough. Search order:

1. ``PAWN_VISION_WEIGHTS`` (a folder), when set
2. ``weights/`` and ``models/`` next to the package or the module (source checkout, symlink install)
3. ``src/pawn_vision/weights`` of the colcon workspace this install belongs to
4. ``share/pawn_vision/weights`` of the installed package
5. ``weights/`` and ``models/`` in the current directory, then the training workspace
"""

from __future__ import annotations

import os
from pathlib import Path
from typing import List


def weight_search_dirs() -> List[Path]:
    here = Path(__file__).resolve().parent
    dirs: List[Path] = []
    env = os.environ.get("PAWN_VISION_WEIGHTS", "").strip()
    if env:
        dirs.append(Path(env).expanduser())
    dirs += [here.parent / "weights", here.parent / "models", here / "weights"]
    # install/pawn_vision/lib/pythonX/site-packages/pawn_vision -> <ws>/src/pawn_vision/weights
    for parent in here.parents:
        cand = parent / "src" / "pawn_vision" / "weights"
        if cand.is_dir():
            dirs.append(cand)
            break
    try:
        from ament_index_python.packages import get_package_share_directory

        dirs.append(Path(get_package_share_directory("pawn_vision")) / "weights")
    except Exception:
        pass
    dirs += [Path("weights"), Path("models"), Path.home() / "Desktop/Machine Learning/models"]
    return dirs


def find_weight(name: str) -> Path | None:
    for d in weight_search_dirs():
        p = d / name
        if p.is_file():
            return p
    return None
