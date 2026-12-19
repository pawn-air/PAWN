#!/usr/bin/env bash
# Builds ORB-SLAM3 (UZ-SLAMLab, GPLv3) and the pawn_orbslam3 driver OUTSIDE the repo, without sudo.
#
#   pawn_ws/src/pawn_slam/scripts/build_orbslam3.sh [DEPS_DIR]      (default: $PAWN_DEPS or ~/pawn_deps)
#
# Result: DEPS_DIR/bin/pawn_orbslam3 and DEPS_DIR/ORB_SLAM3/Vocabulary/ORBvoc.txt, which
# pawn_slam.tracking.orbslam3 finds by default. Pinned versions: Pangolin v0.6 (what ORB-SLAM3 was written
# against; uses GLEW, no libepoxy) and ORB-SLAM3 v1.0 + one patch (backends/orbslam3/orbslam3.patch: public
# accessors for the driver). Takes ~15 min. JOBS defaults to 3: each ORB-SLAM3 file needs ~2 GB of RAM to
# compile, and more parallel jobs made a 15 GB machine run out of memory.
set -euo pipefail

DEPS=$(realpath -m "${1:-${PAWN_DEPS:-$HOME/pawn_deps}}")
PKG=$(cd "$(dirname "$0")/.." && pwd)
JOBS=${JOBS:-3}
ORB_SLAM3_COMMIT=4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4
PANGOLIN_TAG=v0.6

need=(cmake g++ git ninja-build libeigen3-dev libboost-serialization-dev libssl-dev libglew-dev libgl1-mesa-dev
      libopencv-dev)
missing=()
for p in "${need[@]}"; do dpkg -s "$p" >/dev/null 2>&1 || missing+=("$p"); done
if ((${#missing[@]})); then
  echo "missing packages, install them first:  sudo apt install ${missing[*]}" >&2
  exit 1
fi

mkdir -p "$DEPS" "$DEPS/bin"
echo "== dependencies in $DEPS ($JOBS jobs)"

if [ ! -d "$DEPS/Pangolin" ]; then git clone https://github.com/stevenlovegrove/Pangolin.git "$DEPS/Pangolin"; fi
git -C "$DEPS/Pangolin" checkout -q "$PANGOLIN_TAG"
echo "== Pangolin $PANGOLIN_TAG"
# -include cstdint: Pangolin 0.6 predates GCC 13, which no longer pulls <cstdint> in transitively.
cmake -S "$DEPS/Pangolin" -B "$DEPS/Pangolin/build" -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$DEPS/install" -DCMAKE_CXX_FLAGS="-include cstdint" \
  -DBUILD_TESTS=OFF -DBUILD_TOOLS=OFF -DBUILD_EXAMPLES=OFF -DBUILD_PANGOLIN_PYTHON=OFF \
  -DBUILD_PYPANGOLIN_MODULE=OFF -DBUILD_PANGOLIN_VIDEO=OFF -DBUILD_PANGOLIN_FFMPEG=OFF \
  -DBUILD_PANGOLIN_LIBREALSENSE=OFF -DBUILD_PANGOLIN_LIBREALSENSE2=OFF -DBUILD_PANGOLIN_OPENNI=OFF \
  -DBUILD_PANGOLIN_OPENNI2=OFF -DBUILD_PANGOLIN_TOON=OFF -DBUILD_PANGOLIN_LIBOPENEXR=OFF >/dev/null
cmake --build "$DEPS/Pangolin/build" -j "$JOBS"
cmake --install "$DEPS/Pangolin/build" >/dev/null

ORB="$DEPS/ORB_SLAM3"
if [ ! -d "$ORB" ]; then git clone https://github.com/UZ-SLAMLab/ORB_SLAM3.git "$ORB"; fi
if [ "$(git -C "$ORB" rev-parse HEAD)" != "$ORB_SLAM3_COMMIT" ]; then git -C "$ORB" checkout -q "$ORB_SLAM3_COMMIT"; fi
echo "== ORB-SLAM3 ${ORB_SLAM3_COMMIT:0:7} + pawn patch"
if git -C "$ORB" apply --check "$PKG/backends/orbslam3/orbslam3.patch" 2>/dev/null; then
  git -C "$ORB" apply "$PKG/backends/orbslam3/orbslam3.patch"
elif ! git -C "$ORB" apply --reverse --check "$PKG/backends/orbslam3/orbslam3.patch" 2>/dev/null; then
  echo "$ORB has local changes the pawn patch does not apply to; check 'git -C $ORB diff'" >&2
  exit 1
fi
for d in DBoW2 g2o; do
  cmake -S "$ORB/Thirdparty/$d" -B "$ORB/Thirdparty/$d/build" -G Ninja -DCMAKE_BUILD_TYPE=Release >/dev/null
  cmake --build "$ORB/Thirdparty/$d/build" -j "$JOBS"
done
[ -f "$ORB/Vocabulary/ORBvoc.txt" ] || tar -xf "$ORB/Vocabulary/ORBvoc.txt.tar.gz" -C "$ORB/Vocabulary"
cmake -S "$ORB" -B "$ORB/build" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$DEPS/install" >/dev/null
cmake --build "$ORB/build" -j "$JOBS" --target ORB_SLAM3        # the library only, not the examples

echo "== pawn_orbslam3 driver"
cmake -S "$PKG/backends/orbslam3" -B "$DEPS/build/pawn_orbslam3" -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DORB_SLAM3_DIR="$ORB" -DCMAKE_PREFIX_PATH="$DEPS/install" >/dev/null
cmake --build "$DEPS/build/pawn_orbslam3" -j "$JOBS"
install -m 755 "$DEPS/build/pawn_orbslam3/pawn_orbslam3" "$DEPS/bin/"     # also while a run uses the old one
echo "== done: $DEPS/bin/pawn_orbslam3, vocabulary $ORB/Vocabulary/ORBvoc.txt"
