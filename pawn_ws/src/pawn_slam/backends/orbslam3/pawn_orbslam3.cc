// SPDX-License-Identifier: GPL-3.0-or-later
// pawn_orbslam3: runs ORB-SLAM3 (monocular) for pawn_slam.tracking.orbslam3, frame by frame over a pipe.
//
// This program links ORB-SLAM3, which is GPLv3, so it is GPLv3 too: see LICENSE in this folder, which covers the
// whole folder (driver, build file, patch). The rest of pawn_slam only talks to it through stdin/stdout, as a
// separate program, and is not covered by it.
//
//   pawn_orbslam3 VOCABULARY SETTINGS
//
// stdin (binary, little-endian):
//   'F' f64 t, i32 width, i32 height, width*height bytes (mono8)   -> track one frame
//   'P'                                                            -> current map's points
//   'D'                                                            -> current map's points with descriptors
//   'E'                                                            -> the last frame's keypoints with descriptors
//   'Q' u32 n, n bytes output folder                               -> finish, write final results, exit
// stdout (one text line per request; ORB-SLAM3's own console output goes to stderr):
//   F <t> <state> <map_id> <keyframe 0|1> <n_tracked> <tx ty tz qx qy qz qw | nan x7>   T_map_cam (camera in map)
//   K <n> <u v> * n          tracked keypoints of that frame (pixels, distorted image), right after each F line
//   P <n> <x y z> * n        map points in the current map's frame
//   D <m> <map_id> * m <n> <x y z n_obs descriptor> * n
//                            m: every map that still exists (a merged map disappears: its points are in the other)
//   E <n> <u v descriptor> * n    all keypoints of the last frame, pixels of the undistorted image (same K)
//   Q <n_maps>               after writing <folder>/frames.txt and <folder>/points.txt
// state: 0 initializing, 1 ok, 2 lost (ORB-SLAM3 RECENTLY_LOST counts as lost here).
// map_id: counts up with every new map. Not ORB-SLAM3's own Map id: when it drops a young map (lost with few
//   keyframes) it starts the next one under the same id, in a new frame with a new scale. After a merge the older
//   map's id continues (the newer map moves into its frame).
// descriptor: ORB, 32 bytes as 64 hex digits.
//
// Final results (after all threads stopped, with bundle adjustment / loop closure corrections applied):
//   frames.txt   t map_id tx ty tz qx qy qz qw   T_map_cam of every tracked frame, each map in its own frame
//   points.txt   map_id x y z n_obs descriptor   every good map point
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>

#include "Atlas.h"
#include "KeyFrame.h"
#include "LocalMapping.h"
#include "LoopClosing.h"
#include "Map.h"
#include "MapPoint.h"
#include "System.h"
#include "Tracking.h"

namespace {

FILE* g_out = nullptr;  // the protocol channel (the original stdout)

template <typename T>
bool read_value(T& v) {
  return std::fread(&v, sizeof(T), 1, stdin) == 1;
}

int state_code(int s) {
  using T = ORB_SLAM3::Tracking;
  if (s == T::OK || s == T::OK_KLT) return 1;
  if (s == T::RECENTLY_LOST || s == T::LOST) return 2;
  return 0;
}

// A map's first keyframe identifies it (keyframe ids are never reused): see map_id above.
unsigned long map_uid(ORB_SLAM3::Map* map) {
  static std::map<unsigned long, unsigned long> known;
  return known.emplace(map->GetInitKFid(), known.size()).first->second;
}

std::string hex(const cv::Mat& descriptor) {
  static const char digits[] = "0123456789abcdef";
  std::string s(64, '0');
  const unsigned char* d = descriptor.ptr<unsigned char>();
  for (int i = 0; i < 32; ++i) {
    s[2 * i] = digits[d[i] >> 4];
    s[2 * i + 1] = digits[d[i] & 15];
  }
  return s;
}

void write_pose(const Sophus::SE3f& T_wc) {
  const Eigen::Vector3f t = T_wc.translation();
  const Eigen::Quaternionf q = T_wc.unit_quaternion();
  std::fprintf(g_out, " %.9g %.9g %.9g %.9g %.9g %.9g %.9g", t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w());
}

void track(ORB_SLAM3::System& slam) {
  double t;
  int32_t w, h;
  if (!read_value(t) || !read_value(w) || !read_value(h) || w <= 0 || h <= 0) {
    throw std::runtime_error("bad frame header");
  }
  cv::Mat im(h, w, CV_8UC1);
  if (std::fread(im.data, 1, size_t(w) * h, stdin) != size_t(w) * h) throw std::runtime_error("short frame");

  const Sophus::SE3f T_cw = slam.TrackMonocular(im, t);
  ORB_SLAM3::Tracking* tr = slam.GetTracker();
  const int state = state_code(slam.GetTrackingState());
  const ORB_SLAM3::Frame& f = tr->mCurrentFrame;
  const bool keyframe = state == 1 && f.mpReferenceKF && f.mpReferenceKF->mnFrameId == f.mnId;
  ORB_SLAM3::Map* map = slam.GetAtlas()->GetCurrentMap();
  static unsigned long map_id = 0;  // while there is no pose: the last map
  if (state == 1 && map) map_id = map_uid(map);

  std::vector<cv::Point2f> kps;
  if (state == 1) {
    for (size_t i = 0; i < f.mvpMapPoints.size(); ++i) {
      if (f.mvpMapPoints[i] && !f.mvbOutlier[i]) kps.push_back(f.mvKeys[i].pt);
    }
  }
  std::fprintf(g_out, "F %.9f %d %lu %d %zu", t, state, map_id, keyframe ? 1 : 0, kps.size());
  if (state == 1) {
    write_pose(T_cw.inverse());
  } else {
    std::fprintf(g_out, " nan nan nan nan nan nan nan");
  }
  std::fprintf(g_out, "\nK %zu", kps.size());
  for (const auto& p : kps) std::fprintf(g_out, " %.2f %.2f", p.x, p.y);
  std::fprintf(g_out, "\n");
  std::fflush(g_out);
}

void points(ORB_SLAM3::System& slam) {
  std::vector<Eigen::Vector3f> pts;
  if (ORB_SLAM3::Map* map = slam.GetAtlas()->GetCurrentMap()) {
    for (ORB_SLAM3::MapPoint* mp : map->GetAllMapPoints()) {
      if (mp && !mp->isBad()) pts.push_back(mp->GetWorldPos());
    }
  }
  std::fprintf(g_out, "P %zu", pts.size());
  for (const auto& p : pts) std::fprintf(g_out, " %.6g %.6g %.6g", p.x(), p.y(), p.z());
  std::fprintf(g_out, "\n");
  std::fflush(g_out);
}

void landmarks(ORB_SLAM3::System& slam) {
  std::vector<unsigned long> ids;
  for (ORB_SLAM3::Map* map : slam.GetAtlas()->GetAllMaps()) {
    if (map && !map->IsBad() && map->KeyFramesInMap() > 0) ids.push_back(map_uid(map));
  }
  std::fprintf(g_out, "D %zu", ids.size());
  for (unsigned long id : ids) std::fprintf(g_out, " %lu", id);
  std::vector<ORB_SLAM3::MapPoint*> good;
  if (ORB_SLAM3::Map* map = slam.GetAtlas()->GetCurrentMap()) {
    for (ORB_SLAM3::MapPoint* mp : map->GetAllMapPoints()) {
      if (mp && !mp->isBad() && !mp->GetDescriptor().empty()) good.push_back(mp);
    }
  }
  std::fprintf(g_out, " %zu", good.size());
  for (ORB_SLAM3::MapPoint* mp : good) {
    const Eigen::Vector3f p = mp->GetWorldPos();
    std::fprintf(g_out, " %.6g %.6g %.6g %d %s", p.x(), p.y(), p.z(), mp->Observations(),
                 hex(mp->GetDescriptor()).c_str());
  }
  std::fprintf(g_out, "\n");
  std::fflush(g_out);
}

void features(ORB_SLAM3::System& slam) {
  const ORB_SLAM3::Frame& f = slam.GetTracker()->mCurrentFrame;
  const size_t n = std::min(f.mvKeysUn.size(), size_t(std::max(0, f.mDescriptors.rows)));
  std::fprintf(g_out, "E %zu", n);
  for (size_t i = 0; i < n; ++i) {
    std::fprintf(g_out, " %.2f %.2f %s", f.mvKeysUn[i].pt.x, f.mvKeysUn[i].pt.y,
                 hex(f.mDescriptors.row(int(i))).c_str());
  }
  std::fprintf(g_out, "\n");
  std::fflush(g_out);
}

void finish(ORB_SLAM3::System& slam) {
  uint32_t n;
  if (!read_value(n) || n > 4096) throw std::runtime_error("bad output folder");
  std::string folder(n, '\0');
  if (std::fread(&folder[0], 1, n, stdin) != n) throw std::runtime_error("short output folder");

  slam.Shutdown();  // asks the threads to stop, but (in this ORB-SLAM3 version) does not wait for them
  for (int i = 0; i < 6000; ++i) {  // up to 60 s
    if (slam.GetLocalMapper()->isFinished() && slam.GetLoopCloser()->isFinished() &&
        !slam.GetLoopCloser()->isRunningGBA()) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  // Per-frame poses as ORB-SLAM3's SaveTrajectoryEuRoC computes them (relative to the reference keyframe, which
  // bundle adjustment and loop closing moved), but in each map's own frame and for every map.
  ORB_SLAM3::Tracking* tr = slam.GetTracker();
  std::ofstream fr(folder + "/frames.txt");
  fr << std::setprecision(9);
  auto lRef = tr->mlpReferences.begin();
  auto lT = tr->mlFrameTimes.begin();
  auto lLost = tr->mlbLost.begin();
  std::set<double> seen;
  for (auto lit = tr->mlRelativeFramePoses.begin(); lit != tr->mlRelativeFramePoses.end(); ++lit, ++lRef, ++lT, ++lLost) {
    if (*lLost || !seen.insert(*lT).second) continue;  // lost, or a repeated entry while not tracking
    ORB_SLAM3::KeyFrame* kf = *lRef;
    Sophus::SE3f T_rk;  // reference keyframe culled: walk up the spanning tree
    while (kf && kf->isBad()) {
      T_rk = T_rk * kf->mTcp;
      kf = kf->GetParent();
    }
    if (!kf || !kf->GetMap() || kf->GetMap()->IsBad()) continue;
    const Sophus::SE3f T_wc = ((*lit) * T_rk * kf->GetPose()).inverse();
    const Eigen::Vector3f t = T_wc.translation();
    const Eigen::Quaternionf q = T_wc.unit_quaternion();
    fr << std::fixed << std::setprecision(9) << *lT << " " << map_uid(kf->GetMap()) << " " << t.x() << " " << t.y()
       << " " << t.z() << " " << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << "\n";
  }
  fr.close();

  std::ofstream pf(folder + "/points.txt");
  int n_maps = 0;
  for (ORB_SLAM3::Map* map : slam.GetAtlas()->GetAllMaps()) {
    if (!map || map->IsBad() || map->KeyFramesInMap() == 0) continue;
    ++n_maps;
    for (ORB_SLAM3::MapPoint* mp : map->GetAllMapPoints()) {
      if (!mp || mp->isBad() || mp->GetDescriptor().empty()) continue;
      const Eigen::Vector3f p = mp->GetWorldPos();
      pf << map_uid(map) << " " << p.x() << " " << p.y() << " " << p.z() << " " << mp->Observations() << " "
         << hex(mp->GetDescriptor()) << "\n";
    }
  }
  pf.close();
  std::fprintf(g_out, "Q %d\n", n_maps);
  std::fflush(g_out);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 3) {
    std::fprintf(stderr, "usage: %s VOCABULARY SETTINGS  (protocol on stdin/stdout, see the source)\n", argv[0]);
    return 2;
  }
  // Keep the real stdout for the protocol; everything ORB-SLAM3 prints goes to stderr.
  g_out = fdopen(dup(STDOUT_FILENO), "w");
  dup2(STDERR_FILENO, STDOUT_FILENO);

  ORB_SLAM3::System slam(argv[1], argv[2], ORB_SLAM3::System::MONOCULAR, false);
  std::fprintf(g_out, "READY\n");
  std::fflush(g_out);

  try {
    int c;
    while ((c = std::fgetc(stdin)) != EOF) {
      if (c == 'F') {
        track(slam);
      } else if (c == 'P') {
        points(slam);
      } else if (c == 'D') {
        landmarks(slam);
      } else if (c == 'E') {
        features(slam);
      } else if (c == 'Q') {
        finish(slam);
        std::fflush(nullptr);
        _exit(0);  // skip ORB-SLAM3's static teardown: its threads still hold pointers
      } else {
        throw std::runtime_error("unknown request " + std::to_string(c));
      }
    }
  } catch (const std::exception& e) {
    std::fprintf(stderr, "pawn_orbslam3: %s\n", e.what());
    std::fflush(nullptr);
    _exit(1);
  }
  std::fflush(nullptr);
  _exit(0);  // stdin closed without Q
}
