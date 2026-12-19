# SPDX-License-Identifier: GPL-3.0-or-later
# pawn_orbslam3: the ORB-SLAM3 driver for pawn_slam (not part of the colcon build; scripts/build_orbslam3.sh builds it).
cmake_minimum_required(VERSION 3.16)
project(pawn_orbslam3 CXX)

set(ORB_SLAM3_DIR "$ENV{HOME}/pawn_deps/ORB_SLAM3" CACHE PATH "ORB-SLAM3 source tree, built")
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
# Same flags as ORB-SLAM3 itself: Eigen's alignment must match across the libraries (-march=native).
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -O3 -std=c++11")
set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -march=native")
add_definitions(-DCOMPILEDWITHC11)

find_package(OpenCV 4.4 REQUIRED)
find_package(Eigen3 3.1.0 REQUIRED)
find_package(Pangolin REQUIRED)

add_executable(pawn_orbslam3 pawn_orbslam3.cc)
target_include_directories(pawn_orbslam3 PRIVATE
  ${ORB_SLAM3_DIR} ${ORB_SLAM3_DIR}/include ${ORB_SLAM3_DIR}/include/CameraModels ${ORB_SLAM3_DIR}/Thirdparty/Sophus
  ${EIGEN3_INCLUDE_DIR} ${Pangolin_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
target_link_libraries(pawn_orbslam3 PRIVATE
  ${ORB_SLAM3_DIR}/lib/libORB_SLAM3.so
  ${ORB_SLAM3_DIR}/Thirdparty/DBoW2/lib/libDBoW2.so
  ${ORB_SLAM3_DIR}/Thirdparty/g2o/lib/libg2o.so
  ${OpenCV_LIBS} ${Pangolin_LIBRARIES} boost_serialization crypto pthread)
set_target_properties(pawn_orbslam3 PROPERTIES
  BUILD_RPATH "${ORB_SLAM3_DIR}/lib;${ORB_SLAM3_DIR}/Thirdparty/DBoW2/lib;${ORB_SLAM3_DIR}/Thirdparty/g2o/lib;${Pangolin_DIR}/../..")
