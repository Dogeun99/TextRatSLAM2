cmake_minimum_required(VERSION 3.10)
project(textslam_ros)

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# === ROS2 dependencies ===
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)
find_package(topological_msgs REQUIRED)

# === Non-ROS dependencies ===
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Ceres REQUIRED)

# nlohmann_json (header-only fallback)
find_package(nlohmann_json QUIET)
if(NOT nlohmann_json_FOUND)
  message(STATUS "nlohmann_json not found via find_package; assuming /usr/include/nlohmann/json.hpp")
endif()

# === TextSLAM external sources ===
# 본 연구 contribution: textslam_node (bridge). TextSLAM은 외부 코드로 보존.
# 옵션 (a) 채택: textslam_ros가 TextSLAM .cc 16개를 직접 컴파일 (TextSLAM 측 변경 최소화).
set(TEXTSLAM_ROOT "/home/asmr/TextSLAM")

set(TEXTSLAM_SOURCES
  ${TEXTSLAM_ROOT}/src/ORBextractor.cc
  ${TEXTSLAM_ROOT}/src/frame.cc
  ${TEXTSLAM_ROOT}/src/initializer.cc
  ${TEXTSLAM_ROOT}/src/keyframe.cc
  ${TEXTSLAM_ROOT}/src/map.cc
  ${TEXTSLAM_ROOT}/src/mapPts.cc
  ${TEXTSLAM_ROOT}/src/mapText.cc
  ${TEXTSLAM_ROOT}/src/optimizer.cc
  ${TEXTSLAM_ROOT}/src/setting.cc
  ${TEXTSLAM_ROOT}/src/system.cc
  ${TEXTSLAM_ROOT}/src/tool.cc
  ${TEXTSLAM_ROOT}/src/tracking.cc
  ${TEXTSLAM_ROOT}/src/loopClosing.cc
  ${TEXTSLAM_ROOT}/src/Sim3Solver.cc
  ${TEXTSLAM_ROOT}/src/Random.cpp
  ${TEXTSLAM_ROOT}/src/Timestamp.cpp
)

# === Include directories ===
include_directories(
  ${TEXTSLAM_ROOT}
  ${TEXTSLAM_ROOT}/include
  ${TEXTSLAM_ROOT}/src
  include
)

# === Executable ===
add_executable(textslam_node
  src/textslam_node.cpp
  ${TEXTSLAM_SOURCES}
)

ament_target_dependencies(textslam_node
  rclcpp
  sensor_msgs
  std_msgs
  geometry_msgs
  nav_msgs
  cv_bridge
  image_transport
  topological_msgs
)

target_link_libraries(textslam_node
  ${OpenCV_LIBS}
  ${CERES_LIBRARIES}
  Eigen3::Eigen
)

# === Compile flags (separated for own code vs external code) ===
# TextSLAM 외부 코드는 느슨하게 — 외부 코드 책임 분리.
# (Phase 1 standalone 빌드는 더 느슨한 플래그였으므로 일관성 유지.)
set_source_files_properties(
  ${TEXTSLAM_SOURCES}
  PROPERTIES COMPILE_FLAGS
  "-Wno-unused-parameter -Wno-unused-variable -Wno-sign-compare -Wno-reorder -Wno-deprecated-declarations -Wno-pessimizing-move"
)

# 본 연구 코드는 strict하되, transitive include 의 외부 헤더 경고는 제외:
# src/textslam_node.cpp 가 system.h → tracking.h → optimizer.h → auto_*.h 를 따라가며
# 외부 헤더의 -Wreorder, -Wpessimizing-move 등을 본 cpp 단위에 부착하므로 그것만 무시한다.
set_source_files_properties(
  src/textslam_node.cpp
  PROPERTIES COMPILE_FLAGS
  "-Wall -Wextra -Wpedantic -Wno-reorder -Wno-unused-parameter -Wno-pessimizing-move"
)

# === Install ===
install(TARGETS textslam_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

install(PROGRAMS
  scripts/run_paddleocr_on_textslam_outdoor.py
  scripts/run_paddleocr_on_textslam_indoor.py
  scripts/frame_id_republisher_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
