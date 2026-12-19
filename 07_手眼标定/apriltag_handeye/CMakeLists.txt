# AprilGrid 手眼标定工具（纯 C++，不依赖 ROS）
#
# 检测库直接用 kalibr 编译的那套 ethz_apriltag2 源码（thirdparty/ 下），
# 所以检测结果与 kalibr calibrate_cameras 内部完全一致。
# 它只依赖 OpenCV + Eigen，catkin 只是 kalibr 的外壳，这里不需要。

cmake_minimum_required(VERSION 3.10)
project(apriltag_handeye CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O2")

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

# ---------------- ethz_apriltag2（kalibr 同款检测库） ----------------
set(APRILTAG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/ethz_apriltag2")
if(NOT EXISTS "${APRILTAG_DIR}/include/apriltags/TagDetector.h")
  message(FATAL_ERROR
    "缺少 ${APRILTAG_DIR}\n"
    "在 07_手眼标定/apriltag_handeye 下执行：bash setup.sh\n"
    "（thirdparty 源码未自带时，会从 KALIB_APRILTAG_SRC 或 ~/kalibr_ws 拷贝）")
endif()

file(GLOB APRILTAG_SRC "${APRILTAG_DIR}/src/*.cc")
add_library(apriltag2 STATIC ${APRILTAG_SRC})
target_include_directories(apriltag2 PUBLIC
  "${APRILTAG_DIR}/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(apriltag2 PUBLIC ${OpenCV_LIBS})

# Eigen 的变量名在不同发行版不一致，两种都兼容
if(TARGET Eigen3::Eigen)
  target_link_libraries(apriltag2 PUBLIC Eigen3::Eigen)
elseif(EIGEN3_INCLUDE_DIRS)
  target_include_directories(apriltag2 PUBLIC ${EIGEN3_INCLUDE_DIRS})
else()
  target_include_directories(apriltag2 PUBLIC ${EIGEN3_INCLUDE_DIR})
endif()

# ---------------- 可执行文件 ----------------
# 阶段 1：只看检测（像素级，不涉及内参）
add_executable(detect src/detect.cpp src/board.cpp)
target_link_libraries(detect PRIVATE apriltag2 ${OpenCV_LIBS})

# 阶段 2：检测 + PnP -> T_cam_board，带重投影质检
add_executable(pose src/pose_tool.cpp src/pose.cpp src/board.cpp)
target_link_libraries(pose PRIVATE apriltag2 ${OpenCV_LIBS})

# 阶段 3/4：images/ + coords.json -> T_ee_cam（calibrateHandEye，5 算法 x 2 RPY 约定）
add_executable(solve src/solve.cpp src/pose.cpp src/board.cpp)
target_link_libraries(solve PRIVATE apriltag2 ${OpenCV_LIBS})

message(STATUS "OpenCV ${OpenCV_VERSION}")
message(STATUS "构建类型 ${CMAKE_BUILD_TYPE}")
