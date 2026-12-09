# What programs that use OpenCV build against (rover-bot#37): the reviewed static OpenCV 5.1.0 that
# pi/build-opencv.sh installs, found exactly, with the repo's flags. A later program (roverslam)
# adds this directory with add_subdirectory and links `rover_cv`; here it also builds
# the benchmark (pi/bench) and the numerical self-test (cv_selftest), when it is the top project.
#
#   cmake -S pi/vision -B build/vision -DOPENCV_PREFIX=<prefix>   (the Makefile does: make bench, opencv-test)
cmake_minimum_required(VERSION 3.16)
if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  project(rover_vision CXX)
  set(ROVER_VISION_TOP ON)
endif()

set(OPENCV_PREFIX "" CACHE PATH "where pi/build-opencv.sh installed OpenCV 5.1.0")
if(NOT OPENCV_PREFIX AND CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64" AND IS_DIRECTORY /opt/rover/opencv-5.1.0)
  set(OPENCV_PREFIX /opt/rover/opencv-5.1.0)
endif()
if(NOT EXISTS "${OPENCV_PREFIX}/lib/cmake/opencv5/OpenCVConfig.cmake")
  message(FATAL_ERROR "OpenCV 5.1.0 is not built at '${OPENCV_PREFIX}': run `make opencv` on this machine, or `make cross-opencv` for the Pi (or pass -DOPENCV_PREFIX=...)")
endif()

# The static OpenCV's link interface names Eigen3::Eigen (the system's 3.4.0, as at build time).
find_package(Eigen3 3.4 CONFIG REQUIRED PATHS /usr/share/eigen3/cmake)

# Condition 10: the exact version, by config file, in the reviewed prefix only.
find_package(OpenCV 5.1 EXACT CONFIG REQUIRED PATHS "${OPENCV_PREFIX}" NO_DEFAULT_PATH)

add_library(rover_cv INTERFACE)
target_link_libraries(rover_cv INTERFACE ${OpenCV_LIBS})
target_include_directories(rover_cv SYSTEM INTERFACE ${OpenCV_INCLUDE_DIRS})
target_include_directories(rover_cv INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}")   # cv.hpp
# The bundled zlib and CLAPACK must not leak into, or be interposed on, anything else in the process
# (CLAPACK's xerbla calls exit; link no other BLAS or LAPACK).
target_link_options(rover_cv INTERFACE -Wl,--exclude-libs,ALL)
target_compile_features(rover_cv INTERFACE cxx_std_17)
# The repo's flags: the Pi's -O3 for the Cortex-A72 with link-time optimisation (docs/slam.md,
# "Using the whole Pi"), plain -O2 elsewhere.
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64")
  target_compile_options(rover_cv INTERFACE -O3 -mcpu=cortex-a72 -flto)
  target_link_options(rover_cv INTERFACE -O3 -mcpu=cortex-a72 -flto)
else()
  target_compile_options(rover_cv INTERFACE -O2)
endif()
target_compile_options(rover_cv INTERFACE -Wall -Wextra)

if(ROVER_VISION_TOP)
  add_executable(cv_selftest test_cv.cpp)
  target_link_libraries(cv_selftest PRIVATE rover_cv)

  add_executable(bench ../bench/bench.cpp)
  target_link_libraries(bench PRIVATE rover_cv)
  find_path(TURBOJPEG_INCLUDE_DIR turbojpeg.h)
  find_library(TURBOJPEG_LIBRARY turbojpeg)
  if(TURBOJPEG_INCLUDE_DIR AND TURBOJPEG_LIBRARY)
    target_compile_definitions(bench PRIVATE ROVER_HAVE_TURBOJPEG=1)
    target_include_directories(bench PRIVATE "${TURBOJPEG_INCLUDE_DIR}")
    target_link_libraries(bench PRIVATE "${TURBOJPEG_LIBRARY}")
    message(STATUS "bench: JPEG decoding with libturbojpeg")
  else()
    message(STATUS "bench: no turbojpeg.h here; it reads PGM frames and skips the JPEG rows")
  endif()
endif()
