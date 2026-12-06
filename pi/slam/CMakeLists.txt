# roverslam: the rover's on-board SLAM program (docs/slam.md). Needs robo-control (core/ for the bus
# session), zenoh-cpp with the zenoh-c backend, and, for the JPEG decode, libturbojpeg (turbojpeg.h).
# Without turbojpeg.h (the lab server) it still builds: frames are then recorded and not decoded, and
# test_tj_decoder is not built. The cross-build (pi/cross/inside-build.sh) requires it.
#
# Everything else of roverslam (the queues, the frame source, the recorder, the library) is header-only
# and tested without this file by `make pi-test` (pi/slam/test_*.cpp); only the bus and the decode
# need CMake. No protobuf: the messages are recorded as the bytes zenoh delivered.
cmake_minimum_required(VERSION 3.16)
project(roverslam VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

get_filename_component(_rover_root "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(ROBO_CONTROL_DIR "${_rover_root}/../robo-control" CACHE PATH "robo-control checkout")
option(ROBO_SANITIZE "Build with ASan and UBSan" OFF)
option(ROBO_WERROR "Treat warnings as errors" ON)

if(NOT EXISTS "${ROBO_CONTROL_DIR}/core/CMakeLists.txt")
  message(FATAL_ERROR "ROBO_CONTROL_DIR=${ROBO_CONTROL_DIR} has no core/CMakeLists.txt")
endif()

if(ROBO_SANITIZE)
  add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all)
  add_link_options(-fsanitize=address,undefined)
endif()

add_subdirectory("${ROBO_CONTROL_DIR}/core" robo_core)
if(NOT TARGET robo_bus)
  message(FATAL_ERROR "zenoh-cpp with the zenoh-c backend is required (robo_bus not defined)")
endif()

find_package(Threads REQUIRED)
find_path(TURBOJPEG_INCLUDE_DIR turbojpeg.h)
find_library(TURBOJPEG_LIBRARY turbojpeg)
if(TURBOJPEG_INCLUDE_DIR AND TURBOJPEG_LIBRARY)
  set(_have_tj ON)
  message(STATUS "roverslam: JPEG decoding with libturbojpeg (${TURBOJPEG_LIBRARY})")
elseif(CMAKE_CROSSCOMPILING)
  message(FATAL_ERROR "roverslam: no turbojpeg.h and libturbojpeg in the cross-build image")
else()
  set(_have_tj OFF)
  message(STATUS "roverslam: no turbojpeg.h here; built without the JPEG decode")
endif()

set(_warn -Wall -Wextra -Wshadow -Wconversion -Wno-sign-conversion)
if(ROBO_WERROR)
  list(APPEND _warn -Werror)
endif()

# The Pi's flags: -O3 and link-time optimisation on top of the cross-build's -march/-mtune
# (docs/slam.md, "Using the whole Pi").
set(_fast "")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64" AND CMAKE_BUILD_TYPE STREQUAL "Release")
  set(_fast -O3 -flto)
endif()

add_executable(roverslam main.cpp)
target_compile_definitions(roverslam PRIVATE ROVERSLAM_VERSION="${PROJECT_VERSION}" ROVERSLAM_HAVE_ZENOH=1)
target_compile_options(roverslam PRIVATE ${_warn} ${_fast})
target_link_options(roverslam PRIVATE ${_fast})
target_link_libraries(roverslam PRIVATE robo_bus Threads::Threads)
if(_have_tj)
  target_sources(roverslam PRIVATE tj_decoder.cpp)
  target_compile_definitions(roverslam PRIVATE ROVERSLAM_HAVE_TURBOJPEG=1)
  target_include_directories(roverslam SYSTEM PRIVATE "${TURBOJPEG_INCLUDE_DIR}")
  target_link_libraries(roverslam PRIVATE "${TURBOJPEG_LIBRARY}")

  # The decode's own test: it needs the real library, so it is built where there is one and run on the
  # Pi (the cross-build puts it beside roverslam).
  add_executable(test_tj_decoder test_tj_decoder.cpp tj_decoder.cpp)
  target_compile_options(test_tj_decoder PRIVATE ${_warn})
  target_include_directories(test_tj_decoder SYSTEM PRIVATE "${TURBOJPEG_INCLUDE_DIR}")
  target_link_libraries(test_tj_decoder PRIVATE "${TURBOJPEG_LIBRARY}")
endif()
