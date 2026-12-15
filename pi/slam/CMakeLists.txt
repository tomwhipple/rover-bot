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

# Without turbojpeg.h but with libjpeg's own API (jpeglib.h: the lab server, where the twin's tests run
# roverslam live), roverslam decodes with that (jpeg_decoder.hpp): the same library and settings, so the
# front end and the odometry run on the host too. Never both libraries: their symbols clash.
set(_have_lj OFF)
if(NOT _have_tj)
  find_path(LIBJPEG_INCLUDE_DIR jpeglib.h)
  find_library(LIBJPEG_LIBRARY jpeg)
  if(LIBJPEG_INCLUDE_DIR AND LIBJPEG_LIBRARY)
    set(_have_lj ON)
    message(STATUS "roverslam: JPEG decoding with libjpeg's own API (${LIBJPEG_LIBRARY})")
  endif()
endif()

# OpenCV 5.1.0 for the front end (pi/slam/front_end.hpp), found the way pi/vision does it
# (pi/vision/CMakeLists.txt defines rover_cv). Without OPENCV_PREFIX, roverslam still builds, without
# the front end: it then only records and checks its inputs, and the replay tool and the OpenCV tests
# are not built. The cross-build passes the cross-built OpenCV; `make roverslam` passes this machine's.
set(OPENCV_PREFIX "" CACHE PATH "where pi/build-opencv.sh installed OpenCV 5.1.0 (empty: build without the front end)")
if(OPENCV_PREFIX)
  add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../vision" rover_vision)
  set(_have_cv ON)
  message(STATUS "roverslam: front end with OpenCV 5.1.0 at ${OPENCV_PREFIX}")
else()
  set(_have_cv OFF)
  message(STATUS "roverslam: no OPENCV_PREFIX; built without the front end")
endif()

set(_warn -Wall -Wextra -Wshadow -Wconversion -Wno-sign-conversion)
if(ROBO_WERROR)
  list(APPEND _warn -Werror)
endif()

# The Pi's flags: -O3 and link-time optimisation on top of the cross-build's -march/-mtune
# (docs/slam.md, "Using the whole Pi"). Targets that link rover_cv get -O3 -mcpu=cortex-a72 -flto from it.
set(_fast "")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm64" AND CMAKE_BUILD_TYPE STREQUAL "Release" AND NOT _have_cv)
  set(_fast -O3 -flto)
endif()

add_executable(roverslam main.cpp)
target_compile_definitions(roverslam PRIVATE ROVERSLAM_VERSION="${PROJECT_VERSION}" ROVERSLAM_HAVE_ZENOH=1)
target_compile_options(roverslam PRIVATE ${_warn} ${_fast})
target_link_options(roverslam PRIVATE ${_fast})
target_link_libraries(roverslam PRIVATE robo_bus Threads::Threads)
# The time-of-flight sensor's reader (slam_tof_read; pi/slam/tof_read_loop.hpp, pi/tof/tof_source.hpp; rover-bot#228). ST's driver is
# compiled as C the way the Makefile and the cross build compile it for tof_dump: -x c with the C++ compiler (the cross image has no C
# compiler), -fno-strict-aliasing and no warnings from ST's code (the review's conditions, pi/tof/vendor/README.md). The platform layer
# is ours and gets roverslam's warnings.
set(_tof_dir "${CMAKE_CURRENT_SOURCE_DIR}/../tof")
file(GLOB _tof_vendor "${_tof_dir}/vendor/*.c" "${_tof_dir}/vendor/*.h")
separate_arguments(_uld_flags UNIX_COMMAND "${CMAKE_CXX_FLAGS}")
add_custom_command(OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/uld.o"
  COMMAND "${CMAKE_CXX_COMPILER}" -x c -std=gnu11 -O2 -w -fno-strict-aliasing ${_uld_flags} -c -o "${CMAKE_CURRENT_BINARY_DIR}/uld.o" "${_tof_dir}/uld.c"
  DEPENDS "${_tof_dir}/uld.c" "${_tof_dir}/uld_config.h" ${_tof_vendor}
  COMMENT "ST's VL53L8CX driver (C)"
  VERBATIM)
set_source_files_properties("${CMAKE_CURRENT_BINARY_DIR}/uld.o" PROPERTIES EXTERNAL_OBJECT TRUE GENERATED TRUE)
target_sources(roverslam PRIVATE "${_tof_dir}/vl53l8cx_port.cpp" "${CMAKE_CURRENT_BINARY_DIR}/uld.o")
target_include_directories(roverslam SYSTEM PRIVATE "${_tof_dir}/vendor")
if(_have_cv)
  target_sources(roverslam PRIVATE tracker_factory.cpp orb_describer.cpp)
  target_compile_definitions(roverslam PRIVATE ROVERSLAM_HAVE_OPENCV=1)
  target_link_libraries(roverslam PRIVATE rover_cv)
endif()
if(_have_tj)
  target_sources(roverslam PRIVATE tj_decoder.cpp)
  target_compile_definitions(roverslam PRIVATE ROVERSLAM_HAVE_TURBOJPEG=1)
  target_include_directories(roverslam SYSTEM PRIVATE "${TURBOJPEG_INCLUDE_DIR}")
  target_link_libraries(roverslam PRIVATE "${TURBOJPEG_LIBRARY}")
endif()
if(_have_lj)
  target_compile_definitions(roverslam PRIVATE ROVERSLAM_HAVE_LIBJPEG=1)
  target_include_directories(roverslam SYSTEM PRIVATE "${LIBJPEG_INCLUDE_DIR}")
  target_link_libraries(roverslam PRIVATE "${LIBJPEG_LIBRARY}")
endif()
if(_have_tj)
  # The decode's own test: it needs the real library, so it is built where there is one and run on the
  # Pi (the cross-build puts it beside roverslam).
  add_executable(test_tj_decoder test_tj_decoder.cpp tj_decoder.cpp)
  target_compile_options(test_tj_decoder PRIVATE ${_warn})
  target_include_directories(test_tj_decoder SYSTEM PRIVATE "${TURBOJPEG_INCLUDE_DIR}")
  target_link_libraries(test_tj_decoder PRIVATE "${TURBOJPEG_LIBRARY}")
endif()

# slam-cut: a part of a recording into a new one (test data). Plain C++.
add_executable(slam-cut slam_cut.cpp)
target_compile_options(slam-cut PRIVATE ${_warn})

# slam-tilt: the tilt watch over recordings (docs/2026-12-11-tilt-stop.md). Plain C++.
add_executable(slam-tilt slam_tilt.cpp)
target_compile_options(slam-tilt PRIVATE ${_warn})
target_include_directories(slam-tilt PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")

if(_have_cv)
  # A JPEG decoder for the replay: libturbojpeg's where there is one (the Pi's cross-build), else
  # libjpeg's own API (libjpeg-turbo's jpeglib.h, which the lab server has). Never both: their symbols clash.
  set(_replay_dec_defs "")
  set(_replay_dec_src "")
  set(_replay_dec_libs "")
  if(_have_tj)
    set(_replay_dec_defs ROVERSLAM_HAVE_TURBOJPEG=1)
    set(_replay_dec_src tj_decoder.cpp)
    set(_replay_dec_libs "${TURBOJPEG_LIBRARY}")
    set(_replay_dec_inc "${TURBOJPEG_INCLUDE_DIR}")
  else()
    find_path(LIBJPEG_INCLUDE_DIR jpeglib.h)
    find_library(LIBJPEG_LIBRARY jpeg)
    if(LIBJPEG_INCLUDE_DIR AND LIBJPEG_LIBRARY)
      set(_replay_dec_defs ROVERSLAM_HAVE_LIBJPEG=1)
      set(_replay_dec_libs "${LIBJPEG_LIBRARY}")
      set(_replay_dec_inc "${LIBJPEG_INCLUDE_DIR}")
    else()
      message(STATUS "roverslam: no JPEG decoder for the replay (no turbojpeg.h, no jpeglib.h)")
    endif()
  endif()

  if(_replay_dec_defs)
    # slam-replay: the library over a recording (pi/slam/replay.hpp).
    add_executable(slam-replay slam_replay.cpp orb_describer.cpp ${_replay_dec_src})
    target_compile_definitions(slam-replay PRIVATE ${_replay_dec_defs})
    target_compile_options(slam-replay PRIVATE ${_warn})
    target_include_directories(slam-replay SYSTEM PRIVATE "${_replay_dec_inc}")
    target_link_libraries(slam-replay PRIVATE rover_cv ${_replay_dec_libs} Threads::Threads)

    # slam-floor-diag: per-frame blur, brightness, band shifts and the gyro's three axes (rover-bot#42).
    add_executable(slam-floor-diag slam_floor_diag.cpp ${_replay_dec_src})
    target_compile_definitions(slam-floor-diag PRIVATE ${_replay_dec_defs})
    target_compile_options(slam-floor-diag PRIVATE ${_warn})
    target_include_directories(slam-floor-diag SYSTEM PRIVATE "${_replay_dec_inc}")
    target_link_libraries(slam-floor-diag PRIVATE rover_cv ${_replay_dec_libs} Threads::Threads)

    # slam-home-marker: the home marker detector over a recording, with its table and overlays (pi/slam/slam_home_marker.cpp).
    add_executable(slam-home-marker slam_home_marker.cpp ${_replay_dec_src})
    target_compile_definitions(slam-home-marker PRIVATE ${_replay_dec_defs})
    target_compile_options(slam-home-marker PRIVATE ${_warn})
    target_include_directories(slam-home-marker SYSTEM PRIVATE "${_replay_dec_inc}")
    target_link_libraries(slam-home-marker PRIVATE rover_cv ${_replay_dec_libs} Threads::Threads)

    # slam-home-fix: the home fix over one map's recordings in order, fix off and on (pi/slam/slam_home_fix.cpp).
    add_executable(slam-home-fix slam_home_fix.cpp ${_replay_dec_src})
    target_compile_definitions(slam-home-fix PRIVATE ${_replay_dec_defs})
    target_compile_options(slam-home-fix PRIVATE ${_warn})
    target_include_directories(slam-home-fix SYSTEM PRIVATE "${_replay_dec_inc}")
    target_link_libraries(slam-home-fix PRIVATE rover_cv ${_replay_dec_libs} Threads::Threads)

    # slam-landmarks: the station matcher and the corrector judged by the home marker's sightings (pi/slam/slam_landmarks.cpp).
    add_executable(slam-landmarks slam_landmarks.cpp orb_describer.cpp ${_replay_dec_src})
    target_compile_definitions(slam-landmarks PRIVATE ${_replay_dec_defs})
    target_compile_options(slam-landmarks PRIVATE ${_warn})
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
      target_compile_options(slam-landmarks PRIVATE -mpopcnt)
    endif()
    target_include_directories(slam-landmarks SYSTEM PRIVATE "${_replay_dec_inc}")
    target_link_libraries(slam-landmarks PRIVATE rover_cv ${_replay_dec_libs} Threads::Threads)

    # slam-live: the service's rs-map side (MapWorker, Keeper, LiveCorrector, HomeService) over recordings (pi/slam/slam_live.cpp).
    add_executable(slam-live slam_live.cpp orb_describer.cpp ${_replay_dec_src})
    target_compile_definitions(slam-live PRIVATE ${_replay_dec_defs})
    target_compile_options(slam-live PRIVATE ${_warn})
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
      target_compile_options(slam-live PRIVATE -mpopcnt)
    endif()
    target_include_directories(slam-live SYSTEM PRIVATE "${_replay_dec_inc}")
    target_link_libraries(slam-live PRIVATE rover_cv ${_replay_dec_libs} Threads::Threads)

    # slam-match: the station matcher over recordings, across recordings too (pi/slam/slam_match.cpp).
    add_executable(slam-match slam_match.cpp orb_describer.cpp ${_replay_dec_src})
    target_compile_definitions(slam-match PRIVATE ${_replay_dec_defs})
    target_compile_options(slam-match PRIVATE ${_warn})
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
      target_compile_options(slam-match PRIVATE -mpopcnt)  # this machine's Hamming distance: POPCNT, not libgcc's table (the Pi has NEON's CNT)
    endif()
    target_include_directories(slam-match SYSTEM PRIVATE "${_replay_dec_inc}")
    target_link_libraries(slam-match PRIVATE rover_cv ${_replay_dec_libs} Threads::Threads)

    # slam-match-real: the station matcher against the printed board's truth on the real recordings (pi/slam/slam_match_real.cpp).
    add_executable(slam-match-real slam_match_real.cpp orb_describer.cpp ${_replay_dec_src})
    target_compile_definitions(slam-match-real PRIVATE ${_replay_dec_defs})
    target_compile_options(slam-match-real PRIVATE ${_warn})
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
      target_compile_options(slam-match-real PRIVATE -mpopcnt)
    endif()
    target_include_directories(slam-match-real SYSTEM PRIVATE "${_replay_dec_inc}")
    target_link_libraries(slam-match-real PRIVATE rover_cv ${_replay_dec_libs} Threads::Threads)

    # slam-rest-check: the rest check (rest_check.hpp) over recordings and JPEG files (pi/slam/slam_rest_check.cpp, docs/2026-12-10-continue-map.md).
    add_executable(slam-rest-check slam_rest_check.cpp orb_describer.cpp ${_replay_dec_src})
    target_compile_definitions(slam-rest-check PRIVATE ${_replay_dec_defs})
    target_compile_options(slam-rest-check PRIVATE ${_warn})
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
      target_compile_options(slam-rest-check PRIVATE -mpopcnt)
    endif()
    target_include_directories(slam-rest-check SYSTEM PRIVATE "${_replay_dec_inc}")
    target_link_libraries(slam-rest-check PRIVATE rover_cv ${_replay_dec_libs} Threads::Threads)

    # test_rest_check: the rest check on real frames, a gain and a box over the view (pi/slam/test_rest_check.cpp, pi/slam/testdata/rest-check).
    add_executable(test_rest_check test_rest_check.cpp orb_describer.cpp ${_replay_dec_src})
    target_compile_definitions(test_rest_check PRIVATE ${_replay_dec_defs} ROVERSLAM_TESTDATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/testdata")
    target_compile_options(test_rest_check PRIVATE ${_warn})
    if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64|AMD64")
      target_compile_options(test_rest_check PRIVATE -mpopcnt)
    endif()
    target_include_directories(test_rest_check SYSTEM PRIVATE "${_replay_dec_inc}")
    target_link_libraries(test_rest_check PRIVATE rover_cv ${_replay_dec_libs} Threads::Threads)

    # The front end's tests and the replay's: synthetic image pairs, a real recording cut to a few
    # seconds (pi/slam/testdata), and the allocation count. Run by `make slam-cv-test`.
    foreach(_t test_front_end test_front_end_alloc test_replay test_odometry_twin test_odometry_real test_moving_rule test_mapper_twin test_map_live test_floor_follower test_floor_set test_camera_range test_floor_seam test_home_marker test_home_fix)
      add_executable(${_t} ${_t}.cpp ${_replay_dec_src})
      target_compile_definitions(${_t} PRIVATE ${_replay_dec_defs} ROVERSLAM_TESTDATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/testdata")
      target_compile_options(${_t} PRIVATE ${_warn})
      target_include_directories(${_t} SYSTEM PRIVATE "${_replay_dec_inc}")
      target_link_libraries(${_t} PRIVATE rover_cv ${_replay_dec_libs} Threads::Threads ${CMAKE_DL_LIBS})
    endforeach()
  endif()
endif()
