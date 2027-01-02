##@ roverslam (docs/slam.md): the recorder runs on the Pi, slam-info on recordings here; slam-record, slam-fetch and slam-list act on PI_HOST over ssh
.PHONY: roverslam roverslam-test slam-cv-test slam-twin-data slam-rehearse map-accuracy slam-match map-accuracy-test slam-replay slam-home-marker slam-home-fix slam-landmarks-truth slam-landmarks-triangle slam-live range-study head-calibration slam-info slam-record slam-fetch slam-run slam-runs-lab slam-list _roverslam_force

# roverslam is built like roverd: CMake, against robo-control's core/ (the bus session) and zenoh-cpp.
# Here, where there is no turbojpeg.h, it builds without the JPEG decode; the cross-build (make
# cross-build, make deploy) builds the one for the Pi, with it. Its host tests are plain g++ (below).
ROVERSLAM_BUILD := $(ROBO_CONTROL_BUILD)/roverslam
ROVERSLAM_BIN   := $(ROVERSLAM_BUILD)/roverslam
_slam_src       := $(CURDIR)/pi/slam
# With this machine's OpenCV 5.1.0 (make opencv) roverslam has its camera front end and the replay tool
# is built; without it roverslam builds as the recorder it was and slam-cv-test says it was skipped.
# (Recursive on purpose: mk/opencv.mk, which defines OPENCV_PREFIX, is included after this file.)
_slam_cv        = $(wildcard $(OPENCV_PREFIX)/lib/cmake/opencv5/OpenCVConfig.cmake)
_slam_flags     = -DROBO_CONTROL_DIR=$(_roverd_rc) -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
                   $(if $(_slam_cv),-DOPENCV_PREFIX=$(OPENCV_PREFIX))
SLAM_HEADERS    := $(wildcard pi/slam/*.hpp) pi/vision/mjpeg_reader.hpp pi/vision/recording.hpp pi/imu/bno08x.hpp pi/imu/sim_hub.hpp pi/rover_conf.hpp
_slam_deps      := $(SLAM_HEADERS) $(wildcard pi/slam/*.cpp) pi/slam/CMakeLists.txt $(wildcard pi/tof/*.hpp pi/tof/*.h pi/tof/*.c pi/tof/*.cpp pi/tof/vendor/*) \
                   $(_roverd_rc)/core/CMakeLists.txt $(wildcard $(_roverd_rc)/core/src/*.cpp $(_roverd_rc)/core/include/robo/*.hpp)

$(ROVERSLAM_BUILD)/.vars: _roverslam_force
	@mkdir -p $(@D)
	@echo '$(_slam_src) $(_slam_flags)' | cmp -s - $@ || echo '$(_slam_src) $(_slam_flags)' > $@

$(ROVERSLAM_BIN): $(_slam_deps) $(ROVERSLAM_BUILD)/.vars
	@grep -qsxF 'CMAKE_HOME_DIRECTORY:INTERNAL=$(_slam_src)' $(ROVERSLAM_BUILD)/CMakeCache.txt || \
	  rm -rf $(ROVERSLAM_BUILD)/CMakeCache.txt $(ROVERSLAM_BUILD)/CMakeFiles
	cmake -S pi/slam -B $(ROVERSLAM_BUILD) $(_slam_flags) >/dev/null
	cmake --build $(ROVERSLAM_BUILD) --parallel --target roverslam
	@touch $@

# The replay tool beside roverslam, for sim/tests/test_map_bus.py (it replays the run's recording); nothing without OpenCV.
$(ROVERSLAM_BUILD)/.replay.stamp: $(ROVERSLAM_BIN)
	@if [ -n "$(_slam_cv)" ]; then cmake --build $(ROVERSLAM_BUILD) --parallel --target slam-replay && touch $@; fi

# Built with the rest of what the tests build from (`generated`, a step of its own before the gates), not by each gate that
# needs it: sim-test, roverslam-test, tidy and slam-cv-test run side by side in the pre-push hook, and each used to
# find the binary out of date and link it, in one build directory, at the same time, while another gate ran it:
# "Text file busy" from `roverslam --version` (rover-bot#77).
generated: $(if $(ON_LINUX),$(ROVERSLAM_BIN) $(ROVERSLAM_BUILD)/.replay.stamp)

roverslam: $(ROVERSLAM_BIN) ## build roverslam here (no JPEG decode without turbojpeg.h) into build/roverslam (ROBO_CONTROL_BUILD=dir: dir/roverslam)

# What the host tests of the slam pieces are built with: the repo's flags, ASan and UBSan, threads.
SLAM_TEST_FLAGS = $(CXXFLAGS) $(PI_WARN) -g -pthread -fsanitize=address,undefined -fno-sanitize-recover=all

build/test/test_spsc_ring: pi/slam/test_spsc_ring.cpp pi/slam/spsc_ring.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The rover's driven path, thinned and bounded (pi/slam/trail.hpp): which poses are kept, the flags, the
# spacings as they grow, the revision, and a long random walk's invariants. Header only, no OpenCV.
# What the planner makes of a saved map from a pose (numbers and a character picture of its classes; an opt-in reading tool, not a test, not in SLAM_TESTS):
# `make run-test T=map_plan_probe` builds it; run build/test/map_plan_probe TILES.rvmap X Y [R_M] by hand (rover-bot#149).
build/test/map_plan_probe: pi/slam/map_plan_probe.cpp pi/slam/explorer.hpp pi/slam/grid_planner.hpp pi/slam/map_store.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

build/test/test_trail: pi/slam/test_trail.cpp pi/slam/trail.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The way home as the driven path backwards (pi/slam/retrace.hpp, rover-bot#149): the graph over a trail with a loop and a jump, the staging point, the legs.
build/test/test_retrace: pi/slam/test_retrace.cpp pi/slam/retrace.hpp pi/slam/trail.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# Offline, by hand: the way the retrace would take over a trail read from a text file (pose numbers only), `make retrace-run RETRACE_ARGS="trail.txt --pose 3.25 -1.62"`.
build/retrace_tool: pi/slam/retrace_tool.cpp pi/slam/retrace.hpp pi/slam/trail.hpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(PI_WARN) -O2 -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@
.PHONY: retrace-run
retrace-run: build/retrace_tool ## the retrace's plan over a trail file, as numbers (RETRACE_ARGS="trail.txt --pose X Y [--marker X Y]")
	@build/retrace_tool $(RETRACE_ARGS)

# The driven path on its way to the bus (pi/slam/trail_feed.hpp, trail_wire.hpp): the snapshot, the publisher, the bytes. `--emit` is what
# sim/tests/test_map_command_wire.py checks against robo-control's MapTrail. Needs a thread library (the snapshot is shared between two).
build/test/test_trail_wire: pi/slam/test_trail_wire.cpp pi/slam/trail_feed.hpp pi/slam/trail_wire.hpp pi/slam/trail.hpp pi/slam/pb_encode.hpp pi/slam/explore_wire.hpp pi/slam/map_command_wire.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -pthread -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

build/test/test_frame_source: pi/slam/test_frame_source.cpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

build/test/test_recorder: pi/slam/test_recorder.cpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The run's record on the bus (pi/slam/rec_publish.hpp, rover-bot#163): a synthetic run recorded and published, the files rebuilt from what was
# published. `--emit DIR` is what sim/tests/test_rec_wire.py reads with robo-control's generated classes.
build/test/test_rec_publish: pi/slam/test_rec_publish.cpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -pthread -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# roverslam's ring (pi/slam/rec_ring.hpp, rover-bot#163): numbering, wrap and caps, rec/replay's ranges and reply limits, the pacer,
# rec/status and a run's pre-roll, against robo-control's robo/record.py and robo/testing/record_fake.py.
build/test/test_rec_ring: pi/slam/test_rec_ring.cpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -pthread -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# One recording for each exploring run (pi/slam/run_recording.hpp, rover-bot#46): the pre-roll, the writer between runs, the budget, the
# observer. `build/test/test_run_recording --bench` prints what the recording costs here.
build/test/test_run_recording: pi/slam/test_run_recording.cpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

build/test/test_geometry: pi/slam/test_geometry.cpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# What follows from the mount (the strip's edge, the stops, the detector's range, the sensor's floor row) with the old mast and the new head, and a
# recording's own mount in meta.txt (rover-bot#226, docs/2026-12-14-new-head-geometry.md). It reads pi/mounts/mast-2026-12-06.conf.
build/test/test_mount_geometry: pi/slam/test_mount_geometry.cpp pi/mounts/mast-2026-12-06.conf $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

build/test/test_inputs: pi/slam/test_inputs.cpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

build/test/test_odometry: pi/slam/test_odometry.cpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The IMU rest witness's feature (the gyro's 1.5 to 6 Hz band): synthetic signals, no OpenCV.
build/test/test_imu_witness: pi/slam/test_imu_witness.cpp pi/slam/imu_witness.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The pose message's encoder and publisher (no protobuf, zenoh or OpenCV). `--emit` is what sim/tests/test_pose_wire.py
# decodes with robo-control's Python classes; sim-test builds it first.
build/test/test_pose_encode: pi/slam/test_pose_encode.cpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The camera view (what the rover believes it sees, for the console's overlay): the per-frame fill, the message's build, its encoder and the feed and
# publisher around it (no protobuf, zenoh or OpenCV). `--emit` is what sim/tests/test_camera_view_wire.py decodes with robo-control's Python classes;
# `--bench` prints what it costs here.
build/test/test_camera_view: pi/slam/test_camera_view.cpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

build/test/test_single_owner: pi/slam/test_single_owner.cpp pi/slam/single_owner.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

build/test/test_mapper: pi/slam/test_mapper.cpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The frontier finder: its own test, and an acceptance test written from the definitions alone (a brute-force
# reference on random maps and edge cases).
build/test/test_frontier: pi/slam/test_frontier.cpp $(SLAM_HEADERS) pi/vision/grid.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

build/test/test_frontier_accept: pi/slam/test_frontier_accept.cpp $(SLAM_HEADERS) pi/vision/grid.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The view-gain estimator (pi/slam/view_gain.hpp): how much unknown floor a look from a place would show,
# against a reference written from the definitions alone (a std::set of the counted cells). No OpenCV.
build/test/test_view_gain: pi/slam/test_view_gain.cpp pi/slam/view_gain.hpp pi/vision/grid.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The surface layer (pi/slam/surface_layer.hpp, rover-bot#44): its own test, and an acceptance test written from
# the brief alone (a brute-force reference of the body and the front strip, the blend rule for every value).
# The acceptance test also runs under -fsanitize=float-cast-overflow: a pose at 1e12 m must not overflow an int.
build/test/test_surface_layer: pi/slam/test_surface_layer.cpp pi/slam/surface_layer.hpp pi/vision/grid.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

build/test/test_surface_layer_accept: pi/slam/test_surface_layer_accept.cpp pi/slam/surface_layer.hpp pi/vision/grid.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -fsanitize=float-cast-overflow -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The pan mount (pi/slam/pan_mount.hpp, rover-bot#39): where the camera points when the head pans, and its fit from
# measured attitudes (pan_mount_fit.hpp). Written by the local model qwen4, reviewed and corrected; the acceptance
# tests are written from the brief alone (an independent reference of the rotations, thousands of random cases,
# extreme and non-finite input, a stationary-point check and the sigmas against the scatter of the estimates).
build/test/test_pan_mount_accept: pi/slam/test_pan_mount_accept.cpp pi/slam/pan_mount.hpp pi/slam/camera_model.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

build/test/test_pan_mount_fit_accept: pi/slam/test_pan_mount_fit_accept.cpp pi/slam/pan_mount_fit.hpp pi/slam/pan_mount.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The named places on the map (pi/slam/places.hpp, rover-bot#46): an acceptance test written from the brief alone
# (its own name rules and text parser, a vector model under random operations and mutated texts, the text's every
# fault, extreme input, allocation count, a comma locale). Header only, no OpenCV.
build/test/test_places_accept: pi/slam/test_places_accept.cpp pi/slam/places.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The breakaway controller (enough drive level to start moving): its own test, and an acceptance test written from the
# brief alone (a reference transcription of the rules against the header on random scenarios, the hand-worked
# examples, the invariants and the float edge cases). Header only, no OpenCV.
build/test/test_breakaway: pi/slam/test_breakaway.cpp pi/slam/breakaway.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

build/test/test_breakaway_accept: pi/slam/test_breakaway_accept.cpp pi/slam/breakaway.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The off-limits rectangles (pi/slam/off_limits.hpp, rover-bot#46): the list, the point and segment distances,
# the map cells a rectangle covers and the text form. Written by the local model qwen4, reviewed and corrected;
# the acceptance test is written from the brief alone (its own distances in long double, an exact integer touch
# test, its own text parser and cell scan, every text fault, extreme and non-finite input). Header only, no
# OpenCV; float-cast-overflow is on because for_each_cell turns doubles into cell indices.
build/test/test_off_limits_accept: pi/slam/test_off_limits_accept.cpp pi/slam/off_limits.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -fsanitize=float-cast-overflow -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

build/test/test_map_store: pi/slam/test_map_store.cpp pi/slam/map_store.hpp pi/slam/map_files.hpp pi/slam/crc32.hpp pi/vision/grid.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The acceptance check of the store (crashes, bit flips, fuzz, fsync order); it replaces fsync, rename, link and
# unlink in its own executable to log their order, and needs dlsym (-ldl on a glibc before 2.34).
build/test/test_map_store_accept: pi/slam/test_map_store_accept.cpp pi/slam/map_store.hpp pi/vision/grid.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< -ldl && mv -f $@.tmp$$$$ $@

# The explorer's control messages (no protobuf, zenoh or OpenCV). `--emit` and `--decode` are what
# sim/tests/test_explore_wire.py checks against robo-control's Python classes; sim-test builds it first.
build/test/test_explore_wire: pi/slam/test_explore_wire.cpp pi/slam/explore_wire.hpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The explorer's planner against a brute-force reference on random grids (no protobuf, zenoh or OpenCV).
build/test/test_planner_accept: pi/slam/test_planner_accept.cpp pi/slam/grid_planner.hpp pi/slam/frontier.hpp pi/vision/grid.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The explorer on scripted control messages and a kinematic stand-in for the rover in a room (simulated time only).
build/test/test_explorer: pi/slam/test_explorer.cpp pi/slam/explorer.hpp pi/slam/gyro_watch.hpp pi/slam/explore_wire.hpp pi/slam/grid_planner.hpp pi/slam/frontier.hpp pi/vision/grid.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The explorer on a rover whose wheels are as unequal as the real one's on carpet (a C++ copy of sim/wheel_model.py, fitted to the
# 2026-12-07 recordings): straight legs, starts from rest and pivots held to stated bands; simulated time only (docs/2026-12-07-unequal-wheels.md).
build/test/test_explorer_lopsided: pi/slam/test_explorer_lopsided.cpp pi/slam/test_wheels.hpp pi/slam/explorer.hpp pi/slam/gyro_watch.hpp pi/slam/explore_wire.hpp pi/slam/grid_planner.hpp pi/slam/frontier.hpp pi/vision/grid.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The explorer on the REAL profile's odometry filter (core_config_from(rover_conf::defaults())) fed by a plant that gives it a poor floor fit
# (plain carpet), and a push at a soft panel the sonar cannot hear; simulated time only (docs/2026-12-07-lab-rehearsal.md).
build/test/test_rehearsal_real: pi/slam/test_rehearsal_real.cpp pi/slam/test_wheels.hpp pi/slam/explorer.hpp pi/slam/odometry.hpp pi/slam/gyro_watch.hpp pi/slam/explore_wire.hpp pi/slam/grid_planner.hpp pi/slam/frontier.hpp pi/vision/grid.hpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# Station matching: the two-view geometry (synthetic planar rooms, noise, wrong matches), the descriptor matcher and the sonar
# sweep check, and the station graph's robust solver. -mpopcnt on x86-64 (the Pi's NEON path is compiled there only).
MATCH_TEST_FLAGS = $(SLAM_TEST_FLAGS) $(if $(filter x86_64,$(shell uname -m)),-mpopcnt)
build/test/test_match_geometry build/test/test_station_match build/test/test_match_real build/test/test_pose_graph build/test/test_mount_calibration build/test/test_attitude build/test/test_corrector build/test/test_corrector_anchor build/test/test_landmark_eval build/test/test_map_join build/test/test_map_find: build/test/%: pi/slam/%.cpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(MATCH_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The explorer with the mapper in the loop on a sonar that fails as the real one did on 2026-12-07 (a wall that gives no echo, grazing
# misses, jumps to the next object): a C++ copy of sim/sonar_faults.py in test_sonar_faults.hpp, a room with a soft panel, run with the
# new rules and without them; simulated time only (docs/2026-12-07-sonar-no-echo.md).
build/test/test_explorer_sonar: pi/slam/test_explorer_sonar.cpp pi/slam/test_sonar_faults.hpp pi/slam/explorer.hpp pi/slam/mapper.hpp pi/slam/gyro_watch.hpp pi/slam/explore_wire.hpp pi/slam/grid_planner.hpp pi/slam/frontier.hpp pi/vision/grid.hpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

SLAM_TESTS := build/test/test_floor_start build/test/test_start_strip build/test/test_start_creep build/test/test_map_join build/test/test_map_find build/test/test_rec_publish build/test/test_keeper_anchor build/test/test_station_mounts build/test/test_rec_ring build/test/test_power_cut build/test/test_floor_model_store build/test/test_retrace build/test/test_map_anchor build/test/test_map_trail build/test/test_landmark_eval build/test/test_corrector_anchor build/test/test_live_shadow build/test/test_map_ledger build/test/test_camera_view build/test/test_explorer_home build/test/test_tof build/test/test_explorer_tof build/test/test_range_sensor build/test/test_explorer_camera build/test/test_map_command_wire build/test/test_explore_service build/test/test_attitude build/test/test_corrector build/test/test_match_geometry build/test/test_station_match build/test/test_match_real build/test/test_pose_graph build/test/test_mount_calibration build/test/test_explorer build/test/test_explorer_lopsided build/test/test_explorer_sonar build/test/test_rehearsal_real build/test/test_planner_accept build/test/test_explore_wire build/test/test_spsc_ring build/test/test_trail build/test/test_trail_wire build/test/test_frame_source build/test/test_recorder build/test/test_run_recording build/test/test_geometry build/test/test_mount_geometry build/test/test_inputs build/test/test_odometry build/test/test_imu_witness build/test/test_pose_encode build/test/test_single_owner build/test/test_mapper build/test/test_frontier build/test/test_frontier_accept build/test/test_view_gain build/test/test_surface_layer build/test/test_surface_layer_accept build/test/test_map_store build/test/test_map_store_accept build/test/test_map_publish build/test/test_station build/test/test_keyframe build/test/test_view_keyframe build/test/test_map_dir build/test/test_station_publish build/test/test_keyframe_http build/test/test_pan_mount_accept build/test/test_pan_mount_fit_accept build/test/test_breakaway build/test/test_breakaway_accept build/test/test_off_limits_accept build/test/test_places_accept build/test/test_tilt_watch build/test/test_sensor_presence build/test/test_frame_cost
# The start's blind strip: what the camera layer calls free floor before the rover has moved, with a post standing in it (pi/slam/floor_layer.hpp, rover-bot#149): host only.
build/test/test_start_strip: pi/slam/test_start_strip.cpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The creeping first leg's settings and its choice of direction (pi/slam/start_creep.hpp, rover-bot#149): host only.
build/test/test_start_creep: pi/slam/test_start_creep.cpp pi/slam/start_creep.hpp pi/vision/grid.hpp pi/rover_conf.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The start's learning patch: a chair leg in it is not learned as floor (pi/slam/floor_start.hpp, rover-bot#149): host only.
build/test/test_floor_start: pi/slam/test_floor_start.cpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# When a sensor counts as there, the words said about it, and a call that may never return (pi/slam/sensor_presence.hpp, rover-bot#240): host only.
build/test/test_sensor_presence: pi/slam/test_sensor_presence.cpp pi/slam/sensor_presence.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# A run's cost per frame and frames dropped, for its meta (pi/slam/frame_cost.hpp, rover-bot#38): host only.
build/test/test_frame_cost: pi/slam/test_frame_cost.cpp pi/slam/frame_cost.hpp pi/slam/run_observer.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The drive's own camera speed (pi/slam/drive_scale.hpp, docs/2026-12-12-drive-scale.md): synthetic speeds, no OpenCV.
SLAM_TESTS += build/test/test_drive_scale
build/test/test_drive_scale: pi/slam/test_drive_scale.cpp pi/slam/drive_scale.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The tilt watch (pi/slam/tilt_watch.hpp, rover-bot#123, docs/2026-12-11-tilt-stop.md): synthetic IMU streams, no OpenCV. `--bench` prints its cost per sample.
build/test/test_tilt_watch: pi/slam/test_tilt_watch.cpp pi/slam/tilt_watch.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# slam-tilt (pi/slam/slam_tilt.cpp): the tilt watch over recordings, or with --pack the State pack voltage of each recording
# (docs/2026-12-11-tilt-stop.md, docs/2026-12-11-contact-backoff.md). No OpenCV. make slam-tilt ARGS="--pack DIR..." (output on stdout).
.PHONY: slam-tilt
build/tools/slam-tilt: pi/slam/slam_tilt.cpp $(wildcard pi/slam/*.hpp) $(wildcard pi/vision/*.hpp)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -mpopcnt -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@
slam-tilt: build/tools/slam-tilt ## the tilt watch over recordings, or the pack voltage with ARGS="--pack DIR...": make slam-tilt ARGS="DIR..."
	@build/tools/slam-tilt $(ARGS)

# slam-join (pi/slam/slam_join.cpp, pi/slam/map_join.hpp): two saved maps joined into a new one (rover-bot#164, docs/2026-12-14-join-maps.md). No OpenCV:
# the matcher reads the keyframes' saved features. make slam-join ARGS="--dry-run ~/rover-data/maps/map-A ~/rover-data/maps/map-B" (output on stdout).
.PHONY: slam-join
build/tools/slam-join: pi/slam/slam_join.cpp $(wildcard pi/slam/*.hpp) $(wildcard pi/vision/*.hpp) pi/rover_conf.hpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(PI_WARN) -g -pthread $(if $(filter x86_64,$(shell uname -m)),-mpopcnt) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@
slam-join: build/tools/slam-join ## two saved maps joined into a new one, or refused with the numbers: make slam-join ARGS="[--dry-run | --out ROOT] MAP_A_DIR MAP_B_DIR"
	@build/tools/slam-join $(ARGS)

# slam-find (pi/slam/slam_find.cpp, pi/slam/map_find.hpp): where on a saved map a station's sweep was taken, or "not found" (rover-bot#45,
# docs/2026-12-18-find-on-map.md). No OpenCV, as slam-join. make slam-find ARGS="--station 12 ~/rover-data/maps/map-A" (output on stdout).
.PHONY: slam-find
build/tools/slam-find: pi/slam/slam_find.cpp $(wildcard pi/slam/*.hpp) $(wildcard pi/vision/*.hpp) pi/rover_conf.hpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(PI_WARN) -g -pthread $(if $(filter x86_64,$(shell uname -m)),-mpopcnt) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@
slam-find: build/tools/slam-find ## where on a saved map a station's sweep was taken, or not found: make slam-find ARGS="(--station ID | --all) MAP_DIR [FROM_MAP_DIR]"
	@build/tools/slam-find $(ARGS)

# slam-pitch (pi/slam/slam_pitch.cpp): the body's pitch from the accelerometer and the game rotation vector over recordings, in bins of time
# (docs/2026-12-12-drive-scale.md). No OpenCV. make slam-pitch ARGS="--bin-ms 100 DIR..." (output on stdout).
.PHONY: slam-pitch
build/tools/slam-pitch: pi/slam/slam_pitch.cpp $(wildcard pi/slam/*.hpp) $(wildcard pi/vision/*.hpp)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -mpopcnt -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@
slam-pitch: build/tools/slam-pitch ## the body's pitch from the IMU in bins of time: make slam-pitch ARGS="--bin-ms 100 DIR..."
	@build/tools/slam-pitch $(ARGS)

# The explorer with the camera as its only range sensor (slam_range_sensor = none, rover-bot#123): the stop rule's numbers and the explorer on
# the kinematic stand-in with a sonar that says nothing and a camera range made from the plant's geometry; simulated time only.
build/test/test_explorer_camera: pi/slam/test_explorer_camera.cpp pi/slam/testdata/real-bins-nofloor/status.inc pi/slam/tof_probe.hpp pi/slam/tof_map.hpp pi/slam/tof_world.hpp pi/slam/tof_stop.hpp pi/slam/start_creep.hpp pi/slam/camera_stop.hpp pi/slam/camera_range.hpp pi/slam/explorer.hpp pi/slam/gyro_watch.hpp pi/slam/explore_wire.hpp pi/slam/grid_planner.hpp pi/slam/frontier.hpp pi/vision/grid.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# Go to a map pose and go home (rover-bot#149): the explorer's go-to mode and the three phases on the kinematic stand-in in a room, with the home
# marker's sightings made by the test; simulated time only (docs/2026-12-10-go-home.md).
build/test/test_explorer_home: pi/slam/test_explorer_home.cpp pi/slam/retrace.hpp pi/slam/trail.hpp pi/slam/trail_feed.hpp pi/slam/home_sighting.hpp pi/slam/start_creep.hpp pi/slam/camera_stop.hpp pi/slam/camera_range.hpp pi/slam/explorer.hpp pi/slam/gyro_watch.hpp pi/slam/explore_wire.hpp pi/slam/grid_planner.hpp pi/slam/frontier.hpp pi/vision/grid.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The time-of-flight sensor (rover-bot#143): its geometry, its model of what a zone returns, the mapper's rays, and the explorer on the kinematic
# stand-in with the sensor's range beside the camera's; simulated time only.
build/test/test_tof: pi/slam/test_tof.cpp pi/slam/tof_frame.hpp pi/slam/tof_geometry.hpp pi/slam/tof_map.hpp pi/slam/mapper.hpp pi/slam/tof_world.hpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

build/test/test_explorer_tof: pi/slam/test_explorer_tof.cpp pi/slam/tof_probe.hpp pi/slam/tof_stop.hpp pi/slam/tof_map.hpp pi/slam/camera_stop.hpp pi/slam/camera_range.hpp pi/slam/explorer.hpp pi/slam/gyro_watch.hpp pi/slam/explore_wire.hpp pi/slam/grid_planner.hpp pi/slam/frontier.hpp pi/vision/grid.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# Which range sensor roverslam runs with: the default follows the profile (the real rover has none), an explicit key or flag wins (rover-bot#123).
build/test/test_range_sensor: pi/slam/test_range_sensor.cpp pi/rover_conf.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The console's map requests and the mapper's status (no protobuf, zenoh or OpenCV): `--emit` and `--decode` are what
# sim/tests/test_map_command_wire.py checks against robo-control's Python classes (the robo-control that has MapCommand and MapStatus).
build/test/test_map_command_wire: pi/slam/test_map_command_wire.cpp pi/slam/map_command_wire.hpp pi/slam/explore_wire.hpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The explore service: idle until asked, what it refuses and why, a run through the control rules, save and new map, --explore at once.
build/test/test_explore_service: pi/slam/test_explore_service.cpp pi/slam/explore_service.hpp pi/slam/join_request.hpp pi/slam/utf8_cut.hpp pi/slam/explore_box.hpp pi/slam/gyro_watch.hpp pi/slam/explorer.hpp pi/slam/map_command_wire.hpp pi/slam/explore_wire.hpp pi/slam/grid_planner.hpp pi/slam/frontier.hpp pi/vision/grid.hpp
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# explorer.hpp's look at what the camera could track from a stand (rover-bot#332): what includes the one is rebuilt for the other.
build/test/test_explorer build/test/test_explorer_lopsided build/test/test_rehearsal_real build/test/test_explorer_sonar build/test/test_explorer_camera \
build/test/test_explorer_home build/test/test_explorer_tof build/test/test_explore_service: pi/slam/still_view.hpp

# Stations (the rule), keyframes (the choice), the saved map's directory (a kill test inside), the station and keyframe
# messages (`--emit` is what sim/tests/test_station_wire.py checks against robo-control's classes: sim-test builds it first)
# and the keyframes' HTTP endpoint over loopback. No protobuf, zenoh or OpenCV.
build/test/test_station build/test/test_keyframe build/test/test_power_cut build/test/test_floor_model_store build/test/test_map_dir build/test/test_station_publish build/test/test_keyframe_http build/test/test_view_keyframe build/test/test_live_shadow build/test/test_map_ledger build/test/test_map_anchor build/test/test_keeper_anchor build/test/test_station_mounts build/test/test_map_trail: build/test/%: pi/slam/%.cpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The map's messages, their publisher and the mapper's stage (no protobuf, zenoh or OpenCV). `--emit` and
# `--decode-requests` are what sim/tests/test_map_wire.py checks against robo-control's Python classes; sim-test builds it first.
build/test/test_map_publish: pi/slam/test_map_publish.cpp pi/slam/test_map_decode.hpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(SLAM_TEST_FLAGS) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The tests and tools that need OpenCV (the front end, the replay tool): CMake, in roverslam's build
# directory, run here. Skipped with a message until `make opencv` has built the prefix.
SLAM_CV_TESTS := test_front_end test_front_end_alloc test_replay test_odometry_twin test_odometry_real test_moving_rule test_mapper_twin test_map_live test_floor_follower test_floor_set test_camera_range test_floor_seam test_home_marker test_home_fix test_rest_check
ifeq ($(ON_LINUX),)
slam-cv-test:
	@echo "slam-cv-test: SKIPPED: the Pi's programs are Linux-only; roverslam and its tests are built and tested on Linux"
else
slam-cv-test: $(ROVERSLAM_BIN) ## the front end on synthetic image pairs, its allocation count, a replay of 3 s of a real recording (twice, byte-identical), and the odometry filter on short twin drives and a real stuck clip against truth; skipped with a message until `make opencv`
	@if [ -z "$(_slam_cv)" ]; then \
	  echo "slam-cv-test: SKIPPED: OpenCV 5.1.0 is not built at $(OPENCV_PREFIX) (make opencv builds it)"; \
	else \
	  cmake --build $(ROVERSLAM_BUILD) --parallel --target slam-replay slam-cut $(SLAM_CV_TESTS) && \
	  for t in $(SLAM_CV_TESTS); do $(ROVERSLAM_BUILD)/$$t || exit 1; done; \
	fi
endif

# The twin recordings the gate replays (pi/slam/testdata/twin): real-time drives on the simulated twin, one
# render at a time (about 10 minutes); the bounds in pi/slam/test_odometry_twin.cpp go with them.
slam-twin-data: $(ROVERSLAM_BIN) $(ROVERD_BIN) rover-core-lib $(_roverd_py)/robo_v1_pb2.py ## regenerate pi/slam/testdata/twin from the simulated twin (slow: renders in real time; check with make slam-cv-test)
	@test -n "$(_slam_cv)" || { echo "slam-twin-data: needs OpenCV 5.1.0 for slam-cut (make opencv)"; exit 1; }
	cmake --build $(ROVERSLAM_BUILD) --parallel --target slam-cut >/dev/null
	MUJOCO_GL=egl PYOPENGL_PLATFORM=egl PYTHONPATH=$(abspath $(_roverd_py)) PYTHONDONTWRITEBYTECODE=1 \
	  $(PY) sim/slam_twin_data.py pi/slam/testdata/twin --slam-cut $(ROVERSLAM_BUILD)/slam-cut

# slam-rehearse: the REAL odometry profile in closed loop on the simulated twin in a room like the lab (docs/2026-12-07-lab-rehearsal.md):
# make slam-rehearse [REHEARSE_SEED=1] [REHEARSE_SECONDS=420] [REHEARSE_RUN=lab_rehearsal] [REHEARSE_OUT=build/rehearse-out]. Real time (MuJoCo),
# 5 to 8 minutes a run, one at a time.
REHEARSE_SEED ?= 1
REHEARSE_SECONDS ?= 420
REHEARSE_RUN ?= lab_rehearsal
REHEARSE_OUT ?= build/rehearse-out
# REHEARSE_ARGS: more arguments for roverslam, e.g. "--range-sensor none" (the camera as the only range sensor, rover-bot#123)
REHEARSE_ARGS ?=
# REHEARSE_SHAKE: 1 shakes the camera with its gyro, 0 keeps it still, empty is explore_run.py's default (--camera-shake; rover-bot#226)
REHEARSE_SHAKE ?=
# map-accuracy: the map-accuracy benchmark (sim/map_accuracy.py, docs/2026-12-12-map-accuracy.md): exploring runs of roverslam in the twin scored
# against the twin's truth. make map-accuracy MA_WORLD=lab_home|lab_home_mid|doorway_home MA_SEEDS="1 2 3 4 5" MA_OUT=build/map-accuracy/baseline
# [MA_SECONDS=420] [MA_ARGS="--set slam_corrections=on --twin-arg ..."]. Real time, 7 to 12 minutes a run, one run at a time: count the twins first.
MA_WORLD ?= lab_home
MA_SEEDS ?= 1 2 3 4 5
MA_OUT ?= build/map-accuracy/run
MA_SECONDS ?=
MA_ARGS ?=
map-accuracy: $(ROVERSLAM_BIN) $(ROVERD_BIN) rover-core-lib $(_roverd_py)/robo_v1_pb2.py ## map-accuracy benchmark in the twin, scored against truth: MA_WORLD=lab_home|lab_home_mid|doorway_home MA_SEEDS="1 2 3 4 5" MA_OUT=dir MA_SECONDS=n MA_ARGS="--set KEY=VALUE" (docs/2026-12-12-map-accuracy.md)
	@mkdir -p $(MA_OUT)
	MUJOCO_GL=egl PYOPENGL_PLATFORM=egl PYTHONPATH=$(abspath $(_roverd_py)):$(abspath $(ROBO_CONTROL_DIR)) PYTHONDONTWRITEBYTECODE=1 \
	  nice -n 10 $(PY) sim/map_accuracy.py run --world $(MA_WORLD) --seeds $(MA_SEEDS) --out $(MA_OUT) $(if $(MA_SECONDS),--sim-limit $(MA_SECONDS)) $(MA_ARGS)

# twin-floor-tune: one short benchmark run with the resolvable carpet's numbers given, replayed, and the floor fit's own statistics (sim/floor_stats.py):
# make twin-floor-tune TUNE_LABEL=a TUNE_WORLD=lab_home TUNE_SECONDS=100 TUNE_ARGS="--carpet-grain 12 --carpet-blob 1.5". Real time, one twin.
TUNE_LABEL ?= tune
TUNE_WORLD ?= lab_home
TUNE_SECONDS ?= 100
TUNE_ARGS ?=
.PHONY: twin-floor-tune
twin-floor-tune: $(ROVERSLAM_BIN) $(ROVERD_BIN) rover-core-lib $(_roverd_py)/robo_v1_pb2.py ## tune the twin's resolvable carpet: a short run, its floor fit's statistics (TUNE_LABEL, TUNE_WORLD, TUNE_SECONDS, TUNE_ARGS)
	@mkdir -p build/ma-tune
	@sh tools/twin_floor_tune.sh '$(TUNE_LABEL)' '$(TUNE_WORLD)' '$(TUNE_SECONDS)' $(TUNE_ARGS)

# twin-leg: a straight 2 m drive on the twin at the real camera mount, the floor fit's statistics against the taped legs' and the twin's truth
# (tools/twin_leg_stats.sh): make twin-leg LEG_LABEL=a LEG_ARGS="--floor-look blobs --carpet-grain 6 --carpet-blob 1.5". Real time, one twin, a minute.
LEG_LABEL ?= leg
LEG_MOUNT ?= new
LEG_ARGS ?=
LEG_SETS ?=
.PHONY: twin-leg
twin-leg: $(ROVERSLAM_BIN) $(ROVERD_BIN) rover-core-lib $(_roverd_py)/robo_v1_pb2.py $(ROVERSLAM_BUILD)/.replay.stamp ## a straight drive on the twin at the real camera mount: the floor fit against the taped legs and the truth (LEG_LABEL, LEG_ARGS)
	MUJOCO_GL=egl PYOPENGL_PLATFORM=egl PYTHONPATH=$(abspath $(_roverd_py)):$(abspath $(ROBO_CONTROL_DIR)) PYTHONDONTWRITEBYTECODE=1 \
	  PY='$(PY)' REPLAY_SETS='$(LEG_SETS)' LEG_MOUNT='$(LEG_MOUNT)' nice -n 10 sh tools/twin_leg_stats.sh '$(LEG_LABEL)' $(LEG_ARGS)

# rehearsal-scales: the daytime batch that settles the rehearsal's floor scales with the camera shaken (tools/rehearsal_scales.sh; the procedure and its rules:
# docs/2027-01-02-rehearsal-camera-shake.md): make rehearsal-scales SCALES_ARGS="fit OUT", then "check OUT NEW OLD"; "mast OUT" is five more old-mast seeds.
# Two twins at a time, each under sim-slot. One such make at a time: a second one rebuilds under the first one's runs.
SCALES_ARGS ?=
.PHONY: rehearsal-scales
rehearsal-scales: $(ROVERSLAM_BIN) $(ROVERD_BIN) rover-core-lib $(_roverd_py)/robo_v1_pb2.py $(ROVERSLAM_BUILD)/.replay.stamp ## the rehearsal's floor scales with the camera shaken: SCALES_ARGS="fit OUT" | "check OUT NEW OLD" | "mast OUT" (docs/2027-01-02-rehearsal-camera-shake.md)
	@MUJOCO_GL=egl PYOPENGL_PLATFORM=egl PYTHONPATH=$(abspath $(_roverd_py)):$(abspath $(ROBO_CONTROL_DIR)) PYTHONDONTWRITEBYTECODE=1 \
	  PY='$(PY)' bash tools/rehearsal_scales.sh $(SCALES_ARGS)

# drive-scale-sweep: the taped legs of 2026-12-07 replayed with settings changed (tools/drive_scale_sweep.sh): make drive-scale-sweep SWEEP_ARGS="/tmp/out tag slam_mount_pitch_decideg=-17"
SWEEP_ARGS ?=
.PHONY: drive-scale-sweep
drive-scale-sweep: $(ROVERSLAM_BUILD)/.replay.stamp ## the taped legs replayed with settings changed, floor scale 1000: SWEEP_ARGS="OUT_DIR TAG KEY=VALUE ..."
	@sh tools/drive_scale_sweep.sh $(SWEEP_ARGS)

# floor-gate-sweep: the floor fit's gate on the taped legs and on twin benchmark runs, replayed with settings changed and scored (tools/floor_gate_sweep.sh,
# docs/2026-12-14-floor-fit-gate.md): make floor-gate-sweep GATE_ARGS='/tmp/out rms06 "build/ma/lab build/ma/door" odom:fwd_max_rms_px=0.6'
GATE_ARGS ?=
.PHONY: floor-gate-sweep
floor-gate-sweep: $(ROVERSLAM_BUILD)/.replay.stamp ## the floor fit's gate replayed on the taped legs and twin runs: GATE_ARGS='OUT TAG "MA_OUT ..." odom:K=V ...'
	@sh tools/floor_gate_sweep.sh $(GATE_ARGS)

WITNESS_ARGS ?=
.PHONY: home-witness
home-witness: $(ROVERSLAM_BUILD)/.replay.stamp ## the real recordings with home fixes replayed through the filter with settings changed: WITNESS_ARGS="OUT_DIR TAG KEY=VALUE ..."
	@sh tools/home_witness.sh $(WITNESS_ARGS)

.PHONY: twin-geom
twin-geom: ## where the twin's mast camera is once the model has settled (height, optical axis elevation, body pitch, lens and sensor place): make twin-geom GEOM_ARGS="--mount new" (or old, or --cam-height-m 0.165 --cam-tilt-up-deg 4.7)
	MUJOCO_GL=egl PYOPENGL_PLATFORM=egl PYTHONPATH=$(abspath $(_roverd_py)):$(abspath $(ROBO_CONTROL_DIR)) PYTHONDONTWRITEBYTECODE=1 $(PY) sim/twin_geom_probe.py $(GEOM_ARGS)

# slam-match: the station matcher over a recording (pi/slam/slam_match.cpp); with the twin's truth it says which pairs were right (sim/match_truth_summary.py reads
# its --tsv): make slam-match ARGS="--truth RUN/truth.csv --tsv out.tsv RUN/rec". The benchmark's runs have both.
slam-match: $(ROVERSLAM_BIN) ## the station matcher over recordings (ARGS="--truth truth.csv --tsv out.tsv REC_DIR"); needs `make opencv`
	@test -n "$(_slam_cv)" || { echo "slam-match: needs OpenCV 5.1.0 (make opencv)"; exit 1; }
	@cmake --build $(ROVERSLAM_BUILD) --parallel --target slam-match >/dev/null && $(ROVERSLAM_BUILD)/slam-match $(ARGS)

map-accuracy-test: $(_roverd_py)/robo_v1_pb2.py ## the benchmark's scorer on a run made up by hand (no simulator; it is part of sim-test too)
	$(call run_pytest,PYTHONPATH=$(abspath $(_roverd_py)):$(abspath $(ROBO_CONTROL_DIR)) PYTHONDONTWRITEBYTECODE=1,sim/tests/test_map_accuracy.py)

slam-rehearse: $(ROVERSLAM_BIN) $(ROVERD_BIN) rover-core-lib $(_roverd_py)/robo_v1_pb2.py ## the real odometry profile in closed loop on the twin in the lab world: REHEARSE_SEED=1 REHEARSE_SECONDS=420 REHEARSE_RUN=lab_rehearsal|lab_panel REHEARSE_OUT=dir (docs/2026-12-07-lab-rehearsal.md)
	@mkdir -p $(REHEARSE_OUT)/seed$(REHEARSE_SEED)
	MUJOCO_GL=egl PYOPENGL_PLATFORM=egl PYTHONPATH=$(abspath $(_roverd_py)) PYTHONDONTWRITEBYTECODE=1 \
	  nice -n 10 $(PY) sim/explore_run.py $(REHEARSE_RUN) $(REHEARSE_OUT)/seed$(REHEARSE_SEED) --seed $(REHEARSE_SEED) --sim-limit $(REHEARSE_SECONDS) $(if $(filter 1,$(REHEARSE_SHAKE)),--camera-shake) $(if $(filter 0,$(REHEARSE_SHAKE)),--no-camera-shake) $(if $(REHEARSE_ARGS),-- $(REHEARSE_ARGS))

# slam-replay: runs the library over a recording the way roverslam would (docs/slam.md "Building it
# without the rover"): make slam-replay REC=name ARGS="--csv out.csv". A twin's recording is replayed at its own floor scale, a real one at the settings'
# (ROVER_FLOOR_SCALE=recording or =settings forces either: pi/slam/recording_mount.hpp).
slam-replay: $(ROVERSLAM_BIN) ## replay a recording (REC=<id>|last from the lab's sessions, slam-fetch's copy or a hand recording's name only as a fallback that says so; or DIR=path) through the front end: ARGS="--csv out.csv --summary out.txt"; needs `make opencv`
	@test -n "$(_slam_cv)" || { echo "slam-replay: needs OpenCV 5.1.0 (make opencv)"; exit 1; }
	@d='$(DIR)'; \
	  if [ -z "$$d" ]; then \
	    [ -n "$(REC)" ] || { echo "slam-replay: REC=<id>|last|name or DIR=recording-directory"; exit 2; }; \
	    $(call _slam_dirs,"$(REC)"); d=$$dirs; \
	  fi; \
	  cmake --build $(ROVERSLAM_BUILD) --parallel --target slam-replay >/dev/null && $(ROVERSLAM_BUILD)/slam-replay "$$d" $(ARGS)

# slam-home-marker: the home triangle detector (docs/2026-12-09-home-marker.md) over a recording, with a table and overlay JPEGs:
# make slam-home-marker REC=name ARGS="--table out.csv --overlay outdir".
slam-home-marker: $(ROVERSLAM_BIN) ## run the home-triangle detector over a recording (REC=<id>|last|name as slam-replay, or DIR=path): ARGS="--table out.csv --overlay outdir"; needs `make opencv`
	@test -n "$(_slam_cv)" || { echo "slam-home-marker: needs OpenCV 5.1.0 (make opencv)"; exit 1; }
	@d='$(DIR)'; \
	  if [ -z "$$d" ]; then \
	    [ -n "$(REC)" ] || { echo "slam-home-marker: REC=<id>|last|name or DIR=recording-directory"; exit 2; }; \
	    $(call _slam_dirs,"$(REC)"); d=$$dirs; \
	  fi; \
	  cmake --build $(ROVERSLAM_BUILD) --parallel --target slam-home-marker >/dev/null && $(ROVERSLAM_BUILD)/slam-home-marker "$$d" $(ARGS)

# slam-home-fix: the home fix (docs/2026-12-09-home-fix.md) over one map's recordings in order, fix off and on:
# make slam-home-fix RECS="20261210-001129 20261210-001645" ARGS="--finds-on out.csv".
slam-home-fix: $(ROVERSLAM_BIN) ## run the home fix over one map's recordings in order (RECS="id id ..." from the lab's sessions, slam-fetch's copies only as a fallback that says so; or DIRS=paths): ARGS="--finds-on f.csv --fixes x.csv"; needs `make opencv`
	@test -n "$(_slam_cv)" || { echo "slam-home-fix: needs OpenCV 5.1.0 (make opencv)"; exit 1; }
	@[ -n "$(RECS)$(DIRS)" ] || { echo "slam-home-fix: RECS=\"id id ...\" or DIRS=\"path path ...\""; exit 2; }
	@dirs=; $(if $(RECS),$(call _slam_dirs,$(RECS));) \
	  cmake --build $(ROVERSLAM_BUILD) --parallel --target slam-home-fix >/dev/null && $(ROVERSLAM_BUILD)/slam-home-fix $(DIRS) $$dirs $(ARGS)

# slam-landmarks-truth / slam-landmarks-triangle: can landmark matching be trusted to correct the position? (docs/2026-12-10-landmark-matching-real.md)
# Both replay the five runs of the home map in order (override with RECS=/DIRS=; the runs come as _slam_dirs says) and print their table; the pair and station CSVs go to build/landmarks.
LANDMARK_RECS ?= 20261210-001129 20261210-001645 20261210-002726 20261210-003452 20261210-004214
slam-landmarks-truth: $(ROVERSLAM_BIN) ## the real matcher's truth table, by baseline and view angle, judged against the home marker's sightings (RECS="name ..." defaults to the five home-map runs; ARGS="--max-path 0.4")
	@test -n "$(_slam_cv)" || { echo "slam-landmarks-truth: needs OpenCV 5.1.0 (make opencv)"; exit 1; }
	@$(call _slam_dirs,$(or $(RECS),$(LANDMARK_RECS))); cmake --build $(ROVERSLAM_BUILD) --parallel --target slam-landmarks >/dev/null && mkdir -p build/landmarks && $(ROVERSLAM_BUILD)/slam-landmarks $(DIRS) $$dirs --conf pi/rover.conf --what truth --out build/landmarks $(ARGS)
slam-landmarks-triangle: $(ROVERSLAM_BIN) ## the corrector over the runs in order, corrections on and the home fix unseen: the triangle's distance from (0, 0) per run with and without them (RECS defaults to the five home-map runs)
	@test -n "$(_slam_cv)" || { echo "slam-landmarks-triangle: needs OpenCV 5.1.0 (make opencv)"; exit 1; }
	@$(call _slam_dirs,$(or $(RECS),$(LANDMARK_RECS))); cmake --build $(ROVERSLAM_BUILD) --parallel --target slam-landmarks >/dev/null && mkdir -p build/landmarks && $(ROVERSLAM_BUILD)/slam-landmarks $(DIRS) $$dirs --conf pi/rover.conf --what triangle --out build/landmarks $(ARGS)

# slam-live: the service's rs-map side (MapWorker, Keeper, LiveCorrector, HomeService) over the home map's runs with the shipped settings:
# make slam-live MODE=shadow (or off, on) writes build/live/<mode>/runN/{corrections.csv,run.txt} and prints the digest of what the service publishes.
slam-live: $(ROVERSLAM_BIN) ## the service's map side over the five home-map runs: MODE=off|shadow|on (default shadow); same digest for off and shadow means shadow changes nothing
	@test -n "$(_slam_cv)" || { echo "slam-live: needs OpenCV 5.1.0 (make opencv)"; exit 1; }
	@$(call _slam_dirs,$(or $(RECS),$(LANDMARK_RECS))); cmake --build $(ROVERSLAM_BUILD) --parallel --target slam-live >/dev/null && mkdir -p build/live && $(ROVERSLAM_BUILD)/slam-live $(DIRS) $$dirs --conf pi/rover.conf --corrections $(or $(MODE),shadow) --out build/live/$(or $(MODE),shadow) $(ARGS) 2>/dev/null

# slam-info, the tool that says what a recording holds (it only reads).
build/slam-info: pi/slam/slam_info.cpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(PI_WARN) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# slam-score-map, the twin's evidence tool: a saved map's tiles against the twin's world and truth (map_score.hpp).
build/slam-score-map: pi/slam/slam_score_map.cpp $(SLAM_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(PI_WARN) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

SLAM_LOCAL   ?= $(HOME)/rover-data/recordings
SLAM_BIN     ?= $(PI_PREFIX)/bin/roverslam
SLAM_REC_DIR ?= rover-recordings
_slam_tty    := $(shell [ -t 0 ] && echo -t)

# The camera as a range sensor (docs/2026-12-07-camera-range.md): the study's replays and its tables. RANGE_OUT is the directory the replays write to.
RANGE_OUT ?= build/range-study
# The study's recordings were made by hand (slam-record), so no lab session holds them: each comes from SLAM_LOCAL through _slam_dirs, which
# says so (FALLBACK); tools/range_study.py reads their frames by name there too (RECORDINGS).
RANGE_RECS ?= tape-leg1 tape-leg2 tape-leg3 tape-leg4 tape-leg5 tape-leg6 tape-leg7 x-leg1 x-a floor-02 floor-03 floor-04-pivots floor-05-straight \
  floor-06-wander50 starts-fwd-rev-01
range-study: $(ROVERSLAM_BIN) ## the camera-as-range-sensor study (rover-bot#123): replay the lab recordings with the camera layer (3 variants), print the tables of tools/range_study.py; RANGE_OUT=dir, RANGE_RECS=names; needs `make opencv` and ~/rover-data
	@test -n "$(_slam_cv)" || { echo "range-study: needs OpenCV 5.1.0 (make opencv)"; exit 1; }
	@cmake --build $(ROVERSLAM_BUILD) --parallel --target slam-replay >/dev/null
	@$(call _slam_dirs,$(RANGE_RECS)); SLAM_REPLAY=$(ROVERSLAM_BUILD)/slam-replay tools/range_study_run.sh $(RANGE_OUT) $$dirs >/dev/null
	@for c in legs sonar reach ends points; do RECORDINGS=$(SLAM_LOCAL) python3 -I tools/range_study.py $$c $(RANGE_OUT) exp; echo; done

# The head's mount from a recording of the calibration board during a pan sweep (tools/head_calibration.py; the steps on the rover are in
# docs/head-calibration.md). It writes HEAD_CAL_OUT/<recording>.conf here and nothing on the rover.
HEAD_CAL_OUT ?= build/head-calibration
head-calibration: ## the head's mount (slam_mount_* with sds, or why not) from a recording of the calibration board during a pan sweep: REC=<name>|last (or DIR=path) BOTTOM=mm[,mm] (the lowest squares' lower edge over the floor, left,right) HEIGHT=mm (the lens, by ruler), or FLOOR_TAG=id; LENS_AHEAD=mm; writes build/head-calibration/<name>.conf (docs/head-calibration.md)
	@d='$(DIR)'; \
	  if [ -z "$$d" ]; then \
	    [ -n "$(REC)" ] || { echo "head-calibration: REC=<name>|last or DIR=recording-directory, and BOTTOM=mm (docs/head-calibration.md)"; exit 2; }; \
	    $(call _slam_dirs,"$(REC)"); d=$$dirs; \
	  fi; \
	  $(PY) tools/head_calibration.py "$$d" $(if $(BOTTOM),--bottom $(BOTTOM)) $(if $(HEIGHT),--height $(HEIGHT)) $(if $(FLOOR_TAG),--floor-tag $(FLOOR_TAG)) \
	    $(if $(LENS_AHEAD),--lens-ahead $(LENS_AHEAD)) --out "$(HEAD_CAL_OUT)/$$(basename "$$d").conf"

slam-info: build/slam-info ## say what a recording holds: duration, frames, IMU, State, size (REC=<id>|last|name as slam-replay, or DIR=path)
	@d='$(DIR)'; \
	  if [ -z "$$d" ]; then \
	    [ -n "$(REC)" ] || { echo "slam-info: REC=<id>|last|name or DIR=recording-directory"; exit 2; }; \
	    $(call _slam_dirs,"$(REC)"); d=$$dirs; \
	  fi; \
	  build/slam-info "$$d"

# roverslam runs on the Pi as a service (pi/roverslam.service), and only one roverslam may use the IMU's
# I2C bus (and the tracking). So a recording steps the service aside: this stops it, runs a roverslam of
# its own with --record (which publishes the pose too, so the console sees no gap beyond the restart),
# and starts the service again when that ends, however it ends (Ctrl-C, ARGS="--seconds 60", a failure),
# if it was running when this began. It needs no roverd or rovercam restart; imu_dump cannot run at the
# same time (one reader of the IMU: pi/slam/single_owner.hpp refuses the second). Without REC the recording is named by the time on the Pi. Ctrl-C ends it
# cleanly (ssh -t passes it on: roverslam finishes the recording, then the service comes back).
slam-record: ## record on PI_HOST into ~/rover-recordings/REC (default: the time): stops the roverslam service for the run and starts it again after; ARGS="--seconds 60" or Ctrl-C ends it; SLAM_BIN=path of roverslam there (default /usr/local/bin/roverslam)
	ssh $(_slam_tty) $(PI_HOST) '[ -x $(SLAM_BIN) ] || { echo "slam-record: $(SLAM_BIN) is not installed on $(PI_HOST): make deploy"; exit 1; }; \
	  rec=$(if $(REC),$(REC),$$(date +%Y%m%d-%H%M%S)); \
	  was=$$(systemctl is-active roverslam 2>/dev/null || true); \
	  if [ "$$was" = active ]; then \
	    echo "slam-record: stopping the roverslam service for the recording (it starts again when this ends)"; \
	    sudo systemctl stop roverslam || { echo "slam-record: cannot stop the roverslam service"; exit 1; }; \
	    trap "echo slam-record: starting the roverslam service again; sudo systemctl start roverslam" EXIT; \
	    trap "exit 130" INT TERM HUP; \
	  fi; \
	  echo "slam-record: recording to ~/$(SLAM_REC_DIR)/$$rec (fetch it with: make slam-fetch REC=$$rec)"; \
	  $(SLAM_BIN) --record $(SLAM_REC_DIR)/$$rec $(ARGS); rc=$$?; exit $$rc'

# The service records each exploring run into SLAM_RUNS_DIR/<UTC stamp> (slam_record_dir, pi/rover.conf), one directory per run
# with run.txt (the MapCommand's limits, the map, how it ended), explore-trace.csv and the replay files. `make slam-runs` lists
# them, `make slam-fetch REC=<stamp>` or REC=last copies one, `make slam-report REC=<stamp>` reads it.
SLAM_RUNS_DIR ?= /var/lib/rover/recordings

slam-runs: ## the exploring runs the roverslam service recorded on PI_HOST (SLAM_RUNS_DIR): stamp, length, how it ended, size
	@ssh $(PI_HOST) 'cd $(SLAM_RUNS_DIR) 2>/dev/null || { echo "no $(SLAM_RUNS_DIR) on $(PI_HOST): no run was recorded (make deploy creates it)"; exit 0; }; \
	  n=0; printf "%-18s %8s  %-22s %7s\n" STAMP SECONDS ENDED SIZE; \
	  for d in $$(ls -1 | grep -E "^[0-9]{8}-[0-9]{6}(-[0-9]+)?$$"); do \
	    [ -f "$$d/.rover-run" ] && [ ! -L "$$d" ] || continue; n=$$((n+1)); \
	    secs=$$(sed -n "s/^run_seconds=//p" "$$d/run.txt" 2>/dev/null | head -1); \
	    why=$$(sed -n "s/^end_reason=//p" "$$d/run.txt" 2>/dev/null | head -1); \
	    st=$$(sed -n "s/^state=//p" "$$d/run.txt" 2>/dev/null | head -1); \
	    [ -n "$$why" ] || why=$${st:-"(no run.txt)"}; \
	    printf "%-18s %8s  %-22s %7s\n" "$$d" "$${secs:-?}" "$$why" "$$(du -sh "$$d" | cut -f1)"; \
	  done; [ $$n -gt 0 ] || echo "no runs recorded in $(SLAM_RUNS_DIR) on $(PI_HOST)"'

# REC=<stamp> is looked for in SLAM_RUNS_DIR first, then in ~/rover-recordings (make slam-record's place); REC=last is the newest run.
slam-fetch: build/slam-info ## copy the recording REC (a run's stamp, last, or a slam-record name) from PI_HOST to ~/rover-data/recordings/REC (rsync, resumable) and say what it holds
	@test -n "$(REC)" || { echo "slam-fetch: REC=<stamp> or last (make slam-runs lists the runs; make slam-list the hand recordings)"; exit 2; }
	@python3 -I tools/local_host.py "$(PI_HOST)" slam-fetch
	@src=$$(ssh $(PI_HOST) 'rec="$(REC)"; \
	  if [ "$$rec" = last ]; then rec=$$(ls -1 $(SLAM_RUNS_DIR) 2>/dev/null | grep -E "^[0-9]{8}-[0-9]{6}(-[0-9]+)?$$" | tail -1); fi; \
	  if [ -n "$$rec" ] && [ -d "$(SLAM_RUNS_DIR)/$$rec" ] && [ ! -L "$(SLAM_RUNS_DIR)/$$rec" ]; then echo "$(SLAM_RUNS_DIR)/$$rec"; \
	  elif [ -n "$$rec" ] && [ -d "$$HOME/$(SLAM_REC_DIR)/$$rec" ]; then echo "$$HOME/$(SLAM_REC_DIR)/$$rec"; fi'); \
	  [ -n "$$src" ] || { echo "slam-fetch: no recording $(REC) on $(PI_HOST) (in $(SLAM_RUNS_DIR) or ~/$(SLAM_REC_DIR))"; exit 1; }; \
	  name=$$(basename "$$src"); mkdir -p $(SLAM_LOCAL) && \
	  echo "slam-fetch: $(PI_HOST):$$src -> $(SLAM_LOCAL)/$$name" && \
	  rsync -a --partial $(PI_HOST):"$$src"/ $(SLAM_LOCAL)/"$$name"/ && \
	  build/slam-info $(SLAM_LOCAL)/"$$name" && echo "slam-fetch: report with: make slam-report REC=$$name"

# slam-run: a run from the lab's sessions instead of the Pi (rover-bot#163 step 7, robo-control's `robo.logger.runs`): roverslam
# publishes the run's record (rec/*), the lab's logger records it with the mast camera's video, and this writes the run's directory
# into SLAM_LOCAL/<id> as slam-fetch does, so every tool here reads REC=<id> unchanged. It never writes over a run: when
# SLAM_LOCAL/<id> is there (a slam-fetch copy) the lab's copy goes to SLAM_LOCAL/<id>-lab and the two are compared.
# SESSION=auto (the default) reads the sessions spanning the run's time; REC=last the newest rover run of the newest sessions.
# A run with holes is refused, naming them, unless ALLOW_HOLES=1. On mira the sessions are ~/lab-sessions/robo (SESSIONS_DIR=dir);
# elsewhere (the Mac) the lab's session service fetches them with their video (LAB=bus). tools/slam_run.py has the details.
_slam_run = PYTHONPATH=$(abspath $(ROBO_CONTROL_DIR)):$(abspath $(ROBO_CONTROL_DIR))/build/gen/py:$(abspath $(_roverd_py)) $(PY) tools/slam_run.py
_slam_run_where = $(if $(SESSIONS_DIR),--sessions-dir $(abspath $(SESSIONS_DIR))) $(if $(LAB),--lab $(LAB)) $(if $(SESSION),--session "$(SESSION)")

# The runs a tool reads (robo-control#137 Next 3): REC=/RECS= of slam-report, slam-info, slam-replay, slam-home-marker,
# slam-home-fix, slam-landmarks-*, slam-live and range-study come from the lab's sessions. $(call _slam_dirs,NAMES) is the
# shell that sets $$dirs to their directories, in order: tools/slam_run.py view extracts each run into SLAM_LAB_RUNS/<id>
# (again only when its sessions have changed), and reads slam-fetch's copy in SLAM_LOCAL only when the lab cannot give it
# (no session holds it, holes without ALLOW_HOLES=1, a session that cannot be read, a recording made by hand), saying so
# in two `slam-view: FALLBACK:` lines. That fallback goes with slam-fetch (rover-bot#163 step 10). DIR=/DIRS= read
# directories as they are. SESSION=, SESSIONS_DIR= and LAB=bus choose the sessions as for slam-run.
SLAM_LAB_RUNS ?= $(HOME)/rover-data/lab-runs
_slam_dirs = out=$$($(_slam_run) view $(1) --cache $(abspath $(SLAM_LAB_RUNS)) --fallback $(abspath $(SLAM_LOCAL)) $(_slam_run_where) $(if $(ALLOW_HOLES),--allow-holes)) || exit $$?; \
  dirs=$$(printf '%s\n' "$$out" | sed -n 's/^slam-view: \(\/.*\)$$/\1/p'); \
  [ -n "$$dirs" ] || { echo "$@: tools/slam_run.py view named no run directory"; exit 1; }

slam-run: build/slam-info ## extract the run REC (<id> or last) from the lab's sessions into ~/rover-data/recordings/REC (beside a slam-fetch copy as REC-lab, compared): SESSION=name|auto, ALLOW_HOLES=1, SESSIONS_DIR=dir, LAB=bus
	@test -n "$(REC)" || { echo "slam-run: REC=<id> or last (make slam-runs-lab lists the lab's runs)"; exit 2; }
	@out=$$($(_slam_run) extract "$(REC)" --dest $(SLAM_LOCAL) $(_slam_run_where) $(if $(ALLOW_HOLES),--allow-holes)) || exit $$?; \
	  printf '%s\n' "$$out"; d=$$(printf '%s\n' "$$out" | sed -n 's/^slam-run: \(\/.*\)$$/\1/p' | head -1); \
	  [ -n "$$d" ] && build/slam-info "$$d" && echo "slam-run: report with: make slam-report REC=$$(basename "$$d")"

slam-runs-lab: ## the rover runs in the lab's newest sessions (ALL=1: every session; SESSION=name,...), with the holes in each
	@$(_slam_run) list $(_slam_run_where) $(if $(ALL),--all)

# slam-report REC=<id>|last reads the run from the lab's sessions (_slam_dirs above); the report's second line says where it came from.

slam-report: ## a plain-text report of a run (REC=<id>|last from the lab's sessions, slam-fetch's copy only as a fallback that says so; or DIR=path): legs, pivots, stops, gyro, gains, and lab-camera frames beside it (tools/run_report.py; ARGS="--session NAME --no-frames"; SESSION=, SESSIONS_DIR=, LAB=bus, ALLOW_HOLES=1 as slam-run)
	@d='$(DIR)'; \
	  if [ -z "$$d" ]; then \
	    [ -n "$(REC)" ] || { echo "slam-report: REC=<id> or last (make slam-runs-lab lists the lab's runs) or DIR=recording-directory"; exit 2; }; \
	    $(call _slam_dirs,"$(REC)"); d=$$dirs; \
	  fi; \
	  python3 -I tools/run_report.py "$$d" $(if $(SESSIONS_DIR),--lab-root $(abspath $(SESSIONS_DIR))) $(ARGS)

slam-list: ## the recordings on PI_HOST and their sizes
	ssh $(PI_HOST) 'cd $(SLAM_REC_DIR) 2>/dev/null && du -sh * || echo "no recordings in ~/$(SLAM_REC_DIR)"'

# roverslam's arguments and its failures without the rover: no camera, no IMU, no bus.
ifeq ($(ON_LINUX),)
roverslam-test:
	@echo "roverslam-test: SKIPPED: the Pi's programs are Linux-only; they are built and tested on Linux"
else
roverslam-test: $(ROVERSLAM_BIN) ## roverslam's arguments, --version, and a run with no camera, IMU or bus that leaves a recording with its counts
	@$(ROVERSLAM_BIN) --version | grep -q '^roverslam ' || { echo "FAIL: roverslam --version"; exit 1; }
	@$(ROVERSLAM_BIN) --help | grep -q '^usage: roverslam' || { echo "FAIL: roverslam --help"; exit 1; }
	@$(ROVERSLAM_BIN) --bogus >/dev/null 2>&1; test $$? -eq 2 || { echo "FAIL: roverslam: an unknown option should exit 2"; exit 1; }
	@$(ROVERSLAM_BIN) --url ftp://x/ --no-bus >/dev/null 2>&1; test $$? -eq 2 || { echo "FAIL: roverslam: a bad URL should exit 2"; exit 1; }
	@$(ROVERSLAM_BIN) --imu-addr 0x68 >/dev/null 2>&1; test $$? -eq 2 || { echo "FAIL: roverslam: the clock chip's address should exit 2"; exit 1; }
	@mkdir -p build/test && t=$$(mktemp -d build/test/roverslam.XXXXXX) && trap 'rm -f "$$t"/out "$$t"/rec/frames.bin "$$t"/rec/frames.idx "$$t"/rec/events.bin "$$t"/rec/meta.txt; rmdir "$$t"/rec "$$t" 2>/dev/null' EXIT && \
	  export ROVER_CONF=/dev/null && \
	  $(ROVERSLAM_BIN) --record "$$t/rec" --seconds 0.5 --no-bus --no-imu --url http://127.0.0.1:1/mast.mjpg --status 0 >"$$t/out" 2>&1; rc=$$?; \
	  test $$rc -eq 0 || { echo "FAIL: roverslam with no camera should exit 0, not $$rc"; cat "$$t/out"; exit 1; }; \
	  grep -q '^frames_received=0$$' "$$t/rec/meta.txt" && grep -q '^recorder_failed=no$$' "$$t/rec/meta.txt" || { echo "FAIL: roverslam left no counts in meta.txt"; cat "$$t/out"; exit 1; }; \
	  grep -q 'WARNING: no frame was received' "$$t/out" || { echo "FAIL: roverslam did not warn about no frames"; exit 1; }; \
	  $(ROVERSLAM_BIN) --record "$$t/rec" --seconds 0.1 --no-bus --no-imu --url http://127.0.0.1:1/ >/dev/null 2>&1; test $$? -eq 1 || { echo "FAIL: roverslam: a recording that already exists should exit 1"; exit 1; }
	@echo "roverslam: ok"
endif
