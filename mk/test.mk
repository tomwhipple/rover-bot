##@ Tests: prepush runs them side by side; each runs alone
.PHONY: test host sim-test roverd-test pi-test

# pytest-xdist workers: a capped count, never `-n auto`. PYTEST_WORKERS=0 runs one process.
# --dist loadgroup keeps each @pytest.mark.xdist_group on one worker. A venv without
# pytest-xdist runs one process, with a warning.
# Default: a quarter of the CPUs the process may use (nproc: taskset counts), 4 to 8 (32 cores: 8; pinned to 8 CPUs, 4 workers
# took 490 s, the 2 of a plain quarter 960 s and failed the late-console tests, rover-bot#183). Measured (docs/gate-cost.md): a live stack (twin, roverd, roverslam and
# the test) takes about 0.12 of a core (the real-time twin mostly waits), and the whole sim-test with 8 workers averaged 0.8 cores
# and peaked at 2.7 (4 GB), so two gates fit in 32 with the analysis gates' bursts on top; more workers shorten nothing, as
# the longest group, one run of the twin in real time (sim/tests/slam_live_split.py), sets the time.
PYTEST_WORKERS ?= $(shell n=$$(nproc 2>/dev/null || getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4); w=$$((n / 4)); [ $$w -ge 4 ] || w=4; [ $$w -le 8 ] || w=8; echo $$w)
PYTEST_PAR = $(if $(filter 0,$(PYTEST_WORKERS)),-p no:xdist,-n $(PYTEST_WORKERS) --dist loadgroup)

# $(call run_pytest,<env assignments>,<pytest arguments>)
define run_pytest
	@par='$(PYTEST_PAR)'; \
	if [ '$(PYTEST_WORKERS)' != 0 ] && ! $(PY) -c 'import xdist' 2>/dev/null; then \
	  echo "WARNING: pytest-xdist is not installed for $(PY); running in one process" >&2; \
	  par=''; \
	fi; \
	echo "$(PY) -m pytest -q $$par $(2)"; \
	$(1) $(PY) -m pytest -q -p no:cacheprovider $$par $(2)
endef

test: host sim-test roverd-test roverslam-test slam-cv-test pi-test opencv-test ## every test that runs on this machine: host, sim-test, roverd-test, roverslam-test, slam-cv-test, pi-test, opencv-test (skipped until `make opencv`)

host: $(CORE_BUILD)/.host.ok ## the firmware core's host test, under ASan/UBSan

# Besides the twin itself, sim/tests drives roverslam against it (test_pose_bus.py: the chain twin, roverd, roverslam,
# a robo-control Python client on the pose topic; real time, rendered on the CPU) and checks the pose message's
# bytes against robo-control's generated classes (test_pose_wire.py), so on Linux it builds roverd, roverslam and
# the encoder's test binary first. roverslam needs OpenCV (`make opencv`) for the live test, which says so and skips without.
_sim_pose_deps = $(if $(ON_LINUX),$(ROVERD_BIN) $(ROVERSLAM_BIN) $(ROVERSLAM_BUILD)/.replay.stamp build/slam-info build/test/test_pose_encode build/test/test_camera_view build/test/test_map_publish build/test/test_explore_wire build/test/test_map_command_wire build/test/test_trail_wire build/test/test_station_publish)
sim-test: rover-core-lib $(_roverd_py)/robo_v1_pb2.py $(_sim_pose_deps) ## the simulated twin's tests, in parallel workers (ROVER_CORE_LIB=path picks another firmware library; the generated robo_v1_pb2 is for the twin's pose on the bus); includes roverslam's pose on the bus against the twin's truth
	$(call run_pytest,PYTHONPATH=$(abspath $(_roverd_py)):$(abspath $(ROBO_CONTROL_DIR)):$(abspath sim/tests) PYTHONDONTWRITEBYTECODE=1 ROVERD_BIN=$(abspath $(ROVERD_BIN)) ROVERSLAM_BIN=$(abspath $(ROVERSLAM_BIN)),-p slam_live_split sim/tests)

# One host test of pi/slam by name, built and run: `make run-test T=test_explorer_home` (what rover-gate runs when a single test is wanted).
.PHONY: run-test
run-test: ## one host test of pi/slam, built and run (T=test_name)
	@test -n "$(T)" || { echo "run-test: T=<test name> is needed"; exit 2; }
	@$(MAKE) --no-print-directory build/test/$(T)
	@build/test/$(T)

# Opt-in, by hand, not part of `make test`: Go home on the twin in numbers (rover-bot#149, sim/home_runs.py), real time, a few minutes a seed, one at a time. Arguments
# in HOME_RUNS_ARGS (`--seeds 1,2,3 --explore-min 1.67 --record`), output in HOME_RUNS_OUT (default build/home-runs); the twin's conf in HOME_RUNS_CONF
# (key=value pairs for slam conf overrides, e.g. slam_home_retrace=0). Do not run it beside the gate.
.PHONY: home-runs
home-runs: rover-core-lib $(_roverd_py)/robo_v1_pb2.py $(ROVERD_BIN) $(ROVERSLAM_BIN) ## Go home on the twin in numbers (opt-in, by hand; HOME_RUNS_ARGS, HOME_RUNS_OUT)
	PYTHONPATH=$(abspath $(_roverd_py)):$(abspath $(ROBO_CONTROL_DIR)) PYTHONDONTWRITEBYTECODE=1 ROVERD_BIN=$(abspath $(ROVERD_BIN)) ROVERSLAM_BIN=$(abspath $(ROVERSLAM_BIN)) $(PY) sim/home_runs.py $(or $(HOME_RUNS_OUT),build/home-runs) $(HOME_RUNS_ARGS)

# Opt-in, by hand, not part of `make test`: the explorer's long runs on the twin (rover-bot#46), real time, 3 to 8 minutes
# each, written under build/explore-runs/ with a path picture and a result.json per run (docs/2026-12-06-explorer-twin.md).
# EXPLORE_RUNS="doorway_east kerb" picks some. Do not run it beside the gate: the twin runs in real time (rover-bot#77).
.PHONY: explore-twin
explore-twin: rover-core-lib $(_roverd_py)/robo_v1_pb2.py $(ROVERD_BIN) $(ROVERSLAM_BIN) ## the explorer's long exploration runs on the twin (opt-in, by hand; EXPLORE_RUNS="names" picks some; output in build/explore-runs/)
	PYTHONPATH=$(abspath $(_roverd_py)):$(abspath $(ROBO_CONTROL_DIR)) PYTHONDONTWRITEBYTECODE=1 PYTHON=$(PY) ROVERD_BIN=$(abspath $(ROVERD_BIN)) ROVERSLAM_BIN=$(abspath $(ROVERSLAM_BIN)) sim/explore_matrix.sh build/explore-runs $(EXPLORE_RUNS)

# Opt-in, by hand, not part of `make test`: one exploring run of a lived world started and watched from a console's side (the console's
# MapControl and MapModel on the bus, no window; roverslam without --explore), to the status ENDED, the status sequence recorded
# (rover-bot#46, robo-control#98, docs/2026-12-07-explore-control.md). Real time, 3 to 8 minutes, written under build/explore-console/.
# CONSOLE_WORLD=doorway_lived (default) or patches_lived. Do not run it beside the gate (rover-bot#77).
CONSOLE_WORLD ?= doorway_lived
.PHONY: explore-console
explore-console: rover-core-lib $(_roverd_py)/robo_v1_pb2.py $(ROVERD_BIN) $(ROVERSLAM_BIN) ## one exploring run of a lived world started from a console's side, the status sequence recorded (opt-in, by hand; CONSOLE_WORLD=doorway_lived|patches_lived; output in build/explore-console/)
	PYTHONPATH=$(abspath $(_roverd_py)):$(abspath $(ROBO_CONTROL_DIR)) PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=egl PYOPENGL_PLATFORM=egl \
	  $(PY) sim/console_run.py long build/explore-console/$(shell date +%Y%m%d-%H%M%S) --world $(CONSOLE_WORLD) \
	  --roverd $(abspath $(ROVERD_BIN)) --roverslam $(abspath $(ROVERSLAM_BIN))

# Opt-in, by hand, not part of `make test`: the station matcher against the twin's truth (rover-bot#45, docs/2026-12-07-match-truth.md).
# Drives each tour on the twin MATCH_RUNS times (real time, about a minute each, MATCH_JOBS side by side) into MATCH_OUT, matches every
# station pair of every recording with slam-match --truth, and prints the table's summary. A recording already in MATCH_OUT is not
# driven again: change the matcher, run again, and the same corpus is matched anew (MATCH_ARGS="--conf-set slam_pan_lag_ms=160 --no-drive").
# Do not run it beside the gate (rover-bot#77).
MATCH_OUT  ?= build/match-truth
MATCH_RUNS ?= 3
MATCH_JOBS ?= 4
MATCH_SCENARIOS ?= tour_a_lived,tour_a,tour_b_lived,tour_b
.PHONY: match-truth
match-truth: rover-core-lib $(_roverd_py)/robo_v1_pb2.py $(ROVERD_BIN) $(ROVERSLAM_BIN) $(ROVERSLAM_BUILD)/.replay.stamp ## the station matcher against the twin's truth: a table of every station pair, and its summary (opt-in; MATCH_OUT, MATCH_RUNS, MATCH_SCENARIOS, MATCH_ARGS)
	@if [ -n "$(_slam_cv)" ]; then cmake --build $(ROVERSLAM_BUILD) --parallel --target slam-match >/dev/null; fi
	PYTHONPATH=$(abspath $(_roverd_py)):$(abspath $(ROBO_CONTROL_DIR)) PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=egl PYOPENGL_PLATFORM=egl \
	  $(PY) sim/match_truth.py $(MATCH_OUT) --runs $(MATCH_RUNS) --jobs $(MATCH_JOBS) --scenarios $(MATCH_SCENARIOS) $(MATCH_ARGS)

# Opt-in, by hand: the surfaces_lived runs (rover-bot#44, #46): the explorer with the breakaway controller and the surface and stuck layers (this tree's
# roverslam) against SURFACES_BASE (a roverslam built from before that change; without it, only this tree's), 8 runs each, 2 at a time, then the table and
# the pictures. Output in build/surfaces-runs/. Real time: about 5 minutes a run. Do not run it beside the gate (rover-bot#77).
.PHONY: explore-surfaces
explore-surfaces: rover-core-lib $(_roverd_py)/robo_v1_pb2.py $(ROVERD_BIN) $(ROVERSLAM_BIN) ## the surfaces_lived runs, with and without the breakaway code (opt-in; SURFACES_BASE=path of an older roverslam; output in build/surfaces-runs/)
	mkdir -p build/surfaces-runs
	PYTHONPATH=$(abspath $(_roverd_py)):$(abspath $(ROBO_CONTROL_DIR)) PYTHONDONTWRITEBYTECODE=1 $(PY) sim/surfaces_batch.py build/surfaces-runs 420 $(if $(SURFACES_BASE),base=$(abspath $(SURFACES_BASE))) new=$(abspath $(ROVERSLAM_BIN))
	$(PY) sim/surfaces_analyze.py build/surfaces-runs
	PYTHONPATH=$(abspath $(_roverd_py)):$(abspath $(ROBO_CONTROL_DIR)) $(PY) sim/surfaces_pictures.py build/surfaces-runs/pictures $$(ls -d build/surfaces-runs/new/*/)

# Opt-in, by hand: a continued map end to end on the twin (rover-bot#44, docs/2026-12-07-layers-on-the-bus.md): run 1 explores surfaces_lived and saves,
# run 2 starts where run 1 ended with --continue-map; prints what was kept (layers, floors) and draws a picture. LAYERS_OUT=dir (default
# build/layers-continued, which must not exist yet). Real time: about 6 minutes. Do not run it beside the gate (rover-bot#77).
LAYERS_OUT ?= build/layers-continued
.PHONY: layers-continued
layers-continued: rover-core-lib $(_roverd_py)/robo_v1_pb2.py $(ROVERD_BIN) $(ROVERSLAM_BIN) ## a continued map on the twin: two runs, the layers and floors restored, a picture (opt-in; LAYERS_OUT=dir)
	PYTHONPATH=$(abspath $(_roverd_py)):$(abspath $(ROBO_CONTROL_DIR)) PYTHONDONTWRITEBYTECODE=1 $(PY) sim/layers_continue.py $(LAYERS_OUT)

roverd-test: _roverd_units $(_roverd_py)/robo_v1_pb2.py ## build roverd and run its unit tests, then its bus tests in parallel workers
	$(ROVERD_BUILD)/roverd_units
	$(call run_pytest,ROVERD_BIN=$(abspath $(ROVERD_BIN)) PYTHONPATH=$(abspath $(_roverd_py)) PYTHONDONTWRITEBYTECODE=1,pi/roverd/tests)

# Exit codes without hardware: 2 = usage error. The stand-in rpicam-still and the configurations are
# in a directory of this run's own: pi-test runs side by side with itself (robo-control#67), and a
# script cannot be rewritten while another run executes it.
# The MJPEG reader's host test (pi/vision/mjpeg_reader.hpp), built and run with the same flags as
# build/test/test_capture_stamps.
build/test/test_mjpeg_reader: pi/vision/test_mjpeg_reader.cpp pi/vision/mjpeg_reader.hpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(PI_WARN) -g -fsanitize=address,undefined -fno-sanitize-recover=all -o $@.tmp$$$$ $< && \
	  mv -f $@.tmp$$$$ $@

# The occupancy grid's host test (pi/vision/grid.hpp), built and run with the same flags.
build/test/test_grid: pi/vision/test_grid.cpp pi/vision/grid.hpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(PI_WARN) -g -fsanitize=address,undefined -fno-sanitize-recover=all -o $@.tmp$$$$ $< && \
	  mv -f $@.tmp$$$$ $@

# The recording format's host test (pi/vision/recording.hpp), built and run with the same flags.
build/test/test_recording: pi/vision/test_recording.cpp pi/vision/recording.hpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(PI_WARN) -g -fsanitize=address,undefined -fno-sanitize-recover=all -o $@.tmp$$$$ $< && \
	  mv -f $@.tmp$$$$ $@

# The BNO085 reader's host test (pi/imu/bno08x.hpp), built and run with the same flags.
build/test/test_bno08x: pi/imu/test_bno08x.cpp pi/imu/bno08x.hpp pi/imu/capture_fixture.hpp pi/imu/sim_hub.hpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(PI_WARN) -g -fsanitize=address,undefined -fno-sanitize-recover=all -o $@.tmp$$$$ $< && \
	  mv -f $@.tmp$$$$ $@

# The VL53L8CX reader's host test (pi/tof/), with ST's driver compiled as C under the same sanitizers.
build/tof/uld-san.o: pi/tof/uld.c $(TOF_VENDOR) pi/tof/uld_config.h
	@mkdir -p $(@D)
	$(CXX) -x c -std=gnu11 -O2 -w -fno-strict-aliasing -g -fsanitize=address,undefined -fno-sanitize-recover=all -c -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

build/test/test_vl53l8cx: pi/tof/test_vl53l8cx.cpp pi/tof/vl53l8cx_port.cpp build/tof/uld-san.o $(TOF_HEADERS)
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(PI_WARN) -g -fsanitize=address,undefined -fno-sanitize-recover=all -I pi/tof/vendor -o $@.tmp$$$$ pi/tof/test_vl53l8cx.cpp pi/tof/vl53l8cx_port.cpp build/tof/uld-san.o && \
	  mv -f $@.tmp$$$$ $@

ifeq ($(ON_LINUX),)
pi-test:
	@echo "pi-test: SKIPPED: the Pi's programs are Linux-only; they are built and tested on Linux"
else
# What pi-test runs, built first, GATE_JOBS compiles at a time (a sub-make: each is a separate translation unit under ASan/UBSan, and a
# change to a header they share rebuilds nearly all of them: that was the spread in pi-test's time).
.PHONY: _pi_test_built
_pi_test_built: pi/rover pi/rovercam build/test/test_capture_stamps build/test/test_mjpeg_reader build/test/test_grid build/test/test_recording build/test/test_bno08x build/test/test_vl53l8cx pi/tof/tof_dump $(SLAM_TESTS)

pi-test: ##pi/rover's argument and config handling and pi/rovercam's (its capture times from a stand-in camera), the vision, IMU and roverslam pieces (queues, frame source, recorder, frontiers), without hardware
	+@$(MAKE) --no-print-directory -j$(GATE_JOBS) -Otarget _pi_test_built
	@build/test/test_capture_stamps
	@build/test/test_mjpeg_reader
	@build/test/test_grid
	@build/test/test_recording
	@build/test/test_bno08x
	@build/test/test_vl53l8cx
	@sh pi/tof/test_vendor.sh
	@build/test/test_spsc_ring
	@build/test/test_trail
	@build/test/test_trail_wire
	@build/test/test_retrace
	@build/test/test_map_trail
	@build/test/test_odometry
	@build/test/test_imu_witness
	@build/test/test_pose_encode
	@build/test/test_camera_view
	@build/test/test_single_owner
	@build/test/test_mapper
	@build/test/test_map_publish
	@build/test/test_frame_source
	@build/test/test_recorder
	@build/test/test_run_recording
	@build/test/test_geometry
	@build/test/test_inputs
	@build/test/test_frontier
	@build/test/test_frontier_accept
	@build/test/test_view_gain
	@build/test/test_surface_layer
	@build/test/test_surface_layer_accept
	@build/test/test_pan_mount_accept
	@build/test/test_pan_mount_fit_accept
	@build/test/test_explore_wire
	@build/test/test_map_command_wire
	@build/test/test_explore_service
	@build/test/test_planner_accept
	@build/test/test_explorer
	@build/test/test_explorer_camera
	@build/test/test_explorer_home
	@build/test/test_range_sensor
	@build/test/test_tof
	@build/test/test_explorer_tof
	@build/test/test_map_store
	@build/test/test_map_store_accept
	@build/test/test_station
	@build/test/test_keyframe
	@build/test/test_view_keyframe
	@build/test/test_map_dir
	@build/test/test_station_publish
	@build/test/test_keyframe_http
	@build/test/test_breakaway
	@build/test/test_breakaway_accept
	@build/test/test_off_limits_accept
	@build/test/test_match_geometry
	@build/test/test_station_match
	@build/test/test_pose_graph
	@build/test/test_mount_calibration
	@build/test/test_attitude
	@build/test/test_corrector
	@build/test/test_corrector_anchor
	@build/test/test_live_shadow
	@build/test/test_landmark_eval
	@build/test/test_map_anchor
	@build/test/test_places_accept
	@build/test/test_tilt_watch
	@build/test/test_drive_scale
	@./pi/rover >/dev/null 2>&1; test $$? -eq 2 || { echo "FAIL: no args should exit 2"; exit 1; }
	@./pi/rover bogus >/dev/null 2>&1; test $$? -eq 2 || { echo "FAIL: unknown command should exit 2"; exit 1; }
	@./pi/rover 2>&1 | grep -q '^usage: rover' || { echo "FAIL: usage text missing"; exit 1; }
	@mkdir -p build/test && t=$$(mktemp -d build/test/pi-test.XXXXXX) && trap 'rm -rf "$$t"' EXIT && \
	  mkdir "$$t/bin" && printf '#!/bin/sh\necho "$$@"\n' > "$$t/bin/rpicam-still" && chmod +x "$$t/bin/rpicam-still" && \
	  { PATH="$$t/bin:$$PATH" ROVER_CONF=pi/rover.conf ./pi/rover snap | grep -q -- '-t 500 --width 1296 --height 972 --rotation 180$$' || { echo "FAIL: snap does not pass pi/rover.conf"; exit 1; }; } && \
	  printf 'camera_rotation = 90\n' > "$$t/bad.conf" && \
	  { PATH="$$t/bin:$$PATH" ROVER_CONF="$$t/bad.conf" ./pi/rover snap >/dev/null 2>&1; test $$? -eq 1 || { echo "FAIL: a bad setting should exit 1"; exit 1; }; } && \
	  printf 'camera_rotatoin = 180\n' > "$$t/bad.conf" && \
	  { PATH="$$t/bin:$$PATH" ROVER_CONF="$$t/bad.conf" ./pi/rover snap >/dev/null 2>&1; test $$? -eq 1 || { echo "FAIL: an unknown key should exit 1"; exit 1; }; } && \
	  for v in 301 -301 +5 - 1.5 Auto; do printf 'drive_trim = %s\n' "$$v" > "$$t/bad.conf"; \
	    PATH="$$t/bin:$$PATH" ROVER_CONF="$$t/bad.conf" ./pi/rover snap >/dev/null 2>&1; test $$? -eq 1 || { echo "FAIL: drive_trim = $$v should exit 1"; exit 1; }; done && \
	  for v in 0 300 -300 -25 auto; do printf 'drive_trim = %s\n' "$$v" > "$$t/ok.conf"; \
	    PATH="$$t/bin:$$PATH" ROVER_CONF="$$t/ok.conf" ./pi/rover snap >/dev/null 2>&1 || { echo "FAIL: drive_trim = $$v should load"; exit 1; }; done && \
	  for kv in slam_gyro_sign=2 slam_gyro_sign=0 slam_pan_sign=-2 slam_cam_calibrated=2 slam_cam_height_mm=10 slam_cam_focal_px=50 slam_cam_tilt_decideg=601 slam_cam_roll_decideg=301 \
	            slam_gyro_gap_ms=5 slam_pan_lag_ms=501 slam_cv_threads=5 slam_cv_threads=-1 slam_cam_height_mm=-5 \
	            slam_wheel_lag_ms=501 slam_wheel_lag_ms=-1 slam_track_mm=10 slam_cam_ahead_mm=600 \
	            slam_wheel_gain_milli=10 slam_wheel_gain_milli=301 slam_wheel_gain_band_permille=999 slam_wheel_gain_band_permille=5001 \
	            slam_wheel_gain_right_permille=499 slam_wheel_gain_right_permille=2001 slam_record_keep_mb=0 slam_record_keep_mb=-5 \
	            slam_imu_rest_mrads=101 slam_imu_rest_mrads=-1 slam_imu_rest_quiet_ms=299 slam_imu_rest_quiet_ms=10001 \
	            slam_range_sensor=radar slam_range_sensor=None slam_range_sensor= slam_floor_seam=on slam_floor_seam=Cross \
	            slam_rest_gap_mm=101 slam_rest_gap_mm=150 slam_rest_gap_mm=-1 slam_camera_stop=Near slam_camera_stop=middle slam_body_half_mm=29 slam_body_half_mm=301 \
	            slam_body_margin_mm=151 slam_body_front_mm=29 slam_camera_view=maybe slam_camera_view=On slam_camera_view_hz=0 slam_camera_view_hz=11 slam_tilt_stop=on slam_tilt_stop=Stop slam_tilt_stop=; do printf '%s\n' "$${kv%%=*} = $${kv#*=}" > "$$t/bad.conf"; \
	    PATH="$$t/bin:$$PATH" ROVER_CONF="$$t/bad.conf" ./pi/rover snap >/dev/null 2>&1; test $$? -eq 1 || { echo "FAIL: $$kv should exit 1"; exit 1; }; done && \
	  for kv in slam_gyro_sign=-1 slam_pan_sign=-1 slam_cam_tilt_decideg=-80 slam_cam_roll_decideg=10 slam_cam_height_mm=300 slam_cam_calibrated=1 slam_pan_lag_ms=-45 slam_cv_threads=0 slam_cv_threads=4 \
	            slam_wheel_lag_ms=0 slam_wheel_lag_ms=500 slam_track_mm=190 slam_cam_ahead_mm=100 \
	            slam_wheel_gain_milli=20 slam_wheel_gain_milli=300 slam_wheel_gain_band_permille=1000 slam_wheel_gain_band_permille=5000 \
	            slam_wheel_gain_right_permille=500 slam_wheel_gain_right_permille=2000 slam_record_dir= slam_record_keep_mb=1 slam_record_keep_mb=4000 \
	            slam_imu_rest_mrads=0 slam_imu_rest_mrads=100 slam_imu_rest_quiet_ms=300 slam_imu_rest_quiet_ms=10000 \
	            slam_range_sensor=sonar slam_range_sensor=none slam_range_sensor=auto slam_floor_seam=off slam_floor_seam=observe slam_floor_seam=cross \
	            slam_rest_gap_mm=0 slam_rest_gap_mm=80 slam_rest_gap_mm=100 slam_camera_stop=near slam_camera_stop=far slam_body_half_mm=30 slam_body_half_mm=300 \
	            slam_body_margin_mm=0 slam_body_margin_mm=150 slam_body_front_mm=30 slam_camera_view=on slam_camera_view=off slam_camera_view_hz=1 slam_camera_view_hz=10 slam_tilt_stop=off slam_tilt_stop=watch slam_tilt_stop=stop; do \
	    printf '%s\n' "$${kv%%=*} = $${kv#*=}" > "$$t/ok.conf"; \
	    PATH="$$t/bin:$$PATH" ROVER_CONF="$$t/ok.conf" ./pi/rover snap >/dev/null 2>&1 || { echo "FAIL: $$kv should load"; exit 1; }; done
	@sh pi/test_rovercam.sh
	@sh pi/test_board_reset.sh
	@sh pi/test_board_clock.sh
	@sh pi/test_board_imu.sh
	@sh pi/test_board_tof.sh
	@sh pi/test_board_journal.sh
	@sh pi/test_build_opencv.sh
	@sh pi/test_cross.sh
	@sh pi/test_deploy.sh
	@sh tools/test_pull_maps.sh
	@sh tools/test_cppcheck_script.sh
	@python3 -I tools/test_gate_plan.py
	@sh pi/test_remove_build_tools.sh
	@echo "pi/rover: ok"
endif
