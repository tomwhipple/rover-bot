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

# $(call run_pytest,<make target that builds what the tests need>,<env assignments>,<pytest arguments>)
# One shell from the first line on, the builds in a make under it: on the lab server a make is soon at the lowest priority and everything it starts
# after that is too (tools/say_priority.sh), so a pytest started after the builds ran the real-time twin at nice 19, below the gate's own compiles.
# (_submake, not MAKE in the recipe, so that `make -n` does not run it.)
_submake = $(MAKE)
define run_pytest
	@$(_submake) --no-print-directory $(1) || exit $$?; \
	sh tools/say_priority.sh $@; \
	par='$(PYTEST_PAR)'; \
	if [ '$(PYTEST_WORKERS)' != 0 ] && ! $(PY) -c 'import xdist' 2>/dev/null; then \
	  echo "WARNING: pytest-xdist is not installed for $(PY); running in one process" >&2; \
	  par=''; \
	fi; \
	echo "$(PY) -m pytest -q $$par $(3)"; \
	$(2) $(PY) -m pytest -q -p no:cacheprovider $$par $(3)
endef

test: host sim-test roverd-test roverslam-test slam-cv-test pi-test opencv-test ## every test that runs on this machine: host, sim-test, roverd-test, roverslam-test, slam-cv-test, pi-test, opencv-test (skipped until `make opencv`)

host: $(CORE_BUILD)/.host.ok ## the firmware core's host test, under ASan/UBSan

# Besides the twin itself, sim/tests drives roverslam against it (test_pose_bus.py: the chain twin, roverd, roverslam,
# a robo-control Python client on the pose topic; real time, rendered on the CPU) and checks the pose message's
# bytes against robo-control's generated classes (test_pose_wire.py), so on Linux it builds roverd, roverslam and
# the encoder's test binary first. roverslam needs OpenCV (`make opencv`) for the live test, which says so and skips without.
_sim_pose_deps = $(if $(ON_LINUX),$(ROVERD_BIN) $(ROVERSLAM_BIN) $(ROVERSLAM_BUILD)/.replay.stamp build/slam-info build/test/test_pose_encode build/test/test_camera_view build/test/test_map_publish build/test/test_explore_wire build/test/test_map_command_wire build/test/test_trail_wire build/test/test_station_publish build/test/test_rec_publish)
# SIM_TESTS picks what sim-test runs (pytest arguments: a file, a node id, -k expr); the default is every test.
SIM_TESTS ?= sim/tests
.PHONY: _sim_test_built _roverd_test_built
_sim_test_built: rover-core-lib $(_roverd_py)/robo_v1_pb2.py $(_sim_pose_deps)
sim-test: ## the simulated twin's tests, in parallel workers (ROVER_CORE_LIB=path picks another firmware library; the generated robo_v1_pb2 is for the twin's pose on the bus); includes roverslam's pose on the bus against the twin's truth
	$(call run_pytest,_sim_test_built,PYTHONPATH=$(abspath $(_roverd_py)):$(abspath $(ROBO_CONTROL_DIR)):$(abspath sim/tests) PYTHONDONTWRITEBYTECODE=1 ROVERD_BIN=$(abspath $(ROVERD_BIN)) ROVERSLAM_BIN=$(abspath $(ROVERSLAM_BIN)),-p slam_live_split $(SIM_TESTS))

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
.PHONY: explore-run
explore-run: rover-core-lib $(_roverd_py)/robo_v1_pb2.py $(ROVERD_BIN) $(ROVERSLAM_BIN) ## one exploring run on the twin, any arguments (opt-in, by hand; EXPLORE_RUN_ARGS="NAME OUTDIR --mount new --seed 1", rover-bot#226)
	PYTHONPATH=$(abspath $(_roverd_py)):$(abspath $(ROBO_CONTROL_DIR)) PYTHONDONTWRITEBYTECODE=1 ROVERD_BIN=$(abspath $(ROVERD_BIN)) ROVERSLAM_BIN=$(abspath $(ROVERSLAM_BIN)) $(PY) sim/explore_run.py $(EXPLORE_RUN_ARGS)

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

_roverd_test_built: _roverd_units $(_roverd_py)/robo_v1_pb2.py
	$(ROVERD_BUILD)/roverd_units
roverd-test: ## build roverd and run its unit tests, then its bus tests in parallel workers
	$(call run_pytest,_roverd_test_built,ROVERD_BIN=$(abspath $(ROVERD_BIN)) PYTHONPATH=$(abspath $(_roverd_py)) PYTHONDONTWRITEBYTECODE=1,pi/roverd/tests)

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
build/test/test_bno08x: pi/imu/test_bno08x.cpp pi/imu/bno08x.hpp pi/imu/restart_log.hpp pi/imu/capture_fixture.hpp pi/imu/sim_hub.hpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(PI_WARN) -g -fsanitize=address,undefined -fno-sanitize-recover=all -o $@.tmp$$$$ $< && \
	  mv -f $@.tmp$$$$ $@

# The VL53L8CX reader's host test (pi/tof/), with ST's driver compiled as C under the same sanitizers.
build/tof/uld-san.o: pi/tof/uld.c $(TOF_VENDOR) pi/tof/uld_config.h
	@mkdir -p $(@D)
	$(CXX) -x c -std=gnu11 -O2 -w -fno-strict-aliasing -g -fsanitize=address,undefined -fno-sanitize-recover=all -c -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

build/test/test_vl53l8cx: pi/tof/test_vl53l8cx.cpp pi/tof/vl53l8cx_port.cpp build/tof/uld-san.o $(TOF_HEADERS) pi/slam/tof_read_loop.hpp pi/slam/sensor_presence.hpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(PI_WARN) -g -fsanitize=address,undefined -fno-sanitize-recover=all -I pi/tof/vendor -o $@.tmp$$$$ pi/tof/test_vl53l8cx.cpp pi/tof/vl53l8cx_port.cpp build/tof/uld-san.o && \
	  mv -f $@.tmp$$$$ $@

# The sensor's device node that can come and go (pi/tof/tof_node.hpp, rover-bot#143), on plain files and symlinks.
build/test/test_tof_node: pi/tof/test_tof_node.cpp pi/tof/tof_node.hpp pi/tof/tof_transport.hpp pi/slam/single_owner.hpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(PI_WARN) -g -fsanitize=address,undefined -fno-sanitize-recover=all -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# roverslam's reader of the sensor (pi/slam/tof_read_loop.hpp over pi/tof/tof_source.hpp, rover-bot#228) on the simulated sensor.
build/test/test_tof_source: pi/tof/test_tof_source.cpp pi/tof/vl53l8cx_port.cpp build/tof/uld-san.o $(TOF_HEADERS) pi/slam/tof_read_loop.hpp pi/slam/sensor_presence.hpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(PI_WARN) -g -fsanitize=address,undefined -fno-sanitize-recover=all -I pi/tof/vendor -o $@.tmp$$$$ pi/tof/test_tof_source.cpp pi/tof/vl53l8cx_port.cpp build/tof/uld-san.o && \
	  mv -f $@.tmp$$$$ $@

ifeq ($(ON_LINUX),)
pi-test:
	@echo "pi-test: SKIPPED: the Pi's programs are Linux-only; they are built and tested on Linux"
else
# What pi-test runs, built first, GATE_JOBS compiles at a time (a sub-make: each is a separate translation unit under ASan/UBSan, and a
# change to a header they share rebuilds nearly all of them: that was the spread in pi-test's time).
.PHONY: _pi_test_built
_pi_test_built: pi/rover pi/rovercam pi/imu/imu_dump build/test/test_capture_stamps build/test/test_frame_ring build/test/test_mjpeg_reader build/test/test_grid build/test/test_recording build/test/test_bno08x build/test/test_vl53l8cx build/test/test_tof_source build/test/test_tof_node pi/tof/tof_dump build/tools/slam-join build/tools/slam-find $(SLAM_TESTS) $(_roverd_py)/robo_v1_pb2.py

# The tests pi-test runs, GATE_JOBS at a time (tools/run_tests.sh, rover-bot#183), the longest first: each in a scratch directory of its
# own ($TMPDIR, removed after it), its output in build/pi-test-logs/<run>/<name>.log; a line per test as it ends, then each failing
# test's name and whole log. A command with arguments is quoted (one test). The audit of what they share (files, ports) is in
# docs/gate-cost.md. Logs older than two days are removed.
PI_TESTS := build/test/test_map_store_accept build/test/test_map_join build/test/test_map_find build/test/test_recorder build/test/test_rec_publish build/test/test_rec_ring 'sh pi/test_remove_build_tools.sh' \
  build/test/test_surface_layer_accept build/test/test_explorer 'sh pi/test_board_clock.sh' 'sh pi/test_board_imu.sh' \
  'sh pi/test_deploy.sh' build/test/test_off_limits_accept build/test/test_explorer_camera build/test/test_map_dir \
  build/test/test_pan_mount_fit_accept build/test/test_planner_accept 'sh pi/test_rovercam.sh' build/test/test_surface_layer \
  build/test/test_breakaway_accept 'sh pi/test_cross.sh' build/test/test_explorer_home build/test/test_explorer_tof \
  build/test/test_frame_source build/test/test_frontier_accept build/test/test_keyframe_http build/test/test_mount_calibration \
  build/test/test_odometry build/test/test_pose_graph 'sh tools/test_pull_maps.sh' 'sh tools/test_slam_run.sh' 'sh tools/test_head_calibration.sh' build/test/test_run_recording \
  build/test/test_view_gain build/test/test_attitude build/test/test_bno08x 'sh pi/test_board_journal.sh' \
  'sh pi/test_board_reset.sh' 'sh pi/test_board_tof.sh' 'sh pi/test_tof_udev.sh' build/test/test_breakaway 'sh pi/test_build_opencv.sh' \
  build/test/test_camera_view build/test/test_capture_stamps build/test/test_frame_ring build/test/test_corrector_anchor build/test/test_corrector \
  'sh tools/test_cppcheck_script.sh' 'sh tools/test_prepush_hook.sh' build/test/test_explore_service build/test/test_explore_wire build/test/test_frontier \
  'python3 -I tools/test_gate_plan.py' build/test/test_geometry build/test/test_mount_geometry build/test/test_grid build/test/test_imu_witness \
  build/test/test_inputs build/test/test_keyframe build/test/test_landmark_eval build/test/test_live_shadow build/test/test_map_ledger \
  build/test/test_map_anchor build/test/test_keeper_anchor build/test/test_station_mounts build/test/test_map_command_wire build/test/test_mapper build/test/test_map_publish \
  build/test/test_map_store build/test/test_map_trail build/test/test_match_geometry build/test/test_mjpeg_reader \
  build/test/test_pan_mount_accept build/test/test_places_accept build/test/test_pose_encode build/test/test_power_cut build/test/test_floor_model_store \
  build/test/test_range_sensor build/test/test_recording build/test/test_retrace 'sh pi/test_rover_args.sh' \
  build/test/test_single_owner 'sh pi/test_dump_lock.sh' build/test/test_spsc_ring build/test/test_station_match build/test/test_station_publish \
  build/test/test_station build/test/test_start_strip build/test/test_start_creep build/test/test_floor_start build/test/test_sensor_presence build/test/test_frame_cost build/test/test_drive_scale build/test/test_tilt_watch build/test/test_tof build/test/test_trail build/test/test_trail_wire \
  'sh pi/tof/test_vendor.sh' 'sh firmware/pico_i2c/test_firmware.sh' build/test/test_view_keyframe build/test/test_vl53l8cx build/test/test_tof_source build/test/test_tof_node

pi-test: ##pi/rover's argument and config handling and pi/rovercam's (its capture times and its ring of frames, from a stand-in camera), the vision, IMU and roverslam pieces (queues, frame source, recorder, frontiers), without hardware
	+@$(MAKE) --no-print-directory -j$(GATE_JOBS) -Otarget _pi_test_built
	@mkdir -p build/pi-test-logs && find build/pi-test-logs -mindepth 1 -maxdepth 1 -type d -mtime +2 -exec rm -rf {} + ; \
	  PYTHONPATH='$(abspath $(_roverd_py))' ROBO_CONTROL_DIR='$(abspath $(ROBO_CONTROL_DIR))' PY='$(if $(findstring /,$(PY)),$(abspath $(PY)),$(PY))' sh tools/run_tests.sh $(GATE_JOBS) build/pi-test-logs/$$(date +%Y%m%d-%H%M%S)-$$$$ $(PI_TESTS)
	@echo "pi/rover: ok"
endif
