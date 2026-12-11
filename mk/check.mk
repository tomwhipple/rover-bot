# The pre-push hook's checks (.githooks/pre-push -> `make prepush` -> tools/prepush.sh), and the
# static analysis they run: cppcheck and clang-tidy over the C++, mypy over the Python. Still the
# Tests section.
CPPCHECK   ?= cppcheck
CLANG_TIDY ?= clang-tidy
TIDY_STD   := -std=c++17 -Wall -Wextra

CPP_DIRS      := firmware pi
# ST's vendored driver (pi/tof/vendor) and the C file that includes it (pi/tof/uld.c) are third-party code
# (pi/tof/vendor/README.md): not checked by cppcheck, and its headers are -isystem for clang-tidy.
CPPCHECK_SKIP := -i pi/tof/vendor -i pi/tof/uld.c
# .clang-tidy's checks, less one for pi/tof: the shared frame header pi/slam/tof_frame.hpp (its text is fixed
# by the issue) sizes its arrays with kMaxSide * kMaxSide, an int product widened to size_t, which that check flags.
TOF_TIDY_CHECKS := -*,bugprone-*,-bugprone-easily-swappable-parameters,-bugprone-narrowing-conversions,cppcoreguidelines-narrowing-conversions,clang-analyzer-*,-bugprone-implicit-widening-of-multiplication-result
CPP_TIDY_PLAIN:= firmware/rover/rover_core.cpp firmware/host/test_rover_core.cpp pi/rover.cpp pi/rovercam.cpp \
                 pi/test_capture_stamps.cpp
CPP_TIDY_ROVERD := pi/roverd/src/clock_map.cpp pi/roverd/src/main.cpp pi/roverd/src/protocol.cpp \
                   pi/roverd/src/roverd.cpp pi/roverd/src/serial_port.cpp pi/roverd/tests/test_units.cpp
PY_CHECKED    := sim pi/roverd/tests tools/hw_check.py tools/drive_check.py tools/check_common.py tools/board_truth.py tools/match_real_truth.py tools/run_report.py $(wildcard firmware/pan_cal/*.py)

.PHONY: hooks prepush common-rules image-guard lint cppcheck tidy mypy sketch-compile

# core.hooksPath is relative, so it holds in every worktree of the clone.
hooks: ## enable the pre-push hook for every worktree of this clone (git config core.hooksPath .githooks)
	git config core.hooksPath .githooks
	@echo "pre-push hook enabled (core.hooksPath = .githooks); make prepush runs the same checks by hand"

# tools/prepush.sh is the body: `make generated`, then the gates (host, sim-test, roverd-test,
# roverslam-test, slam-cv-test, pi-test, opencv-test, cppcheck, tidy, mypy; `make test` and `make lint` are the same ones) side by side, each
# with its own log, the skip switches (ROVER_HOOK_SKIP) and a missing-tool report.
prepush: ## every gate the pre-push hook runs, in its order: common-rules, compile, test, cppcheck, tidy, mypy (tools/prepush.sh)
	sh tools/prepush.sh

common-rules: ## AGENTS.md's common rules are the ones all three robot repos share (tools/check_common_rules.sh)
	@sh tools/check_common_rules.sh

image-guard: ## every tracked picture, video or container of frames is in tools/tracked_images.tsv with its kind and checksum; no camera image is added without the operator's approval (docs/privacy.md)
	@$(PY) -I tools/image_guard.py --check-tracked

lint: cppcheck tidy mypy ## all static analysis: cppcheck, tidy and mypy

# The sketch, where arduino-cli and the AVR core are installed (the lab server, #24; the Pi, make firmware-deps).
sketch-compile: ## compile the Arduino sketch here (needs arduino-cli and the AVR core: the lab server and the Pi have them)
	arduino-cli compile --fqbn $(FQBN) --output-dir build/firmware firmware/rover

# Warnings and portability findings fail. rover.ino is Arduino C++ (setup/loop, no main): cppcheck
# is told they are used.
cppcheck: ## whole-program cppcheck over firmware/ and pi/; warnings and portability findings fail
	@mkdir -p build/cppcheck
	$(CPPCHECK) --enable=warning,portability --error-exitcode=1 --inline-suppr -q --std=c++17 \
	  --cppcheck-build-dir=build/cppcheck $(CPPCHECK_SKIP) $(CPP_DIRS)

# clang-tidy with the checks in .clang-tidy; roverd with the flags CMake compiled it with.
tidy: _roverd_units $(ROVERSLAM_BIN) ## clang-tidy (.clang-tidy) over the firmware core, pi/, roverd and roverslam (not pi/slam/tj_decoder.cpp: the lab server has no turbojpeg.h; the cross-build compiles it with -Wall -Wextra -Wshadow -Wconversion -Werror)
	$(CLANG_TIDY) -quiet firmware/rover/rover_core.cpp firmware/host/test_rover_core.cpp -- -std=c++11 -Wall -Wextra
	$(CLANG_TIDY) -quiet pi/rover.cpp -- $(TIDY_STD)
	$(CLANG_TIDY) -quiet pi/rovercam.cpp -- $(TIDY_STD) -pthread
	$(CLANG_TIDY) -quiet pi/test_capture_stamps.cpp -- $(TIDY_STD)
	$(CLANG_TIDY) -quiet pi/imu/imu_dump.cpp pi/imu/test_bno08x.cpp -- $(TIDY_STD)
	$(CLANG_TIDY) -quiet pi/tof/tof_dump.cpp pi/tof/vl53l8cx_port.cpp pi/tof/test_vl53l8cx.cpp -checks='$(TOF_TIDY_CHECKS)' -- $(TIDY_STD) -isystem pi/tof/vendor
	$(CLANG_TIDY) -quiet pi/slam/slam_info.cpp pi/slam/test_spsc_ring.cpp pi/slam/test_frame_source.cpp pi/slam/test_recorder.cpp pi/slam/test_geometry.cpp pi/slam/test_inputs.cpp pi/slam/test_odometry.cpp pi/slam/test_imu_witness.cpp pi/slam/test_pose_encode.cpp pi/slam/test_single_owner.cpp pi/slam/test_station.cpp pi/slam/test_keyframe.cpp pi/slam/test_view_keyframe.cpp pi/slam/test_map_dir.cpp pi/slam/test_station_publish.cpp pi/slam/test_keyframe_http.cpp -- $(TIDY_STD) -pthread
	$(CLANG_TIDY) -quiet -p $(ROVERSLAM_BUILD) pi/slam/main.cpp
	@if [ -n "$(_slam_cv)" ]; then $(CLANG_TIDY) -quiet -p $(ROVERSLAM_BUILD) pi/slam/slam_replay.cpp pi/slam/slam_cut.cpp pi/slam/tracker_factory.cpp pi/slam/orb_describer.cpp pi/slam/test_front_end.cpp pi/slam/test_replay.cpp; fi
	$(CLANG_TIDY) -quiet -p $(ROVERD_BUILD) $(CPP_TIDY_ROVERD)

# hw_check imports the console side (robo.bus, robo.controller) from the robo-control checkout: MYPYPATH.
# Not its build/gen/py: robo_v1_pb2 stays untyped (mypy.ini), as the generated stubs do not type-check.
mypy: ## mypy over sim/, roverd's tests and firmware/pan_cal (needs mypy in PY's environment)
	@$(PY) -m mypy --version >/dev/null 2>&1 || { echo "mypy is not installed for $(PY): install it in the robo-control venv"; exit 1; }
	MYPYPATH=$(abspath $(ROBO_CONTROL_DIR)) $(PY) -m mypy --cache-dir build/mypy $(PY_CHECKED)
