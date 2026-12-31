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
                 pi/test_capture_stamps.cpp pi/test_frame_ring.cpp
CPP_TIDY_ROVERD := pi/roverd/src/clock_map.cpp pi/roverd/src/main.cpp pi/roverd/src/protocol.cpp \
                   pi/roverd/src/roverd.cpp pi/roverd/src/serial_port.cpp pi/roverd/tests/test_units.cpp
PY_CHECKED    := sim pi/roverd/tests tools/hw_check.py tools/drive_check.py tools/check_common.py tools/board_truth.py tools/head_calibration.py tools/test_head_calibration.py tools/match_real_truth.py tools/lost_legs.py tools/run_report.py tools/slam_run.py tools/test_slam_run.py $(wildcard firmware/pan_cal/*.py)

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
cppcheck: ## whole-program cppcheck over firmware/ and pi/, in parallel, its build directory kept between runs and worktrees (tools/cppcheck.sh); warnings and portability findings fail
	@CPPCHECK='$(CPPCHECK)' CPPCHECK_JOBS='$(GATE_JOBS)' CPPCHECK_SKIP='$(CPPCHECK_SKIP)' CPPCHECK_PATHS='$(CPP_DIRS)' sh tools/cppcheck.sh

# clang-tidy with the checks in .clang-tidy; roverd with the flags CMake compiled it with. One clang-tidy run for each file
# (the same files, the same flags as ever, one per process), GATE_JOBS of them at a time: a sub-make of _tidy/<file> targets.
# -k: every file is checked, and every finding printed, even after one fails; -Otarget: one file's output stays together.
TIDY_FW       := firmware/rover/rover_core.cpp firmware/host/test_rover_core.cpp
TIDY_PI       := pi/rover.cpp pi/test_capture_stamps.cpp pi/imu/imu_dump.cpp pi/imu/test_bno08x.cpp
TIDY_PI_PTHR  := pi/rovercam.cpp pi/test_frame_ring.cpp
TIDY_TOF      := pi/tof/tof_dump.cpp pi/tof/vl53l8cx_port.cpp pi/tof/test_vl53l8cx.cpp pi/tof/test_tof_source.cpp pi/tof/test_tof_node.cpp
TIDY_SLAM     := pi/slam/slam_info.cpp pi/slam/slam_join.cpp pi/slam/slam_find.cpp pi/slam/test_map_join.cpp pi/slam/test_map_find.cpp pi/slam/test_rec_ring.cpp pi/slam/test_spsc_ring.cpp pi/slam/test_frame_source.cpp pi/slam/test_recorder.cpp pi/slam/test_geometry.cpp pi/slam/test_inputs.cpp pi/slam/test_odometry.cpp pi/slam/test_imu_witness.cpp pi/slam/test_pose_encode.cpp pi/slam/test_single_owner.cpp pi/slam/test_station.cpp pi/slam/test_keyframe.cpp pi/slam/test_view_keyframe.cpp pi/slam/test_map_dir.cpp pi/slam/test_station_publish.cpp pi/slam/test_keyframe_http.cpp
TIDY_SLAM_CV  := pi/slam/slam_replay.cpp pi/slam/slam_cut.cpp pi/slam/tracker_factory.cpp pi/slam/orb_describer.cpp pi/slam/test_front_end.cpp pi/slam/test_replay.cpp
_tidy_units   :=
_tof_checks    = -checks='$(TOF_TIDY_CHECKS)'
_slam_db       = -p $(ROVERSLAM_BUILD)
_roverd_db     = -p $(ROVERD_BUILD)
# $(call tidy_unit,<file>,<options before the file>,<options after --, with the --)
define tidy_unit
.PHONY: _tidy/$(1)
_tidy_units += _tidy/$(1)
_tidy/$(1):
	$$(CLANG_TIDY) -quiet $(2) $(1) $(3)
endef
$(foreach f,$(TIDY_FW),$(eval $(call tidy_unit,$(f),,-- -std=c++11 -Wall -Wextra)))
$(foreach f,$(TIDY_PI),$(eval $(call tidy_unit,$(f),,-- $$(TIDY_STD))))
$(foreach f,$(TIDY_PI_PTHR),$(eval $(call tidy_unit,$(f),,-- $$(TIDY_STD) -pthread)))
$(foreach f,$(TIDY_TOF),$(eval $(call tidy_unit,$(f),$$(_tof_checks),-- $$(TIDY_STD) -isystem pi/tof/vendor)))
$(foreach f,$(TIDY_SLAM),$(eval $(call tidy_unit,$(f),,-- $$(TIDY_STD) -pthread)))
$(eval $(call tidy_unit,pi/slam/main.cpp,$$(_slam_db),))
$(foreach f,$(if $(_slam_cv),$(TIDY_SLAM_CV)),$(eval $(call tidy_unit,$(f),$$(_slam_db),)))
$(foreach f,$(CPP_TIDY_ROVERD),$(eval $(call tidy_unit,$(f),$$(_roverd_db),)))

# Off Linux (the Mac) the Pi's programs are not built (pi, pi-test, roverslam-test, slam-cv-test say SKIPPED) and
# clang-tidy cannot read them against that system's headers (linux/, CLOCK_BOOTTIME, accept4), nor roverslam's
# without its build: there tidy checks the firmware core and roverd, and says what it left out (rover-bot#203).
_tidy_here := $(if $(ON_LINUX),$(_tidy_units),$(filter _tidy/firmware/% _tidy/pi/roverd/%,$(_tidy_units)))

.PHONY: _tidy_all
_tidy_all: $(_tidy_here)

tidy: _roverd_units $(if $(ON_LINUX),$(ROVERSLAM_BIN)) ## clang-tidy (.clang-tidy) over the firmware core, pi/, roverd and roverslam, GATE_JOBS files at a time (not pi/slam/tj_decoder.cpp: the lab server has no turbojpeg.h; the cross-build compiles it with -Wall -Wextra -Wshadow -Wconversion -Werror)
	$(if $(ON_LINUX),,@echo "tidy: pi/ but roverd SKIPPED: the Pi's programs are Linux-only; they are checked on Linux")
	+@$(MAKE) --no-print-directory -k -j$(GATE_JOBS) -Otarget _tidy_all

# hw_check imports the console side (robo.bus, robo.controller) from the robo-control checkout: MYPYPATH.
# Not its build/gen/py: robo_v1_pb2 stays untyped (mypy.ini), as the generated stubs do not type-check.
mypy: ## mypy over sim/, roverd's tests and firmware/pan_cal (needs mypy in PY's environment)
	@$(PY) -m mypy --version >/dev/null 2>&1 || { echo "mypy is not installed for $(PY): install it in the robo-control venv"; exit 1; }
	MYPYPATH=$(abspath $(ROBO_CONTROL_DIR)) $(PY) -m mypy --cache-dir build/mypy $(PY_CHECKED)
