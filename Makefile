# rover-cam. `make` lists the targets and variables.
#
# GNU Make 3.81 (macOS /usr/bin/make) or newer. Runs from the repo root.

.DEFAULT_GOAL := help

##@ Variables
## PI_HOST=host   the Pi's ssh name (default rover.local): deploy, deployed, firmware-deps, firmware, upload
## FW_HERE=0|1    upload: 1 compiles the sketch here and sends the hex, 0 compiles on PI_HOST (default: 1 where arduino-cli is on PATH)
## PI_DIR=dir     the checkout's directory on the Pi, under ~ (default rover-cam)
## PI_RC_DIR=dir  (no longer used by deploy: the Pi compiles nothing, so robo-control's sources are not sent)
## ALLOW_DIRTY=0|1  deploy: 1 allows programs built from a dirty tree (the record then says -dirty); default 0 refuses
## SIM=0|1        console: 1 (default) opens the console on the local simulation, 0 on the real rover
## OPENCV_PREFIX=dir  where `make opencv` installs OpenCV 5.1.0 here (default ~/.cache/rover-bot/opencv/<version>-<flags hash>-host); PI_OPENCV: on the Pi (default /opt/rover/opencv-5.1.0)
## BENCH_A=file BENCH_B=file BENCH_ITERS=n  the two frames and the run count for bench and pi-bench (pi-bench runs the cross-built bench on the Pi)
## ARGS="..."     more arguments for the program behind the target (console, hw-check)
## ROBO_CONTROL_DIR=dir  the robo-control checkout (default ../robo-control): roverd, console, tests, deploy, hw-check
## ROBO_CONTROL_BUILD=dir  where roverd builds for that checkout (default build): dir/roverd; robo-control passes one of its own
## PY=path        the Python interpreter (default: robo-control's .venv): sim-test, roverd-test, mypy, hw-check
## CAD_PY=path    the Python for the printed parts, with build123d and mujoco (default: the robot checkout's .venv beside this one): imu-holder, pan-head
## PYTEST_WORKERS=n  pytest-xdist workers for sim-test and roverd-test (default: a quarter of the CPUs the process may use, 4 to 8, never `-n auto`; 0 = one process)
## GATE_JOBS=n    parallel jobs inside cppcheck, tidy, and pi-test's compiles and test runs (default: a quarter of the cores, 2 to 8)
## PREPUSH_SERIAL=1 prepush: run the gates one at a time, not side by side
## CROSS_OUT=dir  where cross-build and cross-opencv put what they build (default build/pi)
## CROSS_DL=dir  the pinned zenoh release zips for cross-build (default ~/.cache/rover-bot/cross-dl, shared by all checkouts; make cross-fetch fills it)
## CROSS_WERROR=0|1  cross-build: 1 builds roverd with -Werror (default 0, as deploy builds it on the Pi)
## CROSS_VISION=0|1  cross-build: 0 leaves out pi/vision's test and benchmark, which need `make cross-opencv` first (default 1)
## ROVERD_SANITIZE=1  build roverd with ASan/UBSan into build/roverd-asan, beside build/roverd (roverd, roverd-test)

# The Pi's programs are cross-built on the lab server and installed from ~/$(PI_DIR)/deploy-in there
# (make deploy); its sources (units, scripts) live in ~/$(PI_DIR). Only the sketch
# route is gone (#56).
PI_HOST   ?= rover.local
PI_DIR    ?= rover-cam
PI_RC_DIR ?= robo-control
PI_PREFIX ?= /usr/local
PI_SERIAL ?= /dev/serial0
PI_CONF   ?= /etc/rover.conf
CXX       ?= g++
CXXFLAGS  ?= -std=c++17 -O2 -Wall
# Added to the local builds (`make pi`, `make pi-test`, the pre-push hook) but not to `make deploy`,
# so a newer compiler on the Pi cannot break a deploy over a new warning.
PI_WARN   ?= -Wextra -Werror
# The Pi's programs (pi/: rover, rovercam, the IMU, roverslam) are Linux-only: built and tested on Linux.
# Elsewhere (the Mac) pi, pi-test, roverslam-test and slam-cv-test say SKIPPED instead, robo-control leaves out
# roverslam and tidy leaves out pi/ but roverd (rover-bot#203).
ON_LINUX  := $(filter Linux,$(shell uname -s))

# Firmware: aLaMode = Arduino Uno. Arduino ships avr-gcc for Linux (x86_64, arm64) but only for
# Intel Macs, so `make upload` compiles here where arduino-cli is installed (the lab server, #24)
# and on the Pi otherwise.
FQBN     ?= arduino:avr:uno
FW_HERE  ?= $(if $(shell command -v arduino-cli 2>/dev/null),1,0)
# The compile for upload runs in a network namespace of its own: loopback only.
FW_OFFLINE ?= unshare -rn
FW_BUILD := $(PI_DIR)/build/firmware
CLI_URL  := https://downloads.arduino.cc/arduino-cli/arduino-cli_latest_Linux_ARM64.tar.gz

# The console and bus live in the robo-control repo, beside this one.
ROBO_CONTROL_DIR ?= ../robo-control
PY               ?= $(ROBO_CONTROL_DIR)/.venv/bin/python
CAD_PY           ?= ../robot/.venv/bin/python
SIM              ?= 1
# Parallel jobs inside one gate (cppcheck -j, the tidy runs, pi-test's compiles and test runs): a quarter of the cores, 2 to 8, so that the gates
# of the pre-push hook, which run side by side, and a second hook beside it, stay within the machine (docs/gate-cost.md).
GATE_JOBS ?= $(shell n=$$(nproc 2>/dev/null || getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4); j=$$((n / 4)); [ $$j -ge 2 ] || j=2; [ $$j -le 8 ] || j=8; echo $$j)

include mk/run.mk mk/build.mk mk/firmware.mk mk/roverd.mk mk/slam.mk mk/pi.mk mk/opencv.mk mk/cross.mk mk/test.mk mk/check.mk mk/cad.mk mk/housekeeping.mk
