##@ Build
.PHONY: all generated robo-control pi

# What the tests and the console build from: the firmware core library, roverd and the Pi programs.
generated: robo-control pi _roverd_units ## everything the tests build from: the firmware core library, roverd, pi/rover and pi/rovercam

# The contract with the robo-control repo (its docs/interfaces.md section 3): what its console needs.
# roverslam is one of the Pi's programs, Linux-only like them: elsewhere (the Mac) it is left out and says SKIPPED,
# so `generated`, the gate's first step, builds there (rover-bot#203). A simulated rover started there
# (launch.sim) then has no mapper to start.
ifeq ($(ON_LINUX),)
robo-control: rover-core-lib roverd
	@echo "roverslam: SKIPPED: the Pi's programs are Linux-only; roverslam is built on Linux (launch.sim's mapper needs it)"
else
robo-control: rover-core-lib roverd roverslam ## what the robo-control console needs: the twin's firmware library, roverd and roverslam (the simulated rover's mapper: robo/robot.json launch.sim; Linux only, SKIPPED elsewhere)
endif

ifeq ($(ON_LINUX),)
pi:
	@echo "pi: SKIPPED: the Pi's programs are Linux-only; they are built and tested on Linux"
else
pi: pi/rover pi/rovercam pi/imu/imu_dump pi/tof/tof_dump ## build pi/rover, pi/rovercam, pi/imu/imu_dump and pi/tof/tof_dump locally (a compile check off the Pi; Linux only)
endif

# Several robo-control checkouts' gates build and run from this checkout at once (robo-control#67).
# What does not depend on their checkout (pi/rover, pi/rovercam, the firmware core's library and host
# test, the test binaries) is compiled beside its place, then renamed in: a process still running or
# loading the old file keeps it, and nobody runs half a file.
pi/rover: pi/rover.cpp pi/rover_conf.hpp
	$(CXX) $(CXXFLAGS) $(PI_WARN) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

pi/rovercam: pi/rovercam.cpp pi/capture_stamps.hpp pi/frame_ring.hpp pi/rover_conf.hpp
	$(CXX) $(CXXFLAGS) $(PI_WARN) -pthread -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

pi/imu/imu_dump: pi/imu/imu_dump.cpp pi/imu/bno08x.hpp pi/imu/restart_log.hpp pi/slam/single_owner.hpp
	$(CXX) $(CXXFLAGS) $(PI_WARN) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# The time-of-flight sensor (rover-bot#143). ST's driver is C and is compiled as C (the image has only g++, so
# -x c; -fno-strict-aliasing and no warnings from ST's code: the review's conditions, pi/tof/vendor/README.md);
# everything of ours is C++17 with the repo's warnings.
TOF_HEADERS := $(wildcard pi/tof/*.hpp pi/tof/*.h) pi/slam/tof_frame.hpp
TOF_VENDOR  := $(wildcard pi/tof/vendor/*.c pi/tof/vendor/*.h)
build/tof/uld.o: pi/tof/uld.c $(TOF_VENDOR) pi/tof/uld_config.h
	@mkdir -p $(@D)
	$(CXX) -x c -std=gnu11 -O2 -w -fno-strict-aliasing -c -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

pi/tof/tof_dump: pi/tof/tof_dump.cpp pi/tof/vl53l8cx_port.cpp build/tof/uld.o $(TOF_HEADERS) pi/slam/single_owner.hpp pi/slam/tof_read_loop.hpp pi/slam/sensor_presence.hpp
	$(CXX) $(CXXFLAGS) $(PI_WARN) -I pi/tof/vendor -o $@.tmp$$$$ pi/tof/tof_dump.cpp pi/tof/vl53l8cx_port.cpp build/tof/uld.o && mv -f $@.tmp$$$$ $@

# rovercam's capture-time logic on its own, under ASan/UBSan (pi-test runs it).
build/test/test_capture_stamps: pi/test_capture_stamps.cpp pi/capture_stamps.hpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(PI_WARN) -g -fsanitize=address,undefined -fno-sanitize-recover=all -o $@.tmp$$$$ $< && \
	  mv -f $@.tmp$$$$ $@

# rovercam's ring of frames (pi/frame_ring.hpp) on its own, with the same flags and threads (pi-test runs it).
build/test/test_frame_ring: pi/test_frame_ring.cpp pi/frame_ring.hpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(PI_WARN) -g -fsanitize=address,undefined -fno-sanitize-recover=all -pthread -o $@.tmp$$$$ $< && \
	  mv -f $@.tmp$$$$ $@
