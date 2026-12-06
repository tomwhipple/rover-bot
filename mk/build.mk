##@ Build
.PHONY: all generated robo-control pi

# What the tests and the console build from: the firmware core library, roverd and the Pi programs.
generated: robo-control pi _roverd_units ## everything the tests build from: the firmware core library, roverd, pi/rover and pi/rovercam

# The contract with the robo-control repo (its docs/interfaces.md section 3): what its console needs.
robo-control: rover-core-lib roverd ## what the robo-control console needs: the twin's firmware library and roverd

ifeq ($(ON_LINUX),)
pi:
	@echo "pi: SKIPPED: the Pi's programs are Linux-only; they are built and tested on Linux"
else
pi: pi/rover pi/rovercam pi/imu/imu_dump ## build pi/rover, pi/rovercam and pi/imu/imu_dump locally (a compile check off the Pi; Linux only)
endif

# Several robo-control checkouts' gates build and run from this checkout at once (robo-control#67).
# What does not depend on their checkout (pi/rover, pi/rovercam, the firmware core's library and host
# test, the test binaries) is compiled beside its place, then renamed in: a process still running or
# loading the old file keeps it, and nobody runs half a file.
pi/rover: pi/rover.cpp pi/rover_conf.hpp
	$(CXX) $(CXXFLAGS) $(PI_WARN) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

pi/rovercam: pi/rovercam.cpp pi/capture_stamps.hpp pi/rover_conf.hpp
	$(CXX) $(CXXFLAGS) $(PI_WARN) -pthread -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

pi/imu/imu_dump: pi/imu/imu_dump.cpp pi/imu/bno08x.hpp
	$(CXX) $(CXXFLAGS) $(PI_WARN) -o $@.tmp$$$$ $< && mv -f $@.tmp$$$$ $@

# rovercam's capture-time logic on its own, under ASan/UBSan (pi-test runs it).
build/test/test_capture_stamps: pi/test_capture_stamps.cpp pi/capture_stamps.hpp
	@mkdir -p $(@D)
	$(CXX) $(CXXFLAGS) $(PI_WARN) -g -fsanitize=address,undefined -fno-sanitize-recover=all -o $@.tmp$$$$ $< && \
	  mv -f $@.tmp$$$$ $@
