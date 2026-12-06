##@ OpenCV 5.1.0 from source (#37): static, six modules, reviewed; the pre-push gate uses the build here when it exists
.PHONY: opencv opencv-test bench bench-frames pi-opencv pi-bench _vision

# The prefix is keyed by version and by a hash of the configure flags (pi/build-opencv.sh --print-key),
# in the user's cache, where the gate's sandbox reads it. Recursive on purpose: only the targets that
# use it run the script (it needs sha256sum, which a Mac lacks).
OPENCV_TARBALL ?= $(HOME)/rover-data/opencv-src/5.1.0/opencv-5.1.0.tar.gz
OPENCV_ROOT    ?= $(HOME)/.cache/rover-bot/opencv
OPENCV_PREFIX  ?= $(OPENCV_ROOT)/$(shell bash pi/build-opencv.sh --print-key host)
# ~/.local/bin/cmake is broken on mira; ESP-IDF's is what the gate uses. Elsewhere: cmake on PATH.
VCMAKE         ?= $(firstword $(wildcard /home/claw/.espressif/tools/cmake/3.30.2/bin/cmake) cmake)
PI_OPENCV      ?= /opt/rover/opencv-5.1.0
BENCH_A        ?= $(HOME)/rover-data/calibration/2026-12-04/frames/pan+00.jpg
BENCH_B        ?= $(HOME)/rover-data/calibration/2026-12-04/frames/pan+02.jpg
BENCH_ITERS    ?= 200

opencv: ## build OpenCV 5.1.0 here from the reviewed tarball (OPENCV_TARBALL) into OPENCV_PREFIX; 10 to 20 minutes, no network; quick when already built
	bash pi/build-opencv.sh $(OPENCV_TARBALL) $(OPENCV_PREFIX) host

# pi/vision (the CMake glue, the self-test and the benchmark) against the host's OpenCV.
_vision:
	$(VCMAKE) -S pi/vision -B build/vision -DOPENCV_PREFIX=$(OPENCV_PREFIX) -DCMAKE_BUILD_TYPE=Release
	$(VCMAKE) --build build/vision -j 4

opencv-test: ## numerical checks of the OpenCV build through the CMake glue (LK, RANSAC affine, homography, PnP, ORB); skipped with a message when `make opencv` has not run
	@if [ ! -f $(OPENCV_PREFIX)/lib/cmake/opencv5/OpenCVConfig.cmake ]; then \
	  echo "opencv-test: SKIPPED: OpenCV 5.1.0 is not built at $(OPENCV_PREFIX) (make opencv builds it)"; \
	else $(MAKE) --no-print-directory _vision && build/vision/cv_selftest; fi

# The two sample frames as PGM, for a machine without turbojpeg.h (the Pi decodes the JPEGs).
bench-frames: ## convert BENCH_A and BENCH_B to grey PGM in build/bench (Python with PIL, else ImageMagick)
	@mkdir -p build/bench
	@for pair in a:$(BENCH_A) b:$(BENCH_B); do n=$${pair%%:*}; f=$${pair#*:}; \
	  if python3 -c 'import PIL.Image' 2>/dev/null; then python3 -c 'import sys, PIL.Image; PIL.Image.open(sys.argv[1]).convert("L").save(sys.argv[2])' "$$f" build/bench/$$n.pgm; \
	  elif command -v convert >/dev/null 2>&1; then convert "$$f" -colorspace Gray -depth 8 pgm:build/bench/$$n.pgm; \
	  else echo "bench-frames: needs Python with PIL or ImageMagick's convert"; exit 1; fi; done
	@echo "bench-frames: build/bench/a.pgm, build/bench/b.pgm"

bench: _vision ## build and run the tracking benchmark here on BENCH_A and BENCH_B (BENCH_ITERS runs each; JPEG rows only where libturbojpeg is built in)
	@if grep -q '^TURBOJPEG_LIBRARY:.*-NOTFOUND' build/vision/CMakeCache.txt; then \
	  $(MAKE) --no-print-directory bench-frames && build/vision/bench build/bench/a.pgm build/bench/b.pgm $(BENCH_ITERS); \
	else build/vision/bench $(BENCH_A) $(BENCH_B) $(BENCH_ITERS); fi

##@ On the Pi, for OpenCV: these act on PI_HOST over ssh (PI_OPENCV: where it is installed, default /opt/rover/opencv-5.1.0)
pi-opencv: sync ## (the old on-Pi route; make cross-opencv builds it here in 2 minutes) copy the tarball to PI_HOST and build OpenCV there (pi/build-opencv.sh; sudo only for the install); streams the output; about an hour; safe to re-run
	ssh $(PI_HOST) mkdir -p $(PI_DIR)/opencv-src
	rsync -c --partial $(OPENCV_TARBALL) $(PI_HOST):$(PI_DIR)/opencv-src/
	ssh -o ServerAliveInterval=30 $(PI_HOST) 'bash $(PI_DIR)/pi/build-opencv.sh $(PI_DIR)/opencv-src/$(notdir $(OPENCV_TARBALL)) $(PI_OPENCV) pi'

pi-bench: sync ## (the old on-Pi route, a measurement tool: it compiles on the Pi; the cross-built bench is in build/pi) build the tracking benchmark on PI_HOST against its OpenCV and run it on BENCH_A and BENCH_B (JPEGs, decoded by libturbojpeg)
	ssh $(PI_HOST) mkdir -p $(PI_DIR)/build/bench
	scp -q $(BENCH_A) $(PI_HOST):$(PI_DIR)/build/bench/a.jpg
	scp -q $(BENCH_B) $(PI_HOST):$(PI_DIR)/build/bench/b.jpg
	ssh $(PI_HOST) 'cd $(PI_DIR) && cmake -S pi/vision -B build/vision -DOPENCV_PREFIX=$(PI_OPENCV) -DCMAKE_BUILD_TYPE=Release >/dev/null && \
	  cmake --build build/vision --target bench -j2 && build/vision/bench build/bench/a.jpg build/bench/b.jpg $(BENCH_ITERS)'
