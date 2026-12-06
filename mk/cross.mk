##@ Cross-build for the Pi (#56): everything that runs on the Pi is compiled here, in a pinned Debian 13 arm64 cross container with no network, then copied over
.PHONY: cross-image cross-fetch cross-build cross-opencv cross-gate cross-test

# pi/cross/cross.sh does the work and says what it will run with CROSS_DRY_RUN=1. The image (pi/cross/Dockerfile)
# is built once, from a base pinned by digest and packages pinned by version from a dated snapshot of
# Debian's archive (the review: ~/code/claude-runs/reviews/rover-bot-56-cross-build.*). Nothing is
# built or downloaded until that review is recorded.
CROSS_OUT ?= build/pi
export CROSS_OUT

cross-image: ## build the cross-build image (network only for the base image and apt, from snapshot.debian.org); the tag names its inputs
	sh pi/cross/cross.sh image

cross-fetch: ## download the pinned zenoh-c and zenoh-cpp 1.10.2 release zips into CROSS_DL (default ~/.cache/rover-bot/cross-dl, shared by every checkout) and check their sha256 (pi/cross/zenoh.pins)
	sh pi/cross/cross.sh fetch-zenoh

cross-build: ## cross-compile rover, rovercam, roverd, roverd_units and pi/vision's test and benchmark for the Pi into CROSS_OUT (default build/pi), with a manifest naming the commits; no network
	sh pi/cross/cross.sh build

cross-opencv: ## cross-compile OpenCV 5.1.0 for the Pi (pi/build-opencv.sh, target pi-cross; same flags and checks) into CROSS_OUT/opencv-5.1.0, the tree to copy to PI_OPENCV; no network
	sh pi/cross/cross.sh opencv

# The pre-push gate's step (tools/prepush.sh runs it only where the image exists). Its own output and work
# directories, so it can run beside `make deploy`; the OpenCV cross tree is cached by key under OPENCV_ROOT.
cross-gate: ## cross-build the Pi's programs and tests and run check-binaries.sh (seconds when cached); "skipped: no cross image" and success where the image is not built
	CROSS_OUT=build/pi-gate CROSS_WORK=build/cross/work-gate JOBS=$${JOBS:-4} sh pi/cross/cross.sh gate

cross-test: ## the cross-build's logic that needs no Docker (also part of pi-test)
	@sh pi/test_cross.sh
