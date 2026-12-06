# CMake toolchain file for the Pi (Pi 4, Debian 13 arm64) inside the cross-build image
# (pi/cross/Dockerfile): Debian's aarch64-linux-gnu-g++ 14.2 and the arm64 -dev packages installed
# beside it by multiarch (/usr/include/aarch64-linux-gnu, /usr/lib/aarch64-linux-gnu).
#
# The CPU flags are not here: they are the repo's, passed by pi/cross/inside-build.sh
# (-march=armv8-a+crc -mtune=cortex-a72) and, for OpenCV, by pi/build-opencv.sh.
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)
set(CMAKE_C_COMPILER /usr/bin/aarch64-linux-gnu-gcc)
set(CMAKE_CXX_COMPILER /usr/bin/aarch64-linux-gnu-g++)
set(CMAKE_LIBRARY_ARCHITECTURE aarch64-linux-gnu)
# Libraries and headers come from the arm64 packages, found through the library architecture above;
# programs (protoc, which writes the sources) are the build machine's.
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
