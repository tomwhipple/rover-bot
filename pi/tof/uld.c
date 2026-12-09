/* pi/tof/uld.c: ST's VL53L8CX Ultra Lite Driver, compiled with this repo's switches (pi/tof/uld_config.h).
 * The driver is ST's file, unmodified (pi/tof/vendor/); this wrapper only sets the switches before it.
 * Compile it as C (the Makefile and the cross build do: -x c with the C++ driver of the image). */
#include "uld_config.h"
#include "vendor/vl53l8cx_api.c"
