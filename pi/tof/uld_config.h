/* pi/tof/uld_config.h: how this repo configures ST's VL53L8CX Ultra Lite Driver (rover-bot#143).
 *
 * ST's header platform.h lists these switches commented out and says the integrator sets them; this file
 * sets them, so ST's files stay exactly as ST shipped them (pi/tof/vendor/SHA256SUMS). EVERY file that
 * includes vl53l8cx_api.h must see the same switches, or the results structure differs from one file to
 * the next (the review's condition 3): include this file first (pi/tof/uld.c and pi/tof/vl53l8cx_port.hpp
 * do). It refuses to be included after the driver's header.
 *
 * What the rover reads per zone: the number of targets detected, the range sigma, the distance and the
 * target status. The ambient rate, the SPAD counts, the signal rate, the reflectance and the motion
 * indicator are not read from the sensor at all (ST: "the data is not transferred to the host"), which
 * takes the 8x8 frame from about 1.5 kB (ST's Table 3 element sizes plus headers) to 452 bytes on the bus
 * (docs/2026-12-09-tof-pi-side.md). ST recommends keeping the number of targets and the status: they are
 * what makes a distance trustworthy.
 *
 * One target per zone, ST's default. The conversion from the firmware's fixed-point format to
 * millimetres stays on (VL53L8CX_USE_RAW_FORMAT is not set).
 */
#ifndef ROVER_TOF_ULD_CONFIG_H
#define ROVER_TOF_ULD_CONFIG_H

#ifdef VL53L8CX_API_H_
#error "pi/tof/uld_config.h must be included before vl53l8cx_api.h"
#endif

#define VL53L8CX_DISABLE_AMBIENT_PER_SPAD
#define VL53L8CX_DISABLE_NB_SPADS_ENABLED
#define VL53L8CX_DISABLE_SIGNAL_PER_SPAD
#define VL53L8CX_DISABLE_REFLECTANCE_PERCENT
#define VL53L8CX_DISABLE_MOTION_INDICATOR

#define VL53L8CX_NB_TARGET_PER_ZONE 1U

#endif /* ROVER_TOF_ULD_CONFIG_H */
