# ST's VL53L8CX Ultra Lite Driver, vendored (rover-bot#143)

ST's driver for the VL53L8CX time-of-flight sensor, byte for byte as ST ships it. **Do not edit these files.**
`sha256sum -c SHA256SUMS` (run here) checks them; `pi/tof/test_vendor.sh` does it in `make pi-test`.

| | |
|---|---|
| What | the VL53L8CX Ultra Lite Driver (ULD) 2.0.0 (`VL53L8CX_API_REVISION`), BSP component V1.1.0, with the sensor firmware image (`vl53l8cx_buffers.h`, 86 016 bytes, uploaded to the sensor at every power-up) |
| Source | https://github.com/STMicroelectronics/x-cube-tof1, tag `v3.4.3`, commit `c12709c3ac802d91dd2a215178f53cb94c024709`, directory `Drivers/BSP/Components/vl53l8cx/` (`modules/` and `porting/platform.h`, flattened into this directory) |
| Tarball | `v3.4.3.tar.gz` from that tag, sha256 `fa8abc414f918216cbadd9ed49169932facc748eadf84e7b12010676430b6da7` (kept on the lab server under `~/rover-data/vendor/vl53l8cx-uld/x-cube-tof1-v3.4.3/`) |
| Licence | BSD-3-Clause, Copyright 2022 STMicroelectronics (`LICENSE.md` here). The component's own licence applies, firmware array included; the repository's top-level table says "BSD-3-Clause + SLA" for components that are not this one. Every file's header stays as ST wrote it |
| Review | `~/code/claude-runs/reviews/rover-bot-143-vl53l8cx-uld.review.md` (APPROVED with conditions, 2026-12-09, a fresh Opus subagent), its pins in `.pins.txt` |

Not vendored, on purpose (the review covers only what is here): ST's `platform.c` (the platform layer is
`pi/tof/vl53l8cx_port.cpp`), the plugins (xtalk, motion indicator, detection thresholds), ST's BSP wrapper
`vl53l8cx.c`/`.h`, the release notes. Nothing from ST's st.com download (STSW-IMG040) may be mixed in.

## How it is built (the review's conditions 3 to 6)

* Only `vl53l8cx_api.c` is compiled, through `pi/tof/uld.c`, as C with `-fno-strict-aliasing`.
  `vl53l8cx_buffers.h` is included by no other file (it defines 88 KB of arrays).
* The driver's switches (which outputs are read, one target per zone) are set once, in
  `pi/tof/uld_config.h`, which every file that includes `vl53l8cx_api.h` includes first; that file refuses to
  be included after the driver's header.
* The frame-size guard and the frame validation the review asks for are in `pi/tof/vl53l8cx_port.cpp` and
  `pi/tof/vl53l8cx.hpp`, tested in `pi/tof/test_vl53l8cx.cpp`.
* A different version of the driver or the firmware, any change to these files, the plugins, ST's wrapper or SPI
  instead of I2C needs a new review.
