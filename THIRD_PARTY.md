# Third-party code in this repository

Code that is vendored into the repository as source, with its licence. (Libraries the programs link against
or build with, such as OpenCV and zenoh, are not copied here: `pi/build-opencv.sh`, `pi/cross/`.)

| Where | What | Licence |
|---|---|---|
| `pi/tof/vendor/` | STMicroelectronics' VL53L8CX Ultra Lite Driver 2.0.0 and sensor firmware image, from X-CUBE-TOF1 v3.4.3 (rover-bot#143); provenance and review in `pi/tof/vendor/README.md` | BSD-3-Clause, Copyright 2022 STMicroelectronics: `pi/tof/vendor/LICENSE.md`. A binary built from it (`tof_dump`, `roverslam`) reproduces that notice, which this file and the vendor directory provide |
