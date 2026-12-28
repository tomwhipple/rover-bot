#!/bin/sh
# pi/rover's argument and configuration handling, without hardware (part of pi-test): exit codes (2 = usage error), its usage
# text, and `rover snap` through a stand-in rpicam-still: pi/rover.conf's camera settings reach it, a bad setting or an unknown
# key exits 1, each accepted value loads. The stand-in and the configurations are in a directory of this run's own (under
# $TMPDIR): pi-test runs side by side with itself (robo-control#67) and runs its tests side by side (rover-bot#183), and a
# script cannot be rewritten while another run executes it. Run from the checkout's root, after `make pi`.
set -u
./pi/rover >/dev/null 2>&1; test $? -eq 2 || { echo "FAIL: no args should exit 2"; exit 1; }
./pi/rover bogus >/dev/null 2>&1; test $? -eq 2 || { echo "FAIL: unknown command should exit 2"; exit 1; }
./pi/rover 2>&1 | grep -q '^usage: rover' || { echo "FAIL: usage text missing"; exit 1; }

t=$(mktemp -d "${TMPDIR:-/tmp}/rover-args.XXXXXX") || { echo "FAIL: no scratch directory"; exit 1; }
trap 'rm -rf "$t"' EXIT
mkdir "$t/bin" && printf '#!/bin/sh\necho "$@"\n' > "$t/bin/rpicam-still" && chmod +x "$t/bin/rpicam-still" ||
  { echo "FAIL: cannot make the stand-in rpicam-still"; exit 1; }

PATH="$t/bin:$PATH" ROVER_CONF=pi/rover.conf ./pi/rover snap | grep -q -- '-t 500 --width 1296 --height 972 --rotation 180$' ||
  { echo "FAIL: snap does not pass pi/rover.conf"; exit 1; }
printf 'camera_rotation = 90\n' > "$t/bad.conf"
PATH="$t/bin:$PATH" ROVER_CONF="$t/bad.conf" ./pi/rover snap >/dev/null 2>&1; test $? -eq 1 || { echo "FAIL: a bad setting should exit 1"; exit 1; }
printf 'camera_rotatoin = 180\n' > "$t/bad.conf"
PATH="$t/bin:$PATH" ROVER_CONF="$t/bad.conf" ./pi/rover snap >/dev/null 2>&1; test $? -eq 1 || { echo "FAIL: an unknown key should exit 1"; exit 1; }
for v in 301 -301 +5 - 1.5 Auto; do
  printf 'drive_trim = %s\n' "$v" > "$t/bad.conf"
  PATH="$t/bin:$PATH" ROVER_CONF="$t/bad.conf" ./pi/rover snap >/dev/null 2>&1; test $? -eq 1 || { echo "FAIL: drive_trim = $v should exit 1"; exit 1; }
done
for v in 0 300 -300 -25 auto; do
  printf 'drive_trim = %s\n' "$v" > "$t/ok.conf"
  PATH="$t/bin:$PATH" ROVER_CONF="$t/ok.conf" ./pi/rover snap >/dev/null 2>&1 || { echo "FAIL: drive_trim = $v should load"; exit 1; }
done
for kv in slam_gyro_sign=2 slam_gyro_sign=0 slam_pan_sign=-2 slam_cam_calibrated=2 slam_cam_height_mm=10 slam_cam_focal_px=50 slam_cam_tilt_decideg=601 slam_cam_roll_decideg=301 \
          slam_gyro_gap_ms=5 slam_pan_lag_ms=501 slam_cv_threads=5 slam_cv_threads=-1 slam_cam_height_mm=-5 \
          slam_wheel_lag_ms=501 slam_wheel_lag_ms=-1 slam_track_mm=10 slam_cam_ahead_mm=600 \
          slam_wheel_gain_milli=10 slam_wheel_gain_milli=301 slam_wheel_gain_band_permille=999 slam_wheel_gain_band_permille=5001 \
          slam_wheel_gain_right_permille=499 slam_wheel_gain_right_permille=2001 slam_record_keep_mb=0 slam_record_keep_mb=-5 \
          slam_imu_rest_mrads=101 slam_imu_rest_mrads=-1 slam_imu_rest_quiet_ms=299 slam_imu_rest_quiet_ms=10001 \
          slam_range_sensor=radar slam_range_sensor=None slam_range_sensor= slam_floor_seam=on slam_floor_seam=Cross \
          slam_rest_gap_mm=101 slam_rest_gap_mm=150 slam_rest_gap_mm=-1 slam_camera_stop=Near slam_camera_stop=middle slam_body_half_mm=29 slam_body_half_mm=301 \
          slam_body_margin_mm=151 slam_body_front_mm=29 slam_camera_view=maybe slam_camera_view=On slam_camera_view_hz=0 slam_camera_view_hz=11 slam_tilt_stop=on slam_tilt_stop=Stop slam_tilt_stop= \
          slam_tof_read=yes slam_tof_read=On slam_tof_read= slam_tof_hz=0 slam_tof_hz=16 slam_tof_dev=i2c-3 slam_tof_dev= \
          slam_require_imu=yes slam_require_imu=On slam_require_imu= slam_imu_window_ms=199 slam_imu_window_ms=10001 slam_bus_join_ms=499 slam_bus_join_ms=15001 slam_tof_flip_cols=2 slam_tof_flip_rows=yes slam_tof_flip_cols= \
          slam_start_strip=on slam_start_strip=Seen slam_start_strip= slam_start_creep=yes slam_start_creep=On slam_start_creep=1 slam_start_creep=; do
  printf '%s\n' "${kv%%=*} = ${kv#*=}" > "$t/bad.conf"
  PATH="$t/bin:$PATH" ROVER_CONF="$t/bad.conf" ./pi/rover snap >/dev/null 2>&1; test $? -eq 1 || { echo "FAIL: $kv should exit 1"; exit 1; }
done
for kv in slam_gyro_sign=-1 slam_pan_sign=-1 slam_cam_tilt_decideg=-80 slam_cam_roll_decideg=10 slam_cam_height_mm=300 slam_cam_calibrated=1 slam_pan_lag_ms=-45 slam_cv_threads=0 slam_cv_threads=4 \
          slam_wheel_lag_ms=0 slam_wheel_lag_ms=500 slam_track_mm=190 slam_cam_ahead_mm=100 \
          slam_wheel_gain_milli=20 slam_wheel_gain_milli=300 slam_wheel_gain_band_permille=1000 slam_wheel_gain_band_permille=5000 \
          slam_wheel_gain_right_permille=500 slam_wheel_gain_right_permille=2000 slam_record_dir= slam_record_keep_mb=1 slam_record_keep_mb=4000 \
          slam_imu_rest_mrads=0 slam_imu_rest_mrads=100 slam_imu_rest_quiet_ms=300 slam_imu_rest_quiet_ms=10000 \
          slam_range_sensor=sonar slam_range_sensor=none slam_range_sensor=auto slam_floor_seam=off slam_floor_seam=observe slam_floor_seam=cross \
          slam_rest_gap_mm=0 slam_rest_gap_mm=80 slam_rest_gap_mm=100 slam_camera_stop=near slam_camera_stop=far slam_body_half_mm=30 slam_body_half_mm=300 \
          slam_body_margin_mm=0 slam_body_margin_mm=150 slam_body_front_mm=30 slam_camera_view=on slam_camera_view=off slam_camera_view_hz=1 slam_camera_view_hz=10 slam_tilt_stop=off slam_tilt_stop=watch slam_tilt_stop=stop \
          slam_tof_read=off slam_tof_read=on slam_tof_hz=1 slam_tof_hz=15 slam_tof_dev=/dev/i2c-1 slam_tof_dev=/dev/i2c-tof \
          slam_require_imu=off slam_require_imu=on slam_imu_window_ms=200 slam_imu_window_ms=10000 slam_bus_join_ms=500 slam_bus_join_ms=15000 slam_tof_flip_cols=0 slam_tof_flip_rows=1 \
          slam_start_strip=declare slam_start_strip=seen slam_start_creep=off slam_start_creep=on; do
  printf '%s\n' "${kv%%=*} = ${kv#*=}" > "$t/ok.conf"
  PATH="$t/bin:$PATH" ROVER_CONF="$t/ok.conf" ./pi/rover snap >/dev/null 2>&1 || { echo "FAIL: $kv should load"; exit 1; }
done
echo "pi/rover arguments and settings: ok"
