// Settings shared by the rover's Pi programs, read from /etc/rover.conf (pi/rover.conf is the
// installed copy's source); $ROVER_CONF names another file.
#ifndef ROVER_CONF_HPP
#define ROVER_CONF_HPP

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <string>

namespace rover_conf {

using Conf = std::map<std::string, std::string>;

inline Conf defaults() {
  return {{"camera_rotation", "0"},  // the camera tools take 0 or 180
          {"snap_width", "1296"},
          {"snap_height", "972"},
          {"snap_warmup_ms", "500"},
          {"stream_width", "648"},
          {"stream_height", "486"},
          {"stream_fps", "15"},
          {"stream_port", "8080"},
          {"stream_capture_times", "1"},  // 1: frames carry their capture time (rovercam), 0: they do not
          {"stream_ring_s", "180"},       // rovercam keeps this many seconds of frames (at stream_fps) for ?from= readers, 1..600
          {"stream_ring_mib", "96"},      // and at most this many MiB of them, 9..96 (a frame is at most 8 MiB)
          {"drive_trim", "auto"},  // roverd: tenths of a percent, -300..300, or auto: the real rover's (roverd::ROVER_DRIVE_TRIM), 0 under --simulated
          // roverslam. The three text settings are the only ones that are not whole numbers.
          {"slam_stream_url", ""},          // "" = http://127.0.0.1:<stream_port>/mast.mjpg
          {"slam_imu_dev", "/dev/i2c-3"},   // the IMU's I2C device: its own software bus on GPIO4 and GPIO17 (pi/board-imu.sh, #43)
          {"slam_imu_poll_ms", "4"},        // how often the reader polls the hub, ms; never above the report interval (a software bus busy-waits per bit; 10 was tried on the rover on 2026-12-07: little saved; hub resets at motor starts happened at 10 and at 4)
          {"slam_imu_addr", "75"},          // its address, decimal (75 = 0x4B)
          {"slam_imu_hz", "100"},           // game rotation vector, gyroscope and accelerometer rate; 0 = no IMU
          {"slam_record_dir", "/var/lib/rover/recordings"},  // each exploring run (a MapCommand's, or --explore's) records to a new directory
                                            // named by the UTC time, under this one (pi/slam/run_recording.hpp; deploy makes it); "" (written
                                            // `slam_record_dir =`) records only on --record. Like the maps' directory: the default is here, so
                                            // a rover whose /etc/rover.conf is older than this setting records too
          {"slam_record_keep_mb", "4000"},  // before a run's recording opens, the oldest run directories there are removed until they total under this
          // roverslam's front end (rover-bot#42). The camera's height and tilt are NOT measured yet
          // (rover-bot#39): the defaults are placeholders, and slam_cam_calibrated = 0 says so in every
          // output that depends on them. Set it to 1 only with numbers from a calibration.
          {"slam_cam_focal_px", "632"},      // focal length in pixels at stream_width (the board sweep, provisional)
          {"slam_cam_height_mm", "119"},     // the lens's height above the floor: the new pan head, by the owner's ruler with the head fitted (118.5 mm, 2026-12-14; the design said 114)
          {"slam_cam_tilt_decideg", "0"},    // its pitch down from level, tenths of a degree, may be negative (about level)
          {"slam_cam_roll_decideg", "0"},    // its roll about the optical axis, tenths of a degree, positive: image's right side down
                                             // (station matching's estimate, docs/2026-12-06-station-matching.md; not used by the floor fit)
          {"slam_cam_calibrated", "0"},      // 1 when the two above are measured
          {"slam_corner_min_eig_milli", "0"},        // the front end's corner threshold (min-eigenvalue of the 3 x 3 gradient tensor, thousandths) for the far band and,
                                                     // on the level model, the floor's: 0 = the front end's own (5.0). rover-bot#226: a setting, so that the twin may say its own
          {"slam_floor_corner_min_eig_milli", "0"},  // the floor band's: 0 = the front end's own (0.3 on the pan-mounted camera, the far band's on the level model)
          {"slam_twin_floor_scale_permille", "1000"},  // the twin's profile only (slam_odom_profile = twin; the rover never sets it): the factor on its floor fit
          {"slam_drive_scale", "off"},       // "on": each straight drive's own camera speed (pi/slam/drive_scale.hpp) is the forward measurement on the frames
                                             // whose fit the filter did not use; "off": the filter as it was (docs/2026-12-12-drive-scale.md)
          {"slam_floor_scale_permille", "1150"},  // an overall factor on the floor fit's metres, in thousandths (1000 = none): the real rover's
                                                  // with the measured camera (slam_cam_mount = pan), fitted to the taped drives of 2026-12-07,
                                                  // +-100 (docs/2026-12-09-measured-camera-adopted.md; the front end alone reads the tape at 0.98,
                                                  // the rest is the filter's). The level model needs about 2100 (docs/2026-12-07-floor-tracking-
                                                  // carpet.md). Ignored by the twin profile
          // The camera on a head with a tilted pan axis (pi/slam/pan_mount.hpp, docs/2026-12-07-measured-camera.md). "pan" (the real rover's):
          // the camera's pitch and roll are those of the mount below at the head's pan angle, in the floor fit (the gyro's pitch and roll
          // turned into the camera's frame at the pan), the far field's turn and the floor follower (the three keys above, slam_cam_height_mm
          // included, are then not used by them). "level": the model of the three keys above (what the real rover used until the mount was
          // measured). The twin's camera is level whatever this says (its profile). The numbers are the fit to the 2026-12-06 recordings
          // (about 0.4 to 0.5 degree uncertain in truth). Angles in tenths of a degree, pitch positive down.
          {"slam_cam_mount", "pan"},
          // The defaults are the new pan head's DESIGN (docs/pan-head.md, rover-bot#226): level, the lens 27 mm ahead of the axis and 119 mm up; the
          // calibration after fitting replaces them. The old mast's measured values (axis -20/-2, camera -27/23, lens 50 mm, 165 mm) are in
          // pi/mounts/mast-2026-12-06.conf, which the replay tools use for a recording made before the change.
          {"slam_mount_axis_pitch_decideg", "0"},     // the head's pan axis against the body, pitch down
          {"slam_mount_axis_roll_decideg", "0"},      // roll, positive: the right side down
          {"slam_mount_pitch_decideg", "0"},          // the camera against the head, pitch down (negative: up)
          {"slam_mount_roll_decideg", "0"},           // its roll
          {"slam_mount_gain_permille", "1016"},       // degrees the camera turns per 1000 degrees of State's pan
          {"slam_mount_lens_ahead_mm", "27"},         // the lens ahead of the pan axis, along the pan direction (the head's design: docs/pan-head.md)
          {"slam_mount_height_mm", "119"},            // the pan axis's pivot above the floor (the lens's height: the head's design)
          // The VL53L8CX beside the camera on the head (pi/slam/tof_geometry.hpp TofMount; docs/pan-head.md): ahead of the pan axis and to its left,
          // at the lens's height unless slam_tof_height_mm says otherwise (0: the lens's, slam_mount_height_mm in the pan mount, else slam_cam_height_mm).
          {"slam_tof_ahead_mm", "23"},                // the sensor's face ahead of the pan axis (design 23.2)
          {"slam_tof_left_mm", "21"},                 // to the left of the pan axis (design 20.8)
          {"slam_tof_height_mm", "0"},                // 0: the lens's height
          // The sensor's orientation on this mount, applied to every frame as it enters roverslam (slam_app.hpp push_tof; rover-bot#240 gap 3). The bench of
          // 2026-12-15 (#143) measured the new head's sensor mirrored left to right: columns flipped, rows not. The twin's own frames are already the scene's
          // and are never flipped (roverslam says so when --sim-tof is on).
          {"slam_tof_flip_cols", "1"},                // 0 or 1
          {"slam_tof_flip_rows", "0"},                // 0 or 1
          // roverslam reading the VL53L8CX itself (pi/slam/tof_read_loop.hpp, rover-bot#228, docs/2026-12-15-tof-in-roverslam.md): its frames go to
          // the record (the console shows them) and, with slam_range_sensor = tof, to the map. off until the owner turns it on at the bench.
          // A sensor is used, and shown, only while it is there and working (rover-bot#240, docs/2026-12-15-sensor-presence.md). The IMU is "there" while a
          // valid report came within slam_imu_window_ms. With the IMU configured and silent a run goes ahead in a declared no-gyro mode, unless
          // slam_require_imu = on, which refuses it. slam_bus_join_ms: how long a stop waits for a thread stuck on the I2C bus before leaving it.
          {"slam_require_imu", "off"},                // off | on
          {"slam_imu_window_ms", "1500"},             // 200 to 10000
          {"slam_bus_join_ms", "4000"},               // 500 to 15000: well inside the service's 30 s stop timeout
          {"slam_tof_read", "off"},                   // off | on
          {"slam_tof_dev", "/dev/i2c-3"},             // the sensor's I2C device: the IMU's software bus (docs/2026-12-09-tof-pi-side.md), at 0x29
          {"slam_tof_hz", "5"},                       // the ranging frequency at 8x8, 1 to 15: 5 is the rate the bench proved beside the IMU (#143)
          {"slam_gyro_sign", "1"},           // 1 or -1: the gyro's z rate times this is a turn to the left
          {"slam_pan_sign", "1"},            // 1 or -1: a rising pan angle times this is a turn of the head to the left
          {"slam_gyro_gap_ms", "50"},        // no gyro integration across a gap between samples longer than this
          {"slam_pan_lag_ms", "48"},         // the image shows a pan angle this long after State reported it (the camera's time against the bus's); may be negative. 44 (one sweep, stand), 50 to 52 (floor-03's 15 sweeps): 48
          {"slam_pan_tau_ms", "0"},          // the head trails its command by a first-order lag of this time constant, on top of slam_pan_lag_ms (keyframes' pan; 0: it does not; the real head, a delay of 44 to 52 ms; the twin's, 200)
          {"slam_cv_threads", "2"},          // OpenCV's threads (0 = the calling thread alone), at most 4
          // roverslam's odometry filter (pi/slam/odometry.hpp). The geometry is nominal, not measured on the rover.
          {"slam_wheel_lag_ms", "44"},       // the PWM that State reports at t acts at t + this (the pan's measured lag, 2026-12-06); 0..500
          {"slam_track_mm", "180"},          // the wheels' separation
          {"slam_cam_ahead_mm", "107"},      // the camera ahead of the wheels' axle, head straight: the pan axis 80 mm + the lens 27 mm ahead of it (the old mast: 130)
          {"slam_wheel_gain_milli", "115"},  // the left wheel's gain on this floor, m/s per volt in thousandths: the filter's prior and the centre of its band (the carpet's: the five taped drives of 2026-12-07, left 0.115 and right 0.101 read them to within chi-square 8, docs/2026-12-07-false-stuck.md); the twin profile keeps its own
          {"slam_wheel_gain_right_permille", "880"},  // the right wheel's prior against the left's, in thousandths (the right motor drags: 0.86 fitted, 0.68 to 0.77 learned; 1000 = equal)
          {"slam_wheel_gain_band_permille", "1450"},  // the learned gains stay within this factor (in thousandths; 1000 = pinned) of that gain, either way
          {"slam_imu_rest_mrads", "8"},      // the IMU's rest witness (docs/2026-12-07-imu-motion-witness.md): the gyro's 1.5 to 6 Hz band rms, in mrad/s, under which the body is "quiet" while the wheels are driven (creep 14 to 120, stall 2 to 3); 0 = the witness is off
          {"slam_imu_rest_quiet_ms", "1000"},  // quiet for this long, with the wheels driven for at least 1.5 s, raises STUCK without the camera's say
          {"slam_odom_profile", "rover"},    // "rover": the real rover's motor and head response (measured on its carpet), "twin": the simulated twin's
          // roverslam's saved maps, stations and keyframes (docs/slam.md, "Keeping the map")
          {"slam_maps_dir", "/var/lib/rover/maps"},  // the saved maps (deploy makes it); an empty --maps-dir saves nothing
          {"slam_http_port", "8081"},        // the keyframes' JPEGs over HTTP (GET /keyframes/<id>.jpg); 0 = off
          {"slam_keyframe_host", ""},        // the host in each keyframe's URL; "" = <this machine's name>.local
          {"slam_map_start", "verified"},    // "verified": go on with the newest cleanly saved map when the first frame at rest agrees with the saved one, else a new map; "new": every start is a new map; "continue": always go on with it (it asserts the rover was not moved)
          // roverslam's explorer: the rectangles the rover must not drive over (pi/slam/off_limits.hpp), fenced before a run. Metres in
          // the map frame, each "x0,y0,x1,y1", ";" between them (the command line's --off-limits overrides); "" = none.
          {"slam_off_limits", ""},
          // What stops the explorer (rover-bot#123): "sonar" (the ultrasonic sensor), "none" (no range sensor: the camera is it,
          // pi/slam/camera_stop.hpp; roverslam then turns the camera's floor on and uses the measured camera, slam_cam_mount = pan) or
          // "auto" (the default: follow the profile, range_sensor_is_none() below: the real rover has no sonar since 2026-12-07, so none).
          {"slam_range_sensor", "auto"},
          // The close approach and the body (rover-bot#123, docs/2026-12-09-close-approach.md), on the camera-only rover:
          //   slam_camera_stop      "near": drive on floor the camera certified earlier until the body's front is slam_rest_gap_mm from the
          //                         nearest remembered foot (less the run-on); "far": the old stop, 0.62 m from the lens plus the run-on (for comparison)
          //   slam_rest_gap_mm      where the rover comes to REST from the object, 0 to 100 (the owner's limit: never more than 10 cm; refused above)
          //   slam_body_half_mm     the body's widest half-width: 83 is the owner's tape measure of 2026-12-09 (6.5 in = 165 mm wide), rounded up. The planner's
          //                         clearance and the stop's corridor are this plus slam_body_margin_mm. The twin's chassis is 100: set it for twin runs
          //   slam_body_margin_mm   the margin on each side of it: 17, so that half + margin is 100 mm, exactly two of the map's 5 cm cells (a larger one needs a path
          //                         cell three cells from the wall, and a gap under 0.30 m between wall cells is then never driven)
          //   slam_body_front_mm    the body's front ahead of the axle: 100 here, the repo's figure (the twin's chassis radius); the real rover's
          //                         shipped pi/rover.conf says 95 (the owner's tape, 2026-12-10: 3.75 in)
          //   slam_floor_seam      "observe": a seam (the floor changes kind at a straight line on the floor plane: docs/2026-12-10-floor-seam.md) is looked
          //                         for and logged, nothing else changes. "cross" turns on the CREEPING PROBE (seam_probe.hpp): a leg stopped by a wide floor end
          //                         that floor model v2 calls "unknown, floor-like" (3 frames in a row; never under v1) creeps 0.4 m onto it at 5 cm/s, watching for contact. It ASSUMES NO DROP CAN BE
          //                         REACHED (the owner's statement for this house; a camera cannot check it). "off": not looked for.
          {"slam_floor_seam", "observe"},
          //   slam_start_strip     what the camera-only rover takes for floor in the blind strip ahead of the lens before it has moved (pi/slam/floor_layer.hpp
          //                         declare_strip, docs/2026-12-27-thin-posts.md). "declare": the strip straight up to each piece of floor the picture shows
          //                         beyond it, whatever stands in it. "seen": only what the picture looked over at floor, and the first 0.25 m round the start.
          {"slam_start_strip", "declare"},
          //   slam_start_creep     "on": with slam_start_strip = seen, a run on a new map that has given up every frontier without leaving the start creeps
          //                         0.2 m (5 cm/s asked) over ground the camera has not seen, at most three times, every stop acting (pi/slam/start_creep.hpp,
          //                         docs/2026-12-28-creep-first-leg.md). It ASSUMES NO DROP CAN BE REACHED, as slam_floor_seam = cross does. "off": never.
          {"slam_start_creep", "off"},
          //   slam_start_learn     what the camera-only rover learns as floor at the start (pi/slam/floor_start.hpp, docs/2026-12-28-start-leg-batch.md). "patch": all of
          //                         the picture's nearest part. "floor": that without what stands up in it (a chair leg), which would be floor for good.
          {"slam_start_learn", "floor"},
          // The tilt backstop (rover-bot#123, docs/2026-12-11-tilt-stop.md, pi/slam/tilt_watch.hpp): the IMU says the body has left level by over 6 degrees
          // for 0.2 s (climbing onto, or levered by, something the camera did not see). "stop": the explorer stops at once, backs off, marks the cell
          // ahead as found by contact and counts it, in every leg (exploring and going home); "watch": the pose says TILTED and the log says so, the
          // explorer does not act; "off": nothing (the unit does not run). While a person drives it never acts, whatever this says.
          {"slam_tilt_stop", "stop"},
          {"slam_camera_stop", "near"},
          // The camera's floor model (rover-bot#123, docs/2026-12-11-floor-model.md): "v1" as it was (brightness, chroma and texture against the prototypes);
          // "v2" adds the white balance shift (the picture's grey estimate against the one the prototypes were learned in) and the soft state, "unknown, floor-like",
          // a flag on foot bands that a creep-and-learn probe reads. The stops, the map and the range treat a soft band as the foot it is.
          {"slam_floor_model", "v1"},
          {"slam_rest_gap_mm", "80"},
          {"slam_body_half_mm", "83"},
          {"slam_body_margin_mm", "17"},
          {"slam_body_front_mm", "100"},
          // What the camera believes it sees, for the console's overlay (rover-bot#123, robo-control#125, docs/slam.md "Camera"): robo-control's CameraView on
          // robot/<id>/map/camera_view, about slam_camera_view_hz (1 to 10) a second and at every stop decision, about 650 bytes; "off" publishes none.
          {"slam_camera_view", "on"},
          {"slam_camera_view_hz", "4"},
          // The home marker (docs/2026-12-09-home-fix.md): the yellow triangle at the origin of a map begun at home. Three values: "off" (no
          // detector; a NEW map has no home), "watch" (a NEW map is a home map; the detector runs, finds agree and are gated, every find and every
          // fix that WOULD be applied is recorded, nothing is applied) and "fix" (as watch, and the fix is applied when the rover stands). "auto" (the
          // code's default: `make deploy` never overwrites /etc/rover.conf, so nothing has to be edited there) is fix on the real rover and off on
          // the twin and on simulated sensors, whose world has no triangle. A saved map keeps what it was made with.
          {"slam_home_marker", "auto"},
          // The landmark corrector (rover-bot#45, docs/2026-12-10-landmark-matching-real.md): "off", "shadow" (it runs on every station, writes
          // corrections.csv and its counters to the run's record, and applies NOTHING), "on" (applied: the map's poses move) or "auto" (shadow on the real
          // rover, off on the twin and on simulated sensors). With the home marker on, the sighting is an anchor of the same graph: the two never jump
          // the frame separately. roverslam's --corrections (on), --no-corrections (off) and --corrections-mode override.
          {"slam_corrections", "auto"},
          // What an applied correction does to the map already drawn (docs/2026-12-15-reanchor-redraw.md): "reanchor" (what was drawn between two stations
          // moves with them: the occupancy grid and the camera's layer, epoch by epoch, mapper.hpp reanchor), "sweeps" (the grid is drawn again from the
          // stations' sonar sweeps only; nothing with no range sensor) or "none" (only the map frame moves). Nothing with slam_corrections off or shadow.
          {"slam_corrections_redraw", "reanchor"},
          {"slam_home_rate_decihz", "30"},      // the detector's frames a second, in tenths: 30 = 3 a second (never more; fewer when it is slow or the pipeline is late)
          {"slam_home_finds", "4"},             // N: sharp finds that must agree for a fix
          {"slam_home_window_ms", "1500"},      // T: within this long
          {"slam_home_point_finds", "3"},       // K: finds that read the point direction, agreeing, for the fix to carry a heading
          {"slam_home_gate_cap_mm", "2000"},    // no fix moves the pose by more than this, whatever the filter's uncertainty (the lab is small)
          {"slam_home_guard_base_mm", "0"},      // the fix guard: refuse a fix larger than base + per_m * (metres driven since the last fix); 0 and 0 = off
          {"slam_home_guard_per_m_mm", "0"},    // (docs/2026-12-12-home-fix-guard.md; the gate above stays)
          {"slam_home_size_prior_mm", "0"},     // how hard the detector's fit leans to the triangle's nominal size (HomeMarkerParams::scale_prior_m; 0 = off)
          {"slam_home_max_speed_mmps", "100"},  // a frame is sharp enough for a find under this speed ...
          {"slam_home_max_turn_dps", "20"},     // ... and this turn rate
          // Mapping while a person drives (rover-bot#46, docs/2026-12-10-mapping-while-driven.md): with no run on, a single-view keyframe is kept and
          // announced at each stop of about a second where the view is new, and on the move every slam_view_d_mm of travel, or slam_view_deg of
          // turn or head pan, never two within slam_view_gap_ms, only from a sharp frame (the home marker's speed and turn limits). Needs keyframes.
          {"slam_view_keyframes", "1"},         // 0 = off: keyframes only at stations
          {"slam_view_d_mm", "500"},
          {"slam_view_deg", "30"},
          {"slam_view_gap_ms", "2000"},
          // Where next, and who says (rover-bot#148, docs/2026-12-09-explore-director-rover.md). slam_explore_director: "onboard" (the rover's own rule) or
          // "external" (a run started from this setting, with --explore, offers its frontiers to robo-control's explore director and stands up to
          // slam_director_wait_ms, the first decision of a run slam_director_first_wait_ms, for its choice; a run started by a console's
          // MapCommand takes the command's own choice of director). slam_explore_rank: "nearest" (the own rule: the cheapest way) or "gain"
          // (the cost less slam_gain_weight_permille/1000 m per m2 of the unseen floor a look from the frontier's place would show, within
          // slam_gain_range_mm: the camera's certifying range). slam_offer_max: the most candidates in an offer (the nearest by way and the largest).
          {"slam_explore_director", "onboard"},
          {"slam_explore_rank", "nearest"},
          {"slam_director_wait_ms", "8000"},
          {"slam_director_first_wait_ms", "12000"},
          {"slam_offer_max", "12"},
          {"slam_gain_range_mm", "750"},
          {"slam_gain_weight_permille", "1500"},
          // Go home (rover-bot#149, docs/2026-12-10-go-home.md). slam_explore_return_home: 1 = an exploring run that ends in order (time limit, distance limit,
          // explored, give-up; never after stuck, hit, lost or a Stop) goes home before it reports its end (up to slam_home_return_s more seconds), and
          // the run's record carries how far from the triangle it believes it parked. slam_home_stage_mm: the staging pose is this far from the
          // triangle, facing its point (0: the middle of the detector's window for the mount, 850 on the old mast and 620 on the new head; or 300 to 1000); slam_home_near_mm: within this of where the map says the marker is, the rover stands once and looks;
          // slam_home_search_pivots / slam_home_search_s: the search's bounds (pivots of 45 degrees after the first look, each look standing 2.5 s; seconds per search, at the rover's own place and again at the staging pose).
          {"slam_explore_return_home", "0"},
          // The match look (rover-bot#45, docs/2026-12-21-station-overlap.md): 1 = after a station's sweep, when an earlier station within 0.8 m looked
          // another way (their keyframes over 15 degrees apart), the rover turns to that station's heading and sweeps again, so the corrector can match
          // the two. After a look, two ordinary stations before the next (at most one look in three stations). 0 (the default) = off: the run is as without it.
          {"slam_explore_match_look", "0"},
          // The explore box of a run that is asked for none (rover-bot#193): "none" (the default) = no box, the run covers the whole map; or
          // "x0,y0,x1,y1" (metres, the map frame, each side 1 to 10 m, as --explore-box), the box such a run gets, widened to hold the robot and
          // the known map, each with slam_explore_box_margin_mm (rover-bot#148; 500 to 10000 mm). A run that is given a box keeps it exactly.
          {"slam_explore_box", "none"},
          {"slam_explore_box_margin_mm", "3000"},
          {"slam_home_return_s", "180"},
          {"slam_home_stage_mm", "0"},  // 0 = follow the mount (mount_geometry.hpp: 850 on the old mast, 620 on the new head); 300 to 1000 = this, whatever the mount
          {"slam_home_near_mm", "2000"},
          {"slam_home_search_pivots", "7"},
          {"slam_home_search_s", "120"},
          // slam_home_retrace: 1 = Go home follows the path the rover drove, backwards (docs/2026-12-12-go-home-retrace.md); 0 = the planner over the map's free cells only.
          {"slam_home_retrace", "1"},
          // The twin's profile only (slam_odom_profile = twin; ignored otherwise): in a go-home run every camera frame taken farther than this from the map's origin
          // is answered "model does not describe the floor", a stand-in for a floor the model cannot describe (rover-bot#149). 0 = off.
          {"slam_twin_nofloor_beyond_mm", "0"}};
}

// The home marker's mode for a NEW map, and why (the start-up line says it): "off", "watch" or "fix". `setting` is slam_home_marker ("auto", "off",
// "watch" or "fix"), `flag` what --home-marker said ("" when not given): an explicit one wins. "auto" is fix for the real rover and off for the twin
// (slam_odom_profile = twin) and simulated sensors, whose world has no yellow triangle.
inline std::string home_marker_mode(const std::string& setting, const std::string& flag, bool twin_profile, bool sim_sensors, std::string* why) {
  auto say = [&](const char* s) {
    if (why != nullptr) *why = s;
  };
  if (!flag.empty()) {
    say("--home-marker");
    return flag;
  }
  if (setting == "off" || setting == "watch" || setting == "fix") {
    say("slam_home_marker");
    return setting;
  }
  if (twin_profile || sim_sensors) {
    say("the default on the twin and on simulated sensors: its world has no yellow triangle");
    return "off";
  }
  say("the default on the real rover: its maps begin at home, on the yellow triangle");
  return "fix";
}

// The landmark corrector's mode, and why: "off", "shadow" or "on". `setting` is slam_corrections ("auto", "off", "shadow", "on"), `flag` what
// --corrections-mode (or --corrections as "on", --no-corrections as "off") said ("" when not given): an explicit one wins. "auto" is shadow on the
// real rover (the evidence of docs/2026-12-10-landmark-matching-real.md is not yet enough to APPLY corrections) and off on the twin and simulated sensors.
inline std::string corrections_mode(const std::string& setting, const std::string& flag, bool twin_profile, bool sim_sensors, std::string* why) {
  auto say = [&](const char* s) {
    if (why != nullptr) *why = s;
  };
  if (!flag.empty()) {
    say("the command line");
    return flag;
  }
  if (setting == "off" || setting == "shadow" || setting == "on") {
    say("slam_corrections");
    return setting;
  }
  if (twin_profile || sim_sensors) {
    say("the default on the twin and on simulated sensors: nothing to compare against, and the run is as it was");
    return "off";
  }
  say("the default on the real rover: it matches and records what it would correct, and applies nothing");
  return "shadow";
}

// Whether roverslam runs with no range sensor, and why (the start-up line says it). `setting` is slam_range_sensor ("sonar", "none" or "auto"),
// `flag` what --range-sensor said ("" when it was not given): an explicit setting or flag always wins. "auto" follows the profile: the REAL rover
// (slam_odom_profile = rover, real sensors) has had no range sensor since the Ping))) burned on 2026-12-07 (the owner's decision: the camera
// alone; a VL53L8CX time-of-flight sensor only if the camera proves not enough, rover-bot#123), so it is "none" there, and nothing has to be
// edited on a rover whose /etc/rover.conf `make deploy` never overwrites. The twin (slam_odom_profile = twin) and any run on simulated sensors
// (--sim-sensors: the twin's, and the rehearsals') keep the sonar, which the twin simulates: every twin test is as it was.
inline bool range_sensor_is_none(const std::string& setting, const std::string& flag, bool twin_profile, bool sim_sensors, std::string* why) {
  auto say = [&](const char* s) {
    if (why != nullptr) *why = s;
  };
  if (!flag.empty()) {
    say("--range-sensor");
    return flag == "none" || flag == "tof";  // (tof: the camera's floor stays on beside the time-of-flight sensor, range_sensor_is_tof() below)
  }
  if (setting == "none" || setting == "sonar" || setting == "tof") {
    say("slam_range_sensor");
    return setting != "sonar";
  }
  if (twin_profile || sim_sensors) {
    say("the default on the twin and on simulated sensors: the sonar is simulated");
    return false;
  }
  say("the default on the real rover: its sonar burned on 2026-12-07, the camera is the range sensor");
  return true;
}

// slam_explore_box (rover-bot#193): the default explore box of a run that is asked for none. "none" (the default): no box, the run covers the
// whole map. Otherwise "x0,y0,x1,y1" in metres in the map frame (the same text as --explore-box: each side 1 to 10 m, no number past 50 m),
// which is then widened by slam_explore_box_margin_mm as before. Returns 0 when the text is neither, 1 for "none", 2 for a box (written to b).
inline int explore_box_setting(const std::string& s, double b[4]) {
  if (s == "none") return 1;
  const char* p = s.c_str();
  char* end = nullptr;
  double v[4];
  for (int k = 0; k < 4; ++k) {
    v[k] = std::strtod(p, &end);
    if (end == p || (k < 3 && *end != ',') || (k == 3 && *end != '\0') || !(std::fabs(v[k]) <= 50)) return 0;
    p = end + 1;
  }
  if (!(v[2] - v[0] >= 1.0 && v[3] - v[1] >= 1.0 && v[2] - v[0] <= 10.0 && v[3] - v[1] <= 10.0)) return 0;
  for (int k = 0; k < 4; ++k) b[k] = v[k];
  return 2;
}

// Whether roverslam runs with the time-of-flight sensor (rover-bot#143, docs/2026-12-09-tof-slam-side.md) beside the camera: an explicit flag or
// setting "tof" says so; "auto" says so when the sensor's reader reports a source (`source_present`: the twin's --sim-tof file); "none" and
// "sonar" say no. The real rover's default stays the camera alone until the part is fitted and proven. Its own reader (slam_tof_read = on) is
// not a source here: reading the sensor is for seeing it in the console, using it for the map and the stop is this setting (rover-bot#228).
inline bool range_sensor_is_tof(const std::string& setting, const std::string& flag, bool source_present) {
  if (!flag.empty()) return flag == "tof";
  if (setting == "tof") return true;
  return setting == "auto" && source_present;
}

// Settings that may be negative.
inline bool is_signed_key(const std::string& key) {
  return key == "drive_trim" || key == "slam_cam_tilt_decideg" || key == "slam_cam_roll_decideg" || key == "slam_gyro_sign" || key == "slam_pan_sign" ||
         key == "slam_pan_lag_ms" || key == "slam_mount_axis_pitch_decideg" || key == "slam_mount_axis_roll_decideg" ||
         key == "slam_mount_pitch_decideg" || key == "slam_mount_roll_decideg" || key == "slam_tof_left_mm";
}

// The settings that are where the camera and the sensor stand on the rover (a recording says them in its meta.txt as "mount_<key>=<value>", and the
// replay tools read a recording with its own: pi/slam/recording_mount.hpp). slam_cam_ahead_mm is here because the camera's place along the body is
// the pan axis's plus the lens's.
inline const char* const* mount_keys(std::size_t* n) {
  static const char* const k[] = {"slam_cam_mount", "slam_cam_height_mm", "slam_cam_tilt_decideg", "slam_cam_roll_decideg", "slam_mount_axis_pitch_decideg",
                                  "slam_mount_axis_roll_decideg", "slam_mount_pitch_decideg", "slam_mount_roll_decideg", "slam_mount_gain_permille",
                                  "slam_mount_lens_ahead_mm", "slam_mount_height_mm", "slam_cam_ahead_mm", "slam_tof_ahead_mm", "slam_tof_left_mm",
                                  "slam_tof_height_mm"};
  *n = sizeof k / sizeof k[0];
  return k;
}

// The old mast's settings (to 2026-12-12), the same keys, as they were: a recording with no mount lines was made with these. The file
// pi/mounts/mast-2026-12-06.conf says the same, and a test holds the two together.
inline const char* const* old_mast_values() {
  static const char* const v[] = {"pan", "165", "0", "0", "-20", "-2", "-27", "23", "1016", "50", "165", "130", "55", "0", "165"};
  return v;
}

// Settings whose value is text (no whole-number check, no '#', not empty unless the default is).
inline bool is_text_key(const std::string& key) {
  return key == "slam_stream_url" || key == "slam_imu_dev" || key == "slam_record_dir" || key == "slam_odom_profile" || key == "slam_maps_dir" ||
         key == "slam_keyframe_host" || key == "slam_map_start" || key == "slam_cam_mount" || key == "slam_off_limits" ||
         key == "slam_range_sensor" || key == "slam_camera_stop" || key == "slam_floor_model" || key == "slam_camera_view" || key == "slam_floor_seam" || key == "slam_start_strip" || key == "slam_start_creep" || key == "slam_start_learn" || key == "slam_tilt_stop" ||
         key == "slam_home_marker" || key == "slam_corrections" || key == "slam_corrections_redraw" || key == "slam_explore_director" ||
         key == "slam_explore_rank" || key == "slam_explore_box" || key == "slam_tof_read" || key == "slam_tof_dev" || key == "slam_require_imu" ||
         key == "slam_drive_scale";
}

inline std::string trim(const std::string& s) {
  const char* ws = " \t\r";
  size_t a = s.find_first_not_of(ws);
  if (a == std::string::npos) return "";
  return s.substr(a, s.find_last_not_of(ws) - a + 1);
}

// Lines of "key = value"; '#' starts a comment. A missing file leaves the defaults. An unknown
// key or a bad value is an error: a typo must not pass for a setting.
inline Conf read(const char* prog) {
  Conf conf = defaults();
  const char* env = getenv("ROVER_CONF");
  const std::string path = env && *env ? env : "/etc/rover.conf";
  std::ifstream in(path);
  if (!in) {
    if (env && *env) {
      perror(path.c_str());
      exit(1);
    }
    return conf;
  }
  std::string line;
  for (int n = 1; std::getline(in, line); n++) {
    line = trim(line.substr(0, line.find('#')));
    if (line.empty()) continue;
    size_t eq = line.find('=');
    std::string key = trim(line.substr(0, eq));
    std::string val = eq == std::string::npos ? "" : trim(line.substr(eq + 1));
    const std::string digits = is_signed_key(key) && !val.empty() && val[0] == '-' ? val.substr(1) : val;
    bool ok = conf.count(key) && !digits.empty() && val.size() <= 5 &&
              digits.find_first_not_of("0123456789") == std::string::npos;
    if (conf.count(key) && is_text_key(key)) ok = (!val.empty() || key == "slam_record_dir") && val.size() <= 200;
    // slam_off_limits is the one text setting that may be written empty (none), and a list of rectangles (at most 64 of four numbers:
    // under 3000 characters), so longer than the others. Its form is not read here: roverslam alone uses it, and says what is wrong.
    if (conf.count(key) && key == "slam_off_limits") ok = val.size() <= 4096;
    // drive_trim is a whole number or "auto" (what a missing key means: roverd's resolve_drive_trim).
    const bool trim_auto = key == "drive_trim" && val == "auto";
    if (trim_auto) ok = true;
    if (ok && key == "slam_odom_profile") ok = val == "rover" || val == "twin";
    if (ok && key == "slam_imu_addr") ok = std::stoi(val) >= 8 && std::stoi(val) <= 119 && std::stoi(val) != 104;
    if (ok && key == "slam_imu_hz") ok = std::stoi(val) <= 1000;
    if (ok && key == "slam_imu_poll_ms") ok = std::stoi(val) >= 1 && std::stoi(val) <= 50;
    if (ok && key == "camera_rotation") ok = val == "0" || val == "180";
    if (ok && key == "stream_ring_s") ok = std::stoi(val) >= 1 && std::stoi(val) <= 600;
    if (ok && key == "stream_ring_mib") ok = std::stoi(val) >= 9 && std::stoi(val) <= 96;
    if (ok && key == "drive_trim" && !trim_auto) ok = std::abs(std::stoi(val)) <= 300;
    if (ok && key == "slam_cam_focal_px") ok = std::stoi(val) >= 100 && std::stoi(val) <= 2000;
    if (ok && key == "slam_cam_height_mm") ok = std::stoi(val) >= 50 && std::stoi(val) <= 2000;
    if (ok && key == "slam_cam_tilt_decideg") ok = std::abs(std::stoi(val)) <= 600;
    if (ok && key == "slam_cam_roll_decideg") ok = std::abs(std::stoi(val)) <= 300;
    if (ok && key == "slam_floor_scale_permille") ok = std::stoi(val) >= 300 && std::stoi(val) <= 3000;
    if (ok && key == "slam_twin_floor_scale_permille") ok = std::stoi(val) >= 300 && std::stoi(val) <= 3000;
    if (ok && (key == "slam_corner_min_eig_milli" || key == "slam_floor_corner_min_eig_milli")) ok = std::stoi(val) >= 0 && std::stoi(val) <= 50000;
    if (ok && key == "slam_cam_calibrated") ok = val == "0" || val == "1";
    if (ok && key == "slam_cam_mount") ok = val == "level" || val == "pan";
    if (ok && key == "slam_range_sensor") ok = val == "sonar" || val == "none" || val == "tof" || val == "auto";
    if (ok && key == "slam_camera_stop") ok = val == "near" || val == "far";
    if (ok && key == "slam_floor_model") ok = val == "v1" || val == "v2";
    if (ok && key == "slam_floor_seam") ok = val == "off" || val == "observe" || val == "cross";
    if (ok && key == "slam_start_strip") ok = val == "declare" || val == "seen";
    if (ok && key == "slam_start_creep") ok = val == "off" || val == "on";
    if (ok && key == "slam_start_learn") ok = val == "patch" || val == "floor";
    if (ok && key == "slam_tilt_stop") ok = val == "off" || val == "watch" || val == "stop";
    if (ok && key == "slam_rest_gap_mm") ok = std::stoi(val) <= 100;  // the owner's limit: at rest no more than 10 cm from the object
    if (ok && key == "slam_body_half_mm") ok = std::stoi(val) >= 30 && std::stoi(val) <= 300;
    if (ok && key == "slam_body_margin_mm") ok = std::stoi(val) <= 150;
    if (ok && key == "slam_body_front_mm") ok = std::stoi(val) >= 30 && std::stoi(val) <= 300;
    if (ok && key == "slam_camera_view") ok = val == "on" || val == "off";
    if (ok && key == "slam_tof_read") ok = val == "on" || val == "off";
    if (ok && key == "slam_require_imu") ok = val == "on" || val == "off";
    if (ok && (key == "slam_tof_flip_cols" || key == "slam_tof_flip_rows")) ok = val == "0" || val == "1";
    if (ok && key == "slam_imu_window_ms") ok = std::stoi(val) >= 200 && std::stoi(val) <= 10000;
    if (ok && key == "slam_bus_join_ms") ok = std::stoi(val) >= 500 && std::stoi(val) <= 15000;
    if (ok && key == "slam_tof_dev") ok = val.compare(0, 5, "/dev/") == 0;
    if (ok && key == "slam_tof_hz") ok = std::stoi(val) >= 1 && std::stoi(val) <= 15;
    if (ok && key == "slam_camera_view_hz") ok = std::stoi(val) >= 1 && std::stoi(val) <= 10;
    if (ok && key == "slam_home_marker") ok = val == "off" || val == "watch" || val == "fix" || val == "auto";
    if (ok && key == "slam_drive_scale") ok = val == "off" || val == "on";
    if (ok && key == "slam_corrections") ok = val == "off" || val == "shadow" || val == "on" || val == "auto";
    if (ok && key == "slam_corrections_redraw") ok = val == "reanchor" || val == "sweeps" || val == "none";
    if (ok && key == "slam_home_rate_decihz") ok = std::stoi(val) >= 1 && std::stoi(val) <= 100;
    if (ok && key == "slam_home_finds") ok = std::stoi(val) >= 2 && std::stoi(val) <= 40;
    if (ok && key == "slam_home_window_ms") ok = std::stoi(val) >= 300 && std::stoi(val) <= 5000;
    if (ok && key == "slam_home_point_finds") ok = std::stoi(val) >= 1 && std::stoi(val) <= 40;
    if (ok && key == "slam_home_gate_cap_mm") ok = std::stoi(val) >= 100 && std::stoi(val) <= 5000;
    if (ok && (key == "slam_home_guard_base_mm" || key == "slam_home_guard_per_m_mm")) ok = std::stoi(val) >= 0 && std::stoi(val) <= 2000;
    if (ok && key == "slam_home_size_prior_mm") ok = std::stoi(val) >= 0 && std::stoi(val) <= 100;
    if (ok && key == "slam_home_max_speed_mmps") ok = std::stoi(val) >= 5 && std::stoi(val) <= 300;
    if (ok && key == "slam_home_max_turn_dps") ok = std::stoi(val) >= 1 && std::stoi(val) <= 90;
    if (ok && key == "slam_view_keyframes") ok = val == "0" || val == "1";
    if (ok && key == "slam_view_d_mm") ok = std::stoi(val) >= 100 && std::stoi(val) <= 5000;
    if (ok && key == "slam_view_deg") ok = std::stoi(val) >= 5 && std::stoi(val) <= 180;
    if (ok && key == "slam_view_gap_ms") ok = std::stoi(val) >= 500 && std::stoi(val) <= 60000;  // (five digits: 60000 is the longest)
    if (ok && key == "slam_explore_director") ok = val == "onboard" || val == "external";
    if (ok && key == "slam_explore_rank") ok = val == "nearest" || val == "gain";
    if (ok && key == "slam_explore_return_home") ok = val == "0" || val == "1";
    if (ok && key == "slam_explore_match_look") ok = val == "0" || val == "1";
    if (ok && key == "slam_explore_box") {
      double unused[4];
      ok = explore_box_setting(val, unused) != 0;
    }
    if (ok && key == "slam_explore_box_margin_mm") ok = std::stoi(val) >= 500 && std::stoi(val) <= 10000;
    if (ok && key == "slam_home_return_s") ok = std::stoi(val) >= 30 && std::stoi(val) <= 1800;
    if (ok && key == "slam_home_stage_mm") ok = std::stoi(val) == 0 || (std::stoi(val) >= 300 && std::stoi(val) <= 1000);
    if (ok && key == "slam_home_near_mm") ok = std::stoi(val) >= 1000 && std::stoi(val) <= 4000;
    if (ok && key == "slam_home_search_pivots") ok = std::stoi(val) >= 0 && std::stoi(val) <= 12;
    if (ok && key == "slam_home_search_s") ok = std::stoi(val) >= 10 && std::stoi(val) <= 600;
    if (ok && key == "slam_home_retrace") ok = val == "0" || val == "1";
    if (ok && key == "slam_twin_nofloor_beyond_mm") ok = std::stoi(val) >= 0 && std::stoi(val) <= 20000;
    if (ok && (key == "slam_director_wait_ms" || key == "slam_director_first_wait_ms")) ok = std::stoi(val) >= 1000 && std::stoi(val) <= 60000;
    if (ok && key == "slam_offer_max") ok = std::stoi(val) >= 1 && std::stoi(val) <= 24;
    if (ok && key == "slam_gain_range_mm") ok = std::stoi(val) >= 100 && std::stoi(val) <= 1500;
    if (ok && key == "slam_gain_weight_permille") ok = std::stoi(val) <= 20000;
    if (ok && (key == "slam_mount_axis_pitch_decideg" || key == "slam_mount_axis_roll_decideg" || key == "slam_mount_pitch_decideg" ||
               key == "slam_mount_roll_decideg"))
      ok = std::abs(std::stoi(val)) <= 300;
    if (ok && key == "slam_mount_gain_permille") ok = std::stoi(val) >= 800 && std::stoi(val) <= 1200;
    if (ok && key == "slam_mount_lens_ahead_mm") ok = std::stoi(val) <= 300;
    if (ok && key == "slam_mount_height_mm") ok = std::stoi(val) >= 50 && std::stoi(val) <= 2000;
    if (ok && key == "slam_tof_ahead_mm") ok = std::stoi(val) <= 300;
    if (ok && key == "slam_tof_left_mm") ok = std::abs(std::stoi(val)) <= 200;
    if (ok && key == "slam_tof_height_mm") ok = std::stoi(val) == 0 || (std::stoi(val) >= 20 && std::stoi(val) <= 2000);
    if (ok && (key == "slam_gyro_sign" || key == "slam_pan_sign")) ok = val == "1" || val == "-1";
    if (ok && key == "slam_gyro_gap_ms") ok = std::stoi(val) >= 10 && std::stoi(val) <= 1000;
    if (ok && key == "slam_pan_lag_ms") ok = std::abs(std::stoi(val)) <= 500;
    if (ok && key == "slam_pan_tau_ms") ok = std::stoi(val) <= 1000;
    if (ok && key == "slam_cv_threads") ok = std::stoi(val) <= 4;
    if (ok && key == "slam_wheel_lag_ms") ok = std::stoi(val) <= 500;
    if (ok && key == "slam_track_mm") ok = std::stoi(val) >= 50 && std::stoi(val) <= 500;
    if (ok && key == "slam_cam_ahead_mm") ok = std::stoi(val) >= 60 && std::stoi(val) <= 500;
    if (ok && key == "slam_wheel_gain_milli") ok = std::stoi(val) >= 20 && std::stoi(val) <= 300;
    if (ok && key == "slam_wheel_gain_right_permille") ok = std::stoi(val) >= 500 && std::stoi(val) <= 2000;
    if (ok && key == "slam_wheel_gain_band_permille") ok = std::stoi(val) >= 1000 && std::stoi(val) <= 5000;
    if (ok && key == "slam_imu_rest_mrads") ok = std::stoi(val) >= 0 && std::stoi(val) <= 100;
    if (ok && key == "slam_imu_rest_quiet_ms") ok = std::stoi(val) >= 300 && std::stoi(val) <= 10000;
    if (ok && key == "slam_http_port") ok = std::stoi(val) <= 65535;
    if (ok && key == "slam_map_start") ok = val == "new" || val == "continue" || val == "verified";
    if (ok && key == "slam_maps_dir") ok = val[0] == '/';
    if (ok && key == "slam_record_keep_mb") ok = std::stoi(val) >= 1;
    if (ok && key == "stream_fps") ok = val != "0";
    if (ok && key == "stream_capture_times") ok = val == "0" || val == "1";
    if (!ok) {
      fprintf(stderr, "%s: %s:%d: bad setting: %s\n", prog, path.c_str(), n, line.c_str());
      exit(1);
    }
    conf[key] = val;
  }
  return conf;
}

}  // namespace rover_conf

#endif
