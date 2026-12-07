# The printed board and the floor tag as ground truth (2026-12-06)

Part of #39 and #42. The five real-floor recordings of 2026-12-06 (`floor-02`, `floor-03`, `floor-04-pivots`,
`floor-05-straight`, `floor-06-wander50`) have no ground truth, but the frames show two known targets: the
printed ChArUco calibration board (5 x 7 squares of 36 mm, markers of 27 mm, `DICT_4X4_50`; rover-bot#39) leaning
against a white bin, and a tag36h11 AprilTag (id 3) lying flat on the floor on a dark mat in front of it (id 0 is
seen too, on the shelf side). `tools/board_truth.py` detects them, gives the camera's pose against the board, and
compares it with the matcher, the camera geometry and the odometry filter. Intrinsics used: focal 631.85 px, principal
point (324, 243), k1 = -0.011255 (the record of #39). Numbers below come from the tool's subcommands
(`detect`, `coverage`, `frame`, `panaxis`, `vertical`, `station`, `odom`, `fix`); pictures are in
`~/rover-data/maps/2026-12-06/board-truth/` (not committed).

## Answers

**Station distance (the 1.45 m claim): wrong.** The board puts the first stations of `floor-02` and `floor-03` about
0.09 m apart, not 1.45 m: the camera moved 0.085 m along the view axis (side -0.007 m), the body origin 0.086 m, with a
body heading change of -6.4 deg (matcher: -4.3 to -5.4 deg, so the heading agrees to about 1 to 2 deg, the length
does not). The stations are 0.09 m apart with a heading difference of -6.4 deg, so the near-identical views are
near-identical because the rover stood almost in the same place. Uncertainty: about 0.01 m and 1 deg (the stations'
within-view spread is 1 to 5 mm and 0.1 to 1 deg); the body origin assumes 0.096 m behind the pan axis, which moves
only the heading-coupled part (a few mm). Body heading at the stations: +0.98 deg (`floor-02`, sd 1.0) and -5.44 deg
(`floor-03`, sd 0.1) against the board's normal; the camera pan was 0 at both.

**Camera pitch, roll and height.** At pan 0 the camera looks UP, not down: pitch -4.7 deg (pooled vertical-line
vanishing points, per pan bin, 0.15 deg fit rms, runs agree at -4.0 to -5.1), roll +2.2 deg (right side down), from
the verticals of the scene; the tag's plane gives the same vertical to 0.5 to 0.6 deg (its normal scatters 0.17 deg
over 254 views). The pan axis is tilted from the optical axis by pitch -2.9 deg, roll +2.0 deg (263 pairs, 0.8 deg median
scatter from the mean), and the camera turns 1.016 deg per degree of State's pan (so the pan is read about 1.6 % low).
Pitch and roll change with pan as the cone says: pitch rises from -5 deg at -30 pan to about -3.7 deg at +45 and roll
falls from +2.6 to +0.5 deg across the sweep. Recommended: `slam_cam_tilt_decideg` = -47 (up), spread about 7
decideg (0.7 deg) from the pooled lines plus the plane; roll +2.2 deg (+-0.7) has no key. Height: the lens is
147 mm (sd 1 mm per frame; 154 mm by the vertical-lines normal) above the plane of the tag's mat, so 150 mm (+-5)
plus the mat's thickness above the carpet; the tape's 165 mm is within about 1.5 cm of that if the mat is 1 cm, and
the mat's thickness was not measured. The tag's size from the board-ray triangulation is 79.55 mm (sd 0.22; a
80 mm tag), so the height rests on the tag, not on `lab-tags.md`.
The IMU's +3.6 deg body pitch at rest has the opposite sign to the board's (camera up): the magnitude is within about
1 deg, but the mount offset between the IMU and the camera is not separable here, so the sign convention is still not
confirmed by the board alone.

**Odometry against truth.** The only long stretch with the board at both ends is `floor-06-wander50`
(board at 2.9..3.5 s, tag at 76.2..76.8 s, 16 s driven, 225 deg turned, 1.75 m of path). Truth: 0.736 m along, 0.331 m
to the right (0.807 m), heading -78.9 deg. The default filter ends 0.160 m short along (9 % of its path) with +13.8 deg
of heading error (6.1 % of the turn): about 0.09 m of drift per metre and 0.06 deg per degree turned. With the measured
tilt (-4.5 deg) the same stretch drifts less: height 155 mm 0.132 m, height 165 mm 0.094 m (5 %), heading error
+11.9 and +12.6 deg. One stretch, so weak. In `floor-02` and `floor-03` the board at standstill gives drifts of
tens of mm per leg while pivoting (`tools/board_truth.py odom`, consecutive standstill views): the filter's turn
magnitude is within 0.4 to 3.7 deg of the board's per leg; forward and pivot segments are mixed (the rover drives
and turns at once). The gyro is the less healthy input: correlation with the camera's turn is 0.65 to 0.76 (slope
0.98 to 1.0), `floor-06` has 33 IMU restarts and 353 frames without a gyro sample. Sonar: it reads 74 cm where the
camera-axis distance to the board is 66 cm (+8 cm; 62 against 56 in `floor-04-pivots`); the sonar's 6 to 8 cm
excess is unexplained (the beam's own offset, the board's lean and the bin's front are candidates). The camera
floor fit's distance scale against the board could not be measured: the board is never seen in consecutive frames
during forward driving, so the open "1.0 to 1.7 factor" of #42 stays open; what is shown is that adding the measured
tilt makes the fit reject frames (1046 to 331 in `floor-05-straight` with 155 mm and -4.5 deg), so it needs re-tuning.

## Detection coverage

Frames seeing the board with a usable pose (8 or more corners, rms 1 px or less): `floor-02` 800 of 1352 (a long
standstill from 48 s to 90 s, the rest short views through the first 45 s), `floor-03` 136 of 2102, `floor-04-pivots` 26
of 1127 (30.7..32 s), `floor-05-straight` 0, `floor-06-wander50` 7 of 2102 (2.9..3.5 s) and the tag at 76.3 to 76.7 s.
Tag 3 (the floor tag): 664 frames in `floor-02` (pixel x 211..564, y 425..452), 137 in `floor-03`, 7 in `floor-06`; tag 0 on
the shelf-side wall in `floor-02` (39) and `floor-03` (29). Annotated frames: `detect-floor-0*.jpg`, a timeline
`coverage-timeline.png`.

## Did the board stay put

Not proven, but nothing says it moved. The board's own leaning (2.9 deg off vertical) and its place against the
tag is the same in `floor-02`, `floor-03` (tag in the board's frame within 2.3 mm in x, 1.6 mm in y and 7 mm in z of each other:
`frame` outputs) and the bin sits against the same shelf and wall in the frames. Sure to about 1 to 2 deg and a few
cm, not better: no frame sees both a fixed corner of the room and the board from two recordings at the same pose to
check more tightly.

## Recommendations for `pi/rover.conf`

- `slam_cam_tilt_decideg`: the evidence says -47 (up 4.7 deg), tested on one stretch of odometry only, so the
  default stays 0 and the comment in `pi/rover.conf` gives the measured value; change it once the filter and the
  floor fit are re-tuned with it (they were tuned at 0).
- `slam_cam_height_mm`: the lens is 150 mm (+-5) above the plane of the tag's mat; keep 165 until the mat's thickness is measured.
- `slam_pan_sign`/`slam_pan_lag_ms`: the camera turns 1.016 deg per degree of State's pan; no change (the lag fit
  on the board's yaw is flat, 0 to 160 ms, in the noise of the 2 to 7 deg board yaw scatter at pan).
- No change to `slam_track_mm`, `slam_cam_ahead_mm` or the motor values: one stretch is not enough.

## What a short session with the rover would settle

Drive 1 to 2 m straight in front of the board, a few turns on the spot, with the mat measured and the board seen
throughout (the camera at 0.5 to 1 m, pan 0, still lighting): forward and pivot drift separately, the floor fit's
scale against the board, the sonar offset, the mat's thickness, and whether the board stood still (a ruler's check
of its distance to the bin's wall).

## Not solid

Board stationarity beyond 1 to 2 deg; the unexplained sonar excess; the roll sign (down-right is positive here, from the
camera's image, not the IMU's); the pan-axis pitch from one stretch of 263 pairs; the odometry drift from one stretch.
