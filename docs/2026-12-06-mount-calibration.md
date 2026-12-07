# The camera's pitch and roll from station matches (2026-12-06, #45, #39)

Why: in the first matching table (`best-2-floor-06-wander50#1-floor-06-wander50#2.png`) every inlier was low in the image and
the extinguisher and the rack's top, plainly the same objects, were outliers. A level-camera assumption that is wrong by a few
degrees does exactly that: the floor (near, big parallax) and the upper scene (far) then disagree about the motion.

## Method

`pi/slam/mount_calibration.hpp`. The pooled descriptor matches of every pair of stations are kept as pixels and pans
(`PixelMatch`); for each (pitch, roll) on a grid (pitch -8..+10, roll -6..+6 degrees, 1 degree steps) the rays are rebuilt
(`CameraIntrinsics::tilt_rad`, new `roll_rad`) and RANSAC counts the matches the best planar motion explains (or the best
rotation-only fit). The sum over pairs (each capped at 400) is the score; the best cell is the estimate; the spread is a bootstrap
over the pairs; each pair's own best cell is printed (a pair with little parallax is flat). `slam-match --calibrate-mount`.
Matches that are clusters of keypoints at one place (ORB makes several per blob) now count once; before, one lamp counted as
dozens of inliers. The synthetic test (`test_mount_calibration`) recovers pitch 3.0 / roll 1.5 as 3.0 / 2.0 with sd 0.4.

## Result on the real recordings (floor-02, floor-03, floor-06-wander50; 6 stations, 15 pairs)

| set | pairs voting | pitch (deg) | roll (deg) |
|---|---|---|---|
| floor-06-wander50 alone | 3 | +2 (bootstrap sd 4; profile peaks at +2 to +3, sharply) | +1 (sd 1.9) |
| floor-02 + floor-03 | 3 | -4 (flat from -6 to -1, falling above 0) | +1 (sd 0.4) |
| all three | 15 | -1 (sd 3.5) | +1 (sd 1.3) |

So: **roll is about +1 degree** (+1 in every set, spread about 1). **Pitch is not pinned**: floor-06 peaks at +2 to +3,
floor-02/03 at -4, and the three together at -1 with sd 3.5. Both recordings were made on one day; the data cannot say whether
the mount moved between them or whether something else (pan lag at the keyframes: several keyframes are motion-blurred, the
focal length: it moves the pitch peak by about a degree between 500 and 820 px) is absorbing it. The honest value: pitch 0 +- 4,
roll +1 +- 1 degrees. A dedicated calibration (one station, a feature-rich scene, a known 20 cm slide, head still at 5 pans) would
settle it; the scan is ready to run on it.

## What the floor follower can use

The conf has the new key `slam_cam_roll_decideg` (default 0; the measured +1 degree is written next to it, not set: roll is not used
by the floor fit). `slam_cam_tilt_decideg` stays 0: the estimate does not justify moving it. With a pitch uncertainty of +-4 degrees
a floor mark is 28 cm off at 1 m and 1.1 m at 2 m, so **the 1 m cap stays**; with the 1 degree the cap's own comment assumes it
could go to about 2 m (45 cm at 2 m). The pitch must come down to about 1 degree first.

## The real cross-recording table, redone (after the mount and the keyframe-cluster fix)

Heading change B-A in degrees; "stable" = the same at the three mounts tried (0, 0), (2, 1), (-1, 1).

| pair | verdict | heading | trustworthy? |
|---|---|---|---|
| floor-02#0 / floor-03#0 (same place, 1002 raw, 200 to 320 unique-place inliers) | accepted at all three | -4.3 to -5.0, stable | yes for the heading; its direction (-15 to -20) is not: near-identical views have almost no parallax |
| floor-06#1 / #2 (same recording) | accepted at two of three | -41 to -49 (odometry -52) | the heading is about right, within 10 degrees; unstable |
| floor-06#0 / #1 | accepted at one | -52 | no |
| floor-03#0 / #1 | accepted, refused or vetoed by mount | +85 to +117 (odometry +141) | no |
| every other cross pair | refused (few inliers or two motions fit) or flips with the mount | | no |

Pictures: `~/rover-data/maps/2026-12-06/matching2/`. `best-2-floor-06-wander50#1-floor-06-wander50#2.png` now has the extinguisher and
the rack's top as inliers (before, only the floor). `doubtful-1-floor-03#1-floor-06-wander50#0.png` still does not: the drawer and the
desk edge are right by eye and are outliers, and its keyframes are motion-blurred. The 1.45 m move for near-identical views has NOT gone away:
the pair is still accepted with a direction (-15 to -20 degrees) and the sonar scan still picks a length near 1.4 m. For two views
that are near-identical the direction is poorly determined and that length is a sonar-scan artefact, so a graph must not use a
direction from a pair with a small baseline or a long inlier span with tiny parallax: use its heading only (not yet enforced).
What is NOT trustworthy: any pair whose heading changes with the mount between
(0, 0), (2, 1) and (-1, 1); with six stations in one room that is most of them. What is: the two same-place pair headings,
and an accepted pair whose sonar sweeps agree.

## Cost

RANSAC now stops by the usual inlier-share rule and its inlier count hoists the trigonometry: a full pair match (25 keyframe
pairs, pooled, planar and repeated-structure checks, sonar scan) went from 81 to 48 ms on mira, of which about 12 ms is the 25
descriptor matches. On a Cortex-A72, 3 to 6 times: 150 to 300 ms a candidate, so six candidates at a station cost 1 to 2 s on
`rs-map` (a station is seconds apart; nothing on the frame path). The graph solver's dense assembly (460 ms for 400 stations,
30 iterations) is left: a room's stations are tens, where it is a few ms.

## Not done in this PR

The corrector, the redraw, the twin evidence (a) to (e), starting on a saved map. See the PR.
