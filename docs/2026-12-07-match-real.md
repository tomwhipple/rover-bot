# The station matcher on real keyframes with the printed board's truth (2026-12-07, part of #45)

Last night's table ([match-truth](2026-12-07-match-truth.md)) judged the matcher on the simulated twin, whose walls are synthetic repeated
textures. This is the same judgement on the real rover's recordings, against the truth the printed board gives
([board ground truth](2026-12-06-board-ground-truth.md)). Corrections stay off; what this changes is listed under "Changes".

## The real truth pairs

`tools/match_real_truth.py windows` picks *windows* of board frames the way a station picks keyframes: the body at rest (the board's pose
steady) for 1.5 to 11 s, long ones split, so each window is a station's worth of frames with the head's pan recorded across it. 17 windows:
floor-02 7, floor-03 7, floor-04-pivots 1, floor-06-wander50 2 (the last from a floor tag only, 1.5 deg / 10 mm assumed). Each window's body
pose in the floor frame comes from the board (the pan run through the head model, the mount of `pan_mount.hpp`), with its uncertainty from the
reprojection error, corner count and the frames' scatter: 0.2 to 0.5 deg, 8 to 23 mm. 136 pairs: 133 between different windows (42 inside a
recording, 91 across recordings) and 3 null pairs.

Honest range of the truth: median baseline 8 cm (3 mm to 0.98 m), median turn 10 deg (0.5 to 84 deg). Of the 133 pairs 34 are under 5 cm and 70
between 5 and 15 cm (floor-02 is mostly a standstill and floor-03 a small shuffle), 13 between 15 and 50 cm, 16 over 50 cm (cross-recording);
turns: 34 under 5 deg, 58 between 5 and 15, 25 between 15 and 40, 16 over 40. The large moves exist only across recordings, where the scene
(the board's bin, the clutter) has changed a little. There is no real pair with a long baseline AND a view of the same unmasked scene
at a different angle: that is what the next session must record.

## The real matcher on them

`slam-match-real` (`pi/slam/slam_match_real.cpp`) builds keyframes from the window frames exactly as the stations do (sharpest within 8 deg of
each pan, ORB 500 as in `keyframe`, pan through `head_pan_at`) and calls `match_pair`. Four variants: features as they come (plain) or the
board's and tag's area (plus 24 px) removed from both images (masked), each through a level camera or the head's measured mount (`pan_mount`
rays). Heading is judged against the truth's heading; the direction only where the truth's own direction sd is under 15 deg.

Masked, mounted camera (the honest one), claimed sd as the matcher reports it (before this change's floor):

| | pairs | accepted | heading within 2 claimed sd | within 3 | worst heading error |
|---|---|---|---|---|---|
| plain, level | 136 | 35 (26 %) | 10 of 35 | 14 | 9.8 deg |
| plain, mounted | 136 | 49 (36 %) | 20 of 49 | 23 | 4.1 |
| masked, level | 136 | 11 (8 %) | 4 of 11 | 5 | 6.5 |
| masked, mounted | 136 | 25 (18 %) | 17 of 25 | 19 | 2.8 |

Direction (full accepts): masked mounted 4 of 8 within 2 claimed sd (worst 25 deg, the truth being weak there: baselines of 5 to 15 cm).
Of the 25 masked-mounted accepts 17 are heading-only (weak parallax) and 8 full. All 25 have heading error under 3 deg; none is wrong by the
"over 3 deg and over 3 truth sd" rule. The accepted pairs are all baselines under 16 cm and turns under 16 deg; every pair over 40 deg of turn
or 50 cm is refused, 87 of the 111 refusals by "inliers in a narrow band" (the 60 degree span rule).

The twin, same code: 14 of 96 accepted, 11 right, 3 wrong (unchanged by this PR).

## What the matcher matches on (pictures in `~/rover-data/maps/2026-12-07/match-real/pictures/`)

Looked at: 0>5, 0>13, 1>2, 4>9, 5>6, 8>13 (the rest are in the folder, not all viewed).

- The clutter on the shelf above the desk (monitor, lamp, boxes, cables): by far most of the green lines, in a band at the top of the image.
  The lines are almost horizontal, i.e. a rotation, which is what the heading estimate rests on.
- A few small, high-contrast features that repeat in the room: the black wall socket on the wall, the baseboard strip and the clutter on
  the floor at the wall's foot (power strip, cables). The socket and baseboard matches are good; the power strip/cable matches are the red
  lines: outliers that fit the rotation but not the epipolar geometry.
- Unmasked, the board: hundreds of matches on its checks and tag corners. On 5>6 they are mostly right and dominate, a few cross-wired
  to the wrong check (red). This is a repeated pattern the rover would not normally have. The masked variant removes it, and accepts half as
  many pairs.
- Nothing on the carpet or the bare white wall: no features there.

So a real station match rests on a handful of clutter clusters and furniture details at the horizon band and above, and a rotation estimate
from them is good to about 1 deg, while the baseline is nearly unobservable at 5 to 15 cm.

## What the real table says about last night's rules

Each rule switched off alone (real masked-mounted / twin; all other settings as shipped; before the sd floor):

| setting | twin (pairs 96) | real masked-mounted (133) | real plain-mounted |
|---|---|---|---|
| as shipped | 14 accepted, 11 right, 3 wrong | 24 accepted, 0 over 3 deg, worst 2.8 | 48, 2 over 3 deg, worst 4.1 |
| no self-twin (repeated texture) filter | 12, 9, 3 | 24, 2 over 3 deg, worst 12.3 | 39, 3, 3.7 |
| no horizon band (`min_leverage` 0) | 15, 13, 2 | 24, 3 over 3 deg, worst 3.8 | 45, 2, 4.1 |
| no cells rule | 14, 11, 3 | identical | identical |
| span 30 instead of 60 | 18, 11, 7 | 91, 5 over 3 deg, worst 6.3 | 76, 7, 10.0 |
| span 14 or 0 | 18, 11, 7 | 95 to 96, 7 to 8 over 3 deg, worst 97 to 103 | 77, 7, 10.0 |

- **Repeated-texture filter:** costs no true real pair; removing it makes the real result worse (more wrong accepts in the masked variant), the
  twin accepts 2 fewer. Keep.
- **Horizon-band rule:** the tables disagree. On the twin it refuses a good pair (15 accepted, 13 right without it); on the real masked images
  it removes three pairs over 3 deg. Report only; not changed.
- **60 degree azimuth span:** this is the rule that refuses the most true real pairs: 87 of 111 refusals masked, 50 of 87 plain. Relaxing it
  accepts more (real masked 24 to 91 to 96) but the added pairs are about 16 % wrong on real, three by catastrophic amounts (up to 103 deg)
  at spans under 15 deg, and 4 of 4 added accepts on the twin are wrong. Both tables agree it should stay. The real cost is acceptance, not errors.
- **Inlier spread (cells) rule:** never decides a pair on either table. No change.
- **The three twin failures on real images.** Repeated texture: present (the board unmasked, the power-strip lines, and the filter's
  effect above). Horizon band: present in a weaker form (three extra wrong pairs without the rule on real masked images, but the twin's good pair
  lost). Weak-parallax bias: present: 17 of the 25 masked accepts are heading-only, and the full-pair direction is wrong by up to 25 deg
  where the truth can say.
- **Claimed sd honest?** No. Real masked-mounted: 68 % of headings within 2 claimed sd (median |error| 0.27 deg, claimed mean 0.59 deg), plain
  41 %; on the twin 71 %. With a 2 deg floor in quadrature: 100 % on both real variants (49 of 49 plain, 25 of 25 masked), 79 % on the twin
  (the twin's misses are its three wrong pairs, not the sd). For the direction a 5 deg floor lifts the twin from 33 % to 83 % within 2 sd and
  real masked from 50 % to 88 %, real plain from 25 % to 58 % within 2 sd. The twin suggested a 2 deg floor; the real data
  agree, and fit it for headings, but the direction needs about 5.
- **Is the measured mount needed?** Yes, for real pairs. Level camera against pan-mount rays: masked accepted 11 to 25, worst heading error
  6.5 to 2.8 deg, and within 2 claimed sd 36 to 68 %; plain 35 to 49 accepted, worst 9.8 to 4.1 deg. The twin (a level camera) is unaffected.
## Changes (only where both tables agree)

1. **The station matcher looks through the head's measured mount** when `slam_cam_mount = pan` (`StationMatchParams::mounted`, `keyframe_ray`,
   set from the core's config in `main.cpp` and `slam-match`). Twin: unchanged (its camera is level and the default is `level`). Real:
   masked 11 to 25 accepted, plain 35 to 49, worst heading error down. Default stays `level`: this changes nothing until the rover's
   conf says `slam_cam_mount = pan`.
2. **A floor on the claimed sd of an accepted pair:** 2 deg heading, 5 deg direction, in quadrature with the fit's (after the gates, which
   still see the fit's own sd; `sd_floor_delta_deg`, `sd_floor_alpha_deg`, 0 = off). Twin: headings within 2 sd 71 to 79 %, directions
   33 to 83 %, same 14 accepted, 3 wrong. Real masked-mounted: heading 68 to 100 %, direction 50 to 88 %; plain: 41 to 100 %, 25 to 58 %.
   Accepts, errors and the refusal set are unchanged; only the claimed sd is larger.

Not changed (the tables disagree or agree only that it should stay): the span rule, the horizon band, the self-twin filter, the cells rule,
the weak-parallax share, the sonar veto.

`pi/slam/test_match_real.cpp` (in the gate) replays nine real keyframes of floor-02/03 (three stations of three, pans -23, 0, +23, the
board masked, features only: `pi/slam/testdata/match-real/keyframes.rkf`, 197 KB, written by `slam-match-real --export`) against their
board truth: all three pairs accepted through the mount, heading within 1 deg (0.9 deg summed error against 1.15 level), the sd at its floor.
The whole table needs the recordings (`~/rover-data/recordings`, not in the repo) and is run by hand:
`slam-match-real --windows ... --masks ... REC...` and `tools/match_real_truth.py summary`.

## Recommendation: what would justify turning corrections on

The real evidence is a masked table of 25 accepted pairs, all under 16 cm and 16 deg, all heading errors under 3 deg, heading-only on two
thirds. That says a station match gives a good heading change (about 0.3 deg median, 3 deg worst) at small moves, and says nothing about a
move of a metre or about the direction. Corrections feed both the heading and the position into the graph, so before they go on:

1. At least 30 accepted real pairs with baselines of 0.3 to 1.5 m and turns up to 90 deg, no wrong ones (heading over 3 deg or direction over 20 deg
   with the truth's sd small), claimed sd within 2 sd for 90 % or more, on a scene that is not a repeated pattern.
2. The rover on the mount of `slam_cam_mount = pan` (the table above) and the sd floors on.

The next session with the rover should record, with the board and the floor tag as truth:
- the board on a stand or the bin's wall at about 1 m, *and a second, identical-size board or the floor tag at the far side of the room
  (3 to 4 m), so a station sees a board from every spot of a path*; the board must be visible from each station of the drive, not only
  from one corner as in floor-02/03. Add 3 to 4 floor tags (AprilTag, the printed ones) around the floor so every stop sees one.
- a drive of about 10 to 15 minutes: stations every 0.3 to 0.5 m on a line 3 to 4 m long, out and back (so the pair at the same spot
  after the return is a true loop closure), then a square with 90 deg turns at each corner; at each station the body at rest through the
  full head sweep (about 6 to 8 s). 20 to 30 stations, 150 to 300 pairs.
- the same drive twice, once with the board in view and once with it covered, so the masked and unmasked tables come from the same stops.
- the scene as it is: clutter at the walls, no extra repeated patterns.
