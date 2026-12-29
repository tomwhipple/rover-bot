# 2026-12-28: parked on the marker facing a third of a turn wrong: the point is taken as the third nearest the map's heading (rover-bot#149)

A go-home run of the twin on main's settings ended "parked on the marker, error 0.05 m", facing 120 degrees off home's heading by the truth (`~/rover-data/analysis/2026-12-29-first-leg-batch/`, glab-D/01, on mira).

- **The fault:** the triangle's outline looks the same from each corner. The detector tells the point by the centre line, and when it picks the wrong one, the finds agree with each other and are a third of a turn off. The
  park pivot turned to that reading. It said "to turn to 119 deg" while the pose's own heading was right to about 1 degree.
- **The heading fix has a gate and refused the same reading three times in that run.** The park had none.
- **How often:** the logs kept on mira hold six such parks, among about 1200 (some counted twice, as copies). In all six the angle was 119 to 124 degrees, all six are twin runs, and no other park was asked to turn to more than 5 degrees from home.
- **The fix:** a reading more than 60 degrees from the map's heading is turned by thirds of a turn until it is not, when the sighting arrives. The staging pose, which uses the same direction, gets it too. The rest of the reading, its
  few degrees, is kept. The log says "the point was read a third of a turn off the map's heading: the nearest third is taken".

`test_explorer_home` reads the point 0, 120 and -120 degrees off, each with 0 and 12 degrees of true difference. It has not run in the twin: at one park in 200, a batch cannot judge it.

## Not covered

- **A map whose own heading is more than 60 degrees wrong.** There a right reading would now be turned to a wrong third. The heading fix's gate refuses such a reading already, so nothing else in the program would believe it either.
- **The start window** (`home_fix.hpp`, `open_start`) takes the reading without the gate: a misread there would turn the map. None is known; see [2026-12-29-centre-line.md](2026-12-29-centre-line.md).
- **Why the detector picks the wrong centre line.** Looked at the night after: [2026-12-29-centre-line.md](2026-12-29-centre-line.md).
