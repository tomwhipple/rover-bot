"""The real sonar's faults, for the twin (rover-bot#46, docs/2026-12-07-sonar-no-echo.md). Off by default: the twin's sonar answers with the
nearest object in its cone, always, which the real one does not. Pure Python (no mujoco) so that the model's rules and rates can be tested
on their own; sim/rover_twin.py's --sonar-faults feeds it the rays' hits. pi/slam/test_sonar_faults.hpp is a C++ copy with the same rules
and numbers, for the host tests that run the explorer and the mapper in simulated time.

What it models, with where each rate comes from (all the real recordings are of 2026-12-07 in ~/rover-data/recordings):
  soft zone     a geom whose name starts with SOFT_PREFIX never answers: the firmware's 999 ("no range" on the bus). Seen three times on the real
                floor, each time for the whole time the rover faced it: tape-leg6 from 1.2 m off a wall under a desk (all 276 readings after 5.3 s),
                tape-leg7 (330 of 330) and starts-fwd-rev-01 (1998 of 1998) facing a desk with a bag and cables 2 m away; and never in 12 000
                readings of the floor-0x sweeps. So it is a property of the surface (rate 1.0 in the zone, 0.0 outside), not a random drop.
  grazing       a surface seen at more than graze_deg off its normal does not answer (the echo goes off to the side). Not measured: the real
                sweeps of floor-0x show no dropped readings, so the preset's 60 degrees is a guess that is kind to the rover next to the real
                one's no-echo walls; --sonar-graze changes it. The twin's beam is the fan of rays of rover_twin.py, each ray judged on its own
                incidence, so a wall square-on still answers at every pan whose fan reaches within graze_deg of its normal.
  jump          the answer is the next object farther, not the nearest, in a burst: JUMP_P of the readings, bursts of mean length 2. From
                tape-leg1 at rest 1.5 m from a bin with a wall behind it: 27 of 215 readings (12.6 %) read 246 to 262 cm for 151 cm, in
                runs of one to four (mean about two). Only when two objects answer.
Not modelled (seen, rarer): a lone near reading (23 cm in 381 on a leg at 1.4 m: 1 in 212 at rest), 373 cm "far" readings (16 of 2792 in
floor-03, 58 of 2798 in floor-06: the twin gives the object's true range or 999 beyond 4 m).
"""
import dataclasses
import math
import random
from typing import Optional, Sequence

SOFT_PREFIX = "soft"
JUMP_P = 0.126
JUMP_BURST_CONTINUE = 0.5
GRAZE_DEG = 60.0


@dataclasses.dataclass
class SonarFaults:
    soft_prefix: Optional[str] = SOFT_PREFIX
    graze_deg: Optional[float] = GRAZE_DEG
    jump_p: float = JUMP_P
    burst_continue: float = JUMP_BURST_CONTINUE
    in_jump: bool = False  # state: the last reading was a jump that goes on with burst_continue

    def ray_answers(self, geom_name: str, incidence_deg: float) -> bool:
        """Whether a ray that hit geom_name at this angle off its normal is answered."""
        if self.soft_prefix and geom_name.startswith(self.soft_prefix):
            return False
        if self.graze_deg is not None and incidence_deg > self.graze_deg:
            return False
        return True

    def start_probability(self) -> float:
        """Probability that a burst of jumps starts at a reading, so that the share of jumps is jump_p."""
        length = 1.0 / (1.0 - self.burst_continue)
        return self.jump_p / (length * (1.0 - self.jump_p) + self.jump_p)

    def choose(self, distances: Sequence[float], rng: random.Random) -> Optional[float]:
        """The distance that answers, among the nearest distance of each answering object (any order): None for no echo, else the nearest,
        or the next one farther in a jump (only with two or more objects)."""
        if not distances:
            return None
        d = sorted(distances)
        if len(d) < 2:
            self.in_jump = False
            return d[0]
        jump = False
        if self.in_jump:
            jump = True
            self.in_jump = rng.random() < self.burst_continue
        elif rng.random() < self.start_probability():
            jump = True
            self.in_jump = rng.random() < self.burst_continue
        return d[1] if jump else d[0]


def incidence_deg(kind: str, ray_dir: Sequence[float], local_point: Sequence[float], size: Sequence[float], rot: Sequence[Sequence[float]]) -> float:
    """The angle between a ray and the surface normal at the hit, in degrees. kind: "box" or "cylinder" (anything else: 0, head-on).
    ray_dir is the world direction; local_point the hit in the geom's own frame; size the geom's half sizes; rot its 3 x 3 rotation (rows)."""
    if kind == "box":
        k = max(range(3), key=lambda i: abs(local_point[i]) / max(size[i], 1e-9))
        n_local = [0.0, 0.0, 0.0]
        n_local[k] = 1.0 if local_point[k] >= 0 else -1.0
    elif kind == "cylinder":
        r = math.hypot(local_point[0], local_point[1])
        if r < 1e-9:
            return 0.0
        n_local = [local_point[0] / r, local_point[1] / r, 0.0]
    else:
        return 0.0
    n = [sum(rot[i][j] * n_local[j] for j in range(3)) for i in range(3)]
    c = abs(sum(ray_dir[i] * n[i] for i in range(3)))
    return math.degrees(math.acos(min(1.0, c)))
