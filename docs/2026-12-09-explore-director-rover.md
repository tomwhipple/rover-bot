# 2026-12-09: the explore director, the rover's side (rover-bot#148, robo-control#122)

Owner, 2026-12-09: "exploration should be driven by Qwen4 on the mac ... or at least we should be able to specify and see how that goes ... meaning via
Ollama served on the mac". The off-board half (robo-control's `robo.director`, the schema, `docs/director.md`) is merged. This is what the rover does
with it. The contract is robo-control's (`docs/interfaces.md`, "the director's messages"); nothing here changes its meaning.

## What the rover does at a decision

A decision is made each time a plan has a frontier to go for (`Explorer::decide`, after the revisit rule, before the leg is built).

1. The planner lists every frontier of the plan (`GridPlanner::candidate(k)`: middle, size, reachable, the way's length, the planner's own cost, the
   cell it is looked at from). The explorer keeps a table of frontiers by place within the run (matched within `match_r_m` = 0.5 m, so a frontier keeps
   its id as the map grows; an id is never used twice) with `tries` (legs driven at it) and `stops` (of those, ended on a stop short of it).
2. The own pick is the rule's: the cheapest way (`slam_explore_rank = nearest`, default, unchanged), or with `gain` the cost less
   `slam_gain_weight_permille / 1000` m per m2 of unseen floor (`ViewGainEstimator`, from the cell the rover would stand at, looking at the frontier,
   within `slam_gain_range_mm` = 750).
3. With `director = on-board` (or unspecified and `slam_explore_director = onboard`) that pick is taken and **nothing is published**. With an external
   director and **one** reachable frontier the rover does not ask (it says so: "the only frontier it can reach: not asked", source `ONBOARD`). With two or
   more it builds the offer (at most `slam_offer_max` = 12: the nearest by way, then the largest edges, the own pick always in), publishes
   `ExploreCandidates` and enters phase **choose**: wheels zero, the Intent heartbeat going (the watchdog is fed as in every standing phase), for at most
   `wait_s` (`slam_director_wait_ms` 8 s; the run's first decision `slam_director_first_wait_ms` 12 s).
4. `ExploreChoice` is judged only while it stands, for the decision on offer and this map: an offered reachable id is **driven at once** (the planner's
   goal is switched to it on the way it already built: every rule of the leg, the stop and the give-up applies as for the own pick); `end` ends the run
   orderly (explored: "the director ended the run: ..."); 0 keeps waiting, then the own pick after the wait (`ONBOARD_LATE` if any choice was heard in the
   run, else `ONBOARD_NONE_HEARD`); an id not offered or not reachable is the own pick at once (`ONBOARD_INVALID`); a wrong decision or map is ignored.
5. A decision is a row of `explore-decisions.csv`: time, decision number (offers count 1, 2, ...; a decision not asked has 0), source, asked, offered,
   reachable, the own pick, the one taken, seconds stood, the director's own `took_s`, who, the words. The newest decision is also in each
   `explore-trace.csv` row; `run.txt` has the totals; `MapStatus` has `director`, `last_choice_source`, `last_choice_reason`, `last_choice_decision_id`
   and `last_choice_candidate_id` (fields 22 to 26; the status's limits carry the director too). `tools/run_report.py` puts the chooser and the words under
   each leg and the totals in a "WHERE NEXT" section. The offer is `explore_service.hpp`'s `offer()` (ring kind `kOutCandidates`, published by the bus
   thread on `map/candidates`); the choice comes in as `kEvMapChoice` and is handed to `Explorer::on_choice`: the explorer core has no bus.
6. A frontier chosen is kept for the rolled legs of that decision (it is not swapped for another at the next plan of the same stretch).

One bug found by the first twin run and fixed before the batch: the decision was recorded again on each tick while the phase stayed `choose` after a
give-up inside `go()`; the phase now leaves `choose` when the decision is taken.

## Twin comparison: three arms, five seeds

Camera only (`lab_norange`, `--conf-set slam_range_sensor=none`, the twin's chassis `slam_body_half_mm=100` as in `2026-12-09-close-approach.md`), 420 s,
seeds 1 to 5, the same seed and world for each arm; real time, two at a time, sessions in `/tmp/dirrun/batch` (not kept). Arm (iii) is the real
`qwen4:35b-a3b-nvfp4` on the Mac's Ollama (`http://100.122.143.78:11434`) through robo-control's `python -m robo.director` (main's brief; defaults: thinking
off, picture on, `--keep-alive 45m`), **one process per run on that run's private namespace and zenoh session** (stopped by its PID at the end of the run:
the lab's `robo-director@robo.service` cannot see a twin in a private namespace, so it was not used and its journal has no entry for these runs).

| arm | coverage % (per seed 1..5) | mean | sd | path m | legs | legs done | camera stops | contacts | ended early | stood waiting |
|---|---|---|---|---|---|---|---|---|---|---|
| (i) on-board, nearest | 44.9, 44.7, 37.6, 36.4, 19.7 | **36.7** | 9.2 | 4.38 | 25.0 | 9.4 | 6.0 | 0 | 2 (s3 294 s, s5 235 s) | 0 |
| (ii) on-board, gain | 25.5, 20.5, 49.0, 45.5, 42.7 | **36.6** | 11.4 | 4.15 | 28.8 | 8.6 | 8.2 | 0 | 1 (s2 125 s) | 0 |
| (iii) director, qwen4 | 33.0, 38.1, 48.2, 41.9, 30.7 | **38.4** | 6.3 | 6.66 | 25.8 | 10.0 | 5.8 | 0 | 2 (s1 375 s, s2 319 s) | 24.0 s a run |

"Ended early" is the explorer's own "open floor the camera could not certify: N frontiers looked at and given up". Contacts are the harness's; none in
15 runs.

**What is and is not a difference.** The twin varies about +-5 coverage points between identical runs, and here the spread between SEEDS is larger
(sd 6 to 11 points). The means are 36.7, 36.6 and 38.4: **no arm differs from another by more than 5 points** (the largest gap, 1.8 points, is far
inside the noise). Nothing here says the director's exploring is better or worse in coverage than the rule's. The director's runs drove farther for the
same coverage (6.7 m against 4.4 m of true path), which is a difference of mean path over five runs of very unequal length, not one I would lean on. The gain ranking
as written (weight 1.5 m per m2) was the worst on seeds 1 and 2 (25.5, 20.5; seed 2 ended at 125 s after 0.44 m of path with "4 frontiers looked at and
given up"; I did not look into why it picked frontiers the camera could not settle) and as good as the others on 3 to 5; five seeds do not settle it, and I did not tune the weight.
The runs that ended early ended on frontiers the camera could not certify: the arms with the largest numbers of such endings (nearest 2, director 2,
gain 1) are not different in a way five seeds can show.

### The director's side (arm iii, 145 asked decisions in 5 runs)

- **Sources:** every asked decision was answered in time: `DIRECTOR` 145, late 0, invalid 0, none heard 0. 19 more decisions were not asked (one reachable
  frontier, `ONBOARD`).
- **Time:** the rover stood a mean of 0.83 s per asked decision (median 0.75, longest 3.38 s); the first decision of each run took 2.9 to 3.4 s (the model
  was loaded: the smoke run before the batch loaded it, so the cold start of the 36 GB model, which the 12 s first wait is for, was NOT measured). Total
  standing 20.0 to 27.8 s a run, about 6 % of the 420 s.
- **Differed from the rover's own pick:** 119 of 145 (82 %). The own rule takes the nearest, and very often a frontier the rover is already standing at
  (way 0.0 to 0.1 m); the model mostly prefers an untried, longer edge a little farther off.
- **Its reasons**, verbatim:
  - "Frontier #1 is right beside the rover (0.0 m way) and has already stopped the rover short once; indicating it is likely just an obstacle edge; #2 is a nearby frontier with a short path (0.6 m) ..." (seed 3, decision 2)
  - "Frontier #1 has the longest edge (7.3 m); indicating a large unknown area; and is a reasonable distance away (1.5 m) to explore new space." (seed 1, decision 6)
  - "Frontier #2 has been tried 3 times without reaching it; indicating it is likely blocked or unreachable; so #1 is the better choice despite its previous stop." (seed 3, decision 4)
  - "Frontier #14 is the only viable option remaining and lies directly north of the rover; leading into unknown space." (seed 2, decision 19: there were two reachable candidates, #10 and #14; it was the model's wording, not the offer's)
- The model's wording shows it uses `tries`/`stops` and the edge length; it does not see the candidates' unseen-floor estimate in these runs (the offer carries
  `unknown_m2` but the brief that shows it is robo-control's separate pull request; the lab director still runs without it).

## Tests

`test_explorer` (`director_test`: a scripted director on the plant, eight behaviours: never answers, names another frontier, answers after the wait,
an id never offered, the wrong decision, candidate 0, ends the run at the third offer, names the own pick; checks the first wait is 12 s and later ones
8 s, ids rise by one from 1, one candidate is the own pick, the wheels are at zero and the heartbeat goes on while standing, on-board offers nothing,
`gain` explores the room), `test_planner_accept` (candidates, select, the leg), `test_explore_service` (offer on `kOutCandidates`, choice as `kEvMapChoice`,
the status says who chose; a valid choice, none in time, an id never offered; on-board offers nothing), `test_explore_wire` and `test_map_command_wire`
with `sim/tests/test_explore_director_wire.py` and `test_map_command_wire.py` (the offer's and the status's bytes equal robo-control's generated classes,
the choice and the command's director are read; the gain field 10 is checked only against a generated copy that has it), `test_run_report.py`.

## What I could not establish

- The cold start of the model on the first decision (the 12 s) and any behaviour of the Mac under load; the Mac's answer time with `--think` on.
- Anything on the real floor: the rover was off and nothing here ran on it.
- Whether the director's picks help once it is told the unseen floor (robo-control's gain PR).
- A fair weight for the on-board `gain` rank.

## Settings

| key | default |
|---|---|
| `slam_explore_director` / `--explore-director onboard\|external` | onboard |
| `slam_explore_rank` / `--explore-rank nearest\|gain` | nearest |
| `slam_director_wait_ms`, `slam_director_first_wait_ms` | 8000, 12000 |
| `slam_offer_max` | 12 |
| `slam_gain_range_mm`, `slam_gain_weight_permille` | 750, 1500 |

`sim/explore_run.py --director-arg=...` (repeatable) starts the director for a twin run on the run's namespace and stops it by its PID; the run asks for it
with `--conf-set slam_explore_director=external`.
