# An operator's alignment for a join (2026-12-20, rover-bot#164 Next 3)

A map begun away from home has only its matches to place it in another map, and on many pairs they are too few or leave two answers open. The
operator can say roughly where B lies in A. This is the record of how that word is used, and of what it did on maps with a known truth. The rule
itself is in [slam.md](slam.md) (Keeping the map, "An operator's alignment") and at the top of `pi/slam/map_join.hpp`.

## 1. The choice: a check, not a weight

An alignment could have gone into the graph as one more edge with a wide sd. It does not, because the operator's error would then move every join a
little, and a wrong one would move a join that the evidence alone gets right without anyone being told. Instead the join is judged without it
first, and the alignment may only agree, refuse, or decide between what the matches leave open. So a join the evidence makes alone comes out
bit for bit the same with a good alignment, and a bad one can only refuse it (`test_map_join`, `align_strong`).

## 2. The twin's maps, with the truth known

The 20 pairs of [2026-12-14-join-twin.md](2026-12-14-join-twin.md) (two worlds, 5 maps each), offline with `slam-join --dry-run --no-home --b-from N`
(the home held out, B as if begun elsewhere). The truth is the identity. Each pair was run without an alignment, with 3 rough ones (normal errors
with sd 0.25 m an axis and 5 degrees), 3 wrong ones (1.6 m off) and one turned by 35 degrees.

| | joined without it (8 pairs) | refused without it (12 pairs) |
|---|---|---|
| no alignment | 8 joined; B's origin 0.21 to 0.62 m off, and one 2.08 m off | 0 joined |
| rough (3 a pair) | 21 of 24 joined, each the same join; 3 refused | 7 of 36 joined; B's origin 0.20 to 0.51 m off |
| wrong, 1.6 m (3 a pair) | 0 of 24 joined | 0 of 36 joined |
| turned, 35 degrees (1 a pair) | 0 of 8 joined | 0 of 12 joined |

- The 3 rough ones refused in the first column are all one pair (doorway, 4 and 5), which without an alignment joins with B 2.08 m wrong. The
  alignment caught it.
- Of the 29 rough ones still refused in the second column, 18 (6 pairs) had no one-place match among the 1 to 5 that agree, 10 a tie of two sets
  that both stand with the alignment ("place B more closely"), and 1 was itself too far off.
- So the alignment makes a wrong join rarer, and some refused pairs joinable. It does not make new evidence: a pair with no one-place match stays
  refused. Trying more of the matcher's candidates near where the operator put B would be the next thing to try there. (Tried the same
  night: it finds nothing, but looking B's stations up on the whole of A does: [2026-12-20-join-guided.md](2026-12-20-join-guided.md). The numbers
  of this record are without that look-up.)
- The placement is as good as the matches, 0.2 to 0.5 m at B's origin, not as good as the home marker.

## 3. The real maps

The 8 real pairs of [2026-12-14-join-maps.md](2026-12-14-join-maps.md) section 6, without an alignment, with slam-join built before and after the
change: the same output on all 8 (6 join, 2 refused as ambiguous). The two refusals have rivals with 7 and 4 claims of their own. An alignment
does not lift those: many matches hold both answers, and which are wrong is a question for the matcher. No alignment was tried on the real maps,
which have no truth to hold it to.

## 4. Synthetic maps and the new refusals

`test_map_join` (`align_*`, `service_align`): with 3 matches from one station of B, an operator 0.42 m and 8 degrees off gives B's stations at most 0.062 m
from the truth (0.615 m on the operator's word alone), and 1.5 m off is refused with a chi-square of 25.8 (34.2 where the matches place B alone).

Each new rule was taken out in a copy, one at a time, and the host test run:

- `map_join.hpp`, 17 of 18 caught by `test_map_join`: a contradiction of strong evidence passes; T replaced by the operator's; the refused transform not
  kept; any refusal lifted; no match accepted; the unchecked word used against a contradicting match; a smaller set than the evidence's; the place
  or the heading of a match not asked; a tie among the allowed; over half outside; too few matches; headings alone; too uncertain; a tie of thin sets;
  the set's fit, and B after the solve, not held to the alignment. **Not caught:** the strong-rival refusal inside `align_check`. The evidence's own rule
  refuses every strong rival in the tests first, so it is a second line of defence with no test of its own.
- The request, the service and the report, 11 of 11 caught by `test_map_join` (3) and `test_explore_service` (8): an alignment not passed on, not
  finite, over 100 m, over a turn, or counted without its flag; the transform of a contradicted join, the echo, the decision or the distance not told.

## 5. Not checked

The rover, and the live stack. The check to make: on the simulated stack with two saved maps, one begun away from home, `maprun join A B --dry-run`
without `--align` and with a good, a rough and a wrong one, then a real join with the good one. The report must carry the alignment and how far B ended
from it, the wrong one must be refused with its numbers, and A and B must be unchanged.
