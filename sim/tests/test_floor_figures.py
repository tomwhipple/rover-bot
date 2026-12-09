"""The twin's carpet wheels against the real rover's speed and turning on the carpet, 2026-12-06 (robo-control#10).

The figures and their tolerances are sim/floor_figures.py's (each with the recording and the measure it comes from); the setting is
sim/wheel_model.py's carpet-2026-12-06, fitted to them (docs/2026-12-09-twin-fit.md). Simulated time only: the twin's own drive on
sim/rover.xml, no firmware, no clock, so the numbers are the same on every run.
"""
import pathlib
import sys

SIM = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))
import floor_figures as ff  # noqa: E402
import wheel_model  # noqa: E402


def test_carpet_wheels_match_the_floor_figures():
    """Straight speed and curve, forward and reverse, and the pivot rates both ways at 0.45 and 0.55 (and 0.35, 0.70) within tolerance."""
    tw = ff.twin_figures(ff.SETTING)
    out = []
    for f in ff.FIGURES:
        print("%-14s recorded %8.3f twin %8.3f tol %6.3f" % (f.key, f.value, tw[f.key], f.tol))
        if abs(tw[f.key] - f.value) > f.tol:
            out.append("%s: twin %.3f, recorded %.3f +- %.3f (%s)" % (f.key, tw[f.key], f.value, f.tol, f.source))
    assert not out, "\n".join(out)


def test_the_done_when_levels_are_covered():
    """robo-control#10's 'done when': straight speed and both pivots at 0.45 and 0.55 are among the figures held."""
    have = {(f.mode, f.level, f.what) for f in ff.FIGURES}
    for level in (0.45, 0.55):
        assert ("fwd", level, "speed") in have
        assert ("pivot_l", level, "turn") in have
        assert ("pivot_r", level, "turn") in have


def test_left_breakaway_holds_a_pivot_start_and_leaves_lines_alone():
    """The left breakaway stops the 0.35 left pivot (without it the twin turns it like a right one) and changes neither a straight
    line's curve nor a right pivot by more than half a degree a second."""
    w = wheel_model.WHEELS[ff.SETTING]
    free = wheel_model.Wheels(w.left, w.right, w.drag_n, w.scrub_nm, w.delay_s, 0.0)
    held = ff.drive_run(w, "pivot_l", ff.PWM[0.35])[1]
    unheld = ff.drive_run(free, "pivot_l", ff.PWM[0.35])[1]
    assert abs(held) < 3.0 and unheld > 10.0, (held, unheld)
    for mode in ("fwd", "rev", "pivot_r"):
        for level in (0.45, 0.55):
            a = ff.drive_run(w, mode, ff.PWM[level])[1]
            b = ff.drive_run(free, mode, ff.PWM[level])[1]
            assert abs(a - b) < 0.5, (mode, level, a, b)
