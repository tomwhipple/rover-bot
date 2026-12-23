"""sim/starved.py: a run short of the CPU is found from the kernel's count, run once more and said so; any other run is judged as it is."""
import os
import pathlib
import subprocess
import sys
import time

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
import starved  # noqa: E402

if not pathlib.Path("/proc/self/schedstat").exists():
    pytest.skip("the kernel does not count the wait for a CPU here", allow_module_level=True)

SPIN = "import os\nos.sched_setaffinity(0, {%d})\nwhile True: pass"


def watched(tmp_path, commands, seconds):
    procs = [subprocess.Popen([sys.executable, "-c", c]) for c in commands]
    try:
        w = starved.Watch(procs, tmp_path)
        time.sleep(seconds)
        w.stop()
    finally:
        for p in procs:
            p.kill()
            p.wait()
    return w, [w.tallies[p.pid] for p in procs]


def test_two_programs_on_one_cpu_starve_each_other(tmp_path):
    cpu = max(os.sched_getaffinity(0))
    w, tallies = watched(tmp_path, [SPIN % cpu] * 2, 4.0)
    assert all(t.starved() for t in tallies), [t.line() for t in tallies]
    assert "STARVED" in (tmp_path / "starved.txt").read_text() and w.starved()


def test_a_program_that_waits_for_nothing_is_not_starved(tmp_path):
    _, (t,) = watched(tmp_path, ["import time\ntime.sleep(60)"], 2.0)
    assert t.windows >= 2 and not t.starved(), t.line()


def tally(waits):
    """A Tally of windows in which the worst thread waited `waits` seconds."""
    t, total = starved.Tally("x"), 0.0
    t.add({"a": 0.0, "b": 0.0})
    for w in waits:
        total += w
        t.add({"a": total, "b": 0.0})
    return t


def test_the_two_limits():
    assert not tally([0.02] * 100).starved()
    assert not tally([0.02] * 99 + [0.3]).starved()                               # one late window in a hundred
    assert tally([0.02] * 99 + [starved.STARVED_WAIT_S + 0.01]).starved()         # one long wait
    assert tally([0.0] * 90 + [starved.LATE_S + 0.01] * 10).starved()             # a tenth of the windows late


class FakeWatch:
    def __init__(self, lines):
        self.lines = lines

    def starved(self):
        return self.lines


def runs(monkeypatch, outcomes):
    """A run whose n-th call registers a watch that says outcomes[n][0] and returns, or raises, outcomes[n][1]; and the calls made."""
    monkeypatch.setattr(starved, "WATCHES", [])
    calls = []

    def run(n):
        calls.append(n)
        lines, what = outcomes[n - 1]
        starved.WATCHES.append(FakeWatch(lines))  # type: ignore[arg-type]
        if isinstance(what, Exception):
            raise what
        return what
    return run, calls


def test_a_run_that_was_not_starved_is_never_made_again(monkeypatch):
    run, calls = runs(monkeypatch, [([], AssertionError("a real fault")), ([], "good")])
    with pytest.raises(AssertionError, match="a real fault"):
        starved.measured(run, "x")
    assert calls == [1]
    run, calls = runs(monkeypatch, [([], "good")])
    assert starved.measured(run, "x") == "good" and calls == [1]


def test_a_starved_run_is_made_once_more_and_said_so(monkeypatch):
    run, calls = runs(monkeypatch, [(["STARVED x"], AssertionError("late")), ([], "good")])
    with pytest.warns(UserWarning, match="STARVED OF THE CPU.*late.*STARVED x"):
        assert starved.measured(run, "x") == "good"
    assert calls == [1, 2]
    run, calls = runs(monkeypatch, [(["STARVED x"], "a result nobody may use"), ([], "good")])
    with pytest.warns(UserWarning, match="STARVED OF THE CPU"):
        assert starved.measured(run, "x") == "good"
    assert calls == [1, 2]


def test_a_fault_on_the_second_run_fails_starved_or_not(monkeypatch):
    run, calls = runs(monkeypatch, [(["STARVED x"], AssertionError("one")), (["STARVED x"], AssertionError("two"))])
    with pytest.warns(UserWarning), pytest.raises(AssertionError, match="two"):
        starved.measured(run, "x")
    assert calls == [1, 2]
