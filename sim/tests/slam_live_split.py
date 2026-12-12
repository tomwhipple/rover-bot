"""A pytest plugin (`make sim-test` loads it: -p slam_live_split): which tests share a pytest-xdist worker (--dist loadgroup).
(Not a conftest.py: mypy checks sim/ and pi/roverd/tests together and would find two modules named conftest. Without the plugin,
`pytest sim/tests` still passes, with every slam_live test on one worker as before.)

Every module that drives the live chain (twin, roverd, roverslam on a loopback bus) marks itself `xdist_group("slam_live")`.
That one name put all of them on ONE worker: about 17 of the gate's 17 to 25 minutes, one stack after another, while the
other workers had finished (rover-bot#183). The stacks share nothing (ports, bus namespace, pty and directories of their own:
sim/slam_drive.py, `--no-imu` so no IMU lock), so the group is split here, without touching a test:

  * a module whose tests read ONE run through a module-scoped fixture (`result`) stays together, on one worker, so that
    the fixture runs once: the group is `slam_live:<module>`;
  * any other test starts its own stack, so each is its own group, `slam_live:<test>`, and any worker may take it.

How many stacks run at once is then the number of workers, which `make sim-test` computes from the cores (PYTEST_WORKERS). A
stack costs little CPU (measured with 8 at once: the twin 0.06 of a core, roverslam 0.05, roverd 0.01, the test about 0): the real-time
twin mostly waits, so the whole sim-test averages 0.8 cores and peaks at 2.7 (docs/gate-cost.md).
The longest groups are handed out first, so that no long one starts last (xdist hands out groups in collection order).
"""
import pytest

# module-scoped fixtures that only look at the built binaries, not at a run
CHEAP_MODULE_FIXTURES = {"tools"}

# Seconds of the longest groups (a gate, 2026-12-11, in the order of this table): a stale number only costs a worse order.
LONGEST_FIRST = (
    "test_go_home_twin.py",
    "test_stations_bus.py::test_kill_restart_new_map",
    "test_home_trail_twin.py",
    "test_service_runs.py",
    "test_continue_map.py",
    "test_map_bus.py",
    "test_stations_bus.py",
    "test_labeller_bus.py",
)


def _shares_a_run(item):
    for name, defs in item._fixtureinfo.name2fixturedefs.items():
        if name not in CHEAP_MODULE_FIXTURES and defs and defs[-1].scope == "module":
            return True
    return False


LAST = "test_labeller_bus.py"   # its labeller runs in the test's process, in step with roverslam: it failed (23 of 24 keyframes
# labelled, rover-bot#183) 2 runs in 3 when started at once beside seven other stacks and the other gates, and passed 3 in 3
# alone. So it is the last group handed out.


def _rank(item):
    if LAST in item.nodeid:
        return len(LONGEST_FIRST) + 1
    for i, key in enumerate(LONGEST_FIRST):
        if key in item.nodeid:
            return i
    return len(LONGEST_FIRST)


@pytest.hookimpl(tryfirst=True)
def pytest_collection_modifyitems(items):
    for item in items:
        mark = item.get_closest_marker("xdist_group")
        if mark is None or not mark.args or mark.args[0] != "slam_live":
            continue
        if _shares_a_run(item):
            group = "slam_live:" + item.module.__name__
        else:
            group = "slam_live:" + item.nodeid
        item.add_marker(pytest.mark.xdist_group(group))
    # stable: tests keep their order within a rank; only the long groups move to the front
    items.sort(key=_rank)
