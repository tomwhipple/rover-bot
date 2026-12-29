"""The home marker on the map and the path history for a late console, on the simulated twin, with the NEW PAN HEAD, camera alone (rover-bot#226, #149).

The same run and checks as test_home_trail_twin.py (the old mast, which stays as it is), made with the mount the rover has now: the lens 119 mm up and level,
the pattern-free floor of slam_drive.mount_floor, no range sensor but the camera (`slam_range_sensor = none`; the sonar is gone). The three checks of
the trail and of the status are the old test's own functions; the staging pose is checked against the NEW head's detector window (the staging distance is
0.62 m, the driven path's staging point 0.38 to 1.08 m from the marker: pi/slam/mount_geometry.hpp), not the old mast's 0.62 to 1.3 m. About five minutes
on the CPU. Nothing here is a real drive.
"""
import math
import pathlib
import sys

import pytest

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))

if sys.platform != "linux":
    pytest.skip("roverslam is a Linux program: its tests run on Linux", allow_module_level=True)

import keep_failed  # noqa: E402
import starved  # noqa: E402
import test_home_trail_twin as old  # noqa: E402
from test_home_trail_twin import (  # noqa: E402,F401  (collected here, with this module's `result`)
    test_a_console_that_joins_late_gets_a_trail_as_long_as_the_distance_driven,
    test_the_late_console_hears_that_the_map_began_at_home,
    test_the_trail_is_pushed_without_being_asked,
)

pytestmark = pytest.mark.xdist_group("slam_live")

STAGE_MIN_M = 0.38   # the new head's detector window less the near edge (MountGeometry::home_retrace_min_m)
STAGE_MAX_M = 1.08   # ... and its far end (home_retrace_max_m)


def _new_head_config(slam_drive):
    twin_extra, slam = slam_drive.mount_floor("new", list(slam_drive.NEW_MOUNT_TWIN) + ["--floor-preset", slam_drive.OLD_FLOOR_PRESET], dict(slam_drive.NEW_MOUNT_SLAM))
    return tuple(twin_extra), dict(slam, slam_range_sensor="none")


@pytest.fixture(scope="module")
def result(request, tmp_path_factory):
    with keep_failed.on_failure(request, "test_home_trail_twin_new_head") as runs:
        yield starved.measured(lambda n: old._run(tmp_path_factory, runs, _new_head_config), "home trail, new head")


def test_go_home_says_where_the_staging_pose_is(result):
    staged = result["staged"]
    if not staged:
        pytest.skip("in %d tries the rover always came back from its exploring run to within 2 m of the marker, saw it and drove straight at it: "
                    "no staging pose was chosen, so none could be in the status" % result["go_home_tries"])
    m = staged[0]
    d = math.hypot(m.home_stage_x_m, m.home_stage_y_m)
    print("new head: staging pose in the status: (%.2f, %.2f) m, %.2f m from the marker; phase %r" % (m.home_stage_x_m, m.home_stage_y_m, d, m.home_phase))
    # The ring's places are 0.62 m out; a staging pose on the driven path is the trail point nearest 0.62 m within the window the detector finds the marker in
    assert STAGE_MIN_M <= d <= STAGE_MAX_M, (m.home_stage_x_m, m.home_stage_y_m, d)
    assert m.home_phase in ("approach", "search")
    after = result["after_end"]
    assert not after.home_stage_valid and after.home_stage_x_m == 0.0 and after.home_stage_y_m == 0.0, "a run that ended still has a staging pose"
    assert result["slam_alive"]
