"""The twin's resolvable carpet (sim/rover_twin.py, docs/2026-12-12-drive-scale.md): the smoothed-noise field has the standard deviation and the smoothness
asked for, it is the same for the same seed, and the preset and the benchmark's option name the same things. No simulator runs here."""
import pathlib
import sys

import numpy as np
import pytest

SIM = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))

pytest.importorskip("mujoco")
import map_accuracy as ma  # noqa: E402
import rover_twin as rt  # noqa: E402


def test_blob_texture_has_the_asked_standard_deviation_and_smoothness():
    a = rt.blob_texture(128, 5.0, 1.5, 3)
    assert abs(float(a.std()) - 5.0) < 1e-6
    rough = rt.blob_texture(128, 5.0, 0.0, 3)
    # neighbouring texels of the smoothed field are alike, those of white noise are not
    assert np.corrcoef(a[:, :-1].ravel(), a[:, 1:].ravel())[0, 1] > 0.5
    assert abs(np.corrcoef(rough[:, :-1].ravel(), rough[:, 1:].ravel())[0, 1]) < 0.1


def test_blob_texture_is_repeatable_by_seed():
    assert np.array_equal(rt.blob_texture(64, 5.0, 1.5, 7), rt.blob_texture(64, 5.0, 1.5, 7))
    assert not np.array_equal(rt.blob_texture(64, 5.0, 1.5, 7), rt.blob_texture(64, 5.0, 1.5, 8))


def test_the_preset_and_the_benchmark_option_agree():
    p = rt.FLOOR_PRESETS["resolvable-carpet-2026-12-12"]
    assert p["floor_look"] == "blobs"
    assert p["carpet_grain"] == rt.RESOLVABLE_GRAIN and p["carpet_blob"] == rt.RESOLVABLE_BLOB
    assert "resolvable-carpet-2026-12-12" in ma.RESOLVABLE_TWIN
    assert ma.RESOLVABLE_CONF["slam_cam_mount"] == "pan"
