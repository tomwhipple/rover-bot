"""sim/keep_failed.py on made-up run directories: no twin, no simulator."""
import os
import pathlib
import subprocess
import sys
import types

import pytest

SIM = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(SIM))

import keep_failed  # noqa: E402


@pytest.fixture
def dest(tmp_path, monkeypatch):
    d = tmp_path / "kept"
    monkeypatch.setenv(keep_failed.ENV, str(d))
    return d


def _run_dir(tmp_path, name="go_home0"):
    root = tmp_path / name
    (root / "chain").mkdir(parents=True)
    (root / "chain" / "roverslam.log").write_text("log\n")
    return root


def _fixture(root, fails):
    """What a module-scoped fixture does: run, yield, then its tests fail `fails` times before the teardown."""
    request = types.SimpleNamespace(session=types.SimpleNamespace(testsfailed=3))
    with keep_failed.on_failure(request, "test_made_up") as runs:
        runs.add(root)
        runs.facts(root, end=(1, "parked"), phases=["approach"])
        request.session.testsfailed += fails


def test_a_pass_keeps_nothing(tmp_path, dest):
    _fixture(_run_dir(tmp_path), 0)
    assert not dest.exists()


def test_a_failure_keeps_the_run_and_its_facts(tmp_path, dest, capsys):
    with pytest.warns(UserWarning, match="its run is kept in"):
        _fixture(_run_dir(tmp_path), 1)
    (entry,) = dest.iterdir()
    assert entry.name.endswith("-test_made_up")
    assert (entry / "go_home0" / "chain" / "roverslam.log").read_text() == "log\n"
    facts = (entry / "facts.txt").read_text()
    assert "phases: ['approach']" in facts and "parked" in facts and "load when kept" in facts
    assert str(entry) in capsys.readouterr().out


def test_the_waits_for_a_cpu_are_in_the_facts(tmp_path, dest):
    root = _run_dir(tmp_path)
    (root / "chain" / "starved.txt").write_text("the test: waited 0.2 s\nSTARVED rover_twin: waited 0.9 s\n")
    with pytest.warns(UserWarning):
        _fixture(root, 1)
    (entry,) = dest.iterdir()
    assert "  chain/starved.txt: STARVED rover_twin: waited 0.9 s\n" in (entry / "facts.txt").read_text()


def test_a_run_that_raises_is_kept_and_raises_as_before(tmp_path, dest):
    request = types.SimpleNamespace(session=types.SimpleNamespace(testsfailed=0))
    with pytest.warns(UserWarning), pytest.raises(AssertionError, match="no known way home"):
        with keep_failed.on_failure(request, "test_made_up") as runs:
            runs.add(_run_dir(tmp_path))
            raise AssertionError("no known way home")
    (entry,) = dest.iterdir()
    assert "no known way home" in (entry / "facts.txt").read_text()


def test_a_large_file_is_left_out(tmp_path, dest, monkeypatch):
    monkeypatch.setattr(keep_failed, "MAX_FILE_BYTES", 100)
    root = _run_dir(tmp_path)
    (root / "chain" / "frames.bin").write_bytes(b"x" * 101)
    with pytest.warns(UserWarning, match="1 files left out"):
        _fixture(root, 1)
    (entry,) = dest.iterdir()
    assert not (entry / "go_home0" / "chain" / "frames.bin").exists()
    assert (entry / "go_home0" / "chain" / "roverslam.log").exists()
    assert "frames.bin" in (entry / "facts.txt").read_text()


def test_the_newest_are_kept_and_only_marked_directories_are_deleted(tmp_path, dest):
    for i in range(keep_failed.KEEP + 3):
        old = dest / ("20200101T0000%02dZ-abc-test_made_up" % i)
        old.mkdir(parents=True)
        (old / keep_failed.MARKER).write_text("")
    unmarked = dest / "19990101T000000Z-not-ours"
    unmarked.mkdir()
    (dest / "a-file").write_text("")
    with pytest.warns(UserWarning):
        _fixture(_run_dir(tmp_path), 1)
    ours = sorted(d.name for d in dest.iterdir() if (d / keep_failed.MARKER).is_file())
    assert len(ours) == keep_failed.KEEP
    assert ours[0].startswith("20200101T000004Z") and not ours[-1].startswith("2020")   # the oldest four went
    assert unmarked.is_dir() and (dest / "a-file").is_file()


def test_an_unwritable_target_prints_one_line_and_does_not_raise(tmp_path, monkeypatch, capsys):
    blocker = tmp_path / "a-file"
    blocker.write_text("")
    monkeypatch.setenv(keep_failed.ENV, str(blocker / "kept"))   # (under a file: not even root can make it)
    _fixture(_run_dir(tmp_path), 1)
    out = capsys.readouterr().out
    assert out.startswith("keep_failed: ") and out.count("\n") == 1


def test_under_pytest_a_failing_module_is_kept_and_a_passing_one_is_not(tmp_path):
    """The real pytest: the failure count is seen at the module fixture's teardown, also when the last test passes."""
    template = """
import keep_failed, pytest

@pytest.fixture(scope="module")
def result(request, tmp_path_factory):
    with keep_failed.on_failure(request, __name__) as runs:
        runs.add(tmp_path_factory.mktemp(__name__))
        yield 1

def test_first(result):
    assert result == %d

def test_last(result):
    pass
"""
    (tmp_path / "test_bad.py").write_text(template % 2)
    (tmp_path / "test_good.py").write_text(template % 1)
    env = dict(os.environ, PYTHONPATH=str(SIM), PYTHONDONTWRITEBYTECODE="1", **{keep_failed.ENV: str(tmp_path / "kept")})
    env.pop("PYTEST_ADDOPTS", None)
    done = subprocess.run([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", "--basetemp", str(tmp_path / "base"),
                           "test_bad.py", "test_good.py"], cwd=tmp_path, env=env, capture_output=True, text=True)
    assert "1 failed, 3 passed" in done.stdout, done.stdout + done.stderr
    (entry,) = (tmp_path / "kept").iterdir()
    assert entry.name.endswith("-test_bad") and str(entry) in done.stdout, done.stdout


def test_under_pytest_a_failing_test_with_its_own_run_is_kept_under_its_name(tmp_path):
    """The real pytest and the fixture kept_run: the test's failure is counted by its function fixture's teardown."""
    template = """
import pytest
from keep_failed import kept_run

def test_passes(tmp_path, kept_run):
    kept_run.add(tmp_path)

@pytest.mark.parametrize("scenario", ["tour_a"])
def test_fails(tmp_path, kept_run, scenario):
    kept_run.add(tmp_path)
    (tmp_path / "roverslam.log").write_text("log")
    assert False

def test_passes_after_it(tmp_path, kept_run):
    kept_run.add(tmp_path)
"""
    (tmp_path / "test_own.py").write_text(template)
    env = dict(os.environ, PYTHONPATH=str(SIM), PYTHONDONTWRITEBYTECODE="1", **{keep_failed.ENV: str(tmp_path / "kept")})
    env.pop("PYTEST_ADDOPTS", None)
    done = subprocess.run([sys.executable, "-m", "pytest", "-q", "-p", "no:cacheprovider", "--basetemp", str(tmp_path / "base"),
                           "test_own.py"], cwd=tmp_path, env=env, capture_output=True, text=True)
    assert "1 failed, 2 passed" in done.stdout, done.stdout + done.stderr
    (entry,) = (tmp_path / "kept").iterdir()
    assert entry.name.endswith("-test_own-test_fails_tour_a") and str(entry) in done.stdout, done.stdout
    (kept,) = [d for d in entry.iterdir() if d.is_dir()]
    assert (kept / "roverslam.log").read_text() == "log"
