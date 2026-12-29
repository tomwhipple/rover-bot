"""Keep the run directory of a failed live test, outside the worktree (rover-bot#149).

A live test's run is in a pytest temporary directory, which is soon gone, and worktrees are deleted. When a test that reads the run fails, or the run
itself raises, the run directories are copied to $ROVER_FAILED_RUNS (default ~/rover-data/failed-gate-runs), into
<UTC time>-<git short sha>-<test module>[-<test>]/, with facts.txt (what the runs came to, the load and the runs' starved.txt). The newest KEEP entries stay; only a directory
with this code's marker file in it is ever deleted. A passing test costs nothing: nothing is read or written. Nothing here raises: a failure to
keep is one printed line.

    with keep_failed.on_failure(request, "test_x") as runs:     # in the module-scoped fixture
        root = tmp_path_factory.mktemp("x")
        runs.add(root)                                           # as soon as it is made
        runs.facts(root, end=..., phases=...)                    # when the run has them
        yield result

A test that makes its run itself takes the fixture kept_run (imported from here) and says `kept_run.add(tmp_path)`.
"""
import contextlib
import datetime
import os
import pathlib
import re
import shutil
import subprocess
import typing
import warnings

import pytest

ENV = "ROVER_FAILED_RUNS"
MARKER = ".rover-failed-run"
KEEP = 30
MAX_FILE_BYTES = 200 * 1000 * 1000


class Runs:
    """The run directories a fixture made, and what is known of each."""

    def __init__(self) -> None:
        self.runs: "dict[pathlib.Path, dict[str, object]]" = {}

    def add(self, root) -> None:
        self.runs.setdefault(pathlib.Path(root), {})

    def facts(self, root, **facts: object) -> None:
        self.add(root)
        self.runs[pathlib.Path(root)].update(facts)


def destination() -> pathlib.Path:
    return pathlib.Path(os.environ.get(ENV) or "~/rover-data/failed-gate-runs").expanduser().resolve()


def _sha() -> str:
    try:
        return subprocess.run(["git", "-C", str(pathlib.Path(__file__).resolve().parent), "rev-parse", "--short", "HEAD"],
                              check=True, capture_output=True, text=True, timeout=10).stdout.strip() or "nogit"
    except Exception:  # noqa: BLE001
        return "nogit"


def _load() -> str:
    try:
        return "%.1f %.1f %.1f (1, 5, 15 min) on %s CPUs" % (*os.getloadavg(), os.cpu_count())
    except (OSError, AttributeError):
        return "unknown"


def _copy(src: pathlib.Path, dst: pathlib.Path) -> "list[str]":
    """Copies the files under src, links as links; returns a line for each one left out."""
    left: "list[str]" = []

    def unread(exc: OSError) -> None:
        left.append("%s: %s" % (exc.filename, exc))

    for here, dirs, files in os.walk(src, onerror=unread):
        there = dst / os.path.relpath(here, src)
        there.mkdir(parents=True, exist_ok=True)
        for name in files + [d for d in dirs if os.path.islink(os.path.join(here, d))]:
            f = pathlib.Path(here) / name
            try:
                if f.is_symlink():
                    os.symlink(os.readlink(f), there / name)
                elif not f.is_file():
                    left.append("%s: not a regular file" % f)
                elif f.stat().st_size > MAX_FILE_BYTES:
                    left.append("%s: %d bytes, over the limit" % (f, f.stat().st_size))
                else:
                    shutil.copyfile(f, there / name)
            except OSError as exc:
                left.append("%s: %s" % (f, exc))
    return left


def _prune(dest: pathlib.Path, newest: pathlib.Path) -> None:
    """Deletes all but the newest KEEP of the entries this code made (by name, which begins with the time)."""
    ours = sorted((d for d in dest.iterdir() if not d.is_symlink() and d.is_dir() and (d / MARKER).is_file() and d != newest), key=lambda d: d.name)
    for d in ours[:max(0, len(ours) - (KEEP - 1))]:
        shutil.rmtree(d, ignore_errors=True)


def keep(runs: Runs, module: str, why: str) -> "pathlib.Path | None":
    """Copies the run directories and writes facts.txt; the entry made, or None (and one line saying why, unless there was no run)."""
    try:
        if not runs.runs:
            return None
        dest = destination()
        dest.mkdir(parents=True, exist_ok=True)
        stem = "%s-%s-%s" % (datetime.datetime.now(datetime.timezone.utc).strftime("%Y%m%dT%H%M%SZ"), _sha(), module)
        entry, n = dest / stem, 1
        while entry.exists():
            n += 1
            entry = dest / ("%s-%d" % (stem, n))
        entry.mkdir()
        (entry / MARKER).write_text("made by sim/keep_failed.py, which may delete this directory\n")   # first: a partial copy counts too
        lines = ["module: %s" % module, "why: %s" % why, "load when kept: %s" % _load()]
        for root, facts in runs.runs.items():
            lines.append("\nrun %s (from %s)" % (root.name, root))
            lines += ["  %s: %r" % kv for kv in facts.items()]
            for f in sorted(root.rglob("starved.txt")):   # (sim/starved.py: how long each program waited for a CPU)
                lines += ["  %s: %s" % (f.relative_to(root), line) for line in f.read_text(errors="replace").splitlines()]
        (entry / "facts.txt").write_text("\n".join(lines) + "\n")   # before the copies, which may fill the disk
        left = [line for root in runs.runs for line in _copy(root, entry / root.name)]
        if left:
            with open(entry / "facts.txt", "a") as fh:
                fh.write("\nleft out:\n" + "".join("  %s\n" % line for line in left))
        _prune(dest, entry)
        message = "%s failed: its run is kept in %s%s" % (module, entry, " (%d files left out, see facts.txt)" % len(left) if left else "")
        print(message)
        warnings.warn(message, stacklevel=2)   # (in pytest's summary whichever test failed)
        return entry
    except Exception as exc:  # noqa: BLE001
        print("keep_failed: the run of %s could not be kept: %s" % (module, " ".join(str(exc).split())))
        return None


@contextlib.contextmanager
def on_failure(request: typing.Any, module: str) -> "typing.Iterator[Runs]":
    """Around a fixture's run and its yield: keeps the runs when it raises, or when a test failed before its teardown.

    `module` names the entry: the test module, and the test too when the fixture is the test's own."""
    runs = Runs()
    failed = request.session.testsfailed
    try:
        yield runs
    except Exception as exc:
        keep(runs, module, "the run raised %s: %s" % (type(exc).__name__, str(exc)[-6000:]))
        raise
    n = request.session.testsfailed - failed
    if n > 0:
        keep(runs, module, "%d test(s) using the run failed" % n)


@pytest.fixture
def kept_run(request: typing.Any) -> "typing.Iterator[Runs]":
    """For a test that makes its run itself: `kept_run.add(tmp_path)` keeps that directory, under the module's and the test's name, if it fails."""
    name = "%s-%s" % (request.module.__name__, re.sub(r"[^A-Za-z0-9_]+", "_", request.node.name).strip("_"))
    with on_failure(request, name) as runs:
        yield runs
