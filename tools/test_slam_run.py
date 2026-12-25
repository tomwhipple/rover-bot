"""make slam-run and make slam-runs-lab against a lab session made here (rover-bot#163 step 7), never the real ones.

The session is robo-control's own test session (tests/test_logger_runs.py's record_session): the logger records the
fake rover's record (robo/testing/record_fake.py) with the mast camera's numbered frames beside it. `make slam-run`
must write the run's directory as the rover itself would have (FakeRecord.write_run_dir), byte for byte, under
SLAM_LOCAL/<id>; leave a run that is there alone and put the lab's copy beside it, compared; refuse a run with holes
unless ALLOW_HOLES=1; and tools/run_report.py must read what it wrote. `make slam-report REC=` must read the run from
the lab's sessions even beside a slam-fetch copy, and fall back to that copy, saying so, only when the lab cannot give
the run (robo-control#137 Next 3). Everything is in a temporary directory, HOME included. slam-replay is not run: the
fake's frames are not real JPEGs.

Run with robo-control's Python: ROBO_CONTROL_DIR and PY from the environment (pi-test passes them).
"""
import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
RC = Path(os.environ.get("ROBO_CONTROL_DIR", ROOT.parent / "robo-control")).resolve()
sys.path[:0] = [str(RC), str(RC / "build" / "gen" / "py"), str(RC / "tests")]

from robo import bus  # noqa: E402
from robo.testing.record_fake import FakeRecord  # noqa: E402
from test_logger_runs import assert_same_run, record_session  # type: ignore[import-not-found]  # noqa: E402

FAILS: list[str] = []


def check(ok: bool, what: str, out: str = "") -> None:
    if not ok:
        FAILS.append(what)
        print(f"FAIL: {what}" + (f"\n{out}" if out else ""))


def make(t: Path, target: str, *args: str) -> tuple[int, str]:
    env = {k: v for k, v in os.environ.items() if k not in ("MAKEFLAGS", "MFLAGS", "MAKELEVEL", "MAKEOVERRIDES")}
    env.update(HOME=str(t / "home"), ROBO_SESSIONS_DIR=str(t / "nowhere"))
    p = subprocess.run(["make", "--no-print-directory", "-C", str(ROOT), target, f"ROBO_CONTROL_DIR={RC}",
                        f"PY={os.environ.get('PY', RC / '.venv' / 'bin' / 'python')}",
                        f"SLAM_LOCAL={t / 'recordings'}", *args],
                       env=env, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=300)
    return p.returncode, p.stdout + p.stderr


def report_from_lab(t: Path, run_id: str, sess: Path, want: Path, where: str) -> None:
    """make slam-report REC= reads the run from the lab's sessions (robo-control#137 Next 3), even with a slam-fetch copy
    of it in SLAM_LOCAL; it falls back to that copy only when the lab cannot give the run, and says so (stderr and the
    report's second line). SLAM_LOCAL/<id> is a stand-in for slam-fetch's copy: the rover's own run directory
    (FakeRecord.write_run_dir), with a line added to run.txt to tell it apart. t/holed holds the same run with holes."""
    lab_runs = f"SLAM_LAB_RUNS={t / 'lab-runs'}"
    fetched = t / "fetched" / run_id
    fetched.mkdir(parents=True)
    for p in want.iterdir():
        (fetched / p.name).write_bytes(p.read_bytes())
    (fetched / "run.txt").write_text((fetched / "run.txt").read_text() + "changed=1\n")
    local = f"SLAM_LOCAL={t / 'fetched'}"
    rc, out = make(t, "slam-report", f"REC={run_id}", local, where, lab_runs, "ARGS=--no-frames")
    got = t / "lab-runs" / run_id
    check(rc == 0 and got.is_dir() and f"from the lab's sessions ({sess.name}), 0 hole(s)" in out
          and "FALLBACK" not in out and "changed=1" not in (got / "run.txt").read_text(),
          "slam-report REC=<id> reads the lab's run, not the slam-fetch copy beside it", out)
    if got.is_dir():
        files_only = t / "lab-run-files"          # the run's own files, without the report written beside them
        files_only.mkdir()
        for p in got.iterdir():
            if p.is_file():
                (files_only / p.name).write_bytes(p.read_bytes())
        try:
            assert_same_run(files_only, want)
        except AssertionError as exc:
            check(False, f"the lab's run for the report is the rover's own: {exc}")
        check((got / "report" / "report.txt").is_file(), "the report is written beside the lab's run")
    check(fetched.is_dir() and "changed=1" in (fetched / "run.txt").read_text(), "the slam-fetch copy is not touched")
    check(not [p for p in (t / "lab-runs").iterdir() if p.name.startswith(".")], "no temporary directory left in lab-runs")

    rc, out = make(t, "slam-report", "REC=last", local, where, lab_runs, "ARGS=--no-frames")
    check(rc == 0 and "extracted before" in out and f"from the lab's sessions ({sess.name})" in out,
          "a run whose sessions are finalised is not extracted again", out)

    # the lab cannot give it: holes (fall back to slam-fetch's copy, saying why), or no session at all
    holed = f"SESSIONS_DIR={t / 'holed'}"
    rc, out = make(t, "slam-report", f"REC={run_id}", local, holed, lab_runs, "ARGS=--no-frames")
    check(rc == 0 and "FALLBACK" in out and "rec/events seq 100-104" in out and str(fetched) in out
          and "rover-bot#163 step 10" in out and "from a copy of the rover's own run directory (slam-fetch)" in out,
          "a run with holes in the lab falls back to slam-fetch's copy and says so, in the report too", out)
    rc, out = make(t, "slam-report", f"REC={run_id}", local, holed, lab_runs, "ALLOW_HOLES=1", "ARGS=--no-frames")
    check(rc == 0 and "FALLBACK" not in out and "from the lab's sessions" in out and "hole(s): see lab-record.txt" in out,
          "ALLOW_HOLES=1 reports the lab's run with its holes counted", out)
    rc, out = make(t, "slam-report", f"REC={run_id}", local, where, lab_runs, "ARGS=--no-frames")
    check(rc == 0 and "0 hole(s)" in out and "extracted before" not in out,
          "a run extracted with holes is extracted again when holes are not allowed", out)
    (t / "no-sessions").mkdir()              # today's lab: no rover run recorded yet; REC=last is slam-fetch's newest
    rc, out = make(t, "slam-report", "REC=last", local, f"SESSIONS_DIR={t / 'no-sessions'}", lab_runs, "ARGS=--no-frames")
    check(rc == 0 and "FALLBACK" in out and f"reading {fetched}," in out and "from a copy of the rover's own" in out,
          "REC=last with no run in the lab falls back to slam-fetch's newest copy and says so", out)
    rc, out = make(t, "slam-report", "REC=20200101-000000", local, where, lab_runs, "ARGS=--no-frames")
    check(rc != 0 and "no session" in out and "no slam-fetch copy" in out,
          "a run neither the lab nor slam-fetch has is named as missing from both", out)
    rc, out = make(t, "slam-report", "REC=../x", local, where, lab_runs)
    check(rc != 0 and "not a run id" in out, "slam-report takes only a run id or last", out)

    # the lab's run has no meta.txt clock pair (the recorder's own lines): the report takes run.txt's, as the rover writes it
    clock = t / "clock"
    clock.mkdir()
    for p in got.iterdir():
        if p.is_file():
            (clock / p.name).write_bytes(p.read_bytes())
    (clock / "run.txt").write_text((clock / "run.txt").read_text()
                                   + "started_boot_ns=1000000000000\nstarted_wall_ns=1797100101000000000\n")
    # the fake's trace has its own columns; the report's clock is read from these rows' t_s (the rover's boot clock, s)
    (clock / "explore-trace.csv").write_text("t_s,phase,x,y,heading\n1001.0,drive,0,0,0\n1002.0,drive,0.1,0,0\n")
    (t / "no-lab").mkdir()
    res = subprocess.run([sys.executable, "-I", str(ROOT / "tools" / "run_report.py"), str(clock), "--lab-root",
                          str(t / "no-lab"), "--out", str(t / "clock-report")],
                         capture_output=True, text=True, timeout=120, stdin=subprocess.DEVNULL)
    check(res.returncode == 0 and "starts 2026-12-12 18:28:22 UTC" in res.stdout and "no lab session under" in res.stdout
          and "neither meta.txt nor run.txt" not in res.stdout,
          "the report puts a lab run on the wall clock from run.txt's started_* pair", res.stdout + res.stderr)


def view(t: Path, *args: str) -> tuple[int, str, list[str]]:
    """tools/slam_run.py view as the make targets run it: (exit code, stderr, the directories on stdout)."""
    env = dict(os.environ, HOME=str(t / "home"), ROBO_SESSIONS_DIR=str(t / "nowhere"),
               PYTHONPATH=f"{RC}:{RC / 'build' / 'gen' / 'py'}:{os.environ.get('PYTHONPATH', '')}".rstrip(":"))
    p = subprocess.run([os.environ.get("PY", str(RC / ".venv" / "bin" / "python")), str(ROOT / "tools" / "slam_run.py"),
                        "view", *args], env=env, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=300)
    dirs = [line.split(": ", 1)[1] for line in p.stdout.splitlines() if line.startswith("slam-view: /")]
    return p.returncode, p.stderr + p.stdout, dirs


def copy_run(src: Path, dst: Path) -> None:
    dst.mkdir(parents=True)
    for p in src.iterdir():
        if p.is_file():
            (dst / p.name).write_bytes(p.read_bytes())


class BadRunId(FakeRecord):
    """A robot whose rec/ messages name the run with something that is not a run id (it would name a directory)."""

    def messages(self, *a, **k):
        for key, m, t in super().messages(*a, **k):
            if getattr(m, "run_id", ""):
                setattr(m, "run_id", "../escaped")
            yield key, m, t


class BadTable(FakeRecord):
    """A record the reader cannot write as a run directory: a table named with a '/' (robo.logger.runs refuses it)."""

    def messages(self, *a, **k):
        for key, m, t in super().messages(*a, **k):
            if getattr(m, "table", ""):
                setattr(m, "table", "../odom")
            yield key, m, t


def tools_from_lab(t: Path, run_id: str, sess: Path, want: Path, where: str) -> None:
    """The other per-run tools (slam-info, slam-replay, slam-home-marker, slam-home-fix, slam-landmarks-*, slam-live,
    range-study) take REC=/RECS= through tools/slam_run.py view, as slam-report does; view's REC=last fallback reads the
    copy of the run the lab named, says so when it can only guess, falls back when a session cannot be read, and
    refuses a run id from the bus that is not one."""
    fb = t / "fetched2"                      # slam-fetch's copies: the run, a newer one, and a recording made by hand
    copy_run(want, fb / run_id)
    copy_run(want, fb / "20261212-235959")
    copy_run(want, fb / "tape-leg1")
    common = ["--cache", str(t / "lab-runs2"), "--fallback", str(fb)]
    lab = ["--sessions-dir", where.split("=", 1)[1]]

    rc, out = make(t, "slam-info", f"REC={run_id}", where, f"SLAM_LAB_RUNS={t / 'lab-runs2'}", f"SLAM_LOCAL={fb}")
    check(rc == 0 and f"{t / 'lab-runs2' / run_id}" in out and "FALLBACK" not in out,
          "slam-info REC=<id> reads the lab's run", out)
    rc, out = make(t, "slam-info", "REC=tape-leg1", where, f"SLAM_LAB_RUNS={t / 'lab-runs2'}", f"SLAM_LOCAL={fb}")
    check(rc == 0 and "FALLBACK" in out and "a recording's name" in out and f"reading {fb / 'tape-leg1'}," in out,
          "slam-info REC=<a hand recording> reads slam-fetch's copy and says so", out)

    # several runs at once, in the order asked (slam-home-fix, slam-landmarks-*, slam-live, range-study)
    rc, out, dirs = view(t, run_id, "tape-leg1", "last", *common, *lab)
    check(rc == 0 and dirs == [str(t / "lab-runs2" / run_id), str(fb / "tape-leg1"), str(t / "lab-runs2" / run_id)],
          "view gives each run's directory in order: the lab's, the hand recording's copy, the lab's last", out)
    rc, out, dirs = view(t, run_id, "20200101-000000", *common, *lab)
    check(rc != 0 and "no slam-fetch copy" in out, "view fails when any run has no directory", out)
    rc, out, dirs = view(t, "a/b", *common, *lab)
    check(rc != 0 and "not a run id or a recording's name" in out and not dirs, "view takes no path", out)

    # (a) REC=last whose lab run has holes: that run's copy, not the newest copy
    rc, out, dirs = view(t, "last", *common, "--sessions-dir", str(t / "holed"))
    check(rc == 0 and dirs == [str(fb / run_id)] and f"the lab's last run is {run_id}" in out and "hole" in out,
          "REC=last with holes in the lab falls back to the copy of that run, not the newest copy", out)
    # REC=last with no run in the lab: the newest copy, said to be a guess
    rc, out, dirs = view(t, "last", *common, "--sessions-dir", str(t / "no-sessions"))
    check(rc == 0 and dirs == [str(fb / "20261212-235959")] and "the lab named no last run" in out,
          "REC=last with no run in the lab reads the newest copy and says it is not a run the lab saw", out)

    # (b) a session the reader fails on (here a table named with a '/', which it refuses): a fallback naming the error
    record_session(t / "corrupt", BadTable(run=(5.0, 25.0)), 30.0)
    rc, out, dirs = view(t, run_id, *common, "--sessions-dir", str(t / "corrupt"))
    check(rc == 0 and dirs == [str(fb / run_id)] and "FALLBACK" in out
          and "reading the lab's sessions failed: ValueError" in out,
          "a session the reader fails on falls back to the copy, naming the error", out)
    check(not [p for p in (t / "lab-runs2").iterdir() if p.name.startswith(".")] and (t / "lab-runs2" / run_id).is_dir(),
          "a failed extract leaves no temporary directory and the run extracted before in place")

    # (c) a run id from the bus that is not one is never used as a directory
    record_session(t / "badid", BadRunId(run=(5.0, 25.0)), 30.0)
    rc, out, dirs = view(t, "last", *common, "--sessions-dir", str(t / "badid"))
    check("not a run id: '../escaped'" in out and not (t / "escaped").exists()
          and not (t / "lab-runs2" / ".." / "escaped").exists() and dirs == [str(fb / "20261212-235959")],
          "a run id from the bus that is not one is refused, not used as a directory", out)

    # sessions whose manifests list no such run are not read (the run is then not in the lab)
    rc, out, dirs = view(t, "20261212-182900", *common, *lab)
    check(rc != 0 and "list no such run" in out, "the manifests answer for a run they do not list", out)


def main() -> int:
    with tempfile.TemporaryDirectory(prefix="slam-run-test.") as tmp:
        t = Path(tmp)
        (t / "home").mkdir()
        # a clean session: one exploring run, 20 s, 4 s of record either side
        fake = FakeRecord(run=(5.0, 25.0))
        sess = record_session(t / "sessions", fake, 30.0)
        (run_id,) = fake.source_runs
        want = t / "want"
        fake.write_run_dir(want, run_id)
        where = f"SESSIONS_DIR={t / 'sessions'}"

        rc, out = make(t, "slam-runs-lab", where)
        check(rc == 0 and run_id in out and "holes 0" in out and sess.name in out, "slam-runs-lab lists the run", out)

        rc, out = make(t, "slam-run", "REC=last", where)
        got = t / "recordings" / run_id
        check(rc == 0 and got.is_dir(), "slam-run REC=last writes SLAM_LOCAL/<id>", out)
        if got.is_dir():
            try:
                assert_same_run(got, want)
            except AssertionError as exc:
                check(False, f"the run directory is the rover's own: {exc}")
            check("slam-info" in out or "frames" in out, "slam-run says what the run holds (slam-info)", out)
        check(not [p for p in (t / "recordings").iterdir() if p.name.startswith(".")], "no temporary directory left")

        # a run already there (a slam-fetch copy) is left alone: the lab's copy goes beside it and is compared
        if got.is_dir():                     # as if the rover's own copy had a line the lab's has not
            (got / "run.txt").write_text((got / "run.txt").read_text() + "changed=1\n")
        before = (got / "run.txt").read_text() if got.is_dir() else ""
        rc, out = make(t, "slam-run", f"REC={run_id}", where, f"SESSION={sess.name}")
        lab = t / "recordings" / f"{run_id}-lab"
        check(rc == 0 and lab.is_dir(), "slam-run beside an existing run writes <id>-lab", out)
        check(got.is_dir() and (got / "run.txt").read_text() == before, "the existing run is not touched")
        check("differs: run.txt" in out and "only in" not in out, "the two copies are compared", out)
        rc, out = make(t, "slam-run", f"REC={run_id}", where)
        check(rc != 0 and "nothing written" in out, "slam-run refuses when <id> and <id>-lab are both there", out)

        # a run that no session holds; a session that does not exist
        rc, out = make(t, "slam-run", "REC=20200101-000000", where)
        check(rc != 0 and "no session" in out, "slam-run names a run outside every session's time", out)
        rc, out = make(t, "slam-run", "REC=last", where, "SESSION=no-such-session")
        check(rc != 0 and "no session 'no-such-session'" in out, "slam-run names a missing session", out)
        rc, out = make(t, "slam-run", "REC=../x", where)
        check(rc != 0 and "not a run id" in out, "slam-run takes only a run id or last", out)
        rc, out = make(t, "slam-run", "REC=last", where, f"SESSION={sess.name}", f"SLAM_LOCAL={t / 'named'}")
        check(rc == 0 and (t / "named" / run_id).is_dir() and not (t / "named" / "last").exists(),
              "REC=last with SESSION=name writes the newest run of that session under its id", out)

        # the rover's report reads the run as it reads a slam-fetch copy (no lab frames: none are real)
        p = subprocess.run([sys.executable, "-I", str(ROOT / "tools" / "run_report.py"), str(got), "--no-frames",
                            "--lab-root", str(t / "nowhere"), "--out", str(t / "report")],
                           capture_output=True, text=True, timeout=120, stdin=subprocess.DEVNULL)
        check(p.returncode == 0 and (t / "report" / "report.txt").is_file() and "RUN REPORT" in p.stdout,
              "tools/run_report.py reads the run", p.stdout + p.stderr)

        # a session with holes: refused, naming them, unless ALLOW_HOLES=1
        lost = set(range(100, 105))
        holed = record_session(t / "holed", FakeRecord(run=(5.0, 25.0)), 30.0,
                               skip=lambda k, m: bus.topic_of(k)[1] == "rec/events" and m.header.seq in lost)
        dest = f"SLAM_LOCAL={t / 'holed-out'}"
        rc, out = make(t, "slam-run", "REC=last", f"SESSIONS_DIR={t / 'holed'}", dest)
        check(rc != 0 and "rec/events seq 100-104" in out and "ALLOW_HOLES=1" in out, "a run with holes is refused", out)
        check(not (t / "holed-out").exists() or not any((t / "holed-out").iterdir()), "nothing written for a refused run")
        rc, out = make(t, "slam-run", "REC=last", f"SESSIONS_DIR={t / 'holed'}", dest, "ALLOW_HOLES=1")
        wrote = [p for p in (t / "holed-out").iterdir()] if (t / "holed-out").is_dir() else []
        check(rc == 0 and len(wrote) == 1 and "rec/events seq 100-104" in (wrote[0] / "lab-record.txt").read_text(),
              "ALLOW_HOLES=1 writes the run with its holes listed", out)
        check(holed.is_dir(), "the session is still there")

        report_from_lab(t, run_id, sess, want, where)
        tools_from_lab(t, run_id, sess, want, where)
    if FAILS:
        print(f"test_slam_run: {len(FAILS)} failure(s)")
        return 1
    print("test_slam_run: ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
