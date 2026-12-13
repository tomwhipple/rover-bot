"""make slam-run and make slam-runs-lab against a lab session made here (rover-bot#163 step 7), never the real ones.

The session is robo-control's own test session (tests/test_logger_runs.py's record_session): the logger records the
fake rover's record (robo/testing/record_fake.py) with the mast camera's numbered frames beside it. `make slam-run`
must write the run's directory as the rover itself would have (FakeRecord.write_run_dir), byte for byte, under
SLAM_LOCAL/<id>; leave a run that is there alone and put the lab's copy beside it, compared; refuse a run with holes
unless ALLOW_HOLES=1; and tools/run_report.py must read what it wrote. Everything is in a temporary directory, HOME
included. slam-replay is not run: the fake's frames are not real JPEGs.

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
    if FAILS:
        print(f"test_slam_run: {len(FAILS)} failure(s)")
        return 1
    print("test_slam_run: ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
