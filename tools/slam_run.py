"""A rover run from the lab's sessions, for `make slam-run` and `make slam-runs-lab` (rover-bot#163, step 7).

    tools/slam_run.py list    [--session NAME,...] [--all] [--sessions-dir DIR | --lab bus]
    tools/slam_run.py extract REC [--session NAME,...|auto] [--allow-holes] --dest DIR [--sessions-dir DIR | --lab bus]

Runs with robo-control's Python (its venv, PYTHONPATH = the checkout and its build/gen/py), as hw-check does.
The reading is robo-control's (`robo.logger.runs`, docs/recording.md "The reader: a run from a lab session"); this
only chooses the sessions and where the run directory goes.

Which sessions (SESSION=auto, the default). A run's id is the UTC time of its start (20261212-212816). REC=<id>
reads every session whose span (the manifest's start_ns to end_ns, or now for one still recording) meets the id's
time from WINDOW_BEFORE_S before it to WINDOW_AFTER_S after it, so a run that a logger restart split across two
sessions is read whole. REC=last reads the RECENT newest sessions, takes the newest rover run in them, then reads
that run's window as for an id. SESSION=name[,name...] reads exactly those.

Where it goes. The run is written to DEST/<id> (DEST is ~/rover-data/recordings, where slam-fetch puts runs), so
slam-report, slam-replay, slam-live, slam-home-fix, the landmark tables and tools/camera_tilt.py read REC=<id> as
they do a slam-fetch copy. It never writes over a run directory: when DEST/<id> is there already (a slam-fetch copy,
the reference until step 10 retires slam-fetch), the lab's copy goes beside it as DEST/<id>-lab and the two are
compared file by file, which is the acceptance check of #163 (a run through slam-run equals its slam-fetch copy).
When DEST/<id>-lab is there too, nothing is written. The copy is written into a hidden directory in DEST and renamed
into place, so a failed extract leaves no half run under the run's name.

Where the sessions are. On the lab server (mira) they are a local directory: --sessions-dir, else
$ROBO_SESSIONS_DIR, else ~/lab-sessions/robo. Elsewhere (the Mac) `--lab bus`, the default when that directory
is missing, asks the lab's session service (robo-control docs/lab-server.md, "Session service") over the bus and
fetches the chosen sessions with their video into its cache (~/robo-sessions/lab/robo), as
`python -m robo.labsessions fetch SESSION --video` does; the extract then reads the cached copies. Listing (and
finding REC=last) fetches only the sessions' manifest and bus.mcap, a few MB each, as `labsessions fetch` without
--video does; the video comes with the extract.
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import re
import shutil
import sys
import time
from dataclasses import dataclass
from pathlib import Path

ROBOT = "rover"
RECENT = 4                       # REC=last and slam-runs-lab: the newest sessions read
WINDOW_BEFORE_S = 600            # a run id's window: its time less this (clocks, the 4 s pre-roll) ...
WINDOW_AFTER_S = 6 * 3600        # ... to its time plus this (no exploring run is longer)
RUN_ID = re.compile(r"^(\d{8}-\d{6})(-\d+)?$")
LAB_SUFFIX = "-lab"


@dataclass
class Session:
    id: str
    start_ns: int
    end_ns: int                  # now, for a session still recording
    path: Path | None            # the local directory (None: on the lab server, not fetched yet)


def run_time_ns(run_id: str) -> int:
    m = RUN_ID.match(run_id)
    if not m:
        raise ValueError(f"not a run id: {run_id!r} (a run's UTC start, like 20261212-212816, or last)")
    t = dt.datetime.strptime(m.group(1), "%Y%m%d-%H%M%S").replace(tzinfo=dt.timezone.utc)
    return int(t.timestamp()) * 1_000_000_000


def local_sessions(root: Path) -> list[Session]:
    """The sessions under root, oldest first by their end (a session still recording last)."""
    out = []
    now = time.time_ns()
    for d in sorted(root.iterdir()) if root.is_dir() else []:
        if not (d / "bus.mcap").is_file():
            continue
        try:
            m = json.loads((d / "manifest.json").read_text())
        except (OSError, ValueError):
            m = {}
        start = int(m.get("start_ns") or 0)
        end = int(m.get("end_ns") or 0)
        if not end or not m.get("finalized", True):
            end = max(end, now)
        if not start:
            start = int((d / "bus.mcap").stat().st_mtime_ns)
        out.append(Session(d.name, start, end, d))
    out.sort(key=lambda s: (s.end_ns, s.start_ns, s.id))
    return out


class Lab:
    """The sessions, here or through the lab's session service."""

    def __init__(self, sessions_dir: str | None, lab: str | None) -> None:
        self.root = Path(sessions_dir or os.environ.get("ROBO_SESSIONS_DIR") or
                         Path.home() / "lab-sessions" / "robo").expanduser()
        self.remote = lab == "bus" or (lab is None and not self.root.is_dir())
        self.client = None
        if self.remote:
            from robo.labsessions import Client
            self.client = Client()
            now = time.time_ns()
            got = self.client.list(robot=ROBOT)
            self.sessions = sorted((Session(s.id, s.start_ns, s.end_ns if s.end_ns and not s.recording else now, None)
                                    for s in got), key=lambda s: (s.end_ns, s.start_ns, s.id))
            self.where = f"the lab's session service ({got[0].host if got else 'no sessions'})"
        else:
            self.sessions = local_sessions(self.root)
            self.where = str(self.root)

    def close(self) -> None:
        if self.client is not None:
            self.client.close()

    def named(self, names: list[str]) -> list[Session]:
        by_id = {s.id: s for s in self.sessions}
        out = []
        for n in names:
            if n in by_id:
                out.append(by_id[n])
            elif not self.remote and (Path(n).expanduser() / "bus.mcap").is_file():
                p = Path(n).expanduser()
                out.append(Session(p.name, 0, 0, p))
            else:
                raise FileNotFoundError(f"no session {n!r} in {self.where}")
        return out

    def recent(self, n: int) -> list[Session]:
        return self.sessions[-n:] if n > 0 else list(self.sessions)

    def around(self, run_id: str) -> list[Session]:
        t = run_time_ns(run_id)
        lo, hi = t - WINDOW_BEFORE_S * 1_000_000_000, t + WINDOW_AFTER_S * 1_000_000_000
        return [s for s in self.sessions if s.start_ns <= hi and s.end_ns >= lo]

    def paths(self, sessions: list[Session], video: bool) -> list[str]:
        """The sessions' local directories, fetched first when they are on the lab server."""
        out = []
        for s in sessions:
            if s.path is None and self.client is not None:
                print(f"slam-run: fetching {s.id}{' with its video' if video else ''} from the lab", file=sys.stderr)
                s.path = self.client.fetch(s.id, video=video)
            out.append(str(s.path))
        return out


def _runs_module():
    from robo.logger import runs
    return runs


def cmd_list(args, lab: Lab) -> int:
    runs = _runs_module()
    sessions = lab.named(args.session) if args.session else lab.recent(0 if args.all else args.recent)
    if not sessions:
        print(f"slam-runs-lab: no sessions in {lab.where}")
        return 0
    print(f"slam-runs-lab: {len(sessions)} session(s) in {lab.where}: {', '.join(s.id for s in sessions)}")
    return runs.main(["list", *lab.paths(sessions, video=False), "--robot", args.robot])


def pick_sessions(args, lab: Lab) -> tuple[str, list[Session]]:
    """The run's id and the sessions to read it from."""
    runs = _runs_module()
    run_id = args.rec
    if run_id != "last":
        run_time_ns(run_id)                  # a run id, nothing else, names the directory
    named = lab.named(args.session) if args.session else []
    if run_id == "last":
        recent = named or lab.recent(args.recent)
        if not recent:
            raise LookupError(f"no sessions in {lab.where}")
        rec = runs.load(lab.paths(recent, video=False))
        mine = [r for r in rec.runs if r.robot == args.robot]
        if not mine:
            which = "the given" if named else f"the newest {len(recent)}"
            raise LookupError(f"no {args.robot} run in {which} session(s) in {lab.where} "
                              f"({', '.join(s.id for s in recent)}){'' if named else '; SESSION=name reads others'}")
        run_id = mine[-1].run_id
        print(f"slam-run: the last {args.robot} run is {run_id}", file=sys.stderr)
    if named:
        return run_id, named
    sessions = lab.around(run_id)
    if not sessions:
        raise LookupError(f"no session in {lab.where} spans run {run_id}'s time; SESSION=name reads one by name")
    return run_id, sessions


def compare(ref: Path, lab: Path) -> list[str]:
    """How the lab's copy differs from a slam-fetch copy: binary files byte for byte, text line for line
    (lab-record.txt is the lab's own and not compared). Empty when they are the same."""
    skip = {"lab-record.txt"}
    a = {p.name for p in ref.iterdir() if p.is_file() and p.name not in skip}
    b = {p.name for p in lab.iterdir() if p.is_file() and p.name not in skip}
    out = [f"only in {ref.name}: {n}" for n in sorted(a - b)] + [f"only in {lab.name}: {n}" for n in sorted(b - a)]
    for n in sorted(a & b):
        x, y = (ref / n).read_bytes(), (lab / n).read_bytes()
        if n.endswith((".txt", ".csv")):
            same = x.decode(errors="replace").splitlines() == y.decode(errors="replace").splitlines()
        else:
            same = x == y
        if not same:
            out.append(f"differs: {n} ({len(x)} and {len(y)} bytes)")
    return out


def cmd_extract(args, lab: Lab) -> int:
    runs = _runs_module()
    run_id, sessions = pick_sessions(args, lab)
    dest = Path(args.dest).expanduser()
    final = dest / run_id
    ref = None
    if final.exists():
        ref, final = final, dest / (run_id + LAB_SUFFIX)
        if final.exists():
            print(f"slam-run: {ref} and {final} are both there; nothing written (move one away to extract again)",
                  file=sys.stderr)
            return 1
        print(f"slam-run: {ref} is there already (a slam-fetch copy?): it is left alone; the lab's copy goes to "
              f"{final} and is compared with it", file=sys.stderr)
    print(f"slam-run: run {run_id} from {', '.join(s.id for s in sessions)} in {lab.where}", file=sys.stderr)
    paths = lab.paths(sessions, video=True)
    dest.mkdir(parents=True, exist_ok=True)
    tmp = dest / f".slam-run-{final.name}.{os.getpid()}"
    argv = ["extract", *paths, "--run", run_id, "--robot", args.robot, "--out", str(tmp)]
    rc = runs.main(argv + (["--allow-holes"] if args.allow_holes else []))
    if rc != 0:
        if tmp.exists():
            shutil.rmtree(tmp)
        if rc == runs.EXIT_HOLES:
            print("slam-run: ALLOW_HOLES=1 writes what there is, with the holes in lab-record.txt", file=sys.stderr)
        return rc
    os.rename(tmp, final)
    print(f"slam-run: {final}")
    if ref is not None:
        diffs = compare(ref, final)
        if diffs:
            print(f"slam-run: the lab's copy differs from {ref}:")
            for d in diffs:
                print(f"  {d}")
        else:
            print(f"slam-run: the lab's copy is the same as {ref} (lab-record.txt aside)")
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="tools/slam_run.py", description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("list", "extract"):
        p = sub.add_parser(name)
        if name == "extract":
            p.add_argument("rec", help="the run id (20261212-212816) or last")
            p.add_argument("--dest", required=True, help="where run directories go (~/rover-data/recordings)")
            p.add_argument("--allow-holes", action="store_true")
        else:
            p.add_argument("--all", action="store_true", help="every session, not the newest RECENT")
        p.add_argument("--session", default="", help="session names, comma- or space-separated, or auto")
        p.add_argument("--sessions-dir", default=None)
        p.add_argument("--lab", choices=("local", "bus"), default=None,
                       help="local: the sessions directory; bus: the lab's session service (default: local when the "
                            "directory is there)")
        p.add_argument("--robot", default=ROBOT)
        p.add_argument("--recent", type=int, default=RECENT)
    args = ap.parse_args(argv)
    args.session = [s for s in re.split(r"[,\s]+", args.session) if s and s != "auto"]
    try:
        lab = Lab(args.sessions_dir, None if args.lab is None else args.lab)
    except Exception as exc:                 # noqa: BLE001 - no lab service, a bus error: say so, no trace
        print(f"slam-run: cannot reach the sessions: {exc}", file=sys.stderr)
        return 1
    try:
        return (cmd_list if args.cmd == "list" else cmd_extract)(args, lab)
    except (LookupError, FileNotFoundError, ValueError, OSError) as exc:
        print(f"slam-run: {exc}", file=sys.stderr)
        return 1
    finally:
        lab.close()


if __name__ == "__main__":
    sys.exit(main())
