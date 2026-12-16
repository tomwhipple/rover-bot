"""A rover run from the lab's sessions, for `make slam-run`, `make slam-runs-lab` and `make slam-report` (rover-bot#163,
step 7; robo-control#137 Next 3).

    tools/slam_run.py list    [--session NAME,...] [--all] [--sessions-dir DIR | --lab bus]
    tools/slam_run.py extract REC [--session NAME,...|auto] [--allow-holes] --dest DIR [--sessions-dir DIR | --lab bus]
    tools/slam_run.py view    REC [--session NAME,...|auto] [--allow-holes] --cache DIR [--fallback DIR] [--sessions-dir DIR | --lab bus]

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

What a tool reads (`view REC...`, for `REC=`/`RECS=` of slam-report, slam-info, slam-replay, slam-home-marker,
slam-home-fix, slam-landmarks-*, slam-live and range-study). Each run comes from the lab's sessions, not from a copy of
the rover's files: it is extracted into CACHE/<id> (~/rover-data/lab-runs, the lab's own, beside the map archive and the
keyframe mirror), and stdout has one line `slam-view: <directory>` per run, in the order asked. A run extracted before
is read again as it is when its sessions are all finalised and the same ones (checked before any video is fetched);
otherwise it is extracted afresh and replaces it. Sessions whose manifests list their runs without this one are not
read. Only when the lab cannot give the run (no session holds it, a session cannot be read, the run has holes and
--allow-holes is not given, or the name is not a run id but a recording made by hand) does it fall back to
FALLBACK/<name> (~/rover-data/recordings, slam-fetch's copy), and it says so on stderr in two `slam-view: FALLBACK:`
lines: why the lab could not, and that the directory is a copy of the rover's own files. For REC=last that is the copy
of the run the lab named last; when the lab names none, the newest copy, said to be that. The fallback goes when step
10 of rover-bot#163 retires slam-fetch.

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
    finalized: bool | None = None  # the logger has closed it (None: not known without reading its manifest)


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
        out.append(Session(d.name, start, end, d, bool(m.get("finalized"))))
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
            self.sessions = sorted((Session(s.id, s.start_ns, s.end_ns if s.end_ns and not s.recording else now, None,
                                            not s.recording) for s in got), key=lambda s: (s.end_ns, s.start_ns, s.id))
            self.where = f"the lab's session service ({got[0].host if got else 'no sessions'})"
        else:
            self.sessions = local_sessions(self.root)
            self.where = str(self.root)
        self._loaded: dict[tuple[str, ...], object] = {}

    def load(self, paths: list[str]):
        """robo-control's reading of the sessions (runs.load), once per set of sessions in this process."""
        key = tuple(paths)
        if key not in self._loaded:
            self._loaded[key] = _runs_module().load(paths)
        return self._loaded[key]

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


def pick_sessions(args, lab: Lab, rec_name: str | None = None) -> tuple[str, list[Session]]:
    """The run's id and the sessions to read it from (rec_name: the run asked for, default args.rec)."""
    run_id = args.rec if rec_name is None else rec_name
    if run_id != "last":
        run_time_ns(run_id)                  # a run id, nothing else, names the directory
    named = lab.named(args.session) if args.session else []
    if run_id == "last":
        recent = named or lab.recent(args.recent)
        if not recent:
            raise LookupError(f"no sessions in {lab.where}")
        rec = lab.load(lab.paths(recent, video=False))
        mine = [r for r in rec.runs if r.robot == args.robot]
        if not mine:
            which = "the given" if named else f"the newest {len(recent)}"
            raise LookupError(f"no {args.robot} run in {which} session(s) in {lab.where} "
                              f"({', '.join(s.id for s in recent)}){'' if named else '; SESSION=name reads others'}")
        run_id = mine[-1].run_id
        try:                                 # it names a directory: a run id, nothing else, as one given by hand
            run_time_ns(run_id)
        except ValueError:
            raise LookupError(f"the last {args.robot} run in {lab.where} has an id that is not a run id: "
                              f"{run_id!r}") from None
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


VIEW = "slam-view"
RETIRED_BY = "rover-bot#163 step 10 retires slam-fetch and this fallback"
NAME = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._+-]*$")   # a recording's name in SLAM_LOCAL: a run id, or a hand recording's


class NotInLab(Exception):
    """The lab cannot give the run: why, in words, and the run's id when the lab named it (REC=last)."""

    def __init__(self, why: str, run_id: str | None = None) -> None:
        super().__init__(why)
        self.run_id = run_id


def lab_record(d: Path) -> dict[str, list[str]]:
    """lab-record.txt's lines, key -> values in order (`session` comes once per session)."""
    out: dict[str, list[str]] = {}
    try:
        for line in (d / "lab-record.txt").read_text().splitlines():
            if "=" in line:
                k, v = line.split("=", 1)
                out.setdefault(k, []).append(v)
    except OSError:
        pass
    return out


def _manifest(s: Session) -> dict | None:
    if s.path is None:
        return None
    try:
        m = json.loads((s.path / "manifest.json").read_text())
    except (OSError, ValueError):
        return None
    return m if isinstance(m, dict) else None


def settled(d: Path, sessions: list[Session], allow_holes: bool) -> bool:
    """Is the run directory d, extracted before, still what the sessions give? Yes when it is a closed run, read from
    exactly these sessions (by id), and every one of them is finalised (nothing more will be written to it); and when
    it has holes, only if holes are allowed this time too. Asked before any video is fetched from the lab."""
    rec = lab_record(d)
    if rec.get("open") != ["no"] or not (d / "events.bin").is_file():
        return False
    if rec.get("holes") != ["0"] and not allow_holes:
        return False
    read = rec.get("session", [])
    paths = {os.path.realpath(p) for p in read}
    ids = {os.path.basename(p.rstrip("/")) for p in read}
    if len(read) != len(sessions):
        return False
    for s in sessions:                       # a local session by its directory; one still on the lab server by its id
        if (os.path.realpath(s.path) not in paths) if s.path is not None else (s.id not in ids):
            return False
    for s in sessions:
        fin = s.finalized
        if fin is None:
            m = _manifest(s)
            fin = bool(m and m.get("finalized"))
        if not fin:
            return False
    return True


def absent_by_manifests(sessions: list[Session], run_id: str, robot: str) -> bool:
    """Do the logger's manifests show that none of these sessions holds the run, so their bus need not be read? Yes
    when each is here, finalised, and lists its runs without this one, or has no list at all (a logger from before
    the runs were recorded, so no rec/* either)."""
    if not sessions:
        return False
    for s in sessions:
        m = _manifest(s)
        if m is None or not m.get("finalized"):
            return False
        for r in m.get("runs") or []:
            if isinstance(r, dict) and r.get("run_id") == run_id and r.get("robot", robot) == robot:
                return False
    return True


def _view_run(args, lab: Lab, run_id: str, sessions: list[Session]) -> Path:
    runs = _runs_module()
    cache = Path(args.cache).expanduser()
    final = cache / run_id
    if final.is_dir() and settled(final, sessions, args.allow_holes):
        print(f"{VIEW}: run {run_id} from the lab's sessions, extracted before into {final} (its sessions are finalised)",
              file=sys.stderr)
        return final
    if absent_by_manifests(sessions, run_id, args.robot):
        ids = [s.id for s in sessions]
        named = ", ".join(ids[:3]) + (f" and {len(ids) - 3} more" if len(ids) > 3 else "")
        raise NotInLab(f"no session in {lab.where} holds run {run_id} (the manifests of {named} list no such run)", run_id)
    paths = lab.paths(sessions, video=True)
    rec = lab.load(paths)
    try:
        run = runs.find_run(rec, run_id, args.robot)
    except LookupError as exc:
        raise NotInLab(f"{exc} ({lab.where})", run_id) from exc
    ex = runs.extract(rec, run)
    if ex.holes and not args.allow_holes:
        raise NotInLab(f"run {run_id} has {len(ex.holes)} hole(s) in the lab's record: "
                       + "; ".join(h.text() for h in ex.holes[:5]) + ("; ..." if len(ex.holes) > 5 else "")
                       + " (ALLOW_HOLES=1 reads what the lab has, with the holes listed)", run_id)
    print(f"{VIEW}: run {run_id} from {', '.join(s.id for s in sessions)} in {lab.where}"
          + (f", with {len(ex.holes)} hole(s) (lab-record.txt lists them)" if ex.holes else ""), file=sys.stderr)
    cache.mkdir(parents=True, exist_ok=True)
    tmp = cache / f".{VIEW}-{run_id}.{os.getpid()}"
    old = cache / f".{VIEW}-{run_id}.{os.getpid()}.old"
    try:
        runs.write_dir(rec, ex, tmp)
        if final.exists():
            os.rename(final, old)
        os.rename(tmp, final)
    finally:
        for d in (tmp, old):
            if d.exists():
                shutil.rmtree(d)
    return final


def view_from_lab(args, lab: Lab, name: str) -> Path:
    """The run's directory extracted from the lab's sessions into the cache (or the one extracted before, when it
    still stands). Raises NotInLab when the lab cannot give it, whatever the reason (a session that cannot be read
    too), with the run's id once the lab has named it."""
    try:
        run_id, sessions = pick_sessions(args, lab, name)
    except (LookupError, FileNotFoundError) as exc:
        raise NotInLab(str(exc)) from exc
    try:
        return _view_run(args, lab, run_id, sessions)
    except NotInLab:
        raise
    except Exception as exc:                 # noqa: BLE001 - a session that cannot be read: the lab cannot give the run
        raise NotInLab(f"reading the lab's sessions failed: {type(exc).__name__}: {exc}", run_id) from exc


def fall_back(args, name: str, why: str, run_id: str | None = None) -> Path | None:
    """slam-fetch's copy of the run, saying that it is one; None when there is none either. For REC=last it is the copy
    of the run the lab named last when it named one, else the newest copy, and it says that this is a guess."""
    root = Path(args.fallback).expanduser() if args.fallback else None
    want = run_id or (None if name == "last" else name)
    label = f"last (the lab's last run is {run_id})" if name == "last" and run_id else name
    d: Path | None = None
    if root is not None and root.is_dir():
        if want is None:
            got = sorted(p for p in root.iterdir() if p.is_dir() and RUN_ID.match(p.name))
            d = got[-1] if got else None
        elif (root / want).is_dir():
            d = root / want
    if d is None:
        where = f"; no slam-fetch copy {root / want if want else 'in ' + str(root)} either" if root is not None else ""
        print(f"{VIEW}: the lab cannot give run {label}: {why}{where}", file=sys.stderr)
        return None
    print(f"{VIEW}: FALLBACK: the lab cannot give run {label}: {why}", file=sys.stderr)
    if want is None:
        print(f"{VIEW}: FALLBACK: reading {d}, the newest slam-fetch copy (run {d.name}); the lab named no last run, so "
              f"this is the newest copy here, not a run the lab saw ({RETIRED_BY})", file=sys.stderr)
    else:
        print(f"{VIEW}: FALLBACK: reading {d}, slam-fetch's copy of the rover's own files, not the lab's record "
              f"({RETIRED_BY})", file=sys.stderr)
    return d


def view_one(args, lab: Lab | None, lab_error: str, name: str) -> Path | None:
    if name != "last" and not RUN_ID.match(name):
        return fall_back(args, name, f"{name!r} is not a run id but a recording's name (one made by hand): the lab's "
                                     "sessions hold runs, named by their start")
    if lab is None:
        return fall_back(args, name, f"cannot read the lab's sessions: {lab_error}")
    try:
        return view_from_lab(args, lab, name)
    except NotInLab as exc:
        return fall_back(args, name, str(exc), exc.run_id)
    except Exception as exc:                 # noqa: BLE001 - robo-control's reader missing, the bus: the lab cannot give it
        return fall_back(args, name, f"reading the lab's sessions failed: {type(exc).__name__}: {exc}")


def cmd_view(args, lab: Lab | None, lab_error: str = "") -> int:
    """Each run asked for, in order: `slam-view: <directory>` on stdout. 1 when any has no directory."""
    ok = True
    for name in args.recs:
        d = view_one(args, lab, lab_error, name)
        if d is None:
            ok = False
        else:
            print(f"{VIEW}: {d}")
    return 0 if ok else 1


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="tools/slam_run.py", description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("list", "extract", "view"):
        p = sub.add_parser(name)
        if name == "extract":
            p.add_argument("rec", help="the run id (20261212-212816) or last")
            p.add_argument("--dest", required=True, help="where run directories go (~/rover-data/recordings)")
            p.add_argument("--allow-holes", action="store_true")
        elif name == "view":
            p.add_argument("recs", nargs="+", metavar="rec",
                           help="run ids (20261212-212816), last, or the names of recordings made by hand")
            p.add_argument("--cache", required=True, help="where runs extracted from the lab go (~/rover-data/lab-runs)")
            p.add_argument("--fallback", default=None,
                           help="slam-fetch's runs (~/rover-data/recordings), read only when the lab cannot give the run")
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
    me = VIEW if args.cmd == "view" else "slam-run"
    if args.cmd == "extract" and args.rec != "last":
        try:
            run_time_ns(args.rec)            # a run id, nothing else, names a directory
        except ValueError as exc:
            print(f"{me}: {exc}", file=sys.stderr)
            return 1
    if args.cmd == "view":
        for r in args.recs:                  # each names a directory: a run id, last, or a plain recording's name
            if r != "last" and not NAME.match(r):
                print(f"{me}: not a run id or a recording's name: {r!r} (a run's UTC start, like 20261212-212816, last, "
                      "or the name of a recording made by hand)", file=sys.stderr)
                return 1
    try:
        lab = Lab(args.sessions_dir, None if args.lab is None else args.lab)
    except Exception as exc:                 # noqa: BLE001 - no lab service, a bus error: say so, no trace
        if args.cmd == "view":
            return cmd_view(args, None, str(exc))
        print(f"slam-run: cannot reach the sessions: {exc}", file=sys.stderr)
        return 1
    try:
        if args.cmd == "view":
            return cmd_view(args, lab)
        return (cmd_list if args.cmd == "list" else cmd_extract)(args, lab)
    except (LookupError, FileNotFoundError, ValueError, OSError) as exc:
        print(f"{me}: {exc}", file=sys.stderr)
        return 1
    finally:
        lab.close()


if __name__ == "__main__":
    sys.exit(main())
