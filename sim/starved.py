"""Was a live run short of the CPU? Measured by the kernel, written down, and answered with one more run, said out loud.

The live chain (twin, roverd, roverslam, the test's own client) runs in real time. On a machine whose cores are taken, its threads wait on the run
queue: frames are rendered late or reach roverslam late, commands stop for a moment, and the run is then not a measurement of the rover's
software. Linux counts that wait for every thread (/proc/PID/task/TID/schedstat, the second number: nanoseconds runnable and not running), so
nothing has to be guessed from a test's result.

`Watch` samples that count for every process of a run, twice a second, and writes what it saw to OUT/starved.txt. In each window the number kept is
the longest wait of any ONE thread of the process (the renderer has one thread per core: a sum over them would say nothing). `measured()` runs a
run and, when a Watch of it says it was starved, warns with the numbers and runs it ONCE more, whatever the first came to; the second is judged as it is.
It never looks at a test's outcome: a run that was not starved is judged as it is, so a real fault fails as before, and a fault met on a starved
run is met again on the second.
"""
import glob
import os
import pathlib
import threading
import typing
import warnings

PERIOD_S = 0.5
# A window in which one thread waited this long for a CPU is a late one: a frame period is 0.067 s, the bus's Intents are 0.05 s apart.
LATE_S = 0.1
# A run is starved with this share of late windows in any one of its processes, or with one wait this long (the explorer takes a state older than
# 0.5 s for no state, and the front end has lost its floor by then).
STARVED_SHARE = 0.05
STARVED_WAIT_S = 0.4

WATCHES: "list[Watch]" = []  # every Watch of this process, oldest first


def thread_waits(pid):
    """{thread: seconds it has waited on a run queue since it began}; empty when the process is gone or the kernel does not count."""
    out = {}
    for f in glob.glob("/proc/%d/task/*/schedstat" % pid):
        try:
            with open(f) as fh:
                out[f] = int(fh.read().split()[1]) / 1e9
        except (OSError, ValueError, IndexError):
            continue
    return out


def program(proc):
    """The name of a Popen's program, as the report prints it."""
    args = [str(a) for a in proc.args]
    return next((pathlib.Path(a).stem for a in args if a.endswith(".py")), pathlib.Path(args[0]).name)


class Tally:
    """The windows of one process."""

    def __init__(self, name):
        self.name = name
        self.windows = self.late = 0
        self.waited_s = self.worst_s = 0.0
        self.last: "dict[str, float] | None" = None

    def add(self, waits):
        if self.last is not None and waits:
            # (a thread that began within the window counts from 0: all it waited is new)
            w = max(v - self.last.get(k, 0.0) for k, v in waits.items())
            self.windows += 1
            self.waited_s += w
            self.worst_s = max(self.worst_s, w)
            self.late += w > LATE_S
        if waits:
            self.last = waits

    def starved(self):
        return self.worst_s > STARVED_WAIT_S or (self.windows > 0 and self.late > STARVED_SHARE * self.windows)

    def line(self):
        return "%s%s: waited %.1f s for a CPU, at most %.2f s in one window of %.1f s, over %.1f s in %d of %d" % (
            "STARVED " if self.starved() else "", self.name, self.waited_s, self.worst_s, PERIOD_S, LATE_S, self.late, self.windows)


class Watch(threading.Thread):
    """Watches the processes `procs` (a list of Popen that may grow while the run goes on) and this one, until stop()."""

    def __init__(self, procs, out):
        super().__init__(name="starved-watch", daemon=True)
        self.procs, self.out = procs, pathlib.Path(out)
        self.tallies = {os.getpid(): Tally("the test")}
        self.done = threading.Event()
        WATCHES.append(self)
        self.start()

    def sample(self):
        for p in list(self.procs):
            if p.pid not in self.tallies:
                self.tallies[p.pid] = Tally(program(p))
        for pid, t in self.tallies.items():
            t.add(thread_waits(pid))

    def run(self):
        while not self.done.wait(PERIOD_S):
            self.sample()

    def stop(self):
        """Ends the watch and writes its report; to be called before the run's processes are stopped."""
        if self.done.is_set():
            return
        self.done.set()
        self.join()
        (self.out / "starved.txt").write_text("".join(t.line() + "\n" for t in self.tallies.values()))

    def starved(self):
        """The lines of the processes that were starved; empty when none was."""
        return [t.line() for t in self.tallies.values() if t.starved()]


T = typing.TypeVar("T")


def measured(run: "typing.Callable[[int], T]", what: str) -> T:
    """run(1), or run(2) when the first was starved of the CPU (whatever it came to: see the module's comment). `run` makes its own directory
    for the number it is given."""
    mark = len(WATCHES)
    failed: "Exception | None" = None
    result: typing.Any = None
    try:
        result = run(1)
    except Exception as exc:  # noqa: BLE001  (raised again below unless the run was starved)
        failed = exc
    starved = [line for w in WATCHES[mark:] for line in w.starved()]
    if not starved:
        if failed is not None:
            raise failed
        return typing.cast(T, result)
    warnings.warn("%s: THE RUN WAS STARVED OF THE CPU (load %.0f) and is made once more; it had %s. %s" % (
        what, os.getloadavg()[0], "failed: %s" % str(failed)[:200] if failed is not None else "ended", "; ".join(starved)), stacklevel=2)
    return run(2)


def directory(base, n):
    """A directory of its own for run n of a test."""
    d = pathlib.Path(base) / ("run%d" % n)
    d.mkdir()
    return d
