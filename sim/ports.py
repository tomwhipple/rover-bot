"""Loopback ports for the twin stacks that tests start side by side (rover-bot#183).

`bind(("127.0.0.1", 0))`, read the port, close: the port is free again at once and the child that is to listen on it starts
seconds later (the twin renders first). In that time the kernel can hand the same number to any process's outgoing connection
(its ephemeral range is where bind(0) picks from too), or to another worker's bind(0): the child then fails to listen
("roverslam exited (1)", roverd's bus session error -4). reserve_port() picks outside the ephemeral range and keeps a flock on a file named
for the port for as long as this process lives, so two workers never get the same number and no outgoing connection can take it.
"""
import os
import random
import socket
import tempfile

_LOCKS: list[int] = []


def _ephemeral_low() -> int:
    try:
        with open("/proc/sys/net/ipv4/ip_local_port_range") as f:
            return int(f.read().split()[0])
    except (OSError, ValueError, IndexError):
        return 32768


def reserve_port() -> int:
    """A loopback TCP port that is free now, outside the ephemeral range, and reserved for this process until it exits."""
    import fcntl
    lock_dir = os.path.join(tempfile.gettempdir(), "rover-bot-ports-%d" % os.getuid())
    os.makedirs(lock_dir, exist_ok=True)
    high = _ephemeral_low() - 1
    low = max(1025, high - 12000)
    if high <= low:                       # no room below the ephemeral range: the kernel's choice is all there is
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            return s.getsockname()[1]
    for _ in range(200):
        port = random.randint(low, high)
        fd = os.open(os.path.join(lock_dir, str(port)), os.O_CREAT | os.O_RDWR, 0o600)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            os.close(fd)
            continue                      # another process of ours holds it
        try:
            with socket.socket() as s:
                s.bind(("127.0.0.1", port))
        except OSError:
            os.close(fd)                  # something outside the tests listens on it
            continue
        _LOCKS.append(fd)                 # held until this process exits
        return port
    raise RuntimeError("no free port in %d..%d after 200 tries" % (low, high))
