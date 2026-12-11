#!/usr/bin/env python3
"""Is a host on the local network, or approved by the operator? (docs/privacy.md, rover-bot#185)

    python3 -I tools/local_host.py <host-or-user@host> [<what is being copied>]

Exit 0 when it is; otherwise 2 with a message that names the one line the operator would add. Used by `make slam-fetch` and
`make pull-maps` (tools/pull_maps.sh) before they copy a rover's recordings or keyframes to or from a host.

The rule is robo-control's (robo/egress.py `local_host`): loopback, private, link-local and Tailscale (100.64.0.0/10)
addresses, `localhost`, names ending `.local`, `.lan` or `.ts.net`, and hosts listed in the operator's file
`~/.config/robo-control/image-egress-approved` (`host <name-or-ip>`, one per line, `#` comments; `$ROBO_IMAGE_EGRESS_APPROVED_FILE`
names another file). No name is resolved. This script only reads that file. Standard library only.
"""
import ipaddress
import os
import sys

NETS = [ipaddress.ip_network(n) for n in ("127.0.0.0/8", "10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16", "169.254.0.0/16",
                                          "100.64.0.0/10", "::1/128", "fc00::/7", "fe80::/10")]
SUFFIXES = (".local", ".lan", ".ts.net")


def approved_file() -> str:
    return os.path.expanduser(os.environ.get("ROBO_IMAGE_EGRESS_APPROVED_FILE") or "~/.config/robo-control/image-egress-approved")


def approved_hosts(path: str) -> set:
    try:
        lines = open(path, encoding="utf-8").read().splitlines()
    except OSError:
        return set()
    out = set()
    for line in lines:
        word, _, rest = line.split("#", 1)[0].strip().partition(" ")
        if word.lower() == "host" and rest.strip():
            out.add(rest.strip().lower())
    return out


def host_of(arg: str) -> str:
    """`user@host`, `host:path` and `[v6]` forms to the bare host."""
    h = arg.rsplit("@", 1)[-1]
    if h.startswith("["):
        return h[1:].split("]", 1)[0].lower()
    if h.count(":") == 1:
        h = h.split(":", 1)[0]
    return h.strip().rstrip(".").lower()


def local_host(host: str, path: str = "") -> bool:
    host = host_of(host)
    if not host:
        return False
    try:
        ip = ipaddress.ip_address(host)
    except ValueError:
        return host == "localhost" or host.endswith(SUFFIXES) or host in approved_hosts(path or approved_file())
    if isinstance(ip, ipaddress.IPv6Address) and ip.ipv4_mapped is not None:
        ip = ip.ipv4_mapped
    return any(ip in n for n in NETS) or host in approved_hosts(path or approved_file())


def main(argv: list) -> int:
    if not argv or len(argv) > 2:
        print(__doc__, file=sys.stderr)
        return 64
    host = host_of(argv[0])
    if local_host(host):
        return 0
    what = argv[1] if len(argv) > 1 else "pictures"
    print(f"{what}: refused: {host or argv[0]!r} is not on the local network (camera images stay local, docs/privacy.md). "
          f"If the operator approves it, the line `host {host or '<name-or-ip>'}` goes in {approved_file()}", file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
