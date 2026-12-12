#!/usr/bin/env python3
"""Which pre-push gates a push needs: the rule applied, and what it skipped (rover-bot#183; modelled on robo-control's tools/gate_plan.py).

    python3 -I tools/gate_plan.py [--base origin/main] <gate> [<gate> ...]

Prints the gates to run, one line, then `rule: <name>: <why>` and, when gates were skipped, `skipped: <gates> (<why>)`; both of those
go to stderr, so a script reads the first line alone. The decision is `plan()`, a pure function of the changed paths.

One rule: a push whose diff against the base touches only documents (see is_document) skips the gates that build or run code
(BUILD_AND_RUN_GATES below, each with the reason it cannot read a document). Everything else runs: host, opencv-test, cppcheck, tidy
and mypy, and the steps before the gates in tools/prepush.sh (common-rules, image-guard, generated, the firmware host build) are not
this tool's to skip. It fails safe: any file that is not a recognised document (a Makefile, mk/, tools/, pi/, sim/, firmware/, a
Markdown file in a code directory, a new directory or file type), a diff that cannot be read, an empty diff, or a base that is not
there, means every gate. PREPUSH_ALL=1 (tools/prepush.sh) forces every gate without calling this tool.
"""
from __future__ import annotations

import argparse
import subprocess
import sys

# gate -> why a document cannot reach it. Checked by reading the tests and makefiles (2026-12-11): the only mentions of docs/ in
# code are comments and docstrings that name a record; no test, build rule or program opens a file under docs/ or a Markdown file.
BUILD_AND_RUN_GATES = {
    "sim-test": "runs the simulated twin, roverd, roverslam and pytest on sim/ and pi/: none reads docs/",
    "roverd-test": "roverd's own pytest suite: none reads docs/",
    "roverslam-test": "roverslam's unit tests: none reads docs/",
    "slam-cv-test": "roverslam's OpenCV tests, built from pi/slam sources: none reads docs/",
    "pi-test": "compiles and runs pi/ programs under sanitizers and the shell tests of tools/ and pi/: none reads docs/",
    "cross-gate": "cross-builds the Pi's programs from pi/ sources",
    "sketch-compile": "compiles the Arduino sketch from firmware/",
}

DOC_SUFFIXES = (".md", ".png", ".jpg", ".jpeg", ".svg")
MANIFEST = "tools/tracked_images.tsv"   # the tracked-image manifest: it moves with the pictures in docs/ (make image-guard reads it)


def is_document(path: str) -> bool:
    """A path none of BUILD_AND_RUN_GATES reads, by an allowlist (anything not named here is not a document, so a new directory or
    file type runs everything): a Markdown, PNG, JPEG or SVG file under docs/, a Markdown file in the repository root, and the
    tracked-image manifest. `..`, an absolute path, or a Markdown file anywhere else (pi/, sim/, tools/, firmware/) is no document."""
    if path.startswith("/") or ".." in path.split("/"):
        return False
    if path == MANIFEST:
        return True
    if path.startswith("docs/"):
        return path.lower().endswith(DOC_SUFFIXES)
    return "/" not in path and path.endswith(".md")


def plan(changed: list[str] | None, gates: list[str]) -> tuple[list[str], str, list[str]]:
    """(gates to run, rule applied, gates skipped) for the changed paths (None: the diff could not be read)."""
    if changed is None:
        return list(gates), "full: the diff against the base could not be read", []
    changed = [p for p in changed if p]
    if not changed:
        return list(gates), "full: no changed file against the base", []
    other = [p for p in changed if not is_document(p)]
    if other:
        return list(gates), f"full: {len(other)} changed file(s) are not documents (first: {other[0]})", []
    skipped = [g for g in gates if g in BUILD_AND_RUN_GATES]
    run = [g for g in gates if g not in BUILD_AND_RUN_GATES]
    return run, f"docs-only: {len(changed)} changed file(s), all under docs/ or Markdown in the root (or the image manifest)", skipped


def changed_paths(base: str) -> list[str] | None:
    """The files changed on this branch since it left `base`, with renames split into a delete and an add (a file moved into docs/
    is still a file gone from where code is). None when git cannot say."""
    try:
        out = subprocess.run(["git", "diff", "--name-only", "--no-renames", f"{base}...HEAD"],
                             capture_output=True, text=True, timeout=60, check=True).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    return out.splitlines()


def main(argv: list[str]) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--base", default="origin/main")
    ap.add_argument("gates", nargs="+")
    args = ap.parse_args(argv)
    run, rule, skipped = plan(changed_paths(args.base), args.gates)
    print(" ".join(run))
    print(f"rule: {rule}", file=sys.stderr)
    if skipped:
        print(f"skipped: {' '.join(skipped)} (they build or run code; nothing in a document reaches them)", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
