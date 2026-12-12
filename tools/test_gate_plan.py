#!/usr/bin/env python3
"""A table of changed-file sets against the gates that run (tools/gate_plan.py), with the fail-safe cases; run: python3 -I tools/test_gate_plan.py"""
import os
import pathlib
import subprocess
import sys
import tempfile
import unittest

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gate_plan  # noqa: E402

# the gates tools/prepush.sh queues on the lab server
GATES = ["sketch-compile", "cross-gate", "host", "sim-test", "roverd-test", "roverslam-test", "slam-cv-test", "pi-test",
         "opencv-test", "cppcheck", "tidy", "mypy"]
ALWAYS = ["host", "opencv-test", "cppcheck", "tidy", "mypy"]
SKIPPED_FOR_DOCS = [g for g in GATES if g in gate_plan.BUILD_AND_RUN_GATES]

DOCS_ONLY = [
    (["docs/gate-cost.md"], "a document"),
    (["docs/2026-12-11-floor-model.md", "docs/figs/a.png", "docs/figs/b.JPG", "docs/figs/c.svg", "docs/figs/d.jpeg"], "documents and pictures"),
    (["AGENTS.md", "README.md"], "Markdown in the root"),
    (["docs/new/deeper/x.md", "tools/tracked_images.tsv"], "a new docs subdirectory, and the manifest"),
]
FULL = [
    (["tools/prepush.sh"], "a script"),
    (["docs/gate-cost.md", "tools/gate_cost.py"], "a document and a script"),
    (["Makefile"], "the Makefile"),
    (["mk/test.mk", "docs/x.md"], "mk with a document"),
    (["pi/slam/main.cpp"], "code"),
    (["pi/README.md"], "Markdown in a code directory"),
    (["sim/tests/README.md"], "Markdown under a test directory"),
    (["tools/notes.md"], "Markdown under tools"),
    (["docs/data.csv"], "a file type that is not an allowlisted document"),
    (["docs/run.sh"], "a script under docs"),
    (["docs/x.md", "docs/figs/y.png.sh"], "a document and a script that ends like a picture"),
    (["docs/../tools/prepush.sh"], "a path with .."),
    (["/etc/passwd"], "an absolute path"),
    (["README.txt"], "a root file that is not Markdown"),
    (["docs"], "a bare docs"),
    (["docs.md/x"], "a directory that looks like a document"),
    (["firmware/rover/rover.ino", "docs/a.md"], "firmware with a document"),
    (["AGENTS.md", "tools/check_common_rules.sh"], "the common rules' checker"),
    ([".github/workflows/x.yml"], "a new directory"),
]


class Plan(unittest.TestCase):
    def test_docs_only_skips_exactly_the_build_and_run_gates(self):
        for paths, why in DOCS_ONLY:
            with self.subTest(why):
                run, rule, skipped = gate_plan.plan(paths, GATES)
                self.assertTrue(rule.startswith("docs-only"), rule)
                self.assertEqual(skipped, SKIPPED_FOR_DOCS)
                self.assertEqual(sorted(run + skipped), sorted(GATES))
                for g in ALWAYS:
                    self.assertIn(g, run)

    def test_everything_else_runs_every_gate(self):
        for paths, why in FULL:
            with self.subTest(why):
                run, rule, skipped = gate_plan.plan(paths, GATES)
                self.assertEqual(run, GATES)
                self.assertEqual(skipped, [])
                self.assertTrue(rule.startswith("full"), rule)

    def test_an_unreadable_or_empty_diff_runs_every_gate(self):
        for changed in (None, [], [""], ["", ""]):
            with self.subTest(repr(changed)):
                run, rule, skipped = gate_plan.plan(changed, GATES)
                self.assertEqual((run, skipped), (GATES, []))
                self.assertTrue(rule.startswith("full"), rule)

    def test_the_gates_that_always_run_are_never_in_the_skip_list(self):
        self.assertEqual(set(gate_plan.BUILD_AND_RUN_GATES) & set(ALWAYS + ["common-rules", "image-guard", "lint", "mypy", "generated"]), set())

    def test_the_order_of_the_gates_is_kept(self):
        run, _, _ = gate_plan.plan(["docs/a.md"], GATES)
        self.assertEqual(run, [g for g in GATES if g not in SKIPPED_FOR_DOCS])


class Git(unittest.TestCase):
    """changed_paths against a real repository: a base that is not there, and a rename out of code into docs/."""

    def git(self, cwd, *args):
        env = dict(os.environ, GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@t", GIT_COMMITTER_NAME="t", GIT_COMMITTER_EMAIL="t@t")
        for k in [k for k in env if k.startswith("GIT_") and k not in ("GIT_AUTHOR_NAME", "GIT_AUTHOR_EMAIL", "GIT_COMMITTER_NAME", "GIT_COMMITTER_EMAIL")]:
            del env[k]
        subprocess.run(["git", *args], cwd=cwd, env=env, check=True, capture_output=True)

    def test_a_missing_base_is_unreadable(self):
        with tempfile.TemporaryDirectory() as d:
            self.git(d, "init", "-q")
            old = os.getcwd()
            os.chdir(d)
            try:
                self.assertIsNone(gate_plan.changed_paths("origin/main"))
            finally:
                os.chdir(old)

    def test_a_file_moved_into_docs_still_counts_as_code_gone(self):
        with tempfile.TemporaryDirectory() as d:
            self.git(d, "init", "-q", "-b", "main")
            pathlib.Path(d, "docs").mkdir()
            pathlib.Path(d, "tool.md").write_text("x\n" * 50)
            pathlib.Path(d, "pi").mkdir()
            pathlib.Path(d, "pi", "a.cpp").write_text("int main() { return 0; }\n" * 20)
            self.git(d, "add", "-A")
            self.git(d, "commit", "-q", "-m", "base")
            self.git(d, "checkout", "-q", "-b", "work")
            self.git(d, "mv", "pi/a.cpp", "docs/a.md")
            self.git(d, "commit", "-q", "-m", "move")
            old = os.getcwd()
            os.chdir(d)
            try:
                paths = gate_plan.changed_paths("main")
            finally:
                os.chdir(old)
            self.assertEqual(sorted(paths or []), ["docs/a.md", "pi/a.cpp"])
            self.assertTrue(gate_plan.plan(paths, GATES)[1].startswith("full"))


if __name__ == "__main__":
    unittest.main()
