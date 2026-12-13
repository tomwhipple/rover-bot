# Working practices for this repo

*For anyone, human or agent, making changes here. What the rover is and how it is built is the
[README](README.md) and [docs/design.md](docs/design.md); the console and bus that drive it live in
[robo-control](https://github.com/tomwhipple/robo-control), beside this checkout.*

<!-- BEGIN common-rules: the same text in biped-robot, robo-control and rover-bot (robo-control#33). Change it in all three together, with the hash in tools/check_common_rules.sh; make prepush checks it. -->
## Common rules (every robot repo)

The robot repos, [biped-robot](https://github.com/tomwhipple/biped-robot),
[robo-control](https://github.com/tomwhipple/robo-control) and
[rover-bot](https://github.com/tomwhipple/rover-bot), share this section word for word; this repo's own
rules follow it. The owner is Tom (GitHub `tomwhipple`). A change to another of these repos follows
that repo's AGENTS.md.

**Identity.** Agents on the lab server (mira) work on GitHub as `hermes-tmw`. The Mac session does its
own GitHub work under its own account once one exists.

**Worktrees.** Never work in a main checkout: it is what the owner runs. Each task gets a fresh
worktree on a new branch from the current default branch (`git fetch`, then
`git worktree add <dir> -b <branch> origin/main`), removed once its work has landed. Never reset, clean,
stash or switch branches in a worktree someone else made.

**Landing a change.**
- A change goes on a branch named `<type>/<issue>-<slug>` (`fix/41-lease-timeout`; the type is `feat`,
  `fix`, `docs`, `test`, `tools`, `infra` or the area it touches) and lands through a pull request whose
  description says `Fixes #N` (`Part of #N` when it does not finish the issue).
- Doc touch-ups (a typo, a wording fix, a corrected number) go straight to the default branch, without
  a branch or pull request, through the pre-push hook like any push.
- Before landing, rebase onto the current default branch. `make prepush` must pass on that rebased
  head, the exact tree that lands; the pull request says what it reported.
- Land by rebase or fast-forward only: `gh pr merge --rebase`, or push the tested commit to the default
  branch as a fast-forward (`git push origin <sha>:main`). No merge commits, no squash.
- Agents land their own work. An open pull request is not waiting on the owner; only `needs-owner`
  holds it. If something breaks after landing, fix it forward the same day or revert it.

**`needs-owner`.** A pull request that lists something only the owner can check before it lands (on
the robot or the bench, a print, a flash, a purchase, a look in CAD or on his Mac, a decision the repo
gives no basis for) carries the `needs-owner` label, starts its description with a
`**Tom:** <what to check>` line and is assigned to him. Agents never land a pull request labelled
`needs-owner`: the owner lands it or removes the label. A check that can wait until after landing needs
no label: land the change and put the check in the issue's **Next**.

**The gate.** `make prepush` is the gate: every check that can run off the robot. The versioned
pre-push hook, `.githooks/pre-push`, runs it before each push (a repo's hook may leave out the gates a
push cannot affect, and says so); `make hooks` turns the hook on once per clone
(`git config core.hooksPath .githooks`, which holds in every worktree). There is no CI: GitHub Actions
runs no gate. A check whose tool is missing says so or fails; it never passes silently. Never
`git push --no-verify`. `make prepush` also checks that this section is unchanged
(`tools/check_common_rules.sh`).

**Issues.** Status lives in GitHub issues and on the
[Robots project](https://github.com/users/tomwhipple/projects/4) (In Progress while someone works on
it, otherwise Todo; priorities are the owner's); documents hold the design, not status. Everything in
progress or planned has an issue, and its body has one shape: **Goal**, **Done so far** (commits, pull
requests and records linked), **Next**, **Blocked by** (what exactly, and by what), **Done when**. When
the status changes, rewrite the body; never stack dated "Updated" notes, and comment only with new
information. When the next step is the owner's, the body's first line is `**Tom:** <action>` and the
issue is assigned to him; unassign him when it is not. Work that needs his Mac (something to look at,
the game pad, macOS) gets the label `agent:mac`, not an assignment. A bloated issue is closed and split
into clear new ones. Labels shared by the three repos: `needs-owner`, `agent:daytime` (for the daytime
run), `agent:mac`, `hold` (leave it alone), `bug`, `enhancement`.

**Hardware.** Agents work on code and in simulation, on the simulated twins. A real robot (its boards,
servos, serial ports and cameras, the rover's Pi) is touched only in a session the owner has set up for
it, under this repo's hardware rules; scheduled and unattended runs never touch it. Anything else that
needs the robot is the owner's next step. Tests and simulations never reach a real robot or the lab's
bus: they use a bus namespace and ports of their own.

**Wiring.** Every circuit board can be unplugged and replaced: a wire reaches a board through a connector
(a header for a crimped housing, a screw terminal, a binding post, a spade tab), never soldered to it.
Choose parts big enough to assemble by hand. Boards already built may keep their soldered leads until
they are replaced (biped-robot#385).

**Documents and data.** Design documents describe the current design only: no "was X, now Y"; history
is in git, and dated records go where this repo keeps them. Recorded data (sessions, video, crash
records) is never committed, except a small example a document needs. A local tool gets a native
window or a terminal, never a web UI.
<!-- END common-rules -->

## This repo

The rover: firmware for the aLaMode (`firmware/`), `roverd`, `rovercam` and the old CLI for the Pi
(`pi/`), the simulated twin (`sim/`) and the description the console reads (`robo/robot.json`). The
[README](README.md) has the layout.

## Camera images stay on the local network

The owner's rule, 2026-12-11: no image of a floor session leaves his local network without his approval
([docs/privacy.md](docs/privacy.md): what is enforced, the audit of what connects where, and what is not). For anyone
working here:

- An agent whose model is in the cloud never opens a camera picture (a JPEG, a video, a frame or crop in a container such as
  `frames.bin`, a screenshot that shows one). It works with a local model (Ollama on the lab server or the Mac), or with
  computed measures, and reports in text. The project hook (`.claude/settings.json`, `tools/image_guard.py`) refuses the rest.
- Every tracked picture, video or container of frames is a row of `tools/tracked_images.tsv` (`make image-guard`, in the
  gate). An agent never adds a `camera` row, never writes the approval files
  (`~/.config/robo-control/image-egress-approved`, `~/.config/image-egress/approved`): those are the owner's.
- `make slam-fetch`, `pull-maps`, `deploy` and `pi-bench` refuse a `PI_HOST` that is not on the local network.

## The rover on hardware

- `make deploy`, `make deployed`, `make upload`, `make firmware-deps`, `make hw-check`, `make drive-check`, `make console
  SIM=0` and anything over ssh to `rover.local` reach the real rover: hardware, under the common rules
  above. Everything else builds and runs on this machine, against the twin.
- On the Pi, everything of the rover's that keeps running (`roverd`, `rovercam`, any later service) runs
  as `robot`, the service account: no login, no sudo, only the hardware groups. Never as a login
  account (`tw`, `claw`); those build and deploy.
- The rover's limits (PWM cap, drive timeout, approach limit, low-pack refusal) are enforced in the firmware,
  in `firmware/rover/rover_core.cpp`, which the twin runs too; nothing on the bus overrides them.
  `make hw-check` needs the drive motors unpowered (it sends nothing unless the firmware reports
  `LOW_PACK`) and pans the head across `--pan-min`..`--pan-max` (default -60..+60).
  `make drive-check` needs them powered and the wheels off the ground with a person watching: it sends nothing
  without `--wheels-up`, and turns the wheels.

## robo-control beside this checkout

The adapter builds against robo-control's `core/` and `schemas/`, and the Python checks run in
robo-control's venv, from the checkout `ROBO_CONTROL_DIR` names (default `../robo-control`). Work that
needs both repos follows each repo's own rules, and neither repo's tests gate the other: robo-control's
gate builds the rover checkout beside it (its `robots.json`) with `make robo-control` and runs its own
tests against the twin, with `ROBO_CONTROL_BUILD` naming a build directory of its own checkout (its
`make robots-test` runs this repo's `make test` on demand): gates in several robo-control worktrees run
from this checkout at once. So what builds against robo-control goes under `ROBO_CONTROL_BUILD`, what does not is
renamed into place when rebuilt, and a test's scratch files are its own (README, Use).

## Gate

The Pi's programs (`pi/`) are Linux-only: they are built and tested on Linux, and on the Mac `make pi`,
`pi-test`, `roverslam-test` and `slam-cv-test` say SKIPPED, `make robo-control` (so `generated`) leaves out
roverslam and `tidy` checks only the firmware core and roverd, each saying so. The rest runs on both.

`make prepush` (`tools/prepush.sh`) first checks the common rules above (`make common-rules`) and the tracked pictures
(`make image-guard`), then
builds and runs every check that can run off the rover: compile, tests, cppcheck, clang-tidy, mypy;
the README's "Pre-push hook" section has the steps, the logs and the switches. `make hooks` turns on
the pre-push hook that runs it. `ROVER_HOOK_SKIP` skips a step for one push and says so loudly: name
the skipped step in the pull request.
On the lab server (host mira) the hook runs the gate only through `~/code/claude-runs/bin/rover-gate`
(a private network namespace, ESP-IDF's cmake, robo-gate's slots; `ROVER_GATE` names another wrapper)
and refuses the push if the wrapper is missing; run a gate by hand with `rover-gate -C <checkout>`.
