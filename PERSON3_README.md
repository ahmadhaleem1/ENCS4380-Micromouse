# Team 22 | Salsabil — M1 Person 3

**Scope:** simulator setup, original wall-follower-trap maze, testing/verification, evidence and group submission. This package does **not** replace `solver.c` or any supplied HAL files.

## Contents

- `mazes/team22_khalid_trap.txt`: original 8×8 ASCII maze compatible with the mms map format.
- `mazes/team22_khalid_trap.goal`: matching goal, `4,4,4,4`.
- `tools/person3_tools.py`: validates mms mazes, checks reachability, simulates the **supplied** left-hand wall-follower's choice rule for 500 moves, copies matching `.goal`, and compares `@MAP/@C/@END` dumps against maze walls and CRC16/CCITT.
- `PERSON3_TEST_REPORT.md`: test report to fill with **actual** mms/VM results. Leave results unverified until run.

## 1 — Add to existing repo (do not replace teammates' work)

Unzip/copy this package **into the correct Micromouse checkout**. Merge folders `mazes/` and `tools/`; put these markdown files in the root if desired. Do **not** replace `solver.c`, `mouse_hal.h`, `hal_sim.c` or any teammate's code.

All Python commands below run in the **repository root** with Python 3 installed (`python` or Windows `py`). No additional Python packages required.

## 2 — Verify the custom maze before mms

```bash
python tools/person3_tools.py verify-maze mazes/team22_khalid_trap.txt
```

Expected from independent static simulation:

- Maze: **8×8**; configured goal: **(4,4)**.
- All **64/64** cells reachable from (0,0).
- Left-hand example wall follower: **does not reach (4,4) in 500 moves**.

**Important:** This is a local grid-model check of the exact turning policy in `example_wallfollow.c`. You must still run the actual supplied example in mms to prove the requirement in the submitted environment.

## 3 — Configure the goal and mms

Before **each** test, copy the maze's matching `.goal` to the local `mm_goal.txt` in the repo root:

```bash
python tools/person3_tools.py prepare mazes/team22_khalid_trap.txt
```

This intentionally overwrites the **local ignored** `mm_goal.txt`. When selecting the next bundled maze, repeat with *that* maze. The on-screen mms goal highlighting may still show the centre; the HAL reads `mm_goal.txt`.

**Profile A: supplied wall follower** (Windows MinGW):

- Directory: the repository root
- Build: `gcc -O2 -std=c99 -o example.exe main_sim.c hal_sim.c mm_common.c example_wallfollow.c`
- Run: full absolute path to `example.exe` (or `example.exe` if your mms accepts it)

**Profile B: merged solver** (Windows MinGW):

- Directory: the repository root
- Build: `gcc -O2 -std=c99 -o solver.exe main_sim.c hal_sim.c mm_common.c solver.c`
- Run: full absolute path to `solver.exe` (or `solver.exe` if supported)

For Linux/Moodle VM, remove `.exe` and run `./example` or `./solver`. Older mms versions may need `-DMM_SIM_SINGLE_STEPS` in the build command.

**Manual demo 1:** Load `mazes/team22_khalid_trap.txt`, use Profile A, start at (0,0) facing north, run for 500 moves. Confirm the follower **does not** visit (4,4).

**Manual demo 2:** Restart mms, use Profile B (the teammates' merged code), same maze & goal. Watch **explore → home → speed run**. The solver must show flood-fill numbers with `mm_label()` and print map dumps after each phase.

## 4 — Test all five bundled mazes + custom

For every `mazes/<name>.txt`:

1. `python tools/person3_tools.py prepare mazes/<name>.txt` (requires matching `.goal`).
2. Load the **same** maze file in mms, reset to (0,0) facing north, run Profile B.
3. Confirm the configured goal is reached in explore, home is `(0,0)`, and speed run reaches goal using confirmed-open edges.
4. Confirm numeric flood-fill cell labels are shown. Take screenshots as evidence.
5. Copy **all** mms output-panel text (including the `@MAP` blocks, where available) into `logs/<name>.log`. If the panel does not expose stderr, capture the simulator process's stderr or use a terminal/tee in the Moodle VM. **Do not fabricate logs**.
6. Check the logs:

```bash
python tools/person3_tools.py check-dump mazes/<name>.txt logs/<name>.log
```

Repeat for custom maze. Compare every known `0`/`1` side; `?` means unknown and is allowed. The checker verifies the provided map-record count, CRC16, consistency, and the minimum of **three dumps**; actual navigation phases and labels must additionally be checked visually / with solver log markers.

After collecting logs for every `.txt` in `mazes/`:

```bash
python tools/person3_tools.py test-all --mazes mazes --logs logs
```

**If any check fails, notify Person 1 (wrong walls/pose/moves) or Person 2 (wrong flood, phases, dumps).** Do not silently edit a map dump.

## 5 — Moodle VM / GitHub / evidence

On Moodle VM, checkout the same **merged commit** that passed locally. Build with:

```bash
gcc -O2 -std=c99 -Wall -Wextra -o solver main_sim.c hal_sim.c mm_common.c solver.c
```

Repeat at least 4×4 and custom maze if full six-case VM testing is not feasible, but final requirement is **all six**. Capture screenshot with visible numeric flood-fill labels, save under `screenshots/m1-floodfill.png`.

Coordinate with teammates before tagging (only once, **after passing tests**). Use the team-authorized Git checkout:

```bash
git status
git add mazes/team22_khalid_trap.txt mazes/team22_khalid_trap.goal tools/person3_tools.py PERSON3_README.md PERSON3_TEST_REPORT.md
git commit -m "M1: add Person 3 maze and verification tools"
git push origin <your-branch>
# AFTER all fixes have been merged into the final branch:
git checkout main
git pull --ff-only origin main
git rev-parse HEAD
git tag M1
git push origin M1
```

`<your-branch>` is a placeholder, not a literal branch name; follow your group's branching workflow. If the `M1` tag already exists, **do not move/overwrite it** without team agreement.

Complete the group Moodle submission with: final Git commit/tag `M1`, Team Trello **M1 list link**, screenshot, and custom `.txt` + `.goal`; check Moodle cutoff. Share **actual Moodle confirmation** in team chat. If tags/files are submitted separately, follow Moodle's exact instructions. This package cannot submit for you.

## Verification scope

- ✅ Package's custom maze parser, reachability, offline wall-follower model were run.
- ✅ ASCII walls and goals are generated and verified using the included script.
- ☐ Actual mms program run (needs local mms).
- ☐ Teammates' integrated `solver.c` tested (not supplied in this chat; main branch currently shows template).
- ☐ Actual six-case map-dump logs validated.
- ☐ Moodle VM test and screenshots obtained.
- ☐ Git tag `M1` and Moodle group submission completed.
