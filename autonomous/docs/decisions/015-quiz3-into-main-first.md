# 015: quiz3's later commits reach main before the cleanup

- **Date:** 2026-11-30
- **Status:** decided

## Decision

1. a9c1adf (the Nov 16 work) is pushed to `quiz3`, and a PR from `quiz3` to
   `main` brings a0b641c and a9c1adf into `main`.
2. Once that is merged, `cleanup-dead-code` branches from `main` (013).
3. `turn-and-side-cam` touches only `docs/` and merges into `main` cleanly, so
   it goes in by its own PR without waiting for the cleanup (changed
   2026-11-30). After the cleanup merges, BUILD_STATUS rows 10-13 and 26-36 are
   marked fixed in a small docs commit.

## Why

`main` had PR #5 and PR #6 but not the two `quiz3` commits made after PR #5.
Some cleanup items exist only in a0b641c's code (`tools/replay_screen.py`,
`control/manual.py`). A cleanup branched from the old `main` would miss them
and conflict with `quiz3` later.

## Affects

- Branches `quiz3`, `cleanup-dead-code`, `turn-and-side-cam`.
- Until the cleanup's last commit lands, 16 code comments point to the deleted
  `quiz3_plan.md` / `junction_plan.md` (BUILD_STATUS row 23).
- The `quiz3` PR carries the 3 known `test_side.py` failures (014), stated in
  its description.
