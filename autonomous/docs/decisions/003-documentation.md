# 003: One design doc, kept in the repo

- **Date:** 2026-11-30
- **Status:** decided

## Decision

- `docs/DESIGN.md` is the only design doc and the source of truth. The live
  claude.ai design doc and the Claude project's copy are retired; the project
  reads this repo through its GitHub sync.
- `docs/BUILD_STATUS.md` is the log of where the code differs from the design or
  breaks the coding rules.
- Anything still true in `junction_plan.md` and `quiz3_plan.md` moves into
  DESIGN.md, and those two files are deleted.
- Each settled decision gets a note in `docs/decisions/`. Course briefs go in
  `docs/course/`.

## Why

Three copies of the design had drifted apart from each other and from the code.
Decisions made in chats never reached the repo, so each coding session had to be
given them by hand.

## Affects

The coding rules and these conventions are in the root `CLAUDE.md`, so every
Claude Code session loads them.
