# 013: Dead code and duplicates removed in their own PR first

- **Date:** 2026-11-30
- **Status:** decided (the list of deletions needs approval before work starts)

## Decision

The dead code and duplicates in BUILD_STATUS are removed in a small PR of its
own, before the turn work. Every deletion is listed for approval first.

## Why

The dropped side-lane fusion is still wired through the types, fusion, health,
display and config. Removing it before the turn work keeps the turn PRs small
and stops new code from building on it.

## Affects

- BUILD_STATUS rows 10-13 and 26-36 (the approved list).
