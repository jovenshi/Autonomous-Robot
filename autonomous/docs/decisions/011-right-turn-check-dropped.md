# 011: No right-turn check in the baseline

- **Date:** 2026-11-30
- **Status:** decided

## Decision

The baseline drops the old rule "RIGHT voted with no opening seen →
SAFE_STOP". It can come back later as an option: the new side-camera mount
(001) sees the junction opening on the right.

## Why

The rule relied on the old side camera's opening cue, which no longer exists.

## Affects

- DESIGN.md: DECIDE; "Turn service" options for later.
- `ADVANCE_AFTER_OPENING_S` and the opening cue leave the design.
