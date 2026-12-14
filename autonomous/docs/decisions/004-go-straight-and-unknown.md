# 004: GO_STRAIGHT and UNKNOWN map onto our sign types

- **Date:** 2026-11-30
- **Status:** decided; UNKNOWN's fallback superseded by 042 (a right turn)

## Decision

- The course's GO_STRAIGHT is our `SignType.STRAIGHT`, which `choose_action`
  turns into `Action.STRAIGHT` (CROSS, see 005).
- The course's UNKNOWN is `SignType.NONE`, or no voted sign when DECIDE runs.
  Until the instructor gives the policy, it falls back to `DEFAULT_ACTION`
  (`"STRAIGHT"`), as `choose_action` does today.

## Why

The Week 13 brief puts every sign action under the same service contract.
These are the types the code already has, so no new enum is needed. The brief
says UNKNOWN follows "the instructor-approved fallback policy", which we don't
have yet.

## Affects

- DESIGN.md, "Turn service": PAUSE / GO_STRAIGHT / UNKNOWN table; UNKNOWN's
  policy listed under open questions.
- `behavior/state_machine.choose_action`, `config.DEFAULT_ACTION`.
