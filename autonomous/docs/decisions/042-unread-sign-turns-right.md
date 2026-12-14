# 042: An unread sign turns right

- **Date:** 2026-12-14
- **Status:** decided (the owner's call)

## Decision

With no sign or an unread one at DECIDE (`SignType.NONE` or no vote), the
robot turns right: `DEFAULT_ACTION` = `"RIGHT"`. After a PAUSE is served, DECIDE
goes straight on (CROSS) whatever `DEFAULT_ACTION` is.

## Why

The owner chose a right turn as the fallback for the final (replacing
decision 004's STRAIGHT, which waited on an instructor policy that never came).
A served PAUSE used to share the fallback; the final's scoring sheet says a
Pause stops 3-5 s and then proceeds straight, so it no longer depends on it.

## Affects

- `config.DEFAULT_ACTION`, `behavior/state_machine.choose_action`.
- DESIGN.md: `choose_action`, DECIDE's row, "Other sign actions", the
  behaviour config table; the open question on UNKNOWN's policy is closed.
- A right turn needs `road_yaw` anchored this run, as for a RIGHT sign
  ("no road direction" otherwise).
