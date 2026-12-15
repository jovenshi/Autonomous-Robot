# 053: Lane Centering speaks an offset and its recovery

- **Date:** 2026-12-15
- **Status:** decided (the owner's choices; the limits are start values, not measured)

## Decision

- In Lane Centering only, the announcer says "Correcting left" or "Correcting
  right" once the fused lane lateral has been past `OFF_CENTRE_M` (0.05 m) for
  `OFF_CENTRE_S` (0.3 s), then "Centred" once it has been within `CENTRED_M`
  (0.025 m) for `CENTRED_S` (0.5 s).
- The direction is the way it steers back: right of the line (lateral +)
  says "Correcting left".
- Only in LANE_FOLLOW outside a junction pass and not during the recovery
  pivot (SEARCH is another state). Elsewhere the check starts again, silent.
- The phrases are in `STATE_PHRASES` (`CORRECTING_LEFT`, `CORRECTING_RIGHT`,
  `CENTRED`) and queue like the other action phrases.

## Why

- Station 3's audio score covers "recovery actions"; the offset starts
  (left- and right-offset recovery) had no phrase.
- **Limits:** from the recorded spread on straights (69 logs at 0.3,
  settled LANE_FOLLOW, lane conf ≥ 0.9, 4,630 rows): |lateral| median 0.9 cm,
  p95 3.1 cm; rows past 4 cm (1.4%) are almost all one-frame glitches of up to
  0.23 s. The owner chose 5 cm / 2.5 cm over 4 / 2 (which would also hear a
  5 cm start) and 3.5 / 1.5 (which would speak on plain straights).
- **Hysteresis and hold times:** the 2.5-5 cm gap and the holds keep it from
  repeating at either limit; the 0.3 s hold ignores the glitches.
- **In the announcer:** it already gets every packet with the fused lane,
  location, state and `recovering`, so the control loop and `UiPacket` are
  unchanged and DRIVE is no slower. Turned down: the hysteresis in
  `Behaviour` with a new packet field.
- **Lane Centering only:** DRIVE has no offset starts, and the phrases would
  delay Entering, Exiting and the sign in the queue.
- **Known:** in the simulated runs a 5 cm offset start peaks at 5.0 cm and
  says nothing.

## Affects

- Code: `config.py` (`OFF_CENTRE_M`, `OFF_CENTRE_S`, `CENTRED_M`,
  `CENTRED_S`, `STATE_PHRASES`), `ui/announcer.py` (`_note_offset`).
- Tests: `test_operator.py` (offset start each side, no chatter, silent
  elsewhere), `test_lane_centre.py` (closed-loop offset starts of ±10 and
  ±15 cm), `test_lane_search.py` (`run_straight` takes a UI queue).
- DESIGN.md: Run modes (LANE_CENTRE row), Spoken, Configuration, open
  questions.
- To measure: offset starts of 5, 10 and 15 cm left and right with a
  recording (DESIGN.md, open questions).
