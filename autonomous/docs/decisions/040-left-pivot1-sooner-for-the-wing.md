# 040: The left turn's pivot 1 starts 2 cm sooner, for the expanded wing

- **Date:** 2026-12-10
- **Status:** decided (amends 039's pivot 1 aim)

## Decision

- Pivot 1 aims for the rear axle 22 cm before the new road's line
  (`TURN_LEFT_PIVOT1_LINE_M` = 0.22, was 0.20): the side-line trigger is now
  at 0.26 m with the 0.04 m lead. The s fallback moves with it:
  `TURN_LEFT_PIVOT1_S_M` = −0.23 (was −0.21).
- `TURN_LEFT_DIAGONAL_M` stays 0.40 m (sized for 20 cm), so the turn ends
  about 2 cm nearer than before, short of the new line rather than past it.

## Why

- **The wing was expanded**, so it swings wider in pivot 1 and needs more
  room to the sign. The user asked for 2-3 cm sooner and chose 2 cm.
- **Room to the sign:** 039's sim gave a 2.8 cm sign gap at −0.23 against
  1.0 cm at −0.21, for the old outline; the expanded wing's size isn't in
  the sim. The tape trial at −0.23 (`run_20261209_235939`) put the axle
  22 cm from the line with lots of room to the sign.
- **Diagonal kept (the user's choice):** the full turn at −0.21
  (`run_20261210_001917`) ended centred on the line; in the sim it ended
  2.7 cm past, and with this change it ends 0.3 cm short, 36 cm down the arm.
  Lengthening it to 0.44 m was turned down.

## Affects

- **Config:** `TURN_LEFT_PIVOT1_LINE_M`, `TURN_LEFT_PIVOT1_S_M`.
- **DESIGN.md:** Turn service (phases, advance, the diagonal), configuration.
- **Tests:** the closed-loop left turn's comment (ends 0.3 cm short).
- **Still to check on the mat:** a full left turn with the expanded wing,
  watching the sign, and where the turn ends against the new line. With the
  line in view from about +27 cm and the trigger at 26 cm, check the log says
  pivot 1 started on the line, not on s.
