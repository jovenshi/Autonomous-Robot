# 012: One motion choice per update

- **Date:** 2026-11-30
- **Status:** decided (open: exactly what a stop does to hand driving)

## Decision

- The recovery pivot (`RECOVER_DEG`) is decided once, in `Behaviour.step`;
  `drive_for_state` only carries out that decision.
- Hand driving (PS5 triggers and stick in IDLE and SAFE_STOP) is an approved
  exception to "one selector": it may replace the autonomous command in
  `control_step`. A stop command must always win over it.

## Why

The brief: "the controller chooses one motion recommendation per update".
Today `Behaviour._recovering` and `drive_for_state` each test the recovery
condition. Hand driving was added on purpose for recording and repositioning.

## Affects

- `behavior/state_machine.step` / `_recovering`, `control/command.drive_for_state`,
  `main.control_step`, `control/manual.py`.
- BUILD_STATUS rows 8 and 9.
- DESIGN.md, "Turn service": motor-authority table.
