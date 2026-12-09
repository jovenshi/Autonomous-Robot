# Autonomous robot

Raspberry Pi 5 robot that drives a mat course: it straddles the yellow centre
line, reads signs and handles junctions. All robot code is in `autonomous/`;
the top-level scripts and `manual/` are older bench tools.

- Run tests from `autonomous/`. While working, run only the test files the change
  touches (`python -m pytest test/test_x.py`). Run the full suite once before each
  commit, and always with `./run_tests.sh` (about 1 minute: parallel workers, then
  the `realtime` timing tests alone); never `python -m pytest test`, which takes
  twice as long. Some tests need the Pi
  (picamera2, I2C, serial); say which ones you could not run.
- Every tunable lives in `autonomous/config.py`. Values marked MEASURED come from
  the robot; never invent one. Leave it unmeasured and say how to measure it.

## Coding rules

- No function over 100 lines; break longer ones down.
- No new helper function or variable without first checking whether one already exists.
- Preserve the architecture unless explicitly asked to change it.
- Test before merging.
- Don't guess or invent functions or variables.
- If you don't know exactly what the code needs to be, ask.

## Where things are written down

- `autonomous/docs/DESIGN.md` is the design: the single source of truth for how
  the robot works and what is planned. Change it in the same commit as the code it
  describes. Describe the current design, not its history.
- `autonomous/docs/BUILD_STATUS.md` is the log of where the code differs from
  DESIGN.md or breaks the coding rules.
- `autonomous/docs/decisions/` holds one short note per settled decision. Read the
  relevant ones before planning; don't reopen a decision without asking. Add a note
  when a decision is made (copy `000-template.md`).
- `autonomous/docs/course/` holds the course briefs (PDFs). When a task follows a
  brief, read the brief itself.

## How work is done

- One phase or plan step per session, on its own branch, ending in a pull request
  for review. Don't push to `main` or merge.
- Stop and ask before deleting files, changing the architecture, or choosing
  between designs the docs leave open.
