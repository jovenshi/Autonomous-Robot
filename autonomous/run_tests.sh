#!/bin/sh
# The whole suite, faster: everything but the realtime tests on parallel
# workers (pytest-xdist), then the realtime tests alone, as they time the
# code and fail when the other workers load the CPU. Extra arguments go to
# both runs. `python -m pytest test` still runs it all in one process.
cd "$(dirname "$0")" || exit 1
python -m pytest test -n auto -m "not realtime" "$@" || exit 1
python -m pytest test -m realtime "$@"
