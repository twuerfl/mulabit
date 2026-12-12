# Base projects of the method tests

Copies of the public examples `legacy`, `varieze` and `vtail4` as they were
before the sizing with tested materials (2026-12-16): generic glass and
carbon, PVC foam, one environment, spar positions and lay-ups as entered.

Tests of a **method** (optimizer, lay-up, modes, masses, loads by hand) start
from these files and change what they need, so a new sizing of an example
does not move their numbers. Tests of an **example** (checks clean, runs
without errors, limits kept) read `examples/`.

Do not edit them together with the examples. Public data only (SOURCES.md of
the examples).
