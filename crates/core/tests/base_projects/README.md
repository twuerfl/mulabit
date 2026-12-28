# Base projects of the method tests

Copies of the public examples `legacy`, `varieze` and `vtail4` as they were
before the sizing with tested materials (2026-12-16): generic glass and
carbon, PVC foam, one environment, spar positions and lay-ups as entered.

Tests of a **method** (optimizer, lay-up, modes, masses, loads by hand) start
from these files and change what they need, so a new sizing of an example
does not move their numbers. Tests of an **example** (checks clean, runs
without errors, limits kept) read `examples/`.

`legacy` was changed once (2026-12-27): the corrected panel checks made three
entered lay-ups too weak. With the smallest change that holds, the core of
`wing_box_skin` is 7 mm (before 6), of `control_skin` 4 mm (3), and
`fuselage_rear_longeron` is solid (before with 6 mm core; RF 0.41 against
crimping beside the cutout). The first two are the results of the optimizer
with only these core thicknesses free. Now every component holds except the
forward fuselage and the carry-through beside the canopy cutout: they stay
below RF 1 on purpose, as the infeasible start of the optimizer tests. Without the
cutout all components hold; that is the start of the tests that fix every zone
but a few.

`legacy/LEGACY_HONEYCOMB_PROJECT.json` is the example with carbon fabric, UD and
honeycomb as it was before the sizing of 2026-12-27 (several zones below RF 1
with the corrected checks). The tests of the buckling sensitivities use it: they
compare derivatives of plate buckling in the box skin.

Do not edit them together with the examples. Public data only (SOURCES.md of
the examples).
