# Example VARIEZE – canard pusher with winglets

Generic two-seat canard pusher in the **configuration of the Rutan VariEze**,
from public data only. The structure is a design of this project: carbon
fabric and UD faces on honeycomb, lay-ups sized by the optimizer, not the
foam-core construction of the original.

![MULABIT GUI, project view: side, front and top view, smallest reserve factor per component, consistency checks of the VariEze example](gui_project.png)

Project view of the GUI with `VARIEZE_PROJECT.json`: RF at limit loads with the
factor 1.5 in the evaluation, smallest value of strength and stability.

> **Not manufacturer data, not a strength substantiation.** The example only
> demonstrates the program. Do not use it for certification, construction,
> repair or operation of an aircraft. "Rutan" and "VariEze" are names of
> their owners; this example is not affiliated with them.

## Contents

| File | Contents |
|---|---|
| `VARIEZE_PROJECT.json` | the whole aircraft as one project |
| `SOURCES.md` | data with sources, assumptions with justification, results |
| `gui_project.png` | the picture above |

## Structure of the project

Zone mass of the whole aircraft, both halves and adhesive included: **28.28 kg**
(lay-ups of `VARIEZE_PROJECT.json`, sized by `mulabit project optimize`, nose skin of
the canard improved by hand, 2026-12-28). All checks hold. Smallest margins (RF at limit loads with the factor
1.5, smaller of room temperature dry and 80 °C wet):

| | RF | Check |
|---|---|---|
| strength | 1.168 | section strength, carry-through at the rear spar frame, landing 23.479 |
| stability | 1.001 | panel buckling, spar cap of the canard at 1.20 m, manoeuvre 23.421 at VD |
| damage tolerance | 1.002 | spar cap of the wing at 0.20 m, gust at VC |

Margins and lay-ups per component: `SOURCES.md`, section "Tested materials and
present lay-ups".

## Run

    cargo run --release -p mulabit-cli -- project run examples/varieze/VARIEZE_PROJECT.json
    cargo run --release -p mulabit-gui -- examples/varieze/VARIEZE_PROJECT.json

The input format is described in `docs/PROJECT.md`.
