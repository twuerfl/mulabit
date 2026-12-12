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

## Run

    cargo run --release -p mulabit-cli -- project run examples/varieze/VARIEZE_PROJECT.json
    cargo run --release -p mulabit-gui -- examples/varieze/VARIEZE_PROJECT.json

The input format is described in `docs/PROJECT.md`.
