# Example VTAIL4 – four-seater with V-tail

Generic four-seater in the **configuration of the Beechcraft V35B Bonanza**
with fixed landing gear, from public data only. The structure is a composite
design of this project with lay-ups sized by the optimizer; the real aircraft
is sheet metal.

![MULABIT GUI, project view: side, front and top view, smallest reserve factor per component, consistency checks of the V-tail four-seater example](gui_project.png)

Project view of the GUI with `VTAIL4_PROJECT.json`: RF at limit loads with the
factor 1.5 in the evaluation, smallest value of strength and stability.

Zone mass of the sized lay-ups 94.2 kg for both halves. Smallest RF 1.001
(panel buckling, spar cap of the V-tail); damage tolerance 1.015 (spar cap of
the wing). Details: `SOURCES.md`, "Tested materials and present lay-ups".

> **Not manufacturer data, not a strength substantiation.** The example only
> demonstrates the program. Do not use it for certification, construction,
> repair or operation of an aircraft. "Beechcraft" and "Bonanza" are names of
> their owners; this example is not affiliated with them.

## Contents

| File | Contents |
|---|---|
| `VTAIL4_PROJECT.json` | the whole aircraft as one project |
| `SOURCES.md` | data with sources, assumptions with justification, results |
| `gui_project.png` | the picture above |

## Run

    cargo run --release -p mulabit-cli -- project run examples/vtail4/VTAIL4_PROJECT.json
    cargo run --release -p mulabit-gui -- examples/vtail4/VTAIL4_PROJECT.json

The input format is described in `docs/PROJECT.md`.
