# Example STARSHIP – twin turboprop pusher with forward wing

Twin turboprop pusher with forward wing, cranked swept wing and tip sails
**after the Beechcraft Starship**. Dimensions and lay-ups are evaluated from
publicly accessible documents, the rest is estimated. Cabin pressure is
superposed on the fuselage loads.

![MULABIT GUI, project view: side, front and top view, smallest reserve factor per component, consistency checks of the Starship example](gui_project.png)

Project view of the GUI with `STARSHIP_PROJECT.json`: RF at limit loads with the
factor 1.5 in the evaluation, smallest value of strength and stability.
The smallest is 0.238, panel buckling of the box skin of the forward wing.
Values below 1 are results of this model with substitute materials at 80 °C
wet, not statements about the real aircraft (`SOURCES.md`, "Results").

The optimized variant with the same geometry, masses and loads: every reserve
factor is at least 1 (smallest 1.000, panel buckling of the skin at the wing;
damage tolerance 1.000), zone mass 476 kg for both halves, with the pressure
bulkheads 495.5 kg (`SOURCES.md`, "Optimized variant").

![MULABIT GUI, project view of the optimized Starship variant: all reserve factors at least 1](gui_project_optimized.png)

> **Not manufacturer data, not a strength substantiation.** The example only
> demonstrates the program. Do not use it for certification, construction,
> repair or operation of an aircraft. "Beechcraft" and "Starship" are names of
> their owners; this example is not affiliated with them.

## Contents

| File | Contents |
|---|---|
| `STARSHIP_PROJECT.json` | the aircraft with the evaluated lay-ups |
| `STARSHIP_OPTIMIZED_PROJECT.json` | the same aircraft with materials and lay-ups of this project, sized by the optimizer |
| `SOURCES.md` | data with sources, assumptions with justification, results |
| `gui_project.png`, `gui_project_optimized.png` | the pictures above |

## Run

    cargo run --release -p mulabit-cli -- project run examples/starship/STARSHIP_PROJECT.json
    cargo run --release -p mulabit-gui -- examples/starship/STARSHIP_PROJECT.json

The input format is described in `docs/PROJECT.md`.
