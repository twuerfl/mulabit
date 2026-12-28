# MULABIT -- structural loads and strength of light aircraft

MULABIT computes limit loads and the strength of the primary structure of
light aircraft and sailplanes (wing, horizontal and vertical tail,
fuselage, control surfaces) from one aircraft description, with a
command line, a desktop GUI and machine-readable JSON in and out.

It is a tool for **preliminary design**: a sized structure with loads, masses
and reserve factors as a good starting point before a detailed finite-element
model is built. It does not replace that model or a substantiation.

![MULABIT GUI: aircraft project of the generic Legacy example with side, front and top view, component summary and consistency checks](docs/images/gui_project.png)

What it can do today:

- **Aircraft project as single source of truth**: one JSON file holds
  shared data (speeds, load factors, mass cases, CG limits, materials,
  strength settings) and the components placed in global axes; derived
  quantities (MAC, CG in % MAC, tail arm, masses, flap/aileron
  distributions) are computed. Consistency checks include a three-view
  placement check (tails on the fuselage, wing root inside the fuselage,
  flaps outside it, CG within limits, fuel vs ballast).
- **CS-23 load generation**: V-n envelope with manoeuvre and gust cases,
  wing, horizontal tail (balancing, manoeuvre, gust), vertical tail and
  fuselage loads; alternatively explicit load cases.
- **Control surfaces and flaps**: aileron, flap, elevator, rudder as a beam
  on two or more hinges or on tracks (statically indeterminate with the
  bending of the wing from the stick model); CS-23 surface loads (§§ 23.345, 23.393-23.397,
  23.441-23.457, App. A), including the propeller slipstream on the flaps
  (§ 23.345(d), actuator-disc model); hinge and actuator reactions fed
  back to the parent; section analysis of the surface.
- **Aerodynamics and section loads**: multi-row vortex lattice of the
  whole airplane with the fuselage as slender body (Multhopp lifting line
  with sweep correction for the classic decks), shear force Q, bending
  moment MB and torsion MD per station for every load case; neutral-point
  case and longitudinal stability (aircraft neutral point, elevator
  deflections).
- **Section polars**: airfoils defined once and referenced, polars with
  control-surface deflection and Reynolds number from a replaceable
  section solver (RustFoil); airfoil page in the GUI.
- **Maximum lift and stall**: the lattice coupled with the section polars
  gives C_L max and the station of the first stall (`project stall`).
- **Flight mechanics of the rigid airplane**: stability derivatives from
  the lattice, flight modes (short period, phugoid, Dutch roll, roll,
  spiral) with mass and inertia of the stick model (`project stability`).
- **Drag and performance**: drag built from induced drag (Trefftz plane),
  section drag and fuselage friction plus an empirical penalty (landing
  gear, interference, cooling), found from measured points if there are any
  (`project drag-fit`); level speeds, climb, service ceiling,
  Breguet range and endurance of a propeller airplane over the altitude,
  fuel reserve, take-off and landing distance; propeller by blade elements
  (fixed pitch or constant speed) or with a constant efficiency
  (`project performance`, GUI page "Flugleistungen").
- **Cross-section strength** of composite shells: laminates, webs and spar
  caps, multi-cell Bredt shear flow, stresses, stiffnesses (EA, EI, GJ),
  shear centre, mass; fuselage sections; bending deflection and twist.
- **Lay-up, ribs and frames**: plies with angles per zone (sandwich or
  solid, unsymmetric allowed, CLT/ABD), stiffness targets,
  ribs and fuselage frames as panel boundaries.
- **Material library**: composites (carbon, glass, aramid; foam and
  honeycomb cores) and aircraft woods and plywood after H. Winter, with
  standard lay-ups; import into the project from the CLI or the GUI.
- **Buckling** (Ritz / Rayleigh): panels with full A/B/D, curved panels,
  sandwich core shear, face wrinkling and dimpling, NASA SP-8007
  knock-down for curved panels, optional spar-cap crippling on an elastic
  foundation; sandwich: no buckling up to ultimate, solid laminates: up to
  limit, cap crippling: ultimate.
- **Lay-up optimizer**: minimum mass under strength, buckling, minimum
  lay-up, stiffness, optional frequency limits and manufacturing rules;
  variables: ply counts, ply groups, core thickness and material, spar-cap
  taper, web positions, each selectable per checkbox (MMA, then discrete
  search); proposes, writes only on request.
- **Mass breakdown**: empty mass, mass items with position and inertia
  (engine, equipment, retractable gear, occupants, baggage, fuel), sum and
  CG checks per mass case; wing-carried items relieve the wing loads.
- **Stick model / normal modes**: beams from the computed sections, point
  masses, free-free or half models, mode classification; GUI with model
  view, 3D and distributions; BDF export (SOL 103) for cross-checks.
- **Strength evaluation**: all loads are **limit loads**; the factor of
  safety j (default 1.5) is applied only in the evaluation, as reserve
  factor RF = 1/(j J) **or** margin of safety MoS = RF - 1.
- **JSON input and output** with JSON Schemas, lossless `.dat` <-> JSON
  conversion, and the classic fixed-column card decks and listings.
- **GUI** (German/English) with planform, cross-section, lay-up, buckling,
  optimizer, mass, modes, materials, load, three-view, lattice panels,
  airfoils and performance pages; a new project from a scaled example, named
  definitions assigned by drop-downs, geometry by dragging, masses, speeds and
  load cases in tables, with undo; **CLI**
  with a documented exit-code scheme for scripts; Windows cross build; an
  agent skill (`skills/mulabit/`).
- **Agent interface (MCP)**: `mulabit-mcp`, a Model Context Protocol
  server (stdio) with tools to check, run, read/change (validated, with
  diff, write only on request with `.bak`), size and analyse projects;
  small structured answers, details on request
  ([docs/MCP.md](docs/MCP.md)).
- Default atmosphere: ISA (sea level 1.225 kg/m^3, or a flight altitude).

Planned (see [docs/ROADMAP.md](docs/ROADMAP.md)): control-surface hinges in the stick model, and in the long term classic
wood construction (stringers, fabric covering). Flutter is not part of
MULABIT: the stick model is exported (BDF) for a flutter analysis in a
separate tool.

## Quick start

    cargo build --release
    ./target/release/mulabit examples/legacy/LEGACY.DAT                       # one component deck
    ./target/release/mulabit project run examples/legacy/LEGACY_PROJECT.json  # whole aircraft
    ./target/release/mulabit run --format json --output x.json examples/legacy/LEGACY.DAT
    ./target/release/mulabit-gui

Windows: `cargo zigbuild --release --target x86_64-pc-windows-gnu -p mulabit-cli -p mulabit-gui`.
Example data (generic composite low-wing aircraft based on public Lancair
Legacy data): [examples/legacy/](examples/legacy/README.md); canard pusher with winglets in the configuration of the Rutan VariEze: [examples/varieze/](examples/varieze/README.md); four-seater with V-tail and fixed gear in the configuration of the Beechcraft V35B (lay-ups sized by the optimizer): [examples/vtail4/](examples/vtail4/README.md); twin turboprop pusher with forward wing and tip sails after the Beechcraft Starship (real plan form and lay-ups evaluated from public documents, compared with the published wing test), and a variant with lay-ups of the optimizer: [examples/starship/](examples/starship/README.md).

Exit codes: 0 success (also when RF < 1 -- that is a result), 1 input
invalid, 2 usage error, 3 computed with error diagnostics, 4 `--strict` and
warnings. Details: [docs/USAGE.md](docs/USAGE.md#exit-codes).

## Workspace

| Crate | Contents |
|---|---|
| `crates/core` | loads, aerodynamics, cross-section strength, project, regulation loads, JSON |
| `crates/cli` | command line `mulabit` |
| `crates/gui` | desktop GUI `mulabit-gui` (egui) |
| `crates/mcp` | MCP server `mulabit-mcp` for AI agents |

## Documentation

| Document | Contents |
|---|---|
| [docs/USAGE.md](docs/USAGE.md) | command line, JSON in/out, aircraft project, exit codes, parameters and strength settings |
| [docs/PROJECT.md](docs/PROJECT.md) | aircraft project: model, derived quantities, checks, load generation, control surfaces, lay-up, mass breakdown |
| [docs/BUCKLING.md](docs/BUCKLING.md) | buckling module: model, criteria, validation |
| [docs/OPTIMIZER.md](docs/OPTIMIZER.md) | lay-up optimizer |
| [docs/MODES.md](docs/MODES.md) | stick model and normal modes |
| [library/README.md](library/README.md) | material library (composites, wood) and its sources |
| [docs/JSON_INPUT.md](docs/JSON_INPUT.md), [docs/JSON_OUTPUT.md](docs/JSON_OUTPUT.md) | JSON formats; schemas in [docs/schema/](docs/schema/) |
| [docs/CARDS.md](docs/CARDS.md) | card decks and listing output, all cards and options |
| [docs/PARAMETERS.md](docs/PARAMETERS.md) | constants, model/numerical parameters, TOML configuration |
| [docs/TESTING.md](docs/TESTING.md) | test suite, workspace structure |
| [docs/GUI_CONCEPT.md](docs/GUI_CONCEPT.md), [crates/gui/README.md](crates/gui/README.md) | GUI |
| [docs/ROADMAP.md](docs/ROADMAP.md) | planned work and decisions |
| [docs/MCP.md](docs/MCP.md) | MCP server for AI agents: setup, tools, answers, write safety |
| [skills/mulabit/](skills/mulabit/SKILL.md) | how AI agents use the tool |

## Background / origin

The aerodynamic and strength method and the input card format go back to
H. Wilser, Diplomarbeit. This project implements them in Rust, in double
precision with exact constants and ISA atmosphere
([docs/PARAMETERS.md](docs/PARAMETERS.md)); the aircraft project, CS-23 load
generation, control surfaces, lay-up, material library, buckling,
optimizer, mass breakdown, stick model, strength evaluation, JSON
interfaces and the GUI are new.

## Licence

Licensed under either of the MIT licence (`LICENSE-MIT`) or the Apache
License 2.0 (`LICENSE-APACHE`), at your option.

The libraries used have permissive licences (MIT, Apache-2.0, BSD, ISC, Zlib,
Unicode-3.0 and others; parts of `faer` under MPL-2.0, embedded fonts of the
GUI under OFL-1.1 and the Ubuntu font licence). Every release package contains
the list and the texts (`THIRD-PARTY-LICENSES.txt`).
