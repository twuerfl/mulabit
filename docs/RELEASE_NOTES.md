Pre-release for trial. MULABIT is a tool for **preliminary design**: loads,
masses and reserve factors of light aircraft as a starting point before a
detailed finite-element model is built. It is **not a substantiation**.

* Aircraft project as one JSON file, CS/FAR 23 load generation, section
  strength, per-ply strength, panel buckling, wrinkling, crippling, damage
  tolerance, normal modes, lay-up optimizer, cabin pressure.
* Examples: Legacy, VariEze, V-tail four-seater, Starship (and a variant with
  lay-ups of the optimizer), each with a README.
* Packages for Linux x86-64 and Windows x86-64: command line (`mulabit`), GUI
  (`mulabit-gui`), MCP server (`mulabit-mcp`). The Windows programs are not
  signed, so Windows may warn at the first start.

Fixed since beta.4 (GUI):

* Opening a project no longer freezes the window; loading can be cancelled.
* Crash in the planform after changing to another component or project.
* An optimization result stays with its project: "apply" could write it into
  the file of the project opened afterwards.
* Opening a project asks before unsaved project changes are lost.

Known limits: `docs/ROADMAP.md`. The input format may still change.
