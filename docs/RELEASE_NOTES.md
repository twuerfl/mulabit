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

Known limits: `docs/ROADMAP.md`. The input format may still change.
