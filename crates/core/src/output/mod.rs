//! Machine-readable output of a run.
//!
//! * [`json`] -- the JSON document of `mulabit run --format json`: a thin
//!   mapping layer from [`crate::aero::cards::Results`] to dedicated output types
//!   (serde + schemars). Field names, units and conventions are documented
//!   in the generated JSON Schema (`docs/schema/mulabit-output.schema.json`)
//!   and in `docs/JSON_OUTPUT.md`.

pub mod json;
