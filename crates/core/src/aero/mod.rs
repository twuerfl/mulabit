//! Aerodynamics and load cases: Multhopp distributions, section loads
//! Q/MB/MD, card dispatcher. Semantics of the original MULABIT program; numerics in
//! double precision with exact constants (deviations: docs/DEFECTS.md N1).

pub mod antisymmetric;
pub mod cards;
pub mod cores;
pub mod lattice;
pub mod lfs;
pub mod lstb;
pub mod nonplanar;
pub mod polar;
pub mod regulation;
pub mod slender_body;
pub mod strip_polars;
pub mod wing_loads;
