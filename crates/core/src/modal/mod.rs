// SPDX-License-Identifier: MIT OR Apache-2.0
//! Stick model and normal modes (ROADMAP step 7): straight 3D beam
//! elements along the elastic axes with distributed mass (offset of the
//! mass centre: bending-torsion coupling), rigid point masses (CONM2-like),
//! rigid links (RBE2-like constraint elimination), single-point
//! constraints, solved with the rust-fea dense eigen solver (the one eigen
//! solver of MULABIT). Theory, assumptions and validation: docs/MODES.md.
//!
//!  * [`beam`]  -- element stiffness (ported from rust-fea), consistent and
//!    lumped mass with offset and torsional inertia, point mass, axes
//!  * [`model`] -- assembly, rigid links, constraints, eigen solution,
//!    strain energies for the mode classification
//!  * [`bdf`]   -- NASTRAN bulk-data export (SOL 103) for cross checks
//!
//! The model generation from an aircraft project is
//! [`crate::project::modes`].

pub mod bdf;
pub mod beam;
pub mod model;
#[cfg(test)]
mod validation;

pub use beam::BeamSection;
pub use model::{
    BeamElement, Fitting, HingeLink, HingeTranslation, MassFormulation, Model, ModelError, Modes,
    Node, PointMass, RigidLink, RotationalSpring, DOFS_PER_NODE, FIRST_ROTATION_DOF,
};
