//! The structural system of one control surface: its supports, its own
//! stiffness and the coupling to the parent, and from these the beam of
//! every load case. Two hinges need neither stiffness nor coupling.

use super::beam::{Beam, Element};
use super::parent::ParentCoupling;
use super::supports::{self, Flexibility, ParentMotion, StiffnessStation, Supports};
use super::{section_tables, solve_section, Cut, ParentFrame};
use crate::project::derive::Derived;
use crate::project::model::{ControlSurface, ParentComponent, Project};
use crate::project::modes::section_stiffness;
use schemars::JsonSchema;
use serde::Serialize;

/// How the reactions of a statically indeterminate surface were computed.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct IndeterminateSupports {
    /// The stiffness of the surface comes from its computed sections;
    /// false: without sections, a uniform beam on rigid supports (the
    /// reactions then do not depend on its stiffness).
    pub surface_sections: bool,
    /// Bending and twist of the parent from the stick model are included.
    pub parent_deformation: bool,
    /// Why the parent is taken at rest (German); null: it is not.
    pub parent_at_rest_reason: Option<String>,
    /// At least one fitting has no entered stiffness and is rigid.
    pub rigid_fittings: bool,
}

/// The structural system of a surface.
pub struct SurfaceSystem<'a> {
    pub supports: Supports,
    /// Actuator station [m]: the entered one, else the inner support.
    pub actuator_y_m: f64,
    /// None: two hinges, statically determinate.
    indeterminate: Option<Indeterminate<'a>>,
}

struct Indeterminate<'a> {
    flexibility: Flexibility,
    coupling: Option<&'a ParentCoupling>,
    report: IndeterminateSupports,
}

/// Uniform stiffness of a surface without sections [N m^2]: any value gives
/// the same reactions on rigid supports.
const UNIFORM_STIFFNESS_N_M2: f64 = 1.0;

impl<'a> SurfaceSystem<'a> {
    /// None with fewer than two supports.
    pub fn new(
        project: &Project,
        derived: &'a Derived,
        (parent, index): (ParentComponent, usize),
        surface: &ControlSurface,
        frame: &ParentFrame,
    ) -> Option<SurfaceSystem<'a>> {
        let supports = Supports::of(surface)?;
        let actuator_y_m = surface
            .actuator
            .and_then(|a| a.y_m)
            .unwrap_or_else(|| supports.stations()[0]);
        let indeterminate = supports.determinate().is_none().then(|| {
            let sections = own_stiffness(project, surface, frame, &supports);
            let surface_sections = !sections.is_empty();
            let stations = if surface_sections {
                sections
            } else {
                vec![StiffnessStation {
                    y_m: surface.y_start_m,
                    bending_n_m2: UNIFORM_STIFFNESS_N_M2,
                    torsion_n_m2: UNIFORM_STIFFNESS_N_M2,
                }]
            };
            let computed = derived
                .support_couplings
                .iter()
                .find(|c| c.parent == parent && c.index == index)
                .map(|c| &c.coupling);
            let coupling = match computed {
                _ if !surface_sections => Err("Ruder ohne gerechnete Querschnitte".to_string()),
                Some(Ok(coupling)) => Ok(coupling),
                Some(Err(reason)) => Err(reason.clone()),
                None => Err("Stabmodell noch nicht gerechnet".into()),
            };
            Indeterminate {
                flexibility: Flexibility::new(
                    surface.y_start_m,
                    surface.y_end_m,
                    hinge_line_length_ratio(surface, frame),
                    stations,
                ),
                report: IndeterminateSupports {
                    surface_sections,
                    parent_deformation: coupling.is_ok(),
                    parent_at_rest_reason: coupling.as_ref().err().cloned(),
                    rigid_fittings: supports.rigid_fittings(),
                },
                coupling: coupling.ok(),
            }
        });
        Some(SurfaceSystem {
            supports,
            actuator_y_m,
            indeterminate,
        })
    }

    /// How an indeterminate system was computed; None: two hinges.
    pub fn report(&self) -> Option<IndeterminateSupports> {
        self.indeterminate.as_ref().map(|i| i.report.clone())
    }

    /// Stations with concentrated loads: supports and actuator.
    pub fn breaks(&self) -> Vec<f64> {
        let mut breaks = self.supports.stations();
        breaks.push(self.actuator_y_m);
        breaks
    }

    /// The beam of the load `elements` of the surface case `title`; None:
    /// the supports coincide (an input error, reported by the checks).
    pub fn beam(&self, elements: &[Element], title: &str) -> Option<Beam> {
        if let Some(hinges) = self.supports.determinate() {
            return Some(Beam::solve(elements, hinges, self.actuator_y_m));
        }
        let system = self.indeterminate.as_ref()?;
        let parent = system.coupling.map(|c| ParentMotion {
            compliance: &c.compliance,
            free: c
                .cases
                .iter()
                .find(|m| m.case == title)
                .map(|m| m.free.as_slice()),
        });
        supports::solve(
            elements,
            &self.supports,
            &system.flexibility,
            parent,
            self.actuator_y_m,
        )
        .ok()
    }
}

/// Length of the hinge line per span station length [-] (sweep).
fn hinge_line_length_ratio(surface: &ControlSurface, frame: &ParentFrame) -> f64 {
    let point = |y: f64| frame.global_point(y, super::hinge_line_fraction(surface, frame, y));
    let (a, b) = (point(surface.y_start_m), point(surface.y_end_m));
    let length: f64 = a.iter().zip(&b).map(|(p, q)| (q - p).powi(2)).sum();
    length.sqrt() / (surface.y_end_m - surface.y_start_m)
}

/// Stiffness of the surface from its own sections at both ends and at the
/// supports; empty without `structure` or when a section cannot be
/// computed.
fn own_stiffness(
    project: &Project,
    surface: &ControlSurface,
    frame: &ParentFrame,
    supports: &Supports,
) -> Vec<StiffnessStation> {
    let params = crate::project::params(project);
    let Some(tables) = section_tables(project, surface, &params) else {
        return Vec::new();
    };
    let mut stations = supports.stations();
    stations.extend([surface.y_start_m, surface.y_end_m]);
    stations.sort_by(f64::total_cmp);
    stations.dedup_by(|a, b| (*a - *b).abs() < crate::tolerance::SAME_POSITION_M);
    stations
        .iter()
        .enumerate()
        .map(|(k, &y_m)| {
            let chord = surface.chord_ratio(y_m, frame.chord_at(y_m)) * frame.chord_at(y_m);
            let section = solve_section(&tables, k, y_m, chord, &[Cut::default()], &params);
            let output = crate::output::json::section_output(k, &section);
            section_stiffness(&output).map(|(s, _)| StiffnessStation {
                y_m,
                bending_n_m2: s.ei_w_n_m2,
                torsion_n_m2: s.gj_n_m2,
            })
        })
        .collect::<Option<_>>()
        .unwrap_or_default()
}
