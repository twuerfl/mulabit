//! Load cases of a project, resolved to numbers.
//!
//! The deck builder consumes [`ResolvedLoads`] only. Where they come from is
//! a [`LoadGenerator`]: today [`ExplicitLoads`] (the load cases listed in
//! the project file, with names of speeds, load factors and points
//! resolved) or [`super::regulation::RegulationLoads`] (the cases of the
//! airworthiness code, generated from the project and the computed wing).

use super::derive::{round_decimals, Derived, LENGTH_DECIMALS};
use super::model::*;
use crate::input::json::InputError;

/// A point load of a deck load case (PKTL card, docs/CARDS.md), in the
/// axes of the component deck. LIMIT load.
#[derive(Clone, Debug, PartialEq)]
pub struct DeckPointLoad {
    /// Span station [m].
    pub y_m: f64,
    /// Force normal to the deck plane [N], positive like the lift.
    pub force_n: f64,
    /// Chordwise application point x [m] (deck axes, as the shear-centre
    /// line); None: on the reference axis.
    pub x_m: Option<f64>,
    /// Concentrated moment about y [N m], sign of MD (nose up positive).
    pub torsion_moment_n_m: f64,
    /// Concentrated moment about x [N m], sign of MB.
    pub bending_moment_n_m: f64,
    /// Where it comes from (deck comment of the first load of a group).
    pub source: String,
}

/// A wing load case (LAST) with numbers.
#[derive(Clone, Debug, PartialEq)]
pub struct ResolvedWingCase {
    pub title: String,
    /// Index into `Project::mass_cases`.
    pub mass_case: usize,
    pub load_factor: f64,
    pub speed_kmh: f64,
    /// Names of the superposed alpha distributions.
    pub distributions: Vec<String>,
    pub tail_correction: bool,
    /// Point loads of the case (PKTL): control-surface transfer sets,
    /// landing-gear reactions and their inertia.
    pub point_loads: Vec<DeckPointLoad>,
    /// A ground case (landing, 23.473-23.493): the wing lift as a fraction
    /// lambda of the weight. The deck gets a LADA with the ground masses
    /// (gear extended, docs/PROJECT.md "Wing landing cases"); None: a
    /// flight case.
    pub landing_lift_fraction: Option<f64>,
    /// Lift of the horizontal surface in this case [N]: the wing carries
    /// n W less this lift ([`super::regulation::cs23::Aircraft::wing_case_balance`]);
    /// the deck gets the difference as point loads. 0: the wing carries n W.
    pub horizontal_lift_n: f64,
}

/// A horizontal-tail load case with numbers.
#[derive(Clone, Debug, PartialEq)]
pub struct ResolvedTailCase {
    pub title: String,
    pub mass_case: usize,
    pub speed_kmh: f64,
    /// Net tail load [N] (up positive).
    pub tail_load_n: f64,
    /// Aerodynamic part of it [N], without the inertia of the tail (V-tail:
    /// twice the equal part normal to the panel); a listed load is taken as
    /// aerodynamic. Only for the sweep correction ([`super::sweep`]).
    pub air_load_n: f64,
    /// Effective elevator angle [deg].
    pub elevator_effective_deg: f64,
    /// Opposite load of the two panels of a V-tail (lateral cases); None:
    /// both halves carry the same load. With it `elevator_effective_deg`
    /// is the equal part of the ruddervator angle.
    pub panel: Option<ResolvedPanelLoad>,
    pub new_block: bool,
    /// Point loads of the case (PKTL): control-surface transfer sets,
    /// landing-gear reactions and their inertia.
    pub point_loads: Vec<DeckPointLoad>,
}

/// The part of a V-tail load that is opposite on the two panels, on the
/// panel of the deck.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ResolvedPanelLoad {
    /// Air load of the opposite part, A / (q S/2) [-].
    pub antisymmetric_coefficient: f64,
    /// Effective ruddervator angle of the rudder input [deg].
    pub rudder_effective_deg: f64,
}

/// A vertical-tail (fin) load case with numbers.
#[derive(Clone, Debug, PartialEq)]
pub struct ResolvedFinCase {
    pub title: String,
    /// Paragraphs of the airworthiness code.
    pub paragraph: String,
    pub mass_case: usize,
    pub speed_kmh: f64,
    /// Side force of the fin [N] (positive: lift of the fin deck, to the
    /// left).
    pub side_force_n: f64,
    /// Effective rudder angle tau delta [deg] (0: rudder neutral).
    pub rudder_effective_deg: f64,
    /// Point loads of the case (PKTL): control-surface transfer sets,
    /// landing-gear reactions and their inertia.
    pub point_loads: Vec<DeckPointLoad>,
}

/// A fuselage load case (RULA) with numbers.
#[derive(Clone, Debug, PartialEq)]
pub struct ResolvedFuselageCase {
    /// Index into `Fuselage::segments`.
    pub segment: usize,
    pub title: String,
    pub vertical_force_n: f64,
    pub horizontal_force_n: f64,
    pub torsion_moment_n_m: f64,
    pub vertical_force_x_m: f64,
    pub horizontal_force_x_m: Option<f64>,
    /// Point loads of the case (RUPL): the inertia of the fuselage masses
    /// on the free side of the sections that are not in the resultant
    /// (docs/PROJECT.md "Fuselage line mass"); empty for explicit cases.
    pub point_loads: Vec<FuselageDeckPointLoad>,
}

/// A point load of a fuselage deck load case (RUPL card, docs/CARDS.md).
/// LIMIT load, N.
#[derive(Clone, Debug, PartialEq)]
pub struct FuselageDeckPointLoad {
    /// Fuselage station [m].
    pub x_m: f64,
    /// Vertical force [N], up positive (as F_V).
    pub vertical_force_n: f64,
    /// Horizontal force [N] (as F_H).
    pub horizontal_force_n: f64,
    /// Torsion moment [N m] (as M_D).
    pub torsion_moment_n_m: f64,
    /// Clamp station of the segment [m].
    pub clamp_x_m: f64,
    /// Where it comes from (deck comment of the first load of a case).
    pub source: String,
}

/// All load cases of a project with numbers.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ResolvedLoads {
    pub wing: Vec<ResolvedWingCase>,
    pub horizontal_tail: Vec<ResolvedTailCase>,
    /// Fin cases (regulation source with a fin deck only).
    pub vertical_tail: Vec<ResolvedFinCase>,
    pub fuselage: Vec<ResolvedFuselageCase>,
    /// Control-surface cases (regulation source only).
    pub control_surfaces: Vec<super::control::SurfaceLoadSet>,
    /// What the regulation generator did (None for explicit loads).
    pub report: Option<RegulationReport>,
}

impl ResolvedLoads {
    /// The first case of the wing (of the first mass case, whose sections come
    /// first in the deck) and of every tail, no others: enough where only the
    /// sections count, not their stresses.
    pub(crate) fn first_cases(&self) -> ResolvedLoads {
        // the first of equal minima
        let wing = self.wing.iter().min_by_key(|c| c.mass_case);
        ResolvedLoads {
            wing: wing.cloned().into_iter().collect(),
            horizontal_tail: self.horizontal_tail.iter().take(1).cloned().collect(),
            vertical_tail: self.vertical_tail.iter().take(1).cloned().collect(),
            fuselage: Vec::new(),
            control_surfaces: Vec::new(),
            report: None,
        }
    }
}

/// One generated load case, for the report (GUI table, listing).
#[derive(Clone, Debug, PartialEq)]
pub struct GeneratedCase {
    /// Component (German label: "Flügel", "Höhenleitwerk",
    /// "Seitenleitwerk", "Rumpf <segment>").
    pub component: String,
    pub title: String,
    /// Paragraphs of the airworthiness code.
    pub paragraph: String,
    /// Mass case name.
    pub mass_case: Option<String>,
    /// Aircraft load factor n.
    pub load_factor: Option<f64>,
    pub speed_kmh: Option<f64>,
    /// Main force [N]: net tail load, fin side force, fuselage F_V; None
    /// for wing cases (their load is n).
    pub force_n: Option<f64>,
    /// Further values (CG, elevator angle, F_H, M_D, ...).
    pub detail: String,
}

/// Report of the regulation load generator.
#[derive(Clone, Debug, PartialEq)]
pub struct RegulationReport {
    /// Code and category, e.g. "CS-23 / 14 CFR 23, Utility".
    pub code: String,
    /// Aerodynamic coefficients taken from the computed wing (stage 1).
    pub aero: super::regulation::cs23::AeroCoefficients,
    /// Wing gust mass ratio and alleviation factor per mass case
    /// (23.341).
    pub gust_factors: Vec<(String, f64, f64)>,
    /// All generated cases (wing, tails, fuselage).
    pub cases: Vec<GeneratedCase>,
    /// Derived quantities replaced by an override of the generator input.
    pub overrides: Vec<RegulationOverride>,
    /// V-n envelope of every mass case (CS 23.333), in mass-case order.
    pub envelopes: Vec<super::regulation::envelope::VnEnvelope>,
    /// V-tail data of the generator (dihedral, panel lift slope, K).
    pub v_tail: Option<super::regulation::v_tail::VTail>,
}

/// A derived quantity replaced by an override of the generator input
/// (`load_cases.regulation.<key>`).
#[derive(Clone, Debug, PartialEq)]
pub struct RegulationOverride {
    /// Key of the override in `load_cases.regulation`.
    pub key: String,
    /// Symbol of the quantity (German report, e.g. "1 − dε/dα").
    pub symbol: String,
    /// Value used.
    pub value: f64,
    /// Value derived from the project (computed wing, geometry).
    pub derived: f64,
}

/// Source of the load cases of a project.
pub trait LoadGenerator {
    /// The load cases (LIMIT loads) of all components.
    fn generate(
        &self,
        project: &Project,
        derived: &Derived,
    ) -> Result<ResolvedLoads, Vec<InputError>>;
}

/// The load cases listed in the project file.
pub struct ExplicitLoads;

/// The generator selected by `load_cases.source`.
pub fn generator_for(source: LoadSource) -> &'static dyn LoadGenerator {
    match source {
        LoadSource::Explicit => &ExplicitLoads,
        LoadSource::Regulation => &super::regulation::RegulationLoads,
    }
}

/// Index of a mass case by name.
pub fn mass_case_index(project: &Project, name: &str, path: &str) -> Result<usize, InputError> {
    project
        .mass_cases
        .iter()
        .position(|case| case.name == name)
        .ok_or_else(|| {
            let known: Vec<&str> = project.mass_cases.iter().map(|c| c.name.as_str()).collect();
            InputError::new(
                path,
                format!("unknown mass case \"{name}\"; known: {}", known.join(", ")),
            )
        })
}

/// A speed: number, or name in the mass case speeds, then the aircraft
/// speeds.
pub fn resolve_speed(
    project: &Project,
    mass_case: usize,
    speed: &ValueRef,
    path: &str,
) -> Result<f64, InputError> {
    match speed {
        ValueRef::Value(v) => Ok(*v),
        ValueRef::Name(name) => project.mass_cases[mass_case]
            .speeds_kmh
            .get(name)
            .or_else(|| project.speeds_kmh.get(name))
            .copied()
            .ok_or_else(|| {
                let mut known: Vec<&str> = project.mass_cases[mass_case]
                    .speeds_kmh
                    .keys()
                    .chain(project.speeds_kmh.keys())
                    .map(String::as_str)
                    .collect();
                known.sort_unstable();
                known.dedup();
                InputError::new(
                    path,
                    format!(
                        "unknown speed \"{name}\" for mass case \"{}\"; known: {}",
                        project.mass_cases[mass_case].name,
                        known.join(", ")
                    ),
                )
            }),
    }
}

/// A load factor: number or name in `load_factors`.
pub fn resolve_load_factor(
    project: &Project,
    value: &ValueRef,
    path: &str,
) -> Result<f64, InputError> {
    match value {
        ValueRef::Value(v) => Ok(*v),
        ValueRef::Name(name) => project.load_factors.get(name).copied().ok_or_else(|| {
            let known: Vec<&str> = project.load_factors.keys().map(String::as_str).collect();
            InputError::new(
                path,
                format!(
                    "unknown load factor \"{name}\"; known: {}",
                    known.join(", ")
                ),
            )
        }),
    }
}

impl LoadGenerator for ExplicitLoads {
    fn generate(
        &self,
        project: &Project,
        derived: &Derived,
    ) -> Result<ResolvedLoads, Vec<InputError>> {
        let mut errors = Vec::new();
        let mut loads = ResolvedLoads::default();
        for (i, case) in project.load_cases.wing.iter().enumerate() {
            let path = format!("load_cases.wing[{i}]");
            let resolved = (|| {
                let mass_case =
                    mass_case_index(project, &case.mass_case, &format!("{path}.mass_case"))?;
                Ok(ResolvedWingCase {
                    title: case.title.clone(),
                    mass_case,
                    load_factor: resolve_load_factor(
                        project,
                        &case.load_factor,
                        &format!("{path}.load_factor"),
                    )?,
                    speed_kmh: resolve_speed(
                        project,
                        mass_case,
                        &case.speed,
                        &format!("{path}.speed"),
                    )?,
                    distributions: case.distributions.clone(),
                    tail_correction: case.tail_correction,
                    point_loads: Vec::new(),
                    horizontal_lift_n: 0.0,
                    landing_lift_fraction: None,
                })
            })();
            match resolved {
                Ok(case) => loads.wing.push(case),
                Err(error) => errors.push(error),
            }
        }
        for (i, case) in project.load_cases.horizontal_tail.iter().enumerate() {
            let path = format!("load_cases.horizontal_tail[{i}]");
            let resolved = (|| {
                let mass_case =
                    mass_case_index(project, &case.mass_case, &format!("{path}.mass_case"))?;
                Ok(ResolvedTailCase {
                    title: case.title.clone(),
                    mass_case,
                    speed_kmh: resolve_speed(
                        project,
                        mass_case,
                        &case.speed,
                        &format!("{path}.speed"),
                    )?,
                    tail_load_n: case.tail_load_n,
                    air_load_n: case.tail_load_n,
                    elevator_effective_deg: case.elevator_effective_deg,
                    panel: None,
                    new_block: case.new_block,
                    point_loads: Vec::new(),
                })
            })();
            match resolved {
                Ok(case) => loads.horizontal_tail.push(case),
                Err(error) => errors.push(error),
            }
        }
        let segments: &[FuselageSegment] = project
            .components
            .fuselage
            .as_ref()
            .map_or(&[], |f| f.segments.as_slice());
        for (i, case) in project.load_cases.fuselage.iter().enumerate() {
            let path = format!("load_cases.fuselage[{i}]");
            let resolved = (|| {
                let segment = segments
                    .iter()
                    .position(|s| s.name == case.segment)
                    .ok_or_else(|| {
                        let known: Vec<&str> = segments.iter().map(|s| s.name.as_str()).collect();
                        InputError::new(
                            format!("{path}.segment"),
                            format!(
                                "unknown fuselage segment \"{}\"; known: {}",
                                case.segment,
                                known.join(", ")
                            ),
                        )
                    })?;
                let at = |reference: &ValueRef, field: &str| {
                    derived
                        .point_x_m(reference, &format!("{path}.{field}"))
                        .map(|x| round_decimals(x, LENGTH_DECIMALS))
                };
                Ok(ResolvedFuselageCase {
                    segment,
                    title: case.title.clone(),
                    vertical_force_n: case.vertical_force_n,
                    horizontal_force_n: case.horizontal_force_n,
                    torsion_moment_n_m: case.torsion_moment_n_m,
                    vertical_force_x_m: at(&case.vertical_force_at, "vertical_force_at")?,
                    horizontal_force_x_m: case
                        .horizontal_force_at
                        .as_ref()
                        .map(|reference| at(reference, "horizontal_force_at"))
                        .transpose()?,
                    point_loads: Vec::new(),
                })
            })();
            match resolved {
                Ok(case) => loads.fuselage.push(case),
                Err(error) => errors.push(error),
            }
        }
        if errors.is_empty() {
            if let Some(sweep) = super::sweep::WingSweep::new(project, derived) {
                sweep.apply(&mut loads.wing);
            }
            super::sweep::apply_tail(project, derived, &mut loads.horizontal_tail);
            Ok(loads)
        } else {
            Err(errors)
        }
    }
}
