//! Regulation load generator (`load_cases.source = "regulation"`).
//!
//! Two stages:
//!
//! 1. the wing cases without gusts (manoeuvre corners, flaps, rolling,
//!    two n = 1 trim cases with tail correction) are written into the wing
//!    deck, which is computed. Its results give the aerodynamic
//!    coefficients the code needs ([`cs23::AeroCoefficients`]): wing and
//!    tail lift slope and downwash factor (LSTB), the wing neutral point
//!    (neutral-point case) and the zero-lift pitching moment of the wing
//!    with flaps retracted and extended (profile moments of the strips);
//! 2. with these, the gust cases of the wing, the horizontal-tail cases,
//!    the vertical-tail loads and the fuselage cases are generated.
//!
//! The paragraphs and formulas live in [`cs23`] (pure functions of
//! numbers); this module maps the project onto them. Another code (CS-22
//! for sailplanes, with the LFS/LFSM profiles of
//! [`crate::aero::regulation`]) plugs in as a further
//! [`AirworthinessCode`] variant with its own module.

pub mod cs23;
pub mod cs23_controls;
pub mod engine;
pub mod envelope;
pub mod v_tail;

use super::airplane_lattice::AirplaneCoefficients;
use super::build::{self, ComponentKind};
use super::derive::{round_decimals, Derived, LENGTH_DECIMALS};
use super::fuselage_mass;
use super::loads::{
    resolve_speed, FuselageDeckPointLoad, GeneratedCase, LoadGenerator, RegulationOverride,
    RegulationReport, ResolvedFinCase, ResolvedFuselageCase, ResolvedLoads, ResolvedTailCase,
    ResolvedWingCase,
};
use super::model::*;
use super::sweep::{self, WingSweep};
use crate::aero::cards::{run_bytes, RunOptions};
use crate::aero::nonplanar::Symmetry;
use crate::consts::{DEG_TO_RAD, G0};
use crate::input::json::{self as input_json, InputError};
use crate::output::json::{self as out, LoadCaseKind, Output};
use crate::tolerance::ROUNDING_NOISE;
use cs23::{
    stall_speed_kmh, AeroCoefficients, Aircraft, CgPoint, MassPoint, WingCaseOptions,
    WingConfiguration,
};

/// Names of the load factors in `load_factors` the generator reads.
pub mod load_factor_names {
    /// Positive limit manoeuvring load factor (23.337(a)).
    pub const MANEUVER_POSITIVE: &str = "maneuver_positive";
    /// Negative limit manoeuvring load factor (23.337(b)).
    pub const MANEUVER_NEGATIVE: &str = "maneuver_negative";
    /// Positive limit load factor with flaps extended (23.345).
    pub const FLAPS_POSITIVE: &str = "flaps_positive";
}

/// Names of the speeds the generator reads (mass case first, then the
/// aircraft speeds).
pub mod speed_names {
    /// Design manoeuvring speed VA (CS 23.335(c)) [km/h EAS].
    pub const VA: &str = "VA";
    /// Design cruising speed VC (CS 23.335(a)) [km/h EAS].
    pub const VC: &str = "VC";
    /// Design dive speed VD (CS 23.335(b)) [km/h EAS].
    pub const VD: &str = "VD";
    /// Design flap speed VF (CS 23.345(b)) [km/h EAS].
    pub const VF: &str = "VF";
    /// Design speed for maximum gust intensity VB (CS 23.335(d)) [km/h
    /// EAS]; optional, only for the V-n diagram (66 ft/s gust lines).
    pub const VB: &str = "VB";
    /// Minimum control speed with one engine inoperative VMC (CS 23.149)
    /// [km/h EAS]; optional, lowest speed of the engine failure (23.367).
    pub const VMC: &str = "VMC";
}

/// Resolution of generated load factors on the LAST cards [decimals]:
/// 0.01 g, finer than any regulation value; the generated cards show the
/// rounded value, which is what is computed.
pub const LOAD_FACTOR_DECIMALS: usize = 2;
/// Resolution of generated forces [decimals of N]: 1 N, far below the
/// accuracy of the load assumptions.
pub const FORCE_DECIMALS: usize = 0;
/// Resolution of generated moments [decimals of N m]: 1 N m.
pub const MOMENT_DECIMALS: usize = 0;
/// Resolution of the generated point loads (PKTL) [decimals of N]: 0.1 N.
/// The transfer sets of the control surfaces are self-equilibrated; a
/// coarser rounding would leave a visible residual at the parent root.
pub const POINT_FORCE_DECIMALS: usize = 1;
/// Cuts of two segments closer than this are one [m] (the RUMP card
/// resolution, 1 mm): the spar frame sections of the cantilevers and the
/// carry-through.
const CUT_MERGE_M: f64 = 1e-3;
/// Resolution of the generated concentrated moments (PKTL) [decimals of
/// N m]: 0.01 N m, for the same reason.
pub const POINT_MOMENT_DECIMALS: usize = 2;
/// Resolution of generated tail loads [decimals of N]: 0.1 N, finer than
/// the 4 decimals of kN on the LAST card of the tail deck
/// ([`build::TAIL_LOAD_KN_DECIMALS`]), so the card rounding governs.
pub const TAIL_LOAD_DECIMALS: usize = 1;
/// Resolution of generated elevator angles [decimals of deg]: 0.01 deg.
pub const ELEVATOR_DECIMALS: usize = 2;

/// Label of the forward CG limit in the case titles (German, user-visible).
pub const CG_FORWARD_LABEL: &str = "vorn";
/// Label of the aft CG limit in the case titles (German, user-visible).
pub const CG_AFT_LABEL: &str = "hinten";

/// Altitude of the reference density rho0 [m]: equivalent air speeds
/// refer to the ISA sea-level density (ISO 2533), as the gust formulas of
/// CS 23.341 and 23.425 require. Definition, not a tuning value.
pub(super) const SEA_LEVEL_ALTITUDE_M: f64 = 0.0;

/// Fin aspect-ratio factor without an entered value [-]: geometric aspect
/// ratio h^2/S_vt, no end-plate effect of fuselage or horizontal tail
/// (conservative: lower lift slope, lower fin gust load than with an
/// end-plate factor > 1).
const DEFAULT_FIN_ASPECT_RATIO_FACTOR: f64 = 1.0;

/// Source name of the stage-1 wing deck (written into its header only).
const STAGE1_SOURCE: &str = "regulation stage 1";

/// Source name of the fin deck run for the fuselage torsion lever
/// (written into its header only).
const FIN_CENTER_SOURCE: &str = "regulation fin centre of pressure";

/// Smallest |root shear| of a fin deck case [N] for which MB/Q gives its
/// centre of pressure; below it (no side force) the geometric centre is
/// kept. 1 N against fin loads of kN: only excludes a zero case, it does
/// not change a real one.
const FIN_CENTER_MIN_SHEAR_N: f64 = 1.0;

/// The regulation load generator.
pub struct RegulationLoads;

impl LoadGenerator for RegulationLoads {
    fn generate(
        &self,
        project: &Project,
        derived: &Derived,
    ) -> Result<ResolvedLoads, Vec<InputError>> {
        let Some(input) = &project.load_cases.regulation else {
            return Err(vec![InputError::new(
                "load_cases.regulation",
                "source \"regulation\" needs the generator input",
            )]);
        };
        let lists = &project.load_cases;
        if !lists.wing.is_empty() || !lists.horizontal_tail.is_empty() || !lists.fuselage.is_empty()
        {
            return Err(vec![InputError::new(
                "load_cases",
                "with source \"regulation\" the case lists wing, horizontal_tail and fuselage \
                 must be empty (they are generated)",
            )]);
        }
        match input.code {
            AirworthinessCode::Cs23 => generate_cs23(project, derived, input),
        }
    }
}

/// Mapping of the project onto [`cs23::Aircraft`] (aero coefficients
/// still empty).
fn aircraft(
    project: &Project,
    derived: &Derived,
    input: &RegulationLoadInput,
) -> Result<Aircraft, Vec<InputError>> {
    let mut errors = Vec::new();
    let factor = |name: &str, errors: &mut Vec<InputError>| -> Option<f64> {
        let value = project.load_factors.get(name).copied();
        if value.is_none() {
            errors.push(InputError::new(
                "load_factors",
                format!("the regulation generator needs the load factor \"{name}\""),
            ));
        }
        value
    };
    let n_positive = factor(load_factor_names::MANEUVER_POSITIVE, &mut errors).unwrap_or(0.0);
    let n_negative = factor(load_factor_names::MANEUVER_NEGATIVE, &mut errors).unwrap_or(0.0);
    let n_flaps = input
        .wing
        .flap_distribution
        .as_ref()
        .and_then(|_| factor(load_factor_names::FLAPS_POSITIVE, &mut errors));
    // the entered load factors must not be below the minima of the code
    let max_mass = project
        .mass_cases
        .iter()
        .map(|c| c.mass_kg)
        .fold(0.0, f64::max);
    let min_positive = cs23::minimum_positive_load_factor(input.category, max_mass);
    if n_positive < min_positive - ROUNDING_NOISE {
        errors.push(InputError::new(
            format!("load_factors.{}", load_factor_names::MANEUVER_POSITIVE),
            format!("{n_positive} is below the minimum {min_positive:.2} of 23.337(a)"),
        ));
    }
    let min_negative = cs23::minimum_negative_load_factor_magnitude(input.category, n_positive);
    if -n_negative < min_negative - ROUNDING_NOISE {
        errors.push(InputError::new(
            format!("load_factors.{}", load_factor_names::MANEUVER_NEGATIVE),
            format!("{n_negative} is above -{min_negative:.2} (23.337(b))"),
        ));
    }
    if let Some(n) = n_flaps.filter(|&n| n < cs23::FLAPS_MIN_POSITIVE_LOAD_FACTOR - ROUNDING_NOISE)
    {
        errors.push(InputError::new(
            format!("load_factors.{}", load_factor_names::FLAPS_POSITIVE),
            format!(
                "{n} is below the minimum {} of 23.345",
                cs23::FLAPS_MIN_POSITIVE_LOAD_FACTOR
            ),
        ));
    }
    if let Some(v) = input
        .wing
        .high_speed_flap
        .as_ref()
        .map(|f| f.above_speed_kmh)
    {
        // the moments at VA are those of the flap at 0 deg
        let va = project
            .mass_cases
            .iter()
            .filter_map(|c| c.speeds_kmh.get(speed_names::VA));
        let va = va.copied().fold(0.0, f64::max);
        if !(v.is_finite() && v >= va) {
            errors.push(InputError::new(
                "load_cases.regulation.wing.high_speed_flap.above_speed_kmh",
                format!("{v} is below the largest VA ({va} km/h)"),
            ));
        }
    }
    let speed = |m: usize, name: &str, errors: &mut Vec<InputError>| -> f64 {
        resolve_speed(project, m, &ValueRef::Name(name.into()), "speeds_kmh").unwrap_or_else(|e| {
            errors.push(e);
            0.0
        })
    };
    let masses: Vec<MassPoint> = project
        .mass_cases
        .iter()
        .enumerate()
        .map(|(m, case)| MassPoint {
            name: case.name.clone(),
            mass_kg: case.mass_kg,
            va_kmh: speed(m, speed_names::VA, &mut errors),
        })
        .collect();
    let vc_kmh = speed(0, speed_names::VC, &mut errors);
    let vd_kmh = speed(0, speed_names::VD, &mut errors);
    let vf_kmh = project.speeds_kmh.get(speed_names::VF).copied();
    if n_flaps.is_some() && vf_kmh.is_none() {
        errors.push(InputError::new(
            "speeds_kmh",
            "flap cases (regulation.wing.flap_distribution) need the speed \"VF\"",
        ));
    }
    let cgs = match &derived.cg_limits {
        Some(envelope) => {
            let outer = envelope.outer_range();
            // a limit that depends on the mass: its value at every mass case
            let by_mass = |side: usize| -> Vec<f64> {
                match envelope.points_by_mass() {
                    Some(_) => masses
                        .iter()
                        .map(|m| envelope.at(m.mass_kg)[side])
                        .collect(),
                    None => Vec::new(),
                }
            };
            [CG_FORWARD_LABEL, CG_AFT_LABEL]
                .iter()
                .enumerate()
                .map(|(side, label)| CgPoint {
                    label: (*label).into(),
                    x_m: outer[side],
                    x_by_mass_m: by_mass(side),
                })
                .collect()
        }
        None => derived
            .mass_cases
            .iter()
            .map(|c| CgPoint {
                label: format!("{:.0}%", c.cg_mac_pct),
                x_m: c.cg_x_m,
                x_by_mass_m: Vec::new(),
            })
            .collect(),
    };
    let (Some(tail), Some(tail_geometry), Some(tail_derived)) = (
        &project.components.horizontal_tail,
        &derived.horizontal_tail,
        derived.tail,
    ) else {
        errors.push(InputError::new(
            "components.horizontal_tail",
            "the regulation generator needs a horizontal tail",
        ));
        return Err(errors);
    };
    let Some(fuselage) = &project.components.fuselage else {
        errors.push(InputError::new(
            "components.fuselage",
            "the regulation generator needs the fuselage outline (radii of gyration)",
        ));
        return Err(errors);
    };
    let fuselage_length_m = fuselage.x_range_m().map_or(0.0, |(a, b)| b - a);
    let fin = project
        .components
        .vertical_tail
        .as_ref()
        .zip(derived.vertical_tail)
        .map(|(vt, geometry)| {
            let axis_z = fuselage
                .height_at(geometry.center_of_pressure_x_m)
                .map_or(0.0, |h| h.axis_z_m);
            cs23::Fin {
                // both fins of a wing-tip pair act in the yawing conditions
                area_m2: vt.count() as f64 * geometry.area_m2,
                mean_chord_m: geometry.area_m2 / vt.height_m,
                center_of_pressure_x_m: geometry.center_of_pressure_x_m,
                center_of_pressure_height_m: geometry.center_of_pressure_z_m - axis_z,
                rudder_full_effective_deg: rudder_full_effective_deg(vt),
            }
        });
    if errors.is_empty() {
        Ok(Aircraft {
            engine_failure: None,
            canard_wash: Default::default(),
            gust_altitude: gust_altitude(project, derived, input),
            category: input.category,
            rho0: crate::consts::isa_density(SEA_LEVEL_ALTITUDE_M),
            wing_area_m2: derived.wing.area_m2,
            wing_span_m: 2.0 * derived.wing.half_span_m,
            wing_mac_m: derived.wing.mac_m,
            pitch_surface_role: tail.role,
            tail_x_m: tail_derived.neutral_point_x_m,
            tail_area_m2: tail_geometry.area_m2,
            tail_half_span_m: tail_geometry.half_span_m,
            tail_mass_kg: tail.mass_kg,
            delta_alpha_h_deg: tail_derived.delta_alpha_h_deg,
            // V-tail: L = q S a_N cos(G) tau delta = q S (a_N cos^2(G))
            // (tau delta / cos(G)) on the equivalent horizontal tail
            elevator_full_effective_deg: input.elevator_full_effective_deg
                / if tail.role.is_v_tail() {
                    (tail.placement.dihedral_deg * DEG_TO_RAD).cos()
                } else {
                    1.0
                },
            fin,
            fuselage_length_m,
            pitch_gyration_ratio: input.pitch_gyration_ratio,
            yaw_gyration_ratio: input.yaw_gyration_ratio,
            n_positive,
            n_negative,
            n_flaps,
            vc_kmh,
            vd_kmh,
            vf_kmh,
            masses,
            cgs,
            aero: AeroCoefficients::default(),
            lift_limits: cs23::LiftLimits {
                cl_max_clean: project.aerodynamics.cl_max_clean,
                cl_max_flaps: project.aerodynamics.cl_max_flaps,
                cl_min: project.aerodynamics.cl_min,
            },
            yawing_loads: None,
        })
    } else {
        Err(errors)
    }
}

/// Altitude and planforms of the gusts with flaps retracted; None without
/// `max_operating_altitude_m`.
fn gust_altitude(
    project: &Project,
    derived: &Derived,
    input: &RegulationLoadInput,
) -> Option<cs23::GustAltitude> {
    let altitude_m = input
        .max_operating_altitude_m?
        .min(cs23::GUST_FULL_VELOCITY_ALTITUDE_M);
    // (chord, leading edge) at the root and at the tip
    let planform =
        |aspect_ratio: f64, length_m: f64, root: (f64, f64), tip: (f64, f64)| cs23::SlopePlanform {
            aspect_ratio,
            half_chord_sweep_tan: (tip.1 + tip.0 / 2.0 - root.1 - root.0 / 2.0) / length_m,
        };
    let surface = |g: &super::derive::SurfaceGeometry| {
        planform(
            g.aspect_ratio,
            g.half_span_m,
            g.table_chord_at(0.0),
            g.table_chord_at(g.half_span_m),
        )
    };
    Some(cs23::GustAltitude {
        altitude_m,
        wing: surface(&derived.wing),
        tail: derived
            .horizontal_tail
            .as_ref()
            .map(surface)
            .unwrap_or_default(),
        fin: project
            .components
            .vertical_tail
            .as_ref()
            .zip(derived.vertical_tail)
            .map(|(vt, g)| {
                planform(
                    input
                        .fin_aspect_ratio_factor
                        .unwrap_or(DEFAULT_FIN_ASPECT_RATIO_FACTOR)
                        * vt.height_m.powi(2)
                        / (vt.count() as f64 * g.area_m2),
                    vt.height_m,
                    vt.chord_at(0.0),
                    vt.chord_at(vt.height_m),
                )
            })
            .unwrap_or_default(),
    })
}

/// Effective rudder angle at full deflection, tau delta_max [deg]: the
/// thin-airfoil effectiveness of the rudder chord times the larger of the
/// two deflection limits (the same tau as the rudder cases). None without
/// a rudder with deflection limits.
fn rudder_full_effective_deg(fin: &VerticalTail) -> Option<f64> {
    fin.control_surfaces.iter().find_map(|rudder| {
        let limits = rudder.deflection_limits_deg?;
        let delta = limits
            .trailing_edge_down_deg
            .abs()
            .max(limits.trailing_edge_up_deg.abs());
        Some(
            cs23_controls::flap_effectiveness(rudder.mean_chord_ratio(&|h| fin.chord_at(h).0))
                * delta,
        )
    })
}

/// Sign of the right-wing deflection of a control-surface alpha
/// distribution (+1: trailing edge down); None for a polygon
/// distribution or a zero angle.
fn roll_sign(project: &Project, name: &Option<String>) -> Option<f64> {
    let distribution = project
        .components
        .wing
        .alpha_distributions
        .iter()
        .find(|d| Some(&d.name) == name.as_ref())?;
    distribution.control_surface.as_ref()?;
    distribution
        .effective_angle_deg
        .filter(|&a| a != 0.0)
        .map(f64::signum)
}

/// The PKTL loads of a transfer set in the parent deck: points on the
/// hinge line (x = x_LE + hinge fraction c of the chord tables, the
/// reference of the shear-centre line), the moment about the hinge line
/// (+ raises the trailing edge = nose down) as M_y = -M.
fn deck_transfer_loads(
    transfer: &super::control::SurfaceTransfer,
    geometry: &super::derive::SurfaceGeometry,
) -> Vec<super::loads::DeckPointLoad> {
    transfer
        .loads
        .iter()
        .enumerate()
        .map(|(k, load)| {
            let (chord, x_le) = geometry.table_chord_at(load.y_m);
            super::loads::DeckPointLoad {
                y_m: round_decimals(load.y_m, LENGTH_DECIMALS),
                force_n: round_decimals(load.force_n, POINT_FORCE_DECIMALS),
                x_m: Some(round_decimals(
                    x_le + transfer.hinge_fraction[k] * chord,
                    LENGTH_DECIMALS,
                )),
                torsion_moment_n_m: round_decimals(-load.moment_n_m, POINT_MOMENT_DECIMALS),
                bending_moment_n_m: 0.0,
                source: if k == 0 {
                    format!(
                        "PKTL: {} \"{}\" to the hinges (transfer set, docs/PROJECT.md)",
                        transfer.surface, transfer.surface_case
                    )
                } else {
                    String::new()
                },
            }
        })
        .collect()
}

/// Resolution of the speed of the generated ground cases [decimals of
/// km/h]: 0.1 km/h (VS0 only scales the profile moments).
pub const GROUND_SPEED_DECIMALS: usize = 1;

/// The landing inertia load factor: `landing_inertia_load_factor`, at
/// least the 2.67 of 23.473(g); absent: 2.67.
fn landing_load_factor(input: &RegulationLoadInput) -> Result<f64, Vec<InputError>> {
    match input.landing_inertia_load_factor {
        None => Ok(cs23::LANDING_INERTIA_LOAD_FACTOR),
        Some(n) if n.is_finite() && n >= cs23::LANDING_INERTIA_LOAD_FACTOR => Ok(n),
        Some(n) => Err(vec![InputError::new(
            "load_cases.regulation.landing_inertia_load_factor",
            format!(
                "{n} is below the minimum {} of 23.473(g)",
                cs23::LANDING_INERTIA_LOAD_FACTOR
            ),
        )]),
    }
}

/// The wing ground cases (23.473-23.493, docs/PROJECT.md "Wing landing
/// cases") with the main-gear ground reaction and the gear inertia as
/// PKTL loads, and the report detail. Empty without main-gear items on
/// the wing (`extended_position`) or without a maximum lift coefficient
/// for the speed VS0 (cl_max_flaps, else cl_max_clean).
fn landing_wing_cases(
    project: &Project,
    derived: &Derived,
    input: &RegulationLoadInput,
    ac: &Aircraft,
    n_landing: f64,
) -> Vec<(cs23::LandingCase, ResolvedWingCase, String)> {
    let geometry = &derived.wing;
    let root_x = geometry.placement.root_leading_edge_x_m;
    let Some(cl_max) = ac.lift_limits.cl_max_flaps.or(ac.lift_limits.cl_max_clean) else {
        return Vec::new();
    };
    let ground_z = input
        .nose_gear
        .as_ref()
        .and_then(|g| derived.points.get(&g.main_gear))
        .map(|p| p.z_m);
    let mut out = Vec::new();
    for case in cs23::landing_cases(ac, n_landing) {
        let (_, gear) = super::masses::wing_items_on_ground(project, derived, case.mass);
        let gear_kg: f64 = gear.iter().map(|g| g.0).sum();
        if gear_kg <= 0.0 {
            continue;
        }
        // ground contact: mass-weighted extended position of the gear items
        let mean = |k: usize| gear.iter().map(|g| g.0 * g.1[k]).sum::<f64>() / gear_kg;
        let (x, y) = (mean(0), mean(1));
        let z = ground_z.unwrap_or_else(|| mean(2));
        let lever_z = z - geometry.global_z(y);
        let mass_kg = ac.masses[case.mass].mass_kg;
        let speed = stall_speed_kmh(mass_kg, ac.rho0, ac.wing_area_m2, cl_max);
        let mut point_loads = vec![super::loads::DeckPointLoad {
            y_m: round_decimals(y, LENGTH_DECIMALS),
            force_n: round_decimals(case.vertical_n, POINT_FORCE_DECIMALS),
            x_m: Some(round_decimals(x - root_x, LENGTH_DECIMALS)),
            torsion_moment_n_m: round_decimals(lever_z * case.drag_n, POINT_MOMENT_DECIMALS),
            bending_moment_n_m: round_decimals(-lever_z * case.side_n, POINT_MOMENT_DECIMALS),
            source: format!(
                "PKTL: main-gear ground reaction V {:.0} N, D {:.0} N, S {:.0} N at z = {z:.3} m; gear inertia",
                case.vertical_n, case.drag_n, case.side_n
            ),
        }];
        for &(item_kg, p) in &gear {
            point_loads.push(super::loads::DeckPointLoad {
                y_m: round_decimals(p[1], LENGTH_DECIMALS),
                force_n: round_decimals(-case.load_factor * item_kg * G0, POINT_FORCE_DECIMALS),
                x_m: Some(round_decimals(p[0] - root_x, LENGTH_DECIMALS)),
                torsion_moment_n_m: 0.0,
                bending_moment_n_m: 0.0,
                source: String::new(),
            });
        }
        let resolved = ResolvedWingCase {
            horizontal_lift_n: 0.0,
            title: case.title.clone(),
            mass_case: case.mass,
            load_factor: round_decimals(case.load_factor, LOAD_FACTOR_DECIMALS),
            speed_kmh: round_decimals(speed, GROUND_SPEED_DECIMALS),
            distributions: input.wing.base_distributions.clone(),
            tail_correction: false,
            point_loads,
            landing_lift_fraction: Some(case.lift_fraction),
        };
        let detail = format!(
            "Hauptfahrwerk je Seite: V = {:.0} N, D = {:.0} N, S = {:.0} N; Flügelauftrieb {:.2} W; VS0",
            case.vertical_n, case.drag_n, case.side_n, case.lift_fraction
        );
        out.push((case, resolved, detail));
    }
    out
}

/// Distributions of every wing case with retracted flaps at a speed
/// [km/h EAS]: the base ones and the flap of the fast flight.
fn retracted_distributions(input: &RegulationWingInput, speed_kmh: f64) -> Vec<String> {
    let mut names = input.base_distributions.clone();
    let turned_up = input
        .high_speed_flap
        .as_ref()
        .filter(|f| speed_kmh > f.above_speed_kmh);
    names.extend(turned_up.map(|f| f.distribution.clone()));
    names
}

/// Alpha distributions of a wing case.
fn distributions(
    input: &RegulationWingInput,
    configuration: WingConfiguration,
    speed_kmh: f64,
) -> Vec<String> {
    let mut names = match configuration {
        WingConfiguration::Flaps => input.base_distributions.clone(),
        _ => retracted_distributions(input, speed_kmh),
    };
    let extra = match configuration {
        WingConfiguration::Clean => None,
        WingConfiguration::Flaps => input.flap_distribution.clone(),
        WingConfiguration::AileronVa => input.aileron_va_distribution.clone(),
        WingConfiguration::AileronVd => input.aileron_vd_distribution.clone(),
    };
    names.extend(extra);
    names
}

fn resolved_wing(input: &RegulationWingInput, cases: &[cs23::WingCase]) -> Vec<ResolvedWingCase> {
    cases
        .iter()
        .map(|case| ResolvedWingCase {
            title: case.title.clone(),
            mass_case: case.mass,
            load_factor: round_decimals(case.load_factor, LOAD_FACTOR_DECIMALS),
            speed_kmh: case.speed_kmh,
            distributions: distributions(input, case.configuration, case.speed_kmh),
            tail_correction: case.tail_correction,
            point_loads: Vec::new(),
            landing_lift_fraction: None,
            horizontal_lift_n: 0.0,
        })
        .collect()
}

/// Zero-lift pitching moment of the wing from the strip moments of a
/// computed case: CM = INT cm c^2 dy / INT c^2 dy (S MAC = 2 INT c^2 dy),
/// trapezoidal over the output stations.
fn wing_moment_coefficient(case: &out::LoadCaseOut) -> f64 {
    let (mut moment, mut norm) = (0.0, 0.0);
    for w in case.stations.windows(2) {
        let dy = w[1].y_m - w[0].y_m;
        let f = |s: &out::LoadStationOut| {
            (
                s.pitching_moment_coefficient * s.chord_m.powi(2),
                s.chord_m.powi(2),
            )
        };
        let (a, b) = (f(&w[0]), f(&w[1]));
        moment += 0.5 * (a.0 + b.0) * dy;
        norm += 0.5 * (a.1 + b.1) * dy;
    }
    if norm > 0.0 {
        moment / norm
    } else {
        0.0
    }
}

/// Stage 1: the aerodynamic coefficients from the lattice of the airplane
/// and the zero-lift moments from the wing deck with the non-gust cases.
fn stage1_aero(
    project: &Project,
    derived: &Derived,
    input: &RegulationLoadInput,
    ac: &Aircraft,
    options: WingCaseOptions,
) -> Result<AeroCoefficients, Vec<InputError>> {
    let cases = cs23::wing_cases(
        ac,
        WingCaseOptions {
            gusts: false,
            ..options
        },
    );
    let loads = ResolvedLoads {
        wing: resolved_wing(&input.wing, &cases),
        ..Default::default()
    };
    let document = build::wing_document(project, derived, &loads, STAGE1_SOURCE)?;
    let output = run_document(project, &document, &project.components.wing.deck_name)?;
    let stage_error = |message: &str| {
        vec![InputError::new(
            "load_cases.regulation",
            format!("stage 1 (wing deck): {message}"),
        )]
    };
    let lattice = AirplaneCoefficients::new(project, derived, 0.0)
        .ok_or_else(|| stage_error("no vortex lattice of the airplane"))?;
    let horizontal = lattice
        .horizontal
        .ok_or_else(|| stage_error("needs the horizontal tail"))?;
    let computed: Vec<&out::LoadCaseOut> = output
        .load_cases
        .iter()
        .filter(|c| matches!(c.kind, LoadCaseKind::Last))
        .collect();
    if computed.len() != cases.len() {
        return Err(stage_error(&format!(
            "{} LAST cases computed, {} generated",
            computed.len(),
            cases.len()
        )));
    }
    let limit = input
        .wing
        .high_speed_flap
        .as_ref()
        .map(|f| f.above_speed_kmh);
    // `fast`: with the flap of the fast flight
    let moment = |configuration: WingConfiguration, fast: bool| {
        cases
            .iter()
            .zip(&computed)
            .find(|(case, _)| {
                case.configuration == configuration
                    && !case.tail_correction
                    && (configuration == WingConfiguration::Flaps
                        || limit.is_some_and(|v| case.speed_kmh > v) == fast)
            })
            .map(|(_, out)| wing_moment_coefficient(out))
    };
    let cm0_clean = moment(WingConfiguration::Clean, false).unwrap_or(0.0);
    let high_speed_flap =
        limit
            .zip(moment(WingConfiguration::Clean, true))
            .map(|(above_speed_kmh, cm0)| cs23::HighSpeedMoment {
                above_speed_kmh,
                cm0,
            });
    let fin_lift_slope_per_rad = match (&project.components.vertical_tail, ac.fin) {
        (Some(vt), Some(fin)) => cs23::helmbold_lift_slope_per_rad(
            input
                .fin_aspect_ratio_factor
                .unwrap_or(DEFAULT_FIN_ASPECT_RATIO_FACTOR)
                * vt.height_m.powi(2)
                / fin.area_m2,
        ),
        _ => 0.0,
    };
    let wash_factor = match project.aerodynamics.canard_upwash_factor {
        Some(f) if ac.pitch_surface_role.is_canard() => {
            if !(f.is_finite() && f >= 1.0) {
                return Err(vec![InputError::new(
                    "aerodynamics.canard_upwash_factor",
                    format!("{f} is not an upwash factor 1 + d eps_u/d alpha >= 1"),
                )]);
            }
            f
        }
        _ => horizontal.wash_factor,
    };
    Ok(AeroCoefficients {
        wing_lift_slope_per_rad: lattice.wing_lift_slope_per_rad,
        tail_lift_slope_per_rad: horizontal.lift_slope_per_rad,
        wash_factor,
        wing_body_aerodynamic_center_x_m: lattice.wing_aerodynamic_center_x_m
            - derived.fuselage_neutral_point_shift_m,
        cm0_clean,
        cm0_flaps: moment(WingConfiguration::Flaps, false).unwrap_or(cm0_clean),
        high_speed_flap,
        fin_lift_slope_per_rad,
    })
}

/// Sweep in the coefficients of stage 1 (docs/PROJECT.md "Sweep in the lift
/// distribution") that the lattice of the airplane does not give: zero-lift
/// moment of the wing, lift slope of the fin (the Helmbold formula knows the
/// aspect ratio only).
fn apply_sweep(
    project: &Project,
    input: &RegulationLoadInput,
    ac: &mut Aircraft,
    wing: Option<&WingSweep>,
) {
    if let Some(wing) = wing {
        let moment = |configuration, speed_kmh| {
            wing.zero_lift_moment_coefficient(&distributions(&input.wing, configuration, speed_kmh))
        };
        ac.aero.cm0_clean += moment(WingConfiguration::Clean, 0.0);
        ac.aero.cm0_flaps += moment(WingConfiguration::Flaps, 0.0);
        if let Some(flap) = &mut ac.aero.high_speed_flap {
            flap.cm0 += moment(WingConfiguration::Clean, f64::INFINITY);
        }
    }
    if let Some(fin) = sweep::fin_model(project) {
        ac.aero.fin_lift_slope_per_rad *= fin.slope_ratio(Symmetry::Symmetric);
    }
}

/// Compute a generated deck.
fn run_document(
    project: &Project,
    document: &input_json::InputDocument,
    deck_name: &str,
) -> Result<Output, Vec<InputError>> {
    let data = input_json::to_dat(document).map_err(|e| e.0)?;
    let options = RunOptions {
        params: super::params(project),
        ..Default::default()
    };
    let results = run_bytes(data.clone(), &options);
    let file = format!("{deck_name}.dat");
    let context = out::RunContext {
        file: &file,
        data: &data,
        params: &options.params,
    };
    Ok(out::build(&results, &context))
}

/// Name of the vertical-tail mass among the mass points of the fuselage
/// cases.
pub const VERTICAL_TAIL_MASS_NAME: &str = "vertical_tail";

/// The concentrated masses with their x (with a mass breakdown the empty
/// items attached to the fuselage or the vertical tail, both sides of a
/// mirrored item; else `concentrated_masses`) and the vertical-tail
/// component mass (`mass_kg`, with the rudder). `ground`: the landing
/// gear extended, i.e. an item's `extended_position` where it has one
/// (the ground cases 23.473(g), 23.499); else the flight position.
fn mass_points(
    project: &Project,
    derived: &Derived,
    input: &RegulationLoadInput,
    ground: bool,
) -> Result<Vec<(String, cs23::PointMass)>, Vec<InputError>> {
    let mut errors = Vec::new();
    let mut points = Vec::new();
    if let Some(breakdown) = &project.mass_breakdown {
        for (i, item) in breakdown.items.iter().enumerate() {
            if item.category != MassCategory::Empty
                || !matches!(
                    item.attached_to,
                    MassAttachment::Fuselage | MassAttachment::VerticalTail
                )
            {
                continue;
            }
            let extended = item
                .extended_position
                .filter(|_| ground)
                .map(|p| [p.x_m, p.y_m, p.z_m]);
            match extended.or_else(|| super::masses::item_position(item, derived)) {
                Some(p) => points.push((
                    item.name.clone(),
                    cs23::PointMass {
                        mass_kg: item.mass_kg * if item.mirrored { 2.0 } else { 1.0 },
                        x_m: p[0],
                    },
                )),
                None => errors.push(InputError::new(
                    format!("mass_breakdown.items[{i}].at"),
                    format!("position of \"{}\" unknown", item.name),
                )),
            }
        }
    } else {
        for (i, mass) in input.concentrated_masses.iter().enumerate() {
            match derived.point_x_m(
                &mass.at,
                &format!("load_cases.regulation.concentrated_masses[{i}].at"),
            ) {
                Ok(x_m) => points.push((
                    mass.name.clone(),
                    cs23::PointMass {
                        mass_kg: mass.mass_kg,
                        x_m,
                    },
                )),
                Err(e) => errors.push(e),
            }
        }
    }
    // the vertical-tail mass (with the rudder) at its assumed centre of
    // gravity: the fin is a component of its own, not a concentrated mass
    if let (Some(mass_kg), Some(geometry)) = (
        project
            .components
            .vertical_tail
            .as_ref()
            .filter(|fin| fin.wing_tips().is_none())
            .and_then(|fin| fin.mass_kg),
        derived.vertical_tail,
    ) {
        points.push((
            VERTICAL_TAIL_MASS_NAME.into(),
            cs23::PointMass {
                mass_kg,
                x_m: geometry.mass_center_x_m,
            },
        ));
    }
    if errors.is_empty() {
        Ok(points)
    } else {
        Err(errors)
    }
}

/// The RUPL loads of a fuselage case from the mass lumps of a cantilever
/// (docs/PROJECT.md "Fuselage line mass"): inertia F_V = -n g m at the
/// lump, the torsion of off-centre masses M_D = -n g sum m y (moment
/// about the x axis, horizontal case of the pair). The station is rounded
/// to [`LENGTH_DECIMALS`] and kept on the free side of the cut next to it
/// on the clamp side, so the rounding never moves a lump across a cut.
/// Loads that round to zero are left out.
fn fuselage_point_loads(
    lumps: &[fuselage_mass::MassLump],
    load_factor: f64,
    cuts: &[f64],
    forward: bool,
    clamp_x_m: f64,
) -> Vec<FuselageDeckPointLoad> {
    let step = 10f64.powi(-(LENGTH_DECIMALS as i32));
    let total_kg: f64 = lumps.iter().map(|l| l.mass_kg).sum();
    let mut loads = Vec::new();
    for lump in lumps {
        let mut x = round_decimals(lump.x_m, LENGTH_DECIMALS);
        for &cut in cuts {
            // a lump not seen by this cut must stay off it
            if forward && lump.x_m > cut && x <= cut {
                x = cut + step;
            } else if !forward && lump.x_m < cut && x >= cut {
                x = cut - step;
            }
        }
        let vertical = round_decimals(-load_factor * G0 * lump.mass_kg, POINT_FORCE_DECIMALS);
        let torsion = round_decimals(
            -load_factor * G0 * lump.y_moment_kg_m,
            POINT_MOMENT_DECIMALS,
        );
        if vertical == 0.0 && torsion == 0.0 {
            continue;
        }
        loads.push(FuselageDeckPointLoad {
            x_m: x,
            // + 0.0: a rounded -0 is written as 0
            vertical_force_n: vertical + 0.0,
            horizontal_force_n: 0.0,
            torsion_moment_n_m: torsion + 0.0,
            clamp_x_m,
            source: if loads.is_empty() {
                format!(
                    "RUPL: inertia n = {load_factor:.2} of the fuselage masses on the free side \
                     outside the resultant, {total_kg:.1} kg in {} lumps (one per section \
                     interval, at its centre of gravity)",
                    lumps.len()
                )
            } else {
                String::new()
            },
        });
    }
    loads
}

/// Height of the fin centre of pressure above the fuselage axis [m] per
/// fin case (order of `cases` = order of `cs23::fin_loads`), from the fin
/// deck: the root MB/Q is the spanwise centre of the computed side-force
/// distribution above the fin root (the fin's inertia relief is spread
/// like its mass and changes the ratio little). It replaces the MAC
/// height of the geometric centre, keeping the fuselage axis z at the
/// geometric centre of pressure: h = h_geom + MB/Q - (z_cp,geom - z_root).
/// A case without side force keeps the geometric height.
fn fin_deck_center_heights(
    project: &Project,
    derived: &Derived,
    ac: &Aircraft,
    cases: &[ResolvedFinCase],
) -> Result<Option<Vec<f64>>, Vec<InputError>> {
    let (Some(vt), Some(geometry), Some(fin)) = (
        &project.components.vertical_tail,
        derived.vertical_tail,
        ac.fin,
    ) else {
        return Ok(None);
    };
    let loads = ResolvedLoads {
        vertical_tail: cases.to_vec(),
        ..Default::default()
    };
    let Some(document) = build::fin_document(project, derived, &loads, FIN_CENTER_SOURCE)? else {
        return Ok(None);
    };
    let output = run_document(project, &document, vt.deck_name.as_deref().unwrap_or("fin"))?;
    let computed: Vec<&out::LoadCaseOut> = output
        .load_cases
        .iter()
        .filter(|c| matches!(c.kind, LoadCaseKind::Last))
        .collect();
    if computed.len() != cases.len() {
        return Err(vec![InputError::new(
            "components.vertical_tail",
            format!(
                "fin deck: {} LAST cases computed, {} generated",
                computed.len(),
                cases.len()
            ),
        )]);
    }
    let mac_height_m = geometry.center_of_pressure_z_m - geometry.frame.origin_m[2];
    Ok(Some(
        computed
            .iter()
            .map(|case| match case.stations.first() {
                Some(root) if root.shear_force_n.abs() >= FIN_CENTER_MIN_SHEAR_N => {
                    fin.center_of_pressure_height_m + root.bending_moment_n_m / root.shear_force_n
                        - mac_height_m
                }
                _ => fin.center_of_pressure_height_m,
            })
            .collect(),
    ))
}

/// Take-off power [kW] and propeller speed [1/min] of `engine`
/// (23.361(a)(1), 23.345(d)(2)): `takeoff_power_kw` /
/// `takeoff_propeller_rpm`, absent: the maximum continuous values. The
/// take-off power must not be below the maximum continuous power.
fn takeoff_power(engine: &crate::project::model::EngineInput) -> Result<(f64, f64), InputError> {
    let path = "load_cases.regulation.engine";
    let power = engine.takeoff_power_kw.unwrap_or(engine.power_kw);
    let rpm = engine.takeoff_propeller_rpm.unwrap_or(engine.propeller_rpm);
    if !(power.is_finite() && power >= engine.power_kw) {
        return Err(InputError::new(
            format!("{path}.takeoff_power_kw"),
            format!(
                "the take-off power {power} kW must not be below the maximum continuous power {} kW",
                engine.power_kw
            ),
        ));
    }
    if !(rpm.is_finite() && rpm > 0.0) {
        return Err(InputError::new(
            format!("{path}.takeoff_propeller_rpm"),
            "the propeller speed must be positive",
        ));
    }
    Ok((power, rpm))
}

/// Lever arm of the force couple that stands for a free moment of an engine
/// in the fuselage deck [m]. The second force lies this far beyond the
/// engine on the free side, so every cut between engine and clamp gets the
/// exact moment and no shear force; the value only scales the two forces.
const ENGINE_COUPLE_ARM_M: f64 = 0.1;

/// The free moments of an engine as RUPL couples at the engine.
fn engine_couple(
    m: &cs23::EngineMoments,
    forward: bool,
    clamp_x_m: f64,
) -> [FuselageDeckPointLoad; 2] {
    let outward = if forward { -1.0 } else { 1.0 };
    let x = round_decimals(m.x_m, LENGTH_DECIMALS);
    // the deck moment is sum (x - x_cut) F: nose up is negative
    let vertical = round_decimals(
        -m.nose_up_n_m / (outward * ENGINE_COUPLE_ARM_M),
        POINT_FORCE_DECIMALS,
    );
    let horizontal = round_decimals(
        m.yawing_n_m / (outward * ENGINE_COUPLE_ARM_M),
        POINT_FORCE_DECIMALS,
    );
    let load = |x_m: f64, sign: f64| FuselageDeckPointLoad {
        x_m,
        vertical_force_n: sign * vertical + 0.0,
        horizontal_force_n: sign * horizontal + 0.0,
        torsion_moment_n_m: 0.0,
        clamp_x_m,
        source: if sign < 0.0 {
            format!(
                "RUPL: couple of the engine moments at x = {x:.3} m, nose up {:.0} N m, yawing \
                 {:.0} N m",
                m.nose_up_n_m, m.yawing_n_m
            )
        } else {
            String::new()
        },
    };
    [
        load(x, -1.0),
        load(
            round_decimals(x + outward * ENGINE_COUPLE_ARM_M, LENGTH_DECIMALS),
            1.0,
        ),
    ]
}

/// The mass item named `name` of the mass breakdown.
fn mass_item<'a>(project: &'a Project, name: &str) -> Option<&'a MassItem> {
    project
        .mass_breakdown
        .as_ref()?
        .items
        .iter()
        .find(|i| i.name == name)
}

/// The engine of the regulation input is a mass item on the wing (one
/// engine per side).
pub fn engine_on_wing(project: &Project) -> bool {
    project
        .load_cases
        .regulation
        .as_ref()
        .and_then(|r| r.engine.as_ref())
        .and_then(|e| mass_item(project, &e.mass))
        .is_some_and(|i| i.attached_to == MassAttachment::Wing)
}

/// The engine of the input in numbers with the name of its mass item; None
/// without one.
fn engine_installation(
    project: &Project,
    derived: &Derived,
    input: &RegulationLoadInput,
) -> Result<Option<(engine::Engine, String)>, Vec<InputError>> {
    let Some(entered) = &input.engine else {
        return Ok(None);
    };
    let path = "load_cases.regulation.engine";
    let mut errors = Vec::new();
    let torque_factor = cs23::engine_torque_factor(entered.cylinders).unwrap_or_else(|| {
        errors.push(InputError::new(
            format!("{path}.cylinders"),
            "23.361(c) has no torque factor for one cylinder",
        ));
        0.0
    });
    let (takeoff_power_kw, takeoff_rpm) = takeoff_power(entered).unwrap_or_else(|e| {
        errors.push(e);
        (entered.power_kw, entered.propeller_rpm)
    });
    if entered
        .stoppage_torque_n_m
        .is_some_and(|t| !(t.is_finite() && t >= 0.0))
    {
        errors.push(InputError::new(
            format!("{path}.stoppage_torque_n_m"),
            "the stoppage torque must not be negative",
        ));
    }
    if entered.axis_toe_deg.is_some() && !engine_on_wing(project) {
        errors.push(InputError::new(
            format!("{path}.axis_toe_deg"),
            "only for engines on the wing",
        ));
    }
    let propeller = propeller_data(project, entered).unwrap_or_else(|e| {
        errors.extend(e);
        None
    });
    let mut polar_inertia_kg_m2 = None;
    if let Some(p) = &entered.propeller {
        if p.windmilling_drag_thrust_ratio
            .is_some_and(|a| !(a.is_finite() && a >= 0.0))
        {
            errors.push(InputError::new(
                format!("{path}.propeller.windmilling_drag_thrust_ratio"),
                "the drag ratio must not be negative",
            ));
        }
        if let Some(name) = &p.mass {
            match mass_item(project, name) {
                Some(item) if super::masses::item_position(item, derived).is_some() => {
                    let inertia = super::masses::item_inertia(item, item.mass_kg)[0][0];
                    polar_inertia_kg_m2 = (inertia > 0.0).then_some(inertia);
                }
                _ => errors.push(InputError::new(
                    format!("{path}.propeller.mass"),
                    format!("unknown mass item \"{name}\""),
                )),
            }
        }
    }
    if !errors.is_empty() {
        return Err(errors);
    }
    Ok(Some((
        engine::Engine {
            power_kw: entered.power_kw,
            rpm: entered.propeller_rpm,
            takeoff_power_kw,
            takeoff_rpm,
            torque_factor,
            turboprop: entered.cylinders == 0,
            stoppage_torque_n_m: entered.stoppage_torque_n_m,
            polar_inertia_kg_m2,
            propeller,
        },
        entered.mass.clone(),
    )))
}

/// Position of an engine on the wing; None for one on the fuselage.
fn wing_engine(
    project: &Project,
    derived: &Derived,
    input: &RegulationLoadInput,
) -> Option<engine::WingEngine> {
    let entered = input.engine.as_ref()?;
    let item =
        mass_item(project, &entered.mass).filter(|i| i.attached_to == MassAttachment::Wing)?;
    let [x, y, z] = super::masses::item_position(item, derived)?;
    let propeller = entered
        .propeller
        .as_ref()
        .and_then(|p| p.mass.as_ref())
        .and_then(|name| mass_item(project, name));
    let disc_y_m = propeller
        .and_then(|p| super::masses::item_position(p, derived))
        .map_or(y.abs(), |p| p[1].abs());
    Some(engine::WingEngine {
        position_m: [x, y.abs(), z],
        mass_kg: item.mass_kg + propeller.map_or(0.0, |p| p.mass_kg),
        disc_y_m,
        toe_rad: entered.axis_toe_deg.unwrap_or(0.0) * DEG_TO_RAD,
    })
}

/// Data of the engine failure (23.367) for engines on the wing.
fn engine_failure(
    project: &Project,
    input: &RegulationLoadInput,
    engine: &engine::Engine,
    at: &engine::WingEngine,
) -> engine::EngineFailure {
    let outward_only = project
        .components
        .wing_tip_fins()
        .is_some_and(|(_, tips)| tips.rudder_motion == TipRudderMotion::OutwardOnly);
    engine::EngineFailure {
        engine: engine.clone(),
        disc_m: [
            engine
                .propeller
                .as_ref()
                .map_or(at.position_m[0], |p| p.disc_x_m),
            at.disc_y_m,
        ],
        toe_rad: at.toe_rad,
        windmilling_drag_thrust_ratio: input
            .engine
            .as_ref()
            .and_then(|e| e.propeller.as_ref())
            .and_then(|p| p.windmilling_drag_thrust_ratio)
            .unwrap_or(0.0),
        speeds_kmh: [speed_names::VMC, speed_names::VC, speed_names::VD]
            .iter()
            .filter_map(|name| project.speeds_kmh.get(*name).copied())
            .collect(),
        rudder_share: if outward_only { 0.5 } else { 1.0 },
    }
}

/// Propeller of the flap slipstream cases (CS 23.345(d)) from
/// `engine.propeller`; None without one. The thrust line lies at y = 0
/// (single tractor engine); disc x and axis z default to the fuselage nose
/// and the fuselage axis there.
fn propeller(
    project: &Project,
    input: &RegulationLoadInput,
) -> Result<Option<super::control::slipstream::Propeller>, Vec<InputError>> {
    // an engine on the wing: no slipstream on the flaps (thrust line off
    // y = 0, docs/PROJECT.md "Engine loads")
    let Some(engine) = input.engine.as_ref().filter(|_| !engine_on_wing(project)) else {
        return Ok(None);
    };
    propeller_data(project, engine)
}

/// The propeller of `engine` in numbers; None without one.
fn propeller_data(
    project: &Project,
    engine: &EngineInput,
) -> Result<Option<super::control::slipstream::Propeller>, Vec<InputError>> {
    let Some(prop) = &engine.propeller else {
        return Ok(None);
    };
    let path = "load_cases.regulation.engine.propeller";
    let mut errors = Vec::new();
    let takeoff_power_kw = match takeoff_power(engine) {
        Ok((power, _)) => power,
        Err(e) => {
            errors.push(e);
            engine.power_kw
        }
    };
    if prop.diameter_m.is_nan() || prop.diameter_m <= 0.0 {
        errors.push(InputError::new(
            format!("{path}.diameter_m"),
            "the propeller diameter must be positive",
        ));
    }
    if prop
        .efficiency
        .is_some_and(|eta| !(eta > 0.0 && eta <= 1.0))
    {
        errors.push(InputError::new(
            format!("{path}.efficiency"),
            "the propeller efficiency must lie in (0, 1]",
        ));
    }
    let fuselage = project.components.fuselage.as_ref();
    let disc_x_m = prop
        .disc_x_m
        .or_else(|| fuselage.and_then(|f| f.x_range_m()).map(|(nose, _)| nose));
    let Some(disc_x_m) = disc_x_m else {
        errors.push(InputError::new(
            format!("{path}.disc_x_m"),
            "needed without a fuselage outline",
        ));
        return Err(errors);
    };
    if !errors.is_empty() {
        return Err(errors);
    }
    let axis_z_m = prop.axis_z_m.unwrap_or_else(|| {
        fuselage
            .and_then(|f| f.height_at(disc_x_m))
            .map_or(0.0, |h| h.axis_z_m)
    });
    Ok(Some(super::control::slipstream::Propeller {
        max_continuous_power_w: engine.power_kw * crate::consts::W_PER_KW,
        takeoff_power_w: takeoff_power_kw * crate::consts::W_PER_KW,
        diameter_m: prop.diameter_m,
        efficiency: prop.efficiency,
        disc_x_m,
        axis_z_m,
    }))
}

fn point(derived: &Derived, name: &str, path: &str) -> Result<(f64, f64), InputError> {
    derived
        .points
        .get(name)
        .map(|p| (p.x_m, p.z_m))
        .ok_or_else(|| {
            let known: Vec<&str> = derived.points.keys().map(String::as_str).collect();
            InputError::new(
                path,
                format!("unknown point \"{name}\"; known: {}", known.join(", ")),
            )
        })
}

/// Keys of the optional overrides in `load_cases.regulation`.
pub mod override_keys {
    /// Replaces the wash factor at the horizontal surface [-]: the LSTB
    /// downwash factor 1 - d eps/d alpha of an aft tail (in (0, 1]) or
    /// the upwash factor 1 + d eps_u/d alpha of a canard (>= 1).
    pub const DOWNWASH_FACTOR: &str = "downwash_factor";
    /// Replaces the derived height of the fin centre of pressure above the
    /// fuselage axis [m] (lever of the fuselage torsion).
    pub const VERTICAL_TAIL_CENTER_OF_PRESSURE_HEIGHT_M: &str =
        "vertical_tail_center_of_pressure_height_m";
}

/// Replace derived quantities by the overrides of the generator input
/// (after stage 1, so the derived values are known); returns what was
/// replaced, for the report.
fn apply_overrides(
    input: &RegulationLoadInput,
    ac: &mut Aircraft,
) -> Result<Vec<RegulationOverride>, Vec<InputError>> {
    let mut overrides = Vec::new();
    let mut errors = Vec::new();
    let path = |key: &str| format!("load_cases.regulation.{key}");
    if let Some(value) = input.downwash_factor {
        let key = override_keys::DOWNWASH_FACTOR;
        let (valid, symbol, what) = match ac.pitch_surface_role {
            HorizontalSurfaceRole::Tail | HorizontalSurfaceRole::VTail => (
                value > 0.0 && value <= 1.0,
                "1 − dε/dα",
                "a downwash factor 1 - d eps/d alpha in (0, 1]",
            ),
            HorizontalSurfaceRole::Canard => (
                value.is_finite() && value >= 1.0,
                "1 + dε_u/dα",
                "an upwash factor 1 + d eps_u/d alpha >= 1 (canard)",
            ),
        };
        if valid {
            overrides.push(RegulationOverride {
                key: key.into(),
                symbol: symbol.into(),
                value,
                derived: ac.aero.wash_factor,
            });
            ac.aero.wash_factor = value;
        } else {
            errors.push(InputError::new(path(key), format!("{value} is not {what}")));
        }
    }
    if let Some(value) = input.vertical_tail_center_of_pressure_height_m {
        let key = override_keys::VERTICAL_TAIL_CENTER_OF_PRESSURE_HEIGHT_M;
        match ac.fin.as_mut() {
            Some(fin) => {
                overrides.push(RegulationOverride {
                    key: key.into(),
                    symbol: "Höhe Druckpunkt SLW über Rumpfachse [m]".into(),
                    value,
                    derived: fin.center_of_pressure_height_m,
                });
                fin.center_of_pressure_height_m = value;
            }
            None => errors.push(InputError::new(path(key), "needs components.vertical_tail")),
        }
    }
    if errors.is_empty() {
        Ok(overrides)
    } else {
        Err(errors)
    }
}

/// The V-tail of the project for the generator.
struct VTailSetup<'a> {
    data: v_tail::VTail,
    panel: v_tail::PanelModel,
    sweep: Option<sweep::SweepModel>,
    /// The ruddervator.
    surface: &'a ControlSurface,
    half_span_m: f64,
}

impl VTailSetup<'_> {
    /// Spanwise centre of the opposite panel load [m], sweep included.
    fn opposite_center_m(&self, ac: &Aircraft, value: &v_tail::PanelValue) -> f64 {
        let polygon =
            build::deflection_polygon(self.surface, value.rudder_effective_deg, self.half_span_m);
        let coefficient = panel_coefficient(ac, value);
        let shift = self.sweep.as_ref().map_or(0.0, |s| {
            s.center_shift_m(
                0.5 * ac.tail_area_m2 * coefficient,
                |y| crate::project::derive::interpolate(&polygon, y).unwrap_or(0.0) * DEG_TO_RAD,
                Symmetry::Antisymmetric,
            )
        });
        self.panel.antisymmetric_center_m(&polygon, coefficient) + shift
    }
}

/// V-tail data from the project and the stage-1 coefficients; None for
/// another tail ([`super::validate`] has checked the input).
fn v_tail_setup<'a>(
    project: &'a Project,
    derived: &Derived,
    ac: &Aircraft,
) -> Option<VTailSetup<'a>> {
    let tail = project
        .components
        .horizontal_tail
        .as_ref()
        .filter(|t| t.role.is_v_tail())?;
    let geometry = derived.horizontal_tail.as_ref()?;
    let surface = tail.control_surfaces.first()?;
    let dihedral_rad = tail.placement.dihedral_deg * DEG_TO_RAD;
    let panel = v_tail::PanelModel::new(tail, geometry);
    let axis_z = project
        .components
        .fuselage
        .as_ref()
        .and_then(|f| f.height_at(ac.tail_x_m))
        .map_or(0.0, |h| h.axis_z_m);
    let rudder_limit_deg = surface.ruddervator.map_or(0.0, |r| r.rudder_limit_deg);
    let elevator_full_effective_deg = ac.elevator_full_effective_deg * dihedral_rad.cos();
    let chord_ratio = surface.mean_chord_ratio(&|y| geometry.chord_at(y).0);
    let sweep = sweep::SweepModel::of_surface(tail, geometry);
    // K of the swept panels: both slopes of the ratio change
    let sweep_ratio = sweep.as_ref().map_or(1.0, |s| {
        s.slope_ratio(Symmetry::Antisymmetric) / s.slope_ratio(Symmetry::Symmetric)
    });
    Some(VTailSetup {
        data: v_tail::VTail {
            dihedral_rad,
            panel_lift_slope_per_rad: ac.aero.tail_lift_slope_per_rad / dihedral_rad.cos().powi(2),
            antisymmetric_lift_ratio: panel.antisymmetric_lift_ratio() * sweep_ratio,
            root_height_m: tail.placement.root_leading_edge_z_m - axis_z,
            rudder_full_effective_deg: cs23_controls::flap_effectiveness(chord_ratio)
                * rudder_limit_deg,
            combined: v_tail::combined_inputs(surface, chord_ratio, elevator_full_effective_deg),
        },
        panel,
        sweep,
        surface,
        half_span_m: geometry.half_span_m,
    })
}

/// Coefficient A / (q S/2) of the opposite panel load [-].
fn panel_coefficient(ac: &Aircraft, value: &v_tail::PanelValue) -> f64 {
    value.antisymmetric_air_n
        / (0.5 * ac.tail_area_m2 * cs23::dynamic_pressure_pa(ac.rho0, value.speed_kmh))
}

/// The tail-deck case of a panel value: the deck shows one panel and its
/// load counts both halves, hence twice the net load normal to the panel.
fn v_tail_deck_case(ac: &Aircraft, title: &str, value: &v_tail::PanelValue) -> ResolvedTailCase {
    ResolvedTailCase {
        title: title.into(),
        mass_case: value.mass,
        speed_kmh: value.speed_kmh,
        tail_load_n: round_decimals(2.0 * value.net_n(), TAIL_LOAD_DECIMALS),
        air_load_n: 2.0 * value.symmetric_air_n,
        elevator_effective_deg: round_decimals(value.elevator_effective_deg, ELEVATOR_DECIMALS),
        panel: (value.side_force_n != 0.0).then(|| super::loads::ResolvedPanelLoad {
            antisymmetric_coefficient: panel_coefficient(ac, value),
            rudder_effective_deg: round_decimals(value.rudder_effective_deg, ELEVATOR_DECIMALS),
        }),
        new_block: false,
        point_loads: Vec::new(),
    }
}

/// Report row of a panel case; the force is the net load normal to the
/// shown panel.
fn v_tail_report(
    ac: &Aircraft,
    v: &VTailSetup,
    title: &str,
    paragraph: &str,
    value: &v_tail::PanelValue,
) -> GeneratedCase {
    GeneratedCase {
        component: "V-Leitwerk".into(),
        title: title.into(),
        paragraph: paragraph.into(),
        mass_case: Some(ac.masses[value.mass].name.clone()),
        load_factor: Some(value.load_factor),
        speed_kmh: Some(value.speed_kmh),
        force_n: Some(round_decimals(value.net_n(), TAIL_LOAD_DECIMALS)),
        detail: format!(
            "Netto senkrecht zur Fläche (andere Fläche {:.0} N), SP {} ({:.3} m), L = {:.0} N, \
             Y = {:.0} N, Ruder wirksam {:.2} {:+.2} Grad, K = {:.3}",
            value.other_net_n(),
            ac.cgs[value.cg].label,
            ac.cgs[value.cg].at_mass(value.mass),
            value.vertical_force_n,
            value.side_force_n,
            value.elevator_effective_deg,
            value.rudder_effective_deg,
            v.data.antisymmetric_lift_ratio
        ),
    }
}

fn code_title(input: &RegulationLoadInput) -> String {
    let category = match input.category {
        AirplaneCategory::Normal => "Normal",
        AirplaneCategory::Utility => "Utility",
        AirplaneCategory::Acrobatic => "Acrobatic",
    };
    match input.code {
        AirworthinessCode::Cs23 => format!("CS-23 / 14 CFR 23, {category}"),
    }
}

fn generate_cs23(
    project: &Project,
    derived: &Derived,
    input: &RegulationLoadInput,
) -> Result<ResolvedLoads, Vec<InputError>> {
    let mut ac = aircraft(project, derived, input)?;
    let options = WingCaseOptions {
        flaps: input.wing.flap_distribution.is_some(),
        roll_va: input.wing.aileron_va_distribution.is_some(),
        roll_vd: input.wing.aileron_vd_distribution.is_some(),
        gusts: true,
    };
    // stage 1: the computed wing
    ac.aero = stage1_aero(project, derived, input, &ac, options)?;
    let wing_sweep = WingSweep::new(project, derived);
    if let Some(canard) = wing_sweep.as_ref().and_then(WingSweep::canard) {
        ac.canard_wash = canard.coefficients;
    }
    apply_sweep(project, input, &mut ac, wing_sweep.as_ref());
    // fins on the wing tips: lift slope of the arrangement instead of the
    // isolated fin (23.445(c)); the lattice has their effect on the wing
    let tip_model = super::tip_fins::TipFinModel::new(project, derived);
    if let Some(model) = &tip_model {
        ac.aero.fin_lift_slope_per_rad = model.side_force_slope_per_rad();
    }
    let overrides = apply_overrides(input, &mut ac)?;
    let installation = engine_installation(project, derived, input)?;
    if let (Some((engine, _)), Some(at)) = (&installation, wing_engine(project, derived, input)) {
        ac.engine_failure = Some(engine_failure(project, input, engine, &at));
    }
    // stage 2
    let v_tail = v_tail_setup(project, derived, &ac);
    let mut report = Vec::new();
    let mass_name = |m: usize| project.mass_cases[m].name.clone();
    let wing_cases = cs23::wing_cases(&ac, options);
    let mut wing = resolved_wing(&input.wing, &wing_cases);
    for (case, resolved) in wing_cases.iter().zip(&mut wing) {
        let mut balance = String::new();
        // the trim cases of an aft tail have the correction in the deck
        if !case.tail_correction {
            let (lift, cg) = ac.wing_case_balance(
                case.load_factor,
                case.mass,
                case.speed_kmh,
                case.configuration == WingConfiguration::Flaps,
                case.gust,
            );
            resolved.horizontal_lift_n = round_decimals(lift, TAIL_LOAD_DECIMALS);
            balance = format!(
                "; {} {lift:+.0} N, SP {}",
                ac.pitch_surface_role.short_label(),
                ac.cgs[cg].label
            );
        }
        report.push(GeneratedCase {
            component: ComponentKind::Wing.label().into(),
            title: case.title.clone(),
            paragraph: case.paragraph.into(),
            mass_case: Some(mass_name(case.mass)),
            load_factor: Some(resolved.load_factor),
            speed_kmh: Some(case.speed_kmh),
            force_n: None,
            detail: resolved.distributions.join(" + ") + &balance,
        });
    }
    // wing ground cases with the main gear on the wing (23.473-23.493)
    let n_landing = landing_load_factor(input)?;
    for (case, resolved, detail) in landing_wing_cases(project, derived, input, &ac, n_landing) {
        report.push(GeneratedCase {
            component: ComponentKind::Wing.label().into(),
            title: case.title.clone(),
            paragraph: case.paragraph.into(),
            mass_case: Some(mass_name(case.mass)),
            load_factor: Some(resolved.load_factor),
            speed_kmh: Some(resolved.speed_kmh),
            force_n: Some(round_decimals(case.vertical_n, FORCE_DECIMALS)),
            detail,
        });
        wing.push(resolved);
    }
    // engine on the wing (23.361, 23.363, 23.371)
    if let (Some((engine, _)), Some(at)) = (&installation, wing_engine(project, derived, input)) {
        // the mass case with the largest load carried through the wing
        // root: aircraft mass without the items on the wing
        let carried = |m: usize| {
            let items = super::masses::wing_items_per_side(project, derived, m);
            ac.masses[m].mass_kg - 2.0 * items.iter().map(|i| i.0).sum::<f64>()
        };
        let mass = (0..ac.masses.len())
            .max_by(|&a, &b| carried(a).total_cmp(&carried(b)).then(b.cmp(&a)))
            .unwrap_or(0);
        for (resolved, row) in engine::wing_cases(
            &ac,
            engine,
            &at,
            &derived.wing,
            &input.wing.base_distributions,
            mass,
        ) {
            wing.push(resolved);
            report.push(row);
        }
    }
    // horizontal tail: per condition the largest download and upload
    let title = |label: &str, v: &cs23::TailValue| {
        format!("{label} {} {}", ac.masses[v.mass].name, ac.cgs[v.cg].label)
    };
    let mut tail_values: Vec<(String, cs23::TailValue)> = Vec::new();
    let mut tail_cases = Vec::new();
    let mut panel_values: Vec<(String, &'static str, v_tail::PanelValue)> = Vec::new();
    for condition in cs23::tail_conditions(&ac) {
        if let Some(v) = &v_tail {
            // the panel load: largest down and up over mass cases and CGs
            let panels: Vec<(v_tail::PanelValue, &cs23::TailValue)> = condition
                .values
                .iter()
                .map(|value| (v.data.symmetric(&ac, value), value))
                .collect();
            let net = |p: &&(v_tail::PanelValue, &cs23::TailValue)| p.0.net_n();
            let order = |a: &&(v_tail::PanelValue, &cs23::TailValue),
                         b: &&(v_tail::PanelValue, &cs23::TailValue)| {
                net(a).total_cmp(&net(b))
            };
            let down = panels.iter().min_by(order).filter(|p| net(p) < 0.0);
            let up = panels.iter().max_by(order).filter(|p| net(p) > 0.0);
            for (panel, value) in down.into_iter().chain(up) {
                let case_title = title(&condition.label, value);
                tail_values.push((case_title.clone(), (*value).clone()));
                panel_values.push((case_title, condition.paragraph, panel.clone()));
            }
            continue;
        }
        for value in condition.extremes() {
            let case_title = title(&condition.label, value);
            let net = round_decimals(value.net_n, TAIL_LOAD_DECIMALS);
            let elevator = round_decimals(value.elevator_effective_deg, ELEVATOR_DECIMALS);
            report.push(GeneratedCase {
                component: ac.pitch_surface_role.label().into(),
                title: case_title.clone(),
                paragraph: condition.paragraph.into(),
                mass_case: Some(mass_name(value.mass)),
                load_factor: Some(value.load_factor),
                speed_kmh: Some(value.speed_kmh),
                force_n: Some(net),
                detail: format!(
                    "SP {} ({:.3} m), L_H = {:.0} N, tau*eta = {elevator:.2} Grad",
                    ac.cgs[value.cg].label,
                    ac.cgs[value.cg].at_mass(value.mass),
                    value.lift_n
                ),
            });
            tail_cases.push(ResolvedTailCase {
                title: case_title.clone(),
                mass_case: value.mass,
                speed_kmh: value.speed_kmh,
                tail_load_n: net,
                air_load_n: value.lift_n,
                elevator_effective_deg: elevator,
                panel: None,
                new_block: false,
                point_loads: Vec::new(),
            });
            tail_values.push((case_title, value.clone()));
        }
    }
    // V-tail: symmetric and lateral panel cases
    let symmetric_count = panel_values.len();
    if let Some(v) = &v_tail {
        for condition in v.data.lateral_conditions(&ac) {
            if let Some(value) = condition.critical() {
                let label = format!(
                    "{} {} {}",
                    condition.label, ac.masses[value.mass].name, ac.cgs[value.cg].label
                );
                panel_values.push((label, condition.paragraph, value.clone()));
            }
        }
        for (case_title, paragraph, value) in &panel_values {
            report.push(v_tail_report(&ac, v, case_title, paragraph, value));
            tail_cases.push(v_tail_deck_case(&ac, case_title, value));
        }
    }
    let panel_cases: Vec<(String, v_tail::PanelValue)> = panel_values
        .iter()
        .map(|(title, _, value)| (title.clone(), value.clone()))
        .collect();
    let lateral = &panel_values[symmetric_count..];
    // vertical tail: fin deck cases (with a fin structure) and the
    // fuselage loads
    let mut fins = cs23::fin_loads(&ac);
    let mut tip_cases = Vec::new();
    if let Some(model) = &tip_model {
        let mut conditions = fins.clone();
        tip_cases = tip_fin_cases(
            model,
            project,
            derived,
            input,
            &ac,
            &mut wing,
            (&mut conditions, &mut fins),
        );
        // the fuselage cases take the side force of both fins
        ac.yawing_loads = Some(conditions);
    }
    for case in &tip_cases {
        report.push(case.report.clone());
    }
    let fin_deck = project
        .components
        .vertical_tail
        .as_ref()
        .is_some_and(VerticalTail::has_deck);
    let mut fin_cases = Vec::new();
    for fin in &fins {
        if tip_model.is_some() {
            // the cases of one fin with the 1 g flight load come from
            // `tip_fin_cases`
            break;
        }
        if fin_deck {
            fin_cases.push(ResolvedFinCase {
                title: fin.title.clone(),
                paragraph: fin.paragraph.into(),
                mass_case: fin.mass,
                speed_kmh: fin.speed_kmh,
                side_force_n: round_decimals(fin.side_force_n, TAIL_LOAD_DECIMALS),
                rudder_effective_deg: round_decimals(fin.rudder_effective_deg, ELEVATOR_DECIMALS),
                point_loads: Vec::new(),
            });
        }
        report.push(GeneratedCase {
            component: "Seitenleitwerk".into(),
            title: fin.title.clone(),
            paragraph: fin.paragraph.into(),
            mass_case: Some(mass_name(fin.mass)),
            load_factor: Some(cs23::LEVEL_FLIGHT_LOAD_FACTOR),
            speed_kmh: Some(fin.speed_kmh),
            force_n: Some(round_decimals(fin.side_force_n, FORCE_DECIMALS)),
            detail: match (fin.mass_ratio, fin.alleviation) {
                (Some(mu), Some(k)) => format!(
                    "SP {}, mu_gt = {mu:.1}, K_gt = {k:.3}, a_vt = {:.3}/rad",
                    ac.cgs[fin.cg].label, ac.aero.fin_lift_slope_per_rad
                ),
                _ if fin.paragraph == engine::FAILURE_PARAGRAPH => format!(
                    "größte Last der Gierbewegung, tau*delta = {:.2} Grad, a_vt = {:.3}/rad",
                    fin.rudder_effective_deg, ac.aero.fin_lift_slope_per_rad
                ),
                _ if fin.rudder_effective_deg != 0.0 => format!(
                    "Seitenruder voll, tau*delta = {:.2} Grad, a_vt = {:.3}/rad",
                    fin.rudder_effective_deg, ac.aero.fin_lift_slope_per_rad
                ),
                _ => format!(
                    "Schiebewinkel {} Grad, a_vt = {:.3}/rad",
                    cs23::FIN_SIDESLIP_DEG,
                    ac.aero.fin_lift_slope_per_rad
                ),
            },
        });
    }
    if fin_deck {
        fin_cases.extend(tip_cases.iter().map(|c| c.fin.clone()));
    }
    // sweep in the spanwise lift distributions
    if let Some(sweep) = &wing_sweep {
        sweep.apply(&mut wing);
    }
    sweep::apply_tail(project, derived, &mut tail_cases);
    sweep::apply_fin(project, derived, &mut fin_cases);
    // control surfaces (cases per surface with hinges)
    let control_surfaces = super::control::generate_cases(
        project,
        &super::control::CaseContext {
            ac: &ac,
            tail_values: &tail_values,
            v_tail: v_tail.as_ref().map(|v| (&v.data, panel_cases.as_slice())),
            fins: &fins,
            wing: &derived.wing,
            propeller: propeller(project, input)?,
            wing_cases: &wing_cases,
            roll_signs: [
                roll_sign(project, &input.wing.aileron_va_distribution),
                roll_sign(project, &input.wing.aileron_vd_distribution),
            ],
        },
    );
    // the transfer sets of the combined surface cases into the parent decks
    for transfer in super::control::parent_transfers(project, derived, &control_surfaces) {
        let geometry = match transfer.parent {
            ParentComponent::Wing => Some(&derived.wing),
            ParentComponent::HorizontalTail => derived.horizontal_tail.as_ref(),
            ParentComponent::VerticalTail => derived.vertical_tail_surface.as_ref(),
        };
        let Some(geometry) = geometry else {
            continue;
        };
        let loads = deck_transfer_loads(&transfer, geometry);
        let target = match transfer.parent {
            ParentComponent::Wing => wing
                .iter_mut()
                .find(|c| c.title == transfer.parent_case)
                .map(|c| &mut c.point_loads),
            ParentComponent::HorizontalTail => tail_cases
                .iter_mut()
                .find(|c| c.title == transfer.parent_case)
                .map(|c| &mut c.point_loads),
            ParentComponent::VerticalTail => fin_cases
                .iter_mut()
                .find(|c| c.title == transfer.parent_case)
                .map(|c| &mut c.point_loads),
        };
        if let Some(target) = target {
            target.extend(loads);
        }
    }
    for set in &control_surfaces {
        let surface = &project
            .components
            .control_surface_lists()
            .into_iter()
            .find(|(p, _)| *p == set.parent)
            .map(|(_, list)| list)
            .unwrap_or_default()[set.index];
        for case in &set.cases {
            report.push(GeneratedCase {
                component: format!(
                    "{} {}",
                    set.kind.label(),
                    surface.label.as_deref().unwrap_or(&surface.name)
                ),
                title: case.title.clone(),
                paragraph: case.paragraph.clone(),
                mass_case: case.mass_case.clone(),
                // the V-n points are the aircraft cases; the surface cases
                // repeat them
                load_factor: None,
                speed_kmh: Some(case.speed_kmh).filter(|&v| v > 0.0),
                force_n: None,
                detail: format!(
                    "alpha = {:.2} Grad, delta = {:.2} Grad, c_n = {:.3}, n = {:.2}{}{}",
                    case.alpha_deg,
                    case.deflection_deg,
                    case.normal_force_coefficient,
                    case.load_factor,
                    if case.hinge_parallel_n > 0.0 {
                        format!(", K W = {:.0} N", case.hinge_parallel_n)
                    } else {
                        String::new()
                    },
                    case.slipstream.as_ref().map_or(String::new(), |s| format!(
                        ", Strahl P = {:.1} kW, T = {:.0} N, V_s/V = {:.3}, q_s/q = {:.3}, R = {:.3} m, Überdeckung {}",
                        s.power_kw,
                        s.thrust_n,
                        s.velocity_ratio,
                        s.dynamic_pressure_ratio,
                        s.radius_m,
                        s.overlap_m.map_or("keine".into(), |[a, b]| format!(
                            "y = {a:.3}..{b:.3} m"
                        ))
                    ))
                ),
            });
        }
    }
    // fuselage segments: ahead of the wing root engine/nose gear, behind
    // it the tail loads
    let masses = mass_points(project, derived, input, false)?;
    let ground_masses = mass_points(project, derived, input, true)?;
    let mut fuselage = Vec::new();
    let mut errors = Vec::new();
    if let Some(engine) = &input.engine {
        if !engine_on_wing(project) && !masses.iter().any(|(name, _)| *name == engine.mass) {
            errors.push(InputError::new(
                "load_cases.regulation.engine.mass",
                format!("unknown concentrated mass \"{}\"", engine.mass),
            ));
        }
    }
    let nose_gear = match &input.nose_gear {
        Some(gear) => {
            let wheel = point(
                derived,
                &gear.wheel,
                "load_cases.regulation.nose_gear.wheel",
            );
            let main = point(
                derived,
                &gear.main_gear,
                "load_cases.regulation.nose_gear.main_gear",
            );
            match (wheel, main) {
                (Ok((x, z)), Ok((main_x, _))) => {
                    let axis_z = project
                        .components
                        .fuselage
                        .as_ref()
                        .and_then(|f| f.height_at(x))
                        .map_or(0.0, |h| h.axis_z_m);
                    Some(cs23::NoseGear {
                        wheel_x_m: x,
                        ground_below_axis_m: axis_z - z,
                        main_gear_x_m: main_x,
                    })
                }
                (a, b) => {
                    errors.extend(a.err());
                    errors.extend(b.err());
                    None
                }
            }
        }
        None => None,
    };
    if !errors.is_empty() {
        return Err(errors);
    }
    // the fuselage torsion lever of the fin cases from the fin deck's own
    // centre of pressure (unless overridden)
    let fin_heights = if fin_deck
        && tip_model.is_none()
        && input.vertical_tail_center_of_pressure_height_m.is_none()
    {
        fin_deck_center_heights(project, derived, &ac, &fin_cases)?
    } else {
        None
    };
    // spanwise centres of the opposite panel loads of the V-tail
    let lateral_centers: Vec<f64> = v_tail.as_ref().map_or(Vec::new(), |v| {
        lateral
            .iter()
            .map(|(_, _, value)| v.opposite_center_m(&ac, value))
            .collect()
    });
    let wing_root_x = project.components.wing.placement.root_leading_edge_x_m;
    let segments = project
        .components
        .fuselage
        .as_ref()
        .map_or(&[][..], |f| f.segments.as_slice());
    // routing: each load to the cantilever whose free side (clamp frame
    // to free end and beyond) contains its point of action
    let installed = installation
        .as_ref()
        .filter(|_| !engine_on_wing(project))
        .and_then(|(engine, name)| {
            let (_, cs23::PointMass { mass_kg, x_m }) =
                masses.iter().find(|(n, _)| n == name).cloned()?;
            Some(cs23::InstalledEngine {
                engine: engine.clone(),
                x_m,
                inside_mass_kg: mass_kg,
                axis_z_m: project
                    .components
                    .fuselage
                    .as_ref()
                    .and_then(|f| f.height_at(x_m))
                    .map_or(0.0, |h| h.axis_z_m),
            })
        });
    // fins on the wing tips load the fuselage through the wing at the spar
    // frames, not the rear cantilever
    let fins_on_wing = project
        .components
        .vertical_tail
        .as_ref()
        .is_some_and(|f| f.wing_tips().is_some());
    let beyond_free_end = |segment: &FuselageSegment, x: f64| {
        if segment.is_forward(wing_root_x) {
            x <= segment.sections.first().map_or(0.0, |s| s.x_m)
        } else {
            x >= segment.sections.last().map_or(0.0, |s| s.x_m)
        }
    };
    let content_of = |segment: &FuselageSegment| -> cs23::CantileverContent {
        let forward = segment.is_forward(wing_root_x);
        let clamp = segment.clamp_x_m(forward);
        let free_side = |x: f64| if forward { x <= clamp } else { x >= clamp };
        cs23::CantileverContent {
            horizontal_surface: free_side(ac.tail_x_m),
            fin: !fins_on_wing && ac.fin.is_some_and(|f| free_side(f.center_of_pressure_x_m)),
            landing_inertia: !forward,
            engine: installed
                .clone()
                .filter(|e| free_side(e.x_m))
                .map(|e| cs23::InstalledEngine {
                    inside_mass_kg: if beyond_free_end(segment, e.x_m) {
                        0.0
                    } else {
                        e.inside_mass_kg
                    },
                    ..e
                }),
            nose_gear: nose_gear.filter(|g| free_side(g.wheel_x_m)),
        }
    };
    // the regulation cases of a cantilever: forward (free end first) or
    // rear (free end last); a mass at the free-end section (e.g. on the
    // firewall) is introduced by that frame: it counts on the free side
    let cantilever_loads = |segment: &FuselageSegment| {
        let masses_beyond = |masses: &[(String, cs23::PointMass)]| -> Vec<cs23::PointMass> {
            masses
                .iter()
                .filter(|(_, p)| beyond_free_end(segment, p.x_m))
                .map(|(_, p)| *p)
                .collect()
        };
        let content = content_of(segment);
        let horizontal_surface = content.horizontal_surface;
        let free_masses = masses_beyond(&masses);
        let mut loads = cs23::cantilever_fuselage_loads(
            &ac,
            content,
            &tail_values,
            &free_masses,
            &masses_beyond(&ground_masses),
            fin_heights.as_deref(),
            n_landing,
        );
        if let Some(v) = v_tail.as_ref().filter(|_| horizontal_surface) {
            loads.extend(v.data.fuselage_loads(
                &ac,
                lateral,
                &lateral_centers,
                v.panel.symmetric_center_m(),
                &free_masses,
            ));
        }
        loads
    };
    let cuts_of = |segment: &FuselageSegment| -> Vec<f64> {
        segment.sections.iter().map(|s| s.x_m).collect()
    };
    for (index, segment) in segments.iter().enumerate() {
        let (Some(first), Some(last)) = (segment.sections.first(), segment.sections.last()) else {
            continue;
        };
        if segment
            .derived
            .as_ref()
            .is_some_and(|d| d.end == CantileverEnd::CarryThrough)
        {
            let (main_x, rear_x) = (first.x_m, last.x_m);
            let bay_torque_fractions = super::carry_through::bay_torque_fractions(project, derived);
            // the spar frame whose fittings react the side load
            let side_load_main = project
                .components
                .wing
                .carry_through
                .as_ref()
                .map_or(DEFAULT_SIDE_LOAD_FRAME, CarryThrough::side_load_frame)
                == SparFrame::Main;
            for source in segments.iter().filter(|s| {
                s.derived
                    .as_ref()
                    .is_some_and(|d| d.end != CantileverEnd::CarryThrough)
            }) {
                if source.sections.is_empty() {
                    continue;
                }
                let forward = source.is_forward(wing_root_x);
                let mut cuts = cuts_of(source);
                cuts.extend(cuts_of(segment));
                cuts.sort_by(f64::total_cmp);
                cuts.dedup_by(|b, a| (*b - *a).abs() < CUT_MERGE_M);
                // support: the spar frame on the loaded side; clamp: the
                // other one
                let (support_x, clamp_x) = if forward {
                    (main_x, rear_x)
                } else {
                    (rear_x, main_x)
                };
                for load in cantilever_loads(source) {
                    let loading = load.mass_case.map_or(
                        fuselage_mass::Loading::Largest,
                        fuselage_mass::Loading::Case,
                    );
                    let lumps = fuselage_mass::line_mass(project, derived, loading, load.ground)
                        .map(|mass| mass.lumps(&cuts, forward))
                        .unwrap_or_default();
                    let lumped_kg: f64 = lumps.iter().map(|l| l.mass_kg).sum();
                    let mut point_loads = fuselage_point_loads(
                        &lumps,
                        load.inertia_load_factor,
                        &cuts,
                        forward,
                        clamp_x,
                    );
                    for p in &mut point_loads {
                        p.torsion_moment_n_m = 0.0;
                    }
                    point_loads.retain(|p| p.vertical_force_n != 0.0);
                    // the yawing moment of an engine is reacted like the
                    // side force below: by the x couple of the support frame
                    if let Some(m) = load.engine_moments {
                        let vertical_only = cs23::EngineMoments {
                            yawing_n_m: 0.0,
                            ..m
                        };
                        point_loads.extend(engine_couple(&vertical_only, forward, clamp_x));
                    }
                    let vertical = round_decimals(load.vertical_force_n, FORCE_DECIMALS);
                    let x_v = round_decimals(load.vertical_force_x_m, LENGTH_DECIMALS);
                    // the spar frame reaction from the moments about the
                    // clamp frame: the cut moment vanishes there
                    let moment: f64 = vertical * (x_v - clamp_x)
                        + point_loads
                            .iter()
                            .map(|p| p.vertical_force_n * (p.x_m - clamp_x))
                            .sum::<f64>();
                    let reaction =
                        round_decimals(-moment / (support_x - clamp_x), POINT_FORCE_DECIMALS);
                    point_loads.push(FuselageDeckPointLoad {
                        x_m: support_x,
                        vertical_force_n: reaction + 0.0,
                        horizontal_force_n: 0.0,
                        torsion_moment_n_m: 0.0,
                        clamp_x_m: clamp_x,
                        source: format!(
                            "RUPL: reaction of the {} spar frame x = {support_x} m (moments about \
                             the {} spar frame x = {clamp_x} m)",
                            if forward { "main" } else { "rear" },
                            if forward { "rear" } else { "main" }
                        ),
                    });
                    // lateral force: reacted at the support frame when its
                    // fittings take y, else through the bay to the y
                    // fittings of the other frame (input `side_load_frame`,
                    // default the main spar), its moment about z reacted
                    // by the x couple of the support frame; torsion:
                    // reacted at the frames (z couples)
                    let horizontal = if forward == side_load_main {
                        0.0
                    } else {
                        round_decimals(load.horizontal_force_n, FORCE_DECIMALS)
                    };
                    let x_h = (horizontal != 0.0).then_some(support_x);
                    // torsion: the share of the torque arriving at the
                    // support frame that passes the bay to the other frame
                    // (input, docs/PROJECT.md "Torque between the spar
                    // frames"); the rest goes into the wing at the support
                    let bay_torque_fraction = bay_torque_fractions[if forward { 0 } else { 1 }];
                    let torsion = round_decimals(
                        bay_torque_fraction * load.torsion_moment_n_m,
                        MOMENT_DECIMALS,
                    ) + 0.0;
                    // the source side as a tag, the title cut to the RULA
                    // title field
                    let tag = if forward { " [v]" } else { " [h]" };
                    let room = crate::section::fuselage::RULA_TITLE_COLS.len() - tag.len();
                    let mut head = load.title.clone();
                    while head.len() > room {
                        head.pop();
                    }
                    let title = format!("{head}{tag}");
                    report.push(GeneratedCase {
                        component: format!(
                            "{} {}",
                            ComponentKind::FuselageSegment.label(),
                            segment.name
                        ),
                        title: title.clone(),
                        paragraph: load.paragraph.into(),
                        mass_case: None,
                        load_factor: None,
                        speed_kmh: None,
                        force_n: Some(vertical),
                        detail: format!(
                            "F_V bei x = {x_v:.3} m, Spantreaktion {reaction:.0} N bei x = \
                             {support_x:.3} m, F_H = {horizontal:.0} N, M_D = {torsion:.0} N m \
                             (Anteil {bay_torque_fraction} des Torsionsmoments {:.0} N m durch das \
                             Feld zwischen den Holmspanten); Rumpfmassen {lumped_kg:.1} kg mit n = \
                             {:.2}",
                            load.torsion_moment_n_m, load.inertia_load_factor
                        ),
                    });
                    fuselage.push(ResolvedFuselageCase {
                        segment: index,
                        title,
                        vertical_force_n: vertical,
                        horizontal_force_n: horizontal,
                        torsion_moment_n_m: torsion,
                        vertical_force_x_m: x_v,
                        horizontal_force_x_m: x_h,
                        point_loads,
                    });
                }
            }
            continue;
        }
        let forward = segment.is_forward(wing_root_x);
        let loads = cantilever_loads(segment);
        let cuts = cuts_of(segment);
        let clamp_x = segment.clamp_x_m(forward);
        for load in loads {
            let loading = load.mass_case.map_or(
                fuselage_mass::Loading::Largest,
                fuselage_mass::Loading::Case,
            );
            let lumps = fuselage_mass::line_mass(project, derived, loading, load.ground)
                .map(|mass| mass.lumps(&cuts, forward))
                .unwrap_or_default();
            let lumped_kg: f64 = lumps.iter().map(|l| l.mass_kg).sum();
            let mut point_loads =
                fuselage_point_loads(&lumps, load.inertia_load_factor, &cuts, forward, clamp_x);
            if let Some(m) = load.engine_moments {
                point_loads.extend(engine_couple(&m, forward, clamp_x));
            }
            // a surface or ground load point inside the segment (a canard or
            // the nose wheel on the forward cantilever without a
            // firewall): its part is a RUPL point load, which
            // loads only the cuts between it and the clamp; the RULA
            // resultant keeps the masses beyond the free end
            let mut load = load;
            let inside = |x: f64| {
                cuts.iter().any(|&c| {
                    if forward {
                        c < x - CUT_MERGE_M
                    } else {
                        c > x + CUT_MERGE_M
                    }
                })
            };
            if let Some(part) = load.surface_point.filter(|p| inside(p.x_m)) {
                let rest = load.vertical_force_n - part.vertical_force_n;
                let rest_moment = load.vertical_force_n * load.vertical_force_x_m
                    - part.vertical_force_n * part.x_m;
                load.vertical_force_x_m = if rest.abs() > ROUNDING_NOISE {
                    rest_moment / rest
                } else if forward {
                    first.x_m
                } else {
                    last.x_m
                };
                load.vertical_force_n = rest;
                if part.horizontal_force_n != 0.0 {
                    load.horizontal_force_n -= part.horizontal_force_n;
                    load.horizontal_force_x_m = None;
                }
                load.torsion_moment_n_m -= part.torsion_moment_n_m;
                point_loads.push(FuselageDeckPointLoad {
                    x_m: round_decimals(part.x_m, LENGTH_DECIMALS),
                    vertical_force_n: round_decimals(part.vertical_force_n, POINT_FORCE_DECIMALS)
                        + 0.0,
                    horizontal_force_n: round_decimals(
                        part.horizontal_force_n,
                        POINT_FORCE_DECIMALS,
                    ) + 0.0,
                    torsion_moment_n_m: round_decimals(
                        part.torsion_moment_n_m,
                        POINT_MOMENT_DECIMALS,
                    ) + 0.0,
                    clamp_x_m: clamp_x,
                    source: format!(
                        "RUPL: load at its point x = {:.3} m inside the segment (acts on \
                         the cuts between it and the clamp)",
                        part.x_m
                    ),
                });
            }
            let vertical = round_decimals(load.vertical_force_n, FORCE_DECIMALS);
            let horizontal = round_decimals(load.horizontal_force_n, FORCE_DECIMALS);
            let torsion = round_decimals(load.torsion_moment_n_m, MOMENT_DECIMALS);
            let x_v = round_decimals(load.vertical_force_x_m, LENGTH_DECIMALS);
            let x_h = load
                .horizontal_force_x_m
                .map(|x| round_decimals(x, LENGTH_DECIMALS));
            report.push(GeneratedCase {
                component: format!(
                    "{} {}",
                    ComponentKind::FuselageSegment.label(),
                    segment.name
                ),
                title: load.title.clone(),
                paragraph: load.paragraph.into(),
                mass_case: None,
                load_factor: None,
                speed_kmh: None,
                force_n: Some(vertical),
                detail: format!(
                    "F_V bei x = {x_v:.3} m, F_H = {horizontal:.0} N{}, M_D = {torsion:.0} N m{}",
                    x_h.map(|x| format!(" bei x = {x:.3} m"))
                        .unwrap_or_default(),
                    if point_loads.is_empty() {
                        String::new()
                    } else {
                        format!(
                            "; Rumpfmassen im Segment {lumped_kg:.1} kg mit n = {:.2} als {} RUPL-Lasten",
                            load.inertia_load_factor,
                            point_loads.len()
                        )
                    }
                ),
            });
            fuselage.push(ResolvedFuselageCase {
                segment: index,
                title: load.title,
                vertical_force_n: vertical,
                horizontal_force_n: horizontal,
                torsion_moment_n_m: torsion,
                vertical_force_x_m: x_v,
                horizontal_force_x_m: x_h,
                point_loads,
            });
        }
    }
    let gust_factors = (0..ac.masses.len())
        .map(|m| {
            let (mu, k) = ac.gust_factor_in(m, &ac.gust_air(ac.vc_kmh));
            (ac.masses[m].name.clone(), mu, k)
        })
        .collect();
    let vb_kmh = project.speeds_kmh.get(speed_names::VB).copied();
    let envelopes = (0..ac.masses.len())
        .map(|m| envelope::VnEnvelope::new(&ac, m, vb_kmh))
        .collect();
    Ok(ResolvedLoads {
        wing,
        horizontal_tail: tail_cases,
        vertical_tail: fin_cases,
        fuselage,
        control_surfaces,
        report: Some(RegulationReport {
            code: code_title(input),
            aero: ac.aero,
            gust_factors,
            cases: report,
            overrides,
            envelopes,
            v_tail: v_tail.map(|v| v.data),
        }),
    })
}

/// A case of one wing-tip fin for its deck and the report.
struct TipFinCase {
    fin: ResolvedFinCase,
    report: GeneratedCase,
}

/// Fins on the wing tips (docs/PROJECT.md "Fins on the wing tips").
///
/// * 23.445(a): every wing case, the symmetric ones included, gets the fin
///   loads of its flight state and the changed lift distribution.
/// * 23.445(d): every yawing condition of 23.441 and 23.443 acts together
///   with the 1 g wing load, with the loads it induces on the wing. The side
///   with the larger moment at the wing tip becomes a wing case.
/// * The fin deck gets both directions ("+" inboard, "-" outboard) of the
///   yawing conditions and the largest inboard and outboard load of the wing
///   cases.
///
/// `conditions` (the yawing conditions as of a fuselage fin) get the side
/// force of both fins for the fuselage cases; `fins` becomes the list of the
/// directions and fins for the rudder cases.
fn tip_fin_cases(
    model: &super::tip_fins::TipFinModel,
    project: &Project,
    derived: &Derived,
    input: &RegulationLoadInput,
    ac: &Aircraft,
    wing: &mut Vec<ResolvedWingCase>,
    (conditions, fins): (&mut [cs23::FinLoad], &mut Vec<cs23::FinLoad>),
) -> Vec<TipFinCase> {
    use super::tip_fins::{FlightState, LateralInput, TipFinLoads};
    let state = |m: usize, n: f64, speed_kmh: f64, lift_fraction: Option<f64>, horizontal: f64| {
        let mass_kg = ac.masses[m].mass_kg;
        FlightState {
            q_pa: cs23::dynamic_pressure_pa(ac.rho0, speed_kmh),
            half_lift_n: 0.5 * (lift_fraction.unwrap_or(n) * mass_kg * G0 - horizontal),
            horizontal_lift_n: horizontal,
            load_factor: n,
            mass_kg,
            fin_mass: super::masses::tip_fin_mass_point(project, derived, m),
        }
    };
    let report = |title: &str, paragraph: &str, m: usize, n: f64, v: f64, loads: &TipFinLoads| {
        GeneratedCase {
            component: ComponentKind::VerticalTail.label().into(),
            title: title.into(),
            paragraph: paragraph.into(),
            mass_case: Some(ac.masses[m].name.clone()),
            load_factor: Some(n),
            speed_kmh: Some(v),
            force_n: Some(round_decimals(loads.fin_n, FORCE_DECIMALS)),
            detail: format!(
                "rechte Flosse, + nach innen; Angriffshöhe {:.3} m; Seitenkraft beider Flossen {:.0} N",
                loads.center_height_m, loads.side_force_n
            ),
        }
    };
    let resolved =
        |title: &str, paragraph: &str, m: usize, v: f64, loads: &TipFinLoads, rudder: f64| {
            ResolvedFinCase {
                title: title.into(),
                paragraph: paragraph.into(),
                mass_case: m,
                speed_kmh: v,
                side_force_n: round_decimals(loads.fin_n, TAIL_LOAD_DECIMALS),
                rudder_effective_deg: round_decimals(rudder, ELEVATOR_DECIMALS),
                point_loads: loads.fin.clone(),
            }
        };
    // 23.445(a): the wing cases
    let mut extremes: [Option<(usize, TipFinLoads)>; 2] = [None, None];
    for (k, case) in wing.iter_mut().enumerate() {
        let s = state(
            case.mass_case,
            case.load_factor,
            case.speed_kmh,
            case.landing_lift_fraction,
            case.horizontal_lift_n,
        );
        let loads = model.loads(&s, &case.distributions, None);
        case.point_loads.extend(loads.wing.iter().cloned());
        for (slot, sign) in extremes.iter_mut().zip([1.0, -1.0]) {
            if slot
                .as_ref()
                .is_none_or(|(_, kept)| sign * loads.fin_n > sign * kept.fin_n)
            {
                *slot = Some((k, loads.clone()));
            }
        }
    }
    let mut out = Vec::new();
    for (k, loads) in extremes.into_iter().flatten() {
        let case = &wing[k];
        let title = format!("FL {}", case.title);
        if out.iter().any(|c: &TipFinCase| c.fin.title == title) {
            continue;
        }
        let m = case.mass_case;
        out.push(TipFinCase {
            fin: resolved(&title, "23.445(a)", m, case.speed_kmh, &loads, 0.0),
            report: report(
                &title,
                "23.445(a)",
                m,
                case.load_factor,
                case.speed_kmh,
                &loads,
            ),
        });
    }
    // 23.441, 23.443 with the 1 g wing load (23.445(d))
    let outward_only = project
        .components
        .wing_tip_fins()
        .is_some_and(|(_, tips)| tips.rudder_motion == TipRudderMotion::OutwardOnly);
    let full = ac
        .fin
        .and_then(|f| f.rudder_full_effective_deg)
        .unwrap_or(0.0)
        * DEG_TO_RAD;
    let overswing = cs23::FIN_OVERSWING_FACTOR * cs23::FIN_SIDESLIP_DEG * DEG_TO_RAD;
    let side_area_slope = ac.fin.map_or(0.0, |f| f.area_m2) * ac.aero.fin_lift_slope_per_rad;
    fins.clear();
    for condition in conditions {
        let fin = condition.clone();
        condition.side_force_n = 0.0;
        let q = cs23::dynamic_pressure_pa(ac.rho0, fin.speed_kmh);
        let (name, inputs): (String, Vec<(LateralInput, &str)>) = match fin.paragraph {
            "23.441(a)(1)" => (
                "441 Ruder voll VA".into(),
                vec![(
                    LateralInput {
                        sideslip_rad: 0.0,
                        rudder_rad: full,
                        other_rudder: if outward_only { 0.0 } else { 1.0 },
                    },
                    "",
                )],
            ),
            "23.441(a)(2)" => {
                let deflected = LateralInput {
                    sideslip_rad: -overswing,
                    rudder_rad: full,
                    other_rudder: if outward_only { 0.0 } else { 1.0 },
                };
                // outward only: the opposite fin takes the overswing
                // sideslip inboard with its rudder neutral
                let opposite = LateralInput {
                    sideslip_rad: overswing,
                    ..Default::default()
                };
                let mut list = vec![(deflected, "")];
                if outward_only {
                    list.push((opposite, " Gegenfl."));
                }
                ("441 Rud+Sch VA".into(), list)
            }
            engine::FAILURE_PARAGRAPH => {
                // the effective sideslip of the peak beside the rudder
                let rudder_rad = fin.rudder_effective_deg * DEG_TO_RAD;
                let share = ac.engine_failure.as_ref().map_or(1.0, |f| f.rudder_share);
                (
                    "367 Trw.-Ausfall".into(),
                    vec![(
                        LateralInput {
                            sideslip_rad: fin.side_force_n / (q * side_area_slope)
                                - share * rudder_rad,
                            rudder_rad,
                            other_rudder: if outward_only { 0.0 } else { 1.0 },
                        },
                        "",
                    )],
                )
            }
            "23.441(a)(3)" => (
                format!("441 Schieben {:.0} VA", cs23::FIN_SIDESLIP_DEG),
                vec![(
                    LateralInput {
                        sideslip_rad: cs23::FIN_SIDESLIP_DEG * DEG_TO_RAD,
                        ..Default::default()
                    },
                    "",
                )],
            ),
            _ => (
                format!("443 Boe VC {:.1} m/s", cs23::GUST_VC_M_PER_S),
                vec![(
                    LateralInput {
                        sideslip_rad: fin.side_force_n / (q * side_area_slope),
                        ..Default::default()
                    },
                    "",
                )],
            ),
        };
        let m = fin.mass;
        let n = cs23::LEVEL_FLIGHT_LOAD_FACTOR;
        let (horizontal, _) = ac.wing_case_balance(n, m, fin.speed_kmh, false, false);
        let horizontal = round_decimals(horizontal, TAIL_LOAD_DECIMALS);
        let s = state(m, n, fin.speed_kmh, None, horizontal);
        // candidates of the condition for the wing deck
        let mut governing: Option<(f64, TipFinLoads)> = None;
        for (lateral, suffix) in inputs {
            for (sign, mark) in [(1.0, "+"), (-1.0, "-")] {
                // a rudder that moves outboard only has one direction
                if sign < 0.0 && outward_only && (lateral.rudder_rad != 0.0 || !suffix.is_empty()) {
                    continue;
                }
                let lateral = LateralInput {
                    sideslip_rad: sign * lateral.sideslip_rad,
                    rudder_rad: sign * lateral.rudder_rad,
                    ..lateral
                };
                let loads = model.loads(
                    &s,
                    &retracted_distributions(&input.wing, fin.speed_kmh),
                    Some(&lateral),
                );
                let title = format!("{name}{suffix} {mark}");
                let rudder = lateral.rudder_rad / DEG_TO_RAD;
                fins.push(cs23::FinLoad {
                    title: title.clone(),
                    side_force_n: loads.side_force_n,
                    rudder_effective_deg: rudder,
                    ..fin.clone()
                });
                if loads.side_force_n.abs() > condition.side_force_n.abs() {
                    condition.side_force_n = loads.side_force_n;
                }
                let tip_moment = loads.wing[0].bending_moment_n_m;
                if governing
                    .as_ref()
                    .is_none_or(|(kept, _)| tip_moment.abs() > kept.abs())
                {
                    governing = Some((tip_moment, loads.clone()));
                }
                let n = cs23::LEVEL_FLIGHT_LOAD_FACTOR;
                out.push(TipFinCase {
                    fin: resolved(&title, fin.paragraph, m, fin.speed_kmh, &loads, rudder),
                    report: report(&title, fin.paragraph, m, n, fin.speed_kmh, &loads),
                });
            }
        }
        if let Some((_, loads)) = governing {
            wing.push(ResolvedWingCase {
                title: format!("{} {name}", ac.masses[m].name),
                mass_case: m,
                load_factor: cs23::LEVEL_FLIGHT_LOAD_FACTOR,
                speed_kmh: fin.speed_kmh,
                distributions: retracted_distributions(&input.wing, fin.speed_kmh),
                tail_correction: false,
                point_loads: loads.wing,
                landing_lift_fraction: None,
                horizontal_lift_n: horizontal,
            });
        }
    }
    out
}
