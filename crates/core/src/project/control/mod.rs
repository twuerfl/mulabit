//! Control surfaces of a project (flap, aileron, elevator, rudder): the
//! CS-23 load cases per surface, the beam on its hinges or tracks (shear,
//! bending, torsion), the section analysis of the surface box (if it has a
//! `structure`), the control-system loads and the support and actuator
//! reactions fed back to the parent (docs/PROJECT.md, "Control surfaces").
//!
//! * `beam`: cut loads of a beam with known reactions, two hinges,
//! * `supports`: supports and the statically indeterminate reactions,
//! * `parent`: motion of the supports with the parent (stick model),
//! * `system`: these three for one surface.
//!
//! Positions are local to the parent (span station y, chord fraction of
//! the parent chord); global points come from [`ParentFrame`].

pub mod beam;
pub mod parent;
pub mod slipstream;
pub mod supports;
pub mod system;

use super::derive::{Derived, SurfaceGeometry};
use super::model::*;
use super::regulation::cs23::{self, Aircraft, FinLoad, TailValue};
use super::regulation::cs23_controls::{self as rules, ControlSystemRule, SurfaceKindCode};
use super::regulation::v_tail::{PanelValue, VTail};
use crate::consts::{CM_PER_M, DEG_TO_RAD, G0, PERCENT_PER_UNIT};
use crate::input::json::Step;
use crate::params::Params;
use crate::section::station_input::{SectionMode, StationInput};
use crate::section::tables::SectionTables;
use crate::section::SectionStation;
use beam::{Beam, Cut, Element, Side};
use schemars::JsonSchema;
use serde::Serialize;
use std::borrow::Cow;
use supports::Supports;
use system::{IndeterminateSupports, SurfaceSystem};

/// Largest strip width of the beam discretisation [m]. Chosen by the
/// port: 5 mm resolves chord tapers and point loads of real surfaces far
/// below the accuracy of the load assumptions (the midpoint rule is exact
/// for constant loads); smaller values only cost time.
pub const STRIP_WIDTH_M: f64 = 0.005;

/// Distance of a hinge from a surface end below which an info diagnostic
/// suggests an overhang [fraction of the surface span]. Chosen by the
/// port: a hinge within 5 % of the end gives practically the bending
/// moment of a beam supported at its ends; the optimum overhang for a
/// uniform load is 1/(2 + 2 sqrt 2) = 0.207 of the span
/// ([`OPTIMUM_OVERHANG_FRACTION`]).
pub const HINGE_NEAR_END_FRACTION: f64 = 0.05;

/// Overhang of a uniformly loaded beam on two supports with equal support
/// and span moments, a = L / (2 + 2 sqrt 2) [fraction of the span]:
/// geometric property quoted by the hinge diagnostic, not a tuning value.
pub const OPTIMUM_OVERHANG_FRACTION: f64 = 0.207_106_781_186_547_5;

/// Card line given to the section stations of a control surface [-]
/// (there is no STRT card; 0 marks a generated station).
const GENERATED_STATION_LINE: usize = 0;

/// The parent of a control surface, as a geometry frame.
#[derive(Clone, Copy, Debug)]
pub enum ParentFrame<'a> {
    /// Wing or horizontal tail.
    Lifting(&'a SurfaceGeometry),
    /// Vertical tail (span station = height above the root).
    Fin(&'a VerticalTail, &'a super::derive::VerticalTailGeometry),
}

impl ParentFrame<'_> {
    /// Local chord [m] at span station y.
    pub fn chord_at(&self, y: f64) -> f64 {
        match self {
            ParentFrame::Lifting(g) => g.chord_at(y).0,
            ParentFrame::Fin(f, _) => f.chord_at(y).0,
        }
    }

    /// Global point of span station y at a chord fraction (chord plane).
    pub fn global_point(&self, y: f64, chord_fraction: f64) -> [f64; 3] {
        match self {
            ParentFrame::Lifting(g) => g.global_point(y, chord_fraction, 0.0),
            ParentFrame::Fin(f, g) => g.global_point(f, y, chord_fraction),
        }
    }

    /// Direction of a positive load (right half, right fin), global.
    pub fn normal(&self) -> [f64; 3] {
        match self {
            ParentFrame::Lifting(g) => g.panel_normal(1.0),
            ParentFrame::Fin(_, g) => g.frame.normal(),
        }
    }

    /// Half span (fin: height) [m].
    pub fn span_m(&self) -> f64 {
        match self {
            ParentFrame::Lifting(g) => g.half_span_m,
            ParentFrame::Fin(f, _) => f.height_m,
        }
    }
}

/// Geometry frame of a parent component.
pub fn parent_frame<'a>(
    project: &'a Project,
    derived: &'a Derived,
    parent: ParentComponent,
) -> Option<ParentFrame<'a>> {
    match parent {
        ParentComponent::Wing => Some(ParentFrame::Lifting(&derived.wing)),
        ParentComponent::HorizontalTail => {
            derived.horizontal_tail.as_ref().map(ParentFrame::Lifting)
        }
        ParentComponent::VerticalTail => project
            .components
            .vertical_tail
            .as_ref()
            .zip(derived.vertical_tail.as_ref())
            .map(|(fin, geometry)| ParentFrame::Fin(fin, geometry)),
    }
}

/// Kind of a control surface from its parent and motion.
pub fn kind(parent: ParentComponent, surface: &ControlSurface) -> SurfaceKindCode {
    match (parent, surface.motion) {
        (ParentComponent::Wing, SurfaceMotion::Symmetric) => SurfaceKindCode::Flap,
        (ParentComponent::Wing, SurfaceMotion::Antisymmetric) => SurfaceKindCode::Aileron,
        (ParentComponent::HorizontalTail, _) if surface.ruddervator.is_some() => {
            SurfaceKindCode::Ruddervator
        }
        (ParentComponent::HorizontalTail, _) => SurfaceKindCode::Elevator,
        (ParentComponent::VerticalTail, _) => SurfaceKindCode::Rudder,
    }
}

/// Hinge line at station y as a fraction of the local parent chord.
pub fn hinge_line_fraction(surface: &ControlSurface, frame: &ParentFrame, y: f64) -> f64 {
    surface.hinge_fraction(y, frame.chord_at(y))
}

/// Leading edge of an extended Fowler flap as a fraction of the parent
/// chord: shroud trailing edge minus overlap of the split airfoil at the
/// middle of the flap span (docs/PROJECT.md "Split airfoils"). Only for a
/// wing flap with a split airfoil there; None otherwise.
pub fn fowler_leading_edge(
    project: &Project,
    parent: ParentComponent,
    surface: &ControlSurface,
) -> Option<f64> {
    if kind(parent, surface) != SurfaceKindCode::Flap {
        return None;
    }
    let y_m = 0.5 * (surface.y_start_m + surface.y_end_m);
    let stations = &project.components.wing.airfoil_stations;
    super::airfoils::split_flap_at(project, stations, y_m).map(|f| f.lip - f.overlap)
}

/// Chord fraction of the parent where the supports of a surface carry its
/// load in a case: the hinge line, for an extended Fowler flap (deflection
/// down) its leading edge in the extended position, where the carriages of
/// the tracks hold it; never ahead of the hinge line.
fn load_line_fraction(
    surface: &ControlSurface,
    frame: &ParentFrame,
    fowler: Option<f64>,
    deflection_deg: f64,
    y: f64,
) -> f64 {
    let hinge = hinge_line_fraction(surface, frame, y);
    match fowler {
        Some(extended) if deflection_deg > 0.0 => extended.max(hinge),
        _ => hinge,
    }
}

/// Actuator station: the entered one, else the inner support.
pub fn actuator_station(surface: &ControlSurface) -> Option<f64> {
    surface
        .actuator
        .and_then(|a| a.y_m)
        .or_else(|| Supports::of(surface).map(|s| s.stations()[0]))
}

/// Rear web (largest web chord fraction, upper or lower end, with its
/// offset) of a structure at span station `y_m` with the local chord [m];
/// None without webs.
pub fn rear_web_fraction(structure: &[Step], y_m: f64, chord_m: f64) -> Option<f64> {
    super::frames::webs_at(structure, y_m)
        .into_iter()
        .flat_map(|w| {
            [
                (w.upper_chord_pct, w.upper_offset_cm),
                (w.lower_chord_pct, w.lower_offset_cm),
            ]
        })
        .map(|(pct, offset_cm)| {
            pct / PERCENT_PER_UNIT
                + if chord_m > 0.0 {
                    offset_cm / CM_PER_M / chord_m
                } else {
                    0.0
                }
        })
        .reduce(f64::max)
}

/// The structure of a parent with its webs (empty for a fin without structure
/// model).
pub fn parent_structure(project: &Project, parent: ParentComponent) -> Cow<'_, [Step]> {
    super::airfoils::surface(project, parent.key())
        .map_or(Cow::Borrowed(&[]), super::box_layout::structure_with_spars)
}

// ---------------------------------------------------------------------------
// Load cases
// ---------------------------------------------------------------------------

/// A generated load case of a control surface (LIMIT).
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct SurfaceLoadCase {
    pub title: String,
    /// Paragraphs of the code.
    pub paragraph: String,
    /// Mass case name.
    pub mass_case: Option<String>,
    /// Equivalent air speed [km/h].
    pub speed_kmh: f64,
    /// Dynamic pressure of the surface air load [Pa].
    pub dynamic_pressure_pa: f64,
    /// Angle of attack at the surface [deg] (parent angle incl. gust).
    pub alpha_deg: f64,
    /// Surface deflection [deg] (trailing edge down / to the left side
    /// positive).
    pub deflection_deg: f64,
    /// Normal-force coefficient of the surface (surface chord).
    pub normal_force_coefficient: f64,
    /// Load factor normal to the surface acting on the surface masses [-]
    /// (inertia force -n m g; 0 for the rudder).
    pub load_factor: f64,
    /// Load parallel to the hinge line [N] (CS 23.393), else 0.
    pub hinge_parallel_n: f64,
    /// Propeller slipstream on the flap (CS 23.345(d)): the dynamic
    /// pressure inside the overlap is `dynamic_pressure_pa` times its
    /// ratio; absent: free stream on the whole surface.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub slipstream: Option<slipstream::SlipstreamRegion>,
    /// Title of the parent load case this case is combined with: its
    /// transfer set enters that case of the parent deck as PKTL point
    /// loads (docs/PROJECT.md "Feedback to the parent"); null: not
    /// combined (reactions reported only).
    pub parent_case: Option<String>,
}

/// The cases of one control surface.
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceLoadSet {
    pub parent: ParentComponent,
    /// Index in the parent's `control_surfaces`.
    pub index: usize,
    pub kind: SurfaceKindCode,
    pub cases: Vec<SurfaceLoadCase>,
}

/// Total mass of a surface including the balance [kg].
fn total_mass_kg(surface: &ControlSurface) -> f64 {
    surface.mass.map_or(0.0, |m| m.mass_kg) + surface.mass_balance.map_or(0.0, |b| b.mass_kg)
}

/// What the case generator needs beyond the aircraft numbers.
pub struct CaseContext<'a> {
    pub ac: &'a Aircraft,
    /// Horizontal-tail extremes of the generator (title, value).
    pub tail_values: &'a [(String, TailValue)],
    /// V-tail data and the panel cases of the tail deck (title, value);
    /// None: another tail.
    pub v_tail: Option<(&'a VTail, &'a [(String, PanelValue)])>,
    /// Fin loads of the generator (23.443 gust, 23.441 sideslip).
    pub fins: &'a [FinLoad],
    /// Wing geometry (position of the flaps relative to the slipstream).
    pub wing: &'a SurfaceGeometry,
    /// Propeller of the slipstream cases 23.345(d); None: no slipstream
    /// cases.
    pub propeller: Option<slipstream::Propeller>,
    /// The generated wing cases (parent cases of aileron and flap).
    pub wing_cases: &'a [cs23::WingCase],
    /// Sign of the right-wing aileron deflection of the rolling
    /// distributions at VA and VD (+1 trailing edge down); None: unknown,
    /// the rolling cases are not combined.
    pub roll_signs: [Option<f64>; 2],
}

/// Wing angle of attack of the lift n W at the dynamic pressure q [rad]
/// (computed wing lift slope).
fn wing_alpha_rad(ac: &Aircraft, mass: usize, load_factor: f64, q: f64) -> f64 {
    let slope = ac.aero.wing_lift_slope_per_rad;
    if q > 0.0 && slope > 0.0 {
        load_factor * ac.masses[mass].mass_kg * G0 / (q * ac.wing_area_m2 * slope)
    } else {
        0.0
    }
}

/// Generate the CS-23 cases of all control surfaces with hinges.
pub fn generate_cases(project: &Project, cx: &CaseContext) -> Vec<SurfaceLoadSet> {
    let mut sets = Vec::new();
    for (parent, surfaces) in project.components.control_surface_lists() {
        for (index, surface) in surfaces.iter().enumerate() {
            if Supports::of(surface).is_none() {
                continue;
            }
            let kind = kind(parent, surface);
            let ratio =
                surface.mean_chord_ratio(&|y| project.components.parent_chord_at(parent, y));
            let cases = surface_cases(surface, kind, ratio, cx);
            sets.push(SurfaceLoadSet {
                parent,
                index,
                kind,
                cases,
            });
        }
    }
    sets
}

fn surface_cases(
    surface: &ControlSurface,
    kind: SurfaceKindCode,
    ratio: f64,
    cx: &CaseContext,
) -> Vec<SurfaceLoadCase> {
    let ac = cx.ac;
    let q_of = |v: f64| cs23::dynamic_pressure_pa(ac.rho0, v);
    let limits = surface.deflection_limits_deg;
    let deflections: Vec<(f64, &str)> = limits
        .map(|l| {
            vec![
                (l.trailing_edge_down_deg, "ab"),
                (-l.trailing_edge_up_deg, "auf"),
            ]
        })
        .unwrap_or_default();
    let mut cases = Vec::new();
    #[allow(clippy::too_many_arguments)]
    let mut push = |title: String,
                    paragraph: &str,
                    mass: Option<usize>,
                    speed_kmh: f64,
                    q: f64,
                    alpha_rad: f64,
                    delta_deg: f64,
                    load_factor: f64| {
        cases.push(SurfaceLoadCase {
            title,
            paragraph: paragraph.into(),
            mass_case: mass.map(|m| ac.masses[m].name.clone()),
            speed_kmh,
            dynamic_pressure_pa: q,
            alpha_deg: alpha_rad / DEG_TO_RAD,
            deflection_deg: delta_deg,
            normal_force_coefficient: rules::flap_normal_force_coefficient(
                ratio,
                alpha_rad,
                delta_deg * DEG_TO_RAD,
            ),
            load_factor,
            hinge_parallel_n: 0.0,
            slipstream: None,
            parent_case: None,
        });
    };
    let mut slipstream_cases = Vec::new();
    match kind {
        SurfaceKindCode::Aileron => {
            let n_roll = cs23::ROLLING_LOAD_FACTOR_FRACTION * ac.n_positive;
            for (m, mass) in ac.masses.iter().enumerate() {
                let name = &mass.name;
                for (n, v, speed) in [
                    (ac.n_positive, mass.va_kmh, "VA"),
                    (ac.n_positive, ac.vd_kmh, "VD"),
                    (ac.n_negative, ac.vc_kmh, "VC"),
                ] {
                    let q = q_of(v);
                    push(
                        format!("{name} neutral {speed} n={n:+.1}"),
                        "23.455(a)(1), 23.333(d)",
                        Some(m),
                        v,
                        q,
                        wing_alpha_rad(ac, m, n, q),
                        0.0,
                        n,
                    );
                }
                for &(delta, dir) in &deflections {
                    let mut roll = vec![(mass.va_kmh, delta, "VA voll", "23.455(a)(2)(i), 23.349")];
                    if let Some(d) = rules::aileron_vc_deflection_deg(delta, mass.va_kmh, ac.vc_kmh)
                    {
                        roll.push((ac.vc_kmh, d, "VC", "23.455(a)(2)(ii), 23.349"));
                    }
                    roll.push((
                        ac.vd_kmh,
                        delta * rules::AILERON_VD_DEFLECTION_FRACTION,
                        "VD 1/3",
                        "23.455(a)(2)(iii), 23.349",
                    ));
                    for (v, d, label, paragraph) in roll {
                        let q = q_of(v);
                        push(
                            format!("{name} Rollen {label} {dir}"),
                            paragraph,
                            Some(m),
                            v,
                            q,
                            wing_alpha_rad(ac, m, n_roll, q),
                            d,
                            n_roll,
                        );
                    }
                }
            }
        }
        SurfaceKindCode::Flap => {
            if let (Some(fast), Some(l)) = (ac.aero.high_speed_flap, limits) {
                // turned up in fast flight, at the corners and gusts of the
                // envelope above the speed of the position
                let delta = -l.trailing_edge_up_deg;
                for (m, mass) in ac.masses.iter().enumerate() {
                    let gust = |u: f64, v: f64| ac.gust_increment(m, u, v);
                    let level = cs23::LEVEL_FLIGHT_LOAD_FACTOR;
                    let (vc, vd) = (ac.vc_kmh, ac.vd_kmh);
                    let dc = gust(cs23::GUST_VC_M_PER_S, vc);
                    let dd = gust(cs23::GUST_VD_M_PER_S, vd);
                    for (n, v, label, paragraph) in [
                        (ac.n_positive, vd, "VD", "23.333(d)"),
                        (ac.n_negative, vc, "VC", "23.333(d)"),
                        (level + dc, vc, "VC Boe +", "23.333(c)"),
                        (level - dc, vc, "VC Boe -", "23.333(c)"),
                        (level + dd, vd, "VD Boe +", "23.333(c)"),
                        (level - dd, vd, "VD Boe -", "23.333(c)"),
                    ] {
                        if v <= fast.above_speed_kmh {
                            continue;
                        }
                        let q = q_of(v);
                        push(
                            format!("{} Klappe hoch {label} n={n:+.1}", mass.name),
                            paragraph,
                            Some(m),
                            v,
                            q,
                            wing_alpha_rad(ac, m, n, q),
                            delta,
                            n,
                        );
                    }
                }
            }
            if let (Some(vf), Some(nf), Some(l)) = (ac.vf_kmh, ac.n_flaps, limits) {
                let delta = l.trailing_edge_down_deg;
                let q = q_of(vf);
                for (m, mass) in ac.masses.iter().enumerate() {
                    let name = &mass.name;
                    push(
                        format!("{name} Klappen VF n={nf:+.1}"),
                        "23.345(a)(1), 23.457(a)",
                        Some(m),
                        vf,
                        q,
                        wing_alpha_rad(ac, m, nf, q),
                        delta,
                        nf,
                    );
                    let dn = ac.flap_gust_increment(m, vf);
                    for sign in [1.0, -1.0] {
                        let n = cs23::LEVEL_FLIGHT_LOAD_FACTOR + sign * dn;
                        push(
                            format!(
                                "{name} Klappen VF Boe {}{:.1} m/s",
                                if sign > 0.0 { "+" } else { "-" },
                                cs23::GUST_VF_M_PER_S
                            ),
                            "23.345(a)(2), 23.457(a)",
                            Some(m),
                            vf,
                            q,
                            wing_alpha_rad(ac, m, n, q),
                            delta,
                            n,
                        );
                    }
                    // head-on gust: higher dynamic pressure at the angle of
                    // level flight at VF
                    let v_head = vf + rules::FLAP_HEAD_ON_GUST_M_PER_S * crate::consts::KMH_PER_MS;
                    push(
                        format!("{name} Klappen VF Gegenboe"),
                        "23.345(d)(1) ohne Schraubenstrahl, 23.457(a)",
                        Some(m),
                        v_head,
                        q_of(v_head),
                        wing_alpha_rad(ac, m, cs23::LEVEL_FLIGHT_LOAD_FACTOR, q),
                        delta,
                        cs23::LEVEL_FLIGHT_LOAD_FACTOR,
                    );
                    if let Some(propeller) = cx.propeller {
                        slipstream_cases.extend(flap_slipstream_cases(
                            surface,
                            cx,
                            &propeller,
                            m,
                            vf,
                            wing_alpha_rad(ac, m, cs23::LEVEL_FLIGHT_LOAD_FACTOR, q),
                            delta,
                        ));
                    }
                }
            }
        }
        SurfaceKindCode::Elevator => {
            let tau = rules::flap_effectiveness(ratio);
            for (title, value) in cx.tail_values {
                let q = q_of(value.speed_kmh);
                let slope = ac.aero.tail_lift_slope_per_rad;
                let tau_delta = value.elevator_effective_deg * DEG_TO_RAD;
                // tail angle incl. gust: L_H = q S_H a_H (alpha + tau delta)
                let alpha = if q > 0.0 && slope > 0.0 {
                    value.lift_n / (q * ac.tail_area_m2 * slope) - tau_delta
                } else {
                    0.0
                };
                push(
                    title.clone(),
                    "23.421-23.425 (HLW-Fall)",
                    Some(value.mass),
                    value.speed_kmh,
                    q,
                    alpha,
                    tau_delta / tau / DEG_TO_RAD,
                    value.load_factor,
                );
            }
        }
        SurfaceKindCode::Ruddervator => {
            // every panel case: the panel angle and the deflection of its
            // equal and opposite parts; surface masses with the load
            // factor normal to the panel (n cos G, Y/(M g) sin G)
            let tau = rules::flap_effectiveness(ratio);
            if let Some((v_tail, values)) = cx.v_tail {
                let (sin, cos) = v_tail.dihedral_rad.sin_cos();
                for (title, value) in values {
                    let lateral = value.side_force_n / (ac.masses[value.mass].mass_kg * G0) * sin;
                    push(
                        title.clone(),
                        "23.427(c), AC 23-9 (VLW-Fall)",
                        Some(value.mass),
                        value.speed_kmh,
                        q_of(value.speed_kmh),
                        value.alpha_deg * DEG_TO_RAD,
                        (value.elevator_effective_deg + value.rudder_effective_deg) / tau,
                        value.load_factor * cos + lateral,
                    );
                }
            }
        }
        SurfaceKindCode::Rudder => {
            if let (Some(_), Some(m)) = (
                ac.fin,
                (0..ac.masses.len())
                    .max_by(|&a, &b| ac.masses[a].va_kmh.total_cmp(&ac.masses[b].va_kmh)),
            ) {
                let va = ac.masses[m].va_kmh;
                let q = q_of(va);
                for &(delta, dir) in &deflections {
                    push(
                        format!("441 VA Seitenruder voll {dir}"),
                        "23.441(a)(1)",
                        Some(m),
                        va,
                        q,
                        0.0,
                        delta,
                        0.0,
                    );
                }
                // 23.441(a)(2): the same deflection with the overswing
                // sideslip, which loads the fin against the rudder
                let overswing_deg = cs23::FIN_OVERSWING_FACTOR * rules::RUDDER_SIDESLIP_DEG;
                for &(delta, dir) in &deflections {
                    push(
                        format!("441 VA Seitenruder voll {dir} + Schieben {overswing_deg:.1}"),
                        "23.441(a)(2)",
                        Some(m),
                        va,
                        q,
                        -delta.signum() * overswing_deg * DEG_TO_RAD,
                        delta,
                        0.0,
                    );
                }
                push(
                    format!("441 VA Schiebewinkel {}", rules::RUDDER_SIDESLIP_DEG),
                    "23.441(a)(3)",
                    Some(m),
                    va,
                    q,
                    rules::RUDDER_SIDESLIP_DEG * DEG_TO_RAD,
                    0.0,
                    0.0,
                );
                // 23.443 gust and 23.367 engine failure: the state of the fin
                // case. After an engine failure the sideslip and the rudder
                // that trims it load the fin in the same direction.
                let tau = rules::flap_effectiveness(ratio);
                for load in cx.fins.iter().filter(|f| same_state_on_the_rudder(f)) {
                    push(
                        load.title.clone(),
                        load.paragraph,
                        Some(load.mass),
                        load.speed_kmh,
                        q_of(load.speed_kmh),
                        load.sideslip_rad,
                        load.rudder_effective_deg / tau,
                        0.0,
                    );
                }
            }
        }
    }
    cases.extend(slipstream_cases);
    for case in &mut cases {
        case.parent_case = parent_case_of(case, kind, cx);
    }
    let mass = total_mass_kg(surface);
    if mass > 0.0 {
        // ruddervator: the larger factor of the vertical surfaces
        let vertical = matches!(kind, SurfaceKindCode::Rudder | SurfaceKindCode::Ruddervator);
        cases.push(SurfaceLoadCase {
            title: "393 parallel zur Scharnierachse".into(),
            paragraph: "23.393(b)".into(),
            mass_case: None,
            speed_kmh: 0.0,
            dynamic_pressure_pa: 0.0,
            alpha_deg: 0.0,
            deflection_deg: 0.0,
            normal_force_coefficient: 0.0,
            load_factor: 0.0,
            hinge_parallel_n: rules::hinge_parallel_load_n(mass, vertical),
            slipstream: None,
            parent_case: None,
        });
    }
    cases
}

/// Fin loads whose sideslip and rudder angle are a case of the rudder too
/// (gust 23.443, engine failure 23.367), under the title of the fin case. The
/// 23.441 cases of the rudder have both directions of its deflection.
fn same_state_on_the_rudder(load: &cs23::FinLoad) -> bool {
    load.mass_ratio.is_some() || load.paragraph == super::regulation::engine::FAILURE_PARAGRAPH
}

/// Equal case parameters (load factor, speed) of a surface case and its
/// parent case: both come from the same aircraft numbers, so they agree
/// to rounding [-, km/h].
const SAME_CASE_VALUE: f64 = 1e-9;

/// The parent load case a surface case is combined with
/// (docs/PROJECT.md "Feedback to the parent"); None: not combined.
fn parent_case_of(
    case: &SurfaceLoadCase,
    kind: SurfaceKindCode,
    cx: &CaseContext,
) -> Option<String> {
    use cs23::WingConfiguration as Config;
    let ac = cx.ac;
    let mass = case
        .mass_case
        .as_ref()
        .and_then(|name| ac.masses.iter().position(|m| &m.name == name));
    let same = |a: f64, b: f64| (a - b).abs() <= SAME_CASE_VALUE;
    let wing_case = |config: Config, check: &dyn Fn(&cs23::WingCase) -> bool| {
        cx.wing_cases
            .iter()
            .find(|w| {
                Some(w.mass) == mass
                    && w.configuration == config
                    && !w.gust
                    && !w.tail_correction
                    && check(w)
            })
            .map(|w| w.title.clone())
    };
    let direction = case.deflection_deg.signum();
    let paragraph = case.paragraph.as_str();
    match kind {
        SurfaceKindCode::Aileron => {
            if paragraph.starts_with("23.455(a)(1)") {
                wing_case(Config::Clean, &|w| {
                    same(w.load_factor, case.load_factor) && same(w.speed_kmh, case.speed_kmh)
                })
            } else if paragraph.starts_with("23.455(a)(2)(i),") {
                (cx.roll_signs[0] == Some(direction))
                    .then(|| wing_case(Config::AileronVa, &|_| true))
                    .flatten()
            } else if paragraph.starts_with("23.455(a)(2)(iii)") {
                (cx.roll_signs[1] == Some(direction))
                    .then(|| wing_case(Config::AileronVd, &|_| true))
                    .flatten()
            } else {
                None
            }
        }
        SurfaceKindCode::Flap if paragraph == "23.333(d)" => wing_case(Config::Clean, &|w| {
            same(w.load_factor, case.load_factor) && same(w.speed_kmh, case.speed_kmh)
        }),
        SurfaceKindCode::Flap if paragraph.starts_with("23.345(a)(1)") => {
            wing_case(Config::Flaps, &|_| true)
        }
        SurfaceKindCode::Flap if paragraph.starts_with("23.345(a)(2)") => cx
            .wing_cases
            .iter()
            .find(|w| {
                Some(w.mass) == mass
                    && w.configuration == Config::Flaps
                    && w.gust
                    && same(w.load_factor, case.load_factor)
            })
            .map(|w| w.title.clone()),
        SurfaceKindCode::Flap => None,
        SurfaceKindCode::Elevator => cx
            .tail_values
            .iter()
            .any(|(title, _)| *title == case.title)
            .then(|| case.title.clone()),
        SurfaceKindCode::Ruddervator => cx
            .v_tail
            .is_some_and(|(_, values)| values.iter().any(|(title, _)| *title == case.title))
            .then(|| case.title.clone()),
        SurfaceKindCode::Rudder => cx
            .fins
            .iter()
            .find(|f| match f.paragraph {
                "23.441(a)(1)" | "23.441(a)(2)" => {
                    paragraph == f.paragraph && f.rudder_effective_deg.signum() == direction
                }
                "23.441(a)(3)" => paragraph == f.paragraph,
                _ => {
                    same_state_on_the_rudder(f) && paragraph == f.paragraph && f.title == case.title
                }
            })
            .map(|f| f.title.clone()),
    }
}

/// The slipstream cases of a flap at VF with full deflection, level
/// flight (CS 23.345(d)): (d)(1) head-on gust of 25 ft/s with the
/// slipstream of 75 % of the maximum continuous power, (d)(2) the
/// slipstream of the take-off power (`engine.takeoff_power_kw`, absent:
/// `engine.power_kw`). The angle of
/// attack is that of level flight at VF (the head-on gust raises the
/// speed, not the angle); inside the slipstream the dynamic pressure is
/// raised by the ratio of the region, outside it is the free stream.
fn flap_slipstream_cases(
    surface: &ControlSurface,
    cx: &CaseContext,
    propeller: &slipstream::Propeller,
    mass: usize,
    vf_kmh: f64,
    alpha_rad: f64,
    delta_deg: f64,
) -> Vec<SurfaceLoadCase> {
    let ac = cx.ac;
    let ratio = surface.mean_chord_ratio(&|y| cx.wing.chord_at(y).0);
    let name = &ac.masses[mass].name;
    let v_head = vf_kmh + rules::FLAP_HEAD_ON_GUST_M_PER_S * crate::consts::KMH_PER_MS;
    [
        (
            v_head,
            slipstream::HEAD_ON_GUST_POWER_FRACTION * propeller.max_continuous_power_w,
            format!("{name} Klappen VF Gegenboe + Strahl 75% MCP"),
            "23.345(d)(1), 23.457(a)",
        ),
        (
            vf_kmh,
            propeller.takeoff_power_w,
            format!("{name} Klappen VF Strahl Startleistung"),
            "23.345(d)(2), 23.457(a)",
        ),
    ]
    .into_iter()
    .map(|(v_kmh, power_w, title, paragraph)| {
        let region = slipstream::flap_region(
            propeller,
            power_w,
            ac.rho0,
            v_kmh / crate::consts::KMH_PER_MS,
            cx.wing,
            surface,
        );
        SurfaceLoadCase {
            title,
            paragraph: paragraph.into(),
            mass_case: Some(name.clone()),
            speed_kmh: v_kmh,
            dynamic_pressure_pa: cs23::dynamic_pressure_pa(ac.rho0, v_kmh),
            alpha_deg: alpha_rad / DEG_TO_RAD,
            deflection_deg: delta_deg,
            normal_force_coefficient: rules::flap_normal_force_coefficient(
                ratio,
                alpha_rad,
                delta_deg * DEG_TO_RAD,
            ),
            load_factor: cs23::LEVEL_FLIGHT_LOAD_FACTOR,
            hinge_parallel_n: 0.0,
            slipstream: region,
            parent_case: None,
        }
    })
    .collect()
}

// ---------------------------------------------------------------------------
// Analysis
// ---------------------------------------------------------------------------

/// A point of the beam diagrams.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DiagramPoint {
    /// Span station [m].
    pub y_m: f64,
    /// Shear force [N].
    pub shear_n: f64,
    /// Bending moment [N m].
    pub bending_n_m: f64,
    /// Torsion about the hinge line [N m].
    pub torsion_n_m: f64,
}

/// Results of one load case of a surface.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct SurfaceCaseResult {
    pub case: SurfaceLoadCase,
    /// Resultant air load [N] (normal, up positive).
    pub air_load_n: f64,
    /// Resultant inertia force of surface and balance [N].
    pub inertia_n: f64,
    /// Forces of the supports on the surface [N] (inner first; normal).
    pub hinge_reactions_n: Vec<f64>,
    /// Moments of the tracks on the surface about the hinge line [N m]
    /// (inner first); absent on hinges.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub track_moments_n_m: Vec<f64>,
    /// Hinge moment of the loads [N m] (positive: trailing edge up).
    pub hinge_moment_n_m: f64,
    /// Actuator force = hinge moment / horn arm [N]; null without a horn
    /// arm and on tracks (they take the moment).
    pub actuator_force_n: Option<f64>,
    /// Q, M, T along the surface (GUI; not serialized).
    #[serde(skip)]
    #[schemars(skip)]
    pub diagram: Vec<DiagramPoint>,
}

/// Control-system limit load (CS 23.395, 23.397).
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct ControlSystemLoad {
    /// Largest |hinge moment| of the cases [N m] and its case.
    pub max_hinge_moment_n_m: f64,
    pub max_hinge_moment_case: String,
    /// Design hinge moment of the control system [N m].
    pub design_hinge_moment_n_m: f64,
    pub rule: ControlSystemRule,
    /// Limit pilot forces (max, min) of CS 23.397(b) [N], if a pilot
    /// control is given.
    pub pilot_forces_n: Option<(f64, f64)>,
    /// Ruddervator: limit pilot forces (max, min) of the rudder axis [N],
    /// acting together with `pilot_forces_n` of the elevator axis (FAA AC
    /// 23-9, par. 5f); absent for other surfaces.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rudder_pilot_forces_n: Option<(f64, f64)>,
    /// Actuator (pushrod) force of the design hinge moment [N]; null
    /// without a horn arm.
    pub actuator_force_n: Option<f64>,
    /// Dual controls (`pilot_control.dual`): the 23.399 loads; null with a
    /// single control or without a pilot control.
    pub dual_controls: Option<rules::DualControlLoad>,
    /// Actuator force of the 23.399(b) moment (both pilots in the same
    /// direction) [N]; null without dual controls or horn arm.
    pub dual_actuator_force_n: Option<f64>,
}

/// Strength of the surface box at a station.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct SurfaceStation {
    /// Span station [m].
    pub y_m: f64,
    /// Why this station ("Scharnier innen", ...).
    pub reason: String,
    /// Surface chord [m].
    pub chord_m: f64,
    /// Shear centre of the section behind the hinge line [m]: axis of the
    /// torsion in the section; null = section not computable.
    pub shear_centre_x_m: Option<f64>,
    /// Utilization J at limit load; null = not evaluated.
    pub utilization: Option<f64>,
    /// Reserve factor 1/(j J); null = not evaluated.
    pub reserve_factor: Option<f64>,
    /// Configured margin (RF or MoS); null = not evaluated.
    pub margin: Option<f64>,
    /// Governing case title.
    pub governing_case: Option<String>,
    /// Error of the section (contour walk), if not computable.
    pub error: Option<String>,
}

/// A point load fed back to the parent component (reaction of a hinge,
/// with the actuator force when the actuator sits at that hinge).
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct ParentPointLoad {
    /// Load case title of the surface.
    pub case: String,
    /// "hinge 1", "hinge 2", ... (inner first), "actuator".
    pub at: String,
    /// Span station [m] (parent axes).
    pub y_m: f64,
    /// Global position [x, y, z] [m] on the hinge line; for an extended
    /// Fowler flap at its leading edge in the extended position.
    pub global_m: [f64; 3],
    /// Force normal to the parent chord plane on the parent [N] (minus the
    /// hinge reaction on the surface).
    pub normal_force_n: f64,
    /// Actuator (pushrod) force at this point [N]; null without one or
    /// without a horn arm.
    pub actuator_force_n: Option<f64>,
    /// Actuator moment about the hinge line at this point [N m] (on the
    /// parent); null when not at this point.
    pub actuator_moment_n_m: Option<f64>,
    /// Moment of a track on the parent about the hinge line [N m]; absent
    /// on hinges.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub track_moment_n_m: Option<f64>,
    /// Torsion of the normal force about the parent's shear-centre line
    /// [N m] (positive: force up behind the shear centre; fin: force to
    /// the left); null for a vertical tail without structure model (no
    /// shear-centre line).
    pub parent_torsion_n_m: Option<f64>,
}

/// Results of a control surface.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct SurfaceResult {
    pub parent: ParentComponent,
    pub index: usize,
    pub name: String,
    pub label: String,
    pub kind: SurfaceKindCode,
    /// Hinges or tracks.
    pub support: SupportKind,
    /// Stations of the supports [m] (inner first) and their global points.
    pub hinge_y_m: Vec<f64>,
    pub hinge_global_m: Vec<[f64; 3]>,
    /// How the reactions were computed when the supports are statically
    /// indeterminate; absent: two hinges.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub indeterminate: Option<IndeterminateSupports>,
    /// Actuator station [m] and global point.
    pub actuator_y_m: f64,
    pub actuator_global_m: [f64; 3],
    /// Surface area (one side) [m^2].
    pub area_m2: f64,
    /// Static balance about the hinge line: balance moment / surface
    /// moment [%]; null without masses.
    pub static_balance_pct: Option<f64>,
    pub cases: Vec<SurfaceCaseResult>,
    pub control_system: Option<ControlSystemLoad>,
    /// Section analysis (empty without `structure`).
    pub stations: Vec<SurfaceStation>,
    /// Reactions fed back to the parent.
    pub feedback: Vec<ParentPointLoad>,
    /// Computed cross sections (GUI); not serialized.
    #[serde(skip)]
    #[schemars(skip)]
    pub sections: Vec<SectionStation>,
}

/// Largest |value| of the cases and its case title.
fn extreme(
    cases: &[SurfaceCaseResult],
    value: impl Fn(&SurfaceCaseResult) -> f64,
) -> Option<(f64, &str)> {
    cases
        .iter()
        .map(|c| (value(c), c.case.title.as_str()))
        .max_by(|a, b| a.0.abs().total_cmp(&b.0.abs()))
}

impl SurfaceResult {
    /// Largest |reaction force| of support k (0 = inner) [N] with its case.
    pub fn max_hinge_reaction(&self, k: usize) -> Option<(f64, &str)> {
        extreme(&self.cases, |c| c.hinge_reactions_n[k])
    }

    /// Name of support k (German, user-visible).
    pub fn support_label(&self, k: usize) -> String {
        supports::support_label(self.support, k, self.hinge_y_m.len())
    }

    /// Largest |hinge moment| [N m] with its case.
    pub fn max_hinge_moment(&self) -> Option<(f64, &str)> {
        extreme(&self.cases, |c| c.hinge_moment_n_m)
    }

    /// The governing station (smallest reserve factor).
    pub fn governing_station(&self) -> Option<&SurfaceStation> {
        self.stations
            .iter()
            .filter(|s| s.reserve_factor.is_some())
            .min_by(|a, b| {
                a.reserve_factor
                    .unwrap_or(f64::INFINITY)
                    .total_cmp(&b.reserve_factor.unwrap_or(f64::INFINITY))
            })
    }

    /// Smallest RF (reserve factor) over the stations.
    pub fn min_reserve_factor(&self) -> Option<f64> {
        self.stations
            .iter()
            .filter_map(|s| s.reserve_factor)
            .reduce(f64::min)
    }
}

/// Analyse every control surface with generated cases.
pub fn analyze(
    project: &Project,
    derived: &Derived,
    sets: &[SurfaceLoadSet],
    params: &Params,
) -> Vec<SurfaceResult> {
    sets.iter()
        .filter_map(|set| {
            let surfaces = project
                .components
                .control_surface_lists()
                .into_iter()
                .find(|(p, _)| *p == set.parent)?
                .1;
            let surface = surfaces.get(set.index)?;
            let frame = parent_frame(project, derived, set.parent)?;
            let geometry = derived.surface(set.parent);
            let system =
                SurfaceSystem::new(project, derived, (set.parent, set.index), surface, &frame)?;
            analyze_surface(project, surface, set, &frame, &system, geometry, params)
        })
        .collect()
}

/// Every case of a surface with its solved beam. None when the supports
/// coincide.
fn solve_cases(
    surface: &ControlSurface,
    set: &SurfaceLoadSet,
    frame: &ParentFrame,
    system: &SurfaceSystem,
) -> Option<Vec<(SurfaceCaseResult, Beam)>> {
    let (y0, y1) = (surface.y_start_m, surface.y_end_m);
    let chord = |y: f64| surface.chord_ratio(y, frame.chord_at(y)) * frame.chord_at(y);
    let mut breaks = system.breaks();
    breaks.extend(surface.mass_balance.map(|b| b.y_m));
    let boundaries = beam::strip_boundaries(y0, y1, &breaks, STRIP_WIDTH_M);
    let area = surface_area(&boundaries, &chord);
    let (mass, cg_fraction) = surface
        .mass
        .map_or((0.0, 0.0), |m| (m.mass_kg, m.cg_chord_fraction));
    let horn = surface
        .actuator
        .and_then(|a| a.horn_arm_m)
        .filter(|&h| h > 0.0 && !system.supports.hold_rotation());
    let mut cases = Vec::new();
    for case in &set.cases {
        let pressure = case.dynamic_pressure_pa * case.normal_force_coefficient;
        // slipstream: the overlap ends become strip boundaries, so the
        // piecewise pressure is integrated exactly
        let slip = case.slipstream.as_ref().filter(|s| s.overlap_m.is_some());
        let case_boundaries = match slip.and_then(|s| s.overlap_m) {
            Some([a, b]) => {
                let mut case_breaks = breaks.clone();
                case_breaks.extend([a, b]);
                beam::strip_boundaries(y0, y1, &case_breaks, STRIP_WIDTH_M)
            }
            None => boundaries.clone(),
        };
        let pressure_at = |y: f64| pressure * slip.map_or(1.0, |s| s.pressure_factor(y));
        let air_load = match slip {
            Some(_) => case_boundaries
                .windows(2)
                .map(|w| {
                    let y = 0.5 * (w[0] + w[1]);
                    pressure_at(y) * chord(y) * (w[1] - w[0])
                })
                .sum(),
            None => pressure * area,
        };
        let n_g = case.load_factor * G0;
        let mass_per_area = if area > 0.0 { mass / area } else { 0.0 };
        let mut elements = beam::distributed(
            &case_boundaries,
            |y| (pressure_at(y) - n_g * mass_per_area) * chord(y),
            |y| {
                let c = chord(y);
                pressure_at(y) * c * rules::PRESSURE_CENTER_CHORD_FRACTION * c
                    - n_g * mass_per_area * c * cg_fraction * c
            },
        );
        if let Some(b) = surface.mass_balance {
            elements.push(Element {
                y_m: b.y_m,
                force_n: -n_g * b.mass_kg,
                moment_n_m: n_g * b.mass_kg * b.ahead_of_hinge_m,
            });
        }
        let beam = system.beam(&elements, &case.title)?;
        let diagram = beam
            .diagram(&case_boundaries)
            .into_iter()
            .map(|(y, c)| DiagramPoint {
                y_m: y,
                shear_n: c.shear_n,
                bending_n_m: c.bending_n_m,
                torsion_n_m: c.torsion_n_m,
            })
            .collect();
        let hinge_moment = beam.hinge_moment_n_m;
        cases.push((
            SurfaceCaseResult {
                case: case.clone(),
                air_load_n: air_load,
                inertia_n: -n_g * total_mass_kg(surface),
                hinge_reactions_n: beam.reactions.forces_n.clone(),
                track_moments_n_m: beam.reactions.moments_n_m.clone(),
                hinge_moment_n_m: hinge_moment,
                actuator_force_n: horn.map(|h| hinge_moment / h),
                diagram,
            },
            beam,
        ));
    }
    Some(cases)
}

/// Surface area of the strips [m^2] (one side).
fn surface_area(boundaries: &[f64], chord: &dyn Fn(f64) -> f64) -> f64 {
    boundaries
        .windows(2)
        .map(|w| chord(0.5 * (w[0] + w[1])) * (w[1] - w[0]))
        .sum()
}

fn analyze_surface(
    project: &Project,
    surface: &ControlSurface,
    set: &SurfaceLoadSet,
    frame: &ParentFrame,
    system: &SurfaceSystem,
    parent_geometry: Option<&SurfaceGeometry>,
    params: &Params,
) -> Option<SurfaceResult> {
    let cases = solve_cases(surface, set, frame, system)?;
    let hinges = system.supports.stations();
    let actuator_y = system.actuator_y_m;
    let on_tracks = system.supports.hold_rotation();
    let (y0, y1) = (surface.y_start_m, surface.y_end_m);
    let hinge_fraction = |y: f64| hinge_line_fraction(surface, frame, y);
    let fowler = fowler_leading_edge(project, set.parent, surface);
    let load_fraction =
        |y: f64, deflection: f64| load_line_fraction(surface, frame, fowler, deflection, y);
    let chord = |y: f64| surface.chord_ratio(y, frame.chord_at(y)) * frame.chord_at(y);
    let mut breaks = system.breaks();
    breaks.extend(surface.mass_balance.map(|b| b.y_m));
    let area = surface_area(
        &beam::strip_boundaries(y0, y1, &breaks, STRIP_WIDTH_M),
        &chord,
    );
    let horn = surface
        .actuator
        .and_then(|a| a.horn_arm_m)
        .filter(|&h| h > 0.0 && !system.supports.hold_rotation());
    // control system (tracks take the moment of the surface themselves)
    let kind = set.kind;
    let control_system = cases
        .iter()
        .filter(|_| !on_tracks)
        .max_by(|a, b| {
            a.0.hinge_moment_n_m
                .abs()
                .total_cmp(&b.0.hinge_moment_n_m.abs())
        })
        .map(|(worst, _)| {
            let axis = |control: Option<PilotControl>| {
                control.and_then(|p| {
                    rules::pilot_forces_n(kind, p.kind)
                        .map(|f| (f, p.hinge_moment_per_pilot_force_m))
                })
            };
            let pilot = axis(surface.pilot_control);
            // V-tail: both axes act unreduced at the same time (AC 23-9
            // par. 5f), so the limits are the sums of the axis moments
            let rudder_pilot = axis(surface.ruddervator.and_then(|r| r.rudder_pilot_control));
            let (design, rule) = rules::control_system_hinge_moment(
                worst.hinge_moment_n_m,
                match (pilot, rudder_pilot) {
                    (Some((e, ge)), Some((r, gr))) => {
                        let sum = |e: f64, r: f64| e * ge.abs() + r * gr.abs();
                        // moments, gearing 1 m
                        Some(((sum(e.0, r.0), sum(e.1, r.1)), 1.0))
                    }
                    // one axis alone gives no upper limit of a ruddervator
                    _ if kind == SurfaceKindCode::Ruddervator => None,
                    _ => pilot,
                },
            );
            // 23.399 is written for one axis: not evaluated for a
            // ruddervator (note of the checks)
            let dual = surface
                .pilot_control
                .filter(|p| p.dual && kind != SurfaceKindCode::Ruddervator)
                .zip(pilot)
                .and_then(|(_, ((_, min_n), gearing))| {
                    rules::dual_control_loads(design, min_n, gearing)
                });
            ControlSystemLoad {
                max_hinge_moment_n_m: worst.hinge_moment_n_m,
                max_hinge_moment_case: worst.case.title.clone(),
                design_hinge_moment_n_m: design,
                rule,
                pilot_forces_n: pilot.map(|p| p.0),
                rudder_pilot_forces_n: rudder_pilot.map(|p| p.0),
                actuator_force_n: horn.map(|h| design / h),
                dual_controls: dual,
                dual_actuator_force_n: dual
                    .zip(horn)
                    .map(|(d, h)| d.same_direction_hinge_moment_n_m / h),
            }
        });
    // feedback to the parent
    let hinge_point = |y: f64| frame.global_point(y, hinge_fraction(y));
    let mut feedback = Vec::new();
    for (result, _) in &cases {
        let deflection = result.case.deflection_deg;
        let point = |y: f64| frame.global_point(y, load_fraction(y, deflection));
        let parent_torsion = |y: f64, force: f64| {
            parent_geometry.map(|g| {
                force
                    * (load_fraction(y, deflection) * frame.chord_at(y)
                        - g.shear_center_offset_at(y))
            })
        };
        for (k, &y) in hinges.iter().enumerate() {
            let at_actuator =
                !on_tracks && (y - actuator_y).abs() < crate::tolerance::SAME_POSITION_M;
            let normal = -result.hinge_reactions_n[k];
            feedback.push(ParentPointLoad {
                case: result.case.title.clone(),
                at: format!("hinge {}", k + 1),
                y_m: y,
                global_m: point(y),
                normal_force_n: normal,
                actuator_force_n: result.actuator_force_n.filter(|_| at_actuator),
                actuator_moment_n_m: at_actuator.then_some(result.hinge_moment_n_m),
                track_moment_n_m: result.track_moments_n_m.get(k).map(|m| -m),
                parent_torsion_n_m: parent_torsion(y, normal),
            });
        }
        if !on_tracks
            && hinges
                .iter()
                .all(|&y| (y - actuator_y).abs() >= crate::tolerance::SAME_POSITION_M)
        {
            feedback.push(ParentPointLoad {
                case: result.case.title.clone(),
                at: "actuator".into(),
                y_m: actuator_y,
                global_m: point(actuator_y),
                normal_force_n: 0.0,
                actuator_force_n: result.actuator_force_n,
                actuator_moment_n_m: Some(result.hinge_moment_n_m),
                track_moment_n_m: None,
                parent_torsion_n_m: parent_torsion(actuator_y, 0.0),
            });
        }
    }
    // section analysis
    let (stations, sections) = if !surface.has_section() {
        (Vec::new(), Vec::new())
    } else {
        section_analysis(project, surface, &cases, system, &chord, params)
    };
    let static_balance_pct = surface.mass.and_then(|m| {
        let mean_chord = area / (y1 - y0);
        let surface_moment = m.mass_kg * m.cg_chord_fraction * mean_chord;
        let balance_moment = surface
            .mass_balance
            .map_or(0.0, |b| b.mass_kg * b.ahead_of_hinge_m);
        (surface_moment > 0.0).then(|| balance_moment / surface_moment * PERCENT_PER_UNIT)
    });
    Some(SurfaceResult {
        parent: set.parent,
        index: set.index,
        name: surface.name.clone(),
        label: surface
            .label
            .clone()
            .unwrap_or_else(|| surface.name.clone()),
        kind,
        support: system.supports.kind,
        hinge_global_m: hinges.iter().map(|&y| hinge_point(y)).collect(),
        hinge_y_m: hinges,
        indeterminate: system.report(),
        actuator_y_m: actuator_y,
        actuator_global_m: hinge_point(actuator_y),
        area_m2: area,
        static_balance_pct,
        cases: cases.into_iter().map(|(r, _)| r).collect(),
        control_system,
        stations,
        feedback,
        sections,
    })
}

// ---------------------------------------------------------------------------
// Transfer to the parent deck (PKTL)
// ---------------------------------------------------------------------------

/// A point load of a transfer set on the parent [deck axes of the parent].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TransferLoad {
    /// Span station [m].
    pub y_m: f64,
    /// Force normal to the parent chord plane on the parent [N] (up, for
    /// the fin: to the left, positive).
    pub force_n: f64,
    /// Moment about the hinge line on the parent [N m] (positive: raises
    /// the trailing edge).
    pub moment_n_m: f64,
}

/// The transfer set of one surface case for its parent case.
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceTransfer {
    pub parent: ParentComponent,
    /// Title of the parent load case.
    pub parent_case: String,
    /// Surface name and case title (deck comment).
    pub surface: String,
    pub surface_case: String,
    /// Chord fraction of the parent chord where the loads act: the hinge
    /// line; for an extended Fowler flap its leading edge in the extended
    /// position (the carriages of the tracks).
    pub hinge_fraction: Vec<f64>,
    pub loads: Vec<TransferLoad>,
}

/// Interval share of a load below which a lumped interval load counts as
/// zero [N]: 1e-9 N, pure rounding of the strip sums (forces of real
/// surfaces are 1e1..1e4 N). A larger value would drop real loads, a
/// smaller one only splits noise into two points.
const TRANSFER_ZERO_FORCE_N: f64 = 1e-9;

/// The transfer set of a solved surface beam on the parent: the negated
/// beam elements (loads, hinge reactions, actuator moment), so the set is
/// self-equilibrated and moves the surface load from the parent's strips
/// to the hinges and the actuator. Elements at a boundary (hinge,
/// actuator, mass balance, or a strip centre on a station) stay where they
/// are; the strip elements between two boundaries are lumped into one
/// point at their force centroid, or -- when the centroid is not inside
/// the interval (the interval's load changes sign) -- two points at the
/// quarter points that keep force and moment. With the parent's output
/// stations among the `boundaries`, Q, MB and MD at every station are
/// exact. Points at the same station are merged; zero points are dropped.
pub fn transfer_loads(elements: &[Element], boundaries: &[f64]) -> Vec<TransferLoad> {
    use crate::tolerance::SAME_POSITION_M;
    let mut knots: Vec<f64> = boundaries.to_vec();
    knots.sort_by(f64::total_cmp);
    knots.dedup_by(|a, b| (*a - *b).abs() < SAME_POSITION_M);
    // per interval: force, force * y, moment
    let mut pieces = vec![(0.0f64, 0.0f64, 0.0f64); knots.len().saturating_sub(1)];
    let mut points: Vec<TransferLoad> = Vec::new();
    for e in elements {
        let (force, moment) = (-e.force_n, -e.moment_n_m);
        if let Some(&knot) = knots.iter().find(|k| (*k - e.y_m).abs() < SAME_POSITION_M) {
            points.push(TransferLoad {
                y_m: knot,
                force_n: force,
                moment_n_m: moment,
            });
        } else if let Some(i) = knots.windows(2).position(|w| w[0] < e.y_m && e.y_m < w[1]) {
            let piece = &mut pieces[i];
            piece.0 += force;
            piece.1 += force * e.y_m;
            piece.2 += moment;
        } else {
            // outside the boundaries (not expected): keep it where it is
            points.push(TransferLoad {
                y_m: e.y_m,
                force_n: force,
                moment_n_m: moment,
            });
        }
    }
    for (w, &(force, first_moment, moment)) in knots.windows(2).zip(&pieces) {
        let (a, b) = (w[0], w[1]);
        let centroid = (force.abs() > TRANSFER_ZERO_FORCE_N).then(|| first_moment / force);
        match centroid {
            Some(y) if a < y && y < b => points.push(TransferLoad {
                y_m: y,
                force_n: force,
                moment_n_m: moment,
            }),
            _ => {
                // two points y1, y2 with F1 + F2 = F, F1 y1 + F2 y2 = S
                let (y1, y2) = (a + 0.25 * (b - a), b - 0.25 * (b - a));
                let f2 = (first_moment - force * y1) / (y2 - y1);
                points.push(TransferLoad {
                    y_m: y1,
                    force_n: force - f2,
                    moment_n_m: moment,
                });
                points.push(TransferLoad {
                    y_m: y2,
                    force_n: f2,
                    moment_n_m: 0.0,
                });
            }
        }
    }
    points.sort_by(|p, q| p.y_m.total_cmp(&q.y_m));
    let mut merged: Vec<TransferLoad> = Vec::new();
    for p in points {
        match merged.last_mut() {
            Some(last) if (last.y_m - p.y_m).abs() < SAME_POSITION_M => {
                last.force_n += p.force_n;
                last.moment_n_m += p.moment_n_m;
            }
            _ => merged.push(p),
        }
    }
    merged.retain(|p| p.force_n != 0.0 || p.moment_n_m != 0.0);
    merged
}

/// Output-station step of a parent deck [m] (the LADA station spacing
/// from y = 0); None for a fin without a deck.
fn parent_station_step(project: &Project, parent: ParentComponent) -> Option<f64> {
    match parent {
        ParentComponent::Wing => Some(project.components.wing.output_station_step_m),
        ParentComponent::HorizontalTail => project
            .components
            .horizontal_tail
            .as_ref()
            .map(|t| t.output_station_step_m),
        ParentComponent::VerticalTail => project
            .components
            .vertical_tail
            .as_ref()
            .and_then(|f| f.structural_surface())
            .map(|s| s.output_station_step_m),
    }
}

/// The transfer sets of all surface cases that have a parent case
/// (`SurfaceLoadCase::parent_case`), for the parent decks. Only the beams
/// are solved (no section analysis of the surface).
pub fn parent_transfers(
    project: &Project,
    derived: &Derived,
    sets: &[SurfaceLoadSet],
) -> Vec<SurfaceTransfer> {
    let mut transfers = Vec::new();
    for set in sets {
        if set.cases.iter().all(|c| c.parent_case.is_none()) {
            continue;
        }
        let Some(surface) = project
            .components
            .control_surface_lists()
            .into_iter()
            .find(|(p, _)| *p == set.parent)
            .and_then(|(_, list)| list.get(set.index))
        else {
            continue;
        };
        let (Some(frame), Some(step)) = (
            parent_frame(project, derived, set.parent),
            parent_station_step(project, set.parent),
        ) else {
            continue;
        };
        let id = (set.parent, set.index);
        let Some(system) = SurfaceSystem::new(project, derived, id, surface, &frame) else {
            continue;
        };
        let Some(cases) = solve_cases(surface, set, &frame, &system) else {
            continue;
        };
        let (y0, y1) = (surface.y_start_m, surface.y_end_m);
        let mut boundaries = vec![y0, y1];
        boundaries.extend(system.breaks());
        boundaries.extend(surface.mass_balance.map(|b| b.y_m));
        if step > 0.0 {
            // the parent's output stations y = k step inside the surface
            let first = (y0 / step).ceil() as i64;
            let last = (y1 / step).floor() as i64;
            boundaries.extend((first..=last).map(|k| k as f64 * step));
        }
        boundaries.retain(|&y| y >= y0 && y <= y1);
        let fowler = fowler_leading_edge(project, set.parent, surface);
        for (result, beam) in &cases {
            let Some(parent_case) = &result.case.parent_case else {
                continue;
            };
            let deflection = result.case.deflection_deg;
            let loads = transfer_loads(beam.elements(), &boundaries);
            transfers.push(SurfaceTransfer {
                parent: set.parent,
                parent_case: parent_case.clone(),
                surface: surface.name.clone(),
                surface_case: result.case.title.clone(),
                hinge_fraction: loads
                    .iter()
                    .map(|l| load_line_fraction(surface, &frame, fowler, deflection, l.y_m))
                    .collect(),
                loads,
            });
        }
    }
    transfers
}

/// Station reasons (German, user-visible).
const REASON_ACTUATOR: &str = "Antrieb";
const REASON_SPAN_MOMENT: &str = "max. Feldmoment";

/// Cut loads of a case at a station: per component the side with the
/// larger magnitude (supports and the actuator carry jumps).
///
/// The torsion is that about the shear centre of the section, `shear_centre_x_m`
/// behind the hinge line: the section analysis lets the shear force act there,
/// the beam counts its moments about the hinge line. It is moved on each side
/// with the shear force of that side.
fn station_cut(beam: &Beam, y: f64, shear_centre_x_m: f64) -> Cut {
    let [a, b] = [Side::Inboard, Side::Outboard]
        .map(|side| about_shear_centre(beam.cut(y, side), shear_centre_x_m));
    let pick = |x: f64, z: f64| if x.abs() >= z.abs() { x } else { z };
    Cut {
        shear_n: pick(a.shear_n, b.shear_n),
        bending_n_m: pick(a.bending_n_m, b.bending_n_m),
        torsion_n_m: pick(a.torsion_n_m, b.torsion_n_m),
    }
}

/// Cut loads with the torsion about the shear centre at `x_m` behind the hinge
/// line: T_sc = T - Q x (Q positive up, T positive for an upward force behind
/// the axis).
fn about_shear_centre(cut: Cut, x_m: f64) -> Cut {
    Cut {
        torsion_n_m: cut.torsion_n_m - cut.shear_n * x_m,
        ..cut
    }
}

/// Shear centre of the section at station `y` behind the hinge line [m], from
/// a solution under a unit shear force (it depends on the walls only); None if
/// the section cannot be computed.
fn shear_centre_x_m(
    tables: &SectionTables,
    index: usize,
    y: f64,
    chord_m: f64,
    params: &Params,
) -> Option<f64> {
    let unit = Cut {
        shear_n: 1.0,
        ..Cut::default()
    };
    let section = solve_section(tables, index, y, chord_m, &[unit], params);
    let x_cm = section.result.as_ref().ok()?.stress.shear_centre_x_cm?;
    Some(x_cm / CM_PER_M)
}

/// Section tables (profile, shells, webs) of a surface; None without
/// a cross section or when it cannot be written.
fn section_tables(
    project: &Project,
    surface: &ControlSurface,
    params: &Params,
) -> Option<SectionTables> {
    if !surface.has_section() {
        return None;
    }
    let mut steps = super::build::structure_with_materials(
        &surface.steps(project),
        &surface.layup_zones,
        project,
    );
    steps.push(super::build::end_step());
    let data = crate::input::json::to_dat(&super::build::document(steps)).ok()?;
    Some(crate::aero::cards::run::section_tables(data, params).0)
}

/// Solve the section `index` at station `y` with the cut loads per case.
fn solve_section(
    tables: &SectionTables,
    index: usize,
    y: f64,
    chord_m: f64,
    cuts: &[Cut],
    params: &Params,
) -> SectionStation {
    let envelope = |get: fn(&Cut) -> f64| -> (f64, usize) {
        cuts.iter()
            .enumerate()
            .map(|(i, c)| (get(c), i + 1))
            .max_by(|a, b| a.0.abs().total_cmp(&b.0.abs()))
            .unwrap_or((0.0, 0))
    };
    let (q, lc_q) = envelope(|c| c.shear_n);
    let (m, lc_m) = envelope(|c| c.bending_n_m);
    let (t, lc_t) = envelope(|c| c.torsion_n_m);
    let per_case = |get: fn(&Cut) -> f64| -> Vec<f64> {
        std::iter::once(0.0).chain(cuts.iter().map(get)).collect()
    };
    // the section takes the torsion of a case nose up like the wing's MD and
    // the envelope with the opposite sign (`station_input`); the beam's T is
    // positive for an upward force behind the axis, i.e. nose down
    let input = StationInput {
        station: index + 1,
        mode: SectionMode::Wing,
        y_m: y,
        chord_m,
        leading_edge_x_m: 0.0,
        x_factor: 1.0,
        moment_x_n_m: m,
        moment_z_n_m: 0.0,
        shear_force_n: q,
        horizontal_shear_force_n: 0.0,
        torsion_moment_n_m: t,
        moment_x_ref_n_m: m,
        shear_force_ref_n: q,
        env_lc_moment_x: lc_m,
        env_lc_shear_force: lc_q,
        env_lc_torsion: lc_t,
        lc_shear_force_n: per_case(|c| c.shear_n),
        lc_moment_x_n_m: per_case(|c| c.bending_n_m),
        lc_torsion_moment_n_m: per_case(|c| -c.torsion_n_m),
        cutout_bay: None,
        window_bay: None,
    };
    crate::section::solve_station(tables, input, GENERATED_STATION_LINE, y, params, &[])
}

/// Station of the largest bending moment of all cases that is a maximum
/// inside the bay between two supports; None when the moment only falls
/// from one support to the other (the supports are stations themselves).
fn largest_span_moment(cases: &[(SurfaceCaseResult, Beam)], bay: [f64; 2]) -> Option<f64> {
    cases
        .iter()
        .flat_map(|(r, _)| r.diagram.windows(3))
        .filter(|w| w[0].y_m >= bay[0] && w[2].y_m <= bay[1])
        .filter(|w| {
            let [a, b, c] = [0, 1, 2].map(|i| w[i].bending_n_m.abs());
            b >= a && b >= c
        })
        .map(|w| w[1])
        .filter(|p| p.y_m > bay[0] && p.y_m < bay[1])
        .max_by(|a, b| a.bending_n_m.abs().total_cmp(&b.bending_n_m.abs()))
        .map(|p| p.y_m)
}

/// Stations of the section analysis: the supports, the actuator and the
/// largest moment in every bay between two supports, with their reason.
fn analysis_stations(
    cases: &[(SurfaceCaseResult, Beam)],
    system: &SurfaceSystem,
) -> Vec<(f64, String)> {
    let supports = system.supports.stations();
    let actuator_y = system.actuator_y_m;
    let mut stations: Vec<(f64, String)> = supports
        .iter()
        .enumerate()
        .map(|(k, &y)| (y, system.supports.label(k)))
        .collect();
    if supports
        .iter()
        .all(|&h| (h - actuator_y).abs() >= crate::tolerance::SAME_POSITION_M)
    {
        stations.push((actuator_y, REASON_ACTUATOR.into()));
    }
    for bay in supports.windows(2) {
        stations.extend(
            largest_span_moment(cases, [bay[0], bay[1]])
                .map(|y| (y, REASON_SPAN_MOMENT.to_string())),
        );
    }
    stations.sort_by(|a, b| a.0.total_cmp(&b.0));
    stations
}

fn section_analysis(
    project: &Project,
    surface: &ControlSurface,
    cases: &[(SurfaceCaseResult, Beam)],
    system: &SurfaceSystem,
    chord: &dyn Fn(f64) -> f64,
    params: &Params,
) -> (Vec<SurfaceStation>, Vec<SectionStation>) {
    let Some(tables) = section_tables(project, surface, params) else {
        return (Vec::new(), Vec::new());
    };
    let mut stations = Vec::new();
    let mut sections = Vec::new();
    for (k, (y, reason)) in analysis_stations(cases, system).into_iter().enumerate() {
        let chord_m = chord(y);
        let shear_centre_x_m = shear_centre_x_m(&tables, k, y, chord_m, params);
        // without a shear centre there is no section either (`error`)
        let lever = shear_centre_x_m.unwrap_or(0.0);
        let cuts: Vec<Cut> = cases
            .iter()
            .map(|(_, b)| station_cut(b, y, lever))
            .collect();
        let section = solve_section(&tables, k, y, chord_m, &cuts, params);
        let margin = crate::strength::evaluate(std::slice::from_ref(&section), &params.strength)
            .into_iter()
            .next();
        stations.push(SurfaceStation {
            y_m: y,
            reason,
            chord_m,
            shear_centre_x_m,
            utilization: margin.as_ref().and_then(|m| m.utilization),
            reserve_factor: margin.as_ref().and_then(|m| m.reserve_factor),
            margin: margin.as_ref().and_then(|m| m.margin),
            governing_case: margin
                .as_ref()
                .filter(|m| m.utilization.is_some())
                .and_then(|m| cases.get(m.governing_load_case.checked_sub(1)?))
                .map(|(r, _)| r.case.title.clone()),
            error: section.result.as_ref().err().map(|e| e.to_string()),
        });
        sections.push(section);
    }
    (stations, sections)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tolerance::FLOAT_EXACT;

    /// 100 N up at 0.05 m behind the hinge line: 5 N m about the hinge line,
    /// 5 - 100 * 0.03 = 2 N m about a shear centre 0.03 m behind it. Hinges at
    /// 0 and 0.5 m, load at 1 m: R2 = -200 N, R1 = 100 N; the actuator at 0
    /// takes the torsion. Between the hinges Q = -100 N: 5 + 3 = 8 N m. At
    /// the outer hinge the larger amount of both sides counts, 8 N m; the
    /// side with the larger Q alone does not decide.
    #[test]
    fn torsion_moves_to_the_shear_centre() {
        let load = Element {
            y_m: 1.0,
            force_n: 100.0,
            moment_n_m: 5.0,
        };
        let beam = Beam::solve(&[load], [0.0, 0.5], 0.0);
        for (y, shear, torsion) in [(0.8, 100.0, 2.0), (0.3, -100.0, 8.0), (0.5, -100.0, 8.0)] {
            let cut = station_cut(&beam, y, 0.03);
            assert!((cut.shear_n - shear).abs() < FLOAT_EXACT, "{y}: {cut:?}");
            assert!(
                (cut.torsion_n_m - torsion).abs() < FLOAT_EXACT,
                "{y}: {cut:?}"
            );
        }
    }
}
