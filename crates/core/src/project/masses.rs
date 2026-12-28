//! Mass breakdown of the aircraft (docs/PROJECT.md "Mass breakdown"):
//! empty mass entered once, the modelled parts of it (component masses
//! with their control surfaces, mass balances, `empty` items), the
//! fuselage structure as the only derived quantity, and per mass case the
//! loaded payload/fuel items and the wing tank fuel. The centre of gravity
//! of every mass case follows from the parts. The same positions feed the
//! stick model (docs/MODES.md) and the concentrated masses of the load
//! generator.

use super::airfoils::{self, HasSections};
use super::derive::{point_names, Derived, SurfaceGeometry};
use super::model::*;
use crate::consts::PERCENT_PER_UNIT;
use crate::input::json::{InputError, ProfilePoint};
use schemars::JsonSchema;
use serde::Serialize;

/// Centre of gravity of a lifting-surface structure when the surface
/// gives no `mass_cg_chord_fraction` [fraction of the local chord]: 40 %,
/// between the main spar and the rear spar of a two-spar shell wing —
/// skins and spars of light composite wings put the section mass centre
/// at about 35 … 45 % chord. Estimate, chosen for MULABIT; enter the
/// value of the computed sections where known.
pub const DEFAULT_STRUCTURE_CG_CHORD_FRACTION: f64 = 0.40;

/// Largest difference between the sum of a mass case (empty mass +
/// payload + fuel) and its entered `mass_kg` [kg]: half the last digit of
/// a mass entered to 0.1 kg. A larger difference is an error — nothing is
/// filled in silently.
pub const MASS_SUM_TOLERANCE_KG: f64 = 0.05;

/// Mass that a mass case adds up to [kg]: empty mass, loaded items (a
/// mirrored one twice) and the fuel in the wing. None: no mass breakdown.
pub fn mass_case_sum_kg(project: &Project, case: &MassCase) -> Option<f64> {
    let breakdown = project.mass_breakdown.as_ref()?;
    let items = breakdown.items.iter();
    let loaded = items.filter(|i| i.category != MassCategory::Empty);
    let loaded = loaded.filter_map(|item| {
        let mass = case.loading_kg.get(&item.name)?;
        Some(mass * if item.mirrored { 2.0 } else { 1.0 })
    });
    Some(breakdown.empty_mass_kg + loaded.sum::<f64>() + case.fuel_kg)
}

/// Smallest plausible derived fuselage structure as a fraction of the
/// empty mass [-]: fuselage shell, frames, cockpit, canopy, controls and
/// systems are well above 10 % of the empty mass of any light aircraft; a
/// smaller remainder means modelled items above their real masses. Below
/// it: warning. Chosen for MULABIT.
pub const FUSELAGE_STRUCTURE_MIN_FRACTION: f64 = 0.10;

/// Deviation of the derived centre of gravity from an entered mass-case
/// CG above which a warning is written [% MAC]: 0.5 % MAC (about 5 mm on
/// a 1 m MAC), the resolution of weighing reports. Chosen for MULABIT.
pub const CG_CHECK_TOLERANCE_MAC_PCT: f64 = 0.5;

/// Deviation of the reached from the required CG of the fuselage
/// structure above which the entered empty CG counts as not reached [m]:
/// 1 mm, far below the resolution of a weighing.
pub const EMPTY_CG_REACHED_M: f64 = 1e-3;

/// Integration step of the distributed parts (surface structure, fuel,
/// fuselage structure) [m]: 1 cm resolves the outline tables and the
/// planform; the centre of gravity converges to well below 1 mm.
const INTEGRATION_STEP_M: f64 = 0.01;

/// Steepest linear weighting of the distributed fuselage mass [-]: the
/// ramp 1 + beta (x - x_p) may rise from zero over 1/20 of the fuselage
/// length at the steepest, so the remainder can be shifted far enough to
/// close the centre of gravity of any plausible mass case. Chosen for
/// MULABIT; a centre of gravity beyond it is reported.
pub const FUSELAGE_RAMP_LIMIT: f64 = 20.0;

/// Shortest fuselage length of the ramp range [m] (degenerate outline).
const RAMP_LENGTH_FLOOR_M: f64 = 1e-6;

/// Twelfth: inertia of a homogeneous cuboid I = m (a^2 + b^2)/12.
pub(super) const CUBOID_INERTIA_DIVISOR: f64 = 12.0;

/// What a row of the mass table is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum MassRowKind {
    /// Structure of a lifting surface (component mass minus its control
    /// surfaces), distributed along the span.
    Structure,
    /// A control surface (part of its component mass).
    ControlSurface,
    /// A mass balance of a control surface (added to the component mass).
    MassBalance,
    /// A mass item.
    Item,
    /// The derived fuselage structure (empty mass minus everything
    /// modelled), distributed along the fuselage.
    FuselageStructure,
    /// Fuel of the wing tank (`fuel_kg` of the mass case).
    WingFuel,
    /// Non-structural exterior finish of the fuselage (`finish`),
    /// distributed along the fuselage like the shell (perimeter, aft of
    /// the firewall). The finish of wing and tails is part of their
    /// component masses and has no row.
    Finish,
    /// The sill longerons of a cutout (both sides): a modelled part of
    /// the fuselage structure from their lay-up zone, which reduces the
    /// derived fuselage structure.
    SillLongeron,
    /// The ring of a fuselage frame with a profile, at its station: a
    /// modelled part of the fuselage structure, which reduces the derived
    /// one.
    Frame,
}

/// Exterior finish on one component.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct FinishComponentReport {
    /// Component ("wing", "horizontal_tail", "vertical_tail", "fuselage").
    pub component: String,
    /// Wetted area carrying the finish [m^2] (both sides of a surface;
    /// fuselage: outside the engine compartment).
    pub area_m2: f64,
    /// Mass of the finish [kg].
    pub mass_kg: f64,
    /// Contained in the entered component mass (wing, tails) or a modelled
    /// part of the empty mass that reduces the derived fuselage structure
    /// (fuselage).
    pub in_component_mass: bool,
}

/// The exterior finish of the mass breakdown.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct FinishReport {
    /// Areal mass [kg/m^2].
    pub areal_mass_kg_per_m2: f64,
    pub components: Vec<FinishComponentReport>,
    /// Sum over all components [kg].
    pub total_kg: f64,
}

/// A row of the mass table.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct MassRow {
    /// Name (component, control surface, item).
    pub name: String,
    /// Label (German) for tables.
    pub label: String,
    pub kind: MassRowKind,
    pub category: MassCategory,
    /// Carrying component ("wing", "horizontal_tail", "vertical_tail",
    /// "fuselage").
    pub attached_to: String,
    /// Mass of the row (both sides) [kg].
    pub mass_kg: f64,
    /// Pieces: 2 for a mirrored item or a surface pair, else 1.
    pub count: usize,
    /// Centre of gravity of the row [m] (a mirrored pair: y = 0); null if
    /// the position is unknown.
    pub cg_m: Option<[f64; 3]>,
    /// Note or source (estimates).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// The mass table of a mass case.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct MassCaseBreakdown {
    /// Name of the mass case.
    pub mass_case: String,
    /// Empty-mass rows, then payload and fuel.
    pub rows: Vec<MassRow>,
    /// Sums [kg].
    pub empty_kg: f64,
    pub payload_kg: f64,
    /// Fuel items and wing tank.
    pub fuel_kg: f64,
    pub total_kg: f64,
    /// Entered mass of the case [kg] and the difference total - entered.
    pub case_mass_kg: f64,
    pub difference_kg: f64,
    /// |difference| within [`MASS_SUM_TOLERANCE_KG`].
    pub sum_ok: bool,
    /// Centre of gravity [m] and in % MAC; null if a position is unknown.
    pub cg_m: Option<[f64; 3]>,
    pub cg_mac_pct: Option<f64>,
    /// Entered centre of gravity of the case (a check) [% MAC] and the
    /// deviation derived - entered [% MAC].
    pub entered_cg_mac_pct: Option<f64>,
    pub cg_deviation_mac_pct: Option<f64>,
}

/// The mass breakdown with the derived fuselage structure.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct MassBreakdownReport {
    /// Entered empty mass [kg].
    pub empty_mass_kg: f64,
    /// Sum of the modelled empty parts (components, mass balances, empty
    /// items) [kg].
    pub modelled_empty_kg: f64,
    /// Derived fuselage structure = empty - modelled [kg].
    pub fuselage_structure_kg: f64,
    /// Its centre of gravity [m] (distribution along the outline).
    pub fuselage_structure_cg_m: Option<[f64; 3]>,
    /// Centre of gravity x the fuselage structure must have for the
    /// entered empty CG [m] (null without `empty_cg`); the distribution is
    /// weighted to it (stick model too).
    pub fuselage_structure_target_x_m: Option<f64>,
    /// The entered empty CG is reached (false: the ramp limit of the
    /// distribution stops short; the nearest reachable CG is used).
    pub empty_cg_reached: bool,
    /// Centre of gravity of the empty aircraft [m] and in % MAC.
    pub empty_cg_m: Option<[f64; 3]>,
    pub empty_cg_mac_pct: Option<f64>,
    /// Exterior finish per component (null without `finish`).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub finish: Option<FinishReport>,
    pub cases: Vec<MassCaseBreakdown>,
}

/// Global position of a mass item in flight (right-hand side for a
/// mirrored item); None if its point is unknown.
pub fn item_position(item: &MassItem, derived: &Derived) -> Option<[f64; 3]> {
    match (&item.at, &item.position) {
        (Some(name), position) => derived
            .points
            .get(name)
            .map(|p| [p.x_m, position.map_or(0.0, |q| q.y_m), p.z_m]),
        (None, Some(p)) => Some([p.x_m, p.y_m, p.z_m]),
        (None, None) => None,
    }
}

/// Inertia tensor of an item about its own centre of gravity for the
/// mass `mass_kg` (one side) [kg m^2], global axes, right-hand side.
/// An entered tensor scales with mass_kg / item.mass_kg (same radii of
/// gyration); a cuboid estimate uses I_xx = m (l_y^2 + l_z^2)/12 etc.
pub fn item_inertia(item: &MassItem, mass_kg: f64) -> [[f64; 3]; 3] {
    if let Some(t) = item.inertia_kg_m2 {
        let scale = if item.mass_kg > 0.0 {
            mass_kg / item.mass_kg
        } else {
            0.0
        };
        return [
            [t.xx * scale, t.xy * scale, t.xz * scale],
            [t.xy * scale, t.yy * scale, t.yz * scale],
            [t.xz * scale, t.yz * scale, t.zz * scale],
        ];
    }
    if let Some(b) = item.inertia_box {
        let k = mass_kg / CUBOID_INERTIA_DIVISOR;
        return [
            [k * (b.y_m * b.y_m + b.z_m * b.z_m), 0.0, 0.0],
            [0.0, k * (b.x_m * b.x_m + b.z_m * b.z_m), 0.0],
            [0.0, 0.0, k * (b.x_m * b.x_m + b.y_m * b.y_m)],
        ];
    }
    [[0.0; 3]; 3]
}

/// A single mass on the wing in the drawings.
#[derive(Clone, Debug, PartialEq)]
pub struct WingMassPoint {
    /// Label of the item; None: the fin at the wing tip with its rudder.
    pub label: Option<String>,
    /// Mass per side [kg].
    pub mass_kg: f64,
    /// Span station and global x of the centre of gravity [m].
    pub y_m: f64,
    pub x_m: f64,
}

/// The single masses of [`wing_items_per_side`] with their names.
pub fn wing_mass_points(
    project: &Project,
    derived: &Derived,
    mass_case: usize,
) -> Vec<WingMassPoint> {
    let fin = tip_fin_item(project, derived, mass_case).map(|fin| (None, fin));
    wing_items(project, mass_case)
        .into_iter()
        .filter_map(|(item, per_side)| {
            let p = item_position(item, derived)?;
            let label = item.label.as_ref().unwrap_or(&item.name).clone();
            Some((Some(label), (per_side, p[1].abs(), p[0])))
        })
        .chain(fin)
        .map(|(label, (mass_kg, y_m, x_m))| WingMassPoint {
            label,
            mass_kg,
            y_m,
            x_m,
        })
        .collect()
}

/// Mass items carried by the wing in a mass case, per side: (mass per
/// side [kg], |y| [m], global x [m]). Empty items with their mass,
/// payload/fuel items with their loading of the case; an item that is not
/// mirrored counts half on each side (the wing deck is symmetric). Items
/// without a known position are left out (reported by the checks). They
/// go into the BALL card of the wing deck (inertia relief at their
/// position, `build::wing_ballast`).
pub fn wing_items_per_side(
    project: &Project,
    derived: &Derived,
    mass_case: usize,
) -> Vec<(f64, f64, f64)> {
    wing_items(project, mass_case)
        .into_iter()
        .filter_map(|(item, per_side)| {
            let p = item_position(item, derived)?;
            Some((per_side, p[1].abs(), p[0]))
        })
        .chain(tip_fin_item(project, derived, mass_case))
        .collect()
}

/// Centre of gravity of one wing-tip fin with its rudder and balance:
/// (mass [kg], global position [m] on the right side); None without such
/// fins.
pub fn tip_fin_mass_point(
    project: &Project,
    derived: &Derived,
    mass_case: usize,
) -> Option<(f64, [f64; 3])> {
    let (fin, _) = project.components.wing_tip_fins()?;
    let geometry = derived.vertical_tail.as_ref()?;
    let total = 0.5 * fin_mass_kg(project, derived, mass_case);
    if total <= 0.0 {
        return None;
    }
    let mut parts = Vec::new();
    for cs in &fin.control_surfaces {
        let (surface, balance) = fin_surface_positions(fin, geometry, cs);
        parts.extend(cs.mass.map(|m| m.mass_kg).zip(surface));
        parts.extend(cs.mass_balance.map(|m| m.mass_kg).zip(balance));
    }
    let rest = total - parts.iter().map(|p| p.0).sum::<f64>();
    parts.push((
        rest,
        geometry.global_point(
            fin,
            geometry.mac_height_m,
            super::derive::VERTICAL_TAIL_MASS_CENTER_CHORD_FRACTION,
        ),
    ));
    let mut cg = [0.0; 3];
    for (mass, p) in &parts {
        for k in 0..3 {
            cg[k] += mass * p[k] / total;
        }
    }
    Some((total, cg))
}

/// The wing-tip fin as a wing item at the tip (mass [kg], y [m], global x
/// [m]): its inertia n g m acts there through the BALL card. The offset of
/// its centre of gravity outboard of the tip is a moment of the tip loads
/// ([`super::tip_fins`]).
fn tip_fin_item(project: &Project, derived: &Derived, mass_case: usize) -> Option<(f64, f64, f64)> {
    let (mass, cg) = tip_fin_mass_point(project, derived, mass_case)?;
    Some((mass, derived.wing.half_span_m, cg[0]))
}

/// The wing items of a mass case with their mass per side [kg] (> 0).
fn wing_items(project: &Project, mass_case: usize) -> Vec<(&MassItem, f64)> {
    let (Some(breakdown), Some(case)) =
        (&project.mass_breakdown, project.mass_cases.get(mass_case))
    else {
        return Vec::new();
    };
    breakdown
        .items
        .iter()
        .filter(|i| i.attached_to == MassAttachment::Wing)
        .filter_map(|item| {
            let mass = match item.category {
                MassCategory::Empty => item.mass_kg,
                _ => *case.loading_kg.get(&item.name)?,
            };
            let per_side = if item.mirrored { mass } else { 0.5 * mass };
            (per_side > 0.0).then_some((item, per_side))
        })
        .collect()
}

/// The wing items on the ground (landing gear extended), per side: the
/// items without an `extended_position` as (mass [kg], |y| [m], global x
/// [m]) like [`wing_items_per_side`] (the BALL of the ground cases), and
/// the main-gear items, those with an `extended_position`, as (mass [kg],
/// extended global [x, |y|, z] [m]).
#[allow(clippy::type_complexity)]
pub fn wing_items_on_ground(
    project: &Project,
    derived: &Derived,
    mass_case: usize,
) -> (Vec<(f64, f64, f64)>, Vec<(f64, [f64; 3])>) {
    let mut retained = Vec::new();
    let mut gear = Vec::new();
    for (item, per_side) in wing_items(project, mass_case) {
        if let Some(p) = item.extended_position {
            gear.push((per_side, [p.x_m, p.y_m.abs(), p.z_m]));
        } else if let Some(p) = item_position(item, derived) {
            retained.push((per_side, p[1].abs(), p[0]));
        }
    }
    retained.extend(tip_fin_item(project, derived, mass_case));
    (retained, gear)
}

/// Mass of the vertical tail in a mass case [kg] (both fins of a wing-tip
/// pair): the rows of the mass
/// breakdown carried by the vertical tail (structure or items, rudder,
/// mass balances); without a breakdown the component mass (with its
/// control surfaces) plus their mass balances; zero if neither is known.
/// It relieves the fin deck (lateral acceleration F/M of the aircraft).
pub fn fin_mass_kg(project: &Project, derived: &Derived, mass_case: usize) -> f64 {
    if let Some(case) = derived
        .mass_breakdown
        .as_ref()
        .and_then(|b| b.cases.get(mass_case))
    {
        return case
            .rows
            .iter()
            .filter(|r| r.attached_to == "vertical_tail")
            .map(|r| r.mass_kg)
            .sum();
    }
    project
        .components
        .vertical_tail
        .as_ref()
        .map_or(0.0, |fin| {
            fin.count() as f64
                * (fin.mass_kg.unwrap_or(0.0)
                    + fin
                        .control_surfaces
                        .iter()
                        .filter_map(|c| c.mass_balance.map(|b| b.mass_kg))
                        .sum::<f64>())
        })
}

/// Mass of the horizontal surface (or V-tail) with everything on it [kg],
/// both sides: the empty rows of the mass breakdown attached to it
/// (structure, control surfaces, mass balances, items); without a breakdown
/// the component mass (with its control surfaces) plus the mass balances.
/// The inertia n g m of the tail deck and of the tail loads on the fuselage.
pub fn horizontal_tail_mass_kg(project: &Project, derived: &Derived) -> f64 {
    // the empty rows are the same in every mass case
    if let Some(case) = derived
        .mass_breakdown
        .as_ref()
        .and_then(|b| b.cases.first())
    {
        return case
            .rows
            .iter()
            .filter(|r| r.attached_to == "horizontal_tail" && r.category == MassCategory::Empty)
            .map(|r| r.mass_kg)
            .sum();
    }
    project
        .components
        .horizontal_tail
        .as_ref()
        .map_or(0.0, |tail| {
            tail.mass_kg
                + tail
                    .control_surfaces
                    .iter()
                    .filter_map(|c| c.mass_balance.map(|b| 2.0 * b.mass_kg))
                    .sum::<f64>()
        })
}

/// Mirror image of an inertia tensor in the plane y = 0 (I_xy, I_yz
/// change sign).
pub fn mirror_inertia(t: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut m = t;
    m[0][1] = -t[0][1];
    m[1][0] = -t[1][0];
    m[1][2] = -t[1][2];
    m[2][1] = -t[2][1];
    m
}

/// Pieces of a control surface (one side, `side` = +1 right, -1 left):
/// mass along the span in proportion to the surface chord, centre of
/// gravity `cg_chord_fraction` behind the hinge line in the chord plane;
/// pieces of at most one stick-model element length.
pub fn control_surface_pieces(
    cs: &ControlSurface,
    geometry: &SurfaceGeometry,
    side: f64,
) -> Vec<(f64, [f64; 3])> {
    let Some(mass) = cs.mass else {
        return Vec::new();
    };
    let ys = super::modes::grid(cs.y_start_m, cs.y_end_m, &[]);
    let ratio = |y: f64| cs.chord_ratio(y, geometry.chord_at(y).0);
    let chord_of = |y: f64| geometry.chord_at(y).0 * ratio(y);
    let total: f64 = ys
        .windows(2)
        .map(|w| 0.5 * (chord_of(w[0]) + chord_of(w[1])) * (w[1] - w[0]))
        .sum();
    if total <= 0.0 {
        return Vec::new();
    }
    ys.windows(2)
        .map(|w| {
            let y = 0.5 * (w[0] + w[1]);
            let piece =
                mass.mass_kg * 0.5 * (chord_of(w[0]) + chord_of(w[1])) * (w[1] - w[0]) / total;
            let fraction = 1.0 - ratio(y) + mass.cg_chord_fraction * ratio(y);
            let mut at = geometry.global_point(y, fraction, 0.0);
            at[1] *= side;
            (piece, at)
        })
        .collect()
}

/// Position of the mass balance of a control surface (one side).
pub fn mass_balance_position(
    cs: &ControlSurface,
    balance: &MassBalance,
    geometry: &SurfaceGeometry,
    side: f64,
) -> [f64; 3] {
    let (chord, _) = geometry.chord_at(balance.y_m);
    let hinge_fraction = cs.hinge_fraction(balance.y_m, chord);
    let fraction = if chord > 0.0 {
        hinge_fraction - balance.ahead_of_hinge_m / chord
    } else {
        hinge_fraction
    };
    let mut at = geometry.global_point(balance.y_m, fraction, 0.0);
    at[1] *= side;
    at
}

/// Centre of gravity of a vertical-tail control surface (mid height,
/// `cg_chord_fraction` behind the hinge line) and of its mass balance.
pub fn fin_surface_positions(
    fin: &VerticalTail,
    geometry: &super::derive::VerticalTailGeometry,
    cs: &ControlSurface,
) -> (Option<[f64; 3]>, Option<[f64; 3]>) {
    let surface = cs.mass.map(|mass| {
        let mid = 0.5 * (cs.y_start_m + cs.y_end_m);
        let ratio = cs.chord_ratio(mid, fin.chord_at(mid).0);
        geometry.global_point(fin, mid, 1.0 - ratio + mass.cg_chord_fraction * ratio)
    });
    let balance = cs.mass_balance.map(|balance| {
        let (chord, _) = fin.chord_at(balance.y_m);
        let hinge = cs.hinge_fraction(balance.y_m, chord);
        let fraction = if chord > 0.0 {
            hinge - balance.ahead_of_hinge_m / chord
        } else {
            hinge
        };
        geometry.global_point(fin, balance.y_m, fraction)
    });
    (surface, balance)
}

/// Fuselage section at x for the distributed structure: perimeter of the
/// elliptic section (Ramanujan) [m], squared half axes a^2 + b^2 [m^2]
/// and z of the stick-model beam (middle of the side outline) [m].
pub fn fuselage_section(fuselage: &Fuselage, x: f64) -> (f64, f64, f64) {
    let a = fuselage.half_width_at(x).unwrap_or(0.0).max(0.0);
    let h = fuselage.height_at(x);
    let b = h.map_or(0.0, |h| 0.5 * (h.upper_m + h.lower_m)).max(0.0);
    let z = h.map_or(0.0, |h| h.axis_z_m + 0.5 * (h.upper_m - h.lower_m));
    let perimeter =
        std::f64::consts::PI * (3.0 * (a + b) - ((3.0 * a + b) * (a + 3.0 * b)).max(0.0).sqrt());
    (perimeter.max(0.0), a * a + b * b, z)
}

/// Points of a fine integration grid from `start` to `end`.
fn fine_grid(start: f64, end: f64) -> Vec<f64> {
    let n = (((end - start) / INTEGRATION_STEP_M).ceil() as usize).max(1);
    (0..=n)
        .map(|k| start + (end - start) * k as f64 / n as f64)
        .collect()
}

/// Mass-weighted centre of a line density w(s) at the points p(s)
/// (trapezoidal); None for zero weight.
fn weighted_centre(samples: &[(f64, [f64; 3])], s: &[f64]) -> Option<[f64; 3]> {
    let mut total = 0.0;
    let mut moment = [0.0; 3];
    for k in 0..samples.len().saturating_sub(1) {
        let ds = s[k + 1] - s[k];
        for (w, p) in [samples[k], samples[k + 1]] {
            total += 0.5 * w * ds;
            for d in 0..3 {
                moment[d] += 0.5 * w * ds * p[d];
            }
        }
    }
    (total > 0.0).then(|| moment.map(|m| m / total))
}

/// Centre of gravity of the structure of a lifting surface (right half;
/// the pair has y = 0): mass proportional to chord^2 along the span at
/// `mass_cg_chord_fraction` of the chord in the chord plane.
fn surface_structure_cg(surface: &LiftingSurface, geometry: &SurfaceGeometry) -> Option<[f64; 3]> {
    let fraction = surface
        .mass_cg_chord_fraction
        .unwrap_or(DEFAULT_STRUCTURE_CG_CHORD_FRACTION);
    let ys = fine_grid(0.0, geometry.half_span_m);
    let samples: Vec<(f64, [f64; 3])> = ys
        .iter()
        .map(|&y| {
            let c = geometry.chord_at(y).0;
            (c * c, geometry.global_point(y, fraction, 0.0))
        })
        .collect();
    weighted_centre(&samples, &ys).map(|p| [p[0], 0.0, p[2]])
}

/// Centre of gravity of the wing tank fuel (pair, y = 0): the BALL
/// distribution at the chord fractions of the tanks in the chord plane.
pub fn wing_fuel_cg(
    project: &Project,
    geometry: &SurfaceGeometry,
    fuel_kg: f64,
) -> Option<[f64; 3]> {
    let mut mass = 0.0;
    let mut moment = [0.0; 3];
    for tank in super::fuel::load(project, geometry, fuel_kg, true) {
        let (y0, y1) = (tank.y_start_m(), tank.y_end_m());
        let ys = fine_grid(y0, y1);
        let samples: Vec<(f64, [f64; 3])> = ys
            .iter()
            .filter_map(|&y| tank.at(y.clamp(y0, y1)))
            .zip(&ys)
            .map(|((mass, fraction), &y)| (mass, geometry.global_point(y, fraction, 0.0)))
            .collect();
        let centre = weighted_centre(&samples, &ys)?;
        let tank_kg = tank.mass_kg();
        mass += tank_kg;
        for (sum, x) in moment.iter_mut().zip(centre) {
            *sum += tank_kg * x;
        }
    }
    (mass > 0.0).then(|| [moment[0] / mass, 0.0, moment[2] / mass])
}

/// How the x range of the distributed fuselage structure is bounded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StructureBound {
    /// No firewall frame and no entered compartment: the whole length.
    Whole,
    /// Engine ahead of the firewall (tractor): from the most forward
    /// frame with purpose `firewall` to the tail.
    FromFirewall,
    /// Engine aft of the firewall (pusher): from the nose to the most aft
    /// frame with purpose `firewall`.
    ToFirewall,
    /// Outside the entered `components.fuselage.engine_compartment`.
    Entered,
}

/// The x range of the distributed fuselage structure: the outline
/// without the engine compartment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StructureRange {
    /// Start x [m].
    pub start_m: f64,
    /// End x [m].
    pub end_m: f64,
    /// How the range is bounded.
    pub bound: StructureBound,
}

impl StructureBound {
    /// Short German description of the extent ("ab dem Brandschott").
    pub fn extent(self) -> &'static str {
        match self {
            Self::Whole => "über die ganze Länge",
            Self::FromFirewall => "ab dem Brandschott",
            Self::ToFirewall => "bis zum Brandschott",
            Self::Entered => "außerhalb des Triebwerksraums",
        }
    }
}

impl StructureRange {
    /// German description of the range for notes; `start`, `end` the x
    /// printed for the bounds (e.g. the nearest model nodes) [m].
    pub fn describe(&self, start: f64, end: f64) -> String {
        match self.bound {
            StructureBound::Whole => {
                "über die ganze Länge (kein Spant mit purpose firewall)".to_string()
            }
            StructureBound::FromFirewall => format!("ab dem Brandschott (x = {start:.3} m)"),
            StructureBound::ToFirewall => {
                format!("bis zum Brandschott (x = {end:.3} m, Triebwerk dahinter: Druckpropeller)")
            }
            StructureBound::Entered => format!(
                "außerhalb des eingegebenen Triebwerksraums (Struktur x = {start:.3} … {end:.3} m)"
            ),
        }
    }
}

/// Tolerance for an entered engine compartment to reach an end of the
/// fuselage outline [m].
pub const ENGINE_COMPARTMENT_END_TOLERANCE_M: f64 = 0.01;

/// x of the engine centre of gravity [m]: the mass item named by
/// `load_cases.regulation.engine.mass` (its `position`, or the entered
/// reference point of `at`). None without one or with engines on the wing.
pub fn engine_cg_x_m(project: &Project) -> Option<f64> {
    let name = &project
        .load_cases
        .regulation
        .as_ref()?
        .engine
        .as_ref()?
        .mass;
    let item = project
        .mass_breakdown
        .as_ref()?
        .items
        .iter()
        .find(|i| &i.name == name && i.attached_to != MassAttachment::Wing)?;
    match (&item.at, &item.position) {
        (Some(point), _) => project
            .reference_points
            .iter()
            .find(|p| &p.name == point)
            .map(|p| p.x_m),
        (None, Some(p)) => Some(p.x_m),
        (None, None) => None,
    }
}

/// The x range of the distributed fuselage structure: the outline
/// without the engine compartment. The compartment is the entered
/// `engine_compartment` (the structure on the side of it that does not
/// reach an end of the outline; one that reaches none keeps the longer
/// side), else the region between the firewall and the fuselage end on
/// the side of the engine (`engine_x`, the engine CG: aft of the most aft
/// frame with purpose `firewall` a pusher, the compartment from there to
/// the tail; otherwise, also without an engine, a tractor, the
/// compartment from the nose to the most forward firewall). Without a
/// firewall and an entered compartment the whole length. None without an
/// outline.
pub fn fuselage_structure_range_m(
    fuselage: &Fuselage,
    engine_x: Option<f64>,
) -> Option<StructureRange> {
    let (nose, tail) = fuselage.x_range_m()?;
    if let Some(c) = fuselage.engine_compartment {
        let (a, b) = (c.x_start_m.clamp(nose, tail), c.x_end_m.clamp(nose, tail));
        let at_nose = a <= nose + ENGINE_COMPARTMENT_END_TOLERANCE_M;
        let at_tail = b >= tail - ENGINE_COMPARTMENT_END_TOLERANCE_M;
        let (start_m, end_m) = if at_nose || (!at_tail && tail - b >= a - nose) {
            (b, tail)
        } else {
            (nose, a)
        };
        return Some(StructureRange {
            start_m,
            end_m,
            bound: StructureBound::Entered,
        });
    }
    let firewalls = fuselage
        .frames
        .iter()
        .filter(|f| f.purpose == FramePurpose::Firewall)
        .map(|f| f.x_m.clamp(nose, tail));
    let forward = firewalls.clone().min_by(f64::total_cmp);
    let aft = firewalls.max_by(f64::total_cmp);
    Some(match (forward, aft) {
        (Some(_), Some(x)) if engine_x.is_some_and(|e| e > x) => StructureRange {
            start_m: nose,
            end_m: x,
            bound: StructureBound::ToFirewall,
        },
        (Some(x), _) => StructureRange {
            start_m: x,
            end_m: tail,
            bound: StructureBound::FromFirewall,
        },
        _ => StructureRange {
            start_m: nose,
            end_m: tail,
            bound: StructureBound::Whole,
        },
    })
}

/// [`fuselage_structure_range_m`] of the project's fuselage with the
/// engine CG of [`engine_cg_x_m`]. None without a fuselage outline.
pub fn fuselage_structure_range(project: &Project) -> Option<StructureRange> {
    fuselage_structure_range_m(
        project.components.fuselage.as_ref()?,
        engine_cg_x_m(project),
    )
}

/// Distribution of the fuselage structure along the outline outside the
/// engine compartment ([`fuselage_structure_range_m`]): the nodes x of
/// the integration grid [m], the weights (section perimeter, thin shell;
/// with a target x the linear ramp of [`fuselage_weights`] to it) and z of
/// the stick-model beam line [m].
#[allow(clippy::type_complexity)]
fn fuselage_structure_weights(
    fuselage: &Fuselage,
    range: &StructureRange,
    target_x: Option<f64>,
) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    let xs = fine_grid(range.start_m, range.end_m);
    let sections: Vec<(f64, f64)> = xs
        .iter()
        .map(|&x| {
            let (perimeter, _, z) = fuselage_section(fuselage, x);
            (perimeter, z)
        })
        .collect();
    let perimeter: Vec<f64> = sections.iter().map(|s| s.0).collect();
    let weights = match target_x {
        Some(x) => fuselage_weights(&xs, &perimeter, x),
        None => perimeter,
    };
    let z = sections.iter().map(|s| s.1).collect();
    (xs, weights, z)
}

/// Centre of gravity of the distributed fuselage structure: mass
/// proportional to the section perimeter (thin shell) along the outline
/// outside the engine compartment ([`fuselage_structure_range`]), on the
/// stick-model beam line; with a target x weighted by the linear ramp of
/// [`fuselage_weights`] to it. None without a fuselage outline.
pub fn fuselage_structure_cg(project: &Project, target_x: Option<f64>) -> Option<[f64; 3]> {
    let fuselage = project.components.fuselage.as_ref()?;
    let range = fuselage_structure_range(project)?;
    let (xs, weights, z) = fuselage_structure_weights(fuselage, &range, target_x);
    let samples: Vec<(f64, [f64; 3])> = xs
        .iter()
        .zip(&weights)
        .zip(&z)
        .map(|((&x, &w), &z)| (w, [x, 0.0, z]))
        .collect();
    weighted_centre(&samples, &xs)
}

/// Mass per length of the distributed fuselage structure `mass_kg` at the
/// nodes of the integration grid, (x [m], m' [kg/m]), piecewise linear:
/// the distribution of [`fuselage_structure_cg`] scaled so that its
/// trapezoidal integral is `mass_kg`. Empty without an outline or weight.
pub fn fuselage_structure_line_mass(
    project: &Project,
    mass_kg: f64,
    target_x: Option<f64>,
) -> Vec<(f64, f64)> {
    let (Some(fuselage), Some(range)) = (
        project.components.fuselage.as_ref(),
        fuselage_structure_range(project),
    ) else {
        return Vec::new();
    };
    let (xs, weights, _) = fuselage_structure_weights(fuselage, &range, target_x);
    let integral: f64 = xs
        .windows(2)
        .zip(weights.windows(2))
        .map(|(x, w)| 0.5 * (w[0] + w[1]) * (x[1] - x[0]))
        .sum();
    if integral <= 0.0 {
        return Vec::new();
    }
    xs.into_iter()
        .zip(weights)
        .map(|(x, w)| (x, mass_kg * w / integral))
        .collect()
}

/// Contour length of a lifting surface per chord without a `profile`
/// step [-]: both sides of a flat plate, 2 — a lower bound (airfoils of
/// 12 … 15 % thickness have about 2.03 … 2.05).
pub const FLAT_PLATE_PERIMETER_PER_CHORD: f64 = 2.0;

/// Percent per unit of the profile coordinates (x, y in % chord).
const PROFILE_PERCENT: f64 = 100.0;

/// Contour length of an airfoil per chord [-] (closed polygon of the
/// points); None without a contour.
pub fn profile_perimeter_per_chord(points: &[ProfilePoint]) -> Option<f64> {
    let n = points.len();
    (n > 2).then(|| {
        (0..n)
            .map(|i| {
                let (a, b) = (points[i], points[(i + 1) % n]);
                (b.x_pct - a.x_pct).hypot(b.y_pct - a.y_pct)
            })
            .sum::<f64>()
            / PROFILE_PERCENT
    })
}

/// Wetted area of the fuselage that carries the finish [m^2]: the
/// perimeter of the elliptic section integrated along the outline outside
/// the engine compartment (the shell of [`fuselage_structure_cg`]; the
/// cowling belongs to the engine group). None without an outline.
pub fn fuselage_finish_area_m2(project: &Project) -> Option<f64> {
    let fuselage = project.components.fuselage.as_ref()?;
    let range = fuselage_structure_range(project)?;
    let (xs, perimeter, _) = fuselage_structure_weights(fuselage, &range, None);
    Some(
        xs.windows(2)
            .zip(perimeter.windows(2))
            .map(|(x, p)| 0.5 * (p[0] + p[1]) * (x[1] - x[0]))
            .sum(),
    )
}

/// The exterior finish per component (None without `finish`): wetted
/// area = contour length per chord (profile step, else
/// [`FLAT_PLATE_PERIMETER_PER_CHORD`]) times the planform area for wing and
/// tails, [`fuselage_finish_area_m2`] for the fuselage.
pub fn finish_report(project: &Project, derived: &Derived) -> Option<FinishReport> {
    let finish = project.mass_breakdown.as_ref()?.finish.as_ref()?;
    // contour at the root
    let ratio = |surface: &dyn HasSections| {
        airfoils::profile_at(project, surface, 0.0)
            .and_then(|points| profile_perimeter_per_chord(&points))
            .unwrap_or(FLAT_PLATE_PERIMETER_PER_CHORD)
    };
    let mut areas: Vec<(MassAttachment, f64)> = vec![(
        MassAttachment::Wing,
        ratio(&project.components.wing) * derived.wing.area_m2,
    )];
    if let (Some(tail), Some(geometry)) = (
        &project.components.horizontal_tail,
        &derived.horizontal_tail,
    ) {
        areas.push((
            MassAttachment::HorizontalTail,
            ratio(tail) * geometry.area_m2,
        ));
    }
    if let (Some(fin), Some(geometry)) = (&project.components.vertical_tail, &derived.vertical_tail)
    {
        areas.push((
            MassAttachment::VerticalTail,
            ratio(fin) * geometry.area_m2 * fin.count() as f64,
        ));
    }
    if let Some(area) = fuselage_finish_area_m2(project) {
        areas.push((MassAttachment::Fuselage, area));
    }
    let components: Vec<FinishComponentReport> = areas
        .into_iter()
        .filter(|&(component, _)| finish.areal_mass_on(component) > 0.0)
        .map(|(component, area_m2)| FinishComponentReport {
            component: attachment_key(component).into(),
            area_m2,
            mass_kg: finish.areal_mass_on(component) * area_m2,
            in_component_mass: component != MassAttachment::Fuselage,
        })
        .collect();
    Some(FinishReport {
        areal_mass_kg_per_m2: finish.areal_mass_kg_per_m2,
        total_kg: components.iter().map(|c| c.mass_kg).sum(),
        components,
    })
}

/// Row of the fuselage finish (None without one): mass of the report,
/// centre of gravity of the unweighted shell distribution.
fn fuselage_finish_row(project: &Project, report: &FinishReport) -> Option<MassRow> {
    let finish = project.mass_breakdown.as_ref()?.finish.as_ref()?;
    let range = fuselage_structure_range(project)?;
    let part = report
        .components
        .iter()
        .find(|c| c.component == attachment_key(MassAttachment::Fuselage))?;
    Some(MassRow {
        name: FUSELAGE_FINISH_ROW.into(),
        label: format!(
            "Rumpf: {} (nichttragend)",
            finish.label.as_deref().unwrap_or("Lackierung")
        ),
        kind: MassRowKind::Finish,
        category: MassCategory::Empty,
        attached_to: "fuselage".into(),
        mass_kg: part.mass_kg,
        count: 1,
        cg_m: fuselage_structure_cg(project, None),
        note: Some(format!(
            "{:.3} kg/m² × {:.2} m² benetzte Fläche {}, längs ∝ Umfang",
            report.areal_mass_kg_per_m2,
            part.area_m2,
            range.bound.extent()
        )),
    })
}

/// Name of the row of the fuselage finish.
pub const FUSELAGE_FINISH_ROW: &str = "fuselage_finish";

/// Suffix of the row name of the sill longerons of a cutout
/// (`<cutout>_sill_longerons`).
pub const SILL_LONGERON_ROW_SUFFIX: &str = "_sill_longerons";

/// Areal mass of a stack [kg/m^2] (ply thickness [mm] times density
/// [g/cm^3]); None if a reference is unknown or a thickness is a
/// distribution.
pub fn stack_areal_mass_kg_per_m2(laminates: &Laminates, stack: &Stack) -> Option<f64> {
    let laminas = super::layup::stack_laminas(laminates, stack, &[], 0.0)?;
    Some(laminas.iter().map(|(l, rho)| l.thickness_mm * rho).sum())
}

/// A piece of the sill longerons of a cutout: the part of their x range
/// in one structure range (or explicit segment), with the stack of that
/// range's zone.
#[derive(Clone, Debug, PartialEq)]
pub struct SillPiece {
    /// Name of the cutout.
    pub cutout: String,
    pub x_start_m: f64,
    pub x_end_m: f64,
    /// Mass of both caps with their profile elements [kg].
    pub mass_kg: f64,
    /// Half fuselage width at the middle of the piece [m] (|y| of a cap).
    pub y_m: f64,
    /// z of the cap centre [m] (the sill minus half the cap height).
    pub z_m: f64,
    /// Cap height [m].
    pub width_m: f64,
    /// Stack of the zone.
    pub stack: String,
}

/// The sill longeron pieces of all cutouts (ranges without the zone or
/// with an unknown stack are left out; the build reports them).
pub fn sill_longeron_pieces(project: &Project) -> Vec<SillPiece> {
    let (Some(fuselage), Some(laminates)) = (
        project.components.fuselage.as_ref(),
        project.laminates.as_ref(),
    ) else {
        return Vec::new();
    };
    // (x range, zones) of the structure ranges, else of the explicit segments
    let spans: Vec<(f64, f64, &[LayupZone])> = match &fuselage.structure {
        Some(structure) => structure
            .ranges
            .iter()
            .map(|r| (r.x_start_m, r.x_end_m, r.layup_zones.as_slice()))
            .collect(),
        None => fuselage
            .segments
            .iter()
            .map(|s| (s.x_start_m, s.x_end_m, s.layup_zones.as_slice()))
            .collect(),
    };
    let mut pieces = Vec::new();
    for cutout in &fuselage.cutouts {
        let Some(sill) = &cutout.sill_longeron else {
            continue;
        };
        for &(start, end, zones) in &spans {
            let (lo, hi) = (start.max(sill.x_start_m), end.min(sill.x_end_m));
            if hi <= lo {
                continue;
            }
            let Some(zone) = zones.iter().find(|z| z.name == sill.zone) else {
                continue;
            };
            let Some(areal) = super::layup::stack(laminates, &zone.stack)
                .and_then(|stack| stack_areal_mass_kg_per_m2(laminates, stack))
            else {
                continue;
            };
            // the profile's flanges, legs and crown (the cap run counts
            // once: the wall under it is the cap's stack)
            let areal = areal
                * super::layup::sill_profile_factors(project, &zone.name, &zone.stack)
                    .map_or(1.0, |f| f.mass);
            let mid = 0.5 * (lo + hi);
            pieces.push(SillPiece {
                cutout: cutout.name.clone(),
                x_start_m: lo,
                x_end_m: hi,
                mass_kg: 2.0 * areal * sill.width_m * (hi - lo),
                y_m: fuselage.half_width_at(mid).unwrap_or(0.0),
                z_m: cutout.z_above_m - 0.5 * sill.width_m,
                width_m: sill.width_m,
                stack: zone.stack.clone(),
            });
        }
    }
    pieces
}

/// Mass per length of the sill longerons of a cutout (x [m], m' [kg/m]):
/// constant per piece.
pub fn sill_longeron_line_mass(pieces: &[SillPiece], cutout: &str) -> Vec<(f64, f64)> {
    pieces
        .iter()
        .filter(|p| p.cutout == cutout)
        .flat_map(|p| {
            let q = p.mass_kg / (p.x_end_m - p.x_start_m);
            [(p.x_start_m, q), (p.x_end_m, q)]
        })
        .collect()
}

/// Rows of the sill longerons, one per cutout with longerons.
fn sill_longeron_rows(project: &Project) -> Vec<MassRow> {
    let pieces = sill_longeron_pieces(project);
    let Some(fuselage) = project.components.fuselage.as_ref() else {
        return Vec::new();
    };
    fuselage
        .cutouts
        .iter()
        .filter_map(|cutout| {
            let own: Vec<&SillPiece> = pieces.iter().filter(|p| p.cutout == cutout.name).collect();
            let mass: f64 = own.iter().map(|p| p.mass_kg).sum();
            if own.is_empty() || mass <= 0.0 {
                return None;
            }
            let moment = |f: &dyn Fn(&SillPiece) -> f64| {
                own.iter().map(|p| p.mass_kg * f(p)).sum::<f64>() / mass
            };
            let sill = cutout.sill_longeron.as_ref()?;
            let stacks: Vec<&str> = own.iter().map(|p| p.stack.as_str()).collect();
            Some(MassRow {
                name: format!("{}{SILL_LONGERON_ROW_SUFFIX}", cutout.name),
                label: format!("Rumpf: Brüstungsgurte {} (2×)", cutout.name),
                kind: MassRowKind::SillLongeron,
                category: MassCategory::Empty,
                attached_to: "fuselage".into(),
                mass_kg: mass,
                count: 2,
                cg_m: Some([
                    moment(&|p| 0.5 * (p.x_start_m + p.x_end_m)),
                    0.0,
                    moment(&|p| p.z_m),
                ]),
                note: Some(format!(
                    "Zone {}, Lagenaufbau {}: 2 × {:.3} m hoch, x = {:.3} … {:.3} m{}",
                    sill.zone,
                    stacks.join(" / "),
                    sill.width_m,
                    sill.x_start_m,
                    sill.x_end_m,
                    project
                        .sill_profile(sill)
                        .map(|p| p.outside_widths_m(sill.width_m))
                        .filter(|w| !w.is_empty())
                        .map_or(String::new(), |w| format!(
                            ", mit Profilelementen {} m",
                            w.iter()
                                .map(|b| format!("{b:.3}"))
                                .collect::<Vec<_>>()
                                .join(" + ")
                        ))
                )),
            })
        })
        .collect()
}

/// Combine rows to mass and centre of gravity (None if a row with mass
/// has no position).
fn combine(rows: &[MassRow]) -> (f64, Option<[f64; 3]>) {
    let mass: f64 = rows.iter().map(|r| r.mass_kg).sum();
    let mut moment = [0.0; 3];
    for row in rows.iter().filter(|r| r.mass_kg != 0.0) {
        let Some(p) = row.cg_m else {
            return (mass, None);
        };
        for d in 0..3 {
            moment[d] += row.mass_kg * p[d];
        }
    }
    (mass, (mass > 0.0).then(|| moment.map(|m| m / mass)))
}

/// Mass of the vertical-tail control surfaces that the vertical-tail items
/// include [kg]: zero without such an item, and zero if the vertical tail
/// has a component mass (`mass_kg`, which contains its control surfaces).
pub fn fin_surfaces_in_items_kg(project: &Project, breakdown: &MassBreakdown) -> f64 {
    if project
        .components
        .vertical_tail
        .as_ref()
        .is_some_and(|fin| fin.mass_kg.is_some())
    {
        return 0.0;
    }
    let has_fin_item = breakdown.items.iter().any(|i| {
        i.category == MassCategory::Empty && i.attached_to == MassAttachment::VerticalTail
    });
    if !has_fin_item {
        return 0.0;
    }
    project
        .components
        .vertical_tail
        .as_ref()
        .map_or(0.0, |fin| {
            fin.control_surfaces
                .iter()
                .filter_map(|c| c.mass.map(|m| m.mass_kg))
                .sum()
        })
}

/// The pieces of the empty mass except the fuselage structure, as rows.
fn empty_rows(project: &Project, derived: &Derived, breakdown: &MassBreakdown) -> Vec<MassRow> {
    let mut rows = Vec::new();
    let surfaces = [
        (
            "wing",
            "Flügel",
            Some(&project.components.wing),
            Some(&derived.wing),
        ),
        (
            "horizontal_tail",
            project.horizontal_surface_role().label(),
            project.components.horizontal_tail.as_ref(),
            derived.horizontal_tail.as_ref(),
        ),
    ];
    for (key, label, surface, geometry) in surfaces {
        let (Some(surface), Some(geometry)) = (surface, geometry) else {
            continue;
        };
        let cs_kg: f64 = 2.0
            * surface
                .control_surfaces
                .iter()
                .filter_map(|c| c.mass.map(|m| m.mass_kg))
                .sum::<f64>();
        rows.push(MassRow {
            name: key.into(),
            label: format!("{label}: Struktur (ohne Ruder)"),
            kind: MassRowKind::Structure,
            category: MassCategory::Empty,
            attached_to: key.into(),
            mass_kg: surface.mass_kg - cs_kg,
            count: 2,
            cg_m: surface_structure_cg(surface, geometry),
            note: Some(format!(
                "Bauteilmasse {:.1} kg; Schwerpunkt bei {:.0} % Tiefe, längs ∝ Tiefe²",
                surface.mass_kg,
                surface
                    .mass_cg_chord_fraction
                    .unwrap_or(DEFAULT_STRUCTURE_CG_CHORD_FRACTION)
                    * PERCENT_PER_UNIT
            )),
        });
        for cs in &surface.control_surfaces {
            let pieces: Vec<(f64, [f64; 3])> = [1.0, -1.0]
                .iter()
                .flat_map(|&side| control_surface_pieces(cs, geometry, side))
                .collect();
            let mass: f64 = pieces.iter().map(|p| p.0).sum();
            if mass > 0.0 {
                let cg = pieces.iter().fold([0.0; 3], |acc, (m, p)| {
                    [acc[0] + m * p[0], 0.0, acc[2] + m * p[2]]
                });
                rows.push(MassRow {
                    name: cs.name.clone(),
                    label: format!(
                        "{label}: {} (in der Bauteilmasse)",
                        cs.label.as_deref().unwrap_or(&cs.name)
                    ),
                    kind: MassRowKind::ControlSurface,
                    category: MassCategory::Empty,
                    attached_to: key.into(),
                    mass_kg: mass,
                    count: 2,
                    cg_m: Some([cg[0] / mass, 0.0, cg[2] / mass]),
                    note: None,
                });
            }
            if let Some(balance) = &cs.mass_balance {
                let p = mass_balance_position(cs, balance, geometry, 1.0);
                rows.push(MassRow {
                    name: format!("{}_mass_balance", cs.name),
                    label: format!(
                        "{label}: Massenausgleich {}",
                        cs.label.as_deref().unwrap_or(&cs.name)
                    ),
                    kind: MassRowKind::MassBalance,
                    category: MassCategory::Empty,
                    attached_to: key.into(),
                    mass_kg: 2.0 * balance.mass_kg,
                    count: 2,
                    cg_m: Some([p[0], 0.0, p[2]]),
                    note: None,
                });
            }
        }
    }
    // vertical-tail component mass (with its control surfaces): the
    // structure row without them at the assumed fin centre of gravity
    if let (Some(fin), Some(geometry)) = (
        project.components.vertical_tail.as_ref(),
        derived.vertical_tail.as_ref(),
    ) {
        if let Some(fin_kg) = fin.mass_kg {
            let cs_kg: f64 = fin
                .control_surfaces
                .iter()
                .filter_map(|c| c.mass.map(|m| m.mass_kg))
                .sum();
            rows.push(MassRow {
                name: "vertical_tail".into(),
                label: "Seitenleitwerk: Struktur (ohne Ruder)".into(),
                kind: MassRowKind::Structure,
                category: MassCategory::Empty,
                attached_to: "vertical_tail".into(),
                mass_kg: (fin_kg - cs_kg) * fin.count() as f64,
                count: fin.count(),
                cg_m: Some([geometry.mass_center_x_m, 0.0, geometry.mass_center_z_m]),
                note: Some(if fin.count() > 1 {
                    format!("Bauteilmasse {fin_kg:.1} kg je Flosse (Flügelspitzen)")
                } else {
                    format!("Bauteilmasse {fin_kg:.1} kg")
                }),
            });
        }
    }
    // vertical-tail control surfaces: inside the component mass or the
    // vertical-tail items (if any), else modelled pieces of their own;
    // mass balances always added
    let fin_in_items = fin_surfaces_in_items_kg(project, breakdown);
    let fin_items_kg: f64 = breakdown
        .items
        .iter()
        .filter(|i| {
            i.category == MassCategory::Empty && i.attached_to == MassAttachment::VerticalTail
        })
        .map(|i| i.mass_kg * if i.mirrored { 2.0 } else { 1.0 })
        .sum();
    if let (Some(fin), Some(geometry)) = (&project.components.vertical_tail, &derived.vertical_tail)
    {
        let count = fin.count();
        // both fins of a pair: the common centre lies in the plane y = 0
        let centre = |p: [f64; 3]| if count > 1 { [p[0], 0.0, p[2]] } else { p };
        for cs in &fin.control_surfaces {
            let (surface, balance) = fin_surface_positions(fin, geometry, cs);
            if let (Some(mass), Some(p)) = (cs.mass, surface) {
                rows.push(MassRow {
                    name: cs.name.clone(),
                    label: format!(
                        "Seitenleitwerk: {}{}",
                        cs.label.as_deref().unwrap_or(&cs.name),
                        if fin.mass_kg.is_some() {
                            " (in der Bauteilmasse)"
                        } else if fin_in_items > 0.0 {
                            " (in den Seitenleitwerks-Posten)"
                        } else {
                            ""
                        }
                    ),
                    kind: MassRowKind::ControlSurface,
                    category: MassCategory::Empty,
                    attached_to: "vertical_tail".into(),
                    mass_kg: mass.mass_kg * count as f64,
                    count,
                    cg_m: Some(centre(p)),
                    note: None,
                });
            }
            if let (Some(b), Some(p)) = (cs.mass_balance, balance) {
                rows.push(MassRow {
                    name: format!("{}_mass_balance", cs.name),
                    label: format!(
                        "Seitenleitwerk: Massenausgleich {}",
                        cs.label.as_deref().unwrap_or(&cs.name)
                    ),
                    kind: MassRowKind::MassBalance,
                    category: MassCategory::Empty,
                    attached_to: "vertical_tail".into(),
                    mass_kg: b.mass_kg * count as f64,
                    count,
                    cg_m: Some(centre(p)),
                    note: None,
                });
            }
        }
    }
    for item in breakdown
        .items
        .iter()
        .filter(|i| i.category == MassCategory::Empty)
    {
        let count = if item.mirrored { 2 } else { 1 };
        let mut mass = item.mass_kg * count as f64;
        // the fin control surfaces are rows of their own: the share of
        // this item is taken off it
        if item.attached_to == MassAttachment::VerticalTail && fin_items_kg > 0.0 {
            mass -= fin_in_items * mass / fin_items_kg;
        }
        rows.push(item_row(item, derived, mass, count));
    }
    rows
}

/// Row of an item with the given mass (both sides).
fn item_row(item: &MassItem, derived: &Derived, mass_kg: f64, count: usize) -> MassRow {
    let cg =
        item_position(item, derived).map(|p| if item.mirrored { [p[0], 0.0, p[2]] } else { p });
    let note = match (&item.note, &item.source) {
        (Some(n), Some(s)) => Some(format!("{n} ({s})")),
        (Some(n), None) => Some(n.clone()),
        (None, Some(s)) => Some(s.clone()),
        (None, None) => None,
    };
    MassRow {
        name: item.name.clone(),
        label: item.label.clone().unwrap_or_else(|| item.name.clone()),
        kind: MassRowKind::Item,
        category: item.category,
        attached_to: attachment_key(item.attached_to).into(),
        mass_kg,
        count,
        cg_m: cg,
        note,
    }
}

/// Key of an attachment ("wing", ...).
pub fn attachment_key(attachment: MassAttachment) -> &'static str {
    match attachment {
        MassAttachment::Fuselage => "fuselage",
        MassAttachment::Wing => "wing",
        MassAttachment::HorizontalTail => "horizontal_tail",
        MassAttachment::VerticalTail => "vertical_tail",
    }
}

/// The mass breakdown of a project (None without `mass_breakdown`).
pub fn breakdown(project: &Project, derived: &Derived) -> Option<MassBreakdownReport> {
    let input = project.mass_breakdown.as_ref()?;
    let mut empty = empty_rows(project, derived, input);
    let finish = finish_report(project, derived);
    empty.extend(
        finish
            .as_ref()
            .and_then(|report| fuselage_finish_row(project, report)),
    );
    empty.extend(sill_longeron_rows(project));
    empty.extend(super::frame_rings::mass_rows(project));
    let modelled: f64 = empty.iter().map(|r| r.mass_kg).sum();
    let structure_kg = input.empty_mass_kg - modelled;
    // an entered empty CG fixes the CG of the fuselage structure
    let target_x = input.empty_cg.and_then(|cg| {
        let (_, modelled_cg) = combine(&empty);
        let modelled_cg = modelled_cg?;
        (structure_kg > 0.0).then(|| {
            (input.empty_mass_kg * derived.cg_x_m(cg) - modelled * modelled_cg[0]) / structure_kg
        })
    });
    let structure_cg = fuselage_structure_cg(project, target_x);
    let empty_cg_reached = match (target_x, structure_cg) {
        (Some(t), Some(p)) => (p[0] - t).abs() <= EMPTY_CG_REACHED_M,
        _ => true,
    };
    empty.push(MassRow {
        name: "fuselage_structure".into(),
        label: "Rumpfstruktur (abgeleitet: Leermasse − modellierte Posten)".into(),
        kind: MassRowKind::FuselageStructure,
        category: MassCategory::Empty,
        attached_to: "fuselage".into(),
        mass_kg: structure_kg,
        count: 1,
        cg_m: structure_cg,
        note: Some("längs ∝ Umfang des Rumpfquerschnitts verteilt".into()),
    });
    let (_, empty_cg) = combine(&empty);
    let cases = project
        .mass_cases
        .iter()
        .map(|case| {
            let mut rows = empty.clone();
            for item in input
                .items
                .iter()
                .filter(|i| i.category != MassCategory::Empty)
            {
                if let Some(&loaded) = case.loading_kg.get(&item.name) {
                    let count = if item.mirrored { 2 } else { 1 };
                    rows.push(item_row(item, derived, loaded * count as f64, count));
                }
            }
            if case.fuel_kg > 0.0 {
                let cg = wing_fuel_cg(project, &derived.wing, case.fuel_kg);
                rows.push(MassRow {
                    name: "wing_fuel".into(),
                    label: "Kraftstoff Flügeltank".into(),
                    kind: MassRowKind::WingFuel,
                    category: MassCategory::Fuel,
                    attached_to: "wing".into(),
                    mass_kg: case.fuel_kg,
                    count: 2,
                    cg_m: cg,
                    note: None,
                });
            }
            let sum = |category: MassCategory| -> f64 {
                // + 0.0: the empty sum of floats is -0.0
                rows.iter()
                    .filter(|r| r.category == category)
                    .map(|r| r.mass_kg)
                    .sum::<f64>()
                    + 0.0
            };
            let (total, cg) = combine(&rows);
            let cg_mac_pct = cg.map(|p| derived.mac_pct(p[0]));
            let entered = case.cg.map(|c| derived.mac_pct(derived.cg_x_m(c)));
            let difference = total - case.mass_kg;
            MassCaseBreakdown {
                mass_case: case.name.clone(),
                empty_kg: sum(MassCategory::Empty),
                payload_kg: sum(MassCategory::Payload),
                fuel_kg: sum(MassCategory::Fuel),
                total_kg: total,
                case_mass_kg: case.mass_kg,
                difference_kg: difference,
                sum_ok: difference.abs() <= MASS_SUM_TOLERANCE_KG,
                cg_m: cg,
                cg_mac_pct,
                entered_cg_mac_pct: entered,
                cg_deviation_mac_pct: cg_mac_pct.zip(entered).map(|(d, e)| d - e),
                rows,
            }
        })
        .collect();
    Some(MassBreakdownReport {
        empty_mass_kg: input.empty_mass_kg,
        modelled_empty_kg: modelled,
        fuselage_structure_kg: structure_kg,
        fuselage_structure_cg_m: structure_cg,
        fuselage_structure_target_x_m: target_x,
        empty_cg_reached,
        empty_cg_m: empty_cg,
        empty_cg_mac_pct: empty_cg.map(|p| derived.mac_pct(p[0])),
        finish,
        cases,
    })
}

/// Input checks of the mass breakdown (structure of the data; the sums
/// and the centre of gravity are diagnostics, [`super::checks`]).
pub fn validate(project: &Project, errors: &mut Vec<InputError>) {
    let mut error = |path: &str, message: String| errors.push(InputError::new(path, message));
    let Some(breakdown) = &project.mass_breakdown else {
        for (m, case) in project.mass_cases.iter().enumerate() {
            if case.cg.is_none() {
                error(
                    &format!("mass_cases[{m}].cg"),
                    "required without mass_breakdown (the centre of gravity of the case)".into(),
                );
            }
            if !case.loading_kg.is_empty() {
                error(
                    &format!("mass_cases[{m}].loading_kg"),
                    "needs mass_breakdown (the loaded items)".into(),
                );
            }
        }
        return;
    };
    if breakdown.empty_mass_kg <= 0.0 {
        error("mass_breakdown.empty_mass_kg", "must be > 0".into());
    }
    if project.components.fuselage.is_none() {
        error(
            "mass_breakdown",
            "needs components.fuselage (outline of the derived fuselage structure)".into(),
        );
    }
    for (key, surface) in [
        ("wing", Some(&project.components.wing)),
        (
            "horizontal_tail",
            project.components.horizontal_tail.as_ref(),
        ),
    ] {
        if let Some(f) = surface.and_then(|s| s.mass_cg_chord_fraction) {
            if !(0.0..=1.0).contains(&f) {
                error(
                    &format!("components.{key}.mass_cg_chord_fraction"),
                    format!("must lie in 0 … 1 (found {f})"),
                );
            }
        }
    }
    let known_points: Vec<&str> = project
        .reference_points
        .iter()
        .map(|p| p.name.as_str())
        .chain([
            point_names::WING_MAC_LEADING_EDGE,
            point_names::WING_NEUTRAL_POINT,
            point_names::HORIZONTAL_TAIL_NEUTRAL_POINT,
            point_names::VERTICAL_TAIL_CENTER_OF_PRESSURE,
        ])
        .collect();
    let mut seen = std::collections::BTreeSet::new();
    for (i, item) in breakdown.items.iter().enumerate() {
        let path = format!("mass_breakdown.items[{i}]");
        if !seen.insert(item.name.as_str()) {
            error(&path, format!("name \"{}\" is used twice", item.name));
        }
        if item.mass_kg < 0.0 {
            error(&format!("{path}.mass_kg"), "must be >= 0".into());
        }
        match (&item.at, &item.position) {
            (None, None) => error(
                &path,
                "give the position: at (point name) or position".into(),
            ),
            (Some(name), position) => {
                if !known_points.contains(&name.as_str()) {
                    error(
                        &format!("{path}.at"),
                        format!(
                            "unknown point \"{name}\"; known: {}",
                            known_points.join(", ")
                        ),
                    );
                }
                if position.is_some_and(|p| p.x_m != 0.0 || p.z_m != 0.0) {
                    error(
                        &format!("{path}.position"),
                        "with at, position may only give y_m (x and z come from the point)".into(),
                    );
                }
            }
            (None, Some(_)) => {}
        }
        if item.inertia_kg_m2.is_some() && item.inertia_box.is_some() {
            error(
                &path,
                "give the inertia either as inertia_kg_m2 or as inertia_box, not both".into(),
            );
        }
        if item.mirrored && item_y(item).is_none_or(|y| y <= 0.0) {
            error(
                &format!("{path}.position.y_m"),
                "a mirrored item needs its right-hand side y > 0".into(),
            );
        }
        let missing = match item.attached_to {
            MassAttachment::HorizontalTail => project.components.horizontal_tail.is_none(),
            MassAttachment::VerticalTail => project.components.vertical_tail.is_none(),
            _ => false,
        };
        if missing {
            error(
                &format!("{path}.attached_to"),
                "the component does not exist in the project".into(),
            );
        }
    }
    if let Some(finish) = &breakdown.finish {
        let areal = finish.areal_mass_kg_per_m2;
        if !(areal.is_finite() && areal >= 0.0) {
            error(
                "mass_breakdown.finish.areal_mass_kg_per_m2",
                format!("must be >= 0 (found {areal})"),
            );
        }
        for (i, component) in finish.components.iter().enumerate() {
            let path = format!("mass_breakdown.finish.components[{i}]");
            if finish.components[..i].contains(component) {
                error(&path, "listed twice".into());
            }
            let missing = match component {
                MassAttachment::HorizontalTail => project.components.horizontal_tail.is_none(),
                MassAttachment::VerticalTail => project.components.vertical_tail.is_none(),
                MassAttachment::Fuselage => project.components.fuselage.is_none(),
                MassAttachment::Wing => false,
            };
            if missing {
                error(&path, "the component does not exist in the project".into());
            }
        }
        if breakdown
            .items
            .iter()
            .any(|i| i.name == FUSELAGE_FINISH_ROW)
        {
            error(
                "mass_breakdown.items",
                format!("the name \"{FUSELAGE_FINISH_ROW}\" is the row of the fuselage finish"),
            );
        }
        if let Some(item) = breakdown
            .items
            .iter()
            .find(|i| i.name.ends_with(SILL_LONGERON_ROW_SUFFIX))
        {
            error(
                "mass_breakdown.items",
                format!(
                    "the name \"{}\" ends with \"{SILL_LONGERON_ROW_SUFFIX}\" (rows of the sill longerons)",
                    item.name
                ),
            );
        }
    }
    for (m, case) in project.mass_cases.iter().enumerate() {
        for (name, &mass) in &case.loading_kg {
            let path = format!("mass_cases[{m}].loading_kg.{name}");
            match breakdown.items.iter().find(|i| &i.name == name) {
                None => error(&path, format!("unknown mass item \"{name}\"")),
                Some(item) if item.category == MassCategory::Empty => error(
                    &path,
                    "an empty-mass item is always present; only payload and fuel items are loaded"
                        .into(),
                ),
                Some(_) if mass < 0.0 => error(&path, "must be >= 0".into()),
                Some(_) => {}
            }
        }
    }
    if let Some(regulation) = &project.load_cases.regulation {
        if !regulation.concentrated_masses.is_empty() {
            error(
                "load_cases.regulation.concentrated_masses",
                "with mass_breakdown the concentrated masses are the empty fuselage and \
                 vertical-tail items; remove this list"
                    .into(),
            );
        }
        if let Some(engine) = &regulation.engine {
            let ok = breakdown
                .items
                .iter()
                .any(|i| i.name == engine.mass && can_be_engine(i));
            if !ok {
                error(
                    "load_cases.regulation.engine.mass",
                    format!(
                        "\"{}\" must name an empty mass item attached to the fuselage, or a \
                         mirrored one attached to the wing",
                        engine.mass
                    ),
                );
            }
        }
    }
}

/// Can the item be the engine of the load generator: one on the fuselage or
/// one per side on the wing, always there?
pub(super) fn can_be_engine(item: &MassItem) -> bool {
    item.category == MassCategory::Empty
        && (item.attached_to == MassAttachment::Fuselage
            || item.attached_to == MassAttachment::Wing && item.mirrored)
}

/// Entered y of an item (position or the y of `position` with `at`).
fn item_y(item: &MassItem) -> Option<f64> {
    item.position.map(|p| p.y_m)
}

/// Listing block "Mass breakdown": one table per mass case.
pub fn to_listing(report: &MassBreakdownReport) -> String {
    use std::fmt::Write;
    let mut s = String::new();
    let xyz = |p: Option<[f64; 3]>| {
        p.map_or_else(
            || format!("{:>8} {:>8} {:>8}", "n.a.", "n.a.", "n.a."),
            |p| format!("{:8.3} {:8.3} {:8.3}", p[0], p[1], p[2]),
        )
    };
    let pct = |v: Option<f64>| v.map_or_else(|| "n.a.".to_string(), |v| format!("{v:.2}"));
    let _ = writeln!(
        s,
        " Mass breakdown: empty mass {:.1} kg = modelled {:.1} kg + fuselage structure (derived) {:.1} kg; empty CG x = {} m = {} % MAC",
        report.empty_mass_kg,
        report.modelled_empty_kg,
        report.fuselage_structure_kg,
        report.empty_cg_m.map_or_else(|| "n.a.".into(), |p| format!("{:.4}", p[0])),
        pct(report.empty_cg_mac_pct)
    );
    if let Some(finish) = &report.finish {
        let _ = writeln!(
            s,
            "   exterior finish (non-structural) {:.3} kg/m2, total {:.2} kg:",
            finish.areal_mass_kg_per_m2, finish.total_kg
        );
        for c in &finish.components {
            let _ = writeln!(
                s,
                "     {:<16} {:8.2} m2 {:8.2} kg ({})",
                c.component,
                c.area_m2,
                c.mass_kg,
                if c.in_component_mass {
                    "in the component mass"
                } else {
                    "modelled, reduces the derived fuselage structure"
                }
            );
        }
    }
    for case in &report.cases {
        let _ = writeln!(s, "   mass case {}:", case.mass_case);
        let _ = writeln!(
            s,
            "     {:<26} {:<8} {:<16} {:>9} {:>8} {:>8} {:>8}",
            "item", "category", "attached to", "mass kg", "x m", "y m", "z m"
        );
        for row in &case.rows {
            let name = if row.count == 2 {
                format!("{} (2x)", row.name)
            } else {
                row.name.clone()
            };
            let _ = writeln!(
                s,
                "     {:<26} {:<8} {:<16} {:9.2} {}",
                name,
                match row.category {
                    MassCategory::Empty => "empty",
                    MassCategory::Payload => "payload",
                    MassCategory::Fuel => "fuel",
                },
                row.attached_to,
                row.mass_kg,
                xyz(row.cg_m)
            );
        }
        let _ = writeln!(
            s,
            "     sum: empty {:.2} + payload {:.2} + fuel {:.2} = {:.2} kg; mass case {:.2} kg, difference {:+.2} kg ({})",
            case.empty_kg,
            case.payload_kg,
            case.fuel_kg,
            case.total_kg,
            case.case_mass_kg,
            case.difference_kg,
            if case.sum_ok { "ok" } else { "ERROR" }
        );
        let _ = writeln!(
            s,
            "     CG {} m = {} % MAC{}",
            xyz(case.cg_m)
                .split_whitespace()
                .collect::<Vec<_>>()
                .join(" / "),
            pct(case.cg_mac_pct),
            case.entered_cg_mac_pct
                .map(|e| format!(
                    "; entered {e:.2} % MAC, deviation {} % MAC",
                    pct(case.cg_deviation_mac_pct)
                ))
                .unwrap_or_default()
        );
    }
    s
}

/// Weights of the distributed fuselage mass at the nodes: perimeter p(x)
/// of the elliptic section times a linear factor (1 + beta (x - x_p)),
/// clipped at 0, with beta such that the centre of gravity is `target_x`
/// (bisection); the reachable range is limited by the clipping, a target
/// outside it gets the nearest reachable centre of gravity.
pub fn fuselage_weights(xs: &[f64], perimeter: &[f64], target_x: f64) -> Vec<f64> {
    // integral and first moment of a function linear between the nodes
    let moments = |w: &[f64]| -> (f64, f64) {
        xs.windows(2)
            .zip(w.windows(2))
            .fold((0.0, 0.0), |(m0, m1), (x, w)| {
                let dx = x[1] - x[0];
                (
                    m0 + 0.5 * dx * (w[0] + w[1]),
                    m1 + dx / 6.0 * (x[0] * (2.0 * w[0] + w[1]) + x[1] * (w[0] + 2.0 * w[1])),
                )
            })
    };
    let (p0, p1) = moments(perimeter);
    let x_p = if p0 > 0.0 {
        p1 / p0
    } else {
        0.5 * (xs[0] + xs[xs.len() - 1])
    };
    let cg = |beta: f64| -> (f64, Vec<f64>) {
        let w: Vec<f64> = xs
            .iter()
            .zip(perimeter)
            .map(|(x, p)| p * (1.0 + beta * (x - x_p)).max(0.0))
            .collect();
        let (m0, m1) = moments(&w);
        (if m0 > 0.0 { m1 / m0 } else { x_p }, w)
    };
    let length = (xs[xs.len() - 1] - xs[0]).max(RAMP_LENGTH_FLOOR_M);
    // beta range: from a ramp over the whole length (|beta| = 2/length) to
    // a ramp over 1/FUSELAGE_RAMP_LIMIT of it (mass gathered at one end)
    let limit = 2.0 * FUSELAGE_RAMP_LIMIT / length;
    let (mut low, mut high) = (-limit, limit);
    let (x_low, _) = cg(low);
    let (x_high, _) = cg(high);
    if target_x <= x_low {
        return cg(low).1;
    }
    if target_x >= x_high {
        return cg(high).1;
    }
    for _ in 0..100 {
        let mid = 0.5 * (low + high);
        if cg(mid).0 < target_x {
            low = mid;
        } else {
            high = mid;
        }
    }
    cg(0.5 * (low + high)).1
}
