//! Evaluation of one design of an owner: the deck (or the control-surface
//! analysis) and the buckling panels of the variant project, the response
//! constraints (p-norm aggregates with their points), the stiffness and
//! frequency ratios and the zone masses.

use super::super::buckling::{self, Criterion, PanelSolve};
use super::super::control;
use super::super::critical::{deck_key, surface_key, MarginCheck};
use super::super::derive::{Derived, ShearCenterLine};
use super::super::environment::at_environment;
use super::super::loads::ResolvedLoads;
use super::super::model::*;
use super::super::summary::{self, DeckRun};
use super::super::{build, layup, modes, shear_center, Built};
use super::aggregate;
use super::considered::Considered;
use super::plan::{self, OwnerPlan, VariableKind};
use super::VIOLATION_NOISE;
use super::{FullRun, Target};
use crate::aero::cards::RunOptions;
use crate::output::json::{SectionOut, SectionRun};
use std::sync::atomic::{AtomicUsize, Ordering};

/// Exponent of the p-norm that aggregates the utilizations of a
/// constraint (all wall points of a zone over the stations, or all panels)
/// [-]. The value is the corrected aggregate of Le et al. (2010): at the
/// design itself the constraint is the true maximum, only the
/// finite-difference sensitivities see the smooth p-norm, so every point
/// near the maximum contributes. 8 as the MSC dialect of rust-fea; larger
/// values approach the plain maximum (switching governing points), smaller
/// ones spread the gradient over lightly loaded points.
pub const AGGREGATION_EXPONENT: f64 = 8.0;

/// Station index of a point that is not at a computed station.
pub const NO_STATION: usize = usize::MAX;

/// Which constraint.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum ConstraintId {
    /// Strength of a zone; per station for a zone with tapered groups.
    Strength(usize, Option<usize>),
    /// Buckling of a zone; per station for a zone with tapered groups.
    Buckling(usize, Option<usize>),
    /// First-ply failure of a zone (the per-ply check of the run, docs/
    /// PROJECT.md "Per-ply strength"); per station for a zone with tapered
    /// groups.
    Ply(usize, Option<usize>),
    /// Section strength of the shells of the owner's decks that belong to
    /// none of its zones (the carry-through floor: the wing box skin,
    /// sized by the wing); the owner's zones change their stresses.
    ForeignShells,
    Stiffness(usize),
    Frequency(usize),
}

impl ConstraintId {
    pub(super) fn zone(self) -> Option<usize> {
        match self {
            ConstraintId::Strength(z, _)
            | ConstraintId::Buckling(z, _)
            | ConstraintId::Ply(z, _) => Some(z),
            _ => None,
        }
    }

    /// A margin of the run (strength, ply, buckling), not a ratio
    /// (stiffness, frequency).
    pub(super) fn is_margin(self) -> bool {
        !matches!(
            self,
            ConstraintId::Stiffness(_) | ConstraintId::Frequency(_)
        )
    }

    /// A strength response (section, ply or foreign shells).
    pub(super) fn is_strength(self) -> bool {
        matches!(
            self,
            ConstraintId::Strength(..) | ConstraintId::Ply(..) | ConstraintId::ForeignShells
        )
    }
}

/// A strength point: (zone, utilization u = j J, load case, station [m]).
type StrengthPoint = (usize, f64, Option<String>, f64);

/// A response constraint g = ln RF >= 0.
#[derive(Clone, Debug)]
pub(super) struct Response {
    pub id: ConstraintId,
    /// ln RF of the design (exact: from the largest utilization).
    pub g: f64,
    /// (station, utilization u = 1/RF) of every point of an aggregated
    /// constraint; empty for a ratio (stiffness, frequency).
    pub points: Vec<(usize, f64)>,
}

/// ln of the p-norm of utilizations.
fn ln_norm(values: &[f64]) -> f64 {
    aggregate::p_norm(values, AGGREGATION_EXPONENT).norm.ln()
}

impl Response {
    fn values(&self) -> Vec<f64> {
        self.points.iter().map(|(_, u)| *u).collect()
    }

    /// Change of g from `self` to `other` as the sensitivities see it: the
    /// p-norm of the points (the correction factor of the aggregate is held
    /// at `self` and cancels), the ratio itself for a ratio.
    pub(super) fn change(&self, other: &Response) -> f64 {
        if self.points.is_empty() || other.points.is_empty() {
            return other.g - self.g;
        }
        -(ln_norm(&other.values()) - ln_norm(&self.values()))
    }

    /// Change of g when only the points of station `s` take the values of
    /// `other` (sections of a statically determinate beam under given
    /// loads are independent; used for the joint perturbation of a taper).
    pub(super) fn station_change(&self, other: &Response, s: usize) -> f64 {
        let mut values: Vec<f64> = self
            .points
            .iter()
            .filter(|(station, _)| *station != s)
            .map(|(_, u)| *u)
            .collect();
        let base_at = self.points.iter().any(|(station, _)| *station == s);
        let other_at = other.points.iter().any(|(station, _)| *station == s);
        if !base_at && !other_at {
            return 0.0;
        }
        values.extend(
            other
                .points
                .iter()
                .filter(|(station, _)| *station == s)
                .map(|(_, u)| *u),
        );
        if values.is_empty() {
            return 0.0;
        }
        -(ln_norm(&values) - ln_norm(&self.values()))
    }
}

/// Responses of one owner design.
#[derive(Clone, Debug, Default)]
pub(super) struct Evaluation {
    pub responses: Vec<Response>,
    /// Ratio per stiffness target of the component (>= 1 fulfilled).
    pub stiffness: Vec<Option<f64>>,
    /// Per station position the wall length of every zone [m].
    pub perimeters: Vec<(f64, Vec<f64>)>,
    /// Pairs of adjacent zones (consecutive wall segments).
    pub adjacent: Vec<(usize, usize)>,
    /// Zone masses [kg] and their sum.
    pub zone_masses_kg: Vec<f64>,
    pub mass_kg: f64,
    /// The design could not be computed.
    pub failed: Option<String>,
    /// The deck runs, the owner's deck first, then its carry-through
    /// decks (for the frequency constraints of the next owners); with
    /// several environments those of the first one.
    pub runs: Vec<DeckRun>,
    /// The buckling report with the linearizations of the plate factors
    /// (evaluated with [`PanelSolve::Record`] or
    /// [`PanelSolve::Decide`]): the base of the predictions.
    pub buckling: Option<std::sync::Arc<buckling::BucklingReport>>,
    /// Environment (index) of the smallest response margin.
    pub environment: usize,
    /// Screened ([`Context::screen_many`]) and rejected: at least one
    /// constraint is violated, the others were not all evaluated.
    pub partial: bool,
}

impl Evaluation {
    /// Add the responses of the same design in environment `index`: every
    /// constraint has to hold in all environments, so its points are
    /// joined and the smaller margin counts. Masses and wall lengths stay
    /// those of the first one (the moduli move the wall centre lines by
    /// far less than a ply does).
    fn add_environment(&mut self, index: usize, other: Evaluation) {
        if self.failed.is_none() {
            self.failed = other.failed;
        }
        let smallest =
            |responses: &[Response]| responses.iter().map(|r| r.g).fold(f64::INFINITY, f64::min);
        if smallest(&other.responses) < smallest(&self.responses) {
            self.environment = index;
        }
        for response in other.responses {
            match self.responses.iter_mut().find(|r| r.id == response.id) {
                Some(own) => {
                    own.points.extend(response.points);
                    own.g = own.g.min(response.g);
                }
                None => self.responses.push(response),
            }
        }
        for (own, ratio) in self.stiffness.iter_mut().zip(other.stiffness) {
            *own = match (*own, ratio) {
                (Some(a), Some(b)) => Some(a.min(b)),
                (a, b) => a.or(b),
            };
        }
        self.buckling = None;
    }

    /// ln RF of every evaluated response constraint.
    pub(super) fn constraints(&self) -> Vec<(ConstraintId, f64)> {
        self.responses.iter().map(|r| (r.id, r.g)).collect()
    }

    pub(super) fn response(&self, id: ConstraintId) -> Option<&Response> {
        self.responses.iter().find(|r| r.id == id)
    }

    /// Sum of the violations of the response constraints [ln RF];
    /// infinite for a failed design.
    pub(super) fn violation(&self) -> f64 {
        if self.failed.is_some() {
            return f64::INFINITY;
        }
        self.responses
            .iter()
            .map(|r| {
                if r.g.is_finite() {
                    (-r.g).max(0.0)
                } else {
                    1e6
                }
            })
            .sum()
    }

    /// Largest utilization of the points at station s over all
    /// aggregated responses (station-local feasibility of a taper move).
    pub(super) fn station_utilization(&self, s: usize) -> f64 {
        self.responses
            .iter()
            .flat_map(|r| r.points.iter())
            .filter(|(station, _)| *station == s)
            .map(|(_, u)| *u)
            .fold(0.0, f64::max)
    }
}

/// A frequency constraint: name, lower limit and which value.
#[derive(Clone, Debug)]
pub(super) struct FrequencyLimit {
    pub name: String,
    pub limit: f64,
    pub torsion_frequency: bool,
}

/// The frequency limits of the settings.
pub(super) fn frequency_limits(settings: &OptimizerSettings) -> Vec<FrequencyLimit> {
    let Some(limits) = &settings.frequency_limits else {
        return Vec::new();
    };
    let mut list = Vec::new();
    if let Some(limit) = limits.min_wing_torsion_bending_ratio {
        list.push(FrequencyLimit {
            name: "wing_torsion_bending_ratio".into(),
            limit,
            torsion_frequency: false,
        });
    }
    if let Some(limit) = limits.min_wing_torsion_frequency_hz {
        list.push(FrequencyLimit {
            name: "wing_torsion_frequency_hz".into(),
            limit,
            torsion_frequency: true,
        });
    }
    list
}

/// The value of a frequency limit in a modes report: the smaller of the
/// symmetric and the antisymmetric value; None if neither is available.
pub(super) fn frequency_value(report: &modes::ModesReport, limit: &FrequencyLimit) -> Option<f64> {
    let values: Vec<f64> = if limit.torsion_frequency {
        [
            &report.wing_mode_pair_symmetric,
            &report.wing_mode_pair_antisymmetric,
        ]
        .iter()
        .filter_map(|p| p.as_ref().map(|p| p.torsion_frequency_hz))
        .collect()
    } else {
        [
            report.wing_torsion_bending_ratio_symmetric,
            report.wing_torsion_bending_ratio_antisymmetric,
        ]
        .into_iter()
        .flatten()
        .collect()
    };
    values.into_iter().reduce(f64::min)
}

/// Utilization beyond which a screened design is rejected [-]: clearly
/// violated; closer to 1 the evaluation is completed and judged as ever.
const REJECTED_UTILIZATION: f64 = 1.0 + 1e-6;

/// The same where the panels of unchanged lay-up are only predicted [-]. The
/// buckling mode and the load case kept give an upper bound of the buckling
/// load (Rayleigh quotient of the curved panel and of its flat twin, with the
/// knock-down factor of the load case as in the solution), so that a design
/// rejected by a prediction is violated in the solution too. The half percent
/// covers what is only first order: the change of the curvature, the mean over
/// nearly equal modes, a load that falls to less than half. Anything closer is
/// evaluated exactly.
const REJECTED_PREDICTION: f64 = 1.005;

/// How a design is screened ([`Context::screen_many`]).
#[derive(Clone, Copy)]
struct Screening<'a> {
    hint: &'a AtomicUsize,
    base: Option<&'a buckling::BucklingReport>,
}

impl Screening<'_> {
    fn rejected_above(&self) -> f64 {
        match self.base {
            Some(_) => REJECTED_PREDICTION,
            None => REJECTED_UTILIZATION,
        }
    }
}

/// Shared data of the optimization.
#[derive(Clone)]
pub(super) struct Context<'a> {
    pub base: &'a Built,
    /// The input project on the working stacks: the structure every
    /// design is applied to.
    pub input: Project,
    /// `input` with the designs of the owners optimized so far.
    pub working: Project,
    pub options: RunOptions,
    pub source: String,
    pub safety_factor: f64,
    /// Deck runs of the current design of every component (frequency
    /// constraints: the stick model needs all of them).
    pub runs: Vec<DeckRun>,
    pub frequency_limits: Vec<FrequencyLimit>,
    pub modes_options: modes::ModesOptions,
    /// Evaluate every design in all environments (see
    /// [`Self::evaluate_with`]).
    pub all_environments: bool,
    /// The checks that are constraints.
    pub considered: Considered,
}

impl Context<'_> {
    /// The same optimization under the loads and deck runs of `full`, with
    /// the designs in `working`.
    pub fn rebased<'b>(
        &self,
        full: &'b FullRun,
        working: Project,
        all_environments: bool,
    ) -> Context<'b> {
        Context {
            base: &full.built,
            input: self.input.clone(),
            working,
            options: self.options.clone(),
            source: self.source.clone(),
            safety_factor: self.safety_factor,
            runs: full.runs.clone(),
            frequency_limits: self.frequency_limits.clone(),
            modes_options: self.modes_options.clone(),
            all_environments,
            considered: self.considered.clone(),
        }
    }

    /// The same context for a search in the environment of the owner alone.
    pub fn in_one_environment(&self) -> Self {
        Context {
            all_environments: false,
            ..self.clone()
        }
    }
}

/// Strength utilization point of a section: (station, j J, load case,
/// station position).
type SectionPoint = (usize, f64, Option<usize>, f64);

/// Strength utilization points of every zone, and of the shells outside
/// the zones (the last list; the opening, shell 0, carries nothing).
fn zone_points(
    sections: &[SectionOut],
    owner: &OwnerPlan,
    safety_factor: f64,
) -> (Vec<Vec<SectionPoint>>, Vec<SectionPoint>) {
    let mut points = vec![Vec::new(); owner.zones.len()];
    let mut foreign = Vec::new();
    for section in sections {
        let Some(solution) = &section.solution else {
            continue;
        };
        let station = owner
            .station_index(section.position_m)
            .unwrap_or(NO_STATION);
        for segment in solution.segments.iter().filter(|s| !s.connector) {
            let zone = owner
                .zones
                .iter()
                .position(|z| z.shell == i64::from(segment.laminate));
            for (j, case) in segment.utilizations().filter(|(j, _)| *j > 0.0) {
                let point = (station, safety_factor * j, case, section.position_m);
                match zone {
                    Some(z) => points[z].push(point),
                    None => foreign.push(point),
                }
            }
        }
    }
    (points, foreign)
}

/// Aggregated responses of point lists: one per zone, per station for a
/// zone with tapered groups.
fn point_responses(
    owner: &OwnerPlan,
    points: Vec<Vec<StrengthPoint>>,
    id: fn(usize, Option<usize>) -> ConstraintId,
) -> Vec<Response> {
    let mut out = Vec::new();
    for (z, list) in points.into_iter().enumerate() {
        if list.is_empty() {
            continue;
        }
        let groups: Vec<(Option<usize>, Vec<&StrengthPoint>)> = if owner.taper_zone(z) {
            let mut stations: Vec<usize> = list.iter().map(|p| p.0).collect();
            stations.sort_unstable();
            stations.dedup();
            stations
                .into_iter()
                .map(|s| (Some(s), list.iter().filter(|p| p.0 == s).collect()))
                .collect()
        } else {
            vec![(None, list.iter().collect())]
        };
        for (station, group) in groups {
            let worst = group
                .iter()
                .copied()
                .max_by(|a, b| a.1.total_cmp(&b.1))
                .expect("a point");
            out.push(Response {
                id: id(z, station),
                g: -worst.1.ln(),
                points: group.iter().map(|p| (p.0, p.1)).collect(),
            });
        }
    }
    out
}

/// Buckling points of every zone of a report: (station, u = 1/RF, load
/// case, station position).
#[allow(clippy::type_complexity)]
fn buckling_points(
    panels: &[buckling::PanelResult],
    owner: &OwnerPlan,
    safety_factor: f64,
) -> Vec<Vec<StrengthPoint>> {
    let mut points = vec![Vec::new(); owner.zones.len()];
    let own = |component: &str| {
        component == owner.key || owner.companions.iter().any(|c| c.key == component)
    };
    for panel in panels.iter().filter(|p| own(&p.component)) {
        let Some(z) = owner.zones.iter().position(|z| z.name == panel.zone) else {
            continue;
        };
        let Some(lambda) = panel.load_factor.filter(|l| *l > 0.0) else {
            continue;
        };
        let rf = match panel.criterion {
            Criterion::Ultimate => lambda / safety_factor,
            Criterion::Limit => lambda,
        };
        points[z].push((
            owner.station_index(panel.station_m).unwrap_or(NO_STATION),
            1.0 / rf,
            panel.load_case_title.clone(),
            panel.station_m,
        ));
    }
    points
}

/// Strength points of the carry-through floor: every loaded shell of the
/// carry-through sections outside the segment's own zones (station: none
/// of the wing's).
pub(super) fn floor_points(
    sections: &[SectionOut],
    segment_shells: &[i64],
    safety_factor: f64,
) -> Vec<SectionPoint> {
    let mut points = Vec::new();
    for section in sections {
        let Some(solution) = &section.solution else {
            continue;
        };
        for segment in solution.segments.iter().filter(|s| {
            !s.connector
                && s.laminate != crate::section::contour_integral::OPENING_LAMINATE
                && !segment_shells.contains(&i64::from(s.laminate))
        }) {
            for (j, case) in segment.utilizations().filter(|(j, _)| *j > 0.0) {
                points.push((NO_STATION, safety_factor * j, case, section.position_m));
            }
        }
    }
    points
}

/// First-ply failure and damage-tolerance points of every zone (u = j/lambda: RF = lambda/j as
/// the run's per-ply check).
fn ply_points(
    plies: &[crate::project::ply_strength::ZonePly],
    owner: &OwnerPlan,
    safety_factor: f64,
) -> Vec<Vec<StrengthPoint>> {
    let mut points = vec![Vec::new(); owner.zones.len()];
    let own = |component: &str| {
        component == owner.key || owner.companions.iter().any(|c| c.key == component)
    };
    for ply in plies.iter().filter(|p| own(&p.component)) {
        let Some(z) = owner.zones.iter().position(|z| z.name == ply.zone) else {
            continue;
        };
        if ply.load_factor > 0.0 {
            points[z].push((
                owner.station_index(ply.station_m).unwrap_or(NO_STATION),
                safety_factor / ply.load_factor,
                ply.load_case_title.clone(),
                ply.station_m,
            ));
        }
    }
    points
}

/// The aggregated response of the shells outside the owner's zones.
fn foreign_response(points: &[StrengthPoint]) -> Option<Response> {
    let worst = points.iter().map(|p| p.1).fold(0.0, f64::max);
    (worst > 0.0).then(|| Response {
        id: ConstraintId::ForeignShells,
        g: -worst.ln(),
        points: points.iter().map(|p| (p.0, p.1)).collect(),
    })
}

/// Wall length of every zone per station, and the adjacent zone pairs.
#[allow(clippy::type_complexity)]
pub(super) fn zone_geometry<'a>(
    sections: impl IntoIterator<Item = &'a SectionOut>,
    owner: &OwnerPlan,
) -> (Vec<(f64, Vec<f64>)>, Vec<(usize, usize)>) {
    let zones = &owner.zones;
    let mut perimeters: Vec<(f64, Vec<f64>)> = Vec::new();
    let mut adjacent = Vec::new();
    for section in sections {
        if matches!(section.run, SectionRun::FuselageVertical) {
            continue;
        }
        let Some(solution) = &section.solution else {
            continue;
        };
        let mut lengths = vec![0.0; zones.len()];
        let mut previous: Option<usize> = None;
        for segment in &solution.segments {
            if segment.connector {
                continue;
            }
            let zone = zones
                .iter()
                .position(|z| z.shell == i64::from(segment.laminate));
            if let Some(z) = zone {
                lengths[z] += segment.arc_length_cm / crate::consts::CM_PER_M;
                if let Some(p) = previous.filter(|&p| p != z) {
                    let pair = (p.min(z), p.max(z));
                    if !adjacent.contains(&pair) {
                        adjacent.push(pair);
                    }
                }
            }
            previous = zone;
        }
        if !perimeters
            .iter()
            .any(|(p, _)| (p - section.position_m).abs() < crate::tolerance::SAME_POSITION_M)
        {
            perimeters.push((section.position_m, lengths));
        }
    }
    perimeters.sort_by(|a, b| a.0.total_cmp(&b.0));
    adjacent.sort_unstable();
    (perimeters, adjacent)
}

/// Wall length of zone z at y: linear between the stations, constant
/// beyond the first and the last.
pub(super) fn wall_at(perimeters: &[(f64, Vec<f64>)], z: usize, y: f64) -> f64 {
    let (Some(first), Some(last)) = (perimeters.first(), perimeters.last()) else {
        return 0.0;
    };
    if y <= first.0 {
        return first.1[z];
    }
    if y >= last.0 {
        return last.1[z];
    }
    for w in perimeters.windows(2) {
        let ((y0, a), (y1, b)) = (&w[0], &w[1]);
        if y <= *y1 {
            let t = if y1 > y0 { (y - y0) / (y1 - y0) } else { 0.0 };
            return a[z] + t * (b[z] - a[z]);
        }
    }
    last.1[z]
}

/// Integral of the wall length of zone z over [a, b] [m^2].
pub(super) fn wall_area(perimeters: &[(f64, Vec<f64>)], z: usize, range: (f64, f64)) -> f64 {
    let mut points: Vec<f64> = vec![range.0, range.1];
    points.extend(
        perimeters
            .iter()
            .map(|(y, _)| *y)
            .filter(|y| *y > range.0 && *y < range.1),
    );
    points.sort_by(f64::total_cmp);
    points
        .windows(2)
        .map(|w| {
            0.5 * (wall_at(perimeters, z, w[0]) + wall_at(perimeters, z, w[1])) * (w[1] - w[0])
        })
        .sum()
}

/// Mass of every zone [kg]: areal mass of the zone's stack in the project
/// times the wall length, integrated over the owner's range (Simpson on
/// every interval between the stations and the LIVT points, exact for
/// the piecewise linear wall length and thickness).
pub(super) fn zone_masses(
    project: &Project,
    owner: &OwnerPlan,
    perimeters: &[(f64, Vec<f64>)],
) -> Vec<f64> {
    let Some(laminates) = &project.laminates else {
        return vec![0.0; owner.zones.len()];
    };
    let zones = layup::zone_owners(project)
        .into_iter()
        .find(|o| o.key == owner.key);
    let Some(zones) = zones else {
        return vec![0.0; owner.zones.len()];
    };
    let distributions = layup::linear_distributions(zones.structure);
    let range = owner.range_m;
    let mut breaks: Vec<f64> = vec![range.0, range.1];
    breaks.extend(perimeters.iter().map(|(y, _)| *y));
    for table in &distributions {
        breaks.extend(table.iter().map(|p| p.y_m));
    }
    breaks.retain(|y| *y >= range.0 && *y <= range.1);
    breaks.sort_by(f64::total_cmp);
    breaks.dedup_by(|a, b| (*a - *b).abs() < crate::tolerance::SAME_POSITION_M);
    owner
        .zones
        .iter()
        .enumerate()
        .map(|(z, plan_zone)| {
            let Some(stack) = zones
                .zones
                .iter()
                .find(|lz| lz.name == plan_zone.name)
                .and_then(|lz| layup::stack(laminates, &lz.stack))
            else {
                return 0.0;
            };
            let areal = |y: f64| {
                layup::stack_laminas(laminates, stack, &distributions, y).map_or(0.0, |laminas| {
                    // t [mm] * rho [g/cm^3] = kg/m^2
                    laminas
                        .iter()
                        .map(|(l, rho)| l.thickness_mm * rho)
                        .sum::<f64>()
                })
            };
            let f = |y: f64| wall_at(perimeters, z, y) * areal(y);
            breaks
                .windows(2)
                .map(|w| {
                    let (a, b) = (w[0], w[1]);
                    (b - a) / 6.0 * (f(a) + 4.0 * f(0.5 * (a + b)) + f(b))
                })
                .sum()
        })
        .collect()
}

/// Mass per unit of every variable from the zone wall lengths of the
/// initial evaluation (penalty scale, swap order, taper gradient) and the
/// zone areas.
pub(super) fn set_masses(owner: &mut OwnerPlan, perimeters: &[(f64, Vec<f64>)]) {
    for (z, zone) in owner.zones.iter_mut().enumerate() {
        zone.area_m2 = wall_area(perimeters, z, owner.range_m);
        if zone.area_m2 <= 0.0 && !zone.fixed {
            zone.notes
                .push("Zone kommt in keinem gerechneten Querschnitt vor; nicht optimiert".into());
        }
    }
    let stations = owner.stations_m.clone();
    for i in 0..owner.variables.len() {
        let v = &owner.variables[i];
        let Some(z) = v.zone else { continue };
        let layers = v.layers.len() as f64;
        let unit = match &v.kind {
            VariableKind::Plies {
                ply_thickness_mm,
                density_g_per_cm3,
            } => ply_thickness_mm * density_g_per_cm3 * layers * owner.zones[z].area_m2,
            // rho [kg/m^3] * 1 mm = rho/1000 kg/m^2
            VariableKind::Core {
                density_kg_per_m3, ..
            } => density_kg_per_m3 / 1000.0 * layers * owner.zones[z].area_m2,
            VariableKind::Taper { taper, station } => {
                let t = &owner.tapers[*taper];
                let start = if *station == 0 {
                    owner.range_m.0
                } else {
                    stations[*station]
                };
                let end = stations
                    .get(station + 1)
                    .copied()
                    .unwrap_or(owner.range_m.1);
                t.ply_thickness_mm
                    * t.density_g_per_cm3
                    * layers
                    * wall_area(perimeters, z, (start, end.max(start)))
            }
            VariableKind::CoreMaterial { .. } | VariableKind::WebPosition { .. } => 0.0,
        };
        owner.variables[i].unit_mass_kg = unit;
    }
    // zones without area: no variables
    let empty: Vec<usize> = owner
        .zones
        .iter()
        .enumerate()
        .filter(|(_, z)| z.area_m2 <= 0.0)
        .map(|(i, _)| i)
        .collect();
    if !empty.is_empty() {
        for v in &mut owner.variables {
            if v.zone.is_some_and(|z| empty.contains(&z)) {
                v.lower = v.initial;
                v.upper = v.initial;
            }
        }
    }
}

impl Context<'_> {
    /// The working project with the owner's design x.
    pub(super) fn variant(&self, owner: &OwnerPlan, x: &[f64], relaxed: bool) -> Project {
        let mut project = self.working.clone();
        let stacks: Vec<Stack> = (0..owner.zones.len())
            .map(|z| plan::realized_stack(owner, z, x, relaxed, &owner.zones[z].working_stack))
            .collect();
        let laminates = project.laminates.as_mut().expect("laminates present");
        for stack in stacks {
            if let Some(slot) = laminates.stacks.iter_mut().find(|s| s.name == stack.name) {
                *slot = stack;
            }
        }
        if let Some(structure) = super::geometry::owner_structure_mut(&mut project, &owner.key) {
            // web moves are relative to the input: `working` may already
            // hold a design of this owner
            let mut input = self.input.clone();
            if let Some(input) = super::geometry::owner_structure_mut(&mut input, &owner.key) {
                *structure = std::mem::take(input);
            }
            if let (Some(layout), Some(input)) = (
                super::geometry::owner_layout_mut(&mut project, &owner.key),
                super::geometry::owner_layout_mut(&mut input, &owner.key),
            ) {
                *layout = input.clone();
            }
            plan::apply_structure(owner, &mut project, x);
        }
        // derived fuselage segments follow their structure range
        let _ = crate::project::fuselage_segments::resolve(&mut project);
        project
    }

    pub(super) fn evaluate(&self, owner: &OwnerPlan, x: &[f64], relaxed: bool) -> Evaluation {
        self.evaluate_with(owner, x, relaxed, PanelSolve::Full)
    }

    /// [`Self::evaluate`] with the plate factors computed as `solve` says
    /// (recorded linearizations are kept in [`Evaluation::buckling`]).
    ///
    /// With environments: in the search a design is evaluated in the
    /// governing environment of the owner ([`OwnerPlan::environment`]),
    /// with [`Self::all_environments`] (choice of the governing one, check
    /// and repair of the result) in all of them.
    pub(super) fn evaluate_with(
        &self,
        owner: &OwnerPlan,
        x: &[f64],
        relaxed: bool,
        solve: PanelSolve,
    ) -> Evaluation {
        self.evaluate_or_screen(owner, x, relaxed, solve, None)
    }

    /// `screen`: stop at the first violated constraint (see
    /// [`Evaluation::partial`]; the hint of [`buckling::Screen`]).
    fn evaluate_or_screen(
        &self,
        owner: &OwnerPlan,
        x: &[f64],
        relaxed: bool,
        solve: PanelSolve,
        screen: Option<Screening>,
    ) -> Evaluation {
        let variant = self.variant(owner, x, relaxed);
        let Some(set) = &self.base.environments else {
            return self.evaluate_project(owner, &variant, self.base, true, solve, screen);
        };
        let mut result: Option<Evaluation> = None;
        for (k, (base, environment)) in self
            .base
            .all_environments()
            .zip(&set.input.environments)
            .enumerate()
        {
            if !self.all_environments && k != owner.environment {
                continue;
            }
            let evaluation = match at_environment(&variant, environment, "environments") {
                // the frequency limits belong to the first environment, as
                // the modes of the run
                Ok(p) => {
                    let frequencies = k == 0 || !self.all_environments;
                    self.evaluate_project(owner, &p, base, frequencies, solve, screen)
                }
                Err(errors) => Evaluation {
                    failed: errors.first().map(|e| e.to_string()),
                    ..Default::default()
                },
            };
            match &mut result {
                Some(all) => all.add_environment(k, evaluation),
                None => {
                    result = Some(Evaluation {
                        environment: k,
                        ..evaluation
                    })
                }
            }
        }
        result.unwrap_or_default()
    }

    /// Build the decks named by `needed` and run the owner's own one, `name`.
    fn run_own_deck(
        &self,
        name: &str,
        project: &Project,
        derived: &Derived,
        loads: &ResolvedLoads,
        needed: &dyn Fn(&str) -> bool,
    ) -> Result<(Vec<build::ComponentDeck>, DeckRun), String> {
        let decks = build::build_decks_of(project, derived, loads, &self.source, needed)
            .map_err(|e| format!("Deck nicht erzeugt: {}", e.len()))?;
        let deck = decks.iter().find(|d| d.name == name).ok_or("Deck fehlt")?;
        let run = summary::run_deck(deck, &self.options);
        Ok((decks, run))
    }

    /// The derived data with the beam axis of the owner's surface through the
    /// shear centres of the design; None: the axis of `base` stays (prescribed,
    /// or a fuselage segment). The shear centre follows from the walls and
    /// cells, not from the loads: one load case is enough.
    pub(super) fn followed_axis(
        &self,
        owner: &OwnerPlan,
        name: &str,
        project: &Project,
        base: &Built,
    ) -> Result<Option<Derived>, String> {
        let surfaces = [
            ParentComponent::Wing,
            ParentComponent::HorizontalTail,
            ParentComponent::VerticalTail,
        ];
        let computed = |parent: &ParentComponent| {
            let geometry = base.derived.surface(*parent);
            geometry.is_some_and(|g| matches!(g.shear_center, ShearCenterLine::Computed { .. }))
        };
        if !surfaces.iter().any(|p| p.key() == owner.key && computed(p)) {
            return Ok(None);
        }
        let loads = base.loads.first_cases();
        let own = |deck: &str| deck == name;
        let (_, run) = self.run_own_deck(name, project, &base.derived, &loads, &own)?;
        Ok(shear_center::follow(&base.derived, &run))
    }

    /// Evaluate the variant project of one environment; `base`: the build
    /// of that environment (loads, derived data).
    #[allow(clippy::too_many_arguments)]
    fn evaluate_project(
        &self,
        owner: &OwnerPlan,
        project: &Project,
        base: &Built,
        frequencies: bool,
        solve: PanelSolve,
        screen: Option<Screening>,
    ) -> Evaluation {
        let derived = &base.derived;
        // no load case in this environment: nothing to fulfil, only the
        // geometry and the masses
        let evaluated =
            |run: &DeckRun| !base.is_not_evaluated(&deck_key(run.deck.kind, &run.deck.name));
        let mut evaluation = Evaluation::default();
        let j = self.safety_factor;
        let reject = |panels: &[buckling::PanelResult]| {
            let points = buckling_points(panels, owner, j);
            let limit = screen.map_or(REJECTED_UTILIZATION, |s| s.rejected_above());
            points.iter().flatten().any(|p| p.1 > limit)
        };
        let records = solve.records();
        let solve = match screen {
            Some(s) => PanelSolve::Screen(buckling::Screen {
                reject: &reject,
                hint: s.hint,
                base: s.base,
            }),
            None => solve,
        };
        match &owner.target {
            Target::Deck(name) => {
                // the beam axis follows the webs and walls of the design
                let built = self
                    .followed_axis(owner, name, project, base)
                    .and_then(|followed| {
                        let derived = followed.as_ref().unwrap_or(derived);
                        let needed = |deck: &str| owner.needs_deck(name, deck);
                        self.run_own_deck(name, project, derived, &base.loads, &needed)
                    });
                // a section without a result has no margins: not a design that
                // holds every constraint
                let unsolved =
                    |run: &DeckRun| run.output.sections.iter().find_map(|s| s.error.clone());
                let (decks, run) = match built {
                    Ok(b) => b,
                    Err(e) => {
                        evaluation.failed = Some(e);
                        return evaluation;
                    }
                };
                // the deck and the carry-through decks on the same zones
                let mut runs = vec![run];
                for companion in &owner.companions {
                    let Some(deck) = decks.iter().find(|d| d.name == companion.deck) else {
                        evaluation.failed = Some("Deck fehlt".into());
                        return evaluation;
                    };
                    runs.push(summary::run_deck(deck, &self.options));
                }
                if let Some(error) = runs.iter().find_map(unsolved) {
                    evaluation.failed = Some(error);
                    return evaluation;
                }
                let checked: std::borrow::Cow<[DeckRun]> = if runs.iter().all(evaluated) {
                    (&runs).into()
                } else {
                    let list: Vec<_> = runs.iter().filter(|r| evaluated(r)).cloned().collect();
                    list.into()
                };
                let plies = self.plies(project, &[], &checked);
                let mut strength: Vec<Vec<StrengthPoint>> = vec![Vec::new(); owner.zones.len()];
                let mut foreign: Vec<StrengthPoint> = Vec::new();
                for run in checked.iter() {
                    let output = &run.output;
                    let title = |n: usize| summary::case_title(output, n);
                    let (zones, others) = zone_points(&output.sections, owner, j);
                    for (z, list) in zones.into_iter().enumerate() {
                        strength[z].extend(
                            list.into_iter()
                                .map(|(s, u, case, y)| (s, u, case.and_then(title), y)),
                        );
                    }
                    foreign.extend(
                        others
                            .into_iter()
                            .map(|(s, u, case, y)| (s, u, case.and_then(title), y)),
                    );
                }
                // the carry-through floor in its wing zone
                let floor = owner
                    .floor
                    .as_ref()
                    .filter(|f| !base.is_not_evaluated(&format!("fuselage/{}", f.deck)));
                if let Some(floor) = floor {
                    let Some(deck) = decks.iter().find(|d| d.name == floor.deck) else {
                        evaluation.failed = Some("Deck fehlt".into());
                        return evaluation;
                    };
                    let run = summary::run_deck(deck, &self.options);
                    let output = &run.output;
                    let title = |n: usize| summary::case_title(output, n);
                    strength[floor.zone].extend(
                        floor_points(&output.sections, &floor.segment_shells, j)
                            .into_iter()
                            .map(|(s, u, case, y)| (s, u, case.and_then(title), y)),
                    );
                }
                if self.considered.has(MarginCheck::SectionStrength) {
                    evaluation.responses = point_responses(owner, strength, ConstraintId::Strength);
                    evaluation.responses.extend(foreign_response(&foreign));
                }
                let plies = point_responses(owner, ply_points(&plies, owner, j), ConstraintId::Ply);
                // the panels take nearly all the time: not for a design that
                // is rejected for its strength
                let too_weak = evaluation.responses.iter().chain(&plies);
                let rejected = screen.is_some()
                    && too_weak.map(|r| r.g).fold(0.0, f64::min) < -REJECTED_UTILIZATION.ln();
                let report = if rejected {
                    buckling::BucklingReport::default()
                } else {
                    buckling::evaluate_parts_with(
                        project,
                        derived,
                        &[],
                        &checked,
                        solve,
                        self.considered.buckling_modes(),
                    )
                };
                evaluation.responses.extend(point_responses(
                    owner,
                    buckling_points(&report.panels, owner, j),
                    ConstraintId::Buckling,
                ));
                evaluation.responses.extend(plies);
                let stiffness = super::super::stiffness::evaluate(project, &checked);
                evaluation.stiffness = owner
                    .targets
                    .iter()
                    .map(|t| {
                        stiffness
                            .iter()
                            .find(|s| &s.name == t)
                            .and_then(|s| s.ratio)
                    })
                    .collect();
                for (t, ratio) in evaluation.stiffness.iter().enumerate() {
                    if let Some(r) = ratio {
                        evaluation.responses.push(Response {
                            id: ConstraintId::Stiffness(t),
                            g: r.ln(),
                            points: Vec::new(),
                        });
                    }
                }
                drop(checked);
                if frequencies && owner.frequencies && !self.frequency_limits.is_empty() {
                    let mut all: Vec<DeckRun> = self
                        .runs
                        .iter()
                        .filter(|r| !runs.iter().any(|n| n.deck.name == r.deck.name))
                        .cloned()
                        .collect();
                    all.extend(runs.iter().cloned());
                    let report = modes::evaluate(base, &all, &self.modes_options);
                    for (f, limit) in self.frequency_limits.iter().enumerate() {
                        if let Some(value) = frequency_value(&report, limit) {
                            evaluation.responses.push(Response {
                                id: ConstraintId::Frequency(f),
                                g: (value / limit.limit).ln(),
                                points: Vec::new(),
                            });
                        }
                    }
                }
                (evaluation.perimeters, evaluation.adjacent) =
                    zone_geometry(runs.iter().flat_map(|r| &r.output.sections), owner);
                evaluation.runs = runs;
                if records {
                    evaluation.buckling = Some(std::sync::Arc::new(report));
                }
            }
            Target::Surface(parent, index) => {
                let sets: Vec<control::SurfaceLoadSet> = base
                    .loads
                    .control_surfaces
                    .iter()
                    .filter(|s| s.parent == *parent && s.index == *index)
                    .cloned()
                    .collect();
                let surfaces = control::analyze(project, derived, &sets, &self.options.params);
                let Some(surface) = surfaces.first() else {
                    evaluation.failed = Some("Ruder ohne Lastfälle".into());
                    return evaluation;
                };
                if let Some(error) = surface.stations.iter().find_map(|s| s.error.clone()) {
                    evaluation.failed = Some(error);
                    return evaluation;
                }
                let buckling_modes = self.considered.buckling_modes();
                let report = buckling::evaluate_parts_with(
                    project,
                    derived,
                    &surfaces,
                    &[],
                    solve,
                    buckling_modes,
                );
                let checked = !base.is_not_evaluated(&surface_key(surface));
                let sections: Vec<SectionOut> = surface
                    .sections
                    .iter()
                    .enumerate()
                    .map(|(i, s)| crate::output::json::section_output(i, s))
                    .collect();
                let title = |n: usize| {
                    n.checked_sub(1)
                        .and_then(|k| surface.cases.get(k))
                        .map(|c| c.case.title.clone())
                };
                let map = |list: Vec<SectionPoint>| -> Vec<StrengthPoint> {
                    list.into_iter()
                        .map(|(s, u, case, y)| (s, u, case.and_then(title), y))
                        .collect()
                };
                let (zones, others) = zone_points(&sections, owner, j);
                let strength: Vec<Vec<StrengthPoint>> = zones.into_iter().map(map).collect();
                if self.considered.has(MarginCheck::SectionStrength) {
                    evaluation.responses = point_responses(owner, strength, ConstraintId::Strength);
                    evaluation.responses.extend(foreign_response(&map(others)));
                }
                evaluation.responses.extend(point_responses(
                    owner,
                    buckling_points(&report.panels, owner, j),
                    ConstraintId::Buckling,
                ));
                let plies = self.plies(project, &surfaces, &[]);
                evaluation.responses.extend(point_responses(
                    owner,
                    ply_points(&plies, owner, j),
                    ConstraintId::Ply,
                ));
                if !checked {
                    evaluation.responses.clear();
                }
                (evaluation.perimeters, evaluation.adjacent) = zone_geometry(&sections, owner);
                if records {
                    evaluation.buckling = Some(std::sync::Arc::new(report));
                }
            }
        }
        evaluation.partial = screen.is_some() && evaluation.violation() > VIOLATION_NOISE;
        evaluation.zone_masses_kg = zone_masses(project, owner, &evaluation.perimeters);
        evaluation.mass_kg = evaluation.zone_masses_kg.iter().sum();
        evaluation
    }

    /// The per-ply results of the considered checks (first-ply failure,
    /// damage tolerance).
    fn plies(
        &self,
        project: &Project,
        surfaces: &[control::SurfaceResult],
        runs: &[DeckRun],
    ) -> Vec<crate::project::ply_strength::ZonePly> {
        let mut plies = Vec::new();
        if self.considered.has(MarginCheck::PlyStrength) {
            plies = crate::project::ply_strength::zone_plies(project, surfaces, runs);
        }
        if self.considered.has(MarginCheck::DamageTolerance) {
            plies.extend(crate::project::damage_tolerance::zone_plies(
                project, surfaces, runs,
            ));
        }
        plies
    }

    /// Evaluate several designs in parallel (results in input order).
    pub(super) fn evaluate_many(
        &self,
        owner: &OwnerPlan,
        points: &[Vec<f64>],
        relaxed: bool,
    ) -> Vec<Evaluation> {
        self.evaluate_many_with(owner, points, relaxed, PanelSolve::Full)
    }

    /// Which grid designs hold? Those that do are evaluated completely, the
    /// others only up to a violated constraint ([`Evaluation::partial`]). With
    /// the recorded report of a similar design (`base`) most of the others are
    /// found without solving the panels that did not change.
    pub(super) fn screen_many(
        &self,
        owner: &OwnerPlan,
        points: &[Vec<f64>],
        hint: &AtomicUsize,
        base: Option<&buckling::BucklingReport>,
    ) -> Vec<Evaluation> {
        let screen = |x: &[f64], base| {
            let screening = Screening { hint, base };
            self.evaluate_or_screen(owner, x, false, PanelSolve::Full, Some(screening))
        };
        in_parallel(points, |x| {
            if base.is_some() {
                let predicted = screen(x, base);
                let smallest = predicted.responses.iter().map(|r| r.g);
                if smallest.fold(0.0, f64::min) < -REJECTED_PREDICTION.ln() {
                    return predicted;
                }
            }
            screen(x, None)
        })
    }

    /// [`Self::evaluate_many`] with the plate factors computed as `solve`
    /// says.
    pub(super) fn evaluate_many_with(
        &self,
        owner: &OwnerPlan,
        points: &[Vec<f64>],
        relaxed: bool,
        solve: PanelSolve,
    ) -> Vec<Evaluation> {
        in_parallel(points, |x| self.evaluate_with(owner, x, relaxed, solve))
    }
}

/// Evaluate designs on [`super::PARALLEL_EVALUATIONS`] threads (results in
/// input order, without the deck runs).
fn in_parallel(
    points: &[Vec<f64>],
    evaluate: impl Fn(&[f64]) -> Evaluation + Sync,
) -> Vec<Evaluation> {
    parallel_map(super::PARALLEL_EVALUATIONS, points.len(), |i| {
        let mut e = evaluate(&points[i]);
        e.runs = Vec::new();
        e
    })
}

/// `task` of 0 to `count` - 1 on at most `threads` threads; the results in this
/// order, whatever thread was faster.
pub(super) fn parallel_map<T: Send>(
    threads: usize,
    count: usize,
    task: impl Fn(usize) -> T + Sync,
) -> Vec<T> {
    let next = AtomicUsize::new(0);
    let threads = threads.min(count).max(1);
    let mut results: Vec<(usize, T)> = std::thread::scope(|scope| {
        let workers: Vec<_> = (0..threads)
            .map(|_| {
                scope.spawn(|| {
                    let mut done = Vec::new();
                    loop {
                        let i = next.fetch_add(1, Ordering::Relaxed);
                        if i >= count {
                            break;
                        }
                        done.push((i, task(i)));
                    }
                    done
                })
            })
            .collect();
        workers
            .into_iter()
            .flat_map(|w| w.join().expect("optimizer worker"))
            .collect()
    });
    results.sort_by_key(|(i, _)| *i);
    results.into_iter().map(|(_, r)| r).collect()
}
