//! Aerodynamic section values from the contours of the project: lift slope,
//! moment without lift and moment of the control surfaces, computed on
//! demand with the section solver ([`crate::aero::polar`]) and entered into
//! the project. The load calculation only reads the entered values
//! (docs/PROJECT.md "Section values from the contour").
//!
//! A split airfoil (main element and extended Fowler flap) on the span of
//! a flap gives the effective angle and the moment of the wing distribution
//! of that flap (docs/PROJECT.md "Split airfoils").

use super::airfoils;
use super::derive::core_planform;
use super::model::{ControlSurface, ParentComponent, Project, SectionValuesBasis};
use crate::aero::polar::{
    flap_polar, section_polar, solver, split_polar, Contour, Flap, FlapPolar, Flow, PolarError,
    SectionPolar, SplitPolar,
};
use crate::input::json::model::{CmHalf, ProfilePoint, SpanValue, Step};
use std::borrow::Cow;
use std::f64::consts::PI;

/// Speed of the Reynolds number: the cruising speed, where the gusts and the
/// trim loads are sized.
pub const SPEED: &str = "VC";
/// Speed of the Reynolds number of a split airfoil: the flap speed, where
/// the cases with extended flaps are sized.
pub const FLAP_SPEED: &str = "VF";
/// Kinematic viscosity of air at sea level, ISA [m²/s]. Higher up the
/// Reynolds number is lower; the values change little with it (some per cent
/// per factor 2).
const KINEMATIC_VISCOSITY_M2_S: f64 = 1.4607e-5;
const KMH_PER_M_S: f64 = 3.6;
/// Most sections computed per surface (root, middle, tip): each takes about
/// a second.
const MAX_SECTIONS: usize = 3;
/// Deflection of the control surface [deg], to both sides: in the linear
/// range, larger than the step of the solver.
const DEFLECTION_DEG: f64 = 10.0;
/// Moment coefficients below this are the scatter of a symmetric contour [-].
const SYMMETRIC_MOMENT: f64 = 1e-3;
/// Differences of the moment coefficient along the span below this give one
/// number instead of a table [-].
const CONSTANT_MOMENT: f64 = 1e-3;

/// Largest effectiveness over the one of the thin airfoil [-]: viscosity
/// lowers it, so a higher one is an outlier of the solver.
const LARGEST_EFFECTIVENESS: f64 = 1.1;

/// A computed section.
#[derive(Clone, Debug, PartialEq)]
pub struct SectionResult {
    pub name: String,
    pub y_m: f64,
    pub reynolds: f64,
    pub polar: SectionPolar,
}

/// The computed values of a control surface.
#[derive(Clone, Debug, PartialEq)]
pub struct ControlResult {
    pub name: String,
    /// Entered and computed moment per degree of effective angle [1/deg]
    /// (`cm_slope_per_deg`).
    pub entered_cm_slope_per_deg: Option<f64>,
    pub cm_slope_per_deg: f64,
    /// Effective angle per deflection [-].
    pub effectiveness: f64,
    pub reliable: bool,
}

/// The effective angle and moment of a wing distribution from a split
/// airfoil.
#[derive(Clone, Debug, PartialEq)]
pub struct DistributionResult {
    /// Name of the distribution.
    pub name: String,
    /// Name of the split airfoil.
    pub airfoil: String,
    /// Span station of the sections [m]: middle of the flap.
    pub y_m: f64,
    pub reynolds: f64,
    pub entered_angle_deg: Option<f64>,
    /// Lift of the extended flap at zero angle of attack over the lift
    /// slope of the retracted section [deg].
    pub angle_deg: f64,
    pub entered_cm_slope_per_deg: Option<f64>,
    /// Moment of the extended flap per degree of effective angle, the sign
    /// of `cm_slope_per_deg` [1/deg].
    pub cm_slope_per_deg: f64,
    pub reliable: bool,
}

/// The computed values of a lifting surface.
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceResult {
    pub component: ParentComponent,
    pub sections: Vec<SectionResult>,
    pub entered_lift_slope_fraction: Option<f64>,
    /// Mean of the sections, weighted with the chord.
    pub lift_slope_fraction: f64,
    pub entered_moment: Option<CmHalf>,
    /// `profile_cm_half`; `None` for the fin, which has no such input.
    pub moment: Option<CmHalf>,
    pub controls: Vec<ControlResult>,
    /// Wing distributions of a flap with a split airfoil.
    pub distributions: Vec<DistributionResult>,
}

impl SurfaceResult {
    /// All states behind the values are reliable.
    pub fn reliable(&self) -> bool {
        self.sections.iter().all(|s| s.polar.reliable)
            && self.controls.iter().all(|c| c.reliable)
            && self.distributions.iter().all(|d| d.reliable)
    }

    /// The note entered beside the values.
    fn basis(&self) -> SectionValuesBasis {
        let n = self.sections.len().max(1) as f64;
        let mean = self.sections.iter().map(|s| s.reynolds).sum::<f64>() / n;
        SectionValuesBasis {
            solver: solver().name().to_string(),
            reynolds_number: (mean / 1e5).round() * 1e5,
            reliable: self.reliable(),
            kept: Vec::new(),
        }
    }
}

fn rounded(value: f64, decimals: i32) -> f64 {
    let step = 10f64.powi(decimals);
    // "+ 0.0": no negative zero in the file
    (value * step).round() / step + 0.0
}

pub(super) fn contour(points: &[ProfilePoint]) -> Result<Contour, PolarError> {
    Contour::new(
        points
            .iter()
            .map(|p| [p.x_pct / 100.0, p.y_pct / 100.0])
            .collect(),
    )
}

/// A surface reduced to what the section values need.
struct Parent<'a> {
    component: ParentComponent,
    structure: Cow<'a, [Step]>,
    /// Control surfaces the solver can compute: plain ones. A flap on tracks
    /// (`nested`) has a slot and moves aft.
    controls: Vec<&'a ControlSurface>,
    chord: Box<dyn Fn(f64) -> f64 + Sync + 'a>,
    half_span_m: f64,
    lift_slope: Option<f64>,
    /// Outer option: has the surface this input?
    moment: Option<Option<CmHalf>>,
}

fn plain(surfaces: &[ControlSurface]) -> Vec<&ControlSurface> {
    surfaces.iter().filter(|s| !s.nested).collect()
}

fn parents(project: &Project) -> Vec<Parent<'_>> {
    let components = &project.components;
    let wing = (ParentComponent::Wing, Some(&components.wing));
    let tail = (
        ParentComponent::HorizontalTail,
        components.horizontal_tail.as_ref(),
    );
    let mut parents: Vec<Parent> = [wing, tail]
        .into_iter()
        .filter_map(|(component, surface)| Some((component, surface?)))
        .map(|(component, surface)| {
            let planform = core_planform(&surface.planform);
            Parent {
                component,
                structure: airfoils::structure_with_profiles(project, surface),
                controls: plain(&surface.control_surfaces),
                half_span_m: surface.planform.chord.last().map_or(0.0, |p| p.y_m),
                chord: Box::new(move |y| planform.chord_at(y).0),
                lift_slope: Some(surface.lift_slope_fraction_of_2pi),
                moment: Some(surface.planform.profile_cm_half.clone()),
            }
        })
        .collect();
    if let Some(fin) = &components.vertical_tail {
        parents.push(Parent {
            component: ParentComponent::VerticalTail,
            structure: airfoils::structure_with_profiles(project, fin),
            controls: plain(&fin.control_surfaces),
            half_span_m: fin.height_m,
            chord: Box::new(|h| fin.chord_at(h).0),
            lift_slope: fin.lift_slope_fraction_of_2pi,
            moment: None,
        });
    }
    parents
}

/// The different contours of a surface, each with the first station it is
/// used at.
pub(crate) fn contours(structure: &[Step]) -> Vec<(f64, &str, &[ProfilePoint])> {
    let mut found: Vec<(f64, &str, &[ProfilePoint])> = Vec::new();
    let mut open: Option<(&str, &[ProfilePoint])> = None;
    for step in structure {
        match step {
            Step::Profile(p) => open = Some((&p.name, &p.points)),
            Step::WingSections(s) => {
                if let (Some((name, points)), Some(&y)) = (open.take(), s.stations_m.first()) {
                    if found.last().is_none_or(|f| f.2 != points) {
                        found.push((y, name, points));
                    }
                }
            }
            _ => {}
        }
    }
    // one contour without stations behind it counts for the whole surface
    if let (true, Some((name, points))) = (found.is_empty(), open) {
        found.push((0.0, name, points));
    }
    found
}

/// Root, middle and tip of a list.
pub(super) fn picked<T: Clone>(all: &[T]) -> Vec<T> {
    if all.len() <= MAX_SECTIONS {
        return all.to_vec();
    }
    (0..MAX_SECTIONS)
        .map(|k| all[k * (all.len() - 1) / (MAX_SECTIONS - 1)].clone())
        .collect()
}

fn moment(sections: &[SectionResult], half_span_m: f64) -> CmHalf {
    let value = |s: &SectionResult| {
        let cm = s.polar.moment_coefficient;
        if cm.abs() < SYMMETRIC_MOMENT {
            0.0
        } else {
            rounded(cm, 4)
        }
    };
    let values: Vec<f64> = sections.iter().map(value).collect();
    let (low, high) = values
        .iter()
        .fold((f64::MAX, f64::MIN), |r, v| (r.0.min(*v), r.1.max(*v)));
    if high - low < CONSTANT_MOMENT {
        return CmHalf::Constant(rounded(values.iter().sum::<f64>() / values.len() as f64, 4));
    }
    let last = values.len() - 1;
    CmHalf::Table(
        sections
            .iter()
            .zip(values)
            .enumerate()
            .map(|(k, (s, value))| SpanValue {
                y_m: match k {
                    0 => 0.0,
                    k if k == last => half_span_m,
                    _ => s.y_m,
                },
                value,
            })
            .collect(),
    )
}

/// Effectiveness of a plain flap on the thin airfoil (Glauert), hinge at
/// `hinge` [chord].
fn thin_airfoil_effectiveness(hinge: f64) -> f64 {
    let t = (1.0 - 2.0 * hinge).acos();
    1.0 - (t - t.sin()) / PI
}

/// Moment per degree of effective angle and effectiveness: the angle that
/// gives the same lift without deflection is the effective one.
fn control_values(flap: &FlapPolar, lift_slope_per_rad: f64) -> (f64, f64) {
    let effectiveness = flap.lift_slope_per_rad / lift_slope_per_rad;
    let per_effective_rad = -flap.moment_slope_per_rad / effectiveness;
    (rounded(per_effective_rad * PI / 180.0, 4), effectiveness)
}

/// Reynolds number with a chord at a speed at sea level.
pub(super) fn reynolds_at(speed_kmh: f64, chord_m: f64) -> f64 {
    speed_kmh / KMH_PER_M_S * chord_m / KINEMATIC_VISCOSITY_M2_S
}

/// Reynolds number with a chord at the speed [`SPEED`] at sea level; None
/// without this speed.
pub fn reynolds(project: &Project, chord_m: f64) -> Option<f64> {
    let speed_m_s = project.speeds_kmh.get(SPEED)? / KMH_PER_M_S;
    Some(speed_m_s * chord_m / KINEMATIC_VISCOSITY_M2_S)
}

/// A wing distribution of a flap whose span carries a split airfoil.
pub(super) struct Split {
    pub distribution: usize,
    pub airfoil: String,
    pub y_m: f64,
    /// Main element and extended flap at `y_m`.
    pub elements: Result<[Contour; 2], PolarError>,
    /// The retracted section at `y_m`.
    pub clean: Option<Contour>,
    /// At [`FLAP_SPEED`]; None without this speed.
    pub flow: Option<Flow>,
}

/// The flap distribution of the flap cases
/// (`load_cases.regulation.wing.flap_distribution`) when its control
/// surface has a split airfoil in the middle of its span. Only this one:
/// the split airfoil is the extended flap, other positions of the same
/// flap (reflex) are not.
pub(super) fn split_flaps(project: &Project) -> Vec<Split> {
    let wing = &project.components.wing;
    let stations = &wing.airfoil_stations;
    let planform = core_planform(&wing.planform);
    let speed = project.speeds_kmh.get(FLAP_SPEED);
    let flap_cases = project
        .load_cases
        .regulation
        .as_ref()
        .and_then(|r| r.wing.flap_distribution.as_deref());
    wing.alpha_distributions
        .iter()
        .enumerate()
        .filter(|(_, d)| Some(d.name.as_str()) == flap_cases)
        .filter_map(|(distribution, d)| {
            let surface = d
                .control_surface
                .as_ref()?
                .joined(&wing.control_surfaces)
                .ok()?;
            let y_m = 0.5 * (surface.y_start_m + surface.y_end_m);
            let elements = airfoils::elements_at(project, stations, y_m)?;
            let inner = stations.iter().rev().find(|s| s.y_m <= y_m)?;
            let clean = airfoils::contour_at(project, stations, y_m)
                .and_then(|c| Contour::new(c.points).ok());
            let flow = speed.map(|v| Flow {
                reynolds: reynolds_at(*v, planform.chord_at(y_m).0),
                mach: 0.0,
            });
            Some(Split {
                distribution,
                airfoil: inner.airfoil.clone(),
                y_m,
                elements,
                clean,
                flow,
            })
        })
        .collect()
}

/// Effective angle and moment per degree of it from the extended flap and
/// the retracted section at zero angle of attack.
fn distribution_values(extended: &SplitPolar, clean: &SectionPolar) -> (f64, f64) {
    // the retracted section at zero angle of attack
    let lift = -clean.lift_slope_per_rad * clean.zero_lift_angle_rad;
    let moment = clean.moment_coefficient + (0.25 - clean.neutral_point_fraction) * lift;
    let angle_rad = (extended.lift_coefficient - lift) / clean.lift_slope_per_rad;
    let angle_deg = angle_rad * 180.0 / PI;
    (
        rounded(angle_deg, 2),
        rounded(-(extended.moment_coefficient - moment) / angle_deg, 4),
    )
}

fn distribution_result(project: &Project, d: &Split) -> Result<DistributionResult, String> {
    let wing = &project.components.wing;
    let entered = &wing.alpha_distributions[d.distribution];
    let failed = |e: PolarError| format!("Flügel, {} ({}): {e}", entered.name, d.airfoil);
    let flow = d.flow.ok_or_else(|| {
        format!("speeds_kmh.{FLAP_SPEED} fehlt (für die Reynoldszahl der Klappe)")
    })?;
    let elements = d.elements.as_ref().map_err(|e| failed(e.clone()))?;
    let clean = d
        .clean
        .as_ref()
        .ok_or_else(|| failed(PolarError("no retracted contour".into())))?;
    let extended = split_polar(solver(), elements, flow).map_err(failed)?;
    let retracted = section_polar(solver(), clean, flow).map_err(failed)?;
    let (angle_deg, cm_slope_per_deg) = distribution_values(&extended, &retracted);
    Ok(DistributionResult {
        name: entered.name.clone(),
        airfoil: d.airfoil.clone(),
        y_m: d.y_m,
        reynolds: flow.reynolds,
        entered_angle_deg: entered.effective_angle_deg,
        angle_deg,
        entered_cm_slope_per_deg: entered.flap_cm_slope_per_deg,
        cm_slope_per_deg,
        reliable: extended.reliable && retracted.reliable,
    })
}

/// The result of a thread; its panic goes on.
fn join<T>(handle: std::thread::ScopedJoinHandle<'_, T>) -> T {
    handle
        .join()
        .unwrap_or_else(|e| std::panic::resume_unwind(e))
}

/// Section values of every surface with a contour, incompressible (the
/// lattice applies the Mach number). Changes nothing in the project.
pub fn compute(project: &Project) -> Result<Vec<SurfaceResult>, String> {
    let speed = project
        .speeds_kmh
        .get(SPEED)
        .ok_or_else(|| format!("speeds_kmh.{SPEED} fehlt (für die Reynoldszahl)"))?
        / KMH_PER_M_S;
    let parents: Vec<Parent> = parents(project)
        .into_iter()
        .filter(|p| !contours(&p.structure).is_empty())
        .collect();
    let split = split_flaps(project);
    let (mut surfaces, distributions) = std::thread::scope(|scope| {
        let threads: Vec<_> = parents
            .iter()
            .map(|p| scope.spawn(|| surface(p, speed)))
            .collect();
        let flaps: Vec<_> = split
            .iter()
            .map(|d| scope.spawn(|| distribution_result(project, d)))
            .collect();
        (
            threads
                .into_iter()
                .map(join)
                .collect::<Result<Vec<_>, String>>(),
            flaps
                .into_iter()
                .map(join)
                .collect::<Result<Vec<_>, String>>(),
        )
    });
    let distributions = distributions?;
    if let Some(wing) = surfaces
        .iter_mut()
        .flatten()
        .find(|s| s.component == ParentComponent::Wing)
    {
        wing.distributions = distributions;
    }
    surfaces
}

fn surface(parent: &Parent, speed_m_s: f64) -> Result<SurfaceResult, String> {
    let failed = |what: &str, e: PolarError| format!("{}, {what}: {e}", parent.component.label());
    let flow = |y: f64| Flow {
        reynolds: speed_m_s * (parent.chord)(y) / KINEMATIC_VISCOSITY_M2_S,
        mach: 0.0,
    };
    let mut all = contours(&parent.structure);
    // one contour stands for the whole surface: Reynolds number of the middle
    if let [only] = all.as_mut_slice() {
        only.0 = 0.5 * parent.half_span_m;
    }
    let section = |&(y_m, name, points): &(f64, &str, &[ProfilePoint])| {
        contour(points)
            .and_then(|c| section_polar(solver(), &c, flow(y_m)))
            .map(|polar| SectionResult {
                name: name.to_string(),
                y_m,
                reynolds: flow(y_m).reynolds,
                polar,
            })
            .map_err(|e| failed(name, e))
    };
    let control = |control: &ControlSurface| {
        let y = 0.5 * (control.y_start_m + control.y_end_m);
        let (_, name, points) = all.iter().rev().find(|c| c.0 <= y).unwrap_or(&all[0]);
        let flap = Flap {
            hinge: control.hinge_fraction(y, (parent.chord)(y)),
            deflection_rad: DEFLECTION_DEG * PI / 180.0,
        };
        contour(points)
            .and_then(|c| flap_polar(solver(), &c, flap, flow(y)))
            .map_err(|e| failed(&format!("{name}, {}", control.name), e))
    };
    let picked = picked(&all);
    // the sections do not depend on each other; the order of the results is
    // the one of the lists
    let (sections, controls) = std::thread::scope(|scope| {
        let sections: Vec<_> = picked.iter().map(|p| scope.spawn(|| section(p))).collect();
        let controls: Vec<_> = parent
            .controls
            .iter()
            .map(|c| scope.spawn(|| control(c)))
            .collect();
        (
            sections
                .into_iter()
                .map(|h| h.join().unwrap_or_else(|e| std::panic::resume_unwind(e)))
                .collect::<Result<Vec<_>, String>>(),
            controls
                .into_iter()
                .map(|h| h.join().unwrap_or_else(|e| std::panic::resume_unwind(e)))
                .collect::<Result<Vec<_>, String>>(),
        )
    });
    let (sections, flaps) = (sections?, controls?);
    let weight: f64 = sections.iter().map(|s| (parent.chord)(s.y_m)).sum();
    let slope = sections
        .iter()
        .map(|s| (parent.chord)(s.y_m) * s.polar.lattice_lift_slope_per_rad / (2.0 * PI))
        .sum::<f64>()
        / weight;
    let controls = parent
        .controls
        .iter()
        .zip(flaps)
        .map(|(control, flap)| {
            let y = 0.5 * (control.y_start_m + control.y_end_m);
            let hinge = control.hinge_fraction(y, (parent.chord)(y));
            let (cm_slope_per_deg, effectiveness) = control_values(&flap, 2.0 * PI * slope);
            ControlResult {
                name: control.name.clone(),
                entered_cm_slope_per_deg: control.cm_slope_per_deg,
                cm_slope_per_deg,
                effectiveness,
                reliable: flap.reliable
                    && effectiveness < LARGEST_EFFECTIVENESS * thin_airfoil_effectiveness(hinge),
            }
        })
        .collect();
    Ok(SurfaceResult {
        component: parent.component,
        lift_slope_fraction: rounded(slope, 3),
        entered_lift_slope_fraction: parent.lift_slope,
        moment: parent
            .moment
            .as_ref()
            .map(|_| moment(&sections, parent.half_span_m)),
        entered_moment: parent.moment.clone().flatten(),
        sections,
        controls,
        distributions: Vec::new(),
    })
}

/// Enters all values, see [`apply_except`].
pub fn apply(project: &mut Project, results: &[SurfaceResult]) {
    apply_except(project, results, &[]);
}

/// Enters the values and the note where they come from. A control surface
/// without a moment term keeps none. The values named in `keep`
/// ([`ValueChange::id`]) stay as entered; the note lists them. A surface
/// all of whose values stay is left alone.
pub fn apply_except(project: &mut Project, results: &[SurfaceResult], keep: &[String]) {
    let kept = |component: ParentComponent, part: Option<&str>, quantity: Quantity| {
        keep.contains(&value_id(component, part, quantity))
    };
    let basis = |result: &SurfaceResult| -> Option<SectionValuesBasis> {
        let changes = changes(std::slice::from_ref(result));
        let (kept, entered): (Vec<_>, Vec<_>) = changes
            .iter()
            .filter(|c| c.applied)
            .partition(|c| keep.contains(&c.id()));
        let prefix = format!("{}/", result.component.key());
        (kept.is_empty() || !entered.is_empty()).then(|| SectionValuesBasis {
            kept: kept
                .iter()
                .map(|c| c.id().trim_start_matches(&prefix).to_string())
                .collect(),
            ..result.basis()
        })
    };
    let controls =
        |surfaces: &mut [ControlSurface], component: ParentComponent, results: &[ControlResult]| {
            for surface in surfaces.iter_mut() {
                if kept(component, Some(&surface.name), Quantity::ControlMoment) {
                    continue;
                }
                let result = results.iter().find(|r| r.name == surface.name);
                if let (Some(value), Some(result)) = (&mut surface.cm_slope_per_deg, result) {
                    *value = result.cm_slope_per_deg;
                }
            }
        };
    let components = &mut project.components;
    for result in results {
        let component = result.component;
        let kept_here = |quantity| kept(component, None, quantity);
        let surface = match component {
            ParentComponent::Wing => Some(&mut components.wing),
            ParentComponent::HorizontalTail => components.horizontal_tail.as_mut(),
            ParentComponent::VerticalTail => {
                if let Some(fin) = &mut components.vertical_tail {
                    if fin.lift_slope_fraction_of_2pi.is_some() && !kept_here(Quantity::LiftSlope) {
                        fin.lift_slope_fraction_of_2pi = Some(result.lift_slope_fraction);
                    }
                    controls(&mut fin.control_surfaces, component, &result.controls);
                    if let Some(basis) = basis(result) {
                        fin.section_values = Some(basis);
                    }
                }
                None
            }
        };
        if let Some(surface) = surface {
            for d in &result.distributions {
                let entered = surface.alpha_distributions.iter_mut();
                if let Some(entered) = entered.into_iter().find(|e| e.name == d.name) {
                    if !kept(component, Some(&d.name), Quantity::FlapAngle) {
                        entered.effective_angle_deg = Some(d.angle_deg);
                    }
                    if !kept(component, Some(&d.name), Quantity::FlapMoment) {
                        entered.flap_cm_slope_per_deg = Some(d.cm_slope_per_deg);
                    }
                }
            }
            if !kept_here(Quantity::LiftSlope) {
                surface.lift_slope_fraction_of_2pi = result.lift_slope_fraction;
            }
            if !kept_here(Quantity::Moment) {
                surface.planform.profile_cm_half = result.moment.clone();
            }
            controls(&mut surface.control_surfaces, component, &result.controls);
            if let Some(basis) = basis(result) {
                surface.section_values = Some(basis);
            }
        }
    }
}

/// A quantity [`apply`] enters.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Quantity {
    /// `lift_slope_fraction_of_2pi` [-].
    LiftSlope,
    /// `profile_cm_half` [-].
    Moment,
    /// `cm_slope_per_deg` of a control surface [1/deg].
    ControlMoment,
    /// `effective_angle_deg` of a wing distribution [deg].
    FlapAngle,
    /// `flap_cm_slope_per_deg` of a wing distribution [1/deg].
    FlapMoment,
}

impl Quantity {
    /// Field in the project file.
    pub fn key(self) -> &'static str {
        match self {
            Quantity::LiftSlope => "lift_slope_fraction_of_2pi",
            Quantity::Moment => "profile_cm_half",
            Quantity::ControlMoment => "cm_slope_per_deg",
            Quantity::FlapAngle => "effective_angle_deg",
            Quantity::FlapMoment => "flap_cm_slope_per_deg",
        }
    }
}

/// An entered value beside the computed one.
#[derive(Clone, Debug, PartialEq)]
pub struct ValueChange {
    pub component: ParentComponent,
    pub quantity: Quantity,
    /// Control surface or wing distribution; None: the surface itself.
    pub part: Option<String>,
    pub entered: Option<CmHalf>,
    pub computed: CmHalf,
    pub reliable: bool,
    /// [`apply`] enters it: a control surface without a moment term and a
    /// fin without an entered lift slope keep none.
    pub applied: bool,
}

/// Difference of a computed moment coefficient from the entered one above
/// which the value is not taken over without being asked for [-]: a cambered
/// section has about 0.05 to 0.1, so 0.03 is another kind of section or an
/// estimate entered on purpose.
const LARGE_MOMENT_DIFFERENCE: f64 = 0.03;

/// The same for the other quantities, relative to the entered value [-]:
/// thin-airfoil estimates of slopes and flap values are good to 10 to 20 %.
const LARGE_RELATIVE_DIFFERENCE: f64 = 0.25;

/// Name of a value: component, part (if any) and field, e.g.
/// `wing/profile_cm_half` or `wing/flap/cm_slope_per_deg`.
fn value_id(component: ParentComponent, part: Option<&str>, quantity: Quantity) -> String {
    let part = part.map_or(String::new(), |p| format!("{p}/"));
    format!("{}/{part}{}", component.key(), quantity.key())
}

/// Smallest and largest value of a constant or a table.
fn extremes(value: &CmHalf) -> [f64; 2] {
    match value {
        CmHalf::Constant(v) => [*v, *v],
        CmHalf::Table(points) => points
            .iter()
            .fold([f64::INFINITY, f64::NEG_INFINITY], |[low, high], p| {
                [low.min(p.value), high.max(p.value)]
            }),
    }
}

impl ValueChange {
    /// Name for [`apply_except`].
    pub fn id(&self) -> String {
        value_id(self.component, self.part.as_deref(), self.quantity)
    }

    /// The computed value is far from the entered one: compare them before
    /// entering it, the entered one may be an estimate made on purpose.
    pub fn differs_strongly(&self) -> bool {
        let Some(entered) = &self.entered else {
            return false;
        };
        let (old, new) = (extremes(entered), extremes(&self.computed));
        old.iter().zip(&new).any(|(old, new)| {
            let limit = match self.quantity {
                Quantity::Moment => LARGE_MOMENT_DIFFERENCE,
                _ => LARGE_RELATIVE_DIFFERENCE * old.abs(),
            };
            (new - old).abs() > limit
        })
    }
}

/// What [`apply`] would enter, in the order of the results.
pub fn changes(results: &[SurfaceResult]) -> Vec<ValueChange> {
    let mut list = Vec::new();
    let one = CmHalf::Constant;
    for r in results {
        let sections = r.sections.iter().all(|s| s.polar.reliable);
        let mut add = |quantity, part: Option<&String>, entered, computed, reliable, applied| {
            list.push(ValueChange {
                component: r.component,
                quantity,
                part: part.cloned(),
                entered,
                computed,
                reliable,
                applied,
            });
        };
        let slope = r.entered_lift_slope_fraction;
        let entered = r.component != ParentComponent::VerticalTail || slope.is_some();
        add(
            Quantity::LiftSlope,
            None,
            slope.map(one),
            one(r.lift_slope_fraction),
            sections,
            entered,
        );
        if let Some(moment) = &r.moment {
            add(
                Quantity::Moment,
                None,
                r.entered_moment.clone(),
                moment.clone(),
                sections,
                true,
            );
        }
        for c in &r.controls {
            add(
                Quantity::ControlMoment,
                Some(&c.name),
                c.entered_cm_slope_per_deg.map(one),
                one(c.cm_slope_per_deg),
                c.reliable,
                c.entered_cm_slope_per_deg.is_some(),
            );
        }
        for d in &r.distributions {
            for (quantity, entered, computed) in [
                (Quantity::FlapAngle, d.entered_angle_deg, d.angle_deg),
                (
                    Quantity::FlapMoment,
                    d.entered_cm_slope_per_deg,
                    d.cm_slope_per_deg,
                ),
            ] {
                add(
                    quantity,
                    Some(&d.name),
                    entered.map(one),
                    one(computed),
                    d.reliable,
                    true,
                );
            }
        }
    }
    list
}

/// The values beside the entered ones, as text.
pub fn to_listing(results: &[SurfaceResult]) -> String {
    let number = |v: Option<f64>, decimals: usize| {
        v.map_or("–".to_string(), |v| format!("{v:.decimals$}"))
    };
    let moment = |m: &Option<CmHalf>| match m {
        None => "–".to_string(),
        Some(CmHalf::Constant(v)) => format!("{v:.4}"),
        Some(CmHalf::Table(points)) => points
            .iter()
            .map(|p| format!("{:.4} (y {:.2} m)", p.value, p.y_m))
            .collect::<Vec<_>>()
            .join(", "),
    };
    let reliable = |ok: bool| if ok { "" } else { "  nicht verlässlich" };
    let mut text = format!(
        " Profilwerte aus der Kontur, {}, {SPEED}\n",
        solver().name()
    );
    for result in results {
        text += &format!("\n {}\n", result.component.label());
        for s in &result.sections {
            text += &format!(
                "   {} bei y = {:.2} m: Re {:.1} Mio, Anstieg {:.3} · 2π, Nullauftrieb {:.2}°, cm {:.4}{}\n",
                s.name,
                s.y_m,
                s.reynolds / 1e6,
                s.polar.lattice_lift_slope_per_rad / (2.0 * PI),
                s.polar.zero_lift_angle_rad * 180.0 / PI,
                s.polar.moment_coefficient,
                reliable(s.polar.reliable)
            );
        }
        text += &format!(
            "   Auftriebsanstieg / 2π: eingetragen {}, berechnet {:.3}\n",
            number(result.entered_lift_slope_fraction, 3),
            result.lift_slope_fraction
        );
        if result.moment.is_some() {
            text += &format!(
                "   Nullmoment cm: eingetragen {}, berechnet {}\n",
                moment(&result.entered_moment),
                moment(&result.moment)
            );
        }
        for c in &result.controls {
            text += &format!(
                "   {}: −dcm/dα je Grad wirksamem Winkel: eingetragen {}, berechnet {:.4} (Wirksamkeit {:.2}){}\n",
                c.name,
                number(c.entered_cm_slope_per_deg, 4),
                c.cm_slope_per_deg,
                c.effectiveness,
                reliable(c.reliable)
            );
        }
        for d in &result.distributions {
            text += &format!(
                "   {} mit {} bei y = {:.2} m, Re {:.1} Mio ({FLAP_SPEED}): wirksamer Winkel eingetragen {}, berechnet {:.2}°; −dcm/dα je Grad eingetragen {}, berechnet {:.4}{}\n",
                d.name,
                d.airfoil,
                d.y_m,
                d.reynolds / 1e6,
                number(d.entered_angle_deg, 2),
                d.angle_deg,
                number(d.entered_cm_slope_per_deg, 4),
                d.cm_slope_per_deg,
                reliable(d.reliable)
            );
        }
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Thin airfoil with a plain flap of 25 % chord (Glauert), hinge at
    /// cos(t) = 1 - 2 x: moment about the quarter chord
    /// -sin(t) (1 - cos(t)) / 2, effectiveness 1 - (t - sin(t)) / pi.
    #[test]
    fn control_moment_is_per_effective_angle() {
        let hinge: f64 = 0.75;
        let t = (1.0 - 2.0 * hinge).acos();
        let effectiveness = thin_airfoil_effectiveness(hinge);
        let flap = FlapPolar {
            lift_slope_per_rad: 2.0 * PI * effectiveness,
            moment_slope_per_rad: -0.5 * t.sin() * (1.0 - t.cos()),
            hinge_moment_slope_per_rad: 0.0,
            hinge_moment_incidence_slope_per_rad: 0.0,
            reliable: true,
        };
        let (cm, tau) = control_values(&flap, 2.0 * PI);
        assert!((tau - 0.609).abs() < 1e-3, "{tau}");
        // 0.65 per radian of deflection
        assert!((cm - 0.0186).abs() < 1e-4, "{cm}");
    }

    /// Thin airfoil, slope 2 pi, zero lift at -2 deg: an extended flap with
    /// c_l 0.8 at zero angle adds (0.8 - 2 pi 2 deg) / 2 pi of angle; its
    /// moment -0.15 against -0.05 gives 0.1 per that angle.
    #[test]
    fn effective_angle_of_a_split_airfoil() {
        let clean = SectionPolar {
            lift_slope_per_rad: 2.0 * PI,
            lattice_lift_slope_per_rad: 2.0 * PI,
            zero_lift_angle_rad: -2.0 * PI / 180.0,
            moment_coefficient: -0.05,
            neutral_point_fraction: 0.25,
            reliable: true,
        };
        let extended = SplitPolar {
            lift_slope_per_rad: 7.0,
            lift_coefficient: 0.8,
            moment_coefficient: -0.15,
            reliable: true,
        };
        let (angle, cm) = distribution_values(&extended, &clean);
        let expected = (0.8 / (2.0 * PI)) * 180.0 / PI - 2.0;
        assert!((angle - expected).abs() < 0.005, "{angle} {expected}");
        assert!((cm - 0.1 / expected).abs() < 1e-4, "{cm}");
    }

    /// Only the flap distribution of the flap cases comes from the split
    /// airfoil, not the reflex position of the same flap.
    #[test]
    fn split_airfoil_feeds_the_flap_cases_only() {
        let text = include_str!("../../../../examples/legacy/LEGACY_PROJECT_FOWLER.json");
        let project = super::super::from_json(text).unwrap();
        let split = split_flaps(&project);
        assert_eq!(split.len(), 1);
        let wing = &project.components.wing;
        assert_eq!(
            wing.alpha_distributions[split[0].distribution].name,
            "flap_fowler_20"
        );
        assert!(split[0].elements.is_ok());
        assert!((split[0].y_m - 1.45).abs() < 1e-9);
    }

    #[test]
    fn root_middle_and_tip_are_picked() {
        assert_eq!(picked(&[1, 2]), [1, 2]);
        assert_eq!(picked(&(0..34).collect::<Vec<_>>()), [0, 16, 33]);
    }

    fn result(
        component: ParentComponent,
        lift_slope_fraction: f64,
        moment: Option<CmHalf>,
        reynolds: &[f64],
        controls: &[(&str, f64)],
    ) -> SurfaceResult {
        SurfaceResult {
            component,
            sections: reynolds
                .iter()
                .map(|&reynolds| SectionResult {
                    name: "hand".into(),
                    y_m: 0.0,
                    reynolds,
                    polar: SectionPolar {
                        lift_slope_per_rad: 2.0 * PI,
                        lattice_lift_slope_per_rad: 2.0 * PI,
                        zero_lift_angle_rad: 0.0,
                        moment_coefficient: 0.0,
                        neutral_point_fraction: 0.25,
                        reliable: true,
                    },
                })
                .collect(),
            entered_lift_slope_fraction: None,
            lift_slope_fraction,
            entered_moment: None,
            moment,
            controls: controls
                .iter()
                .map(|&(name, cm_slope_per_deg)| ControlResult {
                    name: name.into(),
                    entered_cm_slope_per_deg: None,
                    cm_slope_per_deg,
                    effectiveness: 0.6,
                    reliable: true,
                })
                .collect(),
            distributions: Vec::new(),
        }
    }

    /// Results of the wing, the tail and the fin of the Legacy with values
    /// that differ from each other and from every entered one.
    fn hand_made_results() -> Vec<SurfaceResult> {
        let mut wing = result(
            ParentComponent::Wing,
            0.951,
            Some(CmHalf::Constant(-0.0512)),
            &[7.04e6, 5.18e6],
            &[("flap", 0.0121), ("aileron", 0.0132)],
        );
        wing.distributions.push(DistributionResult {
            name: "flap_30".into(),
            airfoil: "hand".into(),
            y_m: 1.45,
            reynolds: 4e6,
            entered_angle_deg: None,
            angle_deg: 11.5,
            entered_cm_slope_per_deg: None,
            cm_slope_per_deg: 0.0153,
            reliable: false,
        });
        let tail = result(
            ParentComponent::HorizontalTail,
            0.942,
            Some(CmHalf::Constant(0.0023)),
            &[3.32e6],
            &[("elevator", 0.0144)],
        );
        let fin = result(
            ParentComponent::VerticalTail,
            0.933,
            None,
            &[5.27e6],
            &[("rudder", 0.0155)],
        );
        vec![wing, tail, fin]
    }

    fn json(project: &Project) -> serde_json::Value {
        serde_json::to_value(project).unwrap()
    }

    /// The value of the project a change is about.
    fn value_of(project: &Project, change: &ValueChange) -> Option<CmHalf> {
        let file = json(project);
        let owner = &file["components"][change.component.key()];
        let named = |list: &str| {
            let part = change.part.as_deref().unwrap();
            let mut entries = owner[list].as_array().unwrap().iter();
            entries.find(|e| e["name"] == part).unwrap()
        };
        let parent = match change.quantity {
            Quantity::LiftSlope => owner,
            Quantity::Moment => &owner["planform"],
            Quantity::ControlMoment => named("control_surfaces"),
            Quantity::FlapAngle | Quantity::FlapMoment => named("alpha_distributions"),
        };
        let value = parent.get(change.quantity.key())?;
        serde_json::from_value(value.clone()).unwrap()
    }

    /// [`changes`] foretells [`apply`]: the project holds the computed value
    /// where it said so and the former one elsewhere, also for a fin
    /// without an entered lift slope.
    #[test]
    fn changes_are_what_apply_enters() {
        let text = include_str!("../../../../examples/legacy/LEGACY_PROJECT.json");
        let with_slope = super::super::from_json(text).unwrap();
        let mut without = with_slope.clone();
        let fin = without.components.vertical_tail.as_mut().unwrap();
        fin.lift_slope_fraction_of_2pi = None;
        for (mut project, kept) in [(with_slope, 1), (without, 2)] {
            let mut results = hand_made_results();
            let fin = project.components.vertical_tail.as_ref().unwrap();
            for result in &mut results {
                result.entered_lift_slope_fraction = match result.component {
                    ParentComponent::VerticalTail => fin.lift_slope_fraction_of_2pi,
                    _ => Some(1.0),
                };
                for control in &mut result.controls {
                    // as in the project: only the rudder has no moment term
                    control.entered_cm_slope_per_deg = (control.name != "rudder").then_some(0.01);
                }
            }
            let list = changes(&results);
            // 3 lift slopes, 2 moments, 4 control surfaces, angle and moment
            // of the flap
            assert_eq!(list.len(), 11);
            assert_eq!(list.iter().filter(|c| !c.applied).count(), kept);
            let before: Vec<_> = list.iter().map(|c| value_of(&project, c)).collect();
            apply(&mut project, &results);
            for (change, before) in list.iter().zip(before) {
                let expected = if change.applied {
                    Some(change.computed.clone())
                } else {
                    before
                };
                assert_eq!(value_of(&project, change), expected, "{change:?}");
            }
        }
    }

    /// The whole project file is compared: `apply` changes the listed
    /// fields and no other one, and a second `apply` changes nothing. The
    /// rudder has no moment term and keeps none.
    #[test]
    fn apply_changes_only_the_computed_fields() {
        let text = include_str!("../../../../examples/legacy/LEGACY_PROJECT.json");
        let mut project = super::super::from_json(text).unwrap();
        let mut expected = json(&project);
        let components = &mut expected["components"];
        // mean Reynolds number (7.04 + 5.18) / 2 = 6.11 million, entered in
        // steps of 0.1 million; the wing is not reliable as one of its
        // distributions is not
        let basis = |reynolds: f64, reliable: bool| {
            serde_json::json!({
                "solver": solver().name(),
                "reynolds_number": reynolds,
                "reliable": reliable,
            })
        };
        let named = |list: &mut serde_json::Value, name: &str, key: &str, value: f64| {
            let entry = list
                .as_array_mut()
                .unwrap()
                .iter_mut()
                .find(|e| e["name"] == name)
                .unwrap();
            entry[key] = value.into();
        };
        let wing = &mut components["wing"];
        wing["lift_slope_fraction_of_2pi"] = 0.951.into();
        wing["planform"]["profile_cm_half"] = (-0.0512).into();
        wing["section_values"] = basis(6.1e6, false);
        let surfaces = &mut wing["control_surfaces"];
        named(surfaces, "flap", "cm_slope_per_deg", 0.0121);
        named(surfaces, "aileron", "cm_slope_per_deg", 0.0132);
        let distributions = &mut wing["alpha_distributions"];
        named(distributions, "flap_30", "effective_angle_deg", 11.5);
        named(distributions, "flap_30", "flap_cm_slope_per_deg", 0.0153);
        let tail = &mut components["horizontal_tail"];
        tail["lift_slope_fraction_of_2pi"] = 0.942.into();
        tail["planform"]["profile_cm_half"] = 0.0023.into();
        tail["section_values"] = basis(3.3e6, true);
        let surfaces = &mut tail["control_surfaces"];
        named(surfaces, "elevator", "cm_slope_per_deg", 0.0144);
        let fin = &mut components["vertical_tail"];
        assert!(fin["control_surfaces"][0].get("cm_slope_per_deg").is_none());
        fin["lift_slope_fraction_of_2pi"] = 0.933.into();
        fin["section_values"] = basis(5.3e6, true);

        assert_ne!(json(&project), expected);
        let results = hand_made_results();
        apply(&mut project, &results);
        assert_eq!(json(&project), expected);
        apply(&mut project, &results);
        assert_eq!(json(&project), expected);
    }

    /// Values named to be kept stay, the note lists them, everything else is
    /// entered; a surface all of whose values are kept is left alone.
    #[test]
    fn kept_values_stay_as_entered() {
        let text = include_str!("../../../../examples/legacy/LEGACY_PROJECT.json");
        let start = super::super::from_json(text).unwrap();
        let mut results = hand_made_results();
        for result in &mut results {
            // every surface of the example has one, the fin too
            result.entered_lift_slope_fraction = Some(1.0);
        }
        for control in results.iter_mut().flat_map(|r| &mut r.controls) {
            control.entered_cm_slope_per_deg = (control.name != "rudder").then_some(0.01);
        }
        let ids: Vec<String> = changes(&results).iter().map(ValueChange::id).collect();
        assert!(ids.contains(&"wing/flap/cm_slope_per_deg".to_string()));
        for id in &ids {
            let mut project = start.clone();
            apply_except(&mut project, &results, std::slice::from_ref(id));
            for change in changes(&results).iter().filter(|c| c.applied) {
                let expected = if &change.id() == id {
                    value_of(&start, change)
                } else {
                    Some(change.computed.clone())
                };
                assert_eq!(value_of(&project, change), expected, "{id} {change:?}");
            }
        }
        let mut project = start.clone();
        let keep = vec!["wing/profile_cm_half".to_string()];
        apply_except(&mut project, &results, &keep);
        let note = project.components.wing.section_values.unwrap();
        assert_eq!(note.kept, ["profile_cm_half"]);
        let mut project = start.clone();
        apply_except(&mut project, &results, &ids);
        assert_eq!(project, start);
    }

    /// The estimate of the Starship wing (-0.01) against the value of its
    /// tip contour (+0.095) is far off; a table counts by its extremes.
    #[test]
    fn strong_differences_are_named() {
        let change = |quantity, entered: Option<f64>, computed: CmHalf| ValueChange {
            component: ParentComponent::Wing,
            quantity,
            part: None,
            entered: entered.map(CmHalf::Constant),
            computed,
            reliable: true,
            applied: true,
        };
        let one = CmHalf::Constant;
        assert!(change(Quantity::Moment, Some(-0.01), one(0.095)).differs_strongly());
        assert!(!change(Quantity::Moment, Some(-0.05), one(-0.07)).differs_strongly());
        assert!(!change(Quantity::Moment, None, one(0.2)).differs_strongly());
        assert!(!change(Quantity::LiftSlope, Some(1.0), one(0.95)).differs_strongly());
        assert!(change(Quantity::FlapAngle, Some(10.0), one(13.0)).differs_strongly());
        let table: CmHalf =
            serde_json::from_str(r#"[{"y_m": 0.0, "value": -0.01}, {"y_m": 1.0, "value": 0.05}]"#)
                .unwrap();
        assert!(change(Quantity::Moment, Some(-0.01), table).differs_strongly());
    }

    /// A fin without an entered lift slope keeps none, and surfaces without
    /// a result stay as they are.
    #[test]
    fn apply_adds_no_lift_slope_to_the_fin() {
        let text = include_str!("../../../../examples/legacy/LEGACY_PROJECT.json");
        let mut project = super::super::from_json(text).unwrap();
        let fin = project.components.vertical_tail.as_mut().unwrap();
        fin.lift_slope_fraction_of_2pi = None;
        let before = project.clone();
        apply(&mut project, &hand_made_results()[2..]);
        let fin = project.components.vertical_tail.as_mut().unwrap();
        assert_eq!(fin.lift_slope_fraction_of_2pi, None);
        assert_eq!(fin.section_values.as_ref().unwrap().reynolds_number, 5.3e6);
        let old = before.components.vertical_tail.as_ref().unwrap();
        fin.section_values.clone_from(&old.section_values);
        assert_eq!(project, before);
    }
}
