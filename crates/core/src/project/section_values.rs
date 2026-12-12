//! Aerodynamic section values from the contours of the project: lift slope,
//! moment without lift and moment of the control surfaces, computed on
//! demand with the section solver ([`crate::aero::polar`]) and entered into
//! the project. The load calculation only reads the entered values
//! (docs/PROJECT.md "Section values from the contour").

use super::airfoils;
use super::derive::core_planform;
use super::model::{ControlSurface, ParentComponent, Project, SectionValuesBasis};
use crate::aero::polar::{
    flap_polar, section_polar, solver, Contour, Flap, FlapPolar, Flow, PolarError, SectionPolar,
};
use crate::input::json::model::{CmHalf, ProfilePoint, SpanValue, Step};
use std::borrow::Cow;
use std::f64::consts::PI;

/// Speed of the Reynolds number: the cruising speed, where the gusts and the
/// trim loads are sized.
pub const SPEED: &str = "VC";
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
}

impl SurfaceResult {
    /// All states behind the values are reliable.
    pub fn reliable(&self) -> bool {
        self.sections.iter().all(|s| s.polar.reliable) && self.controls.iter().all(|c| c.reliable)
    }

    /// The note entered beside the values.
    fn basis(&self) -> SectionValuesBasis {
        let n = self.sections.len().max(1) as f64;
        let mean = self.sections.iter().map(|s| s.reynolds).sum::<f64>() / n;
        SectionValuesBasis {
            solver: solver().name().to_string(),
            reynolds_number: (mean / 1e5).round() * 1e5,
            reliable: self.reliable(),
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
    std::thread::scope(|scope| {
        let threads: Vec<_> = parents
            .iter()
            .map(|p| scope.spawn(|| surface(p, speed)))
            .collect();
        threads
            .into_iter()
            .map(|h| h.join().unwrap_or_else(|e| std::panic::resume_unwind(e)))
            .collect()
    })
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
    })
}

/// Enters the values and the note where they come from. A control surface
/// without a moment term keeps none.
pub fn apply(project: &mut Project, results: &[SurfaceResult]) {
    let controls = |surfaces: &mut [ControlSurface], results: &[ControlResult]| {
        for surface in surfaces.iter_mut() {
            let result = results.iter().find(|r| r.name == surface.name);
            if let (Some(value), Some(result)) = (&mut surface.cm_slope_per_deg, result) {
                *value = result.cm_slope_per_deg;
            }
        }
    };
    let components = &mut project.components;
    for result in results {
        let surface = match result.component {
            ParentComponent::Wing => Some(&mut components.wing),
            ParentComponent::HorizontalTail => components.horizontal_tail.as_mut(),
            ParentComponent::VerticalTail => {
                if let Some(fin) = &mut components.vertical_tail {
                    if fin.lift_slope_fraction_of_2pi.is_some() {
                        fin.lift_slope_fraction_of_2pi = Some(result.lift_slope_fraction);
                    }
                    controls(&mut fin.control_surfaces, &result.controls);
                    fin.section_values = Some(result.basis());
                }
                None
            }
        };
        if let Some(surface) = surface {
            surface.lift_slope_fraction_of_2pi = result.lift_slope_fraction;
            surface.planform.profile_cm_half = result.moment.clone();
            controls(&mut surface.control_surfaces, &result.controls);
            surface.section_values = Some(result.basis());
        }
    }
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

    #[test]
    fn root_middle_and_tip_are_picked() {
        assert_eq!(picked(&[1, 2]), [1, 2]);
        assert_eq!(picked(&(0..34).collect::<Vec<_>>()), [0, 16, 33]);
    }
}
