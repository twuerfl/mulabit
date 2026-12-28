//! Drag polar of the airplane in cruise, computed from its parts, for the
//! flight modes ([`super::flight_modes`]); an entered `aerodynamics.drag`
//! takes precedence (docs/PROJECT.md "Drag polar").
//!
//! * **Induced drag** of the lattice with the twist of the wing, in the
//!   Trefftz plane ([`crate::aero::lattice::Lattice::induced_drag`]).
//! * **Profile drag** of wing, horizontal surface and fins strip by strip:
//!   drag coefficient of the section solver at the local lift coefficient and
//!   the Reynolds number of the chord at the flight speed, free transition.
//! * **Fuselage:** friction of the turbulent flat plate on the wetted area,
//!   c_f = 0.455 / (log10 Re)^2.58 (Prandtl-Schlichting; H. Schlichting,
//!   "Boundary-Layer Theory"), times the form factor of a body of revolution
//!   1 + 1.5 (d/l)^1.5 + 7 (d/l)^3 (S. F. Hoerner, "Fluid-Dynamic Drag",
//!   1965, ch. 6), d the diameter of the largest section area.
//!
//! The horizontal surface carries the load of the angle of attack and of
//! the twist, not the load of the trim.
//!
//! **Not contained:** landing gear, cooling, nacelles and propellers, gaps,
//! antennas, roughness and interference between the parts. The result is a
//! lower bound of the real drag.

use super::airfoils;
use super::airplane_lattice::{AirplaneLattice, Surface};
use super::derive::{derive, extrapolate, SurfaceGeometry};
use super::model::{DragPenalty, Project};
use super::section_values::{contour, contours, picked, reynolds_at};
use crate::aero::lattice::Symmetry;
use crate::aero::polar::{cache, solver, Contour, Flow};
use crate::consts::PI;
use crate::input::json::model::{ProfilePoint, Step};

/// Neutral point of the sections [chord fraction]: places the deck lines of
/// the derived geometry, without effect on the lattice.
const NEUTRAL_POINT_FRACTION: f64 = 0.25;
/// Angles of the drag curve of a section [deg]: cruise and some margin.
const ANGLES_DEG: [f64; 7] = [-4.0, -2.0, 0.0, 2.0, 4.0, 6.0, 8.0];
/// Kinematic viscosity of air at sea level, ISA [m^2/s].
const KINEMATIC_VISCOSITY_M2_S: f64 = 1.4607e-5;
const KMH_PER_M_S: f64 = 3.6;
/// Steps along the fuselage for its wetted area [-].
const FUSELAGE_STEPS: usize = 400;
/// Name of the entered drag of the parts not computed.
pub const ADDED: &str = "Zuschlag (Eingabe)";
/// Change of the lift coefficient for the slope of the polar [-].
const LIFT_STEP: f64 = 0.05;

/// One part of the drag.
#[derive(Clone, Debug, PartialEq)]
pub struct DragItem {
    pub name: &'static str,
    /// With the wing area [-].
    pub coefficient: f64,
}

/// The drag polar at one lift coefficient.
#[derive(Clone, Debug, PartialEq)]
pub struct DragPolar {
    pub lift_coefficient: f64,
    /// Profile drag of the surfaces and drag of the fuselage.
    pub items: Vec<DragItem>,
    pub induced: f64,
    /// Oswald factor of the induced drag, C_L^2 / (pi A C_Di) [-].
    pub oswald_factor: f64,
    pub total: f64,
    /// dC_D / dC_L at the lift coefficient [-].
    pub slope_per_lift: f64,
    /// Parts without a drag (no contour).
    pub missing: Vec<String>,
}

/// Drag of a section against its lift: (c_l, c_d), c_l rising.
struct DragCurve(Vec<(f64, f64)>);

impl DragCurve {
    fn new(contour: &Contour, reynolds: f64) -> Option<DragCurve> {
        let flow = Flow {
            reynolds,
            mach: 0.0,
        };
        let states = cache::coefficients(solver(), contour, None, &ANGLES_DEG, flow).ok()?;
        let mut points: Vec<(f64, f64)> = states
            .iter()
            .filter(|s| s.reliable && s.drag_coefficient.is_finite())
            .map(|s| (s.lift_coefficient, s.drag_coefficient))
            .collect();
        points.sort_by(|a, b| a.0.total_cmp(&b.0));
        points.dedup_by(|b, a| b.0 <= a.0);
        (points.len() >= 2).then_some(DragCurve(points))
    }

    /// c_d at c_l. Beyond the last solved point the drag goes straight on, but
    /// never below that point: a curve that ends on a falling piece would
    /// give a negative drag.
    fn drag(&self, lift: f64) -> f64 {
        let value = extrapolate(&self.0, lift);
        let (first, last) = (self.0[0], self.0[self.0.len() - 1]);
        if lift < first.0 {
            value.max(first.1)
        } else if lift > last.0 {
            value.max(last.1)
        } else {
            value
        }
    }
}

/// Drag curves of a surface at root, middle and tip: station [m] and curve.
fn surface_curves(
    structure: &[Step],
    chord: impl Fn(f64) -> f64 + Sync,
    speed_kmh: f64,
) -> Option<Vec<(f64, DragCurve)>> {
    let sections = contours(structure);
    if sections.is_empty() {
        return None;
    }
    let picked = picked(&sections);
    let one = |(y, _, points): &(f64, &str, &[ProfilePoint])| {
        let contour = contour(points).ok()?;
        DragCurve::new(&contour, reynolds_at(speed_kmh, chord(*y))).map(|c| (*y, c))
    };
    std::thread::scope(|scope| {
        let threads: Vec<_> = picked.iter().map(|s| scope.spawn(|| one(s))).collect();
        threads
            .into_iter()
            .map(|h| h.join().unwrap_or_else(|e| std::panic::resume_unwind(e)))
            .collect()
    })
}

/// c_d at a station between those of the sections.
fn drag_at(curves: &[(f64, DragCurve)], y: f64, lift: f64) -> f64 {
    let k = curves.partition_point(|c| c.0 <= y);
    if k == 0 || k == curves.len() {
        return curves[k.min(curves.len() - 1)].1.drag(lift);
    }
    let ((y0, inner), (y1, outer)) = (&curves[k - 1], &curves[k]);
    let t = (y - y0) / (y1 - y0);
    inner.drag(lift) + t * (outer.drag(lift) - inner.drag(lift))
}

/// Drag of the fuselage per dynamic pressure [m^2].
fn fuselage_drag_m2(project: &Project, speed_kmh: f64) -> Option<f64> {
    let fuselage = project.components.fuselage.as_ref()?;
    let (nose, tail) = fuselage.x_range_m()?;
    let length = tail - nose;
    let step = length / FUSELAGE_STEPS as f64;
    let (mut wetted, mut largest) = (0.0, 0.0f64);
    for k in 0..FUSELAGE_STEPS {
        let x = nose + (k as f64 + 0.5) * step;
        let a = fuselage.half_width_at(x)?;
        let h = fuselage.height_at(x)?;
        let b = 0.5 * (h.upper_m + h.lower_m);
        // perimeter of the ellipse (Ramanujan)
        let perimeter = PI * (3.0 * (a + b) - ((3.0 * a + b) * (a + 3.0 * b)).sqrt());
        wetted += perimeter * step;
        largest = largest.max(PI * a * b);
    }
    let reynolds = speed_kmh / KMH_PER_M_S * length / KINEMATIC_VISCOSITY_M2_S;
    let friction = 0.455 / reynolds.log10().powf(2.58);
    let slenderness = (4.0 * largest / PI).sqrt() / length;
    let form = 1.0 + 1.5 * slenderness.powf(1.5) + 7.0 * slenderness.powi(3);
    Some(friction * form * wetted)
}

/// The drag of an airplane at any lift coefficient: section curves and the
/// lattice solutions for angle of attack and twist computed once.
pub struct DragModel {
    airplane: AirplaneLattice,
    curves: Vec<(Surface, Vec<(f64, DragCurve)>)>,
    /// Box loads per radian of angle of attack and of the twist.
    by_alpha: Vec<f64>,
    by_twist: Vec<f64>,
    /// Lift coefficients of both.
    lift_per_alpha: f64,
    lift_of_twist: f64,
    /// Root strips of the surfaces at the skin of the fuselage.
    continued: Vec<usize>,
    /// Drag of the centre-line fins and of the fuselage per dynamic
    /// pressure [m^2].
    fin_m2: f64,
    fuselage_m2: Option<f64>,
    /// Entered empirical drag of the parts not computed.
    penalty: DragPenalty,
    area_m2: f64,
    aspect: f64,
    /// Parts without a drag.
    pub missing: Vec<String>,
}

impl DragModel {
    /// The model at the flight speed `speed_kmh` [km/h EAS, at sea level]:
    /// the Reynolds numbers of sections and fuselage.
    pub fn new(project: &Project, speed_kmh: f64) -> Result<DragModel, String> {
        DragModel::build(project, speed_kmh, true)
    }

    /// `sections`: with the section drag (else induced drag, fins and
    /// fuselage only).
    fn build(project: &Project, speed_kmh: f64, sections: bool) -> Result<DragModel, String> {
        let derived = derive(project, NEUTRAL_POINT_FRACTION);
        let airplane = AirplaneLattice::new(project, &derived, 0.0, |s| s != Surface::Fin)
            .ok_or("kein Wirbelgitter")?;
        let components = &project.components;
        let mut missing = Vec::new();
        let mut curves: Vec<(Surface, Vec<(f64, DragCurve)>)> = Vec::new();
        let wing = airfoils::structure_with_profiles(project, &components.wing);
        let chord = |g: &SurfaceGeometry, y: f64| g.chord_at(y).0;
        let surface_curves = |structure: &[Step], chord: &(dyn Fn(f64) -> f64 + Sync)| {
            sections
                .then(|| surface_curves(structure, chord, speed_kmh))
                .flatten()
        };
        match surface_curves(&wing, &|y| chord(&derived.wing, y)) {
            Some(c) => curves.push((Surface::Wing, c)),
            None => missing.push("Profilwiderstand Flügel".to_string()),
        }
        if let (Some(tail), Some(geometry)) =
            (&components.horizontal_tail, &derived.horizontal_tail)
        {
            let structure = airfoils::structure_with_profiles(project, tail);
            match surface_curves(&structure, &|y| chord(geometry, y)) {
                Some(c) => curves.push((Surface::Horizontal, c)),
                None => missing.push(format!("Profilwiderstand {}", tail.role.label())),
            }
        }
        let mut fin_m2 = 0.0;
        if let Some(fin) = &components.vertical_tail {
            let structure = airfoils::structure_with_profiles(project, fin);
            match surface_curves(&structure, &|h| fin.chord_at(h).0) {
                Some(c) if components.wing_tip_fins().is_some() => {
                    curves.push((Surface::TipFin, c))
                }
                Some(c) => {
                    // a fin on the centre line at zero lift, all of its fins
                    let steps = 20;
                    let dh = fin.height_m / steps as f64;
                    let one: f64 = (0..steps)
                        .map(|k| {
                            let h = (k as f64 + 0.5) * dh;
                            drag_at(&c, h, 0.0) * fin.chord_at(h).0 * dh
                        })
                        .sum();
                    fin_m2 = one * fin.count() as f64;
                }
                None => missing.push("Profilwiderstand Seitenleitwerk".to_string()),
            }
        }
        let fuselage_m2 = fuselage_drag_m2(project, speed_kmh);
        if fuselage_m2.is_none() && components.fuselage.is_some() {
            missing.push("Rumpf".to_string());
        }
        let lattice = &airplane.lattice;
        let area_m2 = derived.wing.area_m2;
        let by_alpha = airplane.incidence();
        let wing = airplane
            .part(Surface::Wing)
            .ok_or("kein Flügel im Gitter")?;
        let angles = lattice.angles(|strip, _| {
            if wing.strips.contains(&strip) {
                super::maximum_lift::twist_rad(project, wing.stations[strip - wing.strips.start])
            } else {
                0.0
            }
        });
        let by_twist = lattice.loads(&angles, Symmetry::Symmetric);
        let lift = |loads: &[f64]| airplane.whole_lift(loads).map_or(0.0, |l| l.0) / area_m2;
        let (lift_per_alpha, lift_of_twist) = (lift(&by_alpha), lift(&by_twist));
        if lift_per_alpha <= 0.0 {
            return Err("kein Auftrieb im Gitter".into());
        }
        let continued = airplane
            .parts
            .iter()
            .filter(|p| p.root_m > 0.0 && !p.strips.is_empty())
            .map(|p| p.strips.start)
            .collect();
        Ok(DragModel {
            curves,
            by_alpha,
            by_twist,
            lift_per_alpha,
            lift_of_twist,
            continued,
            fin_m2,
            fuselage_m2,
            penalty: project
                .aerodynamics
                .drag_penalty
                .clone()
                .unwrap_or_default(),
            area_m2,
            aspect: 4.0 * derived.wing.half_span_m * derived.wing.half_span_m / area_m2,
            missing,
            airplane,
        })
    }

    /// Aspect ratio of the wing [-].
    pub fn aspect(&self) -> f64 {
        self.aspect
    }

    /// The drag polar at the lift coefficient `lift_coefficient`.
    pub fn polar(&self, lift_coefficient: f64) -> DragPolar {
        let (items_at, induced) = self.state(lift_coefficient);
        let mut items: Vec<DragItem> = items_at;
        items.push(DragItem {
            name: "Seitenleitwerk",
            coefficient: self.fin_m2 / self.area_m2,
        });
        if let Some(f) = self.fuselage_m2 {
            items.push(DragItem {
                name: "Rumpf",
                coefficient: f / self.area_m2,
            });
        }
        let parasite: f64 = items.iter().map(|i| i.coefficient).sum();
        items.push(DragItem {
            name: ADDED,
            coefficient: self.penalty_coefficient(parasite, induced),
        });
        items.retain(|i| i.coefficient != 0.0);
        let total = items.iter().map(|i| i.coefficient).sum::<f64>() + induced;
        DragPolar {
            lift_coefficient,
            items,
            induced,
            oswald_factor: lift_coefficient * lift_coefficient / (PI * self.aspect * induced),
            total,
            slope_per_lift: (self.total(lift_coefficient + LIFT_STEP) - total) / LIFT_STEP,
            missing: self.missing.clone(),
        }
    }

    /// Wing area, the reference of all coefficients [m^2].
    pub fn area_m2(&self) -> f64 {
        self.area_m2
    }

    /// Computed parasite and induced drag at a lift coefficient, without the
    /// penalty [-].
    pub fn parts(&self, lift_coefficient: f64) -> (f64, f64) {
        let (items, induced) = self.state(lift_coefficient);
        let parasite = items.iter().map(|i| i.coefficient).sum::<f64>()
            + (self.fin_m2 + self.fuselage_m2.unwrap_or(0.0)) / self.area_m2;
        (parasite, induced)
    }

    /// Total drag coefficient at a lift coefficient [-].
    pub fn total(&self, lift_coefficient: f64) -> f64 {
        let (parasite, induced) = self.parts(lift_coefficient);
        parasite + self.penalty_coefficient(parasite, induced) + induced
    }

    /// Drag coefficient of the penalty with the computed parasite and induced
    /// drag.
    fn penalty_coefficient(&self, parasite: f64, induced: f64) -> f64 {
        let p = &self.penalty;
        p.fraction * parasite
            + p.induced_fraction.unwrap_or(0.0) * induced
            + (p.landing_gear_area_m2 + p.other_area_m2) / self.area_m2
    }

    /// Profile drag of the surfaces and induced drag at a lift coefficient
    /// of the airplane with the twist of the wing.
    fn state(&self, lift_coefficient: f64) -> (Vec<DragItem>, f64) {
        let lattice = &self.airplane.lattice;
        let alpha = (lift_coefficient - self.lift_of_twist) / self.lift_per_alpha;
        let loads: Vec<f64> = self
            .by_alpha
            .iter()
            .zip(&self.by_twist)
            .map(|(a, t)| alpha * a + t)
            .collect();
        let induced = lattice.induced_drag(&loads, &self.continued) / self.area_m2;
        let strip_loads = lattice.strip_loads(&loads);
        let mut items = Vec::new();
        for (surface, curves) in &self.curves {
            let Some(part) = self.airplane.part(*surface) else {
                continue;
            };
            let mut drag = 0.0;
            for (k, &y) in part.strips.clone().zip(&part.stations) {
                let strip = &lattice.strips[k];
                let strip_area = strip.chord_m() * strip.width_m();
                let local = strip_loads[k] / strip_area;
                // both halves
                drag += 2.0 * drag_at(curves, y, local) * strip_area;
            }
            let name = match surface {
                Surface::Wing => "Flügel",
                Surface::Horizontal => "Höhenleitwerk / Canard",
                Surface::TipFin | Surface::Fin => "Seitenleitwerk",
            };
            items.push(DragItem {
                name,
                coefficient: drag / self.area_m2,
            });
        }
        (items, induced)
    }
}

/// The drag polar at the lift coefficient `lift_coefficient` and the flight
/// speed `speed_kmh` [km/h EAS, at sea level].
pub fn compute(
    project: &Project,
    lift_coefficient: f64,
    speed_kmh: f64,
) -> Result<DragPolar, String> {
    Ok(DragModel::new(project, speed_kmh)?.polar(lift_coefficient))
}

/// The parabola C_D = C_D0 + C_L^2 / (pi A e) that has the value and the
/// slope of the polar at its lift coefficient: (C_D0, e); None when the
/// slope is not positive.
/// `aspect` is the aspect ratio of the wing.
pub fn as_parabola(polar: &DragPolar, aspect: f64) -> Option<(f64, f64)> {
    let lift = polar.lift_coefficient;
    if !(polar.slope_per_lift > 0.0 && lift > 0.0) {
        return None;
    }
    let oswald = 2.0 * lift / (PI * aspect * polar.slope_per_lift);
    Some((polar.total - lift * lift / (PI * aspect * oswald), oswald))
}

/// The polar as text.
pub fn to_listing(polar: &DragPolar) -> String {
    let added = polar.items.iter().any(|i| i.name == ADDED);
    let mut text = format!(
        "\n Widerstand bei CL {:.3}, aus den Teilen gerechnet{}; Leitwerk beim Anstellwinkel, nicht \
         getrimmt\n",
        polar.lift_coefficient,
        if added {
            ", Zuschlag für Fahrwerk, Kühlung, Interferenz usw. als Eingabe"
        } else {
            "\n (untere Grenze: ohne Fahrwerk, Kühlung, Gondeln, Spalte, Anbauteile und Interferenz, \
             aerodynamics.drag_penalty fehlt)"
        }
    );
    for item in &polar.items {
        text += &format!("   {:<24} CD {:.5}\n", item.name, item.coefficient);
    }
    text += &format!(
        "   {:<24} CD {:.5}  (Oswald-Faktor {:.3})\n   {:<24} CD {:.5}, dCD/dCL {:.4}\n",
        "induziert",
        polar.induced,
        polar.oswald_factor,
        "gesamt",
        polar.total,
        polar.slope_per_lift
    );
    for m in &polar.missing {
        text += &format!("   fehlt: {m}\n");
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Induced drag of the Legacy: the circulation goes on through the
    /// fuselage, so the Oswald factor of the tapered wing with its washout
    /// is that of a wing without a gap at the fuselage.
    #[test]
    fn oswald_factor_of_the_legacy() {
        let path = "../../examples/legacy/LEGACY_PROJECT.json";
        let project = crate::project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
        // without section curves: the induced drag alone
        let model = DragModel::build(&project, 300.0, false).unwrap();
        let oswald = model.polar(0.5).oswald_factor;
        assert!(oswald > 0.75 && oswald < 1.0, "{oswald}");
    }

    /// Beyond its ends a section curve never falls below the last solved drag.
    #[test]
    fn section_drag_beyond_the_curve() {
        let curve = DragCurve(vec![(0.0, 0.006), (0.4, 0.010), (0.8, 0.008)]);
        assert_eq!(curve.drag(2.0), 0.008);
        assert_eq!(curve.drag(-0.4), 0.006);
        assert!((curve.drag(0.2) - 0.008).abs() < 1e-12);
        let rising = DragCurve(vec![(0.0, 0.006), (0.4, 0.010)]);
        assert!((rising.drag(0.8) - 0.014).abs() < 1e-12);
    }

    /// The penalty adds its shares of the parasite and of the induced drag,
    /// and the slope is that of the total.
    #[test]
    fn penalty_on_parasite_and_induced_drag() {
        let path = "../../examples/legacy/LEGACY_PROJECT.json";
        let project = crate::project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
        // without section curves: fast
        let mut model = DragModel::build(&project, 300.0, false).unwrap();
        model.penalty = DragPenalty::default();
        let plain = model.polar(0.5);
        let parasite = plain.total - plain.induced;
        model.penalty = DragPenalty {
            fraction: 0.5,
            induced_fraction: Some(0.8),
            ..DragPenalty::default()
        };
        let with = model.polar(0.5);
        let expected = 1.5 * parasite + 1.8 * plain.induced;
        assert!((with.total - expected).abs() < 1e-12, "{}", with.total);
        assert!((with.slope_per_lift / plain.slope_per_lift - 1.8).abs() < 1e-9);
    }

    /// The parabola has the value and the slope of the polar.
    #[test]
    fn parabola_through_the_polar() {
        let polar = DragPolar {
            lift_coefficient: 0.3,
            items: Vec::new(),
            induced: 0.004,
            oswald_factor: 0.8,
            total: 0.02,
            slope_per_lift: 0.03,
            missing: Vec::new(),
        };
        let (zero, oswald) = as_parabola(&polar, 10.0).unwrap();
        let k = 1.0 / (PI * 10.0 * oswald);
        assert!((zero + k * 0.09 - 0.02).abs() < 1e-12);
        assert!((2.0 * k * 0.3 - 0.03).abs() < 1e-12);
    }
}
