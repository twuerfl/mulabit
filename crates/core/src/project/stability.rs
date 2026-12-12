//! Stability and control derivatives of the rigid airplane from the vortex
//! lattice ([`super::airplane_lattice`]): angle of attack, sideslip, the
//! rates of roll, pitch and yaw and the deflection of every control surface.
//! Shown beside the loads, which do not use them yet (docs/PROJECT.md
//! "Stability derivatives").
//!
//! A motion changes the flow at the control points (the angle of every box
//! from the velocity of the motion along the normal) and so the circulation;
//! the force on a bound vortex is that of Kutta-Joukowski,
//! F = rho Gamma (V x l), with the velocity of the motion and the
//! circulation of the flight state (B. Etkin, L. D. Reid, "Dynamics of
//! Flight", 3rd ed., Wiley 1996, ch. 5; J. Katz, A. Plotkin, "Low-Speed
//! Aerodynamics", ch. 12.3). The second part gives the rolling moment of a
//! swept wing in sideslip and the cross terms of roll and yaw; it grows with
//! the lift coefficient of the state.
//!
//! Axes and signs of the results are those of flight mechanics: x forward,
//! y right, z down; roll right wing down, pitch nose up and yaw nose right
//! positive; sideslip positive with the wind from the right; rates per
//! p b / 2V, q c / 2V, r b / 2V; reference area S, span b, mean chord c of the
//! wing. The lattice itself has x aft, y right, z up.
//!
//! **Limits:** linear, at low Mach number; no friction and no flow separation;
//! the fuselage takes part only through the slender body, so its own yawing
//! moment in sideslip (Munk moment) is contained, its side wash on the fin is
//! not; no propeller.

use super::airplane_lattice::{AirplaneCoefficients, AirplaneLattice, Surface};
use super::derive::derive;
use super::model::{ControlSurface, Project, SurfaceMotion};
use crate::aero::lattice::{Lattice, Symmetry};

type Vec3 = [f64; 3];

/// Neutral point of the sections [chord fraction]: places the deck lines of
/// the derived geometry, without effect on the lattice.
const NEUTRAL_POINT_FRACTION: f64 = 0.25;
const KMH_PER_M_S: f64 = 3.6;

/// Derivatives per radian about the reference point.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Coefficients {
    /// Lift, upward [-].
    pub lift: f64,
    /// Side force, to the right [-].
    pub side: f64,
    /// Rolling moment, right wing down [-] (per S b).
    pub roll: f64,
    /// Pitching moment, nose up [-] (per S c).
    pub pitch: f64,
    /// Yawing moment, nose right [-] (per S b).
    pub yaw: f64,
}

/// Derivatives of one control surface per radian of deflection.
#[derive(Clone, Debug, PartialEq)]
pub struct ControlDerivatives {
    pub surface: Surface,
    pub name: String,
    pub motion: SurfaceMotion,
    pub per_rad: Coefficients,
}

/// The derivatives of the airplane.
#[derive(Clone, Debug, PartialEq)]
pub struct Derivatives {
    /// Reference point, global x and z [m].
    pub reference_x_m: f64,
    pub reference_z_m: f64,
    /// Lift coefficient of the flight state [-].
    pub lift_coefficient: f64,
    pub area_m2: f64,
    pub span_m: f64,
    pub chord_m: f64,
    pub alpha: Coefficients,
    /// Of the rate of the angle of attack per alpha-dot c / 2V: the lag of
    /// the downwash at an aft tail, which sees the angle of the wing later by
    /// its distance behind the aerodynamic centre of the wing (Etkin and Reid
    /// 1996, 5.5); zero for a canard and without a horizontal surface.
    pub alpha_rate: Coefficients,
    pub beta: Coefficients,
    /// Of sideslip as if there were no fuselage; None without one. The
    /// difference is the share of the fuselage, of potential flow (docs/
    /// PROJECT.md "Stability derivatives": 0.6 to 1.6 times the empirical
    /// values of Perkins and Hage and of Raymer).
    pub beta_without_fuselage: Option<Coefficients>,
    pub roll_rate: Coefficients,
    pub pitch_rate: Coefficients,
    pub yaw_rate: Coefficients,
    pub controls: Vec<ControlDerivatives>,
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// A motion: velocity of the air relative to the airplane at a point, per
/// unit of the motion and per flight speed [-].
type Motion<'a> = &'a dyn Fn(Vec3) -> Vec3;

/// The lattice of the whole airplane with its flight state.
struct Airplane<'a> {
    lattice: &'a Lattice,
    /// Circulation per flight speed of every box in the state [m].
    circulation: Vec<f64>,
    reference: Vec3,
    area_m2: f64,
    span_m: f64,
    chord_m: f64,
}

impl Airplane<'_> {
    /// Force and moment about the reference point of the right half and the
    /// fuselage, per dynamic pressure, from box loads `loads` (with those on
    /// the fuselage behind them) and the velocity `motion` acting on the
    /// circulation of the state.
    fn forces(&self, loads: &[f64], symmetry: Symmetry, motion: Option<Motion>) -> (Vec3, Vec3) {
        let lattice = self.lattice;
        let (mut force, mut moment) = ([0.0; 3], [0.0; 3]);
        let mut add = |at: Vec3, f: Vec3| {
            force = std::array::from_fn(|k| force[k] + f[k]);
            let m = cross(sub(at, self.reference), f);
            moment = std::array::from_fn(|k| moment[k] + m[k]);
        };
        for (k, b) in lattice.boxes.iter().enumerate() {
            let normal = lattice.strips[b.strip].normal;
            let (a, e) = lattice.bound_vortex(k);
            let middle = std::array::from_fn(|i| 0.5 * (a[i] + e[i]));
            let mut f = normal.map(|n| n * loads[k]);
            if let Some(motion) = motion {
                // Kutta-Joukowski on the circulation of the state:
                // F / q = 2 (Gamma / V) (v x l)
                let added = cross(motion(middle), sub(e, a));
                f = std::array::from_fn(|i| f[i] + 2.0 * self.circulation[k] * added[i]);
            }
            add(middle, f);
        }
        let axis = match symmetry {
            Symmetry::Symmetric => [0.0, 0.0, 1.0],
            Symmetry::Antisymmetric => [0.0, 1.0, 0.0],
        };
        let boxes = lattice.boxes.len();
        for (at, f) in lattice.body_points().into_iter().zip(&loads[boxes..]) {
            // the forces on the fuselage are those of both halves; halved
            // here, the sum below doubles them again
            add(at, axis.map(|a| 0.5 * a * f));
        }
        (force, moment)
    }

    /// Derivatives of a motion with the symmetry of the flow it gives.
    fn motion(&self, symmetry: Symmetry, motion: Motion) -> Coefficients {
        let lattice = self.lattice;
        let mut angles: Vec<f64> = (0..lattice.boxes.len())
            .map(|k| {
                let normal = lattice.strips[lattice.boxes[k].strip].normal;
                dot(motion(lattice.control_point(k)), normal)
            })
            .collect();
        let across = match symmetry {
            Symmetry::Symmetric => 2,
            Symmetry::Antisymmetric => 1,
        };
        angles.extend(lattice.body_points().into_iter().map(|p| motion(p)[across]));
        let loads = lattice.loads(&angles, symmetry);
        let (force, moment) = self.forces(&loads, symmetry, Some(motion));
        self.coefficients(force, moment, symmetry)
    }

    /// Coefficients of both halves in the axes of flight mechanics from the
    /// sums of the right half.
    fn coefficients(&self, force: Vec3, moment: Vec3, symmetry: Symmetry) -> Coefficients {
        let (s, b, c) = (self.area_m2, self.span_m, self.chord_m);
        // the left half doubles some components and cancels the others
        let both = |value: f64, symmetric: bool| {
            if symmetric == (symmetry == Symmetry::Symmetric) {
                2.0 * value
            } else {
                0.0
            }
        };
        Coefficients {
            lift: both(force[2], true) / s,
            side: both(force[1], false) / s,
            // lattice x aft, z up: roll and yaw change sign
            roll: -both(moment[0], false) / (s * b),
            pitch: both(moment[1], true) / (s * c),
            yaw: -both(moment[2], false) / (s * b),
        }
    }
}

/// The five motions of the rigid airplane.
struct Motions {
    alpha: Coefficients,
    beta: Coefficients,
    roll_rate: Coefficients,
    pitch_rate: Coefficients,
    yaw_rate: Coefficients,
}

impl<'a> Airplane<'a> {
    /// With the state at the lift coefficient `lift_coefficient`, reached by
    /// the angle of attack alone; `reference`: point of the moments [m];
    /// `(area, span, chord)` of the coefficients [m^2, m, m].
    fn new(
        lattice: &'a Lattice,
        reference: Vec3,
        (area_m2, span_m, chord_m): (f64, f64, f64),
        lift_coefficient: f64,
    ) -> Airplane<'a> {
        let mut airplane = Airplane {
            lattice,
            circulation: vec![0.0; lattice.boxes.len()],
            reference,
            area_m2,
            span_m,
            chord_m,
        };
        let by_alpha = lattice.loads(&lattice.incidence(), Symmetry::Symmetric);
        let (force, moment) = airplane.forces(&by_alpha, Symmetry::Symmetric, None);
        let lift_slope = airplane
            .coefficients(force, moment, Symmetry::Symmetric)
            .lift;
        // the state: circulation per flight speed, Gamma / V = load / (2 width)
        let state_alpha = lift_coefficient / lift_slope;
        airplane.circulation = lattice
            .boxes
            .iter()
            .zip(&by_alpha)
            .map(|(b, load)| state_alpha * load / (2.0 * lattice.strips[b.strip].width_m()))
            .collect();
        airplane
    }

    fn motions(&self) -> Motions {
        let reference = self.reference;
        let (half_span, half_chord) = (0.5 * self.span_m, 0.5 * self.chord_m);
        // rates: the air moves against the airplane, v = -(omega x r); omega
        // in the axes of the lattice: roll right wing down is about -x, yaw
        // nose right about -z
        let rotation = |omega: Vec3| {
            move |p: Vec3| {
                let v = cross(omega, sub(p, reference));
                v.map(|x| -x)
            }
        };
        Motions {
            // the air comes from below
            alpha: self.motion(Symmetry::Symmetric, &|_| [0.0, 0.0, 1.0]),
            // the wind from the right moves the air to the left
            beta: self.motion(Symmetry::Antisymmetric, &|_| [0.0, -1.0, 0.0]),
            roll_rate: self.motion(
                Symmetry::Antisymmetric,
                &rotation([-1.0 / half_span, 0.0, 0.0]),
            ),
            pitch_rate: self.motion(Symmetry::Symmetric, &rotation([0.0, 1.0 / half_chord, 0.0])),
            yaw_rate: self.motion(
                Symmetry::Antisymmetric,
                &rotation([0.0, 0.0, -1.0 / half_span]),
            ),
        }
    }
}

/// Lift coefficient of the flight state: the mass case `mass_case` (index) in
/// level flight at the speed `speed_kmh` [km/h EAS].
pub fn state_lift_coefficient(project: &Project, mass_case: usize, speed_kmh: f64) -> Option<f64> {
    let derived = derive(project, NEUTRAL_POINT_FRACTION);
    let mass = project.mass_cases.get(mass_case)?.mass_kg;
    let density = crate::consts::isa_density(0.0);
    let speed = speed_kmh / KMH_PER_M_S;
    let lift = mass * crate::consts::G0;
    Some(lift / (0.5 * density * speed * speed * derived.wing.area_m2))
}

/// Derivatives about the centre of gravity of the mass case `mass_case`
/// (index) at the lift coefficient `lift_coefficient` of the state, reached
/// by the angle of attack alone. None without the mass case or for a
/// degenerate lattice.
pub fn compute(project: &Project, mass_case: usize, lift_coefficient: f64) -> Option<Derivatives> {
    let derived = derive(project, NEUTRAL_POINT_FRACTION);
    let cg_x_m = derived.mass_cases.get(mass_case)?.cg_x_m;
    compute_about(project, (cg_x_m, None), lift_coefficient)
}

/// [`compute`] about the point at global x and z [m]; z None: the axis of the
/// fuselage, without one the root of the wing.
pub fn compute_about(
    project: &Project,
    (x_m, z_m): (f64, Option<f64>),
    lift_coefficient: f64,
) -> Option<Derivatives> {
    let derived = derive(project, NEUTRAL_POINT_FRACTION);
    let whole = AirplaneLattice::new(project, &derived, 0.0, |_| true)?;
    let reference_z_m = whole
        .lattice
        .body()
        .map_or(derived.wing.global_z(0.0), |b| b.axis_z_m);
    let reference_z_m = z_m.unwrap_or(reference_z_m);
    let reference = [x_m, 0.0, reference_z_m];
    let wing = &derived.wing;
    let sizes = (wing.area_m2, 2.0 * wing.half_span_m, wing.mac_m);
    let airplane = Airplane::new(&whole.lattice, reference, sizes, lift_coefficient);
    let motions = airplane.motions();
    let beta_without_fuselage = match whole.lattice.body() {
        Some(_) => {
            let alone = AirplaneLattice::without_fuselage(project, &derived, 0.0, |_| true)?;
            Some(
                Airplane::new(&alone.lattice, reference, sizes, lift_coefficient)
                    .motions()
                    .beta,
            )
        }
        None => None,
    };
    let mut controls = Vec::new();
    let components = &project.components;
    let mut add_controls = |surface: Surface, list: &[ControlSurface]| {
        if whole.part(surface).is_none() {
            return;
        }
        for control in list {
            let symmetry = match control.motion {
                // rudders: those of fins on the wing tips both the same way
                // round, nose to one side
                _ if matches!(surface, Surface::Fin | Surface::TipFin) => Symmetry::Antisymmetric,
                SurfaceMotion::Antisymmetric => Symmetry::Antisymmetric,
                SurfaceMotion::Symmetric => Symmetry::Symmetric,
            };
            let loads = whole.deflection_in(surface, control, symmetry);
            let (force, moment) = airplane.forces(&loads, symmetry, None);
            controls.push(ControlDerivatives {
                surface,
                name: control.name.clone(),
                motion: control.motion,
                per_rad: airplane.coefficients(force, moment, symmetry),
            });
        }
    };
    add_controls(Surface::Wing, &components.wing.control_surfaces);
    if let Some(tail) = &components.horizontal_tail {
        add_controls(Surface::Horizontal, &tail.control_surfaces);
    }
    if let Some(fin) = &components.vertical_tail {
        let surface = if components.wing_tip_fins().is_some() {
            Surface::TipFin
        } else {
            Surface::Fin
        };
        add_controls(surface, &fin.control_surfaces);
    }
    Some(Derivatives {
        reference_x_m: reference[0],
        reference_z_m,
        lift_coefficient,
        area_m2: sizes.0,
        span_m: sizes.1,
        chord_m: sizes.2,
        alpha: motions.alpha,
        beta: motions.beta,
        alpha_rate: alpha_rate(project, &derived, &whole, &airplane).unwrap_or_default(),
        beta_without_fuselage,
        roll_rate: motions.roll_rate,
        pitch_rate: motions.pitch_rate,
        yaw_rate: motions.yaw_rate,
        controls,
    })
}

/// Derivatives of alpha-dot: the angle of the horizontal surface lags by
/// d eps / d alpha times its distance behind the aerodynamic centre of the
/// wing. None for a canard or without a horizontal surface.
fn alpha_rate(
    project: &Project,
    derived: &super::derive::Derived,
    whole: &AirplaneLattice,
    airplane: &Airplane,
) -> Option<Coefficients> {
    let coefficients = AirplaneCoefficients::new(project, derived, 0.0)?;
    let downwash = 1.0 - coefficients.horizontal?.wash_factor;
    if downwash <= 0.0 {
        return None;
    }
    let part = whole.part(Surface::Horizontal)?;
    let lattice = &whole.lattice;
    let wing_x = coefficients.wing_aerodynamic_center_x_m;
    let half_chord = 0.5 * airplane.chord_m;
    let angles: Vec<f64> = (0..lattice.boxes.len())
        .map(|k| {
            let strip = lattice.boxes[k].strip;
            if !part.strips.contains(&strip) {
                return 0.0;
            }
            // the downwash of the angle a moment ago: the tail sees more
            // by d eps/d alpha l / (c/2) per alpha-dot c / 2V
            let behind = lattice.control_point(k)[0] - wing_x;
            downwash * behind / half_chord * lattice.strips[strip].normal[2]
        })
        .collect();
    let loads = lattice.loads(&angles, Symmetry::Symmetric);
    let (force, moment) = airplane.forces(&loads, Symmetry::Symmetric, None);
    Some(airplane.coefficients(force, moment, Symmetry::Symmetric))
}

/// Static margin from the derivatives [mean chord]: (x_np - x_cg) / c.
pub fn static_margin(d: &Derivatives) -> f64 {
    -d.alpha.pitch / d.alpha.lift
}

/// The derivatives as text.
pub fn to_listing(d: &Derivatives) -> String {
    let row = |name: &str, c: &Coefficients| {
        format!(
            "   {name:<14} {:9.4} {:9.4} {:9.4} {:9.4} {:9.4}\n",
            c.lift, c.side, c.roll, c.pitch, c.yaw
        )
    };
    let mut text = format!(
        " Stabilitätsbeiwerte aus dem Wirbelgitter, starres Flugzeug\n \
         Bezugspunkt x = {:.3} m, z = {:.3} m; CL des Zustands {:.3}; S = {:.3} m², b = {:.3} m, c = {:.3} m\n \
         Achsen der Flugmechanik: Rollen rechte Fläche ab, Nicken Nase auf, Gieren Nase rechts positiv\n \
         je rad; Drehraten je p b/2V, q c/2V, r b/2V\n\n{:18}{:>10}{:>10}{:>10}{:>10}{:>10}\n",
        d.reference_x_m, d.reference_z_m, d.lift_coefficient, d.area_m2, d.span_m, d.chord_m,
        "", "CL", "CY", "Cl", "Cm", "Cn"
    );
    text += &row("Anstellwinkel", &d.alpha);
    text += &row("α-Änderung", &d.alpha_rate);
    text += &row("Schiebewinkel", &d.beta);
    if let Some(beta) = &d.beta_without_fuselage {
        text += &row(" ohne Rumpf", beta);
    }
    text += &row("Rollrate", &d.roll_rate);
    text += &row("Nickrate", &d.pitch_rate);
    text += &row("Gierrate", &d.yaw_rate);
    for c in &d.controls {
        text += &row(&c.name, &c.per_rad);
    }
    text += &format!(
        "\n Rumpf als schlanker Körper in Potentialströmung; sein Anteil an Cn_β ist der Unterschied\n \
         zur Zeile ohne Rumpf\n\n Stabilitätsmaß (Neutralpunkt hinter Schwerpunkt) {:.1} % der Bezugstiefe\n",
        100.0 * static_margin(d)
    );
    text
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aero::lattice::{span_stations, Edge, Strip};
    use crate::consts::PI;

    fn project(name: &str) -> Project {
        let path = format!("../../examples/{name}");
        crate::project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
    }

    /// Flat wing of span 2 with the chord `chord(y)` and a straight
    /// quarter-chord line on x = 0.
    fn wing(chord: impl Fn(f64) -> f64, strips: usize) -> Lattice {
        let edge = |y: f64| {
            let c = chord(y);
            Edge {
                leading_edge: [-0.25 * c, y, 0.0],
                chord_m: c,
            }
        };
        let strips = span_stations(strips, false, &[])
            .into_iter()
            .map(|[a, control, b]| Strip {
                a: edge(a),
                b: edge(b),
                normal: [0.0, 0.0, 1.0],
                lift_slope_per_rad: 2.0 * PI,
                rows: (0..=6).map(|k| f64::from(k) / 6.0).collect(),
                control_span: (control - a) / (b - a),
                surface: 0,
                body_section: None,
            })
            .collect();
        Lattice::new(strips, None, 0.0).unwrap()
    }

    /// Elliptical wing: roll damping of the lifting line,
    /// C_lp = -pi A / (4 (A + 4)) (second Fourier term of the circulation;
    /// H. Glauert, "The Elements of Aerofoil and Airscrew Theory", ch. XI),
    /// reached at large aspect ratio; at small ones the lifting surface gives
    /// less (aspect ratio 8: 10 %), as its lift slope is below the lifting
    /// line and near that of Helmbold, 2 pi A / (2 + sqrt(A^2 + 4)).
    #[test]
    fn roll_damping_of_the_elliptical_wing() {
        let motions = |aspect: f64| {
            let root = 8.0 / (PI * aspect);
            let lattice = wing(|y| (root * (1.0 - y * y).max(0.0).sqrt()).max(1e-3), 60);
            let area = PI * root / 2.0;
            Airplane::new(&lattice, [0.0; 3], (area, 2.0, area / 2.0), 0.0).motions()
        };
        let long = motions(40.0);
        let line = -PI * 40.0 / (4.0 * 44.0);
        assert!(
            (long.roll_rate.roll / line - 1.0).abs() < 0.02,
            "{:?}",
            long.roll_rate
        );
        assert!(long.roll_rate.yaw.abs() < 1e-12 && long.roll_rate.lift == 0.0);
        let short = motions(8.0);
        let helmbold = 2.0 * PI * 8.0 / (2.0 + 68f64.sqrt());
        assert!(
            (short.alpha.lift / helmbold - 1.0).abs() < 0.03,
            "{:?}",
            short.alpha
        );
        let line = -PI * 8.0 / (4.0 * 12.0);
        assert!((0.85..0.95).contains(&(short.roll_rate.roll / line)));
    }

    /// Pitch about the quarter chord of a long rectangular wing: the flow
    /// at three quarters of the chord turns by q c / 2V, so C_Lq is near
    /// C_L alpha.
    #[test]
    fn pitch_rate_of_a_long_wing() {
        let lattice = wing(|_| 0.1, 40);
        let airplane = Airplane::new(&lattice, [0.0; 3], (0.2, 2.0, 0.1), 0.0);
        let motions = airplane.motions();
        let ratio = motions.pitch_rate.lift / motions.alpha.lift;
        assert!((ratio - 1.0).abs() < 0.05, "{ratio}");
    }

    /// Signs of a stable airplane with a fin and dihedral.
    #[test]
    fn signs_of_the_legacy() {
        let p = project("legacy/LEGACY_PROJECT.json");
        let d = compute(&p, 0, 0.5).unwrap();
        assert!(d.alpha.lift > 3.0 && d.alpha.pitch < 0.0, "{:?}", d.alpha);
        assert!(d.beta.side < 0.0 && d.beta.roll < 0.0, "{:?}", d.beta);
        let alone = d.beta_without_fuselage.unwrap();
        assert!(alone.yaw > 0.05 && alone.yaw > d.beta.yaw, "{alone:?}");
        assert!(d.roll_rate.roll < -0.3, "{:?}", d.roll_rate);
        assert!(d.pitch_rate.pitch < 0.0 && d.yaw_rate.yaw < 0.0);
        let rudder = d.controls.iter().find(|c| c.name == "rudder").unwrap();
        // trailing edge to the left pushes the tail right: nose left
        assert!(rudder.per_rad.yaw.abs() > 0.03, "{rudder:?}");
        assert!(static_margin(&d) > 0.05);
    }
}
