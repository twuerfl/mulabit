//! Flight modes of the rigid airplane: short period and phugoid, Dutch roll,
//! roll and spiral, from the stability derivatives
//! ([`super::stability`]) and the mass and inertia of the stick model.
//!
//! Small motions about level flight, longitudinal and lateral apart, in body
//! axes equal to the stability axes (B. Etkin, L. D. Reid, "Dynamics of
//! Flight", 3rd ed., Wiley 1996, sections 4.9 and 6.2): state (u, w, q, theta)
//! and (v, p, r, phi). The roots of the characteristic polynomial of each
//! matrix are the modes.
//!
//! **Limits:** the derivatives of [`super::stability`] (rigid, linear, no
//! propeller); no change of thrust with speed; the lag of the downwash at an
//! aft tail (C_m alpha-dot) from the tail share of the pitch damping; no
//! change of the derivatives with the Mach number.

use super::stability::Derivatives;
use crate::consts::G0;

/// Steps of the root search [-]; the quartic converges in some ten.
const ROOT_ITERATIONS: usize = 500;
/// Change of a root below which it has converged [1/s].
const ROOT_TOLERANCE: f64 = 1e-12;
/// Imaginary part of a root below which it is real [1/s].
const REAL_ROOT: f64 = 1e-9;

/// Complex number (re, im).
type Complex = (f64, f64);

fn mul(a: Complex, b: Complex) -> Complex {
    (a.0 * b.0 - a.1 * b.1, a.0 * b.1 + a.1 * b.0)
}

fn div(a: Complex, b: Complex) -> Complex {
    let d = b.0 * b.0 + b.1 * b.1;
    ((a.0 * b.0 + a.1 * b.1) / d, (a.1 * b.0 - a.0 * b.1) / d)
}

/// Coefficients c of det(s I - A) = s^4 + c[0] s^3 + c[1] s^2 + c[2] s + c[3]
/// (Faddeev-LeVerrier).
fn characteristic(a: &[[f64; 4]; 4]) -> [f64; 4] {
    let mut m = [[0.0; 4]; 4];
    let mut c = [0.0; 4];
    let mut previous = 1.0;
    for k in 1..=4 {
        // M_k = A M_(k-1) + c_(k-1) I, c_k = -tr(A M_k) / k
        let mut next = [[0.0; 4]; 4];
        for i in 0..4 {
            for j in 0..4 {
                next[i][j] = (0..4).map(|l| a[i][l] * m[l][j]).sum::<f64>();
            }
            next[i][i] += previous;
        }
        m = next;
        let trace: f64 = (0..4)
            .map(|i| (0..4).map(|l| a[i][l] * m[l][i]).sum::<f64>())
            .sum();
        previous = -trace / k as f64;
        c[k - 1] = previous;
    }
    c
}

/// Roots of the polynomial (Durand-Kerner), sorted by the real part.
fn roots(c: [f64; 4]) -> Vec<Complex> {
    let value = |s: Complex| {
        let mut p = (1.0, 0.0);
        for k in c {
            p = mul(p, s);
            p.0 += k;
        }
        p
    };
    let scale = 1.0 + c.iter().fold(0.0f64, |m, k| m.max(k.abs()));
    // starting points on a circle, not on the axes
    let mut z: Vec<Complex> = (0..4)
        .map(|k| {
            let angle = 0.4 + std::f64::consts::FRAC_PI_2 * k as f64;
            (scale * angle.cos(), scale * angle.sin())
        })
        .collect();
    for _ in 0..ROOT_ITERATIONS {
        let mut largest = 0.0f64;
        for i in 0..4 {
            let mut denominator = (1.0, 0.0);
            for j in (0..4).filter(|&j| j != i) {
                denominator = mul(denominator, (z[i].0 - z[j].0, z[i].1 - z[j].1));
            }
            let step = div(value(z[i]), denominator);
            z[i] = (z[i].0 - step.0, z[i].1 - step.1);
            largest = largest.max(step.0.hypot(step.1));
        }
        if largest < ROOT_TOLERANCE {
            break;
        }
    }
    for root in &mut z {
        if root.1.abs() < REAL_ROOT {
            root.1 = 0.0;
        }
    }
    z.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    z
}

/// One mode.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mode {
    /// Root s = re + i im [1/s].
    pub re: f64,
    pub im: f64,
}

impl Mode {
    /// Undamped natural frequency [rad/s].
    pub fn natural_frequency(&self) -> f64 {
        self.re.hypot(self.im)
    }

    /// Damping ratio [-]: 1 for a real root that dies out, -1 for one that
    /// grows.
    pub fn damping_ratio(&self) -> f64 {
        -self.re / self.natural_frequency()
    }

    /// Period [s]; None for a real root.
    pub fn period_s(&self) -> Option<f64> {
        (self.im != 0.0).then(|| 2.0 * std::f64::consts::PI / self.im.abs())
    }

    /// Time to half (dying out) or double (growing) amplitude [s].
    pub fn half_or_double_s(&self) -> f64 {
        std::f64::consts::LN_2 / self.re.abs()
    }
}

/// The modes of the airplane.
#[derive(Clone, Debug, PartialEq)]
pub struct FlightModes {
    pub speed_m_s: f64,
    /// Drag coefficient of the state; None: computed without drag.
    pub drag_coefficient: Option<f64>,
    pub short_period: Vec<Mode>,
    pub phugoid: Vec<Mode>,
    pub dutch_roll: Vec<Mode>,
    pub roll: Vec<Mode>,
    pub spiral: Vec<Mode>,
}

/// Mass, inertia and flight state.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct State {
    pub mass_kg: f64,
    /// About the centre of gravity, Ixx, Iyy, Izz [kg m^2] and the product
    /// Ixz = INT x z dm in body axes (x forward, z down) [kg m^2].
    pub inertia_kg_m2: [f64; 3],
    pub product_xz_kg_m2: f64,
    pub speed_m_s: f64,
    pub density_kg_m3: f64,
    /// (C_D0, Oswald factor), None without drag.
    pub drag: Option<(f64, f64)>,
}

/// The modes.
pub fn compute(d: &Derivatives, s: &State) -> FlightModes {
    compute_with_beta(d, s, &d.beta)
}

/// [`compute`] with other derivatives of sideslip.
pub fn compute_with_beta(
    d: &Derivatives,
    s: &State,
    beta: &super::stability::Coefficients,
) -> FlightModes {
    let (m, u0, rho) = (s.mass_kg, s.speed_m_s, s.density_kg_m3);
    let (area, span, chord) = (d.area_m2, d.span_m, d.chord_m);
    let [ixx, iyy, izz] = s.inertia_kg_m2;
    let ixz = s.product_xz_kg_m2;
    let cl = d.lift_coefficient;
    let aspect = span * span / area;
    let pi = std::f64::consts::PI;
    let (cd, cd_alpha) = match s.drag {
        Some((zero, e)) => (
            Some(zero + cl * cl / (pi * aspect * e)),
            2.0 * cl * d.alpha.lift / (pi * aspect * e),
        ),
        None => (None, 0.0),
    };
    let drag = cd.unwrap_or(0.0);
    let q = 0.5 * rho * u0;
    // longitudinal, Etkin (4.9,18); C_L alpha-dot and C_m alpha-dot from the
    // lag of the downwash
    let x_u = -2.0 * q * area * drag;
    let x_w = q * area * (cl - cd_alpha);
    let z_u = -2.0 * q * area * cl;
    let z_w = -q * area * (d.alpha.lift + drag);
    let z_q = -0.5 * q * chord * area * d.pitch_rate.lift;
    let z_wdot = -0.25 * rho * chord * area * d.alpha_rate.lift;
    let m_w = q * chord * area * d.alpha.pitch;
    let m_q = 0.5 * q * chord * chord * area * d.pitch_rate.pitch;
    let m_wdot = 0.25 * rho * chord * chord * area * d.alpha_rate.pitch;
    let mz = m - z_wdot;
    let longitudinal = [
        [x_u / m, x_w / m, 0.0, -G0],
        [z_u / mz, z_w / mz, (z_q + m * u0) / mz, 0.0],
        [
            m_wdot * z_u / mz / iyy,
            (m_w + m_wdot * z_w / mz) / iyy,
            (m_q + m_wdot * (z_q + m * u0) / mz) / iyy,
            0.0,
        ],
        [0.0, 0.0, 1.0, 0.0],
    ];
    // lateral, Etkin (4.9,19)
    let y_v = q * area * beta.side;
    let y_p = 0.5 * q * span * area * d.roll_rate.side;
    let y_r = 0.5 * q * span * area * d.yaw_rate.side;
    let l_v = q * span * area * beta.roll;
    let l_p = 0.5 * q * span * span * area * d.roll_rate.roll;
    let l_r = 0.5 * q * span * span * area * d.yaw_rate.roll;
    let n_v = q * span * area * beta.yaw;
    let n_p = 0.5 * q * span * span * area * d.roll_rate.yaw;
    let n_r = 0.5 * q * span * span * area * d.yaw_rate.yaw;
    let det = ixx * izz - ixz * ixz;
    let (ix, iz, ixz_) = (det / izz, det / ixx, ixz / det);
    let lateral = [
        [y_v / m, y_p / m, y_r / m - u0, G0],
        [
            l_v / ix + ixz_ * n_v,
            l_p / ix + ixz_ * n_p,
            l_r / ix + ixz_ * n_r,
            0.0,
        ],
        [
            ixz_ * l_v + n_v / iz,
            ixz_ * l_p + n_p / iz,
            ixz_ * l_r + n_r / iz,
            0.0,
        ],
        [0.0, 1.0, 0.0, 0.0],
    ];
    let as_modes = |roots: &[Complex]| -> Vec<Mode> {
        roots.iter().map(|r| Mode { re: r.0, im: r.1 }).collect()
    };
    // longitudinal: the pair of the higher frequency is the short period
    let mut long = roots(characteristic(&longitudinal));
    long.sort_by(|a, b| a.0.hypot(a.1).total_cmp(&b.0.hypot(b.1)));
    let (phugoid, short_period) = long.split_at(2);
    // lateral: the complex pair is the Dutch roll, of the real roots the
    // faster one the roll, the slower the spiral
    let lat = roots(characteristic(&lateral));
    let (mut complex, mut real): (Vec<Complex>, Vec<Complex>) =
        lat.iter().partition(|r| r.1 != 0.0);
    real.sort_by(|a, b| a.0.abs().total_cmp(&b.0.abs()));
    // four real roots: the two in the middle are the Dutch roll that no
    // longer oscillates
    if real.len() == 4 {
        complex = vec![real[1], real[2]];
        real = vec![real[0], real[3]];
    }
    let (spiral, roll) = (vec![real[0]], vec![real[1]]);
    FlightModes {
        speed_m_s: u0,
        drag_coefficient: cd,
        short_period: as_modes(short_period),
        phugoid: as_modes(phugoid),
        dutch_roll: as_modes(&complex),
        roll: as_modes(&roll),
        spiral: as_modes(&spiral),
    }
}

/// The modes as text.
pub fn to_listing(f: &FlightModes) -> String {
    let mut text = format!(
        "\n Eigenbewegungen des starren Flugzeugs bei {:.1} m/s, {}\n \
         {:<16}{:>10}{:>10}{:>10}{:>10}{:>16}\n",
        f.speed_m_s,
        f.drag_coefficient.map_or(
            "ohne Widerstand (aerodynamics.drag fehlt): Dämpfung der Phygoide nicht angegeben"
                .into(),
            |cd| format!("CD {cd:.4}")
        ),
        "",
        "Re [1/s]",
        "Im [1/s]",
        "ω0 [1/s]",
        "ζ",
        "T½ / T2 [s]",
    );
    let groups = [
        ("Anstellwinkel", &f.short_period),
        ("Phygoide", &f.phugoid),
        ("Taumeln", &f.dutch_roll),
        ("Rollen", &f.roll),
        ("Spirale", &f.spiral),
    ];
    lines(&mut text, f, &groups);
    text
}

/// The lateral modes alone, under a heading.
pub fn lateral_listing(f: &FlightModes, heading: &str) -> String {
    let mut text = format!(" {heading}\n");
    let groups = [
        ("Taumeln", &f.dutch_roll),
        ("Rollen", &f.roll),
        ("Spirale", &f.spiral),
    ];
    lines(&mut text, f, &groups);
    text
}

fn lines(text: &mut String, f: &FlightModes, groups: &[(&str, &Vec<Mode>)]) {
    for &(name, modes) in groups {
        // one line per pair: the root with the positive imaginary part
        for mode in modes.iter().filter(|m| m.im >= 0.0) {
            let undamped = name == "Phygoide" && f.drag_coefficient.is_none();
            let time = if undamped || mode.re == 0.0 {
                "–".to_string()
            } else if mode.re < 0.0 {
                format!("T½ {:.2}", mode.half_or_double_s())
            } else {
                format!("T2 {:.2}", mode.half_or_double_s())
            };
            let damping = if undamped {
                "–".to_string()
            } else {
                format!("{:.3}", mode.damping_ratio())
            };
            *text += &format!(
                "   {name:<14}{:>10.4}{:>10.4}{:>10.4}{:>10}{:>16}{}\n",
                mode.re,
                mode.im,
                mode.natural_frequency(),
                damping,
                time,
                mode.period_s()
                    .map_or(String::new(), |t| format!("   Periode {t:.1} s"))
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roots_of_a_known_polynomial() {
        // (s + 1)(s + 2)(s^2 + 2 s + 5): roots -1, -2, -1 +- 2i
        let c = [5.0, 13.0, 19.0, 10.0];
        let r = roots(c);
        for expected in [(-2.0, 0.0), (-1.0, -2.0), (-1.0, 0.0), (-1.0, 2.0)] {
            let near = |a: &Complex| (a.0 - expected.0).hypot(a.1 - expected.1) < 1e-9;
            assert!(r.iter().any(near), "{r:?}");
        }
        let a = [
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
            [-10.0, -19.0, -13.0, -5.0],
        ];
        let p = characteristic(&a);
        for (x, y) in p.iter().zip(c) {
            assert!((x - y).abs() < 1e-12, "{p:?}");
        }
    }

    /// The phugoid without drag and with a stiff short period: period of
    /// Lanchester, T = pi sqrt(2) V / g (Etkin, 6.2), which holds the angle of
    /// attack; a weak pitch stiffness lengthens it.
    #[test]
    fn lanchester_phugoid() {
        let coefficients = |lift, side, roll, pitch, yaw| super::super::stability::Coefficients {
            lift,
            side,
            roll,
            pitch,
            yaw,
        };
        let speed = 60.0;
        let (mass, area) = (1000.0, 12.0);
        let cl = mass * G0 / (0.5 * 1.225 * speed * speed * area);
        let d = Derivatives {
            reference_x_m: 0.0,
            reference_z_m: 0.0,
            lift_coefficient: cl,
            area_m2: area,
            span_m: 10.0,
            chord_m: 1.2,
            alpha: coefficients(5.0, 0.0, 0.0, -20.0, 0.0),
            alpha_rate: coefficients(0.0, 0.0, 0.0, 0.0, 0.0),
            beta: coefficients(0.0, -0.3, -0.05, 0.06, 0.0),
            beta_without_fuselage: None,
            roll_rate: coefficients(0.0, 0.0, -0.45, 0.0, -0.03),
            pitch_rate: coefficients(8.0, 0.0, 0.0, -15.0, 0.0),
            yaw_rate: coefficients(0.0, 0.2, 0.08, 0.0, -0.1),
            controls: Vec::new(),
        };
        let state = State {
            mass_kg: mass,
            inertia_kg_m2: [1500.0, 1800.0, 3000.0],
            product_xz_kg_m2: 0.0,
            speed_m_s: speed,
            density_kg_m3: 1.225,
            drag: None,
        };
        let f = compute(&d, &state);
        let period = f.phugoid[0].period_s().unwrap();
        let lanchester = std::f64::consts::PI * 2f64.sqrt() * speed / G0;
        assert!(
            (period / lanchester - 1.0).abs() < 0.03,
            "{period} {lanchester}"
        );
        assert!(f.short_period[0].damping_ratio() > 0.1);
        assert_eq!(
            (f.dutch_roll.len(), f.roll.len(), f.spiral.len()),
            (2, 1, 1)
        );
        assert!(f.roll[0].re < -1.0 && f.dutch_roll[0].damping_ratio() > 0.0);
        // drag damps the phugoid
        let damped = compute(
            &d,
            &State {
                drag: Some((0.025, 0.8)),
                ..state
            },
        );
        assert!(damped.phugoid[0].damping_ratio() > 0.01);
    }
}
