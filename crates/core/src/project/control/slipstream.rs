//! Propeller slipstream on the wing flaps (CS 23.345(d); 14 CFR 23.345(d)
//! before Amdt. 23-64): with the flaps fully extended at VF the flaps are
//! designed, taken separately, for
//!
//! * (d)(1) a head-on gust of 25 ft/s EAS combined with the slipstream of
//!   75 % of the maximum continuous power, and
//! * (d)(2) the slipstream of the maximum take-off power.
//!
//! (23.345(c) lets the loads on the airplane as a whole ignore thrust and
//! slipstream; the requirement is on the flaps, their mechanism and their
//! supports only.)
//!
//! Model: actuator-disc momentum theory (Glauert; McCormick, Aerodynamics,
//! Aeronautics and Flight Mechanics, ch. 6), uniform disc loading, no
//! swirl, sea-level density with EAS:
//!
//! * thrust T = eta P / V, at most the ideal thrust of the disc
//!   (P = T (V + v_i));
//! * induced velocity at the disc T = 2 rho A v_i (V + v_i),
//!   v_i = (sqrt(V^2 + 2 T/(rho A)) - V) / 2;
//! * velocity increase on the axis at the distance d behind the disc
//!   v(d) = v_i (1 + d / sqrt(d^2 + R^2)) (2 v_i in the far wake);
//! * stream-tube radius from continuity R_d = R sqrt((V + v_i)/(V + v(d)));
//! * dynamic-pressure ratio inside the tube ((V + v(d))/V)^2 (far wake:
//!   1 + T/(q A)).
//!
//! The flap sees the partially contracted stream at its own distance from
//! the disc (centre of pressure of the flap at its inner end): the
//! contraction is evaluated where the load acts instead of assuming the
//! far wake. On a typical single the flaps lie 2-3 propeller radii behind
//! the disc, where v(d) is within a few per cent of the far-wake value.
//! The slipstream is a circle of radius R_d about the thrust line
//! (y = 0, z = axis); a flap station lies in it when its hinge-line point
//! (y, z) is inside the circle, so the vertical offset of a low or high
//! wing and the dihedral shorten the overlap.

use super::super::derive::SurfaceGeometry;
use crate::consts::PI;
use schemars::JsonSchema;
use serde::Serialize;

/// CS 23.345(d)(1): fraction of the maximum continuous power whose
/// slipstream is combined with the 25 ft/s head-on gust [-].
pub const HEAD_ON_GUST_POWER_FRACTION: f64 = 0.75;

/// Bisection steps of the ideal-thrust solution [-]: halving the bracket
/// 200 times reaches the f64 resolution for any realistic velocity; the
/// count only costs time.
const BISECTION_STEPS: usize = 200;

/// Samples along the flap span used to locate the slipstream boundary
/// before the bisection [-]. Chosen by the port: the overlap of a circle
/// with a (nearly straight) hinge line is one interval; 200 samples find
/// it for any flap longer than half a percent of its span inside the
/// stream.
const OVERLAP_SAMPLES: usize = 200;

/// Propeller and power data of the slipstream estimate (SI).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Propeller {
    /// Maximum continuous shaft power [W] (23.345(d)(1): 75 % of it).
    pub max_continuous_power_w: f64,
    /// Take-off shaft power [W] (23.345(d)(2)).
    pub takeoff_power_w: f64,
    /// Disc diameter [m].
    pub diameter_m: f64,
    /// Propeller efficiency [-]; None: ideal actuator disc.
    pub efficiency: Option<f64>,
    /// Global x of the disc [m].
    pub disc_x_m: f64,
    /// Global z of the thrust line [m] (the axis lies at y = 0).
    pub axis_z_m: f64,
}

impl Propeller {
    /// Disc radius [m].
    pub fn radius_m(&self) -> f64 {
        0.5 * self.diameter_m
    }

    /// Disc area [m^2].
    pub fn disc_area_m2(&self) -> f64 {
        PI * self.radius_m().powi(2)
    }
}

/// Slipstream of a flap case (serialized with the case).
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct SlipstreamRegion {
    /// Shaft power of the case [kW].
    pub power_kw: f64,
    /// Propeller efficiency used, T V / P [-].
    pub efficiency: f64,
    /// Thrust [N].
    pub thrust_n: f64,
    /// Induced velocity at the disc v_i [m/s].
    pub disc_induced_velocity_m_per_s: f64,
    /// Distance of the flap (centre of pressure at its inner end) behind
    /// the disc [m].
    pub axial_distance_m: f64,
    /// Slipstream velocity at the flap / flight speed (V + v(d))/V [-].
    pub velocity_ratio: f64,
    /// Far-wake velocity ratio (V + 2 v_i)/V [-] (reference).
    pub far_wake_velocity_ratio: f64,
    /// Dynamic pressure in the slipstream / free stream [-].
    pub dynamic_pressure_ratio: f64,
    /// Slipstream radius at the flap [m].
    pub radius_m: f64,
    /// Global z of the thrust line [m].
    pub axis_z_m: f64,
    /// Span range of the flap inside the slipstream [m] (inner, outer);
    /// null: no overlap.
    pub overlap_m: Option<[f64; 2]>,
}

impl SlipstreamRegion {
    /// Length of the flap span inside the slipstream [m].
    pub fn overlap_length_m(&self) -> f64 {
        self.overlap_m.map_or(0.0, |[a, b]| b - a)
    }

    /// Factor on the free-stream dynamic pressure at span station y [-].
    pub fn pressure_factor(&self, y: f64) -> f64 {
        match self.overlap_m {
            Some([a, b]) if y >= a && y <= b => self.dynamic_pressure_ratio,
            _ => 1.0,
        }
    }
}

/// Induced velocity at the disc for the thrust T [m/s]:
/// v_i = (sqrt(V^2 + 2 T/(rho A)) - V)/2. None for a degenerate disc.
pub fn disc_induced_velocity(
    thrust_n: f64,
    density_kg_m3: f64,
    disc_area_m2: f64,
    speed_m_s: f64,
) -> Option<f64> {
    (density_kg_m3 > 0.0 && disc_area_m2 > 0.0 && speed_m_s >= 0.0 && thrust_n >= 0.0).then(|| {
        0.5 * ((speed_m_s * speed_m_s + 2.0 * thrust_n / (density_kg_m3 * disc_area_m2)).sqrt()
            - speed_m_s)
    })
}

/// Ideal thrust of the actuator disc for the power P [N]: the root of
/// P = 2 rho A v_i (V + v_i)^2, T = P / (V + v_i). None for a degenerate
/// disc or no power.
pub fn ideal_thrust_n(
    power_w: f64,
    density_kg_m3: f64,
    disc_area_m2: f64,
    speed_m_s: f64,
) -> Option<f64> {
    if !(power_w > 0.0 && density_kg_m3 > 0.0 && disc_area_m2 > 0.0 && speed_m_s >= 0.0) {
        return None;
    }
    let k = 2.0 * density_kg_m3 * disc_area_m2;
    let power = |v: f64| k * v * (speed_m_s + v).powi(2);
    // static case v = (P/k)^(1/3) bounds v_i from above
    let (mut lo, mut hi) = (0.0, (power_w / k).cbrt());
    for _ in 0..BISECTION_STEPS {
        let mid = 0.5 * (lo + hi);
        if power(mid) < power_w {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let v_i = 0.5 * (lo + hi);
    Some(power_w / (speed_m_s + v_i))
}

/// Slipstream of the propeller at the flight speed V [m/s] with the shaft
/// power P [W], at the distance `axial_distance_m` behind the disc; the
/// overlap is left empty (see [`flap_region`]). None when degenerate
/// (V <= 0, no disc, no power).
pub fn slipstream(
    propeller: &Propeller,
    power_w: f64,
    density_kg_m3: f64,
    speed_m_s: f64,
    axial_distance_m: f64,
) -> Option<SlipstreamRegion> {
    if speed_m_s <= 0.0 {
        return None;
    }
    let area = propeller.disc_area_m2();
    let ideal = ideal_thrust_n(power_w, density_kg_m3, area, speed_m_s)?;
    let thrust = propeller
        .efficiency
        .map_or(ideal, |eta| (eta.max(0.0) * power_w / speed_m_s).min(ideal));
    let v_i = disc_induced_velocity(thrust, density_kg_m3, area, speed_m_s)?;
    let d = axial_distance_m.max(0.0);
    let r = propeller.radius_m();
    let v_d = v_i * (1.0 + d / (d * d + r * r).sqrt());
    let velocity_ratio = (speed_m_s + v_d) / speed_m_s;
    Some(SlipstreamRegion {
        power_kw: power_w / crate::consts::W_PER_KW,
        efficiency: thrust * speed_m_s / power_w,
        thrust_n: thrust,
        disc_induced_velocity_m_per_s: v_i,
        axial_distance_m: d,
        velocity_ratio,
        far_wake_velocity_ratio: (speed_m_s + 2.0 * v_i) / speed_m_s,
        dynamic_pressure_ratio: velocity_ratio * velocity_ratio,
        radius_m: r * ((speed_m_s + v_i) / (speed_m_s + v_d)).sqrt(),
        axis_z_m: propeller.axis_z_m,
        overlap_m: None,
    })
}

/// Span range [y0, y1] of a line z(y) inside the circle of radius r about
/// (y = 0, z = axis_z): y^2 + (z(y) - axis_z)^2 <= r^2. The line is
/// assumed to cut the circle in one interval (straight or nearly straight
/// hinge line). None without overlap.
pub fn overlap_interval(
    radius_m: f64,
    axis_z_m: f64,
    y0: f64,
    y1: f64,
    z_of_y: impl Fn(f64) -> f64,
) -> Option<[f64; 2]> {
    if radius_m <= 0.0 || y1 <= y0 {
        return None;
    }
    let inside = |y: f64| y * y + (z_of_y(y) - axis_z_m).powi(2) <= radius_m * radius_m;
    let at = |k: usize| y0 + (y1 - y0) * k as f64 / OVERLAP_SAMPLES as f64;
    let first = (0..=OVERLAP_SAMPLES).find(|&k| inside(at(k)))?;
    let last = (0..=OVERLAP_SAMPLES).rev().find(|&k| inside(at(k)))?;
    // boundary between an outside point `out` and an inside point `inn`
    let edge = |mut out: f64, mut inn: f64| {
        for _ in 0..BISECTION_STEPS.min(60) {
            let mid = 0.5 * (out + inn);
            if inside(mid) {
                inn = mid;
            } else {
                out = mid;
            }
        }
        inn
    };
    let lo = if first == 0 {
        y0
    } else {
        edge(at(first - 1), at(first))
    };
    let hi = if last == OVERLAP_SAMPLES {
        y1
    } else {
        edge(at(last + 1), at(last))
    };
    Some([lo, hi])
}

/// Slipstream region of a wing flap: the case slipstream evaluated at the
/// flap's centre of pressure (hinge line + 1/4 surface chord) at its inner
/// end, the overlap along the hinge line. None when degenerate.
#[allow(clippy::too_many_arguments)]
pub fn flap_region(
    propeller: &Propeller,
    power_w: f64,
    density_kg_m3: f64,
    speed_m_s: f64,
    wing: &SurfaceGeometry,
    surface: &crate::project::model::ControlSurface,
) -> Option<SlipstreamRegion> {
    let (y0, y1) = (surface.y_start_m, surface.y_end_m);
    let hinge_fraction = |y: f64| surface.hinge_fraction(y, wing.chord_at(y).0);
    let pressure_point = wing.global_point(
        y0,
        hinge_fraction(y0)
            + (1.0 - hinge_fraction(y0))
                * crate::project::regulation::cs23_controls::PRESSURE_CENTER_CHORD_FRACTION,
        0.0,
    );
    let mut region = slipstream(
        propeller,
        power_w,
        density_kg_m3,
        speed_m_s,
        pressure_point[0] - propeller.disc_x_m,
    )?;
    region.overlap_m = overlap_interval(region.radius_m, propeller.axis_z_m, y0, y1, |y| {
        wing.global_point(y, hinge_fraction(y), 0.0)[2]
    });
    Some(region)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Hand computation: rho = 1.225, A = 2 m^2, V = 50 m/s, T = 2450 N:
    /// 2T/(rho A) = 2000, v_i = (sqrt(2500 + 2000) - 50)/2
    /// = (67.0820 - 50)/2 = 8.54102 m/s; far wake 1 + 2 v_i/V = 1.341641,
    /// q ratio 1.8 = 1 + T/(q A) = 1 + 2450/(1531.25 * 2).
    #[test]
    fn momentum_theory_closed_form() {
        let v_i = disc_induced_velocity(2450.0, 1.225, 2.0, 50.0).unwrap();
        assert!((v_i - 8.541_019_662).abs() < 1e-8, "{v_i}");
        let far = 1.0 + 2.0 * v_i / 50.0;
        assert!((far * far - 1.8).abs() < 1e-12);
        // ideal thrust: P = T (V + v_i) reproduces T
        let p = 2450.0 * (50.0 + v_i);
        let t = ideal_thrust_n(p, 1.225, 2.0, 50.0).unwrap();
        assert!((t - 2450.0).abs() < 1e-6, "{t}");
    }

    #[test]
    fn far_wake_and_efficiency() {
        let radius = (2.0 / PI).sqrt();
        let prop = Propeller {
            max_continuous_power_w: 2450.0 * 50.0 / 0.8,
            takeoff_power_w: 2450.0 * 50.0 / 0.8,
            diameter_m: 2.0 * radius,
            efficiency: Some(0.8),
            disc_x_m: 0.0,
            axis_z_m: 0.0,
        };
        // eta P / V = 2450 N
        let s = slipstream(&prop, prop.takeoff_power_w, 1.225, 50.0, 1e6).unwrap();
        assert!((s.thrust_n - 2450.0).abs() < 1e-9);
        assert!((s.dynamic_pressure_ratio - 1.8).abs() < 1e-9);
        // continuity: far-wake radius R sqrt((V+v_i)/(V+2v_i))
        let v_i = s.disc_induced_velocity_m_per_s;
        let r_far = radius * ((50.0 + v_i) / (50.0 + 2.0 * v_i)).sqrt();
        assert!((s.radius_m - r_far).abs() < 1e-9);
        // at the disc: no contraction, v = v_i
        let d0 = slipstream(&prop, prop.takeoff_power_w, 1.225, 50.0, 0.0).unwrap();
        assert!((d0.radius_m - radius).abs() < 1e-12);
        assert!((d0.velocity_ratio - (50.0 + v_i) / 50.0).abs() < 1e-12);
        // efficiency above the ideal one is limited to it
        let greedy = Propeller {
            efficiency: Some(5.0),
            ..prop
        };
        let ideal = Propeller {
            efficiency: None,
            ..prop
        };
        let a = slipstream(&greedy, prop.takeoff_power_w, 1.225, 50.0, 1.0).unwrap();
        let b = slipstream(&ideal, prop.takeoff_power_w, 1.225, 50.0, 1.0).unwrap();
        assert_eq!(a, b);
        assert!(b.efficiency < 1.0 && b.efficiency > 0.8);
        // degenerate: no speed
        assert!(slipstream(&prop, prop.takeoff_power_w, 1.225, 0.0, 1.0).is_none());
    }

    /// Circle r = 1 about z = 0; line z = -0.6 (low wing, no dihedral):
    /// half chord sqrt(1 - 0.36) = 0.8.
    #[test]
    fn overlap_geometry() {
        let o = overlap_interval(1.0, 0.0, 0.5, 2.0, |_| -0.6).unwrap();
        assert_eq!(o[0], 0.5);
        assert!((o[1] - 0.8).abs() < 1e-12, "{o:?}");
        // flap entirely outside
        assert!(overlap_interval(1.0, 0.0, 0.9, 2.0, |_| -0.6).is_none());
        // line through the axis, flap inside: whole span
        assert_eq!(
            overlap_interval(1.0, 0.0, 0.2, 0.7, |_| 0.0),
            Some([0.2, 0.7])
        );
        // dihedral: z = -0.6 + 0.6 y meets the circle where
        // y^2 + (0.6 y - 0.6)^2 = 1 -> 1.36 y^2 - 0.72 y - 0.64 = 0
        let o = overlap_interval(1.0, 0.0, 0.0, 2.0, |y| -0.6 + 0.6 * y).unwrap();
        let root = (0.72 + (0.72f64 * 0.72 + 4.0 * 1.36 * 0.64).sqrt()) / (2.0 * 1.36);
        assert!((o[1] - root).abs() < 1e-12, "{o:?} {root}");
    }
}
