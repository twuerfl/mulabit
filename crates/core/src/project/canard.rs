//! Canard ahead of the wing: its downwash changes the lift distribution of
//! the wing (14 CFR 23.331(c), docs/PROJECT.md "Horizontal surface and
//! wing").
//!
//! The canard carries its lift in the distribution of its own lattice
//! ([`crate::aero::nonplanar`]). Its bound vortices and its wake, straight
//! back along the fuselage axis, induce an angle of attack at every strip of
//! the wing: downwash behind the canard, upwash outboard of its tips. The
//! wing lattice answers with a load distribution. Everything is linear in
//! the canard lift L_c, so one unit solution serves all cases.

use super::derive::{interpolate, Derived, SurfaceGeometry};
use super::model::*;
use super::sweep::{balanced, edges, BOUND_CHORD_FRACTION, SURFACE_STRIPS};
use crate::aero::nonplanar::{induced_angles, Lattice, Strip, Symmetry};
use crate::consts::PI;

/// The canard effect in the numbers of the balance ([`CanardWash`]); all
/// zero for an aft tail.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CanardWashCoefficients {
    /// Lift the wing loses at constant incidence per lift of the canard [-].
    pub lift_loss: f64,
    /// Nose-up pitching moment of the wing at constant lift per lift of the
    /// canard [m]: the wash moves the wing lift outboard, on a swept wing
    /// also aft (negative).
    pub moment_arm_m: f64,
}

/// Unit solution of the canard wash on the wing.
#[derive(Clone, Debug)]
pub struct CanardWash {
    /// Induced angle over the span station of the wing [rad] for
    /// L_c / q = 1 m^2 (both halves of the canard together).
    angles: Vec<(f64, f64)>,
    pub coefficients: CanardWashCoefficients,
    /// Upwash of the wing at the canard, d eps_u / d alpha [-], weighted
    /// with the canard lift; only compared with the input
    /// `aerodynamics.canard_upwash_factor`.
    pub upwash_slope: f64,
}

/// Strips of the right half of a surface in aircraft axes.
fn strips(geometry: &SurfaceGeometry, lift_slope_fraction_of_2pi: f64) -> (Vec<Strip>, Vec<f64>) {
    let at = |y: f64| {
        let y = y.min(geometry.half_span_m);
        [
            geometry.global_x(y, BOUND_CHORD_FRACTION),
            geometry.global_y(y),
            geometry.global_z(y),
        ]
    };
    edges(SURFACE_STRIPS, false)
        .windows(2)
        .map(|w| {
            let y = 0.5 * (w[0] + w[1]) * geometry.half_span_m;
            let strip = Strip {
                a: at(w[0] * geometry.half_span_m),
                b: at(w[1] * geometry.half_span_m),
                chord_m: geometry.chord_at(y).0,
                normal: geometry.panel_normal(1.0),
                lift_slope_per_rad: 2.0 * PI * lift_slope_fraction_of_2pi,
            };
            (strip, y)
        })
        .unzip()
}

impl CanardWash {
    /// None without a canard.
    pub fn new(project: &Project, derived: &Derived) -> Option<CanardWash> {
        let surface = project.components.horizontal_tail.as_ref()?;
        if surface.role != HorizontalSurfaceRole::Canard {
            return None;
        }
        let wing = &derived.wing;
        let (canard_strips, _) = strips(
            derived.horizontal_tail.as_ref()?,
            surface.lift_slope_fraction_of_2pi,
        );
        let (wing_strips, stations) =
            strips(wing, project.components.wing.lift_slope_fraction_of_2pi);
        let canard = Lattice::new(canard_strips)?;
        let wing_lattice = Lattice::new(wing_strips)?;
        let flat = vec![1.0; SURFACE_STRIPS];
        let symmetric = Symmetry::Symmetric;
        // canard loads with the total 1 on both halves
        let unit = canard.loads(&flat, symmetric);
        let total = 2.0 * unit.iter().sum::<f64>();
        let unit: Vec<f64> = unit.iter().map(|l| l / total).collect();
        let angles = induced_angles(&canard.strips, &unit, &wing_lattice.strips);
        let response = wing_lattice.loads(&angles, symmetric);
        let incidence = wing_lattice.loads(&flat, symmetric);
        let shifted = balanced(&response, &incidence, |_| 1.0, 0.0);
        let moment: f64 = shifted
            .iter()
            .zip(&stations)
            .map(|(f, &y)| f * wing.global_x(y, wing.neutral_point_chord_fraction))
            .sum();
        let upwash = induced_angles(&wing_lattice.strips, &incidence, &canard.strips);
        Some(CanardWash {
            coefficients: CanardWashCoefficients {
                lift_loss: -2.0 * response.iter().sum::<f64>(),
                moment_arm_m: -2.0 * moment,
            },
            upwash_slope: 2.0 * upwash.iter().zip(&unit).map(|(a, l)| a * l).sum::<f64>(),
            angles: stations.into_iter().zip(angles).collect(),
        })
    }

    /// Induced angle at a span station of the wing [rad] for
    /// L_c / q = 1 m^2; beyond the outermost strip its value.
    pub fn angle_rad(&self, y_m: f64) -> f64 {
        let (first, last) = (self.angles[0], self.angles[self.angles.len() - 1]);
        if y_m <= first.0 {
            first.1
        } else if y_m >= last.0 {
            last.1
        } else {
            interpolate(&self.angles, y_m).unwrap_or(0.0)
        }
    }
}
