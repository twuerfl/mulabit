//! Influence of the fuselage on the neutral point: the free moment of the
//! body in the flow of the lifting surfaces.
//!
//! A slender body feels in potential flow a nose-up couple, per dynamic
//! pressure and angle of attack
//!
//! ```text
//! M' = pi/2 INT w(x)^2 d beta/d alpha dx      [m^3/rad]
//! ```
//!
//! with the width w and the local flow angle beta: the angle of attack plus
//! the upwash of the surfaces, zero over a root chord, where the flow
//! follows the surface. H. Multhopp, "Aerodynamics of the Fuselage", NACA
//! TM 1036 (1942); the wash comes from the lattice of the airplane
//! ([`super::airplane_lattice`]) in the plane of the wing root instead of
//! the diagrams there.
//!
//! For projects without the fuselage in the lattice
//! ([`super::slender_body`]), and as a comparison.
//!
//! **Limits:** symmetric flow without separation; nacelles and propellers are
//! not contained.

use super::airplane_lattice::{AirplaneLattice, Surface};
use super::derive::Derived;
use super::model::Project;
use crate::consts::PI;

/// Steps of the integration along the body [-]: 200 against 800 change the
/// moment of the examples by less than 1 %.
const STEPS: usize = 400;

/// Free moment M' of the fuselage [m^3/rad], nose up positive. None without
/// an outline or for a degenerate lattice.
pub fn free_moment(project: &Project, derived: &Derived) -> Option<f64> {
    let fuselage = project.components.fuselage.as_ref()?;
    let outline = fuselage.half_width_table();
    let (nose, tail) = (outline.first()?.x_m, outline.last()?.x_m);
    // the flow of the surfaces as if the body were not there (Multhopp)
    let airplane = AirplaneLattice::without_fuselage(project, derived, 0.0, |s| s != Surface::Fin)?;
    let loads = airplane.incidence();
    let root_chords: Vec<(f64, f64)> = [Some(&derived.wing), derived.horizontal_tail.as_ref()]
        .into_iter()
        .flatten()
        .map(|s| {
            let x = s.global_x(0.0, 0.0);
            (x, x + s.chord_at(0.0).0)
        })
        .collect();
    let z = derived.wing.global_z(0.0);
    let step = (tail - nose) / STEPS as f64;
    let mut moment = 0.0;
    for k in 0..STEPS {
        let x = nose + (k as f64 + 0.5) * step;
        if root_chords.iter().any(|&(a, b)| x >= a && x <= b) {
            continue;
        }
        let width = 2.0 * fuselage.half_width_at(x)?;
        let flow_angle = 1.0 + airplane.lattice.upwash(&loads, [x, 0.0, z]);
        moment += 0.5 * PI * width * width * flow_angle * step;
    }
    Some(moment)
}

/// Forward shift of the neutral point of wing and fuselage against that of
/// the wing [m]: free moment by lift of the wing.
pub fn neutral_point_shift_m(project: &Project, derived: &Derived) -> Option<f64> {
    let moment = free_moment(project, derived)?;
    let wing = AirplaneLattice::new(project, derived, 0.0, |s| {
        s != Surface::Horizontal && s != Surface::Fin
    })?;
    let (lift, _) = wing.lift(&wing.incidence(), |_| true)?;
    Some(moment / lift)
}
