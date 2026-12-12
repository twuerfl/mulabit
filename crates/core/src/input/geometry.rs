//! Geometry for the drawing views (planform): state of the core after the
//! run (UMR/UMRA, LADA shear-centre line, neutral point, stations, BALL).

use crate::aero::wing_loads::Polyline;
use crate::section::station_input::Planform;

/// Wing geometry as last used by the core.
#[derive(Clone, Debug, Default)]
pub struct Geometry {
    /// wing title (UMR/UMRA columns 5-20)
    pub title: String,
    /// half span b/2 [m]
    pub half_span_m: f64,
    /// wing area S [m^2]
    pub area_m2: f64,
    /// aspect ratio Lambda = b^2/S [-]
    pub aspect_ratio: f64,
    /// planform c(y), x_le(y) [m] (UMR sets 1/2 including the tip ellipse)
    pub planform: Planform,
    /// shear-centre line x_sc(y) [m] (LADA set 2 after the loader)
    pub shear_center_line: Polyline,
    /// neutral point x_np [m] from the neutral-point case (None if none was
    /// computed)
    pub neutral_point_x_m: Option<f64>,
    /// output stations y [m] (LADA)
    pub stations_m: Vec<f64>,
    /// ballast mass per length m'(y) [kg/m] (BALL set 1)
    pub ballast_mass_per_length: Polyline,
    /// ballast position x(y) [m] (BALL set 2)
    pub ballast_x: Polyline,
    /// total ballast [kg]
    pub ballast_mass_kg: f64,
    /// ballast centre of gravity x [m] (None if it cannot be determined)
    pub ballast_cg_x_m: Option<f64>,
}

impl Geometry {
    /// Trailing edge x_te(y) = x_le(y) + c(y) [m].
    pub fn trailing_edge_x_m(&self, y: f64) -> f64 {
        let (chord, x_le) = self.planform.chord_at(y);
        x_le + chord
    }
}
