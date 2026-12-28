//! Aerodynamic data of the aircraft: drag polar and penalties, the
//! panels and slender body of the vortex lattice, stored airfoil polars.

use crate::input::json::HalfWidthPoint;
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// Computed section polars kept in the project file. Two projects that
/// differ only here are equal: the values are those the solver gives again.
#[derive(Clone, Debug, Default, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PolarCache {
    pub polars: Vec<StoredPolar>,
}

impl PartialEq for PolarCache {
    fn eq(&self, _: &PolarCache) -> bool {
        true
    }
}

impl PolarCache {
    pub fn is_empty(&self) -> bool {
        self.polars.is_empty()
    }
}

/// One kept polar.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct StoredPolar {
    /// Name and version of the section solver.
    pub solver: String,
    /// Key of the contour (hexadecimal; FNV-1a of its coordinates).
    pub contour: String,
    /// Control surface: hinge [chord fraction], deflection [rad].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flap: Option<[f64; 2]>,
    pub reynolds: f64,
    pub mach: f64,
    /// Per angle: alpha [deg], c_l, c_m (quarter chord), c_d, reliable (1/0).
    pub states: Vec<[f64; 5]>,
}

/// Aircraft-level aerodynamic data.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AircraftAerodynamics {
    /// Forward shift of the neutral point of wing and fuselage against the
    /// wing [% of the wing MAC]. Absent: calculated with the slender body in
    /// the vortex lattice, without it from the widths of the fuselage
    /// (Multhopp, NACA TM 1036); 0 without `components.fuselage`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fuselage_neutral_point_shift_mac_pct: Option<f64>,
    /// Downwash parameter beta_L of the LSTB card; absent: program default.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub downwash_parameter: Option<f64>,
    /// Maximum lift coefficient of the aircraft, flaps retracted [-]: the
    /// primary stall input. The 1-g stall speed of every mass case is
    /// derived, VS = sqrt(2 m g / (rho0 S CL_max)) (rho0 ISA sea level,
    /// EAS), and gives the stall curve of the V-n diagram (CS 23.333(d)),
    /// the check VA >= VS sqrt(n_max) (CS 23.335(c)(1)) and VF >= 1.4 VS
    /// (CS 23.345(b)). Absent: VS = VA / sqrt(n_max) is assumed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cl_max_clean: Option<f64>,
    /// Maximum lift coefficient, flaps fully extended [-] (VSF of the flap
    /// envelope, check VF >= 1.8 VSF of CS 23.345(b)); absent: the clean
    /// value.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cl_max_flaps: Option<f64>,
    /// Minimum (negative) lift coefficient, flaps retracted [-]: negative
    /// stall curve VS_neg = sqrt(2 m g / (rho0 S |CL_min|)); absent:
    /// VS_neg = VS.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cl_min: Option<f64>,
    /// Upwash factor at the canard 1 + d eps_u/d alpha [-] (wing upwash
    /// ahead of the wing; only with `components.horizontal_tail.role`
    /// `canard`, must be >= 1), for the regulation loads: canard gust
    /// increments (23.425(d)), elevator angles and the canard share of the
    /// airplane lift slope (23.341(c)). Absent: from the vortex lattice of
    /// the airplane. Enter it with its source in `canard_upwash_note`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub canard_upwash_factor: Option<f64>,
    /// Source / derivation of `canard_upwash_factor` (free text).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub canard_upwash_note: Option<String>,
    /// Number of panels of the vortex lattice; absent: the defaults.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lattice: Option<LatticePanels>,
    /// The fuselage in the vortex lattice; absent: from its outline.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub slender_body: Option<SlenderBodyInput>,
    /// Drag polar of the airplane in cruise, for the flight modes
    /// (`mulabit project stability`); absent: they are computed without
    /// drag, the damping of the phugoid is then not given.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drag: Option<DragPolar>,
    /// Empirical drag of what the computed drag leaves out (docs/PROJECT.md
    /// "Drag polar"); absent: none, the computed drag is then a lower bound.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drag_penalty: Option<DragPenalty>,
    /// Measured drag of the airplane, or of a similar one: `mulabit project
    /// drag-fit` finds the shares of `drag_penalty` from it (docs/PROJECT.md
    /// "Penalty from measured points"). No effect on any other result.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drag_measurements: Option<DragMeasurements>,
}

/// Measured drag, as points of a polar, as steady level flights or both.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct DragMeasurements {
    /// Points of a measured drag polar (wind tunnel, glide, evaluated
    /// flights).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub polar: Vec<MeasuredPolarPoint>,
    /// Steady level flights with known shaft power.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub flights: Vec<MeasuredFlight>,
    /// Reference area of the coefficients of `polar` [m^2]; absent: the wing
    /// area of the project.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reference_area_m2: Option<f64>,
    /// Speed of the measurement for the Reynolds numbers of the computed drag
    /// [km/h EAS at sea level]; absent: VC, as for the performance.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub speed_kmh: Option<f64>,
    /// Propeller efficiency of `flights` [-]; absent:
    /// `performance.propeller_efficiency`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub propeller_efficiency: Option<f64>,
    /// Drag area D/q of parts that were measured too and are known by
    /// themselves, such as a fixed landing gear [m^2]: taken off before the
    /// shares are found.
    #[serde(default)]
    pub known_area_m2: f64,
    /// Source of the points and what was assumed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// One point of a measured drag polar.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MeasuredPolarPoint {
    /// Lift coefficient [-].
    pub lift_coefficient: f64,
    /// Drag coefficient [-].
    pub drag_coefficient: f64,
}

/// One steady level flight.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MeasuredFlight {
    /// Pressure altitude [m].
    pub altitude_m: f64,
    /// Outside air temperature [deg C]; absent: ISA.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub temperature_c: Option<f64>,
    /// True airspeed [km/h].
    pub true_speed_kmh: f64,
    /// Mass of the airplane [kg].
    pub mass_kg: f64,
    /// Shaft power of all engines [kW].
    pub shaft_power_kw: f64,
}

/// Empirical drag of the parts the computed drag leaves out.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct DragPenalty {
    /// Share of the computed parasite drag (sections, fins, fuselage)
    /// added for interference, cooling, gaps, leakage and protuberances
    /// [-].
    #[serde(default)]
    pub fraction: f64,
    /// Share of the computed induced drag added for what grows with the
    /// lift: trim, interference between wing and fuselage, separation [-].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub induced_fraction: Option<f64>,
    /// Drag area D/q of the landing gear in flight [m^2]; 0 when it is
    /// retracted. Complete fixed gears of a 1360 kg airplane: 0.05 to
    /// 0.36 m^2 (NACA Report 485).
    #[serde(default)]
    pub landing_gear_area_m2: f64,
    /// Drag area D/q of anything else [m^2] (antennas, nacelles, ...).
    #[serde(default)]
    pub other_area_m2: f64,
    /// Source of the values (or "assumption").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// Drag polar C_D = C_D0 + C_L^2 / (pi A e).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct DragPolar {
    /// Drag coefficient without lift, with the wing area [-].
    pub zero_lift: f64,
    /// Oswald factor e of the induced drag [-].
    pub oswald_factor: f64,
}

/// The fuselage in the vortex lattice (docs/PROJECT.md "Fuselage in the
/// lattice"), in the terms of the CAERO2 and PAERO2 cards: a straight slender
/// body that carries the force inside a tube of interference elements that
/// keeps the flow of the surfaces out of it. Everything absent comes from the
/// outline `components.fuselage`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields, default)]
pub struct SlenderBodyInput {
    /// `false`: the surfaces go through the plane of symmetry as if there
    /// were no fuselage, the neutral point is shifted after Multhopp.
    pub active: bool,
    /// Height of the straight axis, global z [m] (CAERO2 Z1).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub axis_z_m: Option<f64>,
    /// Height / width of all sections, which are ellipses [-] (PAERO2 AR).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub height_to_width: Option<f64>,
    /// Slender-body elements of equal length from nose to tail, 2 to 80 [-]
    /// (CAERO2 NSB).
    pub slender_elements: u32,
    /// Instead: limits of the elements with the half width of the body there
    /// (CAERO2 LSB, PAERO2 LRSB).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub slender_stations: Vec<HalfWidthPoint>,
    /// Interference elements along fuselage and surfaces, 1 to 80 [-]
    /// (CAERO2 NINT); absent: each as long as half the width of the tube.
    /// Much shorter ones make the equations badly conditioned.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tube_elements: Option<u32>,
    /// Instead: limits of the elements with the half width of the tube there
    /// (CAERO2 LINT, PAERO2 LRIB). A surface ends at the skin of the tube.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub tube_stations: Vec<HalfWidthPoint>,
    /// Points around the skin of the tube at which the flow is asked, 8 to 72
    /// [-]. They keep clear of the roots of the surfaces.
    pub skin_points: u32,
    /// Instead: their angles from the side (+y) upward [deg], rising within
    /// one turn, at least 4 (PAERO2 LTH1). None may lie at a root.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub skin_angles_deg: Vec<f64>,
    /// Surfaces whose vortices are mirrored in the tube (PAERO1 B1).
    pub surfaces: Vec<BodySurface>,
}

/// Lifting surface that belongs to the fuselage.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum BodySurface {
    /// Wing with the fins on its tips.
    Wing,
    /// Tail, canard or V-tail.
    HorizontalTail,
}

impl Default for SlenderBodyInput {
    fn default() -> Self {
        SlenderBodyInput {
            active: true,
            axis_z_m: None,
            height_to_width: None,
            slender_elements: 40,
            slender_stations: Vec::new(),
            tube_elements: None,
            tube_stations: Vec::new(),
            skin_points: 24,
            skin_angles_deg: Vec::new(),
            surfaces: vec![BodySurface::Wing, BodySurface::HorizontalTail],
        }
    }
}

impl SlenderBodyInput {
    /// Allowed elements [-]; above, only the time grows.
    pub const SLENDER_ELEMENTS: std::ops::RangeInclusive<u32> = 2..=80;
    pub const TUBE_ELEMENTS: std::ops::RangeInclusive<u32> = 1..=80;
    /// Allowed points around the skin [-].
    pub const SKIN_POINTS: std::ops::RangeInclusive<u32> = 8..=72;

    pub fn counts_valid(&self) -> bool {
        Self::SLENDER_ELEMENTS.contains(&self.slender_elements)
            && self
                .tube_elements
                .is_none_or(|n| Self::TUBE_ELEMENTS.contains(&n))
            && Self::SKIN_POINTS.contains(&self.skin_points)
    }
}

/// Panels of the vortex lattice of the airplane (docs/PROJECT.md "Vortex
/// lattice"). Their limits follow the planform, the ends of the control
/// surfaces and the hinge lines; entered is only how many there are.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields, default)]
pub struct LatticePanels {
    /// Strips across one half of the wing, 4 to 60 [-].
    pub wing_strips: u32,
    /// Strips across one half of the tail, canard or V-tail, 4 to 60 [-].
    pub horizontal_strips: u32,
    /// Strips of a fin on the wing tip, 4 to 60 [-].
    pub tip_fin_strips: u32,
    /// Rows along the chord of every surface, 3 to 16 [-].
    pub chord_rows: u32,
}

impl Default for LatticePanels {
    fn default() -> Self {
        LatticePanels {
            wing_strips: 30,
            horizontal_strips: 16,
            tip_fin_strips: 10,
            chord_rows: 8,
        }
    }
}

impl LatticePanels {
    /// Allowed strips [-]. Below the lower limit the span distribution is
    /// not resolved, above the upper one the time grows (third power)
    /// without a change of the result.
    pub const STRIPS: std::ops::RangeInclusive<u32> = 4..=60;
    /// Allowed rows [-]: a control surface needs two and the part ahead of
    /// its hinge line one.
    pub const ROWS: std::ops::RangeInclusive<u32> = 3..=16;

    /// Are all numbers inside their limits?
    pub fn valid(&self) -> bool {
        [
            self.wing_strips,
            self.horizontal_strips,
            self.tip_fin_strips,
        ]
        .iter()
        .all(|n| Self::STRIPS.contains(n))
            && Self::ROWS.contains(&self.chord_rows)
    }
}
