//! Input of the load cases: entered lists and the regulation generator
//! with engine, propeller and nose gear.

use super::*;
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// Where the load cases come from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum LoadSource {
    /// Load cases as listed in this file (`wing`, `horizontal_tail`,
    /// `fuselage`).
    #[default]
    Explicit,
    /// Load cases generated from the airworthiness code in `regulation`
    /// (mass cases, speeds, load factors, derived geometry and the
    /// computed wing; docs/PROJECT.md "Load generation").
    Regulation,
}

/// The load cases (LIMIT loads).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LoadCases {
    /// Source of the load cases.
    #[serde(default)]
    pub source: LoadSource,
    /// Wing load cases (LAST), grouped by mass case in mass-case order.
    #[serde(default)]
    pub wing: Vec<WingLoadCase>,
    /// Horizontal-tail load cases (tail load and elevator angle).
    #[serde(default)]
    pub horizontal_tail: Vec<TailLoadCase>,
    /// Fuselage load cases (RULA) per segment.
    #[serde(default)]
    pub fuselage: Vec<FuselageLoadCase>,
    /// Input of the regulation load generator (`source: "regulation"`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub regulation: Option<RegulationLoadInput>,
}

/// Airworthiness code of the regulation load generator.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum AirworthinessCode {
    /// CS-23 / 14 CFR Part 23 before Amdt. 23-64 (load paragraphs
    /// 23.321-23.499).
    Cs23,
}

/// Airplane category (CS/FAR 23.3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum AirplaneCategory {
    Normal,
    Utility,
    Acrobatic,
}

/// Input of the regulation load generator: what the airworthiness code
/// needs beyond the project data (geometry, masses, speeds and load
/// factors are taken from the project). All loads are LIMIT loads.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RegulationLoadInput {
    /// Airworthiness code.
    pub code: AirworthinessCode,
    /// Airplane category (minimum load factors).
    pub category: AirplaneCategory,
    /// Alpha distributions of the wing cases.
    pub wing: RegulationWingInput,
    /// Effective elevator angle tau*eta*delta at full deflection [deg]
    /// (23.423(a) sudden full deflection).
    pub elevator_full_effective_deg: f64,
    /// Maximum operating altitude [m]. The gusts with flaps retracted act
    /// there, at most at 20 000 ft (23.333(c)(1), 23.321(b)(1)): density of
    /// the alleviation factor, compressibility in the lift slopes
    /// (23.321(c)). Absent: sea level, incompressible (not conservative for
    /// higher flight, reported by the consistency check).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_operating_altitude_m: Option<f64>,
    /// Pitch radius of gyration as a fraction of half the fuselage length,
    /// R_y = k_y / (L/2) (Raymer, Aircraft Design, ch. 16; 23.423(b)).
    pub pitch_gyration_ratio: f64,
    /// Yaw radius of gyration as a fraction of (b + L)/4,
    /// R_z = k_z / ((b + L)/4) (Raymer; 23.443 fin gust).
    pub yaw_gyration_ratio: f64,
    /// Effective aspect ratio of the vertical tail as a multiple of its
    /// geometric aspect ratio h^2/S_V (end-plate effect of fuselage and
    /// horizontal tail); absent: 1.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fin_aspect_ratio_factor: Option<f64>,
    /// Override of the wash factor at the horizontal surface (HT gust
    /// increments, elevator angles): aft tail the downwash factor
    /// 1 - d eps/d alpha in (0, 1]; canard the upwash factor
    /// 1 + d eps_u/d alpha >= 1; absent: from the vortex lattice, for a
    /// canard `aerodynamics.canard_upwash_factor` if entered. For a deliberately
    /// conservative calculation; reported as an info diagnostic.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub downwash_factor: Option<f64>,
    /// Override of the height of the vertical-tail centre of pressure
    /// above the fuselage axis [m] (lever of the fuselage torsion of the
    /// fin cases, 23.441/23.443); absent: derived from the VT geometry.
    /// Reported as an info diagnostic.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vertical_tail_center_of_pressure_height_m: Option<f64>,
    /// Concentrated masses carried by the fuselage segments as inertia
    /// loads (engine group, fin, tail cone, ...). The horizontal tail is
    /// not listed: its mass is a component mass.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub concentrated_masses: Vec<ConcentratedMass>,
    /// Engine (23.361 torque, 23.363 side load); absent: no engine cases.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub engine: Option<EngineInput>,
    /// Nose landing gear (23.499); absent: no nose-gear case.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nose_gear: Option<NoseGearInput>,
    /// Limit inertia load factor of the landing conditions n (23.473(g),
    /// at least 2.67; the wing landing cases 23.479/23.481 and the
    /// rear-fuselage landing case); absent: 2.67.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub landing_inertia_load_factor: Option<f64>,
    /// Design landing mass [kg]: the landing conditions 23.479, 23.481 and
    /// 23.483 (wing, main gear on the fuselage, nose-wheel share) apply only
    /// to the mass cases up to this mass (23.473(a)); 23.485, 23.493, 23.499
    /// and the inertia case 23.473(g) of the fuselage keep every mass. A mass
    /// case within 1 % below it must exist. Absent: every mass case lands.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub landing_mass_kg: Option<f64>,
}

/// Alpha distributions of the generated wing cases (names of
/// `components.wing.alpha_distributions`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RegulationWingInput {
    /// Distributions of every wing case (e.g. the twist).
    #[serde(default)]
    pub base_distributions: Vec<String>,
    /// Flap distribution of the flaps-extended case (23.345); absent: no
    /// flap cases.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flap_distribution: Option<String>,
    /// Flap position of the fast flight (reflex); absent: the flap stays
    /// at 0 deg in every case with retracted flaps.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub high_speed_flap: Option<HighSpeedFlap>,
    /// Full aileron deflection at VA (23.349 / 23.455(a)(1)); absent: no
    /// rolling cases.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub aileron_va_distribution: Option<String>,
    /// One third of the full aileron deflection at VD (23.455(a)(3)).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub aileron_vd_distribution: Option<String>,
}

/// Flap turned up in fast flight: less nose-down moment of a cambered
/// profile and so less download on the tail, but more lift on the outer wing.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct HighSpeedFlap {
    /// Alpha distribution of the turned-up flap (name in
    /// `components.wing.alpha_distributions`), added to the base
    /// distributions. Its moment comes from `cm_slope_per_deg` of the flap:
    /// `profile_cm_half` is the value at 0 deg.
    pub distribution: String,
    /// The position belongs to every speed above this one (equivalent air
    /// speed [km/h]); up to it the flap is at 0 deg. The flap itself is
    /// loaded at `deflection_limits_deg.trailing_edge_up_deg`.
    pub above_speed_kmh: f64,
}

/// A concentrated mass (inertia load on the fuselage).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ConcentratedMass {
    /// Name (referenced by `engine.mass`).
    pub name: String,
    /// Mass [kg].
    pub mass_kg: f64,
    /// Position: x [m] or the name of a (reference or derived) point.
    pub at: ValueRef,
}

/// Engine data of 23.361 (and the propeller of 23.345(d)).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct EngineInput {
    /// Name of the concentrated mass of the engine group (engine,
    /// propeller, mount, ...). With a mass breakdown an empty item attached
    /// to the fuselage (one engine), or a mirrored one attached to the wing
    /// (one engine per side; power and torque are per engine).
    pub mass: String,
    /// Maximum continuous power [kW]: engine torque of 14 CFR 23.361(a)(2)
    /// and the slipstream of 75 % of it in 23.345(d)(1).
    pub power_kw: f64,
    /// Propeller speed at the maximum continuous power [1/min].
    pub propeller_rpm: f64,
    /// Take-off power [kW]: engine torque of 23.361(a)(1) (with 75 % of
    /// the flight condition A loads) and the slipstream of 23.345(d)(2).
    /// Absent: equal to `power_kw` (then 23.361(a)(1) is covered by
    /// (a)(2) and not generated). Must not be below `power_kw`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub takeoff_power_kw: Option<f64>,
    /// Propeller speed at the take-off power [1/min]; absent:
    /// `propeller_rpm`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub takeoff_propeller_rpm: Option<f64>,
    /// Number of cylinders (torque factor 23.361(c)); 0 = turbo-propeller
    /// (adds 23.361(a)(3), malfunction of the propeller control).
    pub cylinders: u32,
    /// Limit torque of a sudden engine stoppage [N m] (23.361(b), turbine
    /// engines): value of the engine manufacturer. Absent: not computed
    /// (info diagnostic for a turbine).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stoppage_torque_n_m: Option<f64>,
    /// Angle of the engine axis about the vertical axis [deg], positive:
    /// aft end inboard. Only for engines on the wing: direction of the
    /// thrust (side force on the mount, lever about the centre of gravity
    /// in 23.367).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axis_toe_deg: Option<f64>,
    /// Propeller: thrust and gyroscopic loads (23.371); with a single
    /// tractor engine on the fuselage axis (y = 0) also the slipstream on
    /// the flaps of CS 23.345(d). Absent: neither (info diagnostic).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub propeller: Option<PropellerInput>,
}

/// Propeller data: thrust (actuator-disc momentum theory), slipstream
/// (CS 23.345(d)) and gyroscopic loads (23.371).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PropellerInput {
    /// Propeller diameter [m].
    pub diameter_m: f64,
    /// Name of the mass item of the propeller: its inertia about the x axis
    /// is the polar inertia of the gyroscopic loads, its mass counts on the
    /// mount of an engine on the wing. Absent: no gyroscopic loads (warning).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass: Option<String>,
    /// Drag of the windmilling propeller of a failed engine as a fraction
    /// of the thrust of the running one [-], the drag limiting system
    /// failed (23.367(a), engines on the wing). Absent: 0 (warning).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub windmilling_drag_thrust_ratio: Option<f64>,
    /// Number of blades [-]; documentation only (momentum theory does not
    /// use it).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub blades: Option<u32>,
    /// Propeller efficiency eta at the flap speed [-]: thrust T = eta P / V.
    /// Absent: the ideal efficiency of the actuator disc (all power into
    /// thrust, P = T (V + v_i)), the largest thrust of the momentum theory
    /// and therefore conservative. A value above the ideal efficiency is
    /// limited to it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub efficiency: Option<f64>,
    /// Global x of the propeller disc [m]; absent: the fuselage nose (first
    /// station of the fuselage outline; the spinner tip lies slightly ahead
    /// of the disc, which lengthens the contraction path: conservative).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub disc_x_m: Option<f64>,
    /// Global z of the thrust line [m]; absent: the fuselage axis z at the
    /// disc station (0 without a fuselage outline).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axis_z_m: Option<f64>,
}

/// Nose landing gear of 23.499.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct NoseGearInput {
    /// Point of the nose wheel ground contact (x, z).
    pub wheel: String,
    /// Point of the main gear ground contact (x, z).
    pub main_gear: String,
    /// Name of the mass item of the main gear. Needed when the main gear is
    /// attached to the fuselage: its landing loads then enter the fuselage at
    /// the position of the item. Absent: the main gear is on the wing (its
    /// wing items with `extended_position`); without such items there are no
    /// main-gear loads (warning).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub main_gear_mass: Option<String>,
}

/// A wing load case (LAST).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct WingLoadCase {
    /// Title (at most 26 characters).
    pub title: String,
    /// Mass case name.
    pub mass_case: String,
    /// LIMIT load factor: number or name in `load_factors`.
    pub load_factor: ValueRef,
    /// Speed: number [km/h EAS] or name (mass case speeds first, then the
    /// aircraft speeds).
    pub speed: ValueRef,
    /// Names of the superposed alpha distributions.
    #[serde(default)]
    pub distributions: Vec<String>,
    /// Tail correction (n = total load factor; LSTB trim cases).
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub tail_correction: bool,
}

/// A horizontal-tail load case: tail load (unit-mass convention: the deck
/// load factor is the tail load in kN) and elevator angle.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct TailLoadCase {
    /// Title (at most 26 characters).
    pub title: String,
    /// Mass case name (for its speeds).
    pub mass_case: String,
    /// Speed: number [km/h EAS] or name.
    pub speed: ValueRef,
    /// Net tail load [N] (lift minus the tail's own inertia force,
    /// positive up).
    pub tail_load_n: f64,
    /// Effective elevator angle tau*delta on the elevator span [deg].
    pub elevator_effective_deg: f64,
    /// Start a new planform block (UMRA) with this case; a new block also
    /// starts when a block would exceed the program's distribution limit.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub new_block: bool,
}

/// A fuselage load case (RULA): forces in N, moment in N m.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FuselageLoadCase {
    /// Name of the fuselage segment.
    pub segment: String,
    /// Title (at most 35 characters).
    pub title: String,
    /// Vertical force F_V [N] (up positive).
    pub vertical_force_n: f64,
    /// Horizontal force F_H [N].
    #[serde(default)]
    pub horizontal_force_n: f64,
    /// Torsion moment M_D [N m].
    #[serde(default)]
    pub torsion_moment_n_m: f64,
    /// Load point of F_V: x [m] or the name of a (reference or derived)
    /// point.
    pub vertical_force_at: ValueRef,
    /// Load point of F_H; absent: that of F_V.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub horizontal_force_at: Option<ValueRef>,
}
