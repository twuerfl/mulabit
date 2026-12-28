//! Input of the performance of a propeller airplane: runway, propeller
//! by blade elements, power lapse.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// Input of the performance of a propeller airplane.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PerformanceInput {
    /// Efficiency of the propeller, thrust power over shaft power [-],
    /// one value for every speed.
    pub propeller_efficiency: f64,
    /// Specific fuel consumption at the shaft [kg/kWh].
    pub fuel_consumption_kg_per_kwh: f64,
    /// Power of the engine at altitude against that at sea level.
    pub power_lapse: PowerLapse,
    /// Altitude of the cruise [m], ISA: range and endurance, and the
    /// flight modes at VC.
    pub cruise_altitude_m: f64,
    /// Fuel reserve [min] of flight at the maximum continuous power at the
    /// cruise altitude, kept out of range and endurance; absent: none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reserve_min: Option<f64>,
    /// Take-off and landing distance; absent: not computed. Needs the
    /// propeller diameter (`load_cases.regulation.engine.propeller`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub runway: Option<RunwayInput>,
    /// Blade data of the propeller: thrust and efficiency over the speed by
    /// blade elements instead of the constant `propeller_efficiency`.
    /// Needs diameter and number of blades
    /// (`load_cases.regulation.engine.propeller`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub propeller: Option<PropellerModelInput>,
    /// Source of the values (or "assumption").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// Runway of the take-off and landing distance: level, dry, no wind, ISA.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct RunwayInput {
    /// Altitude of the airfield [m].
    pub altitude_m: f64,
    /// Rolling friction coefficient of the take-off roll [-].
    pub rolling_friction: f64,
    /// Braking friction coefficient of the landing roll [-], the mean over
    /// the roll with the full weight on the wheels.
    pub braking_friction: f64,
    /// Drag area D/q [m^2] of the extended landing gear and flaps, added to
    /// the drag of the clean airplane.
    #[serde(default)]
    pub extended_drag_area_m2: f64,
    /// Source of the values (or "assumption").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

impl RunwayInput {
    /// Assumption for a new entry in the GUI: sea level, dry paved runway,
    /// moderate braking.
    pub fn dry_paved() -> RunwayInput {
        RunwayInput {
            altitude_m: 0.0,
            rolling_friction: 0.04,
            braking_friction: 0.3,
            extended_drag_area_m2: 0.0,
            note: Some("assumption: dry paved runway, moderate braking".into()),
        }
    }
}

/// Blades of the propeller for the performance (docs/PROJECT.md
/// "Propeller").
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PropellerModelInput {
    /// Fixed pitch or constant speed.
    pub pitch: PitchControl,
    /// Chord at 0.75 R over the diameter [-]; scales the blade. Absent: as
    /// the blade form has it (standard blade: 0.061).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chord_diameter_ratio: Option<f64>,
    /// Form of the blade from the root to the tip; absent: the blade 5868-9
    /// of NACA Report 640 (Clark Y).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub blade_stations: Vec<BladeStation>,
    /// Thrust on the airplane over that of the free propeller [-]: drag of
    /// the parts in the slipstream, blockage of the fuselage.
    pub installation_factor: f64,
    /// Source of the values (or "assumption").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// Blade angle, at 0.75 R against the flat lower side of the section.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case", deny_unknown_fields)]
pub enum PitchControl {
    /// Fixed blade angle.
    Fixed {
        /// Blade angle [deg].
        angle_deg: f64,
    },
    /// Constant speed: the governor sets the angle between the stops.
    ConstantSpeed {
        /// Low-pitch stop [deg].
        least_deg: f64,
        /// High-pitch stop [deg].
        largest_deg: f64,
    },
}

impl PitchControl {
    /// Assumptions for a new entry in the GUI: usual angles of light
    /// airplanes.
    pub const ASSUMED_FIXED: PitchControl = PitchControl::Fixed { angle_deg: 22.0 };
    pub const ASSUMED_CONSTANT_SPEED: PitchControl = PitchControl::ConstantSpeed {
        least_deg: 14.0,
        largest_deg: 45.0,
    };
}

impl PropellerModelInput {
    /// Assumption for a new entry in the GUI: constant speed, the standard
    /// blade; the installation factor is the measured efficiency with a
    /// nacelle over the computed one (NACA Report 640).
    pub fn assumed() -> PropellerModelInput {
        PropellerModelInput {
            pitch: PitchControl::ASSUMED_CONSTANT_SPEED,
            chord_diameter_ratio: None,
            blade_stations: Vec::new(),
            installation_factor: 0.96,
            note: Some("assumption: constant speed, standard blade".into()),
        }
    }
}

/// One radius of the propeller blade.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct BladeStation {
    /// r/R [-], rising.
    pub radius_ratio: f64,
    /// Chord over the diameter [-].
    pub chord_diameter_ratio: f64,
    /// Thickness over the chord [-].
    pub thickness_ratio: f64,
    /// Geometric pitch over the diameter [-], pi r/R tan(blade angle), at
    /// any one setting: only the twist is used.
    pub pitch_diameter_ratio: f64,
}

/// Power at altitude P / P0 over the density ratio sigma = rho / rho0.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum PowerLapse {
    /// Piston engine without supercharger: 1.132 sigma - 0.132
    /// (Gagg and Farrar 1934).
    NaturallyAspirated,
    /// sigma^n with the exponent n (turbine, supercharged engine above its
    /// critical altitude).
    DensityPower(f64),
    /// Constant up to an altitude (flat-rated turbine, turbocharged piston
    /// engine), sigma^n above it with sigma over that altitude.
    FlatRated {
        /// Altitude up to which the power is constant [m].
        up_to_altitude_m: f64,
        /// Exponent n above it [-].
        density_power: f64,
    },
}
