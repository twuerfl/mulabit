//! Wing carry-through: the spar frames, their fittings and the default
//! load paths.

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// Wing carry-through (docs/PROJECT.md "Wing carry-through"): the wing box
/// between the fuselage sides is a beam of its own with the wing root
/// section, attached to the two `spar_attachment` frames by fittings; the
/// fuselage between the frames is a derived segment whose shell sits on
/// the box upper skin. Every field is optional.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CarryThrough {
    /// Lay-up stack of the box upper skin as the floor of the fuselage
    /// section between the frames; absent: the stack of the wing lay-up
    /// zone on the upper side midway between the first two webs.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub floor_stack: Option<String>,
    /// Stiffness of each main spar fitting per direction [N/m]; absent:
    /// rigid.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub main_fitting_stiffness_n_per_m: Option<f64>,
    /// Stiffness of each rear spar fitting per direction [N/m]; absent:
    /// rigid.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rear_fitting_stiffness_n_per_m: Option<f64>,
    /// Directions the main spar fittings transfer (stick model, torque
    /// split); absent: [`DEFAULT_MAIN_FITTING_DIRECTIONS`]. Must contain z;
    /// the side load reaction (y) is at the main spar frame.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub main_fitting_directions: Option<Vec<FittingDirection>>,
    /// Directions the rear spar fittings transfer; absent:
    /// [`DEFAULT_REAR_FITTING_DIRECTIONS`]. Must contain z, not y.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rear_fitting_directions: Option<Vec<FittingDirection>>,
    /// Source of the fitting arrangement (directions, stiffnesses).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fitting_note: Option<String>,
    /// Spar frame whose fittings react the side load (y); absent:
    /// [`DEFAULT_SIDE_LOAD_FRAME`]. The other frame's fittings must not
    /// transfer y (statically determinate in y).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub side_load_frame: Option<SparFrame>,
    /// The outer wings take part in reacting the fitting torque of the
    /// box (the static unit torque of the bay torque split holds the wing
    /// tips instead of the box centre); absent:
    /// [`DEFAULT_OUTER_WINGS_TAKE_FITTING_TORQUE`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub outer_wings_take_fitting_torque: Option<bool>,
    /// Share of the fuselage torque arriving at the main spar frame (the
    /// forward cases) that passes the bay between the spar frames to the
    /// rear spar frame [-], 0..1; the rest goes into the wing at the main
    /// spar fittings (docs/PROJECT.md "Torque between the spar frames");
    /// absent: computed from a static unit torque on the stick model
    /// (fallback [`DEFAULT_BAY_TORQUE_FRACTION`] when it cannot be
    /// computed). An input overrides the computed share.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bay_torque_fraction_main: Option<f64>,
    /// The same for the torque arriving at the rear spar frame (the rear
    /// cases), passed to the main spar frame [-].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bay_torque_fraction_rear: Option<f64>,
    /// Source or reasoning of the two shares (an estimate is labelled
    /// here).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bay_torque_note: Option<String>,
}

/// Share of the fuselage torque that passes the bay between the spar
/// frames when `bay_torque_fraction_main` / `_rear` is absent and the
/// share cannot be computed from the stick model [-]: the whole torque,
/// the upper bound for the bay; generic, no aircraft data.
pub const DEFAULT_BAY_TORQUE_FRACTION: f64 = 1.0;

/// One of the two spar-attachment frames of the wing carry-through.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum SparFrame {
    /// The forward (main spar) frame.
    #[default]
    Main,
    /// The aft (rear spar) frame.
    Rear,
}

/// Spar frame reacting the side load when `side_load_frame` is absent:
/// the main spar frame (the usual statically determinate two-frame
/// arrangement); generic, no aircraft data.
pub const DEFAULT_SIDE_LOAD_FRAME: SparFrame = SparFrame::Main;

/// Whether the outer wings take fitting torque when
/// `outer_wings_take_fitting_torque` is absent: no (their reactions act on
/// the elastic axis; the box between the fittings alone twists under the
/// fitting couples); generic.
pub const DEFAULT_OUTER_WINGS_TAKE_FITTING_TORQUE: bool = false;

/// A direction a spar fitting transfers (aircraft axes: x aft, y
/// starboard, z up).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum FittingDirection {
    /// Along the fuselage (drag, the moment about z as an x couple).
    X,
    /// Lateral (side load).
    Y,
    /// Vertical (lift, the torque about x as a z couple).
    Z,
}

impl FittingDirection {
    /// Unit vector of the direction.
    pub fn unit(self) -> [f64; 3] {
        match self {
            Self::X => [1.0, 0.0, 0.0],
            Self::Y => [0.0, 1.0, 0.0],
            Self::Z => [0.0, 0.0, 1.0],
        }
    }

    /// Lower-case axis letter.
    pub fn letter(self) -> &'static str {
        match self {
            Self::X => "x",
            Self::Y => "y",
            Self::Z => "z",
        }
    }
}

/// Main spar fittings when `main_fitting_directions` is absent: x, y, z
/// (the usual statically determinate two-frame arrangement: the main
/// spar fittings take the side load); generic, no aircraft data.
pub const DEFAULT_MAIN_FITTING_DIRECTIONS: [FittingDirection; 3] = [
    FittingDirection::X,
    FittingDirection::Y,
    FittingDirection::Z,
];

/// Rear spar fittings when `rear_fitting_directions` is absent: x, z (no
/// side load, free in y against thermal and bending strain); generic.
pub const DEFAULT_REAR_FITTING_DIRECTIONS: [FittingDirection; 2] =
    [FittingDirection::X, FittingDirection::Z];

impl CarryThrough {
    /// The spar frame reacting the side load (input or default).
    pub fn side_load_frame(&self) -> SparFrame {
        self.side_load_frame.unwrap_or(DEFAULT_SIDE_LOAD_FRAME)
    }

    /// Whether the outer wings take fitting torque (input or default).
    pub fn outer_wings_take_fitting_torque(&self) -> bool {
        self.outer_wings_take_fitting_torque
            .unwrap_or(DEFAULT_OUTER_WINGS_TAKE_FITTING_TORQUE)
    }

    /// The fitting directions (main, rear) of the input or their defaults
    /// (the side-load frame gets x, y, z, the other x, z).
    pub fn fitting_directions(&self) -> [Vec<FittingDirection>; 2] {
        let (main, rear) = match self.side_load_frame() {
            SparFrame::Main => (
                DEFAULT_MAIN_FITTING_DIRECTIONS.to_vec(),
                DEFAULT_REAR_FITTING_DIRECTIONS.to_vec(),
            ),
            SparFrame::Rear => (
                DEFAULT_REAR_FITTING_DIRECTIONS.to_vec(),
                DEFAULT_MAIN_FITTING_DIRECTIONS.to_vec(),
            ),
        };
        [
            self.main_fitting_directions.clone().unwrap_or(main),
            self.rear_fitting_directions.clone().unwrap_or(rear),
        ]
    }

    /// The input bay torque shares (torque at the main, at the rear spar
    /// frame); None where absent (computed).
    pub fn bay_torque_inputs(&self) -> [Option<f64>; 2] {
        [self.bay_torque_fraction_main, self.bay_torque_fraction_rear]
    }
}
