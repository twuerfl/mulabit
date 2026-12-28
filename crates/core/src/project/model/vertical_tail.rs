//! Vertical tail on the fuselage or as fins on the wing tips.

use super::*;
use crate::input::json::Step;
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

impl VerticalTail {
    /// The wing-tip placement; None for a fin on the fuselage.
    pub fn wing_tips(&self) -> Option<&WingTipFins> {
        match &self.attachment {
            FinAttachment::Fuselage => None,
            FinAttachment::WingTips(tips) => Some(tips),
        }
    }

    /// Number of fins: 1 on the fuselage, 2 on the wing tips.
    pub fn count(&self) -> usize {
        if self.wing_tips().is_some() {
            2
        } else {
            1
        }
    }
}

/// Placement of the vertical tail: root leading edge (y = 0).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct VerticalTailPlacement {
    /// x of the root leading edge [m].
    pub root_leading_edge_x_m: f64,
    /// z of the root leading edge [m].
    pub root_leading_edge_z_m: f64,
}

/// Motion of the rudders of two wing-tip fins.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum TipRudderMotion {
    /// Both rudders deflect to the same side (one yaws with, the other
    /// with the same side force).
    #[default]
    Together,
    /// A rudder deflects outboard only; a yaw input moves one of them.
    OutwardOnly,
}

/// Placement of a symmetric pair of fins on the wing tips: the root
/// leading edge lies in the chord plane of the wing at its tip, y = b/2.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct WingTipFins {
    /// Fin root leading edge behind the leading edge of the wing tip [m].
    pub leading_edge_offset_m: f64,
    /// Cant angle [deg]: 0 = vertical, positive = leaning outboard.
    #[serde(default)]
    pub cant_deg: f64,
    /// Toe angle [deg]: positive = leading edge turned inboard, which
    /// raises the inboard force.
    #[serde(default)]
    pub toe_in_deg: f64,
    /// Motion of the two rudders.
    #[serde(default)]
    pub rudder_motion: TipRudderMotion,
}

/// What carries the vertical tail.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum FinAttachment {
    /// One fin on the fuselage in the plane of symmetry (`placement`).
    #[default]
    Fuselage,
    /// One fin on each wing tip; every quantity of the component (area,
    /// mass, structure, rudder) is that of one fin.
    WingTips(WingTipFins),
}

impl FinAttachment {
    fn is_fuselage(&self) -> bool {
        *self == FinAttachment::Fuselage
    }
}

/// Vertical tail: trapezoidal geometry (three-view, centre of pressure)
/// and, optionally, the structural model of the fin: a single
/// (non-mirrored) lifting surface standing on the fuselage, span station =
/// height above the root. With `deck_name` the fin gets a generated deck
/// (the planform mirrored at the root, docs/PROJECT.md "Vertical tail");
/// `deck_name`, `title`, `lift_slope_fraction_of_2pi`,
/// `output_station_step_m` and `structure`
/// are then required together.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct VerticalTail {
    /// What carries the fin: `"fuselage"` (default) or
    /// `{"wing_tips": {...}}`.
    #[serde(default, skip_serializing_if = "FinAttachment::is_fuselage")]
    pub attachment: FinAttachment,
    /// Placement of the root leading edge of a fin on the fuselage (needed
    /// there); fins on the wing tips take it from the wing.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub placement: Option<VerticalTailPlacement>,
    /// Root chord [m].
    pub root_chord_m: f64,
    /// Tip chord [m].
    pub tip_chord_m: f64,
    /// Height root to tip [m].
    pub height_m: f64,
    /// x offset of the tip leading edge behind the root leading edge [m].
    pub tip_leading_edge_offset_m: f64,
    /// Rudder chord [% of the local chord] (geometry only, whole height);
    /// superseded by `control_surfaces` (do not give both).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rudder_chord_pct: Option<f64>,
    /// Control surfaces (the rudder); span station y = height above the
    /// root [m].
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub control_surfaces: Vec<ControlSurface>,
    /// Ribs (height above the root [m]); optional.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ribs: Vec<Rib>,
    /// File name stem of the generated fin deck; absent: no fin deck
    /// (geometry only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub deck_name: Option<String>,
    /// Title of the UMR card of the fin deck (at most 16 characters).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub title: Option<String>,
    /// Profile lift slope as a fraction of 2 pi (MLTH card of the fin
    /// deck).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lift_slope_fraction_of_2pi: Option<f64>,
    /// Where the section values come from, if they were computed from the
    /// contour (`mulabit project sections --apply`); only a note. Delete it
    /// after entering other values.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub section_values: Option<SectionValuesBasis>,
    /// Profile neutral point [fraction of chord]; absent: program default.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub neutral_point_chord_fraction: Option<f64>,
    /// Mass of the vertical tail including the rudder [kg] (stick model;
    /// inertia of the rear fuselage cases). Absent: not modelled
    /// separately (e.g. contained in a concentrated mass).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass_kg: Option<f64>,
    /// Spacing of the output stations of the fin deck (LADA) [m].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub output_station_step_m: Option<f64>,
    /// Prescribed shear-centre line [fraction of the local chord behind
    /// the leading edge]; absent: computed from the cross-sections (as for
    /// the wing).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shear_center_chord_fraction: Option<f64>,
    /// Airfoil and thickness along the span (names from `airfoils`), from the
    /// root to the tip; linear in between. They replace `profile` steps in
    /// `structure`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub airfoil_stations: Vec<AirfoilStation>,
    /// Spar lines and the shells between them; replaces the `webs` and
    /// `partition` steps in `structure`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub box_layout: Option<BoxLayout>,
    /// Cross-section steps of the fin (as for the horizontal tail:
    /// `profile`, `linear_distributions`, `shell`, `webs`, `partition`,
    /// `wing_sections`, `deflection`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub structure: Vec<Step>,
    /// Lay-up zones of the fin sections.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub layup_zones: Vec<LayupZone>,
}
