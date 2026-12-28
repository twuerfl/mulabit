//! Control surfaces: geometry, supports, actuators, masses, travel and
//! the pilot controls.

use super::*;
use crate::input::json::Step;
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// Chords at the two ends of a control surface [m].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct EndChords {
    /// At the inner end (`y_start_m`).
    pub inner: f64,
    /// At the outer end (`y_end_m`).
    pub outer: f64,
}

/// Samples of the area integral of [`ControlSurface::mean_chord_ratio`]
/// [-]: trapezoids over linear pieces, exact but for planform kinks.
const CHORD_RATIO_SAMPLES: usize = 100;

impl ControlSurface {
    /// Chord of the surface as a fraction of the local parent chord.
    pub fn chord_ratio(&self, y_m: f64, parent_chord_m: f64) -> f64 {
        match self.chord_m {
            Some(ends) if parent_chord_m > 0.0 => {
                let span = self.y_end_m - self.y_start_m;
                let t = if span > 0.0 {
                    ((y_m - self.y_start_m) / span).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                (ends.inner + (ends.outer - ends.inner) * t) / parent_chord_m
            }
            Some(_) => 0.0,
            None => self.chord_pct.unwrap_or(0.0) / crate::consts::PERCENT_PER_UNIT,
        }
    }

    /// Leading edge or hinge line as a fraction of the local parent chord.
    pub fn hinge_fraction(&self, y_m: f64, parent_chord_m: f64) -> f64 {
        1.0 - self.chord_ratio(y_m, parent_chord_m)
    }

    /// Area of the surface over the area of the parent in its span: the
    /// chord ratio of the formulas with one value for the whole surface
    /// (effectiveness, normal force).
    pub fn mean_chord_ratio(&self, parent_chord_m: &dyn Fn(f64) -> f64) -> f64 {
        if self.chord_m.is_none() {
            return self.chord_ratio(self.y_start_m, 1.0);
        }
        let (mut surface, mut parent) = (0.0, 0.0);
        for k in 0..=CHORD_RATIO_SAMPLES {
            let y = self.y_start_m
                + (self.y_end_m - self.y_start_m) * k as f64 / CHORD_RATIO_SAMPLES as f64;
            let weight = if k == 0 || k == CHORD_RATIO_SAMPLES {
                0.5
            } else {
                1.0
            };
            let chord = parent_chord_m(y);
            surface += weight * self.chord_ratio(y, chord) * chord;
            parent += weight * chord;
        }
        if parent > 0.0 {
            surface / parent
        } else {
            0.0
        }
    }

    /// Wording of the chord for the comments of the decks.
    pub fn chord_text(&self) -> String {
        match self.chord_m {
            Some(ends) => format!("chord {} .. {} m", ends.inner, ends.outer),
            None => format!("{} % chord", self.chord_pct.unwrap_or(0.0)),
        }
    }
}

/// Motion of a control surface.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum SurfaceMotion {
    /// Both sides deflect the same way (flap, elevator; the rudder): ALS.
    #[default]
    Symmetric,
    /// Opposite deflection (aileron): ALA.
    Antisymmetric,
}

/// A control surface (flap, aileron, elevator, rudder) of its parent
/// component (wing, horizontal tail, vertical tail). All positions are
/// local to the parent: span station y [m] from the parent root (the
/// vertical tail: height above its root), chord fractions of the local
/// parent chord; the global position follows from the parent's placement
/// (`SurfaceGeometry::global_point`). The kind follows from parent and
/// motion: wing symmetric = flap, wing antisymmetric = aileron, horizontal
/// tail = elevator, vertical tail = rudder.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ControlSurface {
    /// Name used by alpha distributions (e.g. "flap").
    pub name: String,
    /// Label in the drawings; absent: the name.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// Inner end [m] (span station).
    pub y_start_m: f64,
    /// Outer end [m].
    pub y_end_m: f64,
    /// Chord of the control surface [% of the local chord] (hinge line at
    /// 100 - chord_pct). Either this or `chord_m`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chord_pct: Option<f64>,
    /// Chord at both ends [m], linear in between: surfaces that do not
    /// taper with the wing. Either this or `chord_pct`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chord_m: Option<EndChords>,
    /// The retracted surface lies under (or in) its wing ahead of the rear
    /// web: Fowler or slotted flap on tracks. Its leading edge takes the
    /// place of the hinge line; only for a wing flap.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub nested: bool,
    /// Symmetric (ALS) or antisymmetric (ALA) deflection; absent:
    /// symmetric (vertical tail: not used).
    #[serde(default)]
    pub motion: SurfaceMotion,
    /// Flap moment term -(dc_m/dalpha) per degree of effective angle
    /// [1/deg]; absent: none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cm_slope_per_deg: Option<f64>,
    /// The supports: two or more hinges, or two or more tracks (not mixed);
    /// overhangs on both sides allowed. Two hinges are a statically
    /// determinate beam; any other arrangement is indeterminate and takes
    /// the stiffness of the surface, of its parent and of the fittings into
    /// account (docs/PROJECT.md "More than two supports"). Absent: geometry
    /// only, no control-surface loads.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub hinges: Vec<Hinge>,
    /// Ribs of the surface itself besides those at its hinges, for the panels
    /// of its skin (the ribs of the wing or tail do not hold it); absent: a
    /// rib at every hinge and at both ends only.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ribs: Vec<Rib>,
    /// The actuator (control horn); absent: at the inner hinge without a
    /// horn arm (the hinge moment is reported as a moment). On tracks: the
    /// station of the drive only, the tracks take the moment.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub actuator: Option<Actuator>,
    /// Rotational stiffness of the actuator and control circuit about the
    /// hinge line at the actuator station [N m/rad] (stick model, hinged
    /// control surfaces). Absent: rigid (the hinge rotation is locked at
    /// the actuator station; the surface rotates only by its own torsion).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub actuator_stiffness_n_m_per_rad: Option<f64>,
    /// Deflection limits; absent: no deflection cases (aileron, flap,
    /// rudder).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub deflection_limits_deg: Option<DeflectionLimits>,
    /// Mass of the surface (one side) and its centre of gravity; absent:
    /// no inertia loads of the surface.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass: Option<SurfaceMass>,
    /// Mass balance (concentrated, ahead of the hinge line).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass_balance: Option<MassBalance>,
    /// Pilot control of the surface (limit pilot forces CS 23.397(b)
    /// for the control-system loads); absent: 125 % of the hinge moments
    /// only (CS 23.395(a)).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pilot_control: Option<PilotControl>,
    /// Control surface of a V-tail panel: the limits as elevator and as
    /// rudder. Required there and only there; `deflection_limits_deg` is
    /// the combined travel of the surface.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ruddervator: Option<Ruddervator>,
    /// Cross section with one hinge spar, by airfoil name and thickness.
    /// Shell 1 is the skin, shell 2 the hinge spar.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub section: Option<ControlSurfaceSection>,
    /// Cross-section steps of the surface box (`profile`,
    /// `linear_distributions`, `shell`, `webs`, `partition`; same format as
    /// the parent's structure, profile in % of the surface chord from its
    /// nose at the hinge line, LIVT stations in parent span y). With
    /// `section` only `linear_distributions` and `shell`. Neither of both:
    /// loads and reactions only, no section analysis.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub structure: Vec<Step>,
    /// Lay-up zones of the surface structure (shells from named stacks).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub layup_zones: Vec<LayupZone>,
}

/// Cross section of a control surface (docs/PROJECT.md "Control-surface and
/// fuselage sections").
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ControlSurfaceSection {
    /// Name in `airfoils`; chord 1 from the nose at the hinge line.
    pub airfoil: String,
    /// Largest thickness [chord of the control surface]. Absent: as in
    /// `airfoils`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thickness_ratio: Option<f64>,
    /// Hinge spar behind the nose [% of the chord of the control surface].
    pub hinge_spar_pct: f64,
}

/// Kind of a support of a control surface.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum SupportKind {
    /// Spherical hinge on the hinge line: forces, no moments. The actuator
    /// holds the rotation about the hinge line.
    #[default]
    Hinge,
    /// Track with a front and a rear roller (Fowler or slotted flap): the
    /// force normal to the surface and the moment about the span axis. The
    /// actuator only moves the surface along the track.
    Track,
}

impl SupportKind {
    /// Name of the kind (German, user-visible).
    pub fn noun(self) -> &'static str {
        match self {
            SupportKind::Hinge => "Scharnier",
            SupportKind::Track => "Schiene",
        }
    }

    /// Name of the support at position `k` (from 0) of the input.
    pub fn station_label(self, k: usize) -> String {
        format!("{} {}", self.noun(), k + 1)
    }

    /// The default (a hinge) is not written.
    fn is_hinge(&self) -> bool {
        *self == SupportKind::Hinge
    }
}

/// A support of a control surface: a hinge or a track.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Hinge {
    /// Span station [m] (parent axes).
    pub y_m: f64,
    /// Hinge (absent) or track.
    #[serde(default, skip_serializing_if = "SupportKind::is_hinge")]
    pub support: SupportKind,
    /// Stiffness of the fitting normal to the surface [N/m]: bracket, rib
    /// and bearing in series. Absent: rigid, which gives the largest
    /// reactions from the bending of the parent. Without effect on two
    /// hinges (statically determinate).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stiffness_n_per_m: Option<f64>,
    /// Track: stiffness of the fitting about the span axis [N m/rad].
    /// Absent: rigid.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rotation_stiffness_n_m_per_rad: Option<f64>,
}

/// The actuator (control horn / pushrod attachment) of a control surface.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Actuator {
    /// Span station [m]; absent: the inner hinge.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub y_m: Option<f64>,
    /// Horn arm: distance of the pushrod attachment from the hinge line
    /// [m]; actuator force = hinge moment / arm. Absent: the hinge moment
    /// is reported as a moment.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub horn_arm_m: Option<f64>,
}

/// Deflection limits of a control surface (magnitudes).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct DeflectionLimits {
    /// Trailing edge down (rudder: to one side) [deg].
    pub trailing_edge_down_deg: f64,
    /// Trailing edge up (rudder: to the other side) [deg].
    pub trailing_edge_up_deg: f64,
}

/// Inputs of a ruddervator (control surface of a V-tail panel). Both
/// panels deflect equally as elevator and oppositely as rudder; the sum is
/// limited by the surface's `deflection_limits_deg`.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Ruddervator {
    /// Travel of full elevator input alone [deg].
    pub elevator_limits_deg: DeflectionLimits,
    /// Travel of full rudder input alone, one panel down and the other up
    /// [deg].
    pub rudder_limit_deg: f64,
    /// Pilot control of the rudder axis (pedals). The elevator axis is the
    /// surface's `pilot_control`. Both act unreduced at the same time (FAA
    /// AC 23-9, par. 5f).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rudder_pilot_control: Option<PilotControl>,
}

/// Mass of a control surface (one side), distributed along the span in
/// proportion to the surface chord.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SurfaceMass {
    /// Mass [kg] (without the mass balance).
    pub mass_kg: f64,
    /// Centre of gravity behind the hinge line [fraction of the surface
    /// chord].
    pub cg_chord_fraction: f64,
}

/// A concentrated mass balance of a control surface.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct MassBalance {
    /// Mass [kg].
    pub mass_kg: f64,
    /// Span station [m].
    pub y_m: f64,
    /// Distance ahead of the hinge line [m].
    pub ahead_of_hinge_m: f64,
}

/// The pilot's control of a primary control surface.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum PilotControlKind {
    /// Stick.
    Stick,
    /// Control wheel (pilot force = rim force of the couple, couple /
    /// wheel diameter).
    Wheel,
    /// Rudder pedals.
    Pedals,
}

/// Pilot control of a surface (CS 23.397(b)).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PilotControl {
    /// Kind of control.
    pub kind: PilotControlKind,
    /// Gearing: hinge moment of the surface per unit pilot force [N m / N].
    pub hinge_moment_per_pilot_force_m: f64,
    /// Dual controls: a second, interconnected control of this kind for a
    /// second pilot; adds the loads of 14 CFR 23.399 (pilots against each
    /// other and together). Default false.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub dual: bool,
}

/// One control surface or several that move together.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(untagged)]
pub enum SurfaceNames {
    One(String),
    Several(Vec<String>),
}

impl SurfaceNames {
    pub fn names(&self) -> &[String] {
        match self {
            SurfaceNames::One(name) => std::slice::from_ref(name),
            SurfaceNames::Several(names) => names,
        }
    }

    /// The named surfaces of `list` as one surface over their common span
    /// (the first one with the outer end of the last one). Err (English,
    /// input error): an unknown name, or surfaces that do not adjoin or do
    /// not move alike.
    pub fn joined(&self, list: &[ControlSurface]) -> Result<ControlSurface, String> {
        let mut joined: Option<ControlSurface> = None;
        for name in self.names() {
            let surface = list
                .iter()
                .find(|s| &s.name == name)
                .ok_or_else(|| format!("unknown control surface \"{name}\""))?;
            match &mut joined {
                None => joined = Some(surface.clone()),
                Some(all) => {
                    let gap = (surface.y_start_m - all.y_end_m).abs();
                    if gap > crate::tolerance::SAME_POSITION_M || surface.motion != all.motion {
                        return Err(format!(
                            "\"{name}\" must start where \"{}\" ends and move in the same way",
                            all.name
                        ));
                    }
                    all.name = surface.name.clone();
                    all.y_end_m = surface.y_end_m;
                    if let (Some(ends), Some(last)) = (&mut all.chord_m, surface.chord_m) {
                        ends.outer = last.outer;
                    }
                }
            }
        }
        joined.ok_or_else(|| "no control surface named".into())
    }
}
