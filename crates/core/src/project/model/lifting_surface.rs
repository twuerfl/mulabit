//! Wing and horizontal surface: airfoils, box lay-out, ribs, alpha
//! distributions.

use super::*;
use crate::input::json::{AlphaPoint, Step, Symmetry, WingGeometry};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// Role of the horizontal (pitch) surface (`components.horizontal_tail.role`).
///
/// It selects what depends on the side of the wing the surface is on:
/// the sign of the tail arm accepted by the checks, the wash at the
/// surface (downwash of an aft tail, upwash of a canard), its share of the airplane lift
/// slope in the gust formula (CS 23.341(c)) and the labels. The loads
/// themselves are routed by position (docs/PROJECT.md, "Regulation
/// loads"), not by the role.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum HorizontalSurfaceRole {
    /// Aft tail behind the wing (tail arm L_H > 0, in the wing downwash).
    #[default]
    Tail,
    /// Canard ahead of the wing (tail arm L_H < 0, in the wing upwash).
    Canard,
    /// V-tail behind the wing: two panels at the dihedral
    /// `placement.dihedral_deg` take the loads of the horizontal and of
    /// the vertical tail (FAA AC 23-9, NACA Report 823; docs/PROJECT.md
    /// "V-tail"). No `vertical_tail` beside it; one control surface
    /// (ruddervator) per panel.
    VTail,
}

impl HorizontalSurfaceRole {
    /// True for the default role (serde: not written).
    pub fn is_tail(&self) -> bool {
        *self == HorizontalSurfaceRole::Tail
    }

    /// True for a canard.
    pub fn is_canard(&self) -> bool {
        *self == HorizontalSurfaceRole::Canard
    }

    /// True for a V-tail.
    pub fn is_v_tail(&self) -> bool {
        *self == HorizontalSurfaceRole::VTail
    }

    /// German name of the surface.
    pub fn label(&self) -> &'static str {
        match self {
            HorizontalSurfaceRole::Tail => "Höhenleitwerk",
            HorizontalSurfaceRole::Canard => "Canard",
            HorizontalSurfaceRole::VTail => "V-Leitwerk",
        }
    }

    /// English name of the surface (listings).
    pub fn english_label(&self) -> &'static str {
        match self {
            HorizontalSurfaceRole::Tail => "horizontal tail",
            HorizontalSurfaceRole::Canard => "canard",
            HorizontalSurfaceRole::VTail => "V-tail",
        }
    }

    /// German name of the control surface of the surface.
    pub fn control_surface_label(&self) -> &'static str {
        match self {
            HorizontalSurfaceRole::Tail => "Höhenruder",
            HorizontalSurfaceRole::Canard => "Höhenruder am Canard",
            HorizontalSurfaceRole::VTail => "V-Leitwerksruder",
        }
    }

    /// Short German name of the surface in diagnostics ("HLW", "Canard",
    /// "VLW").
    pub fn short_label(&self) -> &'static str {
        match self {
            HorizontalSurfaceRole::Tail => "HLW",
            HorizontalSurfaceRole::Canard => "Canard",
            HorizontalSurfaceRole::VTail => "VLW",
        }
    }
}

/// A named alpha distribution of the wing: either a polygon (twist) or a
/// control surface with its effective angle tau*eta*delta.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct NamedAlphaDistribution {
    /// Name used by load cases (e.g. "washout").
    pub name: String,
    /// Polygon points (twist); give either `points` or `control_surface`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub points: Option<Vec<AlphaPoint>>,
    /// Symmetry of a polygon distribution; absent: symmetric.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub symmetry: Option<Symmetry>,
    /// Flap moment term [1/deg] of a polygon distribution; with a control
    /// surface it replaces the `cm_slope_per_deg` of the surface (a flap
    /// that moves unlike a plain flap, e.g. a Fowler flap).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flap_cm_slope_per_deg: Option<f64>,
    /// Name of the deflected control surface, or the names of surfaces that
    /// adjoin each other and move together (divided flap), inner first.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub control_surface: Option<SurfaceNames>,
    /// Effective angle-of-attack change on the control-surface span
    /// tau*eta*delta [deg].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub effective_angle_deg: Option<f64>,
}

/// An airfoil with the chord 1.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Airfoil {
    /// Name the surfaces refer to; stands on the PROF card.
    pub name: String,
    /// Where the coordinates come from.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    /// Contour from the trailing edge over the upper side to the nose and
    /// back to the same point. Empty for an airfoil split by a
    /// `fowler_flap`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub points: Vec<AirfoilPoint>,
    /// Instead of `points`: another airfoil split into a main element and
    /// an extended Fowler flap (docs/PROJECT.md "Split airfoils"). Its
    /// structure keeps the contour of the other airfoil.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fowler_flap: Option<FowlerFlapAirfoil>,
}

/// An airfoil split into a main element and an extended Fowler flap, all
/// lengths in per cent of the retracted chord.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FowlerFlapAirfoil {
    /// Name of the airfoil that is split, in `airfoils` (one with `points`).
    pub airfoil: String,
    /// Chord of the flap on the retracted airfoil: the part behind
    /// 100 - `flap_chord_pct` [%].
    pub flap_chord_pct: f64,
    /// Trailing edge of the shroud, the upper skin of the main element over
    /// the flap, behind the thickest point of the flap (0.3 flap chords
    /// behind its leading edge) [%].
    pub lip_pct: f64,
    /// Trailing edge down [deg].
    pub deflection_deg: f64,
    /// Shortest distance from the shroud trailing edge to the flap [%].
    pub gap_pct: f64,
    /// Length by which the flap nose lies ahead of the shroud trailing edge
    /// [%].
    pub overlap_pct: f64,
}

/// A contour point [chord].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AirfoilPoint {
    /// Behind the leading edge.
    pub x: f64,
    /// Above the chord line.
    pub y: f64,
}

/// Airfoil of a surface at a span station.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AirfoilStation {
    /// Span station [m] (fin: height above its root).
    pub y_m: f64,
    /// Name in `airfoils`.
    pub airfoil: String,
    /// Largest thickness [chord]; the contour is scaled about its camber
    /// line. Absent: as in `airfoils`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thickness_ratio: Option<f64>,
}

impl AirfoilStation {
    /// Both stations have the same contour.
    pub fn same_section(&self, other: &AirfoilStation) -> bool {
        self.airfoil == other.airfoil && self.thickness_ratio == other.thickness_ratio
    }
}

fn is_zero(value: &f64) -> bool {
    *value == 0.0
}

/// Spar lines of a surface and the shells of its webs and skin
/// (docs/PROJECT.md "Spar lines").
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct BoxLayout {
    /// Lines along the span: the webs and other borders of the skin.
    pub lines: Vec<SparLine>,
    /// Shells from a span station on, from the root to the tip.
    pub ranges: Vec<LayoutRange>,
}

/// A line along the span.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SparLine {
    /// Name used in `ranges`.
    pub name: String,
    /// One point: the same share of the chord over the whole span. Several, from
    /// the root to the tip: straight in the planform in between, i.e. a point at
    /// every kink of the spar.
    pub points: Vec<SparLinePoint>,
}

/// A point of a line.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SparLinePoint {
    /// Span station [m] (fin: height above its root).
    pub y_m: f64,
    /// Distance behind the leading edge [% of the local chord].
    pub chord_pct: f64,
}

/// Shells of webs and skin from a span station to the next range.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LayoutRange {
    /// First span station [m].
    pub y_start_m: f64,
    /// Webs, numbered from 1 in this order; the first one is the main spar.
    pub webs: Vec<WebOnLine>,
    /// Skin of the upper side from the trailing edge to the leading edge.
    pub upper: Vec<ShellRegion>,
    /// Skin of the lower side from the leading edge to the trailing edge.
    pub lower: Vec<ShellRegion>,
}

/// A web on a line.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct WebOnLine {
    /// Name of the line.
    pub line: String,
    /// Shell number of the web.
    pub shell: i64,
}

/// A piece of the skin with one shell.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ShellRegion {
    /// Shell number.
    pub shell: i64,
    /// Line at which the piece ends; absent for the last one of a side, which
    /// ends at the leading or trailing edge.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub to_line: Option<String>,
    /// End behind the line [% of the local chord]; negative: ahead of it.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub offset_pct: f64,
    /// End behind the line [cm]; negative: ahead of it (half a spar cap).
    #[serde(default, skip_serializing_if = "is_zero")]
    pub offset_cm: f64,
}

/// Origin of section values computed from the contour.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SectionValuesBasis {
    /// Section solver with its version.
    pub solver: String,
    /// Reynolds number (VC at sea level, mean of the sections) [-].
    pub reynolds_number: f64,
    /// Every state behind the values is reliable.
    pub reliable: bool,
    /// Values kept as entered instead of the computed ones, by field
    /// (`profile_cm_half`) or part and field (`flap/cm_slope_per_deg`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub kept: Vec<String>,
}

/// A lifting surface (wing or horizontal tail): placement, planform,
/// aerodynamic and mass data, control surfaces and the cross-section
/// steps of the existing input model.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LiftingSurface {
    /// File name stem of the generated deck (e.g. "LEGACY").
    pub deck_name: String,
    /// Title of the UMR card (at most 16 characters).
    pub title: String,
    /// Role of the horizontal surface in pitch (horizontal tail only):
    /// `tail` (aft tail, the default), `canard` (ahead of the wing) or
    /// `v_tail` (two panels with dihedral, no vertical tail).
    /// The wing must not set it. Absent: `tail`.
    #[serde(default, skip_serializing_if = "HorizontalSurfaceRole::is_tail")]
    pub role: HorizontalSurfaceRole,
    /// Placement of the root leading edge in global axes.
    pub placement: Placement,
    /// Planform in local axes (origin root leading edge, x aft, y along the
    /// right half span), as in the `planform` input step.
    pub planform: WingGeometry,
    /// Profile lift slope as a fraction of 2 pi (MLTH c = fraction * pi).
    pub lift_slope_fraction_of_2pi: f64,
    /// Where the section values come from, if they were computed from the
    /// contour (`mulabit project sections --apply`); only a note. Delete it
    /// after entering other values.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub section_values: Option<SectionValuesBasis>,
    /// Profile neutral point [fraction of chord]; absent: program default.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub neutral_point_chord_fraction: Option<f64>,
    /// Not used (kept for older files): the sweep follows from the planform
    /// (docs/PROJECT.md "Sweep in the lift distribution").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sweep_deg: Option<f64>,
    /// Mass of the surface (both halves) [kg], including its control
    /// surfaces (not their mass balances). Wing: subtracted from the mass
    /// cases as lifting mass (G_ntr = G - wing - fuel).
    pub mass_kg: f64,
    /// Centre of gravity of the surface structure (mass without the
    /// control surfaces) [fraction of the local chord]; used by the mass
    /// breakdown (spanwise distribution proportional to chord^2). Absent:
    /// [`super::masses::DEFAULT_STRUCTURE_CG_CHORD_FRACTION`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mass_cg_chord_fraction: Option<f64>,
    /// Spacing of the output stations (LADA) [m].
    pub output_station_step_m: f64,
    /// Prescribed shear-centre line [fraction of the local chord behind
    /// the leading edge]. Absent (the normal case): the line is computed
    /// from the cross-sections of `structure`. Prescribe it only for a
    /// surface without cross-sections or to reproduce another calculation;
    /// a distance from the real shear centre is a torsion error.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shear_center_chord_fraction: Option<f64>,
    /// Fuel tanks of one side (wing only), in the order in which they are
    /// filled.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub fuel_tanks: Vec<FuelTank>,
    /// Density of the fuel [kg/m^3], e.g. 720 for Avgas 100LL, 800 for Jet A;
    /// gives the capacity of the tanks from their volume.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fuel_density_kg_per_m3: Option<f64>,
    /// Control surfaces.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub control_surfaces: Vec<ControlSurface>,
    /// Named alpha distributions (wing only; the horizontal tail gets one
    /// elevator distribution per load case).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub alpha_distributions: Vec<NamedAlphaDistribution>,
    /// Airfoil and thickness along the span (names from `airfoils`), from the
    /// root to the tip; linear in between. They replace `profile` steps in
    /// `structure`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub airfoil_stations: Vec<AirfoilStation>,
    /// Spar lines and the shells between them; replaces the `webs` and
    /// `partition` steps in `structure`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub box_layout: Option<BoxLayout>,
    /// Cross-section steps of the input model: `profile`,
    /// `linear_distributions`, `shell`, `webs`, `partition`,
    /// `wing_sections`, `deflection` (materials come from the library).
    #[serde(default)]
    pub structure: Vec<Step>,
    /// Lay-up zones: the shells generated from named stacks (instead of a
    /// `shell` step with library materials).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub layup_zones: Vec<LayupZone>,
    /// Ribs (span stations); optional. They bound the skin panels.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ribs: Vec<Rib>,
    /// Wing carry-through between the spar frames of the fuselage (wing
    /// only); optional, absent: the defaults of [`CarryThrough`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub carry_through: Option<CarryThrough>,
}

/// A rib of a lifting surface.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Rib {
    /// Span station [m] (vertical tail: height above the root).
    pub y_m: f64,
    /// Label (e.g. "hinge rib"); absent: none.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
}
