//! Fuselage: outline, segments, frames, cutouts with their longerons,
//! structure range, engine compartment and cabin pressure.

use super::*;
use crate::input::json::{HalfWidthPoint, Step};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// Side of a cutout of the fuselage shell.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum CutoutSide {
    /// Only the left side wall (-y).
    Left,
    /// Only the right side wall (+y).
    Right,
    /// Both side walls.
    #[default]
    Both,
}

/// The posts between the side openings (docs/PROJECT.md "Side openings
/// with a carrying roof"): the strips of the side wall between neighbouring
/// openings.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct WindowPosts {
    /// Stack of the posts (`laminates.stacks`), 0 degrees along the post.
    pub stack: String,
    /// Source of the lay-up.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// A cutout of the fuselage shell between `x_start_m` and `x_end_m`.
/// Without `z_below_m` a canopy: the shell above the sill height
/// `z_above_m` is open, the canopy carries nothing. With `z_below_m` a side
/// opening (window, door): the side wall is open between the two heights,
/// the roof above it carries.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FuselageCutout {
    /// Name (diagnostics).
    pub name: String,
    /// Optional display label.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// Forward end [m].
    pub x_start_m: f64,
    /// Aft end [m].
    pub x_end_m: f64,
    /// Sill height, global z [m]: the shell above it is open. It may lie
    /// below the local fuselage axis (the edges then lie on the lower
    /// contour half), but above the bottom and any floor.
    pub z_above_m: f64,
    /// Upper edge of a side opening, global z [m]: the shell above it (the
    /// roof) carries; absent: a canopy, open to the top.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z_below_m: Option<f64>,
    /// Side of a side opening (needs `z_below_m`); absent: `both`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub side: Option<CutoutSide>,
    /// Optional sill longerons: a left and a right cap along the lower
    /// edge of the cutout (docs/PROJECT.md "Sill longerons").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sill_longeron: Option<SillLongeron>,
}

/// Sill longerons of a cutout: one cap on each side wall, from the sill
/// height down by `width_m`, between `x_start_m` and `x_end_m` (normally
/// the frames ahead of and behind the cutout). The lay-up is the lay-up
/// zone `zone` of the fuselage structure: every derived section in the x
/// range takes the caps (with the zone's shell and stack), open or closed.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SillLongeron {
    /// Name of the lay-up zone of the caps; every structure range (or
    /// explicit segment) with a section in the x range must have it.
    pub zone: String,
    /// Height of each cap on the side wall [m], measured down from the
    /// sill (the side wall is nearly vertical there).
    pub width_m: f64,
    /// Forward end [m].
    pub x_start_m: f64,
    /// Aft end [m].
    pub x_end_m: f64,
    /// Support of the side wall's lower edge (floor or bottom joint) in
    /// the crippling check of the cap at an opening (docs/BUCKLING.md
    /// "Sill longerons"); absent: `clamped`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub wall_lower_edge: Option<WallEdgeSupport>,
    /// Cross-section of the cap (docs/BUCKLING.md "Sill longerons");
    /// absent and without `profile_name`: a flat rectangle (the zone's run
    /// alone).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub profile: Option<CapProfile>,
    /// Name of a cross-section in `laminates.profiles`, instead of
    /// `profile`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub profile_name: Option<String>,
    /// Source or reasoning of the cap geometry and the edge support
    /// (estimates are labelled here).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// Cross-section of a cap (a sill longeron; the same description serves
/// spar caps later). The element in the wall (or skin) is the run of the
/// cap's lay-up zone in the section analysis; the other elements carry
/// the strain of that run: in the section their axial stiffness and mass
/// are smeared into the cap's shell (docs/PROJECT.md "Sill longerons"),
/// in column buckling and crippling they are elements of their own.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct CapProfile {
    /// Shape of the cross-section.
    pub shape: ProfileShape,
    /// `angle`: width of the return flange at the free edge,
    /// perpendicular to the wall [m]; `hat`: depth of the two legs
    /// perpendicular to the wall [m]. Not used for `rectangle`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flange_width_m: Option<f64>,
    /// `hat`: width of the crown parallel to the wall [m]; absent: the
    /// cap width.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub crown_width_m: Option<f64>,
    /// Stack of the flange, legs and crown; absent: the stack of the
    /// cap's zone.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flange_stack: Option<String>,
    /// Height of the side wall next to the cap acting with it in column
    /// buckling [m] (its bending and axial stiffness join the profile's);
    /// absent: [`DEFAULT_EFFECTIVE_WALL_HEIGHT_M`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub effective_wall_height_m: Option<f64>,
    /// Name of the crippling curve (`laminates.crippling_curves`) of the
    /// profile's plate elements; absent: crippling not evaluated.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub crippling_curve: Option<String>,
}

impl CapProfile {
    /// Widths of the plate elements outside the wall [m] (`angle`: the
    /// flange; `hat`: both legs and the crown, the crown absent: the cap
    /// height `cap_width_m`); empty for `rectangle` or without a flange
    /// width.
    pub fn outside_widths_m(&self, cap_width_m: f64) -> Vec<f64> {
        let Some(flange) = self.flange_width_m.filter(|w| *w > 0.0) else {
            return Vec::new();
        };
        match self.shape {
            ProfileShape::Rectangle => Vec::new(),
            ProfileShape::Angle => vec![flange],
            ProfileShape::Hat => vec![flange, flange, self.crown_width_m.unwrap_or(cap_width_m)],
        }
    }
}

/// Wall height acting with a cap in column buckling when
/// `effective_wall_height_m` is absent [m]: none (conservative; the wall
/// still beds the cap as the foundation); generic.
pub const DEFAULT_EFFECTIVE_WALL_HEIGHT_M: f64 = 0.0;

/// Shape of a cap cross-section.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ProfileShape {
    /// The flat cap in the wall alone.
    Rectangle,
    /// The cap in the wall plus a return flange at its free edge,
    /// perpendicular to the wall (an L).
    Angle,
    /// The cap in the wall as the base, two legs perpendicular to the
    /// wall at its edges and a crown parallel to it (a closed hat).
    Hat,
}

/// Support of a side wall's lower edge in the crippling check of a sill
/// cap.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum WallEdgeSupport {
    /// Rotation held (wall bonded into the floor or the bottom joint).
    #[default]
    Clamped,
    /// Rotation free (a hinge line).
    SimplySupported,
}

/// A cross section of the fuselage, defined once and assigned to stations of
/// the side outline (`height[].cross_section`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FuselageCrossSection {
    /// Name used by the stations.
    pub name: String,
    /// Optional display label.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// Half width a [m].
    pub half_width_m: f64,
    /// Upper half height b above the axis [m].
    pub upper_m: f64,
    /// Lower half height b' below the axis [m].
    pub lower_m: f64,
    /// Upper shape parameter, s = factor * s_e (1 = ellipse); absent: the
    /// value of the structure range or segment at the station.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub upper_shape_factor: Option<f64>,
    /// Lower shape parameter, s' = factor * s_e'; absent as
    /// `upper_shape_factor`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lower_shape_factor: Option<f64>,
    /// Source or remark.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub note: Option<String>,
}

/// A point of the fuselage side outline: with its own numbers (`upper_m`,
/// `lower_m`, shape factors; the width comes from `half_width`), or with a
/// named `cross_section` that gives all of them and the width.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FuselageHeightPoint {
    /// Fuselage station x [m].
    pub x_m: f64,
    /// z of the section axis [m] (global).
    pub axis_z_m: f64,
    /// Cross section of the station (`cross_sections`). Not together with
    /// `upper_m`, `lower_m`, a shape factor or a point of `half_width` at
    /// this x.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cross_section: Option<String>,
    /// Factor on the width of the cross section [-]; absent: 1. Only with
    /// `cross_section`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub width_scale: Option<f64>,
    /// Factor on both half heights of the cross section [-]; absent: 1. Only
    /// with `cross_section`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub height_scale: Option<f64>,
    /// Upper half height b above the axis [m] (RUMP b); required without
    /// `cross_section`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub upper_m: Option<f64>,
    /// Lower half height b' below the axis [m] (RUMP b'); required without
    /// `cross_section`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lower_m: Option<f64>,
    /// Upper shape parameter at this station, s = factor * s_e (1 =
    /// ellipse, larger: fuller corners); absent: the value of the structure
    /// range or segment. Linear between the stations of this table.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub upper_shape_factor: Option<f64>,
    /// Lower shape parameter at this station, s' = factor * s_e'; absent as
    /// `upper_shape_factor`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lower_shape_factor: Option<f64>,
}

/// A computed fuselage cross section of a segment (card RUMP).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FuselageStation {
    /// Fuselage station x [m] (also a cut position of the segment).
    pub x_m: f64,
    /// Additional torsion / shear-force printout (*T / *TN); absent:
    /// unchanged.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub torsion_detail: Option<bool>,
    /// Straight contour pieces (*Q).
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub straight_contour: bool,
    /// Number of contour points (*P); absent: 37.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub contour_points: Option<i64>,
}

/// A structural segment of the fuselage: one fuselage deck (RULA/RUMP).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FuselageSegment {
    /// Name used by the fuselage load cases (e.g. "rear").
    pub name: String,
    /// File name stem of the generated deck.
    pub deck_name: String,
    /// Forward end of the segment [m]: the half-width table of the deck
    /// covers [x_start, x_end].
    pub x_start_m: f64,
    /// Aft end of the segment [m].
    pub x_end_m: f64,
    /// Upper shape parameter s = factor * s_e, s_e = sqrt((a^2 + b^2)/2)
    /// (1 = ellipse).
    pub upper_shape_factor: f64,
    /// Lower shape parameter s' = factor * s_e'.
    pub lower_shape_factor: f64,
    /// Computed cross sections (cut positions), forward to aft.
    pub sections: Vec<FuselageStation>,
    /// Print the fuselage summaries after the last section.
    #[serde(default)]
    pub summary: bool,
    /// Cross-section steps of the input model: `shell`, `webs`,
    /// `partition` (materials come from the library).
    #[serde(default)]
    pub structure: Vec<Step>,
    /// Lay-up zones of the segment shells (from named stacks).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub layup_zones: Vec<LayupZone>,
    /// Set when the segment was derived from the fuselage `structure`
    /// (never read from or written to the project file).
    #[serde(skip)]
    pub derived: Option<DerivedSegment>,
}

/// Which cantilever of the fuselage a derived segment is.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CantileverEnd {
    /// Free at the nose (firewall), clamped at the forward spar frame.
    Forward,
    /// Free at the tail, clamped at the aft spar frame.
    Rear,
    /// Between the two spar frames: the fuselage on the wing
    /// carry-through, supported by the spar fittings.
    CarryThrough,
}

/// Origin of a segment derived from the fuselage `structure`.
#[derive(Clone, Debug, PartialEq)]
pub struct DerivedSegment {
    /// Index of the structure range (`structure.ranges[i]`) the segment
    /// takes its shells and lay-up zones from.
    pub range: usize,
    /// Forward or rear cantilever.
    pub end: CantileverEnd,
    /// Name of the spar-attachment frame the cantilever is clamped at.
    pub clamp_frame: String,
    /// Clamp station x [m] (always a computed section).
    pub clamp_x_m: f64,
}

impl FuselageSegment {
    /// Project-file path of the input the segment comes from: the manual
    /// segment `index`, or the structure range it was derived from.
    pub fn input_path(&self, index: usize) -> String {
        match &self.derived {
            Some(d) => format!("components.fuselage.structure.ranges[{}]", d.range),
            None => format!("components.fuselage.segments[{index}]"),
        }
    }

    /// Does the segment carry the forward-fuselage cases (engine, nose
    /// gear)? Derived segments know their end; a manual segment is forward
    /// when its centre lies ahead of the wing root leading edge.
    pub fn is_forward(&self, wing_root_leading_edge_x_m: f64) -> bool {
        match &self.derived {
            Some(d) => d.end == CantileverEnd::Forward,
            None => 0.5 * (self.x_start_m + self.x_end_m) < wing_root_leading_edge_x_m,
        }
    }

    /// Clamp station x [m]: the spar frame of a derived segment; of a
    /// manual segment its end on the clamp side (`x_end_m` forward,
    /// `x_start_m` rear).
    pub fn clamp_x_m(&self, forward: bool) -> f64 {
        match &self.derived {
            Some(d) => d.clamp_x_m,
            None if forward => self.x_end_m,
            None => self.x_start_m,
        }
    }
}

/// An x range of the fuselage structure: the shells and lay-up zones of
/// the derived segment lying in it (same format as a manual segment).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FuselageStructureRange {
    /// Forward end of the range [m].
    pub x_start_m: f64,
    /// Aft end of the range [m].
    pub x_end_m: f64,
    /// Upper shape parameter s = factor * s_e (1 = ellipse).
    pub upper_shape_factor: f64,
    /// Lower shape parameter s' = factor * s_e'.
    pub lower_shape_factor: f64,
    /// Longerons at the top and the bottom centre (shell 2) in the skin
    /// (shell 1); no webs.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub longerons: Option<LongeronWidths>,
    /// Cross-section steps: `shell`, `webs`, `partition` (the last two not
    /// together with `longerons`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub structure: Vec<Step>,
    /// Lay-up zones of the shells (from named stacks).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub layup_zones: Vec<LayupZone>,
}

/// Widths of the fuselage longerons along the contour's width; 0: none.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LongeronWidths {
    /// Top [cm].
    pub upper_cm: f64,
    /// Bottom [cm].
    pub lower_cm: f64,
}

/// The fuselage structure over its whole length. The two cantilever
/// segments (forward: free at the firewall, clamped at the forward spar
/// frame; rear: clamped at the aft spar frame, free at the tail) are
/// derived from it and the `spar_attachment` frames (docs/PROJECT.md).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FuselageStructure {
    /// Largest distance between generated cross sections [m]; absent:
    /// 0.5 m.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub section_spacing_m: Option<f64>,
    /// Additional cross sections (and print options of generated ones at
    /// the same station), forward to aft.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub sections: Vec<FuselageStation>,
    /// File name stem of the decks: rear `<stem>`, forward `<stem>_VORN`;
    /// absent: `<wing deck>_RUMPF`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub deck_name_stem: Option<String>,
    /// Structure ranges, forward to aft; each derived segment lies in one.
    pub ranges: Vec<FuselageStructureRange>,
}

/// Are the segments all derived (then they are not written)?
fn segments_derived(segments: &[FuselageSegment]) -> bool {
    !segments.is_empty() && segments.iter().all(|s| s.derived.is_some())
}

/// Fuselage: outline in global axes and structural segments.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Fuselage {
    /// Half width a(x) from nose to tail (top view; RULA a(x)). Stations of
    /// `height` with a `cross_section` add their width to this table.
    pub half_width: Vec<HalfWidthPoint>,
    /// Side outline: axis z and half heights b, b' over x (RUMP b, b').
    pub height: Vec<FuselageHeightPoint>,
    /// Named cross sections for the stations of `height`; optional.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cross_sections: Vec<FuselageCrossSection>,
    /// Structural segments (one deck each), entered by hand; absent with
    /// `structure`: derived from it (and then not written back).
    #[serde(default, skip_serializing_if = "segments_derived")]
    pub segments: Vec<FuselageSegment>,
    /// Structure over the whole length (alternative to `segments`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub structure: Option<FuselageStructure>,
    /// Frames and bulkheads (fuselage stations); optional. They bound the
    /// shell panels and are the load introduction points.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub frames: Vec<Frame>,
    /// Cutouts of the shell (canopy); optional. The derived sections in a
    /// cutout are open above its sill.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub cutouts: Vec<FuselageCutout>,
    /// Posts between the side openings; absent: the strips between them
    /// transfer nothing from the roof to the lower shell.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub window_posts: Option<WindowPosts>,
    /// Engine compartment (x range without derived fuselage structure);
    /// absent: from the firewall to the fuselage end on the side of the
    /// engine (CG of the mass `load_cases.regulation.engine.mass` ahead of
    /// or aft of the firewall; without it: ahead, a tractor).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub engine_compartment: Option<EngineCompartment>,
    /// Cabin pressure between two pressure bulkheads; absent: the cabin is
    /// not pressurized.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pressurization: Option<Pressurization>,
}

/// Cabin pressure (docs/PROJECT.md "Cabin pressure"): superposed on every
/// load case, and as a case of its own without other loads.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Pressurization {
    /// Largest differential pressure, at the setting of the relief valve
    /// [kPa].
    pub max_differential_kpa: f64,
    /// Forward pressure bulkhead.
    pub forward_bulkhead: PressureBulkhead,
    /// Aft pressure bulkhead.
    pub aft_bulkhead: PressureBulkhead,
    /// Factor on the differential pressure in the pressure-only case, as
    /// LIMIT load; absent: [`DEFAULT_PRESSURE_ONLY_FACTOR`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pressure_only_factor: Option<f64>,
    /// Source of the values.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
}

/// A pressure bulkhead.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PressureBulkhead {
    /// Name of its frame (`components.fuselage.frames`).
    pub frame: String,
    /// Lay-up stack; absent: the bulkhead itself is not checked.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stack: Option<String>,
    /// Radius of a domed (spherical) bulkhead [m]; absent: flat.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dome_radius_m: Option<f64>,
}

/// Factor on the relief-valve pressure when the pressure acts alone
/// (14 CFR 23.365(d)), as LIMIT load; times the safety factor 1.5 the
/// shell is checked for twice the differential pressure.
pub const DEFAULT_PRESSURE_ONLY_FACTOR: f64 = 1.33;

impl Pressurization {
    /// Factor of the pressure-only case (input or default).
    pub fn only_factor(&self) -> f64 {
        self.pressure_only_factor
            .unwrap_or(DEFAULT_PRESSURE_ONLY_FACTOR)
    }

    /// The bulkheads, forward and aft.
    pub fn bulkheads(&self) -> [&PressureBulkhead; 2] {
        [&self.forward_bulkhead, &self.aft_bulkhead]
    }

    /// The bulkheads, forward and aft, to change them.
    pub fn bulkheads_mut(&mut self) -> [&mut PressureBulkhead; 2] {
        [&mut self.forward_bulkhead, &mut self.aft_bulkhead]
    }
}

/// Engine compartment of the fuselage: the x range that carries no
/// distributed fuselage structure (engine mount, cowling and accessories
/// are in the engine group). It must reach one end of the outline (nose
/// of a tractor, tail of a pusher).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct EngineCompartment {
    /// Start x [m].
    pub x_start_m: f64,
    /// End x [m].
    pub x_end_m: f64,
}

/// Purpose of a fuselage frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum FramePurpose {
    /// Firewall (engine mount attachment).
    Firewall,
    /// Engine mount attachment (without a firewall).
    EngineMount,
    /// Wing spar attachment.
    SparAttachment,
    /// Landing-gear attachment.
    Gear,
    /// Tail (stabilizer / fin) attachment.
    TailAttachment,
    /// Other frame or bulkhead (seat, stiffening).
    Other,
}

impl FramePurpose {
    /// German label (GUI, listing).
    pub fn label(self) -> &'static str {
        match self {
            FramePurpose::Firewall => "Brandschott",
            FramePurpose::EngineMount => "Motorträger",
            FramePurpose::SparAttachment => "Holmanschluss",
            FramePurpose::Gear => "Fahrwerk",
            FramePurpose::TailAttachment => "Leitwerksanschluss",
            FramePurpose::Other => "Spant",
        }
    }
}

/// A fuselage frame (bulkhead).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Frame {
    /// Name (unique).
    pub name: String,
    /// Fuselage station x [m].
    pub x_m: f64,
    /// What the frame carries.
    pub purpose: FramePurpose,
    /// Named points whose loads this frame introduces although they lie
    /// off its station (e.g. the nose-wheel contact point of a gear leg
    /// mounted on the firewall).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub carries: Vec<String>,
    /// Label in the drawings; absent: the name.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// The frame bounds the bays of a canopy cutout (it guides the side
    /// walls, docs/PROJECT.md "Torsion in the cutout bay"); absent:
    /// [`DEFAULT_FRAME_BOUNDS_CUTOUT_BAYS`]. false: the walls pass it (a
    /// partial frame under the opening).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bounds_cutout_bays: Option<bool>,
    /// Name of a cross-section in `laminates.profiles` with `width_m` and
    /// `stack`: the ring gets a mass of its own and a check of its bending
    /// stiffness (docs/PROJECT.md "Frame profiles"); absent: neither.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub profile_name: Option<String>,
}

/// Whether a frame bounds cutout bays when `bounds_cutout_bays` is
/// absent: yes (every frame, the spar-attachment frames included, is
/// rigid in its plane and guides the side walls); generic.
pub const DEFAULT_FRAME_BOUNDS_CUTOUT_BAYS: bool = true;

impl Frame {
    /// Whether the frame bounds cutout bays (input or default).
    pub fn bounds_cutout_bays(&self) -> bool {
        self.bounds_cutout_bays
            .unwrap_or(DEFAULT_FRAME_BOUNDS_CUTOUT_BAYS)
    }
}
