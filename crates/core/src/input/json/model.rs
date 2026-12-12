//! Types of the JSON input document (serde + JSON Schema).
//!
//! The document is an ordered list of steps. Order is semantic: the
//! program processes the steps one after the other as a state machine
//! (a planform resets the alpha distributions and the cross-section
//! tables, a mass case defines the output stations, load cases use the
//! state set before them, ...). Every step has typed content in domain
//! terms; units are part of the field names (`_m`, `_kg`, `_kmh`, `_deg`,
//! `_pct`, ...). See docs/JSON_INPUT.md.
//!
//! Two optional fields are common to all steps:
//! * `comment`: comment lines written before the card,
//! * `dat_lines`: the verbatim card lines of the converted `.dat` deck (a
//!   formatting hint only: the `.dat` writer uses them if they still encode
//!   exactly the typed values, otherwise it writes the card canonically).

use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// Value of `format` (identifies an input document).
pub const FORMAT_NAME: &str = "mulabit-input";

/// Version of the input format (semantic versioning).
pub const SCHEMA_VERSION: &str = "1.0.0";

/// MULABIT input document: the card deck of one run as an ordered list of
/// steps in domain terms. Equivalent to the `.dat` card deck (`mulabit
/// convert` converts in both directions). All loads are LIMIT loads.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
#[schemars(title = "MULABIT input")]
pub struct InputDocument {
    /// Always "mulabit-input".
    pub format: String,
    /// Version of this input format (semantic versioning), currently "1.0.0".
    pub schema_version: String,
    /// Character set of the `.dat` deck written from this document (titles
    /// and comments are stored as Unicode here).
    #[serde(default)]
    pub encoding: Encoding,
    /// Line ending of the `.dat` deck written from this document.
    #[serde(default)]
    pub line_ending: LineEnding,
    /// The steps in processing order.
    pub steps: Vec<Step>,
    /// Lines after the last step (after the end card): written verbatim,
    /// not read by the program.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub trailing_lines: Vec<String>,
}

/// Character set of the `.dat` deck.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Encoding {
    /// DOS code page 850 (original format).
    #[default]
    Cp850,
    /// UTF-8.
    #[serde(rename = "utf-8")]
    Utf8,
}

/// Line ending of the `.dat` deck.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum LineEnding {
    /// CR LF (DOS, original format).
    #[default]
    Crlf,
    /// LF.
    Lf,
}

/// Defines a step struct with the common fields `comment` (first) and
/// `dat_lines` (last).
macro_rules! step_struct {
    (
        $(#[$meta:meta])*
        $name:ident { $( $(#[$field_meta:meta])* $field:ident : $type:ty ),* $(,)? }
    ) => {
        $(#[$meta])*
        #[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
        #[serde(deny_unknown_fields)]
        pub struct $name {
            /// Comment lines written before the card. A line starting with
            /// "C" is written as is, an empty string is a blank line, any
            /// other text gets the prefix "C ".
            #[serde(default, skip_serializing_if = "Vec::is_empty")]
            pub comment: Vec<String>,
            $( $(#[$field_meta])* pub $field: $type, )*
            /// Verbatim `.dat` lines of this card (formatting hint from a
            /// conversion). Used by the `.dat` writer only if they encode
            /// exactly the values of this step; otherwise the card is
            /// written canonically. Remove or ignore when editing.
            #[serde(default, skip_serializing_if = "Option::is_none")]
            pub dat_lines: Option<Vec<String>>,
        }
    };
}

/// One step of the run (one card of the `.dat` deck), tagged by `type`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Step {
    /// Wing planform (card UMR): resets load-case numbering, alpha
    /// distributions, cross-section tables, fuselage and envelope state.
    Planform(Planform),
    /// Planform change (card UMRA): like `planform`, but load-case and
    /// layer numbering continue (no reset of the cross-section tables).
    PlanformChange(Planform),
    /// Alpha distribution (cards ALS / ALA): twist, flap or aileron.
    AlphaDistribution(AlphaDistribution),
    /// Multhopp lifting-line solution (card MLTH) for all distributions
    /// defined so far.
    Multhopp(Multhopp),
    /// Alpha deviations (card ABW), used by the next `multhopp` step.
    AlphaDeviation(AlphaDeviation),
    /// Mass case (card LADA): masses, output stations, shear-centre line,
    /// tail data; the first one after a planform computes the
    /// neutral-point case.
    MassCase(MassCase),
    /// Ballast distribution (card BALL).
    Ballast(Ballast),
    /// Load case (card LAST), computed immediately.
    LoadCase(LoadCase),
    /// Point load (card PKTL, extension of the original card format) of
    /// the next `load_case`.
    PointLoad(PointLoad),
    /// Load-case collective (card LAKO) for the next `regulation_envelope`.
    LoadCaseCollective(LoadCaseCollective),
    /// Regulation envelope V-n (card LFS): computes all load cases of the
    /// collective.
    RegulationEnvelope(RegulationEnvelope),
    /// Longitudinal stability (card LSTB): neutral point and elevator
    /// deflections of the load cases with n = 1.
    LongitudinalStability(LongitudinalStability),
    /// Airfoil contour (card PROF) for the cross sections.
    Profile(Profile),
    /// Material / laminate properties (card SCHI).
    Material(Material),
    /// Spanwise linear distributions (card LIVT), e.g. layer thicknesses
    /// referenced by shells.
    LinearDistributions(LinearDistributions),
    /// Shell layup (card SCHA).
    Shell(Shell),
    /// Webs (card STEG).
    Webs(Webs),
    /// Partition of the contour into shell sections (card EINT).
    Partition(Partition),
    /// Wing cross sections to compute (card STRT).
    WingSections(WingSections),
    /// Bending and torsion deflection (card BIEG).
    Deflection(Deflection),
    /// Fuselage load case (card RULA).
    FuselageLoadCase(FuselageLoadCase),
    /// Fuselage point load (card RUPL, extension of the original card
    /// format) of the next `fuselage_load_case`.
    FuselagePointLoad(FuselagePointLoad),
    /// Fuselage cross section (card RUMP).
    FuselageSection(FuselageSection),
    /// End of the run (card ENDE).
    End(End),
    /// Lines passed verbatim (unknown cards, cards the converter cannot
    /// represent, cards rejected by the program).
    Raw(Raw),
}

/// A point of the chord distribution.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ChordPoint {
    /// Span station y [m].
    pub y_m: f64,
    /// Chord c(y) [m].
    pub chord_m: f64,
}

/// A point of the leading-edge line.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LeadingEdgePoint {
    /// Span station y [m].
    pub y_m: f64,
    /// Leading edge x(y) [m].
    pub x_m: f64,
}

/// A point of a spanwise position line (shear centre, ballast centre).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct PositionPoint {
    /// Span station y [m].
    pub y_m: f64,
    /// Chordwise position x(y) [m].
    pub x_m: f64,
}

/// A point of an alpha distribution polygon.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct AlphaPoint {
    /// Span station y [m].
    pub y_m: f64,
    /// Angle of attack change [deg].
    pub alpha_deg: f64,
}

/// A point of a spanwise table; the meaning of `value` is given by the
/// field holding the table.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct SpanValue {
    /// Span station y [m].
    pub y_m: f64,
    /// Value at y (unit see the containing field).
    pub value: f64,
}

step_struct! {
    /// Wing planform (UMR / UMRA).
    Planform {
        /// Wing title (card columns 5-20, at most 16 characters).
        title: String,
        /// Planform geometry. Absent: the card has no data (column 21
        /// blank) and only sets the title and restarts the neutral-point
        /// case.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        geometry: Option<WingGeometry>,
    }
}

/// Planform geometry of a `planform` step.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct WingGeometry {
    /// Chord distribution c(y) from the root to the tip (b/2 = last y).
    pub chord: Vec<ChordPoint>,
    /// Length of the elliptic tip [m] (extra word of the chord set).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tip_ellipse_length_m: Option<f64>,
    /// Leading edge x_LE(y).
    #[serde(default)]
    pub leading_edge: Vec<LeadingEdgePoint>,
    /// Leading-edge offset at the end of the elliptic tip [m] (extra word
    /// of the leading-edge set, cross-section part only).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tip_ellipse_leading_edge_offset_m: Option<f64>,
    /// Zero-lift pitching moment coefficient c_m of the profile about its
    /// neutral point, nose-up positive, referred to the chord squared (the
    /// full coefficient, despite the name of the field); a number (constant)
    /// or a table over y. Absent: 0.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub profile_cm_half: Option<CmHalf>,
}

/// Profile pitching moment coefficient: constant or table over y.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(untagged)]
pub enum CmHalf {
    /// Constant over the span.
    Constant(f64),
    /// Table over y (`value` = c_m), at least 2 points.
    Table(Vec<SpanValue>),
}

/// Symmetry of an alpha distribution.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Symmetry {
    /// Symmetric (card ALS): twist, flaps.
    Symmetric,
    /// Antisymmetric (card ALA): ailerons. The first antisymmetric
    /// distribution is preceded by the stationary roll distribution, which
    /// the program creates itself (it takes the next distribution number).
    Antisymmetric,
}

step_struct! {
    /// Alpha distribution (ALS / ALA). Distributions are numbered from 2
    /// (1 = the base distribution) in step order since the last planform.
    AlphaDistribution {
        /// Symmetric (ALS) or antisymmetric (ALA). Symmetric distributions
        /// must precede the antisymmetric ones.
        symmetry: Symmetry,
        /// Corner points of the alpha polygon (constant beyond the ends; a
        /// jump is given by two points with the same y), at most 15.
        points: Vec<AlphaPoint>,
        /// Flap moment term -(dc_m/dalpha) per degree [1/deg] (extra word).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        flap_cm_slope_per_deg: Option<f64>,
    }
}

step_struct! {
    /// Multhopp settings (MLTH).
    Multhopp {
        /// Half the profile lift slope c = dc_a/dalpha / 2 [1/rad]; absent
        /// or 0: pi.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        half_lift_slope_per_rad: Option<f64>,
        /// Profile neutral point xi_NP [fraction of chord]; absent: the
        /// configured default (`neutral_point_chord_fraction`).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        neutral_point_chord_fraction: Option<f64>,
        /// Sweep angle [deg] (card column 21); absent: 0.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        sweep_deg: Option<f64>,
    }
}

step_struct! {
    /// Alpha deviations (ABW), applied by the next Multhopp solution.
    AlphaDeviation {
        /// Relative deviation of the base distribution over y (alpha := alpha
        /// (1 - value)); empty: no deviations.
        base_distribution_factor: Vec<SpanValue>,
        /// Deviation of distribution 2 over y (value in degrees, subtracted).
        #[serde(default)]
        distribution_2_deg: Vec<SpanValue>,
    }
}

/// Output-station spacing: from `y_m` on in steps of `step_m` up to the
/// next pair (the last pair up to the tip).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct StationSpacing {
    /// First station of the range [m].
    pub y_m: f64,
    /// Station step [m].
    pub step_m: f64,
}

/// Tail data of a mass case (LADA set 3).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct TailData {
    /// x offset of the aircraft centre of gravity behind the shear centre
    /// at the root [m] (DXSP).
    pub cg_offset_m: f64,
    /// Tail lever arm L_H [m] (DLH).
    pub tail_arm_m: f64,
    /// Zero-lift pitching moment coefficient of the tail-off aircraft (CMNL).
    pub tail_cm0: f64,
    /// Mean tail chord [m] (TLTW).
    pub tail_chord_m: f64,
    /// Tail area [m^2] (FLTW).
    pub tail_area_m2: f64,
    /// Neutral-point shift due to the fuselage [m] (DXNR).
    pub fuselage_neutral_point_shift_m: f64,
    /// Zero-lift angle wing minus tail Delta alpha_H [deg] (used by the
    /// longitudinal stability); absent: not given.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub delta_alpha_h_deg: Option<f64>,
}

step_struct! {
    /// Mass case (LADA). The first mass case after a planform defines the
    /// output stations and the shear-centre line and computes the
    /// neutral-point case; later ones only change masses and tail data.
    MassCase {
        /// Total mass G_ges [kg].
        total_mass_kg: f64,
        /// Non-lifting mass G_ntr [kg] (fuselage, payload, ...).
        non_lifting_mass_kg: f64,
        /// Output stations as (y, step) ranges.
        #[serde(default)]
        stations: Vec<StationSpacing>,
        /// Shear-centre line x(y) (elastic axis), at least 2 points for the
        /// first mass case.
        #[serde(default)]
        shear_center: Vec<PositionPoint>,
        /// Tail data; absent: unchanged (first mass case: zero).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tail: Option<TailData>,
        /// Load-case summary rows instead of the full load-case printout
        /// (option *S / *SN); absent: unchanged.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        summary: Option<bool>,
    }
}

step_struct! {
    /// Ballast distribution (BALL), e.g. fuel; added by load cases with a
    /// ballast marker.
    Ballast {
        /// Ballast mass per length over y [kg/m] (`value`).
        mass_per_length_kg_per_m: Vec<SpanValue>,
        /// Ballast centre of gravity x(y); empty: none.
        #[serde(default)]
        center_of_gravity: Vec<PositionPoint>,
    }
}

step_struct! {
    /// Load case (LAST): superposition of the base distribution and the
    /// listed alpha distributions at limit load factor n and speed V.
    LoadCase {
        /// Load-case title (card columns 5-30, at most 26 characters).
        title: String,
        /// Limit load factor n (total).
        load_factor: f64,
        /// Equivalent air speed [km/h].
        speed_kmh: f64,
        /// Numbers of the alpha distributions superposed (2, 3, ...).
        #[serde(default)]
        distributions: Vec<i64>,
        /// Ballast marker (0: without ballast, 1: with ballast).
        #[serde(default)]
        ballast_marker: i64,
        /// Tail correction (n = total load factor, wing load corrected by
        /// the tail load).
        #[serde(default)]
        tail_correction: bool,
    }
}

step_struct! {
    /// Point load (PKTL): an extension of the original card format (the
    /// original program has no point loads). It belongs to the next
    /// `load_case` step; several add up. Q jumps by the force at `y_m`, MB
    /// has a kink there, MD jumps by the force times its lever about the
    /// reference axis plus the concentrated moments. LIMIT load, deck
    /// axes (x aft, z normal to the deck plane, positive like the lift).
    PointLoad {
        /// Span station [m] (0 .. half span).
        y_m: f64,
        /// Force normal to the deck plane [N], positive like the lift.
        force_n: f64,
        /// Chordwise application point x [m] (axes of the shear-centre
        /// line of the mass case); absent: on the reference axis.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        x_m: Option<f64>,
        /// Concentrated moment about the y axis [N m], sign of MD (nose
        /// up positive); needs `x_m` (values are positional).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        torsion_moment_n_m: Option<f64>,
        /// Concentrated moment about the x axis [N m], sign of MB (as the
        /// moment of an upward force outboard of the cut); needs `x_m` and
        /// `torsion_moment_n_m`.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        bending_moment_n_m: Option<f64>,
    }
}

/// Own load-factor tables of a collective (end mark 999).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct LoadFactorTables {
    /// Table T (utility), load factors in table order.
    pub utility: Vec<f64>,
    /// Table T2 (acrobatic); absent: unchanged.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub acrobatic: Option<Vec<f64>>,
}

step_struct! {
    /// Load-case collective (LAKO): list of load-case codes run by the next
    /// regulation envelope.
    LoadCaseCollective {
        /// Load-case codes (see the manual / docs/CARDS.md); the last code
        /// must be < 997.
        codes: Vec<i64>,
        /// End mark: 998 = LFSM presets, 997 = FAR presets, 999 = own
        /// load-factor tables follow.
        end_mark: i64,
        /// Own load-factor tables (only with end mark 999).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tables: Option<LoadFactorTables>,
        /// Title text line following the card (columns 1-80).
        #[serde(default)]
        text: String,
    }
}

step_struct! {
    /// Regulation envelope V-n (LFS) and run of the collective.
    RegulationEnvelope {
        /// Maximum lift coefficient c_a,max.
        ca_max: f64,
        /// Minimum drag coefficient c_w,min (for V_D).
        cw_min: f64,
        /// Speed V1 [km/h] (meaning per regulation).
        v1_kmh: f64,
        /// Speed V2 [km/h] (meaning per regulation).
        v2_kmh: f64,
        /// Speed V3 [km/h] (meaning per regulation).
        v3_kmh: f64,
        /// Acrobatic category (table T2) instead of utility (table T).
        acrobatic: bool,
        /// Ballast marker (> 0: with ballast).
        ballast_marker: i64,
        /// Maximum lift coefficient with flaps; absent: 0.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        flap_ca_max: Option<f64>,
    }
}

step_struct! {
    /// Longitudinal stability (LSTB). Absent values keep the previous ones;
    /// a value can only be given if all values before it are given (except
    /// `tail_area_m2`).
    LongitudinalStability {
        /// Horizontal tail area F_H [m^2]; absent: from the mass case.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tail_area_m2: Option<f64>,
        /// Elevator chord ratio [% of tail chord].
        #[serde(default, skip_serializing_if = "Option::is_none")]
        elevator_chord_pct: Option<f64>,
        /// Tail aspect ratio Lambda_H.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tail_aspect_ratio: Option<f64>,
        /// Zero-lift angle wing minus tail Delta alpha_H [deg].
        #[serde(default, skip_serializing_if = "Option::is_none")]
        delta_alpha_h_deg: Option<f64>,
        /// Downwash factor beta_L.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        downwash_factor: Option<f64>,
        /// Height of the tail above the wing z_L [m]; absent on a card with
        /// values: 0.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tail_height_m: Option<f64>,
    }
}

/// How the contour normal angles of a profile are obtained.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum NormalAngles {
    /// Computed from the points (format 2: x, y per point).
    Computed,
    /// Given per point (format 3: x, y, normal angle; first x = 100).
    Given,
}

/// A contour point of a profile.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ProfilePoint {
    /// x [% of chord].
    pub x_pct: f64,
    /// y [% of chord].
    pub y_pct: f64,
    /// Contour normal angle [rad] (only with `normal_angles` = "given").
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub normal_angle_rad: Option<f64>,
}

step_struct! {
    /// Airfoil contour (PROF) in fixed-format lines.
    Profile {
        /// Profile name (text of the card line after "PROF ").
        name: String,
        /// Label in columns 1-6 of every point line.
        line_label: String,
        /// Profile number (columns 7-8 of the first point line, -9..99);
        /// -1 is customary with computed normal angles.
        number: i64,
        /// Normal angles computed from the points or given per point.
        normal_angles: NormalAngles,
        /// Contour points from the trailing edge over the upper side to the
        /// nose and back; the last point equals the first (closes the
        /// contour, ends the card).
        points: Vec<ProfilePoint>,
    }
}

step_struct! {
    /// Material / laminate (SCHI). Materials are numbered 1, 2, ... in step
    /// order since the last planform (or `restart_numbering`). Stress-like
    /// values are in force unit per cm^2: N/cm^2 if the first material has
    /// `forces_in_newton`, else kgf/cm^2.
    Material {
        /// Name (card columns 6-40, at most 35 characters; not used).
        name: String,
        /// Restart the material numbering at 1 ("1" in column 5).
        #[serde(default)]
        restart_numbering: bool,
        /// Spanwise Young's modulus [force unit/cm^2]; the first material's
        /// value is the reference modulus of the printed bending stresses.
        e_spanwise_per_cm2: f64,
        /// Chordwise Young's modulus [force unit/cm^2].
        e_chordwise_per_cm2: f64,
        /// Shear modulus [force unit/cm^2].
        shear_modulus_per_cm2: f64,
        /// Density [g/cm^3].
        density_g_per_cm3: f64,
        /// Allowable normal stress (design value without safety factor)
        /// [force unit/cm^2].
        #[serde(default, skip_serializing_if = "Option::is_none")]
        sigma_allowable_per_cm2: Option<f64>,
        /// Allowable shear stress [force unit/cm^2]; given together with
        /// `sigma_allowable_per_cm2`.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tau_allowable_per_cm2: Option<f64>,
        /// Forces in newton ("N" after the values); effective on the first
        /// material only.
        #[serde(default)]
        forces_in_newton: bool,
    }
}

step_struct! {
    /// Spanwise linear distributions (LIVT). Distributions are numbered 1,
    /// 2, ... over all steps since the last planform; a shell layer refers
    /// to one by number (`thickness_distribution`).
    LinearDistributions {
        /// One table per distribution (value e.g. a thickness [mm]).
        distributions: Vec<Vec<SpanValue>>,
    }
}

/// A layer of a shell.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Layer {
    /// Material number (`material` steps).
    pub material: i64,
    /// Constant thickness [mm]; or give `thickness_distribution`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thickness_mm: Option<f64>,
    /// Number of the linear distribution giving the thickness [mm] over y.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thickness_distribution: Option<i64>,
}

step_struct! {
    /// Shell layup (SCHA).
    Shell {
        /// Shell number (>= 1; 0 clears all shell layups).
        number: i64,
        /// Layers from outside to inside.
        layers: Vec<Layer>,
    }
}

/// A web.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct Web {
    /// Web number (>= 1).
    pub number: i64,
    /// Shell number of the web layup.
    pub shell: i64,
    /// Upper end: chordwise position [% of chord].
    pub upper_chord_pct: f64,
    /// Upper end: additional offset [cm].
    pub upper_offset_cm: f64,
    /// Lower end: chordwise position [% of chord].
    pub lower_chord_pct: f64,
    /// Lower end: additional offset [cm].
    pub lower_offset_cm: f64,
    /// Last web: sets the number of webs to `number` (written negative).
    #[serde(default)]
    pub last: bool,
}

step_struct! {
    /// Webs (STEG).
    Webs {
        /// Webs of this card.
        #[serde(default)]
        webs: Vec<Web>,
        /// A final web number 0: sets the number of webs to 0 (a contour
        /// without webs) and ends the card.
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        zero_web_count: bool,
    }
}

/// A section of the contour partition.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct ContourSection {
    /// Section number (1..20), counted from the trailing edge, upper side.
    pub number: i64,
    /// Shell number of the section.
    pub shell: i64,
    /// Search mode of the end point: 1 upper side, 2 lower side, 3 leading
    /// edge.
    pub search_mode: i64,
    /// End point: chordwise position [% of chord].
    pub chord_pct: f64,
    /// End point: additional offset [cm].
    pub offset_cm: f64,
}

step_struct! {
    /// Partition of the contour into shell sections (EINT).
    Partition {
        /// Sections of this card.
        sections: Vec<ContourSection>,
    }
}

step_struct! {
    /// Wing cross sections (STRT): computed at the next smaller output
    /// station of each given span position.
    WingSections {
        /// Span positions [m].
        stations_m: Vec<f64>,
        /// Print the summaries (OLD SUMMARY, CROSS SECTION SUMMARY, TOTAL
        /// MASS) after the sections (last value written negative).
        #[serde(default)]
        summary: bool,
        /// Straight contour pieces (option *Q).
        #[serde(default)]
        straight_contour: bool,
        /// Additional torsion / shear-force printout (option *T / *TN);
        /// absent: unchanged.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        torsion_detail: Option<bool>,
    }
}

step_struct! {
    /// Bending and torsion deflection (BIEG).
    Deflection {
        /// Load cases; empty: all design load cases.
        #[serde(default)]
        load_cases: Vec<u64>,
    }
}

/// A point of the fuselage width a(x).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct HalfWidthPoint {
    /// Fuselage station x [m].
    pub x_m: f64,
    /// Half fuselage width a(x) [m].
    pub half_width_m: f64,
}

/// Fuselage geometry of the first fuselage load case.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct FuselageGeometry {
    /// Half fuselage width a(x) (planform of the fuselage cross sections).
    pub half_width: Vec<HalfWidthPoint>,
    /// Cut positions x_i [m]; absent: the stations of `half_width`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cut_positions_m: Option<Vec<f64>>,
    /// Forces in newton (" N" after the values), else kgf.
    #[serde(default)]
    pub forces_in_newton: bool,
}

step_struct! {
    /// Fuselage load case (RULA): a vertical and a horizontal load case.
    /// Forces in N or kgf (see `geometry.forces_in_newton` of the first
    /// fuselage load case), moments in force unit times m.
    FuselageLoadCase {
        /// Title (card columns 6-40, at most 35 characters).
        title: String,
        /// Vertical force F_V [force unit].
        vertical_force: f64,
        /// Horizontal force F_H [force unit].
        horizontal_force: f64,
        /// Torsion moment M_D [force unit m].
        torsion_moment: f64,
        /// Load point of F_V [m].
        vertical_force_x_m: f64,
        /// Load point of F_H [m]; absent: that of F_V.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        horizontal_force_x_m: Option<f64>,
        /// Fuselage geometry: required on the first fuselage load case after
        /// a planform or a `wing_sections` step, not allowed on the others.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        geometry: Option<FuselageGeometry>,
    }
}

step_struct! {
    /// Fuselage point load (RUPL): an extension of the original card
    /// format (the original program has only the RULA resultant). It
    /// belongs to the next `fuselage_load_case` step; several add up. The
    /// load acts on every cut between `x_m` and `clamp_x_m` (both
    /// inclusive), i.e. on the cuts it lies on the free side of, with the
    /// moment rule of the RULA resultant. LIMIT load, always in newton.
    FuselagePointLoad {
        /// Fuselage station of the load [m].
        x_m: f64,
        /// Vertical force [N], up positive (as F_V; vertical load case).
        vertical_force_n: f64,
        /// Horizontal force [N] (as F_H; horizontal load case).
        horizontal_force_n: f64,
        /// Torsion moment [N m] (as M_D; horizontal load case).
        torsion_moment_n_m: f64,
        /// Clamp side of the cantilever [m]: any station on the clamp side
        /// of the cuts, e.g. the clamp section.
        clamp_x_m: f64,
    }
}

step_struct! {
    /// Fuselage cross section (RUMP) at the next smaller cut position.
    FuselageSection {
        /// Fuselage station x_R [m].
        x_m: f64,
        /// Half width a [m] (not used: a(x) comes from the fuselage geometry).
        half_width_m: f64,
        /// Upper half height b [m].
        upper_height_m: f64,
        /// Upper shape parameter s [m].
        upper_shape_m: f64,
        /// Lower half height b' [m].
        lower_height_m: f64,
        /// Lower shape parameter s' [m] (>= 0).
        lower_shape_m: f64,
        /// Print the fuselage summaries after this section (s' written
        /// negative).
        #[serde(default)]
        summary: bool,
        /// Straight contour pieces (option *Q).
        #[serde(default)]
        straight_contour: bool,
        /// Additional torsion / shear-force printout (option *T / *TN);
        /// absent: unchanged.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        torsion_detail: Option<bool>,
        /// Number of contour points (option *P, 3rd word); absent: 37.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        contour_points: Option<i64>,
        /// Floor depth below the axis [m] (7th word, extension of the
        /// card format): the contour below it becomes a straight floor
        /// (wing-box upper surface); absent: the full contour.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        floor_depth_m: Option<f64>,
        /// Cutout bay: x of the section minus x of the bay middle [m]
        /// (8th word, extension; with `cutout_bay_length_m`): the torsion
        /// of the open section is carried by the side-wall couple between
        /// the frames bounding the bay.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        cutout_bay_arm_m: Option<f64>,
        /// Cutout bay length between the bounding frames [m] (9th word).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        cutout_bay_length_m: Option<f64>,
        /// Window row (10th to 15th word, extension; with
        /// `cutout_bay_length_m`): the side openings leave a lower shell
        /// and a roof, joined by posts (docs/PROJECT.md "Side openings with
        /// a carrying roof").
        #[serde(default, skip_serializing_if = "Option::is_none")]
        window_bay: Option<WindowBayInput>,
    }
}

step_struct! {
    /// End of the run (ENDE).
    End {
        /// Echo of the input at the end of the listing (option *P / *PN);
        /// absent: on.
        #[serde(default, skip_serializing_if = "Option::is_none")]
        echo_input: Option<bool>,
    }
}

step_struct! {
    /// Verbatim lines.
    Raw {
        /// Why the converter kept these lines verbatim (informative).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        reason: Option<String>,
        /// The lines, written as they are.
        lines: Vec<String>,
    }
}

impl Step {
    /// Comment lines before the step.
    pub fn comment(&self) -> &Vec<String> {
        self.common().0
    }

    /// Mutable access to the comment lines.
    pub fn comment_mut(&mut self) -> &mut Vec<String> {
        self.common_mut().0
    }

    /// Verbatim `.dat` lines (formatting hint).
    pub fn dat_lines(&self) -> Option<&Vec<String>> {
        self.common().1.as_ref()
    }

    /// Mutable access to the verbatim `.dat` lines.
    pub fn dat_lines_mut(&mut self) -> &mut Option<Vec<String>> {
        self.common_mut().1
    }

    fn common(&self) -> (&Vec<String>, &Option<Vec<String>>) {
        macro_rules! pick {
            ($($variant:ident),*) => {
                match self { $(Step::$variant(s) => (&s.comment, &s.dat_lines),)* }
            };
        }
        pick!(
            Planform,
            PlanformChange,
            AlphaDistribution,
            Multhopp,
            AlphaDeviation,
            MassCase,
            Ballast,
            LoadCase,
            PointLoad,
            LoadCaseCollective,
            RegulationEnvelope,
            LongitudinalStability,
            Profile,
            Material,
            LinearDistributions,
            Shell,
            Webs,
            Partition,
            WingSections,
            Deflection,
            FuselageLoadCase,
            FuselagePointLoad,
            FuselageSection,
            End,
            Raw
        )
    }

    fn common_mut(&mut self) -> (&mut Vec<String>, &mut Option<Vec<String>>) {
        macro_rules! pick {
            ($($variant:ident),*) => {
                match self { $(Step::$variant(s) => (&mut s.comment, &mut s.dat_lines),)* }
            };
        }
        pick!(
            Planform,
            PlanformChange,
            AlphaDistribution,
            Multhopp,
            AlphaDeviation,
            MassCase,
            Ballast,
            LoadCase,
            PointLoad,
            LoadCaseCollective,
            RegulationEnvelope,
            LongitudinalStability,
            Profile,
            Material,
            LinearDistributions,
            Shell,
            Webs,
            Partition,
            WingSections,
            Deflection,
            FuselageLoadCase,
            FuselagePointLoad,
            FuselageSection,
            End,
            Raw
        )
    }

    /// Card name of the step in the `.dat` deck (`None` for raw lines).
    pub fn card_name(&self) -> Option<&'static str> {
        Some(match self {
            Step::Planform(_) => "UMR",
            Step::PlanformChange(_) => "UMRA",
            Step::AlphaDistribution(s) => match s.symmetry {
                Symmetry::Symmetric => "ALS",
                Symmetry::Antisymmetric => "ALA",
            },
            Step::Multhopp(_) => "MLTH",
            Step::AlphaDeviation(_) => "ABW",
            Step::MassCase(_) => "LADA",
            Step::Ballast(_) => "BALL",
            Step::LoadCase(_) => "LAST",
            Step::PointLoad(_) => "PKTL",
            Step::LoadCaseCollective(_) => "LAKO",
            Step::RegulationEnvelope(_) => "LFS",
            Step::LongitudinalStability(_) => "LSTB",
            Step::Profile(_) => "PROF",
            Step::Material(_) => "SCHI",
            Step::LinearDistributions(_) => "LIVT",
            Step::Shell(_) => "SCHA",
            Step::Webs(_) => "STEG",
            Step::Partition(_) => "EINT",
            Step::WingSections(_) => "STRT",
            Step::Deflection(_) => "BIEG",
            Step::FuselageLoadCase(_) => "RULA",
            Step::FuselagePointLoad(_) => "RUPL",
            Step::FuselageSection(_) => "RUMP",
            Step::End(_) => "ENDE",
            Step::Raw(_) => return None,
        })
    }

    /// Copy without comment and `dat_lines` (the typed content only; raw
    /// steps also lose their reason).
    pub fn content(&self) -> Step {
        let mut step = self.clone();
        step.comment_mut().clear();
        *step.dat_lines_mut() = None;
        if let Step::Raw(raw) = &mut step {
            raw.reason = None;
        }
        step
    }
}

/// Position of a fuselage section in a window row (RUMP words 10 to 15).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(deny_unknown_fields)]
pub struct WindowBayInput {
    /// x of the section minus x of the middle of its post bay [m].
    pub post_arm_m: f64,
    /// Length of the post bay (post centre to post centre) [m].
    pub post_bay_length_m: f64,
    /// Post-bay middle from the forward end of the row [m].
    pub row_position_m: f64,
    /// Length of the window row [m].
    pub row_length_m: f64,
    /// The roof joins the closed shell at the forward end of the row.
    pub closed_forward: bool,
    /// The roof joins the closed shell at the aft end of the row.
    pub closed_aft: bool,
    /// Shear stiffness of the posts of both sides per length of the row
    /// [MN/m^2]; 0: no posts.
    pub post_stiffness_mn_per_m2: f64,
}

impl WindowBayInput {
    /// The words 10 to 15 of the RUMP card.
    pub fn words(&self) -> [f64; 6] {
        [
            self.post_arm_m,
            self.post_bay_length_m,
            self.row_position_m,
            self.row_length_m,
            f64::from(u8::from(self.closed_forward) + 2 * u8::from(self.closed_aft)),
            self.post_stiffness_mn_per_m2,
        ]
    }

    /// The window row of the RUMP words 10 to 15.
    pub fn from_words(words: &[f64]) -> Option<Self> {
        let bay = crate::section::fuselage::window_bay_from_words(words)?;
        Some(Self {
            post_arm_m: words[0],
            post_bay_length_m: words[1],
            row_position_m: words[2],
            row_length_m: words[3],
            closed_forward: bay.closed_ends[0],
            closed_aft: bay.closed_ends[1],
            post_stiffness_mn_per_m2: words[5],
        })
    }
}
