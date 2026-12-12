//! Contour-piece integrator and the accumulators of the cross-section.
//!
//! Verified against 114 intermediate reference values of the original for the
//! root station of a section regression deck: deviation <= ~1e-11 rel.
//! (80-bit extended precision of the original vs f64).
//!
//! Geometry model: every contour piece between two profile points is a
//! circular arc (arc length = chord (1 + dth^2/24)); the wall lies offset
//! inwards along the normal (cos th, sin th) by the reference depth z_e
//! (E-weighted centroid) or the mass line depth z_m respectively.
//!
//! Shear-flow notation: along the contour the running sums
//! `ea_y = SUM E t y ds`, `ea_x = SUM E t x ds` and `ea = SUM E t ds` are
//! accumulated (the "static moments" of the open section). The open-section
//! shear flow is a linear combination of them, so every integral the Bredt
//! solution needs is collected for each of the three plus the plain integral
//! ([`FlowIntegrals`]); the integrals are evaluated with Simpson's rule over
//! the piece (start, midpoint weight 4, end).

use super::tables::Laminates;

/// Laminate (shell) number of an opening in the contour (EINT shell 0,
/// e.g. a canopy cutout): a stretch of the contour without wall. It
/// carries no stress and no mass, has no shear compliance and closes the
/// cell area only geometrically; the stress part sets the shear flow
/// through it to zero (open section, single cell only).
pub const OPENING_LAMINATE: i32 = 0;
use crate::consts::MM_PER_CM;

/// Integrals of the current contour section that enter the shear-flow
/// solution. They are reset at every section end (after being saved as a
/// snapshot; the stress part reads the snapshots field by field).
///
/// With r = signed distance of the contour tangent from the origin (moment
/// arm about the profile nose) and the running static moments `ea_y`, `ea_x`,
/// `ea` (see the module doc):
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct FlowIntegrals {
    /// INT ea_y ds / (G t) (shear compliance weighted with the static moment)
    pub ea_y_over_gt: f64,
    /// INT ea_x ds / (G t)
    pub ea_x_over_gt: f64,
    /// INT ea ds / (G t)
    pub ea_over_gt: f64,
    /// INT ds / (G t) [cm/(N/cm)] (shear compliance of the section)
    pub ds_over_gt: f64,
    /// Second moments of the running static moments over the shear
    /// stiffness, INT ea_i ea_j ds / (G t) for i, j in (ea_y, ea_x, ea):
    /// the complementary shear energy INT q^2 ds / (G t) of an open flow
    /// q = c_y ea_y + c_x ea_x + c_0 ea is the quadratic form of these
    /// (transverse shear stiffness k G A, [`super::stress`]). Not in the
    /// original program; same Simpson rule as the other integrals.
    pub ea_y_ea_y_over_gt: f64,
    pub ea_y_ea_x_over_gt: f64,
    pub ea_y_ea_over_gt: f64,
    pub ea_x_ea_x_over_gt: f64,
    pub ea_x_ea_over_gt: f64,
    pub ea_ea_over_gt: f64,
    /// INT ea_y r ds (moment of the flow about the origin)
    pub ea_y_arm: f64,
    /// INT ea_x r ds
    pub ea_x_arm: f64,
    /// INT ea r ds
    pub ea_arm: f64,
    /// INT r ds = twice the swept area [cm^2]
    pub arm: f64,
    /// INT ea_y dy (vertical force of the flow)
    pub ea_y_dy: f64,
    /// INT ea_x dy
    pub ea_x_dy: f64,
    /// INT ea dy
    pub ea_dy: f64,
    /// INT dy [cm]
    pub dy: f64,
    /// INT ea_y dx (horizontal force of the flow)
    pub ea_y_dx: f64,
    /// INT ea_x dx
    pub ea_x_dx: f64,
    /// INT ea dx
    pub ea_dx: f64,
    /// INT dx [cm]
    pub dx: f64,
    /// Running static moment SUM E t y ds [N cm] (shear flow ~ ea_y)
    pub ea_y: f64,
    /// Running static moment SUM E t x ds [N cm]
    pub ea_x: f64,
    /// Running axial stiffness SUM E t ds [N]
    pub ea: f64,
}

/// Accumulators of the contour walk (whole section unless noted). Lengths
/// in cm, E t in N/cm.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Accumulators {
    /// SUM E t ds = axial stiffness EA [N]
    pub axial_stiffness_n: f64,
    /// SUM EA yc^2 + local term, about the origin (profile nose) [N cm^2]
    pub ea_yy_origin_n_cm2: f64,
    /// SUM EA xc^2 + local term [N cm^2]
    pub ea_xx_origin_n_cm2: f64,
    /// SUM EA xc yc + local term [N cm^2]
    pub ea_xy_origin_n_cm2: f64,
    /// Running enclosed area of the cell (skin only, laminate > 0) [cm^2]
    pub cell_area_cm2: f64,
    /// SUM EA xc [N cm]
    pub ea_x_n_cm: f64,
    /// SUM EA yc [N cm]
    pub ea_y_n_cm: f64,
    /// Arc length of the current contour section [cm]
    pub arc_length_cm: f64,
    /// Area increment of the last piece [cm^2]
    pub last_area_increment_cm2: f64,
    /// Last end point on the reference line [cm]
    pub last_end_x_cm: f64,
    pub last_end_y_cm: f64,
    /// Shear-flow integrals of the current section
    pub flow: FlowIntegrals,
    /// Mass SUM gamma t ds [g/cm]
    pub mass_g_per_cm: f64,
    /// SUM m x, SUM m y [g]
    pub mass_moment_x_g: f64,
    pub mass_moment_y_g: f64,
    /// SUM m (r^2 + L^2/12): mass moment of inertia about the origin [g cm]
    pub mass_inertia_origin_g_cm: f64,
}

impl Accumulators {
    /// Reset the shear-flow integrals (start of a new contour section).
    pub fn reset_flows(&mut self) {
        self.flow = FlowIntegrals::default();
    }
}

/// One integrator call (logged for checks).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContourPiece {
    /// Laminate number (|.| = table index; < 0 = web, does not count towards
    /// the cell area)
    pub laminate: i32,
    /// End points [cm]
    pub x1_cm: f64,
    pub y1_cm: f64,
    pub x2_cm: f64,
    pub y2_cm: f64,
    /// Contour normal angles at the end points [rad]; normal = (cos, sin)
    pub angle1: f64,
    pub angle2: f64,
    /// false: points on the outer contour (skin); true: points on the
    /// reference line (web/connector; they are first shifted by
    /// -z_e (cos, sin) so that the common offset below brings them back)
    pub on_reference_line: bool,
}

/// Integrate one contour piece into the accumulators.
///
/// * `straight`: STRT option `*Q` -> arc angle 0
/// * `eps`: [`crate::params::NumParams::section_degenerate_piece_eps_cm`] (pieces shorter
///   than this, in |dx| + |dy|, are skipped)
///
/// The original program additionally calls a second integrator when a
/// further argument is != 0; the contour walk always passes 0 there.
pub fn integrate_piece(
    acc: &mut Accumulators,
    piece: &ContourPiece,
    tab: &Laminates,
    straight: bool,
    eps: f64,
) {
    let (mut x1, mut y1, mut x2, mut y2) = (piece.x1_cm, piece.y1_cm, piece.x2_cm, piece.y2_cm);
    let (angle1, angle2) = (piece.angle1, piece.angle2);
    let lam = piece.laminate.unsigned_abs() as usize;
    let opening = piece.laminate == OPENING_LAMINATE;
    if (x2 - x1).abs() + (y2 - y1).abs() < eps {
        return;
    }
    let thickness = tab.thickness_mm[lam] / MM_PER_CM;
    let mass_depth = tab.mass_line_depth_mm[lam] / MM_PER_CM;
    let ref_depth = tab.reference_depth_mm[lam] / MM_PER_CM;
    let e_t = tab.modulus_n_per_cm2[lam] * thickness;
    let g_t = tab.shear_modulus_n_per_cm2[lam] * thickness;
    let arc_angle = if straight { 0.0 } else { angle2 - angle1 };
    let (sin1, cos1, sin2, cos2) = (angle1.sin(), angle1.cos(), angle2.sin(), angle2.cos());
    if piece.on_reference_line {
        x1 -= ref_depth * cos1;
        x2 -= ref_depth * cos2;
        y1 -= ref_depth * sin1;
        y2 -= ref_depth * sin2;
    }
    // end points on the reference line
    let ref1_x = ref_depth * cos1 + x1;
    let ref2_x = ref_depth * cos2 + x2;
    let ref1_y = ref_depth * sin1 + y1;
    let ref2_y = ref_depth * sin2 + y2;
    let dx = ref2_x - ref1_x;
    let dy = ref2_y - ref1_y;
    acc.last_end_x_cm = ref2_x;
    acc.last_end_y_cm = ref2_y;
    let dx_end = acc.last_end_x_cm - ref1_x;
    let dy_end = acc.last_end_y_cm - ref1_y;
    // end points on the mass line
    let mass1_x = mass_depth * cos1 + x1;
    let mass2_x = mass_depth * cos2 + x2;
    let mass1_y = mass_depth * sin1 + y1;
    let mass2_y = mass_depth * sin2 + y2;
    let dx_mass = mass2_x - mass1_x;
    let dy_mass = mass2_y - mass1_y;
    // direction of the chord normal
    let chord_angle = dx.atan2(-dy);
    let (sin_chord, cos_chord) = (chord_angle.sin(), chord_angle.cos());
    // tangent-normal directions at the start (a) and end (b) of the arc
    let cos_start = (chord_angle - arc_angle / 2.0).cos();
    let sin_start = (chord_angle - arc_angle / 2.0).sin();
    let cos_end = (chord_angle + arc_angle / 2.0).cos();
    let sin_end = (chord_angle + arc_angle / 2.0).sin();
    let chord = (dx * dx + dy * dy).sqrt();
    // arc length / chord length = 1 + dth^2/24
    let arc_factor = arc_angle * arc_angle / 24.0 + 1.0;
    let arc = arc_factor * chord;
    let chord_end = (dx_end * dx_end + dy_end * dy_end).sqrt();
    let arc_end = chord_end * arc_factor;
    let chord_mass = (dx_mass * dx_mass + dy_mass * dy_mass).sqrt();
    let arc_mass = arc_factor * chord_mass;
    // trapezoid under the chord plus the circular segment (dth L^2 / 12)
    acc.last_area_increment_cm2 = (ref1_x - acc.last_end_x_cm) * (acc.last_end_y_cm + ref1_y) / 2.0
        + arc_angle * chord_end * chord_end / 12.0;
    // enclosed cell area only for laminate > 0 (webs are negative)
    if piece.laminate > 0 || opening {
        acc.cell_area_cm2 += acc.last_area_increment_cm2;
    }
    let mass = tab.density_g_per_cm3[lam] * arc_mass * thickness;
    acc.mass_g_per_cm += mass;
    // centroid of the mass-line arc (shifted from the chord midpoint by
    // L dth / 12 against the chord normal)
    let mass_centroid_x = (mass1_x + mass2_x) / 2.0 - cos_chord * (chord_mass * arc_angle) / 12.0;
    let mass_centroid_y = (mass1_y + mass2_y) / 2.0 - sin_chord * (chord_mass * arc_angle) / 12.0;
    acc.mass_moment_x_g += mass_centroid_x * mass;
    acc.mass_moment_y_g += mass_centroid_y * mass;
    acc.mass_inertia_origin_g_cm += (chord_mass * chord_mass / 12.0
        + mass_centroid_x * mass_centroid_x
        + mass_centroid_y * mass_centroid_y)
        * mass;
    acc.arc_length_cm += arc_end;
    let mid_x = (ref2_x + ref1_x) / 2.0;
    let mid_y = (ref2_y + ref1_y) / 2.0;
    // centroid of the arc (L dth / 12) and the arc midpoint (sagitta L dth / 8)
    let centroid_x = mid_x - cos_chord * (chord * arc_angle) / 12.0;
    let centroid_y = mid_y - sin_chord * (chord * arc_angle) / 12.0;
    let arc_mid_x = mid_x - cos_chord * (chord * arc_angle) / 8.0;
    let arc_mid_y = mid_y - sin_chord * (chord * arc_angle) / 8.0;
    let ea_piece = arc * e_t;
    acc.axial_stiffness_n += ea_piece;
    // own moments of inertia of the straight piece (EA L^2 / 12)
    let local_xx = dx * (dx * (e_t * chord)) / 12.0;
    let local_yy = dy * dy * (e_t * chord) / 12.0;
    let local_xy = dy * (dx * (e_t * chord)) / 12.0;
    acc.ea_xx_origin_n_cm2 = centroid_x * centroid_x * ea_piece + acc.ea_xx_origin_n_cm2 + local_xx;
    acc.ea_yy_origin_n_cm2 = centroid_y * centroid_y * ea_piece + acc.ea_yy_origin_n_cm2 + local_yy;
    acc.ea_xy_origin_n_cm2 = centroid_x * centroid_y * ea_piece + acc.ea_xy_origin_n_cm2 + local_xy;
    acc.ea_x_n_cm += centroid_x * ea_piece;
    acc.ea_y_n_cm += centroid_y * ea_piece;
    // running static moments at the arc midpoint and at the end
    let flow = &mut acc.flow;
    let cos_factor = 1.0 - arc_angle * arc_angle / 48.0;
    let ea_y_mid = (ref1_y
        - ((cos_factor * cos_chord + arc_angle * sin_chord / 3.0) * chord) / 4.0)
        * e_t
        * arc
        / 2.0
        + flow.ea_y;
    let ea_x_mid = ((((cos_factor * sin_chord - arc_angle * cos_chord / 3.0) * chord) / 4.0
        + ref1_x)
        * e_t
        * arc)
        / 2.0
        + flow.ea_x;
    let ea_y_end = centroid_y * e_t * arc + flow.ea_y;
    let ea_x_end = centroid_x * e_t * arc + flow.ea_x;
    // moment arms (tangent distance from the origin) at start, middle, end
    let arm_start = -(ref1_x * cos_start) - ref1_y * sin_start;
    let arm_mid = -(arc_mid_x * cos_chord) - arc_mid_y * sin_chord;
    let arm_end = -(ref2_x * cos_end) - ref2_y * sin_end;
    let ea_mid = e_t * arc / 2.0 + flow.ea;
    let ea_end = e_t * arc + flow.ea;
    // Simpson weight: arc length / 6
    let simpson_weight = arc_end / 6.0;
    // an opening has no wall: no shear compliance (the flow through it is
    // zero, set by the stress part), only geometry
    let over_gt = |value: f64| if opening { 0.0 } else { value / g_t };
    flow.ea_y_over_gt += over_gt((flow.ea_y + ea_y_mid * 4.0 + ea_y_end) * simpson_weight);
    flow.ea_x_over_gt += over_gt((flow.ea_x + ea_x_mid * 4.0 + ea_x_end) * simpson_weight);
    flow.ea_over_gt += over_gt((flow.ea + ea_mid * 4.0 + ea_end) * simpson_weight);
    flow.ds_over_gt += over_gt(arc_end);
    let simpson_product = |a: [f64; 3], b: [f64; 3]| {
        over_gt((a[0] * b[0] + a[1] * b[1] * 4.0 + a[2] * b[2]) * simpson_weight)
    };
    let running_y = [flow.ea_y, ea_y_mid, ea_y_end];
    let running_x = [flow.ea_x, ea_x_mid, ea_x_end];
    let running_0 = [flow.ea, ea_mid, ea_end];
    flow.ea_y_ea_y_over_gt += simpson_product(running_y, running_y);
    flow.ea_y_ea_x_over_gt += simpson_product(running_y, running_x);
    flow.ea_y_ea_over_gt += simpson_product(running_y, running_0);
    flow.ea_x_ea_x_over_gt += simpson_product(running_x, running_x);
    flow.ea_x_ea_over_gt += simpson_product(running_x, running_0);
    flow.ea_ea_over_gt += simpson_product(running_0, running_0);
    flow.ea_y_arm +=
        (flow.ea_y * arm_start + ea_y_mid * arm_mid * 4.0 + ea_y_end * arm_end) * simpson_weight;
    flow.ea_x_arm +=
        (flow.ea_x * arm_start + ea_x_mid * arm_mid * 4.0 + ea_x_end * arm_end) * simpson_weight;
    flow.ea_arm +=
        (flow.ea * arm_start + ea_mid * arm_mid * 4.0 + ea_end * arm_end) * simpson_weight;
    flow.arm += (arm_mid * 4.0 + arm_start + arm_end) * simpson_weight;
    flow.ea_y_dy -=
        (flow.ea_y * cos_start + cos_chord * ea_y_mid * 4.0 + cos_end * ea_y_end) * simpson_weight;
    flow.ea_x_dy -=
        (flow.ea_x * cos_start + cos_chord * ea_x_mid * 4.0 + cos_end * ea_x_end) * simpson_weight;
    flow.ea_dy -=
        (flow.ea * cos_start + cos_chord * ea_mid * 4.0 + cos_end * ea_end) * simpson_weight;
    flow.dy += dy;
    flow.ea_y_dx +=
        (flow.ea_y * sin_start + sin_chord * ea_y_mid * 4.0 + sin_end * ea_y_end) * simpson_weight;
    flow.ea_x_dx +=
        (flow.ea_x * sin_start + sin_chord * ea_x_mid * 4.0 + sin_end * ea_x_end) * simpson_weight;
    flow.ea_dx +=
        (flow.ea * sin_start + sin_chord * ea_mid * 4.0 + sin_end * ea_end) * simpson_weight;
    flow.dx += dx;
    flow.ea_y = ea_y_end;
    flow.ea_x = ea_x_end;
    flow.ea = ea_end;
}
