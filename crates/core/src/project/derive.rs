//! Derived quantities of a project: computed from the entered data, never
//! entered (areas, MAC, neutral points, tail arm, centre of gravity in
//! global x and % MAC, LADA masses, named points).

use super::model::*;
use super::shear_center::ComputedLines;
use crate::consts::{PERCENT_PER_UNIT, PI};
use crate::input::json::{CmHalf, HalfWidthPoint, InputError, PositionPoint, WingGeometry};
use crate::section::station_input::Planform;
use std::borrow::Cow;
use std::collections::BTreeMap;

/// Midpoint steps of the spanwise integrals (MAC, its y and leading edge)
/// [-]. Chosen by the port: the piecewise linear chord with tip ellipse is
/// integrated with an error far below the 1 mm card resolution
/// ([`LENGTH_DECIMALS`]); fewer steps make the MAC depend on the step
/// count in the written decimals, more only cost time.
pub const SPAN_INTEGRATION_STEPS: usize = 20_000;

/// Card resolution of derived lengths [decimals of m] (1 mm): the value
/// written on the cards, and so the value computed.
pub const LENGTH_DECIMALS: usize = 3;
/// Card resolution of derived areas [decimals of m^2].
pub const AREA_DECIMALS: usize = 3;
/// Card resolution of derived masses [decimals of kg] (0.1 kg).
pub const MASS_DECIMALS: usize = 1;
/// Card resolution of derived angles [decimals of deg] (0.01 deg).
pub const ANGLE_DECIMALS: usize = 2;
/// Card resolution of the derived tail aspect ratio [decimals].
pub const ASPECT_RATIO_DECIMALS: usize = 2;
/// Card resolution of the half lift slope of the MLTH card [decimals of
/// 1/rad].
pub const LIFT_SLOPE_DECIMALS: usize = 3;

/// `value` rounded to `decimals` decimal places of its exact f64 value
/// (as the printf `%.Nf` conversion, ties to even): the value written on a
/// card for a derived quantity.
pub fn round_decimals(value: f64, decimals: usize) -> f64 {
    format!("{value:.decimals$}")
        .parse()
        .expect("formatted number parses")
}

/// Planform of the program (chord with elliptic tip, leading edge) from the
/// input-model geometry.
pub fn core_planform(geometry: &WingGeometry) -> Planform {
    let mut set1: Vec<f64> = geometry
        .chord
        .iter()
        .flat_map(|p| [p.y_m, p.chord_m])
        .collect();
    if let Some(length) = geometry.tip_ellipse_length_m {
        set1.push(length);
    }
    let mut set2: Vec<f64> = geometry
        .leading_edge
        .iter()
        .flat_map(|p| [p.y_m, p.x_m])
        .collect();
    if let Some(offset) = geometry.tip_ellipse_leading_edge_offset_m {
        set2.push(offset);
    }
    Planform::from_umr(&set1, &set2)
}

/// Geometry of a lifting surface in local and global axes.
#[derive(Clone, Debug)]
pub struct SurfaceGeometry {
    /// Planform (local axes: origin root leading edge).
    pub planform: Planform,
    /// Half span b/2 [m].
    pub half_span_m: f64,
    /// Area S of both halves [m^2] (program formula, as the UMR card).
    pub area_m2: f64,
    /// Aspect ratio b^2/S.
    pub aspect_ratio: f64,
    /// Mean aerodynamic chord (2/S) INT c^2 dy [m].
    pub mac_m: f64,
    /// Span station of the MAC (centroid of the half area) [m].
    pub mac_y_m: f64,
    /// Leading edge of the MAC, local x [m] (area-weighted leading edge).
    pub mac_leading_edge_local_x_m: f64,
    /// Placement of the root leading edge (global).
    pub placement: Placement,
    /// Leading edge of the MAC, global x [m].
    pub mac_leading_edge_x_m: f64,
    /// Neutral point of the surface (MAC at the profile neutral point),
    /// global x [m].
    pub neutral_point_x_m: f64,
    /// Profile neutral point used [fraction of chord].
    pub neutral_point_chord_fraction: f64,
    /// The span station y runs in the panel plane (V-tail: true lengths);
    /// false: it is the projected span.
    pub span_in_panel_plane: bool,
    /// Shear-centre line: beam axis of the loads and sections.
    pub shear_center: ShearCenterLine,
}

/// Start value of the shear-centre line before the sections are computed
/// [fraction of chord]. Generic: between the quarter chord and the middle
/// of a two-spar box; the computed line does not depend on it.
pub(super) const SHEAR_CENTER_START_CHORD_FRACTION: f64 = 0.35;

/// Shear-centre line of a lifting surface.
#[derive(Clone, Debug)]
pub enum ShearCenterLine {
    /// Constant fraction of the local chord (prescribed by the project).
    ChordFraction(f64),
    /// Polygon through the shear centres of the computed sections, in the
    /// axes of the planform ([`super::shear_center`]).
    Computed { points: Vec<PositionPoint> },
}

impl ShearCenterLine {
    /// x at span station y in the axes of the planform [m].
    pub fn x_at(&self, geometry: &SurfaceGeometry, y: f64) -> f64 {
        let (chord, x_le) = geometry.table_chord_at(y);
        self.offset(chord, x_le, y) + x_le
    }

    /// Distance behind the local leading edge `x_le` [m].
    fn offset(&self, chord: f64, x_le: f64, y: f64) -> f64 {
        match self {
            ShearCenterLine::ChordFraction(fraction) => fraction * chord,
            ShearCenterLine::Computed { points } => {
                let points: Vec<(f64, f64)> = points.iter().map(|p| (p.y_m, p.x_m)).collect();
                interpolate(&points, y).unwrap_or(x_le) - x_le
            }
        }
    }

    /// Wording for the comments of the decks.
    pub fn text(&self) -> String {
        match self {
            ShearCenterLine::ChordFraction(fraction) => {
                format!("shear centre x_LE + {fraction} c")
            }
            ShearCenterLine::Computed { .. } => "shear centre line from the sections".into(),
        }
    }
}

impl SurfaceGeometry {
    /// x of the shear-centre line at y in the axes of the planform [m].
    pub fn shear_center_x_at(&self, y: f64) -> f64 {
        self.shear_center.x_at(self, y)
    }

    /// Distance of the shear-centre line behind the local leading edge [m].
    pub fn shear_center_offset_at(&self, y: f64) -> f64 {
        let (chord, x_le) = self.chord_at(y);
        self.shear_center.offset(chord, x_le, y)
    }

    /// Geometry of a lifting surface.
    pub fn new(surface: &LiftingSurface, default_np_fraction: f64) -> SurfaceGeometry {
        let planform = core_planform(&surface.planform);
        let half_span_m = planform.half_span_m;
        let pairs = &planform.chord_pairs;
        let half_area: f64 = (2..pairs.len())
            .step_by(2)
            .map(|i| 0.5 * (pairs[i - 1] + pairs[i + 1]) * (pairs[i] - pairs[i - 2]))
            .sum();
        let area_m2 = 2.0 * half_area
            - 2.0 * (1.0 - PI / 4.0) * planform.tip_chord_m * planform.ellipse_length_m;
        let aspect_ratio = if area_m2 > 0.0 {
            (2.0 * half_span_m).powi(2) / area_m2
        } else {
            0.0
        };
        // midpoint integrals over the half span
        let step = half_span_m / SPAN_INTEGRATION_STEPS as f64;
        let (mut int_c, mut int_c2, mut int_cx, mut int_cy) = (0.0, 0.0, 0.0, 0.0);
        for i in 0..SPAN_INTEGRATION_STEPS {
            let y = (i as f64 + 0.5) * step;
            let (chord, x_le) = planform.chord_at(y);
            int_c += chord * step;
            int_c2 += chord * chord * step;
            int_cx += chord * x_le * step;
            int_cy += chord * y * step;
        }
        let (mac_m, mac_y_m, mac_le) = if int_c > 0.0 {
            (int_c2 / int_c, int_cy / int_c, int_cx / int_c)
        } else {
            (0.0, 0.0, 0.0)
        };
        let np_fraction = surface
            .neutral_point_chord_fraction
            .unwrap_or(default_np_fraction);
        let mac_leading_edge_x_m = surface.placement.root_leading_edge_x_m + mac_le;
        SurfaceGeometry {
            planform,
            half_span_m,
            area_m2,
            aspect_ratio,
            mac_m,
            mac_y_m,
            mac_leading_edge_local_x_m: mac_le,
            placement: surface.placement,
            mac_leading_edge_x_m,
            neutral_point_x_m: mac_leading_edge_x_m + np_fraction * mac_m,
            neutral_point_chord_fraction: np_fraction,
            span_in_panel_plane: surface.role.is_v_tail(),
            shear_center: ShearCenterLine::ChordFraction(
                surface
                    .shear_center_chord_fraction
                    .unwrap_or(SHEAR_CENTER_START_CHORD_FRACTION),
            ),
        }
    }

    /// Chord and local leading-edge x at span station y [m].
    pub fn chord_at(&self, y: f64) -> (f64, f64) {
        self.planform.chord_at(y)
    }

    /// Chord and local leading-edge x at y from the chord and leading-edge
    /// tables alone (linear, without the elliptic tip): the reference of
    /// chord-fraction lines (shear centre, fuel centre of gravity).
    pub fn table_chord_at(&self, y: f64) -> (f64, f64) {
        let pairs =
            |words: &[f64]| -> Vec<(f64, f64)> { words.chunks(2).map(|w| (w[0], w[1])).collect() };
        let chord = interpolate(&pairs(&self.planform.chord_pairs), y).unwrap_or(0.0);
        let x_le = interpolate(&pairs(&self.planform.leading_edge_pairs), y).unwrap_or(0.0);
        (chord, x_le)
    }

    /// Global x of a chordwise fraction at span station y.
    pub fn global_x(&self, y: f64, chord_fraction: f64) -> f64 {
        let (chord, x_le) = self.chord_at(y);
        self.placement.root_leading_edge_x_m + x_le + chord_fraction * chord
    }

    /// Global z of the chord plane at span station y (dihedral).
    pub fn global_z(&self, y: f64) -> f64 {
        let dihedral = self.placement.dihedral_deg * crate::consts::DEG_TO_RAD;
        self.placement.root_leading_edge_z_m
            + y * if self.span_in_panel_plane {
                dihedral.sin()
            } else {
                dihedral.tan()
            }
    }

    /// Global y of the span station y (right half).
    pub fn global_y(&self, y: f64) -> f64 {
        if self.span_in_panel_plane {
            y * (self.placement.dihedral_deg * crate::consts::DEG_TO_RAD).cos()
        } else {
            y
        }
    }

    /// Unit normal of one panel (`side` = +1 right, -1 left), global, up
    /// positive: the profile height direction, tilted inboard by the
    /// dihedral. Zero dihedral: the global z axis.
    pub fn panel_normal(&self, side: f64) -> [f64; 3] {
        let (sin_g, cos_g) = (self.placement.dihedral_deg * crate::consts::DEG_TO_RAD).sin_cos();
        [0.0, -side * sin_g, cos_g]
    }

    /// Point of a spanwise axis (chord fraction, height normal to the
    /// chord) of the right half as [`global_point`](Self::global_point),
    /// but at y = 0 where the axis meets the plane of symmetry: a height z
    /// shifts the root point by z sin(Gamma) off that plane, the axes of
    /// both halves meet at the height z / cos(Gamma).
    pub fn axis_point(&self, y: f64, chord_fraction: f64, z_m: f64) -> [f64; 3] {
        let p = self.global_point(y, chord_fraction, z_m);
        if y > 0.0 {
            return p;
        }
        let tan_g = (self.placement.dihedral_deg * crate::consts::DEG_TO_RAD).tan();
        [p[0], 0.0, p[2] - p[1] * tan_g]
    }

    /// Area acting as horizontal tail [m^2]: S; V-tail: S cos^2(Gamma),
    /// so that the lift slope of the panel applies to it (NACA Report 823,
    /// eq. 5).
    pub fn horizontal_area_m2(&self) -> f64 {
        if self.span_in_panel_plane {
            let cos = (self.placement.dihedral_deg * crate::consts::DEG_TO_RAD).cos();
            self.area_m2 * cos * cos
        } else {
            self.area_m2
        }
    }

    /// Global position [x, y, z] [m] of a point in the component's local
    /// axes: span station `y` [m] (as the planform tables: projected span,
    /// V-tail: in the panel plane),
    /// `chord_fraction` from the local leading edge (0 leading edge, 1
    /// trailing edge) and `z_m` [m] normal to the chord (profile ordinate,
    /// up positive). The one placement transform of the drawings (outline,
    /// webs, control surfaces, hinges), for the right half (y >= 0; the left
    /// half mirrors y):
    ///
    /// * sweep and taper: leading edge x_LE(y) and chord c(y) of the
    ///   planform (local origin: root leading edge);
    /// * incidence: every section is turned about its own leading edge, nose
    ///   up positive (dx' = dx cos i + z sin i, dz' = -dx sin i + z cos i);
    /// * dihedral: the leading-edge line rises by y tan(Gamma)
    ///   ([`global_z`](Self::global_z)) and the section normal is tilted by
    ///   Gamma (inboard for a positive dihedral);
    /// * position: root leading edge (x, z) of the placement, y = 0 on the
    ///   centre line.
    ///
    /// For z_m = 0 and zero incidence x equals
    /// [`global_x`](Self::global_x) and z equals [`global_z`](Self::global_z).
    pub fn global_point(&self, y: f64, chord_fraction: f64, z_m: f64) -> [f64; 3] {
        let (chord, x_le) = self.chord_at(y);
        let (sin_i, cos_i) = (self.placement.incidence_deg * crate::consts::DEG_TO_RAD).sin_cos();
        let (sin_g, cos_g) = (self.placement.dihedral_deg * crate::consts::DEG_TO_RAD).sin_cos();
        let dx = chord_fraction * chord;
        let along_chord = dx * cos_i + z_m * sin_i;
        let normal = -dx * sin_i + z_m * cos_i;
        [
            self.placement.root_leading_edge_x_m + x_le + along_chord,
            self.global_y(y) - normal * sin_g,
            self.global_z(y) + normal * cos_g,
        ]
    }
}

/// Axes of a fin (the right one of a wing-tip pair; the left one mirrors
/// y): `e_h` up the span, `e_n` the profile normal, i.e. the direction of a
/// positive fin lift (fuselage fin: to the left; wing-tip fin: inboard and,
/// with an outboard cant, up).
#[derive(Clone, Copy, Debug)]
pub struct FinFrame {
    /// Root leading edge, global [x, y, z] [m].
    pub origin_m: [f64; 3],
    /// Cant angle [rad], positive = leaning outboard.
    pub cant_rad: f64,
    /// Toe angle [rad], positive = leading edge inboard.
    pub toe_in_rad: f64,
}

impl FinFrame {
    /// Unit vector up the span, global.
    pub fn span_direction(&self) -> [f64; 3] {
        [0.0, self.cant_rad.sin(), self.cant_rad.cos()]
    }

    /// Unit normal (direction of a positive fin lift), global.
    pub fn normal(&self) -> [f64; 3] {
        [0.0, -self.cant_rad.cos(), self.cant_rad.sin()]
    }
}

/// Geometry of the vertical tail (of one fin).
#[derive(Clone, Copy, Debug)]
pub struct VerticalTailGeometry {
    /// Axes of the (right) fin.
    pub frame: FinFrame,
    /// Area [m^2].
    pub area_m2: f64,
    /// Mean aerodynamic chord [m].
    pub mac_m: f64,
    /// Height of the MAC above the root [m].
    pub mac_height_m: f64,
    /// Centre of pressure (quarter MAC), global x [m].
    pub center_of_pressure_x_m: f64,
    /// Centre of pressure, global z [m].
    pub center_of_pressure_z_m: f64,
    /// Assumed centre of gravity of the vertical-tail mass, global x [m]
    /// ([`VERTICAL_TAIL_MASS_CENTER_CHORD_FRACTION`] of the MAC).
    pub mass_center_x_m: f64,
    /// Assumed centre of gravity, global z [m] (height of the MAC).
    pub mass_center_z_m: f64,
}

/// Chord fraction of the MAC at which the vertical-tail mass is assumed
/// [-] (rear-fuselage inertia of the regulation loads): the area centroid
/// of a fin with a rudder lies at about 40 to 45 % of the chord (skins
/// spread over the chord, rudder aft). Estimate for MULABIT; the stick
/// model distributes the mass with the computed fin sections instead.
pub const VERTICAL_TAIL_MASS_CENTER_CHORD_FRACTION: f64 = 0.42;

/// Chord fraction of the vertical-tail centre of pressure [-]: the
/// quarter-chord point of the MAC, the aerodynamic centre of thin-airfoil
/// theory. Further aft would lengthen the fin lever and the fuselage
/// torsion lever arm.
pub const VERTICAL_TAIL_PRESSURE_CHORD_FRACTION: f64 = 0.25;

impl VerticalTailGeometry {
    /// Trapezoid formulas: MAC = 2/3 c_r (1 + l + l^2)/(1 + l), height of
    /// the MAC h/3 (1 + 2 l)/(1 + l), l = c_t / c_r.
    /// `wing` places fins on the wing tips.
    pub fn new(tail: &VerticalTail, wing: &SurfaceGeometry) -> VerticalTailGeometry {
        let frame = match &tail.attachment {
            FinAttachment::Fuselage => FinFrame {
                // a missing placement is an input error (validate)
                origin_m: tail.placement.map_or([0.0; 3], |p| {
                    [p.root_leading_edge_x_m, 0.0, p.root_leading_edge_z_m]
                }),
                cant_rad: 0.0,
                toe_in_rad: 0.0,
            },
            FinAttachment::WingTips(tips) => {
                let tip = wing.global_point(wing.half_span_m, 0.0, 0.0);
                FinFrame {
                    origin_m: [tip[0] + tips.leading_edge_offset_m, tip[1], tip[2]],
                    cant_rad: tips.cant_deg * crate::consts::DEG_TO_RAD,
                    toe_in_rad: tips.toe_in_deg * crate::consts::DEG_TO_RAD,
                }
            }
        };
        let taper = if tail.root_chord_m > 0.0 {
            tail.tip_chord_m / tail.root_chord_m
        } else {
            0.0
        };
        let mac_m = 2.0 / 3.0 * tail.root_chord_m * (1.0 + taper + taper * taper) / (1.0 + taper);
        let mac_height_m = tail.height_m / 3.0 * (1.0 + 2.0 * taper) / (1.0 + taper);
        let le_offset =
            tail.tip_leading_edge_offset_m * mac_height_m / tail.height_m.max(f64::MIN_POSITIVE);
        let center_z_m = frame.origin_m[2] + mac_height_m * frame.cant_rad.cos();
        VerticalTailGeometry {
            frame,
            area_m2: 0.5 * (tail.root_chord_m + tail.tip_chord_m) * tail.height_m,
            mac_m,
            mac_height_m,
            center_of_pressure_x_m: frame.origin_m[0]
                + le_offset
                + VERTICAL_TAIL_PRESSURE_CHORD_FRACTION * mac_m,
            center_of_pressure_z_m: center_z_m,
            mass_center_x_m: frame.origin_m[0]
                + le_offset
                + VERTICAL_TAIL_MASS_CENTER_CHORD_FRACTION * mac_m,
            mass_center_z_m: center_z_m,
        }
    }

    /// Global position [x, y, z] [m] of a point at height `h` above the
    /// root and `chord_fraction` of the local chord.
    pub fn global_point(&self, fin: &VerticalTail, h: f64, chord_fraction: f64) -> [f64; 3] {
        self.global_point_normal(fin, h, chord_fraction, 0.0)
    }

    /// Global position [x, y, z] [m] of a point in the fin's local axes:
    /// height `h` above the root along the span (span station of the fin
    /// deck), `chord_fraction` from the local leading edge and `normal_m`
    /// normal to the chord plane (profile ordinate). The fin is the right
    /// half of a surface turned up by 90 degrees about the x axis, so the
    /// profile's upper side faces left (global -y): a positive lift of the
    /// fin deck is a side force to the left, on the right wing tip inboard.
    /// The toe angle turns every section about its leading edge, the cant
    /// tilts the span. The one placement transform of the fin (drawings,
    /// stick model, hinges).
    pub fn global_point_normal(
        &self,
        fin: &VerticalTail,
        h: f64,
        chord_fraction: f64,
        normal_m: f64,
    ) -> [f64; 3] {
        let (chord, x_le) = fin.chord_at(h);
        let (sin_t, cos_t) = self.frame.toe_in_rad.sin_cos();
        let dx = chord_fraction * chord;
        let along = dx * cos_t + normal_m * sin_t;
        let normal = normal_m * cos_t - dx * sin_t;
        let (e_h, e_n) = (self.frame.span_direction(), self.frame.normal());
        let o = self.frame.origin_m;
        [
            o[0] + x_le + along,
            o[1] + h * e_h[1] + normal * e_n[1],
            o[2] + h * e_h[2] + normal * e_n[2],
        ]
    }
}

/// Horizontal-tail data of the wing deck (LADA set 3, LSTB).
#[derive(Clone, Copy, Debug)]
pub struct TailDerived {
    /// Tail neutral point (global x) [m].
    pub neutral_point_x_m: f64,
    /// Tail arm L_H = tail neutral point - wing shear centre at the root
    /// [m].
    pub tail_arm_m: f64,
    /// Height of the tail above the wing z_L (root leading edges) [m].
    pub tail_height_m: f64,
    /// Delta alpha_H = incidence wing - incidence tail [deg].
    pub delta_alpha_h_deg: f64,
    /// Zero-lift pitching moment of the tail profile (value of the
    /// tail planform at the root).
    pub tail_cm0: f64,
    /// Elevator chord [% of the tail chord] (first symmetric control surface).
    pub elevator_chord_pct: Option<f64>,
}

/// Derived data of a mass case.
#[derive(Clone, Debug)]
pub struct MassCaseDerived {
    pub name: String,
    /// Centre of gravity, global x [m].
    pub cg_x_m: f64,
    /// Centre of gravity [% wing MAC].
    pub cg_mac_pct: f64,
    /// Mass without fuel (LADA G_ges; the fuel is added as ballast) [kg].
    pub mass_without_fuel_kg: f64,
    /// Non-lifting mass without fuel (LADA G_ntr = G - fuel - wing) [kg].
    pub non_lifting_mass_kg: f64,
    /// CG offset DXSP = wing shear centre at the root - CG [m].
    pub cg_offset_m: f64,
}

/// A named point (entered or derived).
#[derive(Clone, Debug, PartialEq)]
pub struct NamedPoint {
    pub label: String,
    pub x_m: f64,
    pub z_m: f64,
    /// Derived (not entered).
    pub derived: bool,
}

/// Names of the derived points.
pub mod point_names {
    /// Leading edge of the wing MAC (reference of % MAC) [m].
    pub const WING_MAC_LEADING_EDGE: &str = "wing_mac_leading_edge";
    /// Wing neutral point (aerodynamic centre of the planform) [m].
    pub const WING_NEUTRAL_POINT: &str = "wing_neutral_point";
    /// Horizontal-tail neutral point (load point of the tail load) [m].
    pub const HORIZONTAL_TAIL_NEUTRAL_POINT: &str = "horizontal_tail_neutral_point";
    /// Vertical-tail centre of pressure (load point of the fin load) [m].
    pub const VERTICAL_TAIL_CENTER_OF_PRESSURE: &str = "vertical_tail_center_of_pressure";
}

/// All derived quantities of a project.
/// Centre-of-gravity limits in global x, by mass (docs/PROJECT.md
/// "Centre-of-gravity limits").
#[derive(Clone, Debug, PartialEq)]
pub struct CgEnvelope {
    /// (mass [kg], forward limit x [m], aft limit x [m]), sorted by mass;
    /// never empty. Constant limits: one point of mass 0.
    points: Vec<(f64, f64, f64)>,
    /// The limits were entered by mass.
    by_mass: bool,
}

impl CgEnvelope {
    /// None: an empty list (an input error of the checks).
    fn new(limits: &CgLimits, derived: &Derived) -> Option<Self> {
        let x = |p: CgPosition| derived.cg_x_m(p);
        let (mut points, by_mass): (Vec<_>, bool) = match limits {
            CgLimits::Constant(c) => (vec![(0.0, x(c.forward), x(c.aft))], false),
            CgLimits::ByMass(list) => (
                list.iter()
                    .map(|p| (p.mass_kg, x(p.forward), x(p.aft)))
                    .collect(),
                true,
            ),
        };
        points.sort_by(|a, b| a.0.total_cmp(&b.0));
        (!points.is_empty()).then_some(Self { points, by_mass })
    }

    /// The entered points by increasing mass (mass [kg], forward, aft x
    /// [m]); None for limits valid at every mass.
    pub fn points_by_mass(&self) -> Option<&[(f64, f64, f64)]> {
        self.by_mass.then_some(&self.points[..])
    }

    /// Forward and aft limit x [m] at a mass: linear between the points,
    /// constant beyond them.
    pub fn at(&self, mass_kg: f64) -> [f64; 2] {
        let upper = self.points.partition_point(|p| p.0 < mass_kg);
        let Some(&(m1, f1, a1)) = self.points.get(upper) else {
            let last = self.points[self.points.len() - 1];
            return [last.1, last.2];
        };
        if upper == 0 || m1 == mass_kg {
            return [f1, a1];
        }
        let (m0, f0, a0) = self.points[upper - 1];
        let t = (mass_kg - m0) / (m1 - m0);
        [f0 + t * (f1 - f0), a0 + t * (a1 - a0)]
    }

    /// The most forward and the most aft limit over all masses, x [m].
    pub fn outer_range(&self) -> [f64; 2] {
        self.points
            .iter()
            .fold([f64::INFINITY, f64::NEG_INFINITY], |[f, a], p| {
                [f.min(p.1), a.max(p.2)]
            })
    }
}

#[derive(Clone, Debug)]
pub struct Derived {
    pub wing: SurfaceGeometry,
    pub horizontal_tail: Option<SurfaceGeometry>,
    pub vertical_tail: Option<VerticalTailGeometry>,
    /// Planform geometry of the fin deck (local axes: span y = height
    /// above the root; area and aspect ratio of the mirrored planform);
    /// None without a fin structure model. Global points of the fin come
    /// from [`VerticalTailGeometry::global_point`].
    pub vertical_tail_surface: Option<SurfaceGeometry>,
    /// Wing shear centre at the root, global x [m].
    pub shear_center_root_x_m: f64,
    pub tail: Option<TailDerived>,
    pub mass_cases: Vec<MassCaseDerived>,
    /// Forward and aft CG limits by mass.
    pub cg_limits: Option<CgEnvelope>,
    /// Forward shift of the neutral point of wing and fuselage against the
    /// wing [m], entered or calculated ([`super::fuselage_moment`]).
    pub fuselage_neutral_point_shift_m: f64,
    /// Entered and derived points by name.
    pub points: BTreeMap<String, NamedPoint>,
    /// Mass breakdown (tables per mass case, derived fuselage structure);
    /// None without `mass_breakdown`.
    pub mass_breakdown: Option<super::masses::MassBreakdownReport>,
    /// Bay torque split of the wing carry-through computed on the stick
    /// model (`project::build`, docs/PROJECT.md "Torque between the spar
    /// frames"); None before it is computed or without a carry-through.
    pub bay_torque: Option<super::carry_through::BayTorqueSplit>,
    /// Coupling of the statically indeterminate control surfaces to their
    /// parents, computed on the stick model (`project::build`,
    /// docs/PROJECT.md "More than two supports"); empty before it is
    /// computed or without such a surface.
    pub support_couplings: Vec<super::control::parent::SurfaceCoupling>,
}

impl Derived {
    /// Deck geometry of a lifting surface with its shear-centre line; None
    /// for a fin without structure model.
    pub fn surface(&self, parent: ParentComponent) -> Option<&SurfaceGeometry> {
        match parent {
            ParentComponent::Wing => Some(&self.wing),
            ParentComponent::HorizontalTail => self.horizontal_tail.as_ref(),
            ParentComponent::VerticalTail => self.vertical_tail_surface.as_ref(),
        }
    }

    /// Global x of a CG position.
    pub fn cg_x_m(&self, position: CgPosition) -> f64 {
        match position {
            CgPosition::XM(x) => x,
            CgPosition::MacPct(pct) => {
                self.wing.mac_leading_edge_x_m + pct / PERCENT_PER_UNIT * self.wing.mac_m
            }
        }
    }

    /// % MAC of a global x.
    pub fn mac_pct(&self, x_m: f64) -> f64 {
        (x_m - self.wing.mac_leading_edge_x_m) / self.wing.mac_m * PERCENT_PER_UNIT
    }

    /// x of a point reference: a number or a point name.
    pub fn point_x_m(&self, reference: &ValueRef, path: &str) -> Result<f64, InputError> {
        match reference {
            ValueRef::Value(x) => Ok(*x),
            ValueRef::Name(name) => self.points.get(name).map(|p| p.x_m).ok_or_else(|| {
                let known: Vec<&str> = self.points.keys().map(String::as_str).collect();
                InputError::new(
                    path,
                    format!("unknown point \"{name}\"; known: {}", known.join(", ")),
                )
            }),
        }
    }
}

/// Steps of the integration over the span for [`mean_profile_cm`] [-].
const PROFILE_CM_STEPS: usize = 400;

/// Zero-lift moment coefficient of the profiles for the whole surface:
/// mean over the span with the weight chord squared, so that
/// c_m q S c_mean is the sum of the section moments for any table.
fn mean_profile_cm(geometry: &WingGeometry) -> f64 {
    let points = match &geometry.profile_cm_half {
        None => return 0.0,
        Some(CmHalf::Constant(value)) => return *value,
        Some(CmHalf::Table(points)) => points,
    };
    // differs from `interpolate` in the last bit at the last point of a table
    let at = |y: f64, table: &[(f64, f64)]| -> f64 {
        let (Some(first), Some(last)) = (table.first(), table.last()) else {
            return 0.0;
        };
        if y <= first.0 {
            return first.1;
        }
        table.windows(2).find(|w| y <= w[1].0).map_or(last.1, |w| {
            let width = w[1].0 - w[0].0;
            if width <= 0.0 {
                return w[1].1;
            }
            w[0].1 + (w[1].1 - w[0].1) * (y - w[0].0) / width
        })
    };
    let moment: Vec<(f64, f64)> = points.iter().map(|p| (p.y_m, p.value)).collect();
    let chord: Vec<(f64, f64)> = geometry.chord.iter().map(|p| (p.y_m, p.chord_m)).collect();
    let tip = chord.last().map_or(0.0, |p| p.0);
    let (mut sum, mut weight) = (0.0, 0.0);
    for k in 0..PROFILE_CM_STEPS {
        let y = tip * (k as f64 + 0.5) / PROFILE_CM_STEPS as f64;
        let square = at(y, &chord).powi(2);
        sum += square * at(y, &moment);
        weight += square;
    }
    if weight > 0.0 {
        sum / weight
    } else {
        0.0
    }
}

/// Compute the derived quantities. `default_np_fraction`: the program
/// default of the profile neutral point (run parameters).
/// The shear-centre lines are the prescribed ones or the start value; the
/// computed ones come with [`derive_with`].
pub fn derive(project: &Project, default_np_fraction: f64) -> Derived {
    derive_with(project, default_np_fraction, &ComputedLines::default())
}

/// [`derive`] with the computed shear-centre lines.
pub fn derive_with(project: &Project, default_np_fraction: f64, lines: &ComputedLines) -> Derived {
    let components = &project.components;
    let with_line = |mut geometry: SurfaceGeometry, line: &Option<ShearCenterLine>| {
        if let Some(line) = line {
            geometry.shear_center = line.clone();
        }
        geometry
    };
    let wing = with_line(
        SurfaceGeometry::new(&components.wing, default_np_fraction),
        &lines.wing,
    );
    let horizontal_tail = components
        .horizontal_tail
        .as_ref()
        .map(|tail| SurfaceGeometry::new(tail, default_np_fraction))
        .map(|geometry| with_line(geometry, &lines.horizontal_tail));
    let vertical_tail = components
        .vertical_tail
        .as_ref()
        .map(|fin| VerticalTailGeometry::new(fin, &wing));
    let vertical_tail_surface = components
        .vertical_tail
        .as_ref()
        .and_then(VerticalTail::structural_surface)
        .zip(vertical_tail)
        .map(|(mut surface, geometry)| {
            let origin = geometry.frame.origin_m;
            surface.placement.root_leading_edge_x_m = origin[0];
            surface.placement.root_leading_edge_z_m = origin[2];
            SurfaceGeometry::new(&surface, default_np_fraction)
        })
        .map(|geometry| with_line(geometry, &lines.vertical_tail));
    let shear_center_root_x_m = wing.placement.root_leading_edge_x_m
        + wing.chord_at(0.0).1
        + wing.shear_center_offset_at(0.0);
    let tail = components
        .horizontal_tail
        .as_ref()
        .zip(horizontal_tail.as_ref())
        .map(|(surface, geometry)| TailDerived {
            neutral_point_x_m: geometry.neutral_point_x_m,
            tail_arm_m: geometry.neutral_point_x_m - shear_center_root_x_m,
            // V-tail: the panel's mean chord instead of the root
            tail_height_m: if surface.role.is_v_tail() {
                geometry.global_z(geometry.mac_y_m)
            } else {
                geometry.placement.root_leading_edge_z_m
            } - wing.placement.root_leading_edge_z_m,
            delta_alpha_h_deg: wing.placement.incidence_deg - geometry.placement.incidence_deg,
            tail_cm0: mean_profile_cm(&surface.planform),
            elevator_chord_pct: surface
                .control_surfaces
                .iter()
                .find(|s| s.motion == SurfaceMotion::Symmetric)
                .map(|s| s.mean_chord_ratio(&|y| geometry.chord_at(y).0) * PERCENT_PER_UNIT),
        });
    let mut derived = Derived {
        wing,
        horizontal_tail,
        vertical_tail,
        vertical_tail_surface,
        shear_center_root_x_m,
        tail,
        mass_cases: Vec::new(),
        cg_limits: None,
        fuselage_neutral_point_shift_m: 0.0,
        points: BTreeMap::new(),
        mass_breakdown: None,
        bay_torque: None,
        support_couplings: Vec::new(),
    };
    derived.fuselage_neutral_point_shift_m =
        match project.aerodynamics.fuselage_neutral_point_shift_mac_pct {
            Some(entered) => entered / PERCENT_PER_UNIT * derived.wing.mac_m,
            None => super::airplane_lattice::fuselage_shift_m(project, &derived)
                .or_else(|| super::fuselage_moment::neutral_point_shift_m(project, &derived))
                .unwrap_or(0.0),
        };
    derived.cg_limits = project
        .cg_limits
        .as_ref()
        .and_then(|limits| CgEnvelope::new(limits, &derived));
    // points: entered, then derived
    for point in &project.reference_points {
        derived.points.insert(
            point.name.clone(),
            NamedPoint {
                label: point.label.clone().unwrap_or_else(|| point.name.clone()),
                x_m: point.x_m,
                z_m: point.z_m,
                derived: false,
            },
        );
    }
    let mut add = |name: &str, label: &str, x_m: f64, z_m: f64| {
        derived.points.insert(
            name.to_string(),
            NamedPoint {
                label: label.to_string(),
                x_m,
                z_m,
                derived: true,
            },
        );
    };
    let wing_z = derived.wing.placement.root_leading_edge_z_m;
    add(
        point_names::WING_MAC_LEADING_EDGE,
        "Flügel-MAC-Vorderkante",
        derived.wing.mac_leading_edge_x_m,
        wing_z,
    );
    add(
        point_names::WING_NEUTRAL_POINT,
        "Flügel-Neutralpunkt",
        derived.wing.neutral_point_x_m,
        wing_z,
    );
    if let Some(geometry) = &derived.horizontal_tail {
        add(
            point_names::HORIZONTAL_TAIL_NEUTRAL_POINT,
            "HLW-Neutralpunkt",
            geometry.neutral_point_x_m,
            geometry.placement.root_leading_edge_z_m,
        );
    }
    if let Some(geometry) = derived.vertical_tail {
        add(
            point_names::VERTICAL_TAIL_CENTER_OF_PRESSURE,
            "SLW-Druckpunkt",
            geometry.center_of_pressure_x_m,
            geometry.center_of_pressure_z_m,
        );
    }
    // mass cases: the centre of gravity from the mass breakdown if there
    // is one (an entered CG is then a check), else the entered one
    derived.mass_breakdown = super::masses::breakdown(project, &derived);
    let wing_mass = components.wing.mass_kg;
    derived.mass_cases = project
        .mass_cases
        .iter()
        .enumerate()
        .map(|(m, case)| {
            let from_items = derived
                .mass_breakdown
                .as_ref()
                .and_then(|b| b.cases.get(m))
                .and_then(|c| c.cg_m)
                .map(|p| p[0]);
            let cg_x_m = from_items
                .or_else(|| case.cg.map(|c| derived.cg_x_m(c)))
                .unwrap_or(f64::NAN);
            MassCaseDerived {
                name: case.name.clone(),
                cg_x_m,
                cg_mac_pct: derived.mac_pct(cg_x_m),
                mass_without_fuel_kg: case.mass_kg - case.fuel_kg,
                non_lifting_mass_kg: case.mass_kg - case.fuel_kg - wing_mass,
                cg_offset_m: shear_center_root_x_m - cg_x_m,
            }
        })
        .collect();
    derived
}

/// Linear interpolation in a table of (x, value) pairs (constant beyond the
/// ends; None for an empty table).
pub fn interpolate(points: &[(f64, f64)], x: f64) -> Option<f64> {
    let first = points.first()?;
    let last = points.last()?;
    if x <= first.0 {
        return Some(first.1);
    }
    if x >= last.0 {
        return Some(last.1);
    }
    points.windows(2).find_map(|w| {
        let ((x0, v0), (x1, v1)) = (w[0], w[1]);
        (x0 <= x && x <= x1).then(|| {
            if x1 == x0 {
                v1
            } else {
                v0 + (v1 - v0) * (x - x0) / (x1 - x0)
            }
        })
    })
}

/// Linear interpolation in a table of at least two (x, value) pairs with
/// rising x, continued straight on beyond both ends.
pub fn extrapolate(points: &[(f64, f64)], x: f64) -> f64 {
    let k = points
        .partition_point(|p| p.0 < x)
        .clamp(1, points.len() - 1);
    let ((x0, y0), (x1, y1)) = (points[k - 1], points[k]);
    y0 + (x - x0) * (y1 - y0) / (x1 - x0)
}

impl Components {
    /// Local chord of the parent of a control surface [m]; 0 without it.
    pub fn parent_chord_at(&self, parent: ParentComponent, y_m: f64) -> f64 {
        let surface = match parent {
            ParentComponent::Wing => Some(&self.wing),
            ParentComponent::HorizontalTail => self.horizontal_tail.as_ref(),
            ParentComponent::VerticalTail => {
                return self
                    .vertical_tail
                    .as_ref()
                    .map_or(0.0, |t| t.chord_at(y_m).0)
            }
        };
        surface.map_or(0.0, |s| core_planform(&s.planform).chord_at(y_m).0)
    }
}

impl VerticalTail {
    /// Chord and leading-edge x offset (behind the root leading edge) at
    /// the height `h` [m] above the root (trapezoid).
    pub fn chord_at(&self, h: f64) -> (f64, f64) {
        let t = if self.height_m > 0.0 {
            (h / self.height_m).clamp(0.0, 1.0)
        } else {
            0.0
        };
        (
            self.root_chord_m + (self.tip_chord_m - self.root_chord_m) * t,
            self.tip_leading_edge_offset_m * t,
        )
    }

    /// Does the fin have a structural model (deck name given)?
    pub fn has_deck(&self) -> bool {
        self.deck_name.is_some()
    }

    /// The fin as a lifting surface for the deck generation: the trapezoid
    /// as the planform in local axes (span y = height above the root,
    /// origin root leading edge), flat and placed at the root leading edge by
    /// [`derive_with`] (the deck is computed in local axes; global points
    /// come from [`VerticalTailGeometry::global_point_normal`]), mass, stations,
    /// shear centre, structure, lay-up zones, ribs and the rudder. None
    /// without a complete structural model (see the field docs).
    pub fn structural_surface(&self) -> Option<LiftingSurface> {
        use crate::input::json::{ChordPoint, LeadingEdgePoint};
        Some(LiftingSurface {
            deck_name: self.deck_name.clone()?,
            title: self.title.clone()?,
            role: HorizontalSurfaceRole::Tail,
            placement: Placement {
                root_leading_edge_x_m: 0.0,
                root_leading_edge_z_m: 0.0,
                incidence_deg: 0.0,
                dihedral_deg: 0.0,
            },
            planform: WingGeometry {
                chord: vec![
                    ChordPoint {
                        y_m: 0.0,
                        chord_m: self.root_chord_m,
                    },
                    ChordPoint {
                        y_m: self.height_m,
                        chord_m: self.tip_chord_m,
                    },
                ],
                tip_ellipse_length_m: None,
                leading_edge: vec![
                    LeadingEdgePoint { y_m: 0.0, x_m: 0.0 },
                    LeadingEdgePoint {
                        y_m: self.height_m,
                        x_m: self.tip_leading_edge_offset_m,
                    },
                ],
                tip_ellipse_leading_edge_offset_m: None,
                profile_cm_half: None,
            },
            lift_slope_fraction_of_2pi: self.lift_slope_fraction_of_2pi?,
            section_values: self.section_values.clone(),
            neutral_point_chord_fraction: self.neutral_point_chord_fraction,
            sweep_deg: None,
            mass_kg: self.mass_kg.unwrap_or(0.0),
            mass_cg_chord_fraction: None,
            output_station_step_m: self.output_station_step_m?,
            shear_center_chord_fraction: self.shear_center_chord_fraction,
            fuel_tanks: Vec::new(),
            fuel_density_kg_per_m3: None,
            control_surfaces: self.control_surfaces.clone(),
            alpha_distributions: Vec::new(),
            airfoil_stations: self.airfoil_stations.clone(),
            box_layout: self.box_layout.clone(),
            structure: self.structure.clone(),
            layup_zones: self.layup_zones.clone(),
            ribs: self.ribs.clone(),
            carry_through: None,
        })
    }
}

/// Allowed shape factors of a fuselage section (s / s_e): below 0.8 the
/// contour is pinched at 45 deg (a circle becomes concave near 0.71), above
/// 1.4 the corners bulge past the enclosing rectangle (a square at sqrt 2).
pub const SHAPE_FACTOR_RANGE: std::ops::RangeInclusive<f64> = 0.8..=1.4;

/// Allowed `width_scale` and `height_scale` of a fuselage station [-]: a
/// factor beyond a tenth or ten is a typing error (a length entered instead
/// of a factor).
pub const SECTION_SCALE_RANGE: std::ops::RangeInclusive<f64> = 0.1..=10.0;

/// Points of the outline closer than this are at the same station [m].
pub(super) const SAME_OUTLINE_STATION_M: f64 = 1e-6;

/// Decimals of a scaled size of a cross section [decimals of m]: without the
/// noise of the product, far below the card resolution.
const SCALED_SIZE_DECIMALS: usize = 6;

/// A size of a cross section at a station with a scale.
fn scaled(size_m: f64, scale: Option<f64>) -> f64 {
    match scale {
        Some(scale) => round_decimals(size_m * scale, SCALED_SIZE_DECIMALS),
        None => size_m,
    }
}

/// A station of the side outline with the values that count there: its own
/// numbers or those of its cross section.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OutlineStation {
    /// Fuselage station x [m].
    pub x_m: f64,
    /// z of the section axis [m] (global).
    pub axis_z_m: f64,
    /// Upper half height b above the axis [m].
    pub upper_m: f64,
    /// Lower half height b' below the axis [m].
    pub lower_m: f64,
    /// Upper shape factor; None: the value of the structure range or segment.
    pub upper_shape_factor: Option<f64>,
    /// Lower shape factor, as `upper_shape_factor`.
    pub lower_shape_factor: Option<f64>,
}

impl OutlineStation {
    fn has_shape_factor(&self) -> bool {
        self.upper_shape_factor.is_some() || self.lower_shape_factor.is_some()
    }
}

impl Fuselage {
    /// The named cross section.
    pub fn cross_section(&self, name: &str) -> Option<&FuselageCrossSection> {
        self.cross_sections.iter().find(|s| s.name == name)
    }

    /// The cross section of a point of the side outline; None without a
    /// reference or with a broken one.
    fn section_of(&self, point: &FuselageHeightPoint) -> Option<&FuselageCrossSection> {
        self.cross_section(point.cross_section.as_deref()?)
    }

    fn resolved_station(&self, point: &FuselageHeightPoint) -> Option<OutlineStation> {
        let (upper_m, lower_m, upper_shape_factor, lower_shape_factor) =
            if point.cross_section.is_some() {
                let section = self.section_of(point)?;
                (
                    scaled(section.upper_m, point.height_scale),
                    scaled(section.lower_m, point.height_scale),
                    section.upper_shape_factor,
                    section.lower_shape_factor,
                )
            } else {
                (
                    point.upper_m?,
                    point.lower_m?,
                    point.upper_shape_factor,
                    point.lower_shape_factor,
                )
            };
        Some(OutlineStation {
            x_m: point.x_m,
            axis_z_m: point.axis_z_m,
            upper_m,
            lower_m,
            upper_shape_factor,
            lower_shape_factor,
        })
    }

    /// Point `index` of the side outline with the values that count. None:
    /// no such point, or an invalid one (broken reference, height missing).
    pub fn outline_station(&self, index: usize) -> Option<OutlineStation> {
        self.resolved_station(self.height.get(index)?)
    }

    /// The side outline with the values that count, without invalid points.
    pub fn outline_stations(&self) -> Vec<OutlineStation> {
        let points = self.height.iter();
        points.filter_map(|p| self.resolved_station(p)).collect()
    }

    /// Does a station of the outline have its own shape factor, entered there
    /// or in its cross section?
    pub fn has_station_shape_factors(&self) -> bool {
        let mut stations = self.outline_stations().into_iter();
        stations.any(|s| s.has_shape_factor())
    }

    /// The half width a(x) that counts: the entered points and the width of
    /// every station with a cross section.
    pub fn half_width_table(&self) -> Cow<'_, [HalfWidthPoint]> {
        let mut table = Cow::Borrowed(self.half_width.as_slice());
        for point in &self.height {
            let Some(section) = self.section_of(point) else {
                continue;
            };
            let list = table.to_mut();
            // an entered point at the station is an input error
            list.retain(|p| (p.x_m - point.x_m).abs() >= SAME_OUTLINE_STATION_M);
            let at = list.partition_point(|p| p.x_m < point.x_m);
            let width = HalfWidthPoint {
                x_m: point.x_m,
                half_width_m: scaled(section.half_width_m, point.width_scale),
            };
            list.insert(at, width);
        }
        table
    }

    /// Half width a(x) [m] (linear; None without a table).
    pub fn half_width_at(&self, x: f64) -> Option<f64> {
        let table: Vec<(f64, f64)> = self
            .half_width_table()
            .iter()
            .map(|p| (p.x_m, p.half_width_m))
            .collect();
        interpolate(&table, x)
    }

    /// Axis z, upper and lower half height at x (linear; without the shape
    /// factors, see [`Fuselage::shape_factors_at`]).
    pub fn height_at(&self, x: f64) -> Option<OutlineStation> {
        let stations = self.outline_stations();
        let pick = |f: fn(&OutlineStation) -> f64| {
            let table: Vec<(f64, f64)> = stations.iter().map(|p| (p.x_m, f(p))).collect();
            interpolate(&table, x)
        };
        Some(OutlineStation {
            x_m: x,
            axis_z_m: pick(|p| p.axis_z_m)?,
            upper_m: pick(|p| p.upper_m)?,
            lower_m: pick(|p| p.lower_m)?,
            upper_shape_factor: None,
            lower_shape_factor: None,
        })
    }

    /// Shape factors (upper, lower) of the structure range or entered
    /// segment that contains x; None outside all of them.
    pub fn range_shape_factors_at(&self, x: f64) -> Option<(f64, f64)> {
        let ranges = self.structure.iter().flat_map(|s| &s.ranges).map(|r| {
            (
                r.x_start_m,
                r.x_end_m,
                r.upper_shape_factor,
                r.lower_shape_factor,
            )
        });
        let segments = self.segments.iter().map(|s| {
            (
                s.x_start_m,
                s.x_end_m,
                s.upper_shape_factor,
                s.lower_shape_factor,
            )
        });
        ranges
            .chain(segments)
            .find(|r| r.0 <= x && x <= r.1)
            .map(|r| (r.2, r.3))
    }

    /// Upper and lower shape factor at x: linear between the stations of
    /// the side outline; a station without a value of its own or of its
    /// cross section takes `fallback`
    /// (the factors of the structure range or segment at x), so without
    /// entries the fallback is returned unchanged.
    pub fn shape_factors_at(&self, x: f64, fallback: (f64, f64)) -> (f64, f64) {
        let stations = self.outline_stations();
        if !stations.iter().any(OutlineStation::has_shape_factor) {
            return fallback;
        }
        let pick = |f: fn(&OutlineStation) -> Option<f64>, default: f64| {
            let table: Vec<(f64, f64)> = stations
                .iter()
                .map(|p| (p.x_m, f(p).unwrap_or(default)))
                .collect();
            interpolate(&table, x).unwrap_or(default)
        };
        (
            pick(|p| p.upper_shape_factor, fallback.0),
            pick(|p| p.lower_shape_factor, fallback.1),
        )
    }

    /// Fuselage x range (nose, tail) from the outline tables.
    pub fn x_range_m(&self) -> Option<(f64, f64)> {
        let xs = self
            .half_width
            .iter()
            .map(|p| p.x_m)
            .chain(self.height.iter().map(|p| p.x_m));
        let (mut min, mut max) = (f64::INFINITY, f64::NEG_INFINITY);
        for x in xs {
            min = min.min(x);
            max = max.max(x);
        }
        (min <= max).then_some((min, max))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tolerance::FLOAT_EXACT;

    /// Between the points both read the same line; beyond the ends one stays
    /// constant and the other goes on with the slope of the end interval.
    #[test]
    fn tables_between_and_beyond_their_ends() {
        let table = [(1.0, 10.0), (2.0, 20.0), (4.0, 24.0)];
        for (x, constant, straight) in [
            (0.0, 10.0, 0.0),
            (1.0, 10.0, 10.0),
            (1.5, 15.0, 15.0),
            (2.0, 20.0, 20.0),
            (3.0, 22.0, 22.0),
            (4.0, 24.0, 24.0),
            (5.0, 24.0, 26.0),
        ] {
            assert_eq!(interpolate(&table, x), Some(constant), "{x}");
            assert_eq!(extrapolate(&table, x), straight, "{x}");
        }
    }

    /// Tapered surface: root chord 2 m, tip chord 1 m at y = 5 m, leading
    /// edge swept back 0.5 m, placed at x = 3 m, z = -0.3 m.
    fn surface(incidence_deg: f64, dihedral_deg: f64) -> SurfaceGeometry {
        SurfaceGeometry {
            planform: Planform::from_umr(&[0.0, 2.0, 5.0, 1.0], &[0.0, 0.0, 5.0, 0.5]),
            half_span_m: 5.0,
            area_m2: 0.0,
            aspect_ratio: 0.0,
            mac_m: 0.0,
            mac_y_m: 0.0,
            mac_leading_edge_local_x_m: 0.0,
            placement: Placement {
                root_leading_edge_x_m: 3.0,
                root_leading_edge_z_m: -0.3,
                incidence_deg,
                dihedral_deg,
            },
            mac_leading_edge_x_m: 0.0,
            neutral_point_x_m: 0.0,
            neutral_point_chord_fraction: 0.0,
            span_in_panel_plane: false,
            shear_center: ShearCenterLine::ChordFraction(0.3),
        }
    }

    fn assert_close(a: [f64; 3], b: [f64; 3]) {
        for k in 0..3 {
            assert!((a[k] - b[k]).abs() < FLOAT_EXACT, "{a:?} != {b:?}");
        }
    }

    #[test]
    fn global_point_flat_matches_the_outline_functions() {
        let s = surface(0.0, 0.0);
        // y = 2.5: chord 1.5 m, leading edge 0.25 m aft of the root
        assert_close(
            s.global_point(2.5, 0.3, 0.0),
            [3.0 + 0.25 + 0.45, 2.5, -0.3],
        );
        assert!((s.global_point(2.5, 0.3, 0.0)[0] - s.global_x(2.5, 0.3)).abs() < FLOAT_EXACT);
        // profile ordinate goes straight up
        assert_close(s.global_point(2.5, 0.0, 0.1), [3.25, 2.5, -0.2]);
    }

    #[test]
    fn global_point_with_incidence_and_dihedral() {
        // incidence 90 deg: the chord points down, the normal points forward
        let s = surface(90.0, 0.0);
        assert_close(s.global_point(0.0, 0.5, 0.0), [3.0, 0.0, -1.3]);
        assert_close(s.global_point(0.0, 0.0, 0.2), [3.2, 0.0, -0.3]);
        // dihedral 45 deg: the leading edge rises by y, the normal tilts inboard
        let s = surface(0.0, 45.0);
        let p = s.global_point(2.0, 0.0, 0.0);
        assert_close(p, [3.2, 2.0, -0.3 + 2.0]);
        assert!((p[2] - s.global_z(2.0)).abs() < FLOAT_EXACT);
        let h = 0.1 * std::f64::consts::FRAC_1_SQRT_2;
        assert_close(s.global_point(2.0, 0.0, 0.1), [3.2, 2.0 - h, 1.7 + h]);
    }
}
