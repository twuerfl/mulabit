//! Vortex lattice with several rows along the chord for any arrangement of
//! thin lifting surfaces, mirrored in the plane y = 0: wing, tail or canard,
//! fins on the wing tips, solved together.
//!
//! Every strip of a surface is divided into boxes along the chord. A box
//! carries a horseshoe vortex: bound vortex on its quarter-chord line,
//! trailing legs parallel to the flow (+x) to infinity; the flow is
//! tangential at the three-quarter-chord point in the middle of the box.
//! Camber, twist and deflected surfaces are angles of the boxes (linear
//! theory). References: J. Katz, A. Plotkin, "Low-Speed Aerodynamics",
//! ch. 12; R. J. Margason, J. E. Lamar, "Vortex-Lattice Fortran Program for
//! Estimating Subsonic Aerodynamic Characteristics of Complex Planforms",
//! NASA TN D-6142, 1971.
//!
//! * **Compressibility:** Prandtl-Glauert, x distances stretched by 1/beta.
//! * **Lift slope of the section** a0 instead of 2 pi: every box of a strip
//!   loses the angle beta (1/a0 - 1/(2 pi)) c_l. A strip in plane flow then
//!   has exactly the slope a0/beta, and its centre of added lift stays at
//!   the quarter chord.
//! * **Fuselage:** solved together with the surfaces
//!   ([`super::slender_body`]).
//! * **Limits:** linear, no rolling-up of the wake, no thickness.

use super::slender_body::{BoxLine, SlenderBody};
use crate::consts::PI;

type Vec3 = [f64; 3];

/// Distance from a vortex line of the own surface below which the line
/// induces nothing [m]: a point on the line itself (collinear boxes).
const CORE_RADIUS_M: f64 = 1e-9;

/// Core radius of the vortices acting on **another** surface, in mean strip
/// widths of the sending surface [-]. The legs of a canard pass close to
/// control points of the wing; without a core the result depends on how the
/// strips of both happen to lie. One radius for the whole surface: the legs
/// of neighbouring strips must still cancel. Chosen for MULABIT.
const FOREIGN_CORE_WIDTHS: f64 = 1.0;

/// Distance from the plane y = 0 below which a strip lies in it [m].
const IN_PLANE_M: f64 = 1e-9;

/// Lift slope of the thin airfoil [1/rad].
const THIN_AIRFOIL_SLOPE: f64 = 2.0 * PI;

/// Place of the bound vortex and of the control point in a box [box chord].
const BOUND_FRACTION: f64 = 0.25;
const CONTROL_FRACTION: f64 = 0.75;

/// One end of a strip.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Edge {
    /// Leading edge [m].
    pub leading_edge: Vec3,
    /// Chord, along +x [m].
    pub chord_m: f64,
}

impl Edge {
    fn at(&self, fraction: f64) -> Vec3 {
        let p = self.leading_edge;
        [p[0] + fraction * self.chord_m, p[1], p[2]]
    }
}

/// One strip of the right half, from `a` to `b`: outboard along the wing and
/// up a fin, so that a positive load acts along the normal of both.
#[derive(Clone, Debug, PartialEq)]
pub struct Strip {
    pub a: Edge,
    pub b: Edge,
    /// Unit normal across the flow: direction of the lift.
    pub normal: Vec3,
    /// Incompressible lift slope of the section [1/rad].
    pub lift_slope_per_rad: f64,
    /// Chord fractions of the row limits, from 0 to 1, rising.
    pub rows: Vec<f64>,
    /// Place of the control points between `a` and `b` [strip width]: 0.5,
    /// or with cosine spacing the half of the spacing angle
    /// ([`span_stations`]), which makes the result converge with the square
    /// of the strip count instead of linearly (C. E. Lan, "A Quasi-Vortex-
    /// Lattice Method in Thin Wing Theory", J. Aircraft 11, 1974).
    pub control_span: f64,
    /// Number of the surface (vortex core between different ones).
    pub surface: usize,
    /// Section of the fuselage that mirrors the vortices of the strip; its
    /// surface then ends at the skin of the tube there.
    pub body_section: Option<usize>,
}

impl Strip {
    /// Chord in the middle of the strip [m].
    pub fn chord_m(&self) -> f64 {
        0.5 * (self.a.chord_m + self.b.chord_m)
    }

    /// Lies in the plane of symmetry: a fin on the centre line. It is half of
    /// that fin: its image in antisymmetric flow is the other half; in
    /// symmetric flow it carries nothing.
    pub fn in_plane_of_symmetry(&self) -> bool {
        self.a.leading_edge[1].abs() < IN_PLANE_M && self.b.leading_edge[1].abs() < IN_PLANE_M
    }

    /// Width across the flow [m].
    pub fn width_m(&self) -> f64 {
        let (a, b) = (self.a.leading_edge, self.b.leading_edge);
        (b[1] - a[1]).hypot(b[2] - a[2])
    }

    /// Point at a chord fraction in the middle of the strip.
    pub fn point(&self, fraction: f64) -> Vec3 {
        self.between(fraction, 0.5)
    }

    /// Point at a chord fraction between the ends of the strip.
    fn between(&self, fraction: f64, span: f64) -> Vec3 {
        let (a, b) = (self.a.at(fraction), self.b.at(fraction));
        std::array::from_fn(|k| a[k] + span * (b[k] - a[k]))
    }
}

/// Strips over the span 0 to 1 as (inner end, control station, outer end):
/// equal steps of an angle, y = sin(theta) (dense at the outer end) or with
/// `both_ends` y = (1 - cos(theta))/2, with strip limits at the `breaks`
/// (rising, inside 0 to 1): kinks of the planform, ends of the flaps. About
/// `count` strips, at least one between two breaks.
pub fn span_stations(count: usize, both_ends: bool, breaks: &[f64]) -> Vec<[f64; 3]> {
    type Map = fn(f64) -> f64;
    let (full, at, angle): (f64, Map, Map) = if both_ends {
        (PI, |t| 0.5 * (1.0 - t.cos()), |y| (1.0 - 2.0 * y).acos())
    } else {
        (0.5 * PI, f64::sin, f64::asin)
    };
    let mut limits = vec![0.0];
    limits.extend(breaks.iter().map(|&y| angle(y)));
    limits.push(full);
    let mut stations = Vec::new();
    for piece in limits.windows(2) {
        let width = piece[1] - piece[0];
        let steps = (count as f64 * width / full).round().max(1.0) as usize;
        let theta = |k: f64| piece[0] + width * k / steps as f64;
        stations.extend((0..steps).map(|k| {
            let k = k as f64;
            [at(theta(k)), at(theta(k + 0.5)), at(theta(k + 1.0))]
        }));
    }
    stations
}

/// One box of a strip.
#[derive(Clone, Copy, Debug)]
pub struct LatticeBox {
    /// Index of its strip.
    pub strip: usize,
    /// Chord fractions of the bound vortex (point of action of the load)
    /// and of the control point.
    pub bound_fraction: f64,
    pub control_fraction: f64,
}

/// Symmetry of the loads about the plane y = 0.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Symmetry {
    /// Equal loads on both halves (along the mirrored normals).
    Symmetric,
    /// Opposite loads on the two halves.
    Antisymmetric,
}

/// The factored lattice at one Mach number.
#[derive(Clone, Debug)]
pub struct Lattice {
    pub strips: Vec<Strip>,
    pub boxes: Vec<LatticeBox>,
    /// Core radius of every strip towards other surfaces and points [m].
    cores: Vec<f64>,
    /// Prandtl-Glauert factor sqrt(1 - M^2) [-].
    beta: f64,
    body: Option<SlenderBody>,
    /// Force on the elements of the body from the unknowns, row by row, in
    /// symmetric and antisymmetric flow.
    body_forces: [Vec<f64>; 2],
    symmetric: Factors,
    antisymmetric: Factors,
}

impl Lattice {
    /// Surfaces, with or without a fuselage. None for an empty or degenerate
    /// arrangement or a Mach number outside 0 <= M < 1.
    pub fn new(strips: Vec<Strip>, body: Option<SlenderBody>, mach: f64) -> Option<Lattice> {
        if !(0.0..1.0).contains(&mach) || body.as_ref().is_some_and(|b| !b.valid()) {
            return None;
        }
        let beta = (1.0 - mach * mach).sqrt();
        let boxes: Vec<LatticeBox> = strips
            .iter()
            .enumerate()
            .flat_map(|(strip, s)| {
                s.rows.windows(2).map(move |r| LatticeBox {
                    strip,
                    bound_fraction: r[0] + BOUND_FRACTION * (r[1] - r[0]),
                    control_fraction: r[0] + CONTROL_FRACTION * (r[1] - r[0]),
                })
            })
            .collect();
        let n = boxes.len();
        let core_of = |surface: usize| {
            let widths = || strips.iter().filter(|s| s.surface == surface);
            let sum: f64 = widths().map(Strip::width_m).sum();
            FOREIGN_CORE_WIDTHS * sum / widths().count() as f64
        };
        let cores: Vec<f64> = strips.iter().map(|s| core_of(s.surface)).collect();
        let mut same = vec![0.0; n * n];
        let mut opposite = vec![0.0; n * n];
        let stretch = |p: Vec3| [p[0] / beta, p[1], p[2]];
        let vortices: Vec<(Vec3, Vec3)> = boxes
            .iter()
            .map(|b| {
                let s = &strips[b.strip];
                (
                    stretch(s.a.at(b.bound_fraction)),
                    stretch(s.b.at(b.bound_fraction)),
                )
            })
            .collect();
        for (i, at) in boxes.iter().enumerate() {
            let own = &strips[at.strip];
            let p = stretch(own.between(at.control_fraction, own.control_span));
            let mirrored = [p[0], -p[1], p[2]];
            let loss = beta * (1.0 / own.lift_slope_per_rad - 1.0 / THIN_AIRFOIL_SLOPE);
            for (j, from) in boxes.iter().enumerate() {
                let sender = &strips[from.strip];
                let core = if sender.surface == own.surface {
                    0.0
                } else {
                    cores[from.strip]
                };
                let (a, b) = vortices[j];
                let v = horseshoe(a, b, p, core);
                let m = horseshoe(a, b, mirrored, core);
                // mirror image of the vortex: v'(p) = M v(M p)
                let direct = -dot(v, own.normal);
                let image = -dot([m[0], -m[1], m[2]], own.normal);
                // c_l of the strip per circulation of one of its boxes: 2/c
                let section = if from.strip == at.strip {
                    loss * 2.0 / own.chord_m()
                } else {
                    0.0
                };
                same[i * n + j] = direct + image + section;
                opposite[i * n + j] = direct - image + section;
            }
        }
        let mut size = n;
        let mut body_forces = [Vec::new(), Vec::new()];
        if let Some(body) = &body {
            let lines: Vec<BoxLine> = boxes
                .iter()
                .map(|b| {
                    let s = &strips[b.strip];
                    // the first strip of a surface is its inner one
                    let root = strips.iter().find(|t| t.surface == s.surface).unwrap_or(s);
                    BoxLine {
                        ends: (s.a.at(b.bound_fraction), s.b.at(b.bound_fraction)),
                        normal: s.normal,
                        section: s.body_section,
                        root: [root.a.leading_edge[1], root.a.leading_edge[2]],
                    }
                })
                .collect();
            let receivers: Vec<(Vec3, Vec3)> = boxes
                .iter()
                .map(|b| {
                    let s = &strips[b.strip];
                    (s.between(b.control_fraction, s.control_span), s.normal)
                })
                .collect();
            let field = |(a, b): (Vec3, Vec3), core_of: Option<usize>, p: Vec3| {
                let core = core_of.map_or(0.0, |j| cores[boxes[j].strip]);
                horseshoe(stretch(a), stretch(b), stretch(p), core)
            };
            let flows = [&mut same, &mut opposite].into_iter().zip([1.0, -1.0]);
            for ((matrix, sign), forces) in flows.zip(&mut body_forces) {
                let coupling = body.coupling(&lines, &receivers, field, sign, beta);
                size = coupling.size;
                let mut whole = coupling.body;
                for i in 0..n {
                    for j in 0..n {
                        whole[i * size + j] = matrix[i * n + j] + coupling.images[i * n + j];
                    }
                }
                *matrix = whole;
                *forces = coupling.forces;
            }
        }
        // a fin on the centre line has no circulation in symmetric flow
        for (k, b) in boxes.iter().enumerate() {
            if strips[b.strip].in_plane_of_symmetry() {
                for i in 0..size {
                    same[i * size + k] = 0.0;
                    same[k * size + i] = 0.0;
                }
                same[k * size + k] = 1.0;
            }
        }
        Some(Lattice {
            symmetric: Factors::new(same, size)?,
            antisymmetric: Factors::new(opposite, size)?,
            cores,
            beta,
            body,
            body_forces,
            strips,
            boxes,
        })
    }

    /// Corners of a box: inner leading, outer leading, outer trailing and
    /// inner trailing edge [m].
    pub fn corners(&self, index: usize) -> [Vec3; 4] {
        let at = &self.boxes[index];
        let strip = &self.strips[at.strip];
        let row = strip.rows.partition_point(|r| *r <= at.bound_fraction);
        let (front, back) = (strip.rows[row - 1], strip.rows[row]);
        [
            strip.a.at(front),
            strip.b.at(front),
            strip.b.at(back),
            strip.a.at(back),
        ]
    }

    /// Control point of a box [m].
    pub fn control_point(&self, index: usize) -> Vec3 {
        let at = &self.boxes[index];
        let strip = &self.strips[at.strip];
        strip.between(at.control_fraction, strip.control_span)
    }

    /// Ends of the bound vortex of a box, inner first [m].
    pub fn bound_vortex(&self, index: usize) -> (Vec3, Vec3) {
        let at = &self.boxes[index];
        let strip = &self.strips[at.strip];
        (strip.a.at(at.bound_fraction), strip.b.at(at.bound_fraction))
    }

    /// Middle of every element of the fuselage on its axis [m], in the order
    /// of the forces in [`Self::loads`].
    pub fn body_points(&self) -> Vec<Vec3> {
        self.body
            .iter()
            .flat_map(|b| {
                b.slender
                    .iter()
                    .map(|e| [0.5 * (e.x0 + e.x1), 0.0, b.axis_z_m])
            })
            .collect()
    }

    /// Area of a box in the plane of its strip [m^2].
    pub fn area_m2(&self, index: usize) -> f64 {
        let at = &self.boxes[index];
        let strip = &self.strips[at.strip];
        let row = strip.rows.partition_point(|r| *r <= at.bound_fraction);
        (strip.rows[row] - strip.rows[row - 1]) * strip.chord_m() * strip.width_m()
    }

    /// Load of every box along the normal of its strip, divided by the
    /// dynamic pressure [m^2], for the angles of attack `alpha_rad` at the
    /// control points of the boxes. Behind the boxes follow the elements of
    /// the fuselage: in `alpha_rad` the angle of the flow at each of them, 0
    /// if not given; in the result the force on it, upward in symmetric and
    /// to the right in antisymmetric flow.
    pub fn loads(&self, alpha_rad: &[f64], symmetry: Symmetry) -> Vec<f64> {
        let (factors, body_forces) = match symmetry {
            Symmetry::Symmetric => (&self.symmetric, &self.body_forces[0]),
            Symmetry::Antisymmetric => (&self.antisymmetric, &self.body_forces[1]),
        };
        let n = self.boxes.len();
        let size = factors.size();
        // the elements of the tube have no flow of their own
        let mut angles = vec![0.0; size];
        angles[..n].copy_from_slice(&alpha_rad[..n]);
        if symmetry == Symmetry::Symmetric {
            for (angle, b) in angles.iter_mut().zip(&self.boxes) {
                if self.strips[b.strip].in_plane_of_symmetry() {
                    *angle = 0.0;
                }
            }
        }
        let given = &alpha_rad[n..];
        angles[size - given.len()..].copy_from_slice(given);
        let mut circulation = factors.solve(&angles);
        let on_body: Vec<f64> = body_forces
            .chunks_exact(size)
            .map(|row| row.iter().zip(&circulation).map(|(f, g)| f * g).sum())
            .collect();
        circulation.truncate(n);
        for (g, b) in circulation.iter_mut().zip(&self.boxes) {
            // Kutta-Joukowski: F / q = 2 Gamma / V * width
            *g *= 2.0 * self.strips[b.strip].width_m();
        }
        circulation.extend(on_body);
        circulation
    }

    /// Upward velocity (global z) of the surfaces, without the fuselage, at
    /// the point `at` by symmetric box loads
    /// (per dynamic pressure, from [`Self::loads`]), per free stream [-]:
    /// positive upwash. With the core of another surface, so that a point
    /// next to a trailing leg stays finite.
    pub fn upwash(&self, box_loads: &[f64], at: Vec3) -> f64 {
        let stretch = |p: Vec3| [p[0] / self.beta, p[1], p[2]];
        let p = stretch(at);
        let mirrored = [p[0], -p[1], p[2]];
        box_loads
            .iter()
            .zip(&self.boxes)
            .map(|(load, b)| {
                let s = &self.strips[b.strip];
                let ends = (
                    stretch(s.a.at(b.bound_fraction)),
                    stretch(s.b.at(b.bound_fraction)),
                );
                let circulation = load / (2.0 * s.width_m());
                let core = self.cores[b.strip];
                circulation
                    * (horseshoe(ends.0, ends.1, p, core)[2]
                        + horseshoe(ends.0, ends.1, mirrored, core)[2])
            })
            .sum()
    }

    /// Prandtl-Glauert factor sqrt(1 - M^2).
    pub fn beta(&self) -> f64 {
        self.beta
    }

    pub fn body(&self) -> Option<&SlenderBody> {
        self.body.as_ref()
    }

    /// Angles of [`Self::loads`] at 1 rad angle of attack of the airplane.
    pub fn incidence(&self) -> Vec<f64> {
        let elements = self.body.as_ref().map_or(0, |b| b.slender.len());
        let boxes = self.boxes.iter().map(|b| self.strips[b.strip].normal[2]);
        boxes.chain((0..elements).map(|_| 1.0)).collect()
    }

    /// Force on the fuselage per dynamic pressure [m^2] and its nose-up
    /// moment about x = 0 [m^3], from the loads of symmetric flow.
    pub fn body_load(&self, loads: &[f64]) -> (f64, f64) {
        let elements = self.body.iter().flat_map(|b| &b.slender);
        elements
            .zip(&loads[self.boxes.len()..])
            .fold((0.0, 0.0), |(force, moment), (e, f)| {
                (force + f, moment - f * 0.5 * (e.x0 + e.x1))
            })
    }

    /// Angles at the control points from a function of the strip index and
    /// the chord fraction.
    pub fn angles(&self, angle_rad: impl Fn(usize, f64) -> f64) -> Vec<f64> {
        self.boxes
            .iter()
            .map(|b| angle_rad(b.strip, b.control_fraction))
            .collect()
    }

    /// Induced drag of both halves per dynamic pressure [m^2] in symmetric
    /// flow with the box loads `box_loads` of [`Self::loads`], in the
    /// Trefftz plane: the circulation of every strip leaves its edges as
    /// straight vortices along the flow, D / q = -2 SUM (Gamma/V)(w_n/V)
    /// width over the right half, w_n the wash of all of them and their
    /// images along the normal of the strip (Katz and Plotkin, 8.3). The
    /// fuselage itself sheds no vortex: the circulation of the strips in
    /// `continued`, those at its skin, goes on through it to the plane of
    /// symmetry, as in lifting-line theory, instead of ending at the skin.
    pub fn induced_drag(&self, box_loads: &[f64], continued: &[usize]) -> f64 {
        let n = self.strips.len();
        let mut circulation = vec![0.0; n];
        for (load, b) in box_loads.iter().zip(&self.boxes) {
            circulation[b.strip] += load / (2.0 * self.strips[b.strip].width_m());
        }
        // vortices in the plane y-z: point and strength (about +x)
        let mut vortices: Vec<([f64; 2], f64)> = Vec::with_capacity(4 * n);
        let mut drag = 0.0;
        let mut inner: Vec<([f64; 3], f64, f64)> = Vec::new();
        for (k, (s, g)) in self.strips.iter().zip(&circulation).enumerate() {
            let (a, b) = (s.a.leading_edge, s.b.leading_edge);
            if continued.contains(&k) {
                // the inner edge moves to y = 0, where it meets its image
                vortices.push(([b[1], b[2]], *g));
                vortices.push(([-b[1], b[2]], -g));
                inner.push(([0.0, 0.5 * a[1], a[2]], *g, a[1]));
                continue;
            }
            // the sense that gives downwash between the edges of a strip
            // with lift along its normal
            vortices.push(([a[1], a[2]], -g));
            vortices.push(([b[1], b[2]], *g));
            // image on the left half, turning the other way
            vortices.push(([-a[1], a[2]], *g));
            vortices.push(([-b[1], b[2]], -g));
        }
        let wash_at = |p: [f64; 3]| {
            let mut wash = [0.0; 2];
            for (at, strength) in &vortices {
                let (dy, dz) = (p[1] - at[0], p[2] - at[1]);
                let r2 = dy * dy + dz * dz;
                if r2 > CORE_RADIUS_M * CORE_RADIUS_M {
                    // counter-clockwise about +x: (y, z) -> (-dz, dy)
                    let k = strength / (2.0 * PI * r2);
                    wash[0] -= k * dz;
                    wash[1] += k * dy;
                }
            }
            wash
        };
        // the part through the fuselage, its normal taken along z
        for (p, g, width) in &inner {
            drag -= 2.0 * g * wash_at(*p)[1] * width;
        }
        for (s, g) in self.strips.iter().zip(&circulation) {
            let wash = wash_at(s.point(0.0));
            let normal = wash[0] * s.normal[1] + wash[1] * s.normal[2];
            drag -= 2.0 * g * normal * s.width_m();
        }
        drag
    }

    /// Sums of the box loads per strip.
    pub fn strip_loads(&self, box_loads: &[f64]) -> Vec<f64> {
        self.strip_sums(box_loads, |_| 1.0)
    }

    /// Nose-up moment of the box loads per strip about the point at
    /// `chord_fraction` of the strip chord [m^3] (per dynamic pressure).
    pub fn strip_moments(&self, box_loads: &[f64], chord_fraction: f64) -> Vec<f64> {
        self.strip_sums(box_loads, |b| {
            (chord_fraction - b.bound_fraction) * self.strips[b.strip].chord_m()
        })
    }

    fn strip_sums(&self, box_loads: &[f64], weight: impl Fn(&LatticeBox) -> f64) -> Vec<f64> {
        let mut sums = vec![0.0; self.strips.len()];
        for (load, b) in box_loads.iter().zip(&self.boxes) {
            sums[b.strip] += load * weight(b);
        }
        sums
    }
}

fn dot(a: Vec3, b: Vec3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn sub(a: Vec3, b: Vec3) -> Vec3 {
    std::array::from_fn(|k| a[k] - b[k])
}

/// Velocity at `p` of a horseshoe with unit circulation: from +x infinity to
/// `a`, along the bound vortex to `b`, back to +x infinity (Biot-Savart).
/// `core`: radius [m] over which the velocity near a line is smoothed.
fn horseshoe(a: Vec3, b: Vec3, p: Vec3, core: f64) -> Vec3 {
    let (r1, r2, r0) = (sub(p, a), sub(p, b), sub(b, a));
    let (d1, d2) = (dot(r1, r1).sqrt(), dot(r2, r2).sqrt());
    let mut v = [0.0; 3];
    let c = cross(r1, r2);
    let (c2, length2) = (dot(c, c), dot(r0, r0));
    if c2 > CORE_RADIUS_M * CORE_RADIUS_M * length2 {
        let k = (dot(r0, r1) / d1 - dot(r0, r2) / d2) / (4.0 * PI * (c2 + core * core * length2));
        v = c.map(|x| x * k);
    }
    // semi-infinite legs along +x: e x r (1 + r_x/|r|) / (4 pi d^2)
    for (r, d, sign) in [(r1, d1, -1.0), (r2, d2, 1.0)] {
        let across2 = r[1] * r[1] + r[2] * r[2];
        if across2 > CORE_RADIUS_M * CORE_RADIUS_M {
            let k = sign * (1.0 + r[0] / d) / (4.0 * PI * (across2 + core * core));
            v[1] -= k * r[2];
            v[2] += k * r[1];
        }
    }
    v
}

/// LU factors with row pivoting (row by row, own code: the same bits on
/// every platform and thread count).
#[derive(Clone, Debug)]
struct Factors {
    lu: Vec<f64>,
    order: Vec<usize>,
}

impl Factors {
    /// None if singular or empty.
    fn new(mut a: Vec<f64>, n: usize) -> Option<Factors> {
        if n == 0 {
            return None;
        }
        let mut order: Vec<usize> = (0..n).collect();
        for k in 0..n {
            let pivot =
                (k..n).max_by(|&i, &j| a[i * n + k].abs().total_cmp(&a[j * n + k].abs()))?;
            if !a[pivot * n + k].is_normal() {
                return None;
            }
            if pivot != k {
                let (upper, lower) = a.split_at_mut(pivot * n);
                upper[k * n..(k + 1) * n].swap_with_slice(&mut lower[..n]);
                order.swap(k, pivot);
            }
            let (done, rest) = a.split_at_mut((k + 1) * n);
            let row = &done[k * n..];
            for target in rest.chunks_exact_mut(n) {
                let f = target[k] / row[k];
                target[k] = f;
                for (t, r) in target[k + 1..].iter_mut().zip(&row[k + 1..]) {
                    *t -= f * r;
                }
            }
        }
        Some(Factors { lu: a, order })
    }

    fn size(&self) -> usize {
        self.order.len()
    }

    fn solve(&self, b: &[f64]) -> Vec<f64> {
        let n = self.order.len();
        let mut x: Vec<f64> = self.order.iter().map(|&i| b[i]).collect();
        for i in 0..n {
            let row = &self.lu[i * n..i * n + i];
            let sum: f64 = row.iter().zip(&x).map(|(l, x)| l * x).sum();
            x[i] -= sum;
        }
        for i in (0..n).rev() {
            let row = &self.lu[i * n..(i + 1) * n];
            let sum: f64 = row[i + 1..]
                .iter()
                .zip(&x[i + 1..])
                .map(|(u, x)| u * x)
                .sum();
            x[i] = (x[i] - sum) / row[i];
        }
        x
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const UP: Vec3 = [0.0, 0.0, 1.0];

    fn even(rows: usize) -> Vec<f64> {
        (0..=rows).map(|k| k as f64 / rows as f64).collect()
    }

    /// Straight-tapered half wing: half span, root and tip chord, x of the
    /// tip leading edge; strips dense at the tip.
    fn wing(b2: f64, root: f64, tip: f64, dx: f64, strips: usize, rows: &[f64]) -> Vec<Strip> {
        let edge = |t: f64| Edge {
            leading_edge: [dx * t, b2 * t, 0.0],
            chord_m: root + (tip - root) * t,
        };
        span_stations(strips, false, &[])
            .into_iter()
            .map(|[a, control, b]| Strip {
                a: edge(a),
                b: edge(b),
                normal: UP,
                lift_slope_per_rad: 2.0 * PI,
                rows: rows.to_vec(),
                control_span: (control - a) / (b - a),
                surface: 0,
                body_section: None,
            })
            .collect()
    }

    /// Lift slope (area of the half) and x of the aerodynamic centre.
    fn slope(strips: Vec<Strip>, mach: f64) -> (f64, f64) {
        let area: f64 = strips.iter().map(|s| s.chord_m() * s.width_m()).sum();
        let lattice = Lattice::new(strips, None, mach).unwrap();
        let loads = lattice.loads(&lattice.angles(|_, _| 1.0), Symmetry::Symmetric);
        let lift: f64 = loads.iter().sum();
        let moment: f64 = loads
            .iter()
            .zip(&lattice.boxes)
            .map(|(l, b)| l * lattice.strips[b.strip].point(b.bound_fraction)[0])
            .sum();
        (lift / area, moment / lift)
    }

    /// Far ahead every wing acts like a small horseshoe with its lift:
    /// upwash = L/q / (16 pi x^2) (bound vortex twice that, less the legs);
    /// the core weakens the inner legs by about 1 %.
    /// Elliptical wing: induced drag of the lifting line,
    /// C_Di = C_L^2 / (pi A).
    #[test]
    fn induced_drag_of_the_elliptical_wing() {
        let aspect = 8.0;
        let root = 8.0 / (PI * aspect);
        let edge = |y: f64| Edge {
            leading_edge: [-0.25 * root * (1.0 - y * y).max(0.0).sqrt(), y, 0.0],
            chord_m: (root * (1.0 - y * y).max(0.0).sqrt()).max(1e-3),
        };
        let strips: Vec<Strip> = span_stations(60, false, &[])
            .into_iter()
            .map(|[a, control, b]| Strip {
                a: edge(a),
                b: edge(b),
                normal: [0.0, 0.0, 1.0],
                lift_slope_per_rad: 2.0 * PI,
                rows: even(4),
                control_span: (control - a) / (b - a),
                surface: 0,
                body_section: None,
            })
            .collect();
        let lattice = Lattice::new(strips, None, 0.0).unwrap();
        let loads = lattice.loads(&lattice.incidence(), Symmetry::Symmetric);
        let area = PI * root / 2.0;
        let lift = 2.0 * loads.iter().sum::<f64>() / area;
        let drag = lattice.induced_drag(&loads, &[]) / area;
        let elliptical = lift * lift / (PI * aspect);
        assert!(
            (drag / elliptical - 1.0).abs() < 0.02,
            "{drag} {elliptical}"
        );
    }

    #[test]
    fn upwash_far_ahead() {
        let lattice = Lattice::new(wing(1.0, 0.2, 0.2, 0.0, 10, &even(2)), None, 0.0).unwrap();
        let loads = lattice.loads(&lattice.angles(|_, _| 1.0), Symmetry::Symmetric);
        let lift = 2.0 * loads.iter().sum::<f64>();
        let x = 60.0;
        let expected = lift / (16.0 * PI * x * x);
        let upwash = lattice.upwash(&loads, [-x, 0.0, 0.0]);
        assert!(
            (upwash / expected - 1.0).abs() < 0.02,
            "{upwash} {expected}"
        );
    }

    /// Warren 12 planform (A = 2 sqrt 2, taper 1/3, leading-edge sweep
    /// 53.54 deg), the usual test case of vortex lattices: CL_alpha =
    /// 2.743/rad, CM_alpha = -3.10/rad about the apex with the mean chord 1.
    #[test]
    fn warren_12() {
        let b2 = 2f64.sqrt();
        let dx = b2 * 53.54f64.to_radians().tan();
        let (a, x) = slope(wing(b2, 1.5, 0.5, dx, 30, &even(8)), 0.0);
        assert!((a / 2.743 - 1.0).abs() < 0.01, "{a}");
        assert!((a * x / 3.10 - 1.0).abs() < 0.01, "{}", a * x);
    }

    /// Plane flow (aspect ratio 2000, middle strip): thin-airfoil theory.
    /// Flat plate: c_l = 2 pi alpha at c/4. Parabolic camber f: c_l0 =
    /// 4 pi f, c_m about c/4 = -pi f. Flap with the chord fraction E, cos
    /// theta = 2 E - 1 measured from the front: c_l = 2 (pi - theta + sin
    /// theta) delta, c_m,c/4 = -sin theta (1 - cos theta)/2 delta (Glauert).
    #[test]
    fn plane_flow() {
        const HINGE: f64 = 0.75;
        let section = |n: usize, a0: f64, mach: f64, angle: &dyn Fn(f64) -> f64| {
            let mut strips = wing(1000.0, 1.0, 1.0, 0.0, 12, &even(n));
            for s in &mut strips {
                s.lift_slope_per_rad = a0;
            }
            let lattice = Lattice::new(strips, None, mach).unwrap();
            let loads = lattice.loads(&lattice.angles(|_, x| angle(x)), Symmetry::Symmetric);
            let width = lattice.strips[0].width_m();
            (
                lattice.strip_loads(&loads)[0] / width,
                lattice.strip_moments(&loads, 0.25)[0] / width,
            )
        };
        let near = |value: f64, expected: f64, tolerance: f64| {
            assert!((value - expected).abs() < tolerance, "{value} {expected}");
        };
        let (cl, cm) = section(8, 2.0 * PI, 0.0, &|_| 1.0);
        near(cl / (2.0 * PI), 1.0, 2e-3);
        near(cm / cl, 0.0, 1e-3);
        // another lift slope, with and without compressibility: the centre
        // of the added lift stays
        for mach in [0.0, 0.6] {
            let beta = (1.0f64 - mach * mach).sqrt();
            let (cl, cm) = section(8, 5.7, mach, &|_| 1.0);
            near(cl * beta / 5.7, 1.0, 2e-3);
            near(cm / cl, 0.0, 1e-3);
        }
        // camber line z = 4 f x (1 - x): angle -dz/dx
        let f = 0.02;
        let (cl, cm) = section(8, 2.0 * PI, 0.0, &|x| -4.0 * f * (1.0 - 2.0 * x));
        near(cl / (4.0 * PI * f), 1.0, 1e-2);
        near(cm / (-PI * f), 1.0, 2e-2);
        let (cl, cm) = section(40, 2.0 * PI, 0.0, &|x| if x > HINGE { 1.0 } else { 0.0 });
        let theta = (1.0 - 2.0 * HINGE).acos();
        near(cl / (2.0 * (PI - theta + theta.sin())), 1.0, 0.02);
        near(cm / (-0.5 * theta.sin() * (1.0 - theta.cos())), 1.0, 0.02);
    }

    /// Prandtl-Glauert rule: a wing at M has 1/beta times the slope of the
    /// wing with the aspect ratio beta A and the sweep tan/beta at M = 0.
    #[test]
    fn compressibility_rule() {
        let (mach, b2, dx) = (0.6f64, 4.0, 2.0);
        let beta = (1.0 - mach * mach).sqrt();
        let (a, x) = slope(wing(b2, 1.2, 0.6, dx, 20, &even(4)), mach);
        let (b, y) = slope(wing(b2 * beta, 1.2, 0.6, dx, 20, &even(4)), 0.0);
        assert!((a * beta / b - 1.0).abs() < 1e-9, "{a} {b}");
        assert!((x - y).abs() < 1e-9, "{x} {y}");
    }

    /// Rows and strips: 4 rows give slope and centre within 0.5 % (of the
    /// slope, of the mean chord) of 12 rows, 20 strips within 1 % of 60.
    #[test]
    fn converges() {
        let at = |strips, rows| slope(wing(5.0, 1.5, 0.8, 2.0, strips, &even(rows)), 0.0);
        let chord = 1.15;
        let (fine, few) = (at(20, 12), at(20, 4));
        assert!((few.0 / fine.0 - 1.0).abs() < 5e-3, "{few:?} {fine:?}");
        assert!((few.1 - fine.1).abs() < 5e-3 * chord, "{few:?} {fine:?}");
        let (many, few) = (at(60, 4), at(20, 4));
        assert!((few.0 / many.0 - 1.0).abs() < 1e-2, "{few:?} {many:?}");
        assert!((few.1 - many.1).abs() < 1e-2 * chord, "{few:?} {many:?}");
    }

    /// A surface ahead of the wing at various heights, also in its plane:
    /// the wing loses lift behind it, and shifting the strips of the canard
    /// a little changes the result only a little (vortex core).
    #[test]
    fn canard_wash_is_smooth() {
        let lift = |canard_span: f64, height: f64| {
            let mut strips = wing(5.0, 1.2, 0.6, 0.5, 24, &even(4));
            let n = strips.len();
            strips.extend(
                wing(canard_span, 0.5, 0.5, 0.0, 12, &even(4))
                    .into_iter()
                    .map(|mut s| {
                        for e in [&mut s.a, &mut s.b] {
                            e.leading_edge[0] -= 3.0;
                            e.leading_edge[2] += height;
                        }
                        s.surface = 1;
                        s
                    }),
            );
            let lattice = Lattice::new(strips, None, 0.0).unwrap();
            let loads = lattice.loads(&lattice.angles(|_, _| 1.0), Symmetry::Symmetric);
            lattice.strip_loads(&loads)[..n].iter().sum::<f64>()
        };
        let alone = lift(1e-3, 0.0);
        for height in [0.0, 0.3] {
            let values: Vec<f64> = (0..8)
                .map(|k| lift(2.0 + 0.01 * k as f64, height))
                .collect();
            assert!(
                values.iter().all(|v| *v < 0.97 * alone),
                "{alone} {values:?}"
            );
            for pair in values.windows(2) {
                assert!((pair[1] / pair[0] - 1.0).abs() < 3e-3, "{values:?}");
            }
        }
    }
}
