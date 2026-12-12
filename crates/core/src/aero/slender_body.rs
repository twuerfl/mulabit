// SPDX-License-Identifier: MIT OR Apache-2.0
//! Slender body with an interference tube beside lifting surfaces, steady
//! flow: method of J. P. Giesing, T. P. Kalman, W. P. Rodden, "Subsonic
//! Unsteady Aerodynamics for General Configurations", AFFDL-TR-71-5 (1971).
//!
//! Provenance: ported from rust-fea `crates/fea-aero/src/bodyaic.rs` and
//! `body.rs` (MIT OR Apache-2.0; its theory: `BODY_SPEC` 2.8 and 2.10),
//! reduced to the steady part and one body in the plane of symmetry. Changed
//! here: directions as vectors instead of angles; the boxes are the horseshoe
//! vortices of [`super::lattice`], which give the field of a box, and the
//! strength of a box is its circulation.
//!
//! * **Slender-body elements** carry the force. Their unknown is the normal
//!   wash v that they see; the doublet strength follows from the flux a^2 v
//!   through the ends (M. M. Munk, NACA Report 184).
//! * **Interference elements** are the tube around them. Doublets on the
//!   axis take away the mean flow through its skin.
//! * **Images:** the vortices of the surfaces that belong to the body are
//!   mirrored in the tube (circle theorem, L. M. Milne-Thomson, "Theoretical
//!   Hydrodynamics"); on an ellipse in the circle that touches it.
//! * **Force on the body:** doublet strengths of both kinds and the pressure
//!   gradient of the field of the surfaces.
//!
//! The body is straight, parallel to the flow, its sections are similar
//! ellipses. Chain Z (flow and force upward) answers symmetric flow, chain Y
//! (sideways) antisymmetric flow.
//!
//! * **Sections:** every surface is mirrored in its own section of the body,
//!   like bodies behind each other in the original. Added here: in the other
//!   sections a vortex through the body with the same lift takes the place of
//!   the images, because the fuselage behind a wing is no longer the tube at
//!   its root. For the same reason the doublets of a tube act in a narrower
//!   section only with the ratio of the cross sections.
//!
//! The original leaves out the images in the flow conditions of the boxes
//! themselves, against its own theory (2.8.4). They are contained here; only
//! so the result agrees with NACA Report 1307. Without them both programs give
//! the same numbers to all printed digits.
//!
//! **Limits:** linear, no separation, no thickness.

use crate::consts::PI;

type Vec3 = [f64; 3];

/// Direction across the flow (y, z).
type Across = [f64; 2];

/// Three-point Gauss rule on 0 to 1: position, weight.
const GAUSS3: [(f64, f64); 3] = [
    (0.112_701_665_379_258_3, 5.0 / 18.0),
    (0.5, 8.0 / 18.0),
    (0.887_298_334_620_741_7, 5.0 / 18.0),
];

/// Four-point Gauss rule on -1 to 1: position, weight.
const GAUSS4: [(f64, f64); 4] = [
    (-0.861_136_311_594_052_6, 0.347_854_845_137_453_9),
    (-0.339_981_043_584_856_3, 0.652_145_154_862_546_1),
    (0.339_981_043_584_856_3, 0.652_145_154_862_546_1),
    (0.861_136_311_594_052_6, 0.347_854_845_137_453_9),
];

/// Parts of the vortex line of a box, each with [`GAUSS4`], for its image [-].
const IMAGE_PARTS: usize = 4;

/// Points closer to the skin than this count as on it [-].
const SKIN_TOLERANCE: f64 = 1e-9;

/// Element of the slender body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SlenderElement {
    pub x0: f64,
    pub x1: f64,
    /// Half width at both ends [m].
    pub start_m: f64,
    pub end_m: f64,
}

impl SlenderElement {
    /// Mean half width [m].
    pub fn radius(&self) -> f64 {
        0.5 * (self.start_m + self.end_m)
    }

    fn length(&self) -> f64 {
        self.x1 - self.x0
    }
}

/// Element of the interference tube.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TubeElement {
    pub x0: f64,
    pub x1: f64,
    pub half_width_m: f64,
    /// Section of the body: number of its list in
    /// [`SlenderBody::skin_angles_rad`]; rising towards the tail.
    pub section: usize,
}

/// Body in the plane of symmetry.
#[derive(Clone, Debug, PartialEq)]
pub struct SlenderBody {
    /// Height of the axis, global z [m].
    pub axis_z_m: f64,
    /// Height / width of all sections [-].
    pub height_to_width: f64,
    /// From nose to tail, without gaps, at least two.
    pub slender: Vec<SlenderElement>,
    /// From front to rear, without gaps, at least one.
    pub tube: Vec<TubeElement>,
    /// Lists of the points on the skin of the tube: angles [rad], rising over
    /// one turn from +y towards +z, at least four. None may lie at the root
    /// of a surface.
    pub skin_angles_rad: Vec<Vec<f64>>,
}

/// Direction of the flow and of the force of the doublets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Chain {
    Z,
    Y,
}

impl Chain {
    fn normal(self) -> Across {
        match self {
            Chain::Z => [0.0, 1.0],
            Chain::Y => [1.0, 0.0],
        }
    }
}

/// Point at which a normal wash is asked, with its weight in a row.
#[derive(Clone, Copy, Debug)]
struct Sample {
    weight: f64,
    at: Vec3,
    normal: Across,
}

/// Line of doublets along the axis.
#[derive(Clone, Copy, Debug)]
struct Line {
    x0: f64,
    x1: f64,
    half_width: f64,
    /// Section of an element of the tube; None: the slender body.
    section: Option<usize>,
}

/// Doublet that the vortex line of a box leaves in the tube.
#[derive(Clone, Copy, Debug)]
pub(super) struct Image {
    at: Vec3,
    normal: Across,
    /// Strength per circulation of the box [m].
    strength: f64,
}

/// Vortex line and normal of a box.
#[derive(Clone, Copy, Debug)]
pub(super) struct BoxLine {
    pub ends: (Vec3, Vec3),
    pub normal: Vec3,
    /// Section of the body in which the surface is mirrored; None: not at all.
    pub section: Option<usize>,
    /// Place (y, z) of the inner end of the surface [m].
    pub root: Across,
}

/// Rows and columns that the body adds to the matrix of the boxes.
pub(super) struct Coupling {
    /// Boxes, elements of the tube, elements of the slender body: number of
    /// all unknowns.
    pub size: usize,
    /// Change of the matrix of the boxes by the images, row by row.
    pub images: Vec<f64>,
    /// The other rows and columns: matrix of `size` with zeros for the boxes.
    pub body: Vec<f64>,
    /// Force on every slender-body element per dynamic pressure [m^2] from
    /// the unknowns, row by row.
    pub forces: Vec<f64>,
}

/// Integrals along x of the two parts of the steady kernel, without loss of
/// digits ahead of the line; `across`: (beta r)^2.
fn antiderivatives(x: f64, across: f64) -> (f64, f64) {
    let distance = (x * x + across).sqrt();
    if x < 0.0 && across > 0.0 {
        let s = across / (distance - x);
        (s, -2.0 * s + across / distance)
    } else {
        let s = x + distance;
        (s, -2.0 * s + across / distance)
    }
}

fn dot(a: Across, b: Across) -> f64 {
    a[0] * b[0] + a[1] * b[1]
}

/// Normal wash per strength of an even line of doublets along x; `from` and
/// `to`: x of the receiver less that of the ends, `off` its place across.
fn line_kernel(
    (from, to): (f64, f64),
    off: Across,
    receiver: Across,
    sender: Across,
    beta: f64,
) -> f64 {
    let r2 = dot(off, off);
    let parallel = dot(receiver, sender);
    let through = dot(off, receiver) * dot(off, sender);
    let (a1, a2) = antiderivatives(to, beta * beta * r2);
    let (b1, b2) = antiderivatives(from, beta * beta * r2);
    -(parallel * (a1 - b1) / r2 + through * (a2 - b2) / (r2 * r2)) / (8.0 * PI * (to - from))
}

/// Normal wash per strength of a doublet at the distance `x` ahead.
fn point_kernel(x: f64, off: Across, receiver: Across, sender: Across, beta: f64) -> f64 {
    let r2 = dot(off, off);
    let parallel = dot(receiver, sender);
    let through = dot(off, receiver) * dot(off, sender);
    let across = beta * beta * r2;
    let distance = (x * x + across).sqrt();
    let reach = if x < 0.0 {
        across / (distance * (distance - x))
    } else {
        1.0 + x / distance
    };
    let bend = -2.0 * reach - x * across / distance.powi(3);
    -(parallel * reach / r2 + through * bend / (r2 * r2)) / (8.0 * PI)
}

/// Mirror image in the plane of symmetry.
fn mirror(sample: &Sample) -> Sample {
    Sample {
        at: [sample.at[0], -sample.at[1], sample.at[2]],
        normal: [-sample.normal[0], sample.normal[1]],
        ..*sample
    }
}

impl SlenderBody {
    /// Numbers with which the method works: elements in order, positive
    /// half widths (zero only at one end of an element), four skin angles.
    pub fn valid(&self) -> bool {
        fn rising(mut pairs: impl Iterator<Item = (f64, f64)>) -> bool {
            pairs.all(|(a, b)| b > a)
        }
        self.axis_z_m.is_finite()
            && self.height_to_width.is_finite()
            && self.height_to_width > 0.0
            && self.slender.len() >= 2
            && !self.tube.is_empty()
            && rising(self.slender.iter().map(|e| (e.x0, e.x1)))
            && rising(self.tube.iter().map(|e| (e.x0, e.x1)))
            && self.slender.windows(2).all(|w| w[0].x1 == w[1].x0)
            && self.tube.windows(2).all(|w| w[0].x1 == w[1].x0)
            && self
                .slender
                .iter()
                .all(|e| e.start_m >= 0.0 && e.end_m >= 0.0 && e.radius() > 0.0)
            && self.tube.iter().all(|e| e.half_width_m > 0.0)
            && self
                .tube
                .iter()
                .all(|e| e.section < self.skin_angles_rad.len())
            && self.skin_angles_rad.iter().all(|angles| {
                angles.len() >= 4
                    && rising(angles.windows(2).map(|w| (w[0], w[1])))
                    && angles[angles.len() - 1] - angles[0] < 2.0 * PI
            })
    }

    /// Half width of the tube at x; None outside.
    pub fn tube_half_width(&self, x: f64) -> Option<f64> {
        let element = self.tube.iter().find(|e| x >= e.x0 && x <= e.x1)?;
        Some(element.half_width_m)
    }

    /// Half width of the tube at x, beyond the ends of a section that of its
    /// end.
    fn half_width_in(&self, section: usize, x: f64) -> Option<f64> {
        let elements = || self.tube.iter().filter(|e| e.section == section);
        let at = elements()
            .find(|e| x <= e.x1)
            .or_else(|| elements().next_back())?;
        Some(at.half_width_m)
    }

    /// Share of the doublets of the tube that is left at x in another section:
    /// their strength goes with the cross section of the body, and a narrower
    /// tube has room for a part of it only.
    fn share_in_section(&self, line: &Line, x: f64) -> f64 {
        let here = self.section_at(x);
        match line.section.filter(|s| *s != here) {
            Some(_) => {
                let local = self.half_width_in(here, x).unwrap_or(0.0);
                (local / line.half_width).powi(2).min(1.0)
            }
            None => 1.0,
        }
    }

    /// Half width of the slender body at x; 0 outside.
    fn slender_half_width(&self, x: f64) -> f64 {
        let at = self.slender.iter().find(|e| x >= e.x0 && x <= e.x1);
        at.map_or(0.0, |e| {
            e.start_m + (x - e.x0) / e.length() * (e.end_m - e.start_m)
        })
    }

    /// Section at x.
    fn section_at(&self, x: f64) -> usize {
        let at = self.tube.iter().find(|e| x <= e.x1);
        at.or(self.tube.last()).map_or(0, |e| e.section)
    }

    /// Doublet moment of a section per a^2 and flow, against that of the
    /// circle, and force per doublet strength.
    fn polarisation(&self, chain: Chain) -> (f64, f64) {
        let h = self.height_to_width;
        match chain {
            Chain::Z => (0.5 * (1.0 + h), 1.0 / (1.0 + h)),
            Chain::Y => (0.5 * h * (1.0 + h), h / (1.0 + h)),
        }
    }

    /// Places and weights, per half width, of the doublets that give the
    /// field outside an ellipse: on the line between its foci with the
    /// density sqrt(1 - t^2). The error falls with the number of nodes as
    /// rho^(-2 n), to about 1e-6.
    fn focal_nodes(&self) -> Vec<(Across, f64)> {
        let h = self.height_to_width;
        if h == 1.0 {
            return vec![([0.0, 0.0], 1.0)];
        }
        let q = h.min(1.0 / h);
        let rho = ((1.0 + q) / (1.0 - q)).sqrt();
        let n = ((13.8 / (2.0 * rho.ln())).ceil() as usize).clamp(2, 40);
        let focus = (1.0 - h * h).abs().sqrt();
        (1..=n)
            .map(|i| {
                let angle = PI * i as f64 / (n as f64 + 1.0);
                let t = focus * angle.cos();
                let weight = angle.sin().powi(2) * 2.0 / (n as f64 + 1.0);
                (if h < 1.0 { [t, 0.0] } else { [0.0, t] }, weight)
            })
            .collect()
    }

    /// Field of a line of doublets at the samples. `inside`: the samples lie
    /// on the axis within the own tube, whose even inner field is that at the
    /// skin in the direction of the doublets.
    fn line_field(
        &self,
        nodes: &[(Across, f64)],
        samples: &[Sample],
        line: &Line,
        chain: Chain,
        inside: bool,
        beta: f64,
    ) -> f64 {
        let h = self.height_to_width;
        let sender = chain.normal();
        let mut sum = 0.0;
        let height = if chain == Chain::Z { h } else { 1.0 };
        let skin = sender.map(|v| v * line.half_width * height);
        for s in samples {
            // A point within the section sees the field at its skin. The tube
            // has one width along its wake; that of the slender body follows
            // the body, so that its growing and closing parts cancel behind it.
            let bound = if line.section.is_some() {
                line.half_width
            } else {
                self.slender_half_width(s.at[0])
            };
            let mut place = [s.at[1], s.at[2] - self.axis_z_m];
            let distance = place[0].hypot(place[1] / h);
            if inside || distance < SKIN_TOLERANCE * line.half_width {
                place = skin;
            } else if distance < bound {
                place = place.map(|v| v * bound / distance);
            }
            let range = (s.at[0] - line.x1, s.at[0] - line.x0);
            let share = self.share_in_section(line, s.at[0]);
            for &(node, weight) in nodes {
                let off = [
                    place[0] - node[0] * line.half_width,
                    place[1] - node[1] * line.half_width,
                ];
                sum += share * s.weight * weight * line_kernel(range, off, s.normal, sender, beta);
            }
        }
        sum
    }

    /// Centre (from the axis) and radius of the circle that touches the
    /// ellipse of the half width `a` with its curvature at the point nearest
    /// to `p`.
    fn touching_circle(&self, a: f64, p: Across) -> (Across, f64) {
        let h = self.height_to_width;
        let mut t = (p[1] / h).atan2(p[0]);
        for _ in 0..40 {
            let (s, c) = t.sin_cos();
            let e = [p[0] - a * c, p[1] - h * a * s];
            let f = -e[0] * a * s + e[1] * h * a * c;
            let slope = -(a * a * s * s + h * h * a * a * c * c) - e[0] * a * c - e[1] * h * a * s;
            let step = if slope.abs() > 1e-300 { f / slope } else { 0.0 };
            t -= step.clamp(-0.5, 0.5);
            if step.abs() < 1e-14 {
                break;
            }
        }
        let (s, c) = t.sin_cos();
        let radius = a * (s * s + h * h * c * c).powf(1.5) / h;
        let norm = (h * h * c * c + s * s).sqrt();
        (
            [a * c - radius * h * c / norm, h * a * s - radius * s / norm],
            radius,
        )
    }

    /// Images of the vortex line of a box in the tube. Points inside have
    /// none.
    fn images(&self, line: &BoxLine) -> Vec<Image> {
        let Some(section) = line.section else {
            return Vec::new();
        };
        let (a, b) = line.ends;
        let width = (b[1] - a[1]).hypot(b[2] - a[2]);
        let mut out = Vec::with_capacity(IMAGE_PARTS * GAUSS4.len());
        for part in 0..IMAGE_PARTS {
            for (g, weight) in GAUSS4 {
                let t = (part as f64 + 0.5 * (1.0 + g)) / IMAGE_PARTS as f64;
                let p: Vec3 = std::array::from_fn(|k| a[k] + t * (b[k] - a[k]));
                let Some(half_width) = self.half_width_in(section, p[0]) else {
                    continue;
                };
                let mut off = [p[1], p[2] - self.axis_z_m];
                let h = self.height_to_width;
                let level = (off[0] / half_width).powi(2) + (off[1] / (h * half_width)).powi(2);
                if level <= 1.0 + SKIN_TOLERANCE {
                    continue;
                }
                let (center, radius) = if h == 1.0 {
                    ([0.0, 0.0], half_width)
                } else {
                    self.touching_circle(half_width, off)
                };
                off = [off[0] - center[0], off[1] - center[1]];
                let d2 = dot(off, off);
                if d2 <= radius * radius * (1.0 + SKIN_TOLERANCE) {
                    continue;
                }
                let shrink = radius * radius / d2;
                // direction - conj(m) zeta^2 / |zeta|^2 of a doublet m at zeta
                let square = [
                    (off[0] * off[0] - off[1] * off[1]) / d2,
                    2.0 * off[0] * off[1] / d2,
                ];
                let m = [line.normal[1], -line.normal[2]];
                out.push(Image {
                    at: [
                        p[0],
                        center[0] + shrink * off[0],
                        self.axis_z_m + center[1] + shrink * off[1],
                    ],
                    normal: [
                        -(m[0] * square[0] - m[1] * square[1]),
                        -(m[0] * square[1] + m[1] * square[0]),
                    ],
                    // force of the box per dynamic pressure and circulation:
                    // twice its width
                    strength: 2.0 * width * 0.5 * weight / IMAGE_PARTS as f64 * shrink,
                });
            }
        }
        out
    }

    /// Samples of a slender-body element: the mean over its length, on the
    /// axis.
    fn slender_samples(&self, element: &SlenderElement, chain: Chain) -> Vec<Sample> {
        GAUSS3
            .iter()
            .map(|&(t, weight)| Sample {
                weight,
                at: [element.x0 + t * element.length(), 0.0, self.axis_z_m],
                normal: chain.normal(),
            })
            .collect()
    }

    /// Samples of a tube element: the first harmonic of the flow through the
    /// skin at its rear end. An even flow gives itself.
    fn tube_samples(&self, element: &TubeElement, chain: Chain) -> Vec<Sample> {
        let h = self.height_to_width;
        let angles = &self.skin_angles_rad[element.section];
        let n = angles.len();
        (0..n)
            .map(|q| {
                let before = if q == 0 {
                    angles[n - 1] - 2.0 * PI
                } else {
                    angles[q - 1]
                };
                let after = if q + 1 == n {
                    angles[0] + 2.0 * PI
                } else {
                    angles[q + 1]
                };
                let (s, c) = angles[q].sin_cos();
                let rho = (1.0 + (h * h - 1.0) * c * c).sqrt();
                let part = match chain {
                    Chain::Z => rho * s,
                    Chain::Y => rho * c / h,
                };
                let a = element.half_width_m;
                Sample {
                    weight: part * 0.5 * (after - before) / PI,
                    at: [element.x1, a * c, self.axis_z_m + h * a * s],
                    normal: [h * c / rho, s / rho],
                }
            })
            .collect()
    }

    /// Doublet strengths of the slender-body elements from the normal wash
    /// that they see, row by row: 4 pi times the change of the flux a^2 v. At
    /// both ends of the body v is extrapolated.
    fn flux(&self, chain: Chain) -> Vec<f64> {
        let n = self.slender.len();
        let moment = self.polarisation(chain).0;
        let beyond = |i: usize, j: usize| {
            let (a, b) = (self.slender[i].length(), self.slender[j].length());
            a / (a + b)
        };
        // flux behind element i from the v of two elements
        let behind = |i: usize| -> [(usize, f64); 2] {
            let a2 = self.slender[i].end_m.powi(2) * moment;
            if i + 1 < n {
                [(i, 0.5 * a2), (i + 1, 0.5 * a2)]
            } else {
                let t = beyond(i, i - 1);
                [(i, a2 * (1.0 + t)), (i - 1, -a2 * t)]
            }
        };
        let mut out = vec![0.0; n * n];
        for i in 0..n {
            for (k, flux) in behind(i) {
                out[i * n + k] += 4.0 * PI * flux;
            }
            if i == 0 {
                let a2 = self.slender[0].start_m.powi(2) * moment;
                let t = beyond(0, 1);
                out[0] -= 4.0 * PI * a2 * (1.0 + t);
                out[1] += 4.0 * PI * a2 * t;
            } else {
                for (k, flux) in behind(i - 1) {
                    out[i * n + k] -= 4.0 * PI * flux;
                }
            }
        }
        out
    }

    /// Rows and columns of the body beside the boxes `boxes` of the right
    /// half. `receivers`: point and normal of their flow conditions.
    /// `field(ends, j, p)`: velocity at p of a horseshoe vortex with unit
    /// circulation between two points, the bound vortex of box j. With j its
    /// core, without one (None) next to the images, which have none. `sign`: +1 for symmetric, -1 for antisymmetric flow.
    pub(super) fn coupling(
        &self,
        boxes: &[BoxLine],
        receivers: &[(Vec3, Vec3)],
        field: impl Fn((Vec3, Vec3), Option<usize>, Vec3) -> Vec3,
        sign: f64,
        beta: f64,
    ) -> Coupling {
        let chain = if sign > 0.0 { Chain::Z } else { Chain::Y };
        let (nb, nt, ns) = (boxes.len(), self.tube.len(), self.slender.len());
        let size = nb + nt + ns;
        let nodes = self.focal_nodes();
        let tube_lines: Vec<Line> = self
            .tube
            .iter()
            .map(|e| Line {
                x0: e.x0,
                x1: e.x1,
                half_width: e.half_width_m,
                section: Some(e.section),
            })
            .collect();
        let slender_lines: Vec<Line> = self
            .slender
            .iter()
            .map(|e| Line {
                x0: e.x0,
                x1: e.x1,
                half_width: e.radius(),
                section: None,
            })
            .collect();
        let images: Vec<Vec<Image>> = boxes.iter().map(|b| self.images(b)).collect();
        // the vortex through the body and its circulation
        let through: Vec<Option<((Vec3, Vec3), f64)>> = boxes
            .iter()
            .zip(&images)
            .map(|(b, images)| {
                let [y, z] = b.root;
                let lift: f64 = images.iter().map(|m| m.strength * m.normal[1]).sum();
                let x = 0.5 * (b.ends.0[0] + b.ends.1[0]);
                (y > 0.0 && lift != 0.0).then(|| (([x, 0.0, z], [x, y, z]), lift / (2.0 * y)))
            })
            .collect();
        let of_images = |s: &Sample, j: usize| -> f64 {
            images[j]
                .iter()
                .map(|m| {
                    let off = [s.at[1] - m.at[1], s.at[2] - m.at[2]];
                    m.strength * point_kernel(s.at[0] - m.at[0], off, s.normal, m.normal, beta)
                })
                .sum()
        };
        let both = |s: &Sample, f: &dyn Fn(&Sample) -> f64| f(s) + sign * f(&mirror(s));
        let wash = |s: &Sample, v: Vec3| -(v[1] * s.normal[0] + v[2] * s.normal[1]);
        // field of a box in its own section of the body, without the images
        let direct = |s: &Sample, j: usize| wash(s, field(boxes[j].ends, None, s.at));
        let of_through = |s: &Sample, j: usize| {
            through[j].map_or(0.0, |(ends, circulation)| {
                circulation * wash(s, field(ends, Some(j), s.at))
            })
        };
        // field of a box in another section
        let elsewhere =
            |s: &Sample, j: usize| wash(s, field(boxes[j].ends, Some(j), s.at)) + of_through(s, j);
        let mut on_boxes = vec![0.0; nb * nb];
        let mut body = vec![0.0; size * size];
        for (i, (p, normal)) in receivers.iter().enumerate() {
            let sample = Sample {
                weight: 1.0,
                at: *p,
                normal: [normal[1], normal[2]],
            };
            for j in 0..nb {
                on_boxes[i * nb + j] = if boxes[j].section == boxes[i].section {
                    both(&sample, &|s| of_images(s, j))
                } else {
                    both(&sample, &|s| of_through(s, j))
                };
            }
            let lines = tube_lines.iter().chain(&slender_lines).enumerate();
            for (j, line) in lines {
                body[i * size + nb + j] =
                    self.line_field(&nodes, &[sample], line, chain, false, beta);
            }
        }
        for (i, element) in self.tube.iter().enumerate() {
            let samples = self.tube_samples(element, chain);
            let row = (nb + i) * size;
            for j in 0..nb {
                let own = boxes[j].section == Some(element.section);
                let field = |s: &Sample| {
                    if own {
                        direct(s, j) + of_images(s, j)
                    } else {
                        elsewhere(s, j)
                    }
                };
                body[row + j] = samples.iter().map(|s| s.weight * both(s, &field)).sum();
            }
            for (j, line) in tube_lines.iter().enumerate() {
                body[row + nb + j] = self.line_field(&nodes, &samples, line, chain, false, beta);
            }
        }
        for (i, element) in self.slender.iter().enumerate() {
            let samples = self.slender_samples(element, chain);
            let row = (nb + nt + i) * size;
            let section = self.section_at(0.5 * (element.x0 + element.x1));
            for (j, b) in boxes.iter().enumerate() {
                // the body answers its own surface by the images
                if b.section != Some(section) {
                    body[row + j] = samples
                        .iter()
                        .map(|s| s.weight * both(s, &|s| elsewhere(s, j)))
                        .sum();
                }
            }
            for (j, line) in tube_lines.iter().enumerate() {
                body[row + nb + j] = self.line_field(&nodes, &samples, line, chain, true, beta);
            }
        }
        // the unknown of a slender-body element is its normal wash
        let flux = self.flux(chain);
        let first = nb + nt;
        for row in body.chunks_exact_mut(size) {
            let field = row[first..].to_vec();
            for (k, value) in row[first..].iter_mut().enumerate() {
                *value = (0..ns).map(|i| field[i] * flux[i * ns + k]).sum();
            }
        }
        for k in first..size {
            body[k * size + k] += 1.0;
        }
        let wash_of = |s: &Sample, j: usize, own: bool| {
            if own {
                both(s, &|s| direct(s, j))
            } else {
                both(s, &|s| elsewhere(s, j))
            }
        };
        let forces = self.forces(&flux, boxes, wash_of, chain);
        Coupling {
            size,
            images: on_boxes,
            body,
            forces,
        }
    }

    fn forces(
        &self,
        flux: &[f64],
        boxes: &[BoxLine],
        field: impl Fn(&Sample, usize, bool) -> f64,
        chain: Chain,
    ) -> Vec<f64> {
        let (nb, nt, ns) = (boxes.len(), self.tube.len(), self.slender.len());
        let size = nb + nt + ns;
        let (moment, force) = self.polarisation(chain);
        let mut out = vec![0.0; ns * size];
        for i in 0..ns {
            for k in 0..ns {
                out[i * size + nb + nt + k] = flux[i * ns + k] * force;
            }
        }
        // a tube element acts on the slender elements inside it, the rest on
        // the nearest end
        for (m, e) in self.tube.iter().enumerate() {
            let mut left = 1.0;
            for (k, s) in self.slender.iter().enumerate() {
                let part = ((e.x1.min(s.x1) - e.x0.max(s.x0)) / (e.x1 - e.x0)).max(0.0);
                out[k * size + nb + m] += force * part;
                left -= part;
            }
            if left > 0.0 {
                let ahead = 0.5 * (e.x0 + e.x1) < self.slender[0].x0;
                let end = if ahead { 0 } else { ns - 1 };
                out[end * size + nb + m] += force * left;
            }
        }
        // pressure gradient; for the own surface the answer of the body is as
        // large again
        for (j, b) in boxes.iter().enumerate() {
            for (k, e) in self.slender.iter().enumerate() {
                let own = b.section == Some(self.section_at(0.5 * (e.x0 + e.x1)));
                let wash = |x: f64| {
                    let sample = Sample {
                        weight: 1.0,
                        at: [x, 0.0, self.axis_z_m],
                        normal: chain.normal(),
                    };
                    field(&sample, j, own)
                };
                let factor = if own { 2.0 } else { 1.0 };
                out[k * size + j] -=
                    factor * 2.0 * moment * PI * e.radius().powi(2) * (wash(e.x1) - wash(e.x0));
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::super::lattice::{Edge, Lattice, Strip, Symmetry};
    use super::*;

    /// Ogive nose of the length `nose` and a cylinder of the radius `r`, 12
    /// skin points (cases of rust-fea).
    fn body(
        x: f64,
        nose: f64,
        cylinder: f64,
        r: f64,
        counts: (usize, usize, usize),
    ) -> SlenderBody {
        let (in_nose, behind, tubes) = counts;
        let length = nose + cylinder;
        let mut stations: Vec<(f64, f64)> = (0..=in_nose)
            .map(|k| {
                let t = k as f64 / in_nose as f64;
                (x + t * nose, r * (1.0 - (1.0 - t).powi(2)))
            })
            .collect();
        stations.extend((1..=behind).map(|k| (x + nose + cylinder * k as f64 / behind as f64, r)));
        let at = |k: usize| x + length * k as f64 / tubes as f64;
        SlenderBody {
            axis_z_m: 0.0,
            height_to_width: 1.0,
            slender: stations
                .windows(2)
                .map(|w| SlenderElement {
                    x0: w[0].0,
                    x1: w[1].0,
                    start_m: w[0].1,
                    end_m: w[1].1,
                })
                .collect(),
            tube: (0..tubes)
                .map(|k| TubeElement {
                    x0: at(k),
                    x1: at(k + 1),
                    half_width_m: r,
                    section: 0,
                })
                .collect(),
            skin_angles_rad: vec![(0..12)
                .map(|k| (15.0 + 30.0 * f64::from(k)).to_radians())
                .collect()],
        }
    }

    fn wing(from: f64, to: f64, count: usize, chord: f64, x: f64) -> Vec<Strip> {
        let edge = |k: usize| Edge {
            leading_edge: [x, from + (to - from) * k as f64 / count as f64, 0.0],
            chord_m: chord,
        };
        (0..count)
            .map(|k| Strip {
                a: edge(k),
                b: edge(k + 1),
                normal: [0.0, 0.0, 1.0],
                lift_slope_per_rad: 2.0 * PI,
                rows: (0..=8).map(|r| f64::from(r) / 8.0).collect(),
                control_span: 0.5,
                surface: 0,
                body_section: Some(0),
            })
            .collect()
    }

    /// Lift on both wing panels and on the body for 1 rad.
    fn lifts(strips: Vec<Strip>, body: Option<SlenderBody>, mach: f64) -> (f64, f64, f64) {
        let lattice = Lattice::new(strips, body, mach).unwrap();
        let loads = lattice.loads(&lattice.incidence(), Symmetry::Symmetric);
        let boxes = lattice.boxes.len();
        let (force, moment) = lattice.body_load(&loads);
        (2.0 * loads[..boxes].iter().sum::<f64>(), force, moment)
    }

    /// A body whose surface is far away: normal force 2 alpha times the base
    /// area, centre of pressure behind the nose at length less volume by base
    /// area (Munk); the ellipse follows its width.
    #[test]
    fn body_alone() {
        let far = || wing(900.0, 900.1, 1, 0.1, 0.0);
        for mach in [0.0, 0.5] {
            let ogive = body(0.0, 3.0, 9.0, 1.0, (12, 12, 8));
            let (_, force, moment) = lifts(far(), Some(ogive.clone()), mach);
            assert!((force / (2.0 * PI) - 1.0).abs() < 1e-4, "{force}");
            // volume / (pi r^2): 9 m and 8/15 of the nose
            let center = 12.0 - (9.0 + 3.0 * 8.0 / 15.0);
            assert!((-moment / force - center).abs() < 2e-3 * 12.0, "{moment}");
            let tall = SlenderBody {
                height_to_width: 1.6,
                ..ogive
            };
            let force = lifts(far(), Some(tall), mach).1;
            assert!((force / (2.0 * PI) - 1.0).abs() < 1e-4, "{force}");
        }
    }

    /// Rectangular wing of small aspect ratio on a round body, per lift of
    /// the two panels joined: lift of the panels and of both against NACA
    /// Report 1307, eqs. 14 and 21, with the tolerances of rust-fea.
    #[test]
    fn wing_and_body_of_naca_1307() {
        for (tau, mach, chord) in [
            (0.2_f64, 0.0, 4.0),
            (0.4, 0.0, 4.0),
            (0.4, 0.3, 4.0),
            (0.4, 0.0, 8.0),
            (0.5, 0.0, 8.0),
        ] {
            let count = (10.0 * (1.0 - tau)).round() as usize;
            let alone = lifts(wing(0.0, 1.0 - tau, count, chord, 0.0), None, mach).0;
            let body = body(-chord, 2.0, 3.5 * chord - 2.0, tau, (8, 24, 28));
            let (panels, on_body, _) = lifts(wing(tau, 1.0, count, chord, 0.0), Some(body), mach);
            let gap = 1.0 / tau - tau;
            let expected = 2.0 / PI
                * ((1.0 + tau.powi(4)) * (0.5 * (0.5 * gap).atan() + 0.25 * PI)
                    - tau * tau * (gap + 2.0 * tau.atan()))
                / (1.0 - tau).powi(2);
            let both = (1.0 + tau).powi(2);
            let sum = (panels + on_body - 2.0 * PI * tau * tau) / alone;
            println!(
                "{tau} {mach} {chord}: {:.4} {expected:.4} {sum:.4} {both:.4}",
                panels / alone
            );
            assert!((panels / alone / expected - 1.0).abs() < 0.05);
            assert!((sum / both - 1.0).abs() < 0.03);
        }
    }
}
