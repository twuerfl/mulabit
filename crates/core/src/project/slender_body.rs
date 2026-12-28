//! The fuselage in the vortex lattice: slender body and interference tube
//! ([`crate::aero::slender_body`]) from the input
//! `aerodynamics.slender_body`, what is not entered from the outline of the
//! fuselage (docs/PROJECT.md "Fuselage in the lattice").

use super::derive::{Derived, SurfaceGeometry};
use super::model::*;
use crate::aero::slender_body::{SlenderBody, SlenderElement, TubeElement};
use crate::consts::PI;
use crate::input::json::HalfWidthPoint;

/// Halvings of the interval in which the skin of the tube lies [-].
const SKIN_SEARCH_STEPS: usize = 50;

/// Samples of the outline for its means [-].
const OUTLINE_SAMPLES: usize = 200;

/// Smallest half width of the tube, of the largest one of the outline [-]:
/// the tube needs a width also at a pointed end.
const LEAST_TUBE_WIDTH: f64 = 0.02;

/// Length of the elements of the tube [its half width]. Much shorter ones make
/// the equations badly conditioned: their doublets on the axis can hardly be
/// told apart at the skin.
const TUBE_ELEMENT_LENGTH: f64 = 1.0;

/// x range of a surface, the wing with the fins on its tips [m].
fn surface_range(project: &Project, derived: &Derived, geometry: &SurfaceGeometry) -> (f64, f64) {
    let mut range = x_range(geometry);
    if std::ptr::eq(geometry, &derived.wing) {
        let fins = project.components.wing_tip_fins();
        if let (Some((fin, _)), Some(placement)) = (fins, &derived.vertical_tail) {
            for h in [0.0, fin.height_m] {
                let (chord, x_le) = fin.chord_at(h);
                let x = placement.frame.origin_m[0] + x_le;
                range = (range.0.min(x), range.1.max(x + chord));
            }
        }
    }
    range
}

/// x range of a surface [m].
fn x_range(geometry: &SurfaceGeometry) -> (f64, f64) {
    let stations = geometry
        .planform
        .chord_pairs
        .chunks(2)
        .chain(geometry.planform.leading_edge_pairs.chunks(2))
        .map(|w| w[0].min(geometry.half_span_m));
    stations.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), y| {
        let nose = geometry.global_x(y, 0.0);
        (a.min(nose), b.max(nose + geometry.chord_at(y).0))
    })
}

/// Mean half width of the outline over the root chord. None without a
/// fuselage there.
fn width_at_root(fuselage: &Fuselage, geometry: &SurfaceGeometry) -> Option<f64> {
    let (nose, tail) = fuselage.x_range_m()?;
    let from = geometry.global_x(0.0, 0.0);
    let to = (from + geometry.chord_at(0.0).0).min(tail);
    let from = from.max(nose);
    if from >= to {
        return None;
    }
    let sum: f64 = (0..OUTLINE_SAMPLES)
        .filter_map(|k| {
            let t = (k as f64 + 0.5) / OUTLINE_SAMPLES as f64;
            fuselage.half_width_at(from + t * (to - from))
        })
        .sum();
    Some(sum / OUTLINE_SAMPLES as f64).filter(|w| *w > 0.0)
}

/// Height of the axis and height / width of the body that stands for the
/// outline: means weighted with the width squared, like the doublets.
fn mean_shape(fuselage: &Fuselage) -> Option<(f64, f64)> {
    let (nose, tail) = fuselage.x_range_m()?;
    let (mut weight, mut axis, mut height) = (0.0, 0.0, 0.0);
    for k in 0..OUTLINE_SAMPLES {
        let t = (k as f64 + 0.5) / OUTLINE_SAMPLES as f64;
        let x = nose + t * (tail - nose);
        let a = fuselage.half_width_at(x)?;
        let h = fuselage.height_at(x)?;
        weight += a * a;
        axis += a * a * (h.axis_z_m + 0.5 * (h.upper_m - h.lower_m));
        height += a * 0.5 * (h.upper_m + h.lower_m);
    }
    (weight > 0.0 && height > 0.0).then(|| (axis / weight, height / weight))
}

/// `count` equal parts of a range as stations.
fn even(from: f64, to: f64, count: u32) -> Vec<f64> {
    (0..=count)
        .map(|k| {
            if k == count {
                to
            } else {
                from + (to - from) * f64::from(k) / f64::from(count)
            }
        })
        .collect()
}

/// The body in the flow of the surfaces. None without an outline, with
/// `active: false` or input that the checks refuse.
pub fn slender_body(project: &Project, derived: &Derived) -> Option<SlenderBody> {
    let input = project
        .aerodynamics
        .slender_body
        .clone()
        .unwrap_or_default();
    if !input.active || !input.counts_valid() {
        return None;
    }
    let fuselage = project.components.fuselage.as_ref()?;
    let (nose, tail) = fuselage.x_range_m()?;
    let shape = mean_shape(fuselage)?;
    let slender: Vec<(f64, f64)> = if input.slender_stations.is_empty() {
        even(nose, tail, input.slender_elements)
            .into_iter()
            .map(|x| Some((x, fuselage.half_width_at(x)?)))
            .collect::<Option<_>>()?
    } else {
        stations(&input.slender_stations)
    };
    let tube: Vec<TubeElement> = if input.tube_stations.is_empty() {
        tube_of_outline(project, derived, fuselage, input.tube_elements)?
    } else {
        stations(&input.tube_stations)
            .windows(2)
            .map(|w| TubeElement {
                x0: w[0].0,
                x1: w[1].0,
                half_width_m: 0.5 * (w[0].1 + w[1].1),
                section: 0,
            })
            .collect()
    };
    let mut body = SlenderBody {
        axis_z_m: input.axis_z_m.unwrap_or(shape.0),
        height_to_width: input.height_to_width.unwrap_or(shape.1),
        slender: slender
            .windows(2)
            .map(|w| SlenderElement {
                x0: w[0].0,
                x1: w[1].0,
                start_m: w[0].1,
                end_m: w[1].1,
            })
            .collect(),
        tube,
        skin_angles_rad: Vec::new(),
    };
    if input.skin_angles_deg.is_empty() {
        place_skin_points(&mut body, project, derived, input.skin_points);
    } else {
        let entered = input.skin_angles_deg.iter().map(|a| a.to_radians());
        let entered: Vec<f64> = entered.collect();
        place_skin_points(&mut body, project, derived, input.skin_points);
        body.skin_angles_rad
            .iter_mut()
            .for_each(|a| a.clone_from(&entered));
    }
    body.valid().then_some(body)
}

/// Points on the skin of the tube, one list for every section. The root of
/// its surface, on the right and on the left, lies in the middle between two
/// points: next to a vortex on the skin the flow through it grows without
/// limit.
fn place_skin_points(body: &mut SlenderBody, project: &Project, derived: &Derived, count: u32) {
    let surfaces = surfaces(project, derived);
    for element in &mut body.tube {
        element.section = section_at(&surfaces, 0.5 * (element.x0 + element.x1));
    }
    body.skin_angles_rad = surfaces
        .iter()
        .map(|(_, geometry)| {
            let root = skin_station(body, geometry).filter(|y| *y > 0.0);
            let width = body.tube_half_width(geometry.global_x(0.0, 0.5));
            let angle = root.zip(width).map_or(0.0, |(y, a)| {
                let z = geometry.global_z(y) - body.axis_z_m;
                (z / body.height_to_width / a).atan2(geometry.global_y(y) / a)
            });
            skin_points(angle, count)
        })
        .collect();
}

/// About `count` points around the ellipse: both arcs between the roots at
/// `root` and pi - `root` in equal parts, a point in the middle of each.
fn skin_points(root: f64, count: u32) -> Vec<f64> {
    let upper = PI - 2.0 * root;
    let part = 2.0 * PI / f64::from(count);
    let on = |from: f64, arc: f64| {
        let n = (arc / part).round().max(1.0);
        (0..n as usize).map(move |k| from + arc * (k as f64 + 0.5) / n)
    };
    on(root, upper)
        .chain(on(PI - root, 2.0 * PI - upper))
        .collect()
}

fn stations(points: &[HalfWidthPoint]) -> Vec<(f64, f64)> {
    points.iter().map(|p| (p.x_m, p.half_width_m)).collect()
}

/// Number of the section of the body at a surface: the one farther ahead has
/// the first.
pub fn surface_section(derived: &Derived, surface: BodySurface) -> usize {
    let Some(horizontal) = &derived.horizontal_tail else {
        return 0;
    };
    let wing_first = x_range(&derived.wing).0 <= x_range(horizontal).0;
    usize::from(wing_first == (surface == BodySurface::HorizontalTail))
}

/// The surfaces from front to rear, with their x range.
fn surfaces<'a>(project: &Project, derived: &'a Derived) -> Vec<((f64, f64), &'a SurfaceGeometry)> {
    let mut out: Vec<_> = [Some(&derived.wing), derived.horizontal_tail.as_ref()]
        .into_iter()
        .flatten()
        .map(|g| (surface_range(project, derived, g), g))
        .collect();
    if surface_section(derived, BodySurface::Wing) > 0 {
        out.reverse();
    }
    out
}

/// Section at x: it begins where the surface ahead ends.
fn section_at(surfaces: &[((f64, f64), &SurfaceGeometry)], x: f64) -> usize {
    let ahead = &surfaces[..surfaces.len() - 1];
    ahead.iter().filter(|(range, _)| x > range.1).count()
}

/// Tube along fuselage and surfaces. Every section has one width, the mean of
/// the outline over the root chord of its surface.
fn tube_of_outline(
    project: &Project,
    derived: &Derived,
    fuselage: &Fuselage,
    count: Option<u32>,
) -> Option<Vec<TubeElement>> {
    let (mut from, mut to) = fuselage.x_range_m()?;
    let surfaces = surfaces(project, derived);
    for (range, _) in &surfaces {
        (from, to) = (from.min(range.0), to.max(range.1));
    }
    let start = from;
    let outline = fuselage.half_width_table();
    let largest = outline.iter().map(|p| p.half_width_m);
    let least = LEAST_TUBE_WIDTH * largest.fold(0.0, f64::max);
    let last = surfaces.len() - 1;
    let mut elements = Vec::new();
    for (section, (range, geometry)) in surfaces.iter().enumerate() {
        let end = if section == last { to } else { range.1 };
        let half_width_m = width_at_root(fuselage, geometry).unwrap_or(0.0).max(least);
        let length = end - from;
        if length <= 0.0 {
            continue;
        }
        let count = match count {
            // the entered number, shared by length
            Some(count) => (f64::from(count) * length / (to - start)).round(),
            None => (length / (TUBE_ELEMENT_LENGTH * half_width_m)).round(),
        };
        let count = count.clamp(1.0, f64::from(*SlenderBodyInput::TUBE_ELEMENTS.end())) as u32;
        for w in even(from, end, count).windows(2) {
            elements.push(TubeElement {
                x0: w[0],
                x1: w[1],
                half_width_m,
                section,
            });
        }
        from = end;
    }
    Some(elements)
}

/// Span station where a surface leaves the tube [m]: 0 for one that passes
/// above or below it, None for one inside as a whole.
pub fn skin_station(body: &SlenderBody, geometry: &SurfaceGeometry) -> Option<f64> {
    let Some(a) = body.tube_half_width(geometry.global_x(0.0, 0.5)) else {
        return Some(0.0);
    };
    let b = a * body.height_to_width;
    let inside = |y: f64| {
        let z = geometry.global_z(y) - body.axis_z_m;
        (geometry.global_y(y) / a).powi(2) + (z / b).powi(2) < 1.0
    };
    if !inside(0.0) {
        return Some(0.0);
    }
    let (mut inner, mut outer) = (0.0, geometry.half_span_m);
    if inside(outer) {
        return None;
    }
    for _ in 0..SKIN_SEARCH_STEPS {
        let middle = 0.5 * (inner + outer);
        if inside(middle) {
            inner = middle;
        } else {
            outer = middle;
        }
    }
    Some(outer)
}
