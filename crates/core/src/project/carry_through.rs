//! Wing carry-through, canopy cutouts and sill longerons of the derived
//! fuselage sections (docs/PROJECT.md "Wing carry-through", "Canopy
//! cutout", "Sill longerons").
//!
//! * Between the two spar frames the fuselage shell sits on the wing box:
//!   its section is the outline clipped at the box upper surface (RUMP
//!   floor depth), closed at the bottom by the box upper skin (the floor
//!   shell, [`super::layup::floor_shell_steps`]). The floor depth is taken
//!   at the floor corner (the box top rises with the dihedral towards the
//!   fuselage side).
//! * In a cutout the shell above the sill is open (EINT shell 0); a sill
//!   below the axis puts the edges on the lower contour half and the
//!   opening runs over the contour start.
//! * A sill longeron puts a cap of its zone's shell on each side wall,
//!   from the sill down by its width.
//!
//! All change the partition of a station: the entries of the structure
//! range are kept where they lie outside the caps, the floor and the
//! opening; these are laid over them.

use super::airfoils;
use super::derive::{round_decimals, SurfaceGeometry, LENGTH_DECIMALS};
use super::model::{Fuselage, FuselageSegment, LiftingSurface, Project};
use crate::input::json::{ContourSection, ProfilePoint, Step};
use crate::section::contour_integral::OPENING_LAMINATE;
use crate::section::fuselage::{floor_corner_x_pct, upper_x_pct_at_height};

/// Offset of the floor ends from the floor corners towards the floor
/// [cm] (EINT offset): a corner is two coincident contour points, the
/// partition boundary lands on the floor between them and the next one.
pub const FLOOR_END_OFFSET_CM: f64 = 0.1;
/// Fixed-point passes of the floor corner (box top at the corner, corner
/// from the floor depth): the dihedral moves the box top by millimetres
/// over the corner shift, four passes settle it below the card resolution.
const CORNER_PASSES: usize = 4;
/// Decimals of the corner and opening-edge positions [% of 2a] in the
/// EINT cards (1e-4 % of a 1 m fuselage = 1 micrometre).
const POSITION_DECIMALS: usize = 4;
/// Percent per unit.
const PERCENT: f64 = 100.0;
/// Centimetres per metre.
const CM_PER_M: f64 = 100.0;
/// EINT search mode of the upper contour side (x decreasing).
const UPPER_SIDE: i64 = 1;
/// EINT search mode of the lower contour side (x increasing).
const LOWER_SIDE: i64 = 2;
/// EINT search mode in y, y decreasing (the left side wall).
const Y_FALLING: i64 = 3;
/// EINT search mode in y, y increasing (the right side wall).
const Y_RISING: i64 = 4;
/// Largest EINT section number.
const MAX_SECTIONS: usize = 20;

/// Profile neutral point passed to the wing geometry here [fraction of
/// chord]: only the planform and the placement are used (outline, box
/// top), not the neutral point.
const GEOMETRY_NEUTRAL_POINT: f64 = 0.25;

/// The wing geometry (planform and placement) for the box top.
pub fn wing_geometry(project: &Project) -> SurfaceGeometry {
    SurfaceGeometry::new(&project.components.wing, GEOMETRY_NEUTRAL_POINT)
}

/// The RUMP outline values of a derived section [m], rounded as written.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SectionShape {
    pub x_m: f64,
    pub axis_z_m: f64,
    pub half_width_m: f64,
    pub upper_m: f64,
    pub upper_shape_m: f64,
    pub lower_m: f64,
    pub lower_shape_m: f64,
}

/// The RUMP outline of a segment section at x (None outside the outline
/// tables).
pub fn section_shape(
    fuselage: &Fuselage,
    segment: &FuselageSegment,
    x: f64,
) -> Option<SectionShape> {
    let a = fuselage.half_width_at(x)?;
    let height = fuselage.height_at(x)?;
    let shape = |b: f64, factor: f64| factor * ((a * a + b * b) / 2.0).sqrt();
    let (upper_factor, lower_factor) =
        fuselage.shape_factors_at(x, (segment.upper_shape_factor, segment.lower_shape_factor));
    let r = |v: f64| round_decimals(v, LENGTH_DECIMALS);
    Some(SectionShape {
        x_m: x,
        axis_z_m: height.axis_z_m,
        half_width_m: r(a),
        upper_m: r(height.upper_m),
        upper_shape_m: r(shape(height.upper_m, upper_factor)),
        lower_m: r(height.lower_m),
        lower_shape_m: r(shape(height.lower_m, lower_factor)),
    })
}

/// Floor, opening and sill caps of a derived section.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StationCut {
    /// Floor depth below the axis [m] (rounded as written) and the right
    /// floor corner [% of 2a].
    pub floor: Option<(f64, f64)>,
    /// Sill height above the axis [m] (negative: below the axis, the
    /// edges on the lower contour half).
    pub opening: Option<f64>,
    /// Upper edge of the side openings above the axis [m] (window row: the
    /// roof above it carries); None: open to the top.
    pub roof: Option<f64>,
    /// Position in the window row.
    pub window: Option<crate::section::window_bay::WindowBay>,
    /// Sill caps: upper end above the axis [m] (the sill), cap height [m]
    /// and shell.
    pub sill: Option<SillCut>,
    /// Cutout bay of an open section (torsion by the side-wall couple).
    pub bay: Option<crate::section::fuselage::CutoutBay>,
}

/// The sill caps of a section (left and right side wall).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SillCut {
    /// Height of the upper cap end above the axis [m].
    pub top_m: f64,
    /// Cap height on the side wall [m].
    pub width_m: f64,
    /// Shell of the lay-up zone.
    pub shell: i64,
}

/// Upper ordinate [% chord] of a contour at `x_pct` [%
/// chord] (the points run from the trailing edge over the upper side to
/// the nose and back); None without a profile.
pub fn profile_upper_pct(points: &[ProfilePoint], x_pct: f64) -> Option<f64> {
    let nose = points
        .iter()
        .enumerate()
        .min_by(|a, b| a.1.x_pct.total_cmp(&b.1.x_pct))?
        .0;
    points[..=nose].windows(2).find_map(|w| {
        let (hi, lo) = (w[0], w[1]);
        (lo.x_pct <= x_pct && x_pct <= hi.x_pct).then(|| {
            let span = hi.x_pct - lo.x_pct;
            if span > 0.0 {
                lo.y_pct + (hi.y_pct - lo.y_pct) * (x_pct - lo.x_pct) / span
            } else {
                hi.y_pct
            }
        })
    })
}

/// Global z [m] of the wing upper surface at fuselage station x and span
/// station y; None outside the chord or without a profile.
pub fn wing_top_z(project: &Project, geometry: &SurfaceGeometry, x: f64, y: f64) -> Option<f64> {
    let wing = &project.components.wing;
    let (chord, x_le) = geometry.chord_at(y);
    if chord <= 0.0 {
        return None;
    }
    let fraction = (x - wing.placement.root_leading_edge_x_m - x_le) / chord;
    if !(0.0..=1.0).contains(&fraction) {
        return None;
    }
    let contour = airfoils::profile_at(project, wing, y)?;
    let upper = profile_upper_pct(&contour, fraction * PERCENT)? / PERCENT * chord;
    Some(geometry.global_point(y, fraction, upper)[2])
}

/// Floor of the carry-through section: depth below the axis (rounded as
/// written) and the right corner [% of 2a]; the box top is taken at the
/// corner.
pub fn floor_at(
    project: &Project,
    geometry: &SurfaceGeometry,
    shape: &SectionShape,
) -> Result<(f64, f64), String> {
    let SectionShape {
        x_m: x,
        half_width_m: a,
        lower_m: b_lo,
        lower_shape_m: s_lo,
        ..
    } = *shape;
    let mut y = a;
    let mut depth = 0.0;
    for _ in 0..CORNER_PASSES {
        let top = wing_top_z(project, geometry, x, y).ok_or_else(|| {
            format!("Flügel-Durchgang x = {x:.3} m: keine Flügeloberseite (Profil, Flügeltiefe) bei y = {y:.3} m")
        })?;
        depth = round_decimals(shape.axis_z_m - top, LENGTH_DECIMALS);
        let corner = floor_corner_x_pct(a, b_lo, s_lo, depth).ok_or_else(|| {
            format!(
                "Flügel-Durchgang x = {x:.3} m: Kastenoberseite z = {top:.3} m liegt nicht in der \
                 unteren Rumpfhälfte (Achse z = {:.3} m, b' = {b_lo:.3} m)",
                shape.axis_z_m
            )
        })?;
        y = corner / PERCENT * 2.0 * a;
    }
    let corner = floor_corner_x_pct(a, b_lo, s_lo, depth).expect("checked in the passes");
    Ok((depth, round_decimals(corner, POSITION_DECIMALS)))
}

/// Smallest distance of an opening edge or a cap end from the axis [m]:
/// the axis is the joint of the upper and the lower contour half (x =
/// +-50 %), where the EINT search of either side would be ambiguous; an
/// edge closer to it is moved below it by this distance (0.1 mm, far
/// below the measurement of any sill).
pub const MIN_EDGE_AXIS_DISTANCE_M: f64 = 1e-4;

/// Openings of a section in a window row: the heights of the lower and the
/// upper edge above the axis [m]; an edge outside the walls is an error.
pub fn window_edges(
    shape: &SectionShape,
    floor: Option<(f64, f64)>,
    edges_z_m: [f64; 2],
) -> Result<[f64; 2], String> {
    let [low, high] = edges_z_m.map(|z| round_decimals(z - shape.axis_z_m, LENGTH_DECIMALS));
    let bottom = floor.map_or(shape.lower_m, |(depth, _)| depth);
    if low <= -bottom || high >= shape.upper_m || high <= low {
        return Err(format!(
            "Seitenöffnung bei x = {:.3} m: Kanten z = {:.3} und {:.3} m liegen nicht (in dieser \
             Reihenfolge) zwischen {} z = {:.3} m und dem Scheitel z = {:.3} m",
            shape.x_m,
            edges_z_m[0],
            edges_z_m[1],
            if floor.is_some() {
                "dem Boden"
            } else {
                "der Rumpfunterseite"
            },
            shape.axis_z_m - bottom,
            shape.axis_z_m + shape.upper_m
        ));
    }
    Ok([low, high])
}

/// Opening of a section in the cutouts of the fuselage: the sill height
/// above the axis (negative: below it); None if no cutout covers x or the
/// sill lies above the outline. A sill at or below the bottom or the
/// floor is an error.
pub fn opening_at(
    fuselage: &Fuselage,
    shape: &SectionShape,
    floor: Option<(f64, f64)>,
) -> Result<Option<f64>, String> {
    let x = shape.x_m;
    let Some(cutout) = fuselage
        .cutouts
        .iter()
        .filter(|c| c.z_below_m.is_none())
        .find(|c| c.x_start_m <= x && x <= c.x_end_m)
    else {
        return Ok(None);
    };
    let height = round_decimals(cutout.z_above_m - shape.axis_z_m, LENGTH_DECIMALS);
    if height >= shape.upper_m {
        return Ok(None);
    }
    let bottom = floor.map_or(shape.lower_m, |(depth, _)| depth);
    if height <= -bottom {
        return Err(format!(
            "Ausschnitt {} bei x = {x:.3} m: Brüstung z = {:.3} m nicht über {} z = {:.3} m",
            cutout.name,
            cutout.z_above_m,
            if floor.is_some() {
                "dem Boden"
            } else {
                "der Rumpfunterseite"
            },
            shape.axis_z_m - bottom
        ));
    }
    Ok(Some(height))
}

/// The bays of a cutout from `x_start_m` to `x_end_m`: the frames bounding it (the last frame at or
/// ahead of its start, the first at or behind its end; the cutout end
/// itself without such a frame) and the frames inside it [m], ascending.
/// Only frames that bound cutout bays (`bounds_cutout_bays`, default all)
/// count.
pub fn cutout_bays(fuselage: &Fuselage, x_start_m: f64, x_end_m: f64) -> Vec<(f64, f64)> {
    let tolerance = crate::tolerance::DERIVED_POSITION_M;
    let frames: Vec<f64> = fuselage
        .frames
        .iter()
        .filter(|f| f.bounds_cutout_bays())
        .map(|f| f.x_m)
        .collect();
    let start = frames
        .iter()
        .copied()
        .filter(|x| *x <= x_start_m + tolerance)
        .fold(None, |a: Option<f64>, x| Some(a.map_or(x, |a| a.max(x))))
        .unwrap_or(x_start_m);
    let end = frames
        .iter()
        .copied()
        .filter(|x| *x >= x_end_m - tolerance)
        .fold(None, |a: Option<f64>, x| Some(a.map_or(x, |a| a.min(x))))
        .unwrap_or(x_end_m);
    let mut bounds = vec![start, end];
    bounds.extend(
        frames
            .iter()
            .copied()
            .filter(|x| *x > start + tolerance && *x < end - tolerance),
    );
    bounds.sort_by(f64::total_cmp);
    bounds.dedup_by(|a, b| (*a - *b).abs() < tolerance);
    bounds.windows(2).map(|w| (w[0], w[1])).collect()
}

/// Cutout bay of an open section at x of a segment: lever arm from the bay
/// middle and bay length [m] (rounded as written). A station on a frame
/// belongs to the bay on the segment's side of it. `row`: the range of the
/// window row of the station; None: of its cutout.
pub fn cutout_bay(
    fuselage: &Fuselage,
    segment: &FuselageSegment,
    x: f64,
    row: Option<(f64, f64)>,
) -> Option<crate::section::fuselage::CutoutBay> {
    let (start, end) = match row {
        Some(range) => range,
        None => fuselage
            .cutouts
            .iter()
            .filter(|c| c.z_below_m.is_none())
            .find(|c| c.x_start_m <= x && x <= c.x_end_m)
            .map(|c| (c.x_start_m, c.x_end_m))?,
    };
    // probe slightly towards the segment middle
    let middle = 0.5 * (segment.x_start_m + segment.x_end_m);
    let probe = x + BAY_PROBE_M * (middle - x).signum();
    let (a, b) = cutout_bays(fuselage, start, end)
        .into_iter()
        .find(|(a, b)| *a <= probe && probe <= *b)?;
    Some(crate::section::fuselage::CutoutBay {
        arm_m: round_decimals(x - 0.5 * (a + b), LENGTH_DECIMALS),
        length_m: round_decimals(b - a, LENGTH_DECIMALS),
    })
}

/// Step from a station towards its segment middle that picks the bay of a
/// station on a frame [m].
pub const BAY_PROBE_M: f64 = 1e-3;

/// Sill caps of a section: the sill longeron of the cutout whose x range
/// covers x (zone name, cap top above the axis and cap height [m]); None
/// without one. At an opening the cap lies along its lower edge
/// (`opening`, height above the axis).
pub fn sill_at<'a>(
    fuselage: &'a Fuselage,
    shape: &SectionShape,
    opening: Option<f64>,
) -> Option<(&'a str, f64, f64)> {
    let x = shape.x_m;
    fuselage.cutouts.iter().find_map(|c| {
        let sill = c.sill_longeron.as_ref()?;
        (sill.x_start_m <= x && x <= sill.x_end_m).then(|| {
            (
                sill.zone.as_str(),
                opening.unwrap_or_else(|| {
                    round_decimals(c.z_above_m - shape.axis_z_m, LENGTH_DECIMALS)
                }),
                sill.width_m,
            )
        })
    })
}

/// A boundary of the partition: walk parameter t (0 at the right end of
/// the axis, 50 at the top, 100 at the left end, 150 at the bottom, 200
/// back at the start) and its EINT encoding.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Mark {
    t: f64,
    mode: i64,
    pct: f64,
    offset_cm: f64,
}

/// End position of a partition entry [% of 2a] (the offset in cm along
/// x).
fn position_pct(entry: &ContourSection, half_width_m: f64) -> f64 {
    entry.chord_pct + entry.offset_cm / (2.0 * half_width_m * CM_PER_M) * PERCENT
}

/// Walk parameter of an EINT position [% of 2a] on a side.
fn walk_t(mode: i64, position_pct: f64) -> f64 {
    if mode == UPPER_SIDE {
        WALK_TOP - position_pct
    } else {
        WALK_BOTTOM + position_pct
    }
}

/// Walk parameter at the top of the contour (x = 0 on the upper side).
const WALK_TOP: f64 = 50.0;
/// Walk parameter at the bottom of the contour (x = 0 on the lower side).
const WALK_BOTTOM: f64 = 150.0;

impl Mark {
    fn new(mode: i64, pct: f64, offset_cm: f64, half_width_m: f64) -> Mark {
        let pct = round_decimals(pct, POSITION_DECIMALS);
        Mark {
            t: walk_t(
                mode,
                pct + offset_cm / (2.0 * half_width_m * CM_PER_M) * PERCENT,
            ),
            mode,
            pct,
            offset_cm,
        }
    }

    fn of(entry: &ContourSection, half_width_m: f64) -> Mark {
        Mark {
            t: walk_t(entry.search_mode, position_pct(entry, half_width_m)),
            mode: entry.search_mode,
            pct: entry.chord_pct,
            offset_cm: entry.offset_cm,
        }
    }
}

/// The contour point at the height h above the axis on the right (`right`)
/// or the left side wall; None outside the outline. Encoded as a y search
/// (EINT modes 4/3, the height in % of 2a): on the nearly vertical side
/// wall a search in x would be ill-conditioned. The walk parameter (order
/// of the boundaries) comes from the outline.
fn side_mark(shape: &SectionShape, height_m: f64, right: bool) -> Option<Mark> {
    let h = if height_m.abs() < MIN_EDGE_AXIS_DISTANCE_M {
        -MIN_EDGE_AXIS_DISTANCE_M
    } else {
        height_m
    };
    let a = shape.half_width_m;
    let (mode, x_pct) = if h > 0.0 {
        (
            UPPER_SIDE,
            upper_x_pct_at_height(a, shape.upper_m, shape.upper_shape_m, h)?,
        )
    } else {
        (
            LOWER_SIDE,
            floor_corner_x_pct(a, shape.lower_m, shape.lower_shape_m, -h)?,
        )
    };
    let x_pct = if right { x_pct } else { -x_pct };
    let pct = round_decimals(h / (2.0 * a) * PERCENT, POSITION_DECIMALS);
    Some(Mark {
        t: walk_t(mode, x_pct),
        // the right wall is walked upwards, the left one downwards
        mode: if right { Y_RISING } else { Y_FALLING },
        pct,
        offset_cm: 0.0,
    })
}

/// Pieces of the contour: each runs from the end of the previous one (t = 0
/// for the first) to its mark, with a shell.
type Pieces = Vec<(Mark, i64)>;

/// Lay `shell` over the walk interval from `start` to `end` (a start at or
/// beyond the end wraps over the contour start).
fn overlay(pieces: &mut Pieces, start: Mark, end: Mark, shell: i64) {
    if start.t > end.t {
        let last = pieces.last().expect("pieces").0;
        overlay(pieces, start, last, shell);
        let first = Mark { t: 0.0, ..start };
        overlay(pieces, first, end, shell);
        return;
    }
    let mut out: Pieces = Vec::with_capacity(pieces.len() + 2);
    out.extend(pieces.iter().filter(|p| p.0.t < start.t).copied());
    let previous = out.last().map_or(0.0, |p| p.0.t);
    if start.t > previous {
        if let Some(containing) = pieces.iter().find(|p| p.0.t >= start.t) {
            out.push((start, containing.1));
        }
    }
    let end = pieces.iter().find(|p| p.0.t == end.t).map_or(end, |p| p.0);
    out.push((end, shell));
    out.extend(pieces.iter().filter(|p| p.0.t > end.t).copied());
    *pieces = out;
}

/// Partition of a section with floor, opening and sill caps: the entries
/// of `base` (all with search mode 1 or 2, upper side first) outside them;
/// the caps on both side walls from the sill down, the floor shell between
/// the corners, the opening (shell 0) above the sill (over the contour
/// start when the sill lies below the axis); the walls up to the edges and
/// corners keep the shell of the entry that covers them. Renumbered from
/// 1.
pub fn station_partition(
    base: &[ContourSection],
    shape: &SectionShape,
    cut: &StationCut,
    floor_shell: i64,
) -> Result<Vec<ContourSection>, String> {
    if base
        .iter()
        .any(|e| e.search_mode != UPPER_SIDE && e.search_mode != LOWER_SIDE)
    {
        return Err(
            "Aufteilung (EINT) mit Suchmodus 3: Boden und Ausschnitt brauchen Modus 1 und 2".into(),
        );
    }
    let a = shape.half_width_m;
    let mut pieces: Pieces = base.iter().map(|e| (Mark::of(e, a), e.shell)).collect();
    if pieces.is_empty() {
        return Err("Aufteilung (EINT) leer".into());
    }
    let end_t = walk_t(LOWER_SIDE, PERCENT / 2.0);
    if pieces.last().is_none_or(|p| p.0.t < end_t) || pieces.windows(2).any(|w| w[1].0.t < w[0].0.t)
    {
        return Err("Aufteilung (EINT) endet nicht auf der Unterseite rechts".into());
    }
    let outside = |what: &str| format!("{what} außerhalb der Kontur");
    if let Some(sill) = cut.sill {
        let bottom = sill.top_m - sill.width_m;
        let top_right =
            side_mark(shape, sill.top_m, true).ok_or_else(|| outside("Brüstungsgurt"))?;
        let bottom_right =
            side_mark(shape, bottom, true).ok_or_else(|| outside("Brüstungsgurt"))?;
        let top_left =
            side_mark(shape, sill.top_m, false).ok_or_else(|| outside("Brüstungsgurt"))?;
        let bottom_left =
            side_mark(shape, bottom, false).ok_or_else(|| outside("Brüstungsgurt"))?;
        overlay(&mut pieces, bottom_right, top_right, sill.shell);
        overlay(&mut pieces, top_left, bottom_left, sill.shell);
    }
    if let Some((_, corner)) = cut.floor {
        let left = Mark::new(LOWER_SIDE, -corner, FLOOR_END_OFFSET_CM, a);
        let right = Mark::new(LOWER_SIDE, corner, -FLOOR_END_OFFSET_CM, a);
        overlay(&mut pieces, left, right, floor_shell);
    }
    if let Some(height) = cut.opening {
        let right = side_mark(shape, height, true).ok_or_else(|| outside("Ausschnitt"))?;
        let left = side_mark(shape, height, false).ok_or_else(|| outside("Ausschnitt"))?;
        let opening = i64::from(OPENING_LAMINATE);
        if let Some(roof) = cut.roof {
            let top = |right| side_mark(shape, roof, right).ok_or_else(|| outside("Seitenöffnung"));
            overlay(&mut pieces, right, top(true)?, opening);
            overlay(&mut pieces, top(false)?, left, opening);
        } else {
            overlay(&mut pieces, right, left, opening);
        }
    }
    // pieces of zero length (a boundary on an existing one)
    let mut previous = 0.0;
    pieces.retain(|p| {
        let keep = p.0.t > previous;
        previous = previous.max(p.0.t);
        keep
    });
    if pieces.len() > MAX_SECTIONS {
        return Err(format!(
            "Aufteilung (EINT) mit Boden/Ausschnitt/Brüstungsgurt: {} Abschnitte, höchstens {MAX_SECTIONS}",
            pieces.len()
        ));
    }
    Ok(pieces
        .iter()
        .enumerate()
        .map(|(k, (mark, shell))| ContourSection {
            number: k as i64 + 1,
            shell: *shell,
            search_mode: mark.mode,
            chord_pct: mark.pct,
            offset_cm: mark.offset_cm,
        })
        .collect())
}

/// The x of an opening edge or a cap end at the height h above the axis
/// [% of 2a, right side]: for the comments of the deck.
pub fn edge_position(shape: &SectionShape, height_m: f64) -> Option<f64> {
    let h = height_m;
    let a = shape.half_width_m;
    if h > 0.0 {
        upper_x_pct_at_height(a, shape.upper_m, shape.upper_shape_m, h)
    } else {
        floor_corner_x_pct(
            a,
            shape.lower_m,
            shape.lower_shape_m,
            (-h).max(MIN_EDGE_AXIS_DISTANCE_M),
        )
    }
    .map(|x| round_decimals(x, POSITION_DECIMALS))
}

/// The floor stack: `components.wing.carry_through.floor_stack`, else the
/// stack of the wing lay-up zone on the upper side midway between the
/// first two webs (by chordwise position). None if none applies.
pub fn floor_stack(wing: &LiftingSurface) -> Option<String> {
    if let Some(stack) = wing
        .carry_through
        .as_ref()
        .and_then(|c| c.floor_stack.clone())
    {
        return Some(stack);
    }
    let structure = super::box_layout::structure_with_spars(wing);
    let mut webs: Vec<f64> = super::frames::webs_at(&structure, 0.0)
        .iter()
        .map(|w| w.upper_chord_pct)
        .collect();
    webs.sort_by(f64::total_cmp);
    let mid = 0.5 * (webs.first()? + webs.get(1)?);
    let shell = structure
        .iter()
        .filter_map(|s| match s {
            Step::Partition(p) => Some(p.sections.iter()),
            _ => None,
        })
        .flatten()
        .filter(|e| e.search_mode == UPPER_SIDE)
        .find(|e| e.chord_pct <= mid)?
        .shell;
    wing.layup_zones
        .iter()
        .find(|z| z.shell == shell)
        .map(|z| z.stack.clone())
}

/// A wing fitting on a spar frame (right side; the left mirrors y).
#[derive(Clone, Debug, PartialEq)]
pub struct FittingPoint {
    /// Frame name.
    pub frame: String,
    /// Main spar (x, y, z transmitted) or rear spar (x, z).
    pub main: bool,
    /// Point [m] (global, right side): frame x, floor corner, box top.
    pub point_m: [f64; 3],
}

/// The fitting points on the two spar frames: frame x, the floor corner
/// of the section there and the box top at it; empty without a
/// carry-through segment.
pub fn fitting_points(project: &Project, geometry: &SurfaceGeometry) -> Vec<FittingPoint> {
    let Some(fuselage) = &project.components.fuselage else {
        return Vec::new();
    };
    let Some(segment) = fuselage.segments.iter().find(|s| {
        s.derived
            .as_ref()
            .is_some_and(|d| d.end == super::model::CantileverEnd::CarryThrough)
    }) else {
        return Vec::new();
    };
    let mut frames: Vec<_> = fuselage
        .frames
        .iter()
        .filter(|f| f.purpose == super::model::FramePurpose::SparAttachment)
        .collect();
    frames.sort_by(|a, b| a.x_m.total_cmp(&b.x_m));
    frames
        .iter()
        .enumerate()
        .filter_map(|(k, frame)| {
            let shape = section_shape(fuselage, segment, frame.x_m)?;
            let (_, corner) = floor_at(project, geometry, &shape).ok()?;
            let y = corner / PERCENT * 2.0 * shape.half_width_m;
            let z = wing_top_z(project, geometry, frame.x_m, y)?;
            Some(FittingPoint {
                frame: frame.name.clone(),
                main: k == 0,
                point_m: [frame.x_m, y, z],
            })
        })
        .collect()
}

/// Bay torque split computed on the stick model (docs/PROJECT.md "Torque
/// between the spar frames").
#[derive(Clone, Debug, PartialEq)]
pub struct BayTorqueSplit {
    /// Share of a torque arriving at the main / rear spar frame that
    /// passes the bay to the other frame [-]; None when it could not be
    /// computed (`reason`).
    pub computed: Option<[f64; 2]>,
    /// Why the split was not computed (German, diagnostics).
    pub reason: Option<String>,
}

/// Whether the build computes the bay torque split: a derived
/// carry-through segment and at least one share not given as input.
pub fn needs_bay_torque_split(project: &Project) -> bool {
    has_carry_through(project) && {
        let inputs = project
            .components
            .wing
            .carry_through
            .as_ref()
            .map_or([None; 2], super::model::CarryThrough::bay_torque_inputs);
        inputs.iter().any(Option::is_none)
    }
}

/// Whether the project has a derived carry-through segment.
pub fn has_carry_through(project: &Project) -> bool {
    let has_segment = project.components.fuselage.as_ref().is_some_and(|f| {
        f.segments.iter().any(|s| {
            s.derived
                .as_ref()
                .is_some_and(|d| d.end == super::model::CantileverEnd::CarryThrough)
        })
    });
    has_segment
}

/// The bay torque shares (torque at the main, at the rear spar frame) the
/// loads use: the input, else the share computed on the stick model,
/// else [`super::model::DEFAULT_BAY_TORQUE_FRACTION`]. The computed share
/// is clamped to 0..1 (a negative share: the bay is relieved, not loaded
/// against the torque in a check case).
pub fn bay_torque_fractions(project: &Project, derived: &super::derive::Derived) -> [f64; 2] {
    let inputs = project
        .components
        .wing
        .carry_through
        .as_ref()
        .map_or([None; 2], super::model::CarryThrough::bay_torque_inputs);
    let computed = derived.bay_torque.as_ref().and_then(|b| b.computed);
    [0, 1].map(|k| {
        inputs[k].unwrap_or_else(|| {
            computed.map_or(super::model::DEFAULT_BAY_TORQUE_FRACTION, |c| {
                round_decimals(c[k].clamp(0.0, 1.0), BAY_TORQUE_DECIMALS)
            })
        })
    })
}

/// Decimals of a computed bay torque share in the loads (0.001: far below
/// the accuracy of the stick model; keeps the decks stable against
/// round-off).
pub const BAY_TORQUE_DECIMALS: usize = 3;

/// Bay torque split from a static unit torque on the stick model with the
/// actual fitting arrangement (directions, springs): a unit moment about
/// x on the fuselage node of the main (then the rear) spar frame; the
/// wing is held at the box centre (all six DOFs; the outer wings are free
/// and take no fitting torque) or, with
/// `outer_wings_take_fitting_torque`, at both wing tips; the hinged
/// control surfaces are rigid. The share is the torque in the fuselage
/// beam element of the bay nearest the bay middle (all bay elements carry
/// the same torque: no loads between the frames), taken at its end
/// towards the loaded frame.
pub fn stick_bay_torque_split(
    built: &super::Built,
    runs: &[super::summary::DeckRun],
) -> Result<[f64; 2], String> {
    use super::modes::{build_model, ModesOptions, StickComponent};
    use crate::modal::{DOFS_PER_NODE, FIRST_ROTATION_DOF};
    let project = &built.project;
    let points = fitting_points(project, &built.derived.wing);
    let main = points
        .iter()
        .find(|f| f.main)
        .ok_or("kein Hauptholmspant")?;
    let rear = points
        .iter()
        .find(|f| !f.main)
        .ok_or("kein Hilfsholmspant")?;
    let options = ModesOptions {
        control_surfaces: Some(super::model::ControlSurfaceModel::Rigid),
        ..ModesOptions::default()
    };
    let stick = build_model(built, runs, &options)?;
    let node_of = |frame: &str| {
        stick
            .fittings
            .iter()
            .find(|f| f.frame == frame)
            .map(|f| f.fuselage_node)
            .ok_or_else(|| format!("kein Beschlag am Spant {frame} im Stabmodell"))
    };
    let (node_main, node_rear) = (node_of(&main.frame)?, node_of(&rear.frame)?);
    let mut model = stick.model;
    let x_of = |n: usize| model.nodes[n].position_m[0];
    let (x_main, x_rear) = (x_of(node_main), x_of(node_rear));
    if x_rear <= x_main {
        return Err("Holmspant-Knoten nicht in Flugrichtung geordnet".into());
    }
    // the wing support
    let wing_nodes: Vec<usize> = (0..model.nodes.len())
        .filter(|&n| stick.components.get(n) == Some(&StickComponent::Wing))
        .collect();
    let y_of = |n: usize| model.nodes[n].position_m[1];
    let outer = project
        .components
        .wing
        .carry_through
        .as_ref()
        .is_some_and(super::model::CarryThrough::outer_wings_take_fitting_torque);
    let held: Vec<usize> = if outer {
        [
            wing_nodes
                .iter()
                .copied()
                .max_by(|&a, &b| y_of(a).total_cmp(&y_of(b))),
            wing_nodes
                .iter()
                .copied()
                .min_by(|&a, &b| y_of(a).total_cmp(&y_of(b))),
        ]
        .into_iter()
        .flatten()
        .collect()
    } else {
        wing_nodes
            .iter()
            .copied()
            .min_by(|&a, &b| y_of(a).abs().total_cmp(&y_of(b).abs()))
            .into_iter()
            .collect()
    };
    if held.is_empty() {
        return Err("kein Flügelknoten im Stabmodell".into());
    }
    for node in held {
        model
            .constraints
            .extend((0..DOFS_PER_NODE).map(|dof| (node, dof)));
    }
    // the bay element nearest the bay middle
    let fuselage = |n: usize| stick.components.get(n) == Some(&StickComponent::Fuselage);
    let tolerance = crate::tolerance::DERIVED_POSITION_M;
    let middle = 0.5 * (x_main + x_rear);
    let element = (0..model.beams.len())
        .filter(|&i| {
            let b = &model.beams[i];
            fuselage(b.node_a)
                && fuselage(b.node_b)
                && [b.node_a, b.node_b]
                    .iter()
                    .all(|&n| x_of(n) >= x_main - tolerance && x_of(n) <= x_rear + tolerance)
        })
        .min_by(|&a, &b| {
            let off = |i: usize| {
                let e = &model.beams[i];
                (0.5 * (x_of(e.node_a) + x_of(e.node_b)) - middle).abs()
            };
            off(a).total_cmp(&off(b))
        })
        .ok_or("kein Rumpfelement zwischen den Holmspanten")?;
    let (k, _) = model.beam_matrices(element).map_err(|e| e.to_string())?;
    let beam = &model.beams[element];
    let (forward, aft) = if x_of(beam.node_a) <= x_of(beam.node_b) {
        (0, 1)
    } else {
        (1, 0)
    };
    let ends = [beam.node_a, beam.node_b];
    let torque_x = FIRST_ROTATION_DOF;
    let cases = [(node_main, forward), (node_rear, aft)];
    let loads: Vec<Vec<f64>> = cases
        .iter()
        .map(|&(loaded, _)| {
            let mut loads = vec![0.0; model.dof_count()];
            loads[DOFS_PER_NODE * loaded + torque_x] = 1.0;
            loads
        })
        .collect();
    let slices: Vec<&[f64]> = loads.iter().map(Vec::as_slice).collect();
    let solutions = model
        .static_displacements_many(&slices)
        .map_err(|e| e.to_string())?;
    let mut shares = [0.0; 2];
    for (k_case, (&(_, end), u)) in cases.iter().zip(&solutions).enumerate() {
        let element_u: Vec<f64> = ends
            .iter()
            .flat_map(|&n| {
                u[DOFS_PER_NODE * n..DOFS_PER_NODE * (n + 1)]
                    .iter()
                    .copied()
            })
            .collect();
        let row = DOFS_PER_NODE * end + torque_x;
        shares[k_case] = (0..2 * DOFS_PER_NODE)
            .map(|j| k[row][j] * element_u[j])
            .sum();
    }
    Ok(shares)
}
