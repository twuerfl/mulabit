//! Fuselage segments derived from the structure over the whole length
//! (docs/PROJECT.md, "Fuselage structure and derived segments").
//!
//! The fuselage is entered as one structure (`components.fuselage.
//! structure`: x ranges with shells and lay-up zones). The two cantilever
//! decks follow from the frames with `purpose: "spar_attachment"`:
//!
//! * forward: free at the firewall (or engine-mount frame; without one at
//!   the first outline station with a width), clamped at the forward spar
//!   frame. The engine mount ahead of the firewall is not a fuselage beam:
//!   it introduces the engine loads at the firewall;
//! * rear: clamped at the aft spar frame, free at the tail. Its sections
//!   end at the first `tail_attachment` frame (the tail loads act behind
//!   it), without one at the last outline station with a width.
//!
//! * carry-through: between the two spar frames, the fuselage on the
//!   wing box, supported by the spar fittings (docs/PROJECT.md "Wing
//!   carry-through"); its sections are clipped by the box upper skin.
//!
//! With one spar frame the forward and rear segments are clamped at it
//! and there is no carry-through segment. The sections are the ends, both
//! clamp stations, every frame in between, the explicit stations and
//! equally spaced stations of at most `section_spacing_m` between them.

use super::derive::{round_decimals, LENGTH_DECIMALS};
use super::model::{
    CantileverEnd, DerivedSegment, FramePurpose, Fuselage, FuselageSegment, FuselageStation,
    FuselageStructure, Project,
};
use crate::input::json::InputError;

/// Largest distance between generated cross sections [m] without
/// `section_spacing_m`: four to six sections over a light-aircraft
/// tail boom, the scale on which the bending moment changes its slope.
pub const DEFAULT_SECTION_SPACING_M: f64 = 0.5;
/// Name of the derived forward segment (load cases, owner keys).
pub const FORWARD_SEGMENT_NAME: &str = "forward";
/// Name of the derived rear segment.
pub const REAR_SEGMENT_NAME: &str = "rear";
/// Suffix of the forward deck name after the stem.
pub const FORWARD_DECK_SUFFIX: &str = "_VORN";
/// Name of the derived carry-through segment.
pub const CARRY_THROUGH_SEGMENT_NAME: &str = "carry_through";
/// Suffix of the carry-through deck name after the stem.
pub const CARRY_THROUGH_DECK_SUFFIX: &str = "_MITTE";
/// Suffix of the default stem after the wing deck name.
pub const DEFAULT_STEM_SUFFIX: &str = "_RUMPF";
/// Stations closer than this merge into one [m]: the card resolution of
/// the RUMP x (1 mm).
const STATION_MERGE_M: f64 = 1e-3;
/// A section counts as inside a range within this distance [m]: the derived
/// sections are rounded to [`LENGTH_DECIMALS`] (1 mm), so a frame at a
/// fraction of a millimetre gives a section up to half of that beyond the
/// end of its range.
const RANGE_TOLERANCE_M: f64 = 0.5e-3 + 1e-6;
/// Path of the structure in the project file.
const PATH: &str = "components.fuselage.structure";

/// Derive the fuselage segments of a project in place. Without a fuselage
/// `structure` nothing changes (manual segments). Returns the input
/// errors (German).
pub fn resolve(project: &mut Project) -> Vec<InputError> {
    let wing_deck = project.components.wing.deck_name.clone();
    let Some(fuselage) = project.components.fuselage.as_mut() else {
        return Vec::new();
    };
    let Some(structure) = fuselage.structure.clone() else {
        return Vec::new();
    };
    if fuselage.segments.iter().any(|s| s.derived.is_none()) {
        return vec![InputError::new(
            "components.fuselage.segments",
            "Rumpf: entweder `segments` (von Hand) oder `structure` (Segmente abgeleitet) angeben, nicht beides",
        )];
    }
    match derive_segments(fuselage, &structure, &wing_deck) {
        Ok(segments) => {
            fuselage.segments = segments;
            Vec::new()
        }
        Err(errors) => {
            fuselage.segments.clear();
            errors
        }
    }
}

/// The project with derived fuselage segments (a copy only if there is
/// something to derive) and the derivation errors.
pub fn resolved(project: &Project) -> (std::borrow::Cow<'_, Project>, Vec<InputError>) {
    let has_structure = project
        .components
        .fuselage
        .as_ref()
        .is_some_and(|f| f.structure.is_some());
    if !has_structure {
        return (std::borrow::Cow::Borrowed(project), Vec::new());
    }
    let mut copy = project.clone();
    let errors = resolve(&mut copy);
    (std::borrow::Cow::Owned(copy), errors)
}

/// The derived segments: rear, forward (the deck order of manual
/// projects) and, with two spar frames, the carry-through.
pub fn derive_segments(
    fuselage: &Fuselage,
    structure: &FuselageStructure,
    wing_deck: &str,
) -> Result<Vec<FuselageSegment>, Vec<InputError>> {
    let mut errors = Vec::new();
    let mut spars: Vec<_> = fuselage
        .frames
        .iter()
        .filter(|f| f.purpose == FramePurpose::SparAttachment)
        .collect();
    spars.sort_by(|a, b| a.x_m.total_cmp(&b.x_m));
    let (forward_clamp, rear_clamp) = match spars.as_slice() {
        [] => {
            return Err(vec![InputError::new(
                "components.fuselage.frames",
                "kein Spant mit purpose „spar_attachment“: die Einspannungen der Rumpfsegmente \
                 (Hauptholm- und Hilfsholmanschluss) fehlen",
            )])
        }
        [one] => (*one, *one),
        [forward, rear] => (*forward, *rear),
        more => {
            return Err(vec![InputError::new(
                "components.fuselage.frames",
                format!(
                    "{} Spante mit purpose „spar_attachment“ ({}): für die Ableitung der \
                     Rumpfsegmente genau zwei (vorderer und hinterer Holmanschluss)",
                    more.len(),
                    more.iter()
                        .map(|f| f.name.as_str())
                        .collect::<Vec<_>>()
                        .join(", ")
                ),
            )])
        }
    };
    let Some((nose, tail)) = fuselage.x_range_m() else {
        return Err(vec![InputError::new(
            "components.fuselage.half_width",
            "Rumpfumriss fehlt: ohne a(x) und Höhen keine Rumpfsegmente",
        )]);
    };
    let spacing = structure
        .section_spacing_m
        .unwrap_or(DEFAULT_SECTION_SPACING_M);
    if spacing <= 0.0 {
        errors.push(InputError::new(
            format!("{PATH}.section_spacing_m"),
            "muss > 0 sein",
        ));
    }
    if structure.ranges.is_empty() {
        errors.push(InputError::new(
            format!("{PATH}.ranges"),
            "mindestens ein Strukturbereich nötig",
        ));
    }
    for (i, range) in structure.ranges.iter().enumerate() {
        if range.x_end_m <= range.x_start_m {
            errors.push(InputError::new(
                format!("{PATH}.ranges[{i}]"),
                format!(
                    "x_end_m = {} muss hinter x_start_m = {} liegen",
                    range.x_end_m, range.x_start_m
                ),
            ));
        }
    }
    if !errors.is_empty() {
        return Err(errors);
    }
    let widths: Vec<f64> = fuselage
        .half_width_table()
        .iter()
        .filter(|p| p.half_width_m > 0.0)
        .map(|p| p.x_m)
        .collect();
    let first_wide = widths.first().copied().unwrap_or(nose);
    let last_wide = widths.last().copied().unwrap_or(tail);
    let free_forward = fuselage
        .frames
        .iter()
        .filter(|f| {
            matches!(
                f.purpose,
                FramePurpose::Firewall | FramePurpose::EngineMount
            ) && f.x_m < forward_clamp.x_m
        })
        .map(|f| f.x_m)
        .max_by(f64::total_cmp)
        .unwrap_or(first_wide);
    let free_rear = fuselage
        .frames
        .iter()
        .filter(|f| f.purpose == FramePurpose::TailAttachment && f.x_m > rear_clamp.x_m)
        .map(|f| f.x_m)
        .min_by(f64::total_cmp)
        .unwrap_or(last_wide);
    let stem = structure
        .deck_name_stem
        .clone()
        .unwrap_or_else(|| format!("{wing_deck}{DEFAULT_STEM_SUFFIX}"));
    // the segments and their sections on the same grid: the cards hold
    // whole millimetres, a frame need not
    let grid = |x: f64| round_decimals(x, LENGTH_DECIMALS);
    let (free_forward, free_rear) = (grid(free_forward), grid(free_rear));
    let (forward_x, rear_x) = (grid(forward_clamp.x_m), grid(rear_clamp.x_m));
    let mut segments = Vec::new();
    let mut parts = vec![
        (
            CantileverEnd::Rear,
            rear_x,
            free_rear,
            rear_x,
            tail,
            rear_clamp,
        ),
        (
            CantileverEnd::Forward,
            free_forward,
            forward_x,
            free_forward,
            forward_x,
            forward_clamp,
        ),
    ];
    if rear_x - forward_x >= STATION_MERGE_M {
        parts.push((
            CantileverEnd::CarryThrough,
            forward_x,
            rear_x,
            forward_x,
            rear_x,
            rear_clamp,
        ));
    }
    for (end, from, to, x_start, x_end, clamp) in parts {
        let (name, label, deck_name) = match end {
            CantileverEnd::Forward => (
                FORWARD_SEGMENT_NAME,
                "vorn",
                format!("{stem}{FORWARD_DECK_SUFFIX}"),
            ),
            CantileverEnd::Rear => (REAR_SEGMENT_NAME, "hinten", stem.clone()),
            CantileverEnd::CarryThrough => (
                CARRY_THROUGH_SEGMENT_NAME,
                "Flügel-Durchgang",
                format!("{stem}{CARRY_THROUGH_DECK_SUFFIX}"),
            ),
        };
        if to - from < STATION_MERGE_M {
            errors.push(InputError::new(
                "components.fuselage.frames",
                format!(
                    "Rumpfsegment {label}: kein Bereich zwischen x = {from:.3} und {to:.3} m \
                     (Einspannung am Spant „{}“)",
                    clamp.name
                ),
            ));
            continue;
        }
        let sections = stations(fuselage, structure, from, to, spacing);
        let (first, last) = (sections[0].x_m, sections[sections.len() - 1].x_m);
        let Some(range) = structure.ranges.iter().position(|r| {
            r.x_start_m - RANGE_TOLERANCE_M <= first && last <= r.x_end_m + RANGE_TOLERANCE_M
        }) else {
            errors.push(InputError::new(
                format!("{PATH}.ranges"),
                format!(
                    "Rumpfsegment {label} (Querschnitte x = {first:.3} … {last:.3} m) liegt in \
                     keinem Strukturbereich ganz"
                ),
            ));
            continue;
        };
        let source = &structure.ranges[range];
        segments.push(FuselageSegment {
            name: name.into(),
            deck_name,
            x_start_m: x_start,
            x_end_m: x_end,
            upper_shape_factor: source.upper_shape_factor,
            lower_shape_factor: source.lower_shape_factor,
            sections,
            summary: true,
            structure: source.steps(),
            layup_zones: source.layup_zones.clone(),
            derived: Some(DerivedSegment {
                range,
                end,
                clamp_frame: clamp.name.clone(),
                clamp_x_m: grid(clamp.x_m),
            }),
        });
    }
    if errors.is_empty() {
        Ok(segments)
    } else {
        Err(errors)
    }
}

/// Cross sections of a cantilever from `from` to `to`: both ends, the
/// frames and explicit stations in between, equal subdivisions of at most
/// `spacing`. Print options come from the explicit stations; a generated
/// station switches an option set ahead of it off again.
fn stations(
    fuselage: &Fuselage,
    structure: &FuselageStructure,
    from: f64,
    to: f64,
    spacing: f64,
) -> Vec<FuselageStation> {
    let inside = |x: f64| x > from + STATION_MERGE_M && x < to - STATION_MERGE_M;
    let mut fixed: Vec<f64> = vec![from, to];
    fixed.extend(fuselage.frames.iter().map(|f| f.x_m).filter(|&x| inside(x)));
    fixed.extend(
        structure
            .sections
            .iter()
            .map(|s| s.x_m)
            .filter(|&x| inside(x)),
    );
    fixed.extend(
        super::window_row::post_stations(fuselage)
            .into_iter()
            .filter(|&x| inside(x)),
    );
    fixed.sort_by(f64::total_cmp);
    fixed.dedup_by(|b, a| (*b - *a).abs() < STATION_MERGE_M);
    let mut xs = Vec::new();
    for pair in fixed.windows(2) {
        let gap = pair[1] - pair[0];
        let count = (gap / spacing - 1e-9).ceil().max(1.0) as usize;
        for k in 0..count {
            xs.push(round_decimals(
                pair[0] + gap * k as f64 / count as f64,
                LENGTH_DECIMALS,
            ));
        }
    }
    xs.push(round_decimals(to, LENGTH_DECIMALS));
    let mut torsion_detail = false;
    xs.into_iter()
        .map(|x| {
            let explicit = structure
                .sections
                .iter()
                .find(|s| (s.x_m - x).abs() < STATION_MERGE_M);
            match explicit {
                Some(s) => {
                    if let Some(on) = s.torsion_detail {
                        torsion_detail = on;
                    }
                    FuselageStation { x_m: x, ..*s }
                }
                None => {
                    let station = FuselageStation {
                        x_m: x,
                        torsion_detail: torsion_detail.then_some(false),
                        straight_contour: false,
                        contour_points: None,
                    };
                    torsion_detail = false;
                    station
                }
            }
        })
        .collect()
}
