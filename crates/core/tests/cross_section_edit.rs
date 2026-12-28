//! Named fuselage cross sections by hand: made from a station, assigned,
//! changed for all stations or only here.

#[path = "common/starship_outline.rs"]
mod starship_outline;

use mulabit_core::project::cross_section_edit::{
    add_from_station, assign, edit_station, other_uses, other_uses_changed, set, set_scale,
    value_range, SectionScale, StationChange, StationSize,
};
use mulabit_core::project::definition_edit::{Place, Scope};
use mulabit_core::project::geometry_drag::{dimensions, drag_moves, start_values, Plane};
use mulabit_core::project::geometry_edit::{GeometryField, GeometryItem};
use mulabit_core::project::{self, Fuselage, Project};
use std::path::PathBuf;

const STARSHIP: &str = "starship/STARSHIP_PROJECT.json";
const LEGACY: &str = "legacy/LEGACY_PROJECT.json";
/// Stations of the Starship at both ends of the constant cabin, and the one
/// behind them (0.826 / 0.838 / 0.838 m).
const CABIN: [usize; 2] = [5, 6];
const BEHIND_CABIN: usize = 7;
/// Samples along the fuselage.
const SAMPLES: usize = 200;
/// Allowed change of an outline that stays [m]: one step of the sixth
/// decimal.
const EPS: f64 = 1e-6;

fn example(file: &str) -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(file);
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn fuselage(p: &Project) -> &Fuselage {
    p.components.fuselage.as_ref().unwrap()
}

fn fuselage_mut(p: &mut Project) -> &mut Fuselage {
    p.components.fuselage.as_mut().unwrap()
}

/// The Starship with own numbers at every station.
fn starship_with_own_numbers() -> Project {
    let mut p = example(STARSHIP);
    starship_outline::cabin_as_own_numbers(&mut p);
    p
}

/// The Starship with "cabin" at both ends of its cabin.
fn starship_with_cabin() -> Project {
    let mut p = starship_with_own_numbers();
    let name = add_from_station(&mut p, CABIN[0], "cabin");
    assert_eq!(name.as_deref(), Some("cabin"));
    let size = assign(&mut p, CABIN[1], Some("cabin"), StationSize::Definition);
    assert_eq!(size, Some(StationSize::Definition));
    assert_valid(&p);
    p
}

fn assert_valid(p: &Project) {
    let errors = project::validate(p);
    assert!(errors.is_empty(), "{errors:?}");
}

/// Half width and both half heights at a station.
fn sizes(p: &Project, index: usize) -> [f64; 3] {
    let f = fuselage(p);
    let s = f.outline_station(index).unwrap();
    [f.half_width_at(s.x_m).unwrap(), s.upper_m, s.lower_m]
}

fn assert_near(a: &[f64], b: &[f64], context: &str) {
    assert_eq!(a.len(), b.len());
    for (a, b) in a.iter().zip(b) {
        assert!((a - b).abs() <= EPS, "{context}: {a} {b}");
    }
}

/// Half width, axis, half heights and shape factors along the fuselage.
fn assert_same_outline(a: &Project, b: &Project, context: &str) {
    let at = |p: &Project, x: f64| {
        let f = fuselage(p);
        let h = f.height_at(x).unwrap();
        let range = f.range_shape_factors_at(x).unwrap_or((1.0, 1.0));
        let (upper, lower) = f.shape_factors_at(x, range);
        let a = f.half_width_at(x).unwrap();
        [a, h.axis_z_m, h.upper_m, h.lower_m, upper, lower]
    };
    let (nose, tail) = fuselage(b).x_range_m().unwrap();
    assert_eq!(fuselage(a).x_range_m(), Some((nose, tail)), "{context}");
    for k in 0..=SAMPLES {
        let x = nose + (tail - nose) * k as f64 / SAMPLES as f64;
        assert_near(&at(a, x), &at(b, x), &format!("{context}, x = {x}"));
    }
}

fn value(field: GeometryField, value: f64) -> StationChange {
    StationChange::Value { field, value }
}

/// Every station becomes a cross section and gets its own numbers back; the
/// outline stays, also at the border of structure ranges with different
/// factors and beside a station with a factor of its own.
#[test]
fn section_from_a_station_and_back_keep_the_outline() {
    let mut shaped = example(LEGACY);
    fuselage_mut(&mut shaped).height[6].upper_shape_factor = Some(1.2);
    for (file, original) in [
        ("legacy", example(LEGACY)),
        ("shaped", shaped),
        ("starship", starship_with_own_numbers()),
    ] {
        for index in 0..fuselage(&original).height.len() {
            let context = format!("{file}, station {index}");
            let mut p = original.clone();
            let Some(name) = add_from_station(&mut p, index, " cut ") else {
                assert_eq!(sizes(&original, index)[0], 0.0, "{context}");
                assert!(p == original, "{context}");
                continue;
            };
            assert_eq!(name, "cut");
            assert_valid(&p);
            assert_same_outline(&p, &original, &context);
            let point = &original.components.fuselage.as_ref().unwrap().height[index];
            let section = &fuselage(&p).cross_sections[0];
            assert_eq!(section.upper_shape_factor, point.upper_shape_factor);

            let size = assign(&mut p, index, None, StationSize::Definition);
            assert_eq!(size, Some(StationSize::Station));
            assert_valid(&p);
            assert_same_outline(&p, &original, &context);
            assert_eq!(fuselage(&p).height, fuselage(&original).height, "{context}");
            assert_eq!(fuselage(&p).cross_sections.len(), 1);
        }
    }
}

#[test]
fn names_of_new_sections() {
    let mut p = starship_with_cabin();
    let name = |p: &mut Project, name| add_from_station(p, BEHIND_CABIN, name);
    assert_eq!(name(&mut p, "cabin").as_deref(), Some("cabin_2"));
    assert_eq!(name(&mut p, "  ").as_deref(), Some("section"));
    assert_valid(&p);
    let missing = fuselage(&p).height.len();
    assert_eq!(add_from_station(&mut p, missing, "x"), None);
}

/// A scaled station that becomes a cross section of its own keeps its size.
#[test]
fn section_from_a_scaled_station() {
    let mut p = starship_with_cabin();
    assert!(set_scale(&mut p, CABIN[1], SectionScale::Width, 0.777));
    let before = p.clone();
    let name = add_from_station(&mut p, CABIN[1], "narrow").unwrap();
    let point = &fuselage(&p).height[CABIN[1]];
    assert_eq!(point.cross_section.as_ref(), Some(&name));
    assert_eq!(point.width_scale, None);
    assert_same_outline(&p, &before, "scaled");
}

#[test]
fn assigning_takes_or_keeps_the_size() {
    let cabin = starship_with_cabin();
    let own = sizes(&cabin, BEHIND_CABIN);

    let mut p = cabin.clone();
    let size = assign(&mut p, BEHIND_CABIN, Some("cabin"), StationSize::Definition);
    assert_eq!(size, Some(StationSize::Definition));
    assert_eq!(sizes(&p, BEHIND_CABIN), [0.889; 3]);
    assert_valid(&p);

    let mut p = cabin.clone();
    let size = assign(&mut p, BEHIND_CABIN, Some("cabin"), StationSize::Station);
    assert_eq!(size, Some(StationSize::Station));
    assert_eq!(sizes(&p, BEHIND_CABIN), own);
    assert_valid(&p);
    assert_same_outline(&p, &cabin, "kept size");
    // again: nothing to do
    let before = p.clone();
    let size = assign(&mut p, BEHIND_CABIN, Some("cabin"), StationSize::Station);
    assert_eq!(size, Some(StationSize::Station));
    assert!(p == before);
    // and back to the definition
    assign(&mut p, BEHIND_CABIN, Some("cabin"), StationSize::Definition).unwrap();
    let point = &fuselage(&p).height[BEHIND_CABIN];
    assert_eq!((point.width_scale, point.height_scale), (None, None));

    // half heights that need different scales, a scale out of range
    for (upper, lower) in [(0.838, 0.8), (0.05, 0.05)] {
        let mut p = cabin.clone();
        let point = &mut fuselage_mut(&mut p).height[BEHIND_CABIN];
        (point.upper_m, point.lower_m) = (Some(upper), Some(lower));
        let size = assign(&mut p, BEHIND_CABIN, Some("cabin"), StationSize::Station);
        assert_eq!(size, Some(StationSize::Definition));
        assert_eq!(sizes(&p, BEHIND_CABIN), [0.889; 3]);
        assert_valid(&p);
    }

    // short scales
    let mut p = cabin.clone();
    let point = &mut fuselage_mut(&mut p).height[BEHIND_CABIN];
    (point.upper_m, point.lower_m) = (Some(0.44450), Some(0.44450));
    assign(&mut p, BEHIND_CABIN, Some("cabin"), StationSize::Station).unwrap();
    assert_eq!(fuselage(&p).height[BEHIND_CABIN].height_scale, Some(0.5));

    // unknown names and stations
    let mut p = cabin.clone();
    let size = StationSize::Definition;
    assert_eq!(assign(&mut p, BEHIND_CABIN, Some("x"), size), None);
    assert_eq!(assign(&mut p, 99, Some("cabin"), size), None);
    assert_eq!(assign(&mut p, 99, None, size), None);
    assert!(p == cabin);
}

/// A station with its own numbers keeps its width when its neighbours, from
/// which it was detached, change.
#[test]
fn detached_station_no_longer_follows() {
    let mut p = starship_with_cabin();
    assign(&mut p, BEHIND_CABIN, Some("cabin"), StationSize::Definition).unwrap();
    assign(&mut p, CABIN[1], None, StationSize::Definition).unwrap();
    assert!(set(&mut p, "cabin", GeometryField::HalfWidth, Some(0.95)));
    assert_eq!(sizes(&p, CABIN[0]), [0.95, 0.889, 0.889]);
    assert_eq!(sizes(&p, CABIN[1]), [0.889; 3]);
    assert_eq!(sizes(&p, BEHIND_CABIN), [0.95, 0.889, 0.889]);
}

/// All stations of the definition follow it, a scaled one in proportion; the
/// others stay.
#[test]
fn definition_moves_its_stations() {
    use GeometryField::{AxisZ, HalfWidth, Lower, LowerShape, Upper, UpperShape};
    let mut p = starship_with_cabin();
    assert!(set_scale(&mut p, CABIN[1], SectionScale::Width, 0.5));
    assert!(set_scale(&mut p, CABIN[1], SectionScale::Height, 0.8));
    let before = p.clone();
    for (field, value) in [
        (HalfWidth, 1.0),
        (Upper, 0.9),
        (Lower, 0.7),
        (UpperShape, 1.1),
        (LowerShape, 0.9),
    ] {
        assert!(set(&mut p, "cabin", field, Some(value)), "{field:?}");
    }
    assert_eq!(sizes(&p, CABIN[0]), [1.0, 0.9, 0.7]);
    assert_eq!(sizes(&p, CABIN[1]), [0.5, 0.72, 0.56]);
    for index in (0..fuselage(&p).height.len()).filter(|i| !CABIN.contains(i)) {
        assert_eq!(sizes(&p, index), sizes(&before, index));
    }
    let section = |p: &Project| fuselage(p).cross_sections[0].clone();
    assert_eq!(section(&p).upper_shape_factor, Some(1.1));

    // a factor can go, a size cannot
    assert!(set(&mut p, "cabin", UpperShape, None));
    assert_eq!(section(&p).upper_shape_factor, None);
    let before = p.clone();
    assert!(!set(&mut p, "cabin", Upper, None));
    assert!(!set(&mut p, "cabin", Upper, Some(f64::NAN)));
    assert!(!set(&mut p, "cabin", AxisZ, Some(0.1)));
    assert!(!set(&mut p, "cabine", Upper, Some(0.5)));
    assert!(p == before);

    // limited
    for value in [-9.0, 99.0] {
        for field in [HalfWidth, Upper, Lower, UpperShape, LowerShape] {
            assert!(set(&mut p, "cabin", field, Some(value)));
            assert_valid(&p);
        }
    }
    assert_eq!(value_range(AxisZ), None);
}

#[test]
fn scales_only_with_a_cross_section() {
    let mut p = starship_with_cabin();
    let before = p.clone();
    assert!(!set_scale(&mut p, BEHIND_CABIN, SectionScale::Width, 0.9));
    assert!(!set_scale(
        &mut p,
        CABIN[0],
        SectionScale::Width,
        f64::INFINITY
    ));
    assert!(set_scale(&mut p, CABIN[0], SectionScale::Height, 1.0));
    assert!(p == before);
    for value in [0.0, 99.0] {
        assert!(set_scale(&mut p, CABIN[0], SectionScale::Height, value));
        assert_valid(&p);
    }
}

#[test]
fn change_for_all_stations() {
    let mut p = starship_with_cabin();
    assert!(set_scale(&mut p, CABIN[1], SectionScale::Height, 0.5));
    let heights = fuselage(&p).height.clone();
    let change = value(GeometryField::Upper, 0.4);
    let uses = other_uses_changed(&p, CABIN[1], &change);
    let other = Place::Row {
        list: "components.fuselage.height",
        name: "x = 3.988 m".into(),
    };
    assert_eq!(uses, [other]);
    assert!(edit_station(&mut p, CABIN[1], &change, Scope::All));
    assert_eq!(fuselage(&p).height, heights);
    assert_eq!(fuselage(&p).cross_sections.len(), 1);
    assert_eq!(sizes(&p, CABIN[0]), [0.889, 0.8, 0.889]);
    assert_eq!(sizes(&p, CABIN[1])[1], 0.4);
}

/// "Only here": a copy for this station, everything else as before.
#[test]
fn change_only_here() {
    use GeometryField::{HalfWidth, Lower, LowerShape, Upper, UpperShape};
    let mut original = starship_with_cabin();
    assert!(set_scale(&mut original, CABIN[1], SectionScale::Width, 0.8));
    for (field, number) in [
        (HalfWidth, 0.6),
        (Upper, 0.5),
        (Lower, 0.4),
        (UpperShape, 1.1),
        (LowerShape, 0.9),
    ] {
        let mut p = original.clone();
        let change = value(field, number);
        assert!(edit_station(&mut p, CABIN[1], &change, Scope::OnlyHere));
        assert_valid(&p);
        let (f, was) = (fuselage(&p), fuselage(&original));
        assert_eq!(f.cross_sections.len(), 2);
        assert_eq!(f.cross_sections[0], was.cross_sections[0]);
        assert_eq!(f.half_width, was.half_width);
        for (index, (now, before)) in f.height.iter().zip(&was.height).enumerate() {
            if index == CABIN[1] {
                assert_eq!(now.cross_section.as_deref(), Some("cabin_2"));
                assert_eq!(now.width_scale, Some(0.8));
            } else {
                assert_eq!(now, before);
            }
        }
        // the station has the value a change for all would give it
        let mut all = original.clone();
        assert!(edit_station(&mut all, CABIN[1], &change, Scope::All));
        assert_eq!(sizes(&p, CABIN[1]), sizes(&all, CABIN[1]), "{field:?}");

        // the copy is used here alone: the next change makes no other
        assert!(other_uses(&p, CABIN[1]).is_empty());
        let next = value(Upper, 0.55);
        assert!(edit_station(&mut p, CABIN[1], &next, Scope::OnlyHere));
        assert_eq!(fuselage(&p).cross_sections.len(), 2);
        // the only change of the project is the fuselage: with the old one
        // back it is the old project
        p.components.fuselage = original.components.fuselage.clone();
        assert!(p == original);
    }
}

/// The place of a station is its own: no question and no copy, also when a
/// grip that could change the height is dragged along x.
#[test]
fn moving_a_station_leaves_the_section() {
    let mut original = starship_with_cabin();
    // a scaled size whose quotient by the scale is not the entered size
    assert!(set(
        &mut original,
        "cabin",
        GeometryField::Upper,
        Some(0.123_457)
    ));
    let index = CABIN[1];
    assert!(set_scale(&mut original, index, SectionScale::Height, 0.333));
    let item = GeometryItem::Height { index };
    let x = fuselage(&original).height[index].x_m;
    let moves = drag_moves(&original, &item, Plane::FuselageSide, [x, 0.04]);
    let start = start_values(&original, &item, &moves).unwrap();
    let dragged = |delta_m: [f64; 2]| StationChange::Drag {
        moves: moves.clone(),
        start: start.clone(),
        delta_m,
    };
    for change in [
        value(GeometryField::X, x + 0.1),
        value(GeometryField::AxisZ, 0.1),
        dragged([0.1, 0.0]),
    ] {
        let mut p = original.clone();
        assert!(other_uses_changed(&p, index, &change).is_empty());
        assert!(edit_station(&mut p, index, &change, Scope::OnlyHere));
        let sections = &fuselage(&original).cross_sections;
        assert_eq!(&fuselage(&p).cross_sections, sections);
        assert_ne!(fuselage(&p).height, fuselage(&original).height);
    }
    // up as well: x and the copy change together
    let mut p = original.clone();
    let change = dragged([0.1, 0.2]);
    assert_eq!(other_uses_changed(&p, index, &change).len(), 1);
    assert!(edit_station(&mut p, index, &change, Scope::OnlyHere));
    assert_near(&[sizes(&p, index)[1]], &[0.241_111], "height");
    assert!((fuselage(&p).height[index].x_m - x - 0.1).abs() < EPS);
    assert_eq!(sizes(&p, CABIN[0]), sizes(&original, CABIN[0]));
}

#[test]
fn length_entered_at_a_dimension() {
    let original = starship_with_cabin();
    let item = GeometryItem::Height { index: CABIN[0] };
    let list = dimensions(&original, &item, Plane::FuselageSide);
    let upper = list.iter().find(|d| d.field == GeometryField::Upper);
    let change = |length_m| StationChange::Dimension {
        dimension: *upper.unwrap(),
        length_m,
    };
    let mut p = original.clone();
    assert!(edit_station(
        &mut p,
        CABIN[0],
        &change(0.7),
        Scope::OnlyHere
    ));
    assert_eq!(sizes(&p, CABIN[0]), [0.889, 0.7, 0.889]);
    assert_eq!(sizes(&p, CABIN[1]), [0.889; 3]);
    // out of range: refused, not cut
    let mut p = original.clone();
    for scope in [Scope::All, Scope::OnlyHere] {
        assert!(!edit_station(&mut p, CABIN[0], &change(99.0), scope));
        assert!(p == original);
    }
}

/// A station without a cross section changes its own numbers in every scope.
#[test]
fn station_with_own_numbers() {
    for scope in [Scope::All, Scope::OnlyHere] {
        let mut p = starship_with_cabin();
        let change = value(GeometryField::Upper, 0.7);
        assert!(other_uses(&p, BEHIND_CABIN).is_empty());
        assert!(edit_station(&mut p, BEHIND_CABIN, &change, scope));
        assert_eq!(fuselage(&p).height[BEHIND_CABIN].upper_m, Some(0.7));
        assert_eq!(fuselage(&p).cross_sections.len(), 1);
        assert!(!edit_station(&mut p, 99, &change, scope));
    }
}
