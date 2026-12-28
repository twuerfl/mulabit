//! Named fuselage cross sections: resolution at the stations, readers,
//! input errors and the geometry edits on them.

#[path = "common/starship_outline.rs"]
mod starship_outline;

use mulabit_core::project::definition_edit::{remove, rename, used_by, DefinitionKind};
use mulabit_core::project::geometry_edit::{fields, set, GeometryField, GeometryItem};
use mulabit_core::project::geometry_rows::{add_outline_point, remove_outline_point, Outline};
use mulabit_core::project::masses::fuselage_section;
use mulabit_core::project::slender_body::slender_body;
use mulabit_core::project::{
    self, checks, derive, Fuselage, FuselageCrossSection, FuselageHeightPoint, Project,
};
use serde_json::Value;
use std::path::PathBuf;

const STARSHIP: &str = "starship/STARSHIP_PROJECT.json";
const LEGACY: &str = "legacy/LEGACY_PROJECT.json";
/// Stations of the Starship at both ends of the constant cabin.
const CABIN: [usize; 2] = [5, 6];
/// Samples along the fuselage.
const SAMPLES: usize = 200;
const EPS: f64 = 1e-9;
/// Aerodynamic centre of the wing profiles [-]; the checks here do not
/// depend on it.
const WING_AERODYNAMIC_CENTER: f64 = 0.25;

fn path_of(file: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(file)
}

fn example(file: &str) -> Project {
    project::from_json(&std::fs::read_to_string(path_of(file)).unwrap()).unwrap()
}

fn fuselage(p: &Project) -> &Fuselage {
    p.components.fuselage.as_ref().unwrap()
}

fn fuselage_mut(p: &mut Project) -> &mut Fuselage {
    p.components.fuselage.as_mut().unwrap()
}

fn section(name: &str, [a, b, c]: [f64; 3]) -> FuselageCrossSection {
    FuselageCrossSection {
        name: name.into(),
        label: None,
        half_width_m: a,
        upper_m: b,
        lower_m: c,
        upper_shape_factor: None,
        lower_shape_factor: None,
        note: None,
    }
}

/// Gives station `index` a cross section instead of its own numbers.
fn refer(f: &mut Fuselage, index: usize, name: &str) {
    let p = &mut f.height[index];
    *p = FuselageHeightPoint {
        cross_section: Some(name.into()),
        upper_m: None,
        lower_m: None,
        upper_shape_factor: None,
        lower_shape_factor: None,
        ..p.clone()
    };
    let x = p.x_m;
    f.half_width.retain(|w| (w.x_m - x).abs() > EPS);
}

/// The Starship with own numbers at every station.
fn starship_with_own_numbers() -> Project {
    let mut p = example(STARSHIP);
    starship_outline::cabin_as_own_numbers(&mut p);
    p
}

/// The Starship with the section "cabin" at both ends of its cabin.
fn starship_with_cabin() -> Project {
    let mut p = starship_with_own_numbers();
    let f = fuselage_mut(&mut p);
    let size = f.height[CABIN[0]].upper_m.unwrap();
    f.cross_sections.push(section("cabin", [size; 3]));
    for index in CABIN {
        refer(f, index, "cabin");
    }
    p
}

fn errors(p: &Project) -> Vec<String> {
    let errors = project::validate(p);
    errors.iter().map(ToString::to_string).collect()
}

/// Half width, axis, half heights and shape factors along the fuselage.
fn outline(p: &Project) -> Vec<[f64; 6]> {
    let f = fuselage(p);
    let (nose, tail) = f.x_range_m().unwrap();
    (0..=SAMPLES)
        .map(|k| {
            let x = nose + (tail - nose) * k as f64 / SAMPLES as f64;
            let h = f.height_at(x).unwrap();
            let range = f.range_shape_factors_at(x).unwrap_or((1.0, 1.0));
            let (upper, lower) = f.shape_factors_at(x, range);
            let a = f.half_width_at(x).unwrap();
            [a, h.axis_z_m, h.upper_m, h.lower_m, upper, lower]
        })
        .collect()
}

fn assert_same_outline(a: &Project, b: &Project, context: &str) {
    for (k, (a, b)) in outline(a).iter().zip(outline(b)).enumerate() {
        for (a, b) in a.iter().zip(b) {
            assert!((a - b).abs() < 1.5e-6, "{context}, sample {k}: {a} {b}");
        }
    }
}

fn drop_comments(value: &mut Value) {
    match value {
        Value::Object(map) => {
            map.remove("comment");
            map.values_mut().for_each(drop_comments);
        }
        Value::Array(list) => list.iter_mut().for_each(drop_comments),
        _ => {}
    }
}

/// The decks as JSON without their comments.
fn decks(p: &Project) -> Vec<Value> {
    decks_of(&project::build(p, "test.json").unwrap())
}

fn decks_of(built: &project::Built) -> Vec<Value> {
    let list = built.decks.iter().map(|d| {
        let mut value = serde_json::to_value(&d.document).unwrap();
        drop_comments(&mut value);
        value
    });
    list.collect()
}

/// Files are written as they were read, those without named cross sections
/// also without their fields.
#[test]
fn examples_are_written_unchanged() {
    // canonical: the file has the line breaks and field order of the program
    for (file, canonical) in [
        (LEGACY, true),
        ("legacy/LEGACY_PROJECT_EXPLICIT.json", false),
        ("legacy/LEGACY_PROJECT_FOWLER.json", false),
        (STARSHIP, false),
        ("starship/STARSHIP_OPTIMIZED_PROJECT.json", true),
        ("varieze/VARIEZE_PROJECT.json", true),
        ("vtail4/VTAIL4_PROJECT.json", false),
    ] {
        let text = std::fs::read_to_string(path_of(file)).unwrap();
        let project = project::from_json(&text).unwrap();
        let written = project::to_json(&project);
        assert!(written == text || !canonical, "{file}");
        let outline = |text: &str| {
            let file: Value = serde_json::from_str(text).unwrap();
            file["components"]["fuselage"].clone()
        };
        assert_eq!(outline(&written), outline(&text), "{file}");
        let named = file.starts_with("starship/");
        assert_eq!(text.contains("cross_section"), named, "{file}");
        let table = fuselage(&project).half_width_table();
        let own_table = matches!(table, std::borrow::Cow::Borrowed(_));
        assert_eq!(own_table, !named, "{file}");
    }
}

#[test]
fn named_section_gives_the_same_decks() {
    let own = starship_with_own_numbers();
    let named = starship_with_cabin();
    assert_eq!(errors(&named), Vec::<String>::new());
    assert_eq!(
        fuselage(&named).half_width_table().as_ref(),
        fuselage(&own).half_width.as_slice()
    );
    assert_eq!(outline(&own), outline(&named));
    assert!(decks(&own) == decks(&named));
    // through the file
    let read = project::from_json(&project::to_json(&named)).unwrap();
    assert!(read == named);
}

#[test]
fn scaled_station_follows_the_definition() {
    let mut p = starship_with_cabin();
    let f = fuselage_mut(&mut p);
    let point = &mut f.height[CABIN[1]];
    (point.width_scale, point.height_scale) = (Some(0.9), Some(0.8));
    f.cross_sections[0] = section("cabin", [1.0, 0.7, 0.6]);
    f.cross_sections[0].upper_shape_factor = Some(1.1);
    assert_eq!(errors(&p), Vec::<String>::new());
    let f = fuselage(&p);
    let sizes = |index: usize| {
        let s = f.outline_station(index).unwrap();
        (f.half_width_at(s.x_m).unwrap(), s.upper_m, s.lower_m)
    };
    assert_eq!(sizes(CABIN[0]), (1.0, 0.7, 0.6));
    assert_eq!(sizes(CABIN[1]), (0.9, 0.56, 0.48));
    // the factor of the definition is not scaled; the other one comes from
    // the range, and halfway to a station without a factor both mix
    let x = |index: usize| f.height[index].x_m;
    let fallback = (1.0, 1.03);
    assert_eq!(f.shape_factors_at(x(CABIN[1]), fallback), (1.1, 1.03));
    let halfway = 0.5 * (x(CABIN[1]) + x(CABIN[1] + 1));
    let (upper, lower) = f.shape_factors_at(halfway, fallback);
    assert!((upper - 1.05).abs() < EPS && lower == 1.03);
}

/// Width and heights reach slender body and shell; the shape factor only the
/// cross-section cards.
#[test]
fn readers_follow_the_definition() {
    let p = starship_with_cabin();
    let built = project::build(&p, "test.json").unwrap();
    let own_decks = decks_of(&built);
    let body = |p: &Project| slender_body(p, &built.derived).unwrap();
    let x = fuselage(&p).height[CABIN[0]].x_m;
    let perimeter = |p: &Project| fuselage_section(fuselage(p), x).0;

    let mut wide = p.clone();
    fuselage_mut(&mut wide).cross_sections[0].half_width_m += 0.1;
    assert!(perimeter(&wide) > perimeter(&p) + 0.1);
    assert_ne!(format!("{:?}", body(&wide)), format!("{:?}", body(&p)));
    assert!(decks(&wide) != own_decks);

    let mut shaped = p.clone();
    fuselage_mut(&mut shaped).cross_sections[0].upper_shape_factor = Some(1.1);
    assert_eq!(perimeter(&shaped), perimeter(&p));
    assert_eq!(format!("{:?}", body(&shaped)), format!("{:?}", body(&p)));
    assert!(decks(&shaped) != own_decks);
}

#[test]
fn every_message_once() {
    type Change = fn(&mut Fuselage);
    let height = |i: usize, key: &str| format!("components.fuselage.height[{i}].{key}");
    let list = |key: &str| format!("components.fuselage.cross_sections{key}");
    let cases: Vec<(Change, String, &str)> = vec![
        (
            |f| f.cross_sections.push(section("cabin", [1.0; 3])),
            list(""),
            "used twice",
        ),
        (
            |f| f.cross_sections.push(section(" ", [1.0; 3])),
            list("[1].name"),
            "Name fehlt",
        ),
        (
            |f| f.cross_sections[0].half_width_m = 0.0,
            list("[0].half_width_m"),
            "zwischen 0 und 5 m",
        ),
        (
            |f| f.cross_sections[0].upper_m = 5.1,
            list("[0].upper_m"),
            "zwischen 0 und 5 m",
        ),
        (
            |f| f.cross_sections[0].lower_m = -0.1,
            list("[0].lower_m"),
            "zwischen 0 und 5 m",
        ),
        (
            |f| f.cross_sections[0].lower_shape_factor = Some(1.5),
            list("[0].lower_shape_factor"),
            "nicht zwischen 0.8 und 1.4",
        ),
        (
            |f| f.height[5].cross_section = Some("cabine".into()),
            height(5, "cross_section"),
            "„cabine“ nicht in",
        ),
        (
            |f| f.height[2].upper_m = None,
            height(2, "upper_m"),
            "eigene Höhe oder cross_section",
        ),
        (
            |f| f.height[2].lower_m = None,
            height(2, "lower_m"),
            "eigene Höhe oder cross_section",
        ),
        (
            |f| f.height[5].upper_m = Some(0.8),
            height(5, "upper_m"),
            "nicht zusammen mit cross_section",
        ),
        (
            |f| f.height[5].lower_shape_factor = Some(1.0),
            height(5, "lower_shape_factor"),
            "nicht zusammen mit cross_section",
        ),
        (
            |f| f.height[2].height_scale = Some(1.0),
            height(2, "height_scale"),
            "nur zusammen mit cross_section",
        ),
        (
            |f| f.height[5].width_scale = Some(0.0),
            height(5, "width_scale"),
            "nicht zwischen 0.1 und 10",
        ),
        (
            |f| {
                let mut point = f.half_width[5];
                point.x_m = f.height[5].x_m;
                f.half_width.insert(5, point);
            },
            "components.fuselage.half_width[5]".into(),
            "kommt aus dem Querschnitt „cabin“",
        ),
    ];
    let valid = starship_with_cabin();
    for (change, path, text) in cases {
        let mut p = valid.clone();
        change(fuselage_mut(&mut p));
        let list = project::validate(&p);
        assert_eq!(list.len(), 1, "{path}: {list:?}");
        assert_eq!(list[0].path, path);
        assert!(list[0].message.contains(text), "{list:?}");
        // also when the file is read
        assert!(project::from_json(&project::to_json(&p)).is_err(), "{path}");
    }
}

#[test]
fn names_follow_and_used_sections_stay() {
    let kind = DefinitionKind::CrossSection;
    let mut p = starship_with_cabin();
    let uses = used_by(&p, kind, "cabin");
    assert_eq!(uses.len(), 2);
    assert_eq!(uses[0].path, "components.fuselage.height[5].cross_section");
    assert!(remove(&mut p, kind, "cabin").is_err());
    let before = outline(&p);
    rename(&mut p, kind, "cabin", "Kabine").unwrap();
    assert_eq!(outline(&p), before);
    assert_eq!(errors(&p), Vec::<String>::new());
    fuselage_mut(&mut p)
        .cross_sections
        .push(section("x", [1.0; 3]));
    remove(&mut p, kind, "x").unwrap();
    assert_eq!(fuselage(&p).cross_sections.len(), 1);
}

/// A size at a station changes the shared cross section, divided by the
/// scale of the station; the scale stays and the other station follows.
#[test]
fn editing_a_station_changes_the_definition() {
    use GeometryField::{HalfWidth, Lower, LowerShape, Upper, UpperShape};
    let mut p = starship_with_cabin();
    let [free, scaled] = CABIN;
    let point = &mut fuselage_mut(&mut p).height[scaled];
    (point.width_scale, point.height_scale) = (Some(0.8), Some(0.5));
    let stations = fuselage(&p).height.clone();
    let widths = fuselage(&p).half_width.clone();
    let item = GeometryItem::Height { index: scaled };
    for (field, value) in [
        (HalfWidth, 0.6),
        (Upper, 0.4),
        (Lower, 0.3),
        (UpperShape, 1.1),
        (LowerShape, 0.9),
    ] {
        assert!(set(&mut p, &item, field, value), "{field:?}");
        let now = fields(&p, &item).into_iter().find(|f| f.field == field);
        assert!((now.unwrap().value - value).abs() < 1e-6, "{field:?}");
    }
    let f = fuselage(&p);
    assert_eq!((&f.height, &f.half_width), (&stations, &widths));
    let expected = FuselageCrossSection {
        upper_shape_factor: Some(1.1),
        lower_shape_factor: Some(0.9),
        ..section("cabin", [0.75, 0.8, 0.6])
    };
    assert_eq!(f.cross_sections, [expected]);
    assert_eq!(f.outline_station(free).unwrap().upper_m, 0.8);

    // limited to what the definition may hold
    for value in [0.0, 9.0] {
        for field in [HalfWidth, Upper, Lower] {
            assert!(set(&mut p, &item, field, value));
            assert_eq!(errors(&p), Vec::<String>::new(), "{field:?} {value}");
        }
    }
}

/// A station with a cross section and the entered points of the top view do
/// not pass or meet each other.
#[test]
fn stations_and_points_of_the_top_view_keep_apart() {
    let mut p = starship_with_cabin();
    let index = add_outline_point(&mut p, Outline::Top, 4).unwrap();
    let points = &fuselage(&p).half_width;
    let (from, new) = (points[4].x_m, points[index].x_m);
    let station = fuselage(&p).height[CABIN[0]].x_m;
    assert!((new - 0.5 * (from + station)).abs() < 1e-6);
    let far = 1e3;
    let mut moved = p.clone();
    let x = GeometryField::X;
    assert!(set(&mut moved, &GeometryItem::HalfWidth { index }, x, far));
    let reached = fuselage(&moved).half_width[index].x_m;
    assert!(reached > new && reached < station);
    assert_eq!(errors(&moved), Vec::<String>::new());
    let item = GeometryItem::Height { index: CABIN[0] };
    assert!(set(&mut p, &item, x, -far));
    let reached = fuselage(&p).height[CABIN[0]].x_m;
    assert!(reached > new && reached < station);
    assert_eq!(errors(&p), Vec::<String>::new());

    // nose and tail with cross sections: the entered ends lie between them
    let mut p = starship_with_own_numbers();
    let f = fuselage_mut(&mut p);
    f.cross_sections.push(section("tail", [0.102; 3]));
    refer(f, f.height.len() - 1, "tail");
    let last = f.half_width.len() - 1;
    assert!(!remove_outline_point(&mut p, Outline::Top, 0));
    assert!(remove_outline_point(&mut p, Outline::Top, last));
    assert!(!remove_outline_point(&mut p, Outline::Side, last + 1));
}

/// A new point of the side outline leaves the outline as it was, also beside
/// shape factors and at the border of two structure ranges.
#[test]
fn new_points_keep_the_outline() {
    let cabin = starship_with_cabin();
    let mut p = cabin.clone();
    let index = add_outline_point(&mut p, Outline::Side, CABIN[0]).unwrap();
    let point = &fuselage(&p).height[index];
    assert_eq!(point.cross_section.as_deref(), Some("cabin"));
    assert_eq!((point.upper_m, point.lower_m), (None, None));
    assert_same_outline(&p, &cabin, "same section");
    assert_eq!(errors(&p), Vec::<String>::new());

    // a bulge between both: own numbers
    let mut bulged = cabin.clone();
    let f = fuselage_mut(&mut bulged);
    let mut wide = f.half_width[5];
    (wide.x_m, wide.half_width_m) = (5.0, 0.95);
    f.half_width.insert(5, wide);
    let mut p = bulged.clone();
    let index = add_outline_point(&mut p, Outline::Side, CABIN[0]).unwrap();
    assert_eq!(fuselage(&p).height[index].cross_section, None);
    assert_same_outline(&p, &bulged, "bulge");

    // own factors, and those of a cross section, over all intervals
    let mut shaped = example(LEGACY);
    let f = fuselage_mut(&mut shaped);
    f.height[4].upper_shape_factor = Some(1.2);
    f.height[5].upper_shape_factor = Some(1.1);
    f.cross_sections.push(section("tail", [0.45, 0.4, 0.3]));
    f.cross_sections[0].lower_shape_factor = Some(1.3);
    refer(f, 9, "tail");
    refer(f, 10, "tail");
    assert_eq!(errors(&shaped), Vec::<String>::new());
    for index in [4, 6, 9, 10] {
        let mut p = shaped.clone();
        let new = add_outline_point(&mut p, Outline::Side, index).unwrap();
        assert_eq!(errors(&p), Vec::<String>::new());
        let point = &fuselage(&p).height[new];
        let entered = [point.upper_shape_factor, point.lower_shape_factor];
        assert_eq!(entered[0].is_some(), index == 4, "{index}");
        assert_eq!(entered[1].is_some(), index == 10, "{index}");
        assert_eq!(point.cross_section.is_some(), index == 9, "{index}");
        assert_same_outline(&p, &shaped, &format!("after station {index}"));
    }
}

#[test]
fn a_bulge_between_equal_sections_is_reported() {
    let notes = |p: &Project| -> Vec<String> {
        let derived = derive::derive(p, WING_AERODYNAMIC_CENTER);
        let list = checks::check(p, &derived, None).into_iter();
        list.filter(|d| d.check == "cross_section_between")
            .map(|d| d.message)
            .collect()
    };
    let mut p = starship_with_cabin();
    assert_eq!(notes(&p), Vec::<String>::new());
    let f = fuselage_mut(&mut p);
    f.cross_sections[0].label = Some("Kabine".into());
    let mut point = f.half_width[5];
    (point.x_m, point.half_width_m) = (5.0, 0.8895);
    f.half_width.insert(5, point);
    assert_eq!(notes(&p), Vec::<String>::new());
    fuselage_mut(&mut p).half_width[5].half_width_m = 0.904;
    assert_eq!(
        notes(&p),
        [
            "Zwischen x = 3.988 und 8.230 m („Kabine“ an beiden Stationen) weicht \
             die Halbbreite bei x = 5.000 m um +15 mm ab"
        ]
    );
}
