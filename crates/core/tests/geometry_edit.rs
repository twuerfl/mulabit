//! Changes of the geometry by hand (`project::geometry_edit`).

use mulabit_core::input::json::Step;
use mulabit_core::project::box_layout::structure_with_spars;
use mulabit_core::project::checks::CheckSeverity;
use mulabit_core::project::geometry_edit::{
    add_rib, add_wet_zone, can_add_wet_zone, fields, remove_rib, remove_tank, set, stations,
    GeometryField, GeometryItem,
};
use mulabit_core::project::{self, Project};
use std::path::PathBuf;

const EXAMPLES: [&str; 4] = [
    "legacy/LEGACY_PROJECT.json",
    "varieze/VARIEZE_PROJECT.json",
    "vtail4/VTAIL4_PROJECT.json",
    "starship/STARSHIP_PROJECT.json",
];
const SURFACES: [&str; 3] = ["wing", "horizontal_tail", "vertical_tail"];

fn example(file: &str) -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(file);
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

/// Every element of a project.
fn items(p: &Project) -> Vec<GeometryItem> {
    let mut list: Vec<GeometryItem> = (0..10).map(|index| GeometryItem::Tank { index }).collect();
    for component in SURFACES.map(String::from) {
        for index in 0..100 {
            list.push(GeometryItem::Rib {
                component: component.clone(),
                index,
            });
            list.push(GeometryItem::Station {
                component: component.clone(),
                index,
            });
            list.push(GeometryItem::Web {
                component: component.clone(),
                number: index as i64,
            });
            list.push(GeometryItem::ControlSurface {
                component: component.clone(),
                index,
            });
            for surface in 0..3 {
                list.push(GeometryItem::Support {
                    component: component.clone(),
                    surface,
                    index,
                });
            }
        }
    }
    for index in 0..100 {
        list.push(GeometryItem::Frame { index });
        list.push(GeometryItem::Cutout { index });
        list.push(GeometryItem::HalfWidth { index });
        list.push(GeometryItem::Height { index });
    }
    list.retain(|item| !fields(p, item).is_empty());
    list
}

/// Every value of every element lies in its range, can be changed and set
/// back, is limited to the range, and changes no other value of its
/// element.
#[test]
fn every_value_of_every_element() {
    for file in EXAMPLES {
        let original = example(file);
        let all = items(&original);
        for kind in [
            |i: &GeometryItem| matches!(i, GeometryItem::Rib { .. }),
            |i: &GeometryItem| matches!(i, GeometryItem::Station { .. }),
            |i: &GeometryItem| matches!(i, GeometryItem::Web { .. }),
            |i: &GeometryItem| matches!(i, GeometryItem::Frame { .. }),
            |i: &GeometryItem| matches!(i, GeometryItem::ControlSurface { .. }),
            |i: &GeometryItem| matches!(i, GeometryItem::Support { .. }),
            |i: &GeometryItem| matches!(i, GeometryItem::HalfWidth { .. }),
            |i: &GeometryItem| matches!(i, GeometryItem::Height { .. }),
        ] {
            assert!(all.iter().any(kind), "{file}: {all:?}");
        }
        for item in &all {
            let before = fields(&original, item);
            // a few values only; the station of the side outline also holds
            // its cross section (half width and both shape factors)
            let few = if matches!(item, GeometryItem::Height { .. }) {
                7
            } else {
                4
            };
            assert!(before.len() <= few, "a few values only");
            for (k, f) in before.iter().enumerate() {
                let context = format!("{file} {item:?} {f:?}");
                assert!(f.min <= f.value && f.value <= f.max, "{context}");
                let mut p = original.clone();
                for (value, expected) in [
                    (0.5 * (f.value + f.max), 0.5 * (f.value + f.max)),
                    (1e9, f.max),
                    (-1e9, f.min),
                    (f.value, f.value),
                ] {
                    assert!(set(&mut p, item, f.field, value), "{context}");
                    let after = fields(&p, item);
                    // the steps hold the place of a web in rounded % chord: some
                    // micrometres of a length
                    let tolerance = match f.field {
                        GeometryField::WebX => 1e-5,
                        _ => 2e-6,
                    };
                    assert!(
                        (after[k].value - expected).abs() < tolerance,
                        "{context}: {} {expected}",
                        after[k].value
                    );
                    // a moved station of the side outline takes the half width and
                    // the shape factors of its new place unless it holds them
                    let follows_place = |field| {
                        f.field == GeometryField::X
                            && matches!(
                                field,
                                GeometryField::HalfWidth
                                    | GeometryField::UpperShape
                                    | GeometryField::LowerShape
                            )
                    };
                    for (j, other) in after
                        .iter()
                        .enumerate()
                        .filter(|(j, o)| *j != k && !follows_place(o.field))
                    {
                        assert_eq!(other.value, before[j].value, "{context}");
                    }
                }
                assert!(!set(&mut p, item, f.field, f64::NAN));
            }
        }
    }
}

#[test]
fn unknown_elements_change_nothing() {
    let original = example(EXAMPLES[0]);
    let mut p = original.clone();
    let wing = || "wing".to_string();
    for item in [
        GeometryItem::Rib {
            component: wing(),
            index: 99,
        },
        GeometryItem::Station {
            component: "unknown".into(),
            index: 0,
        },
        GeometryItem::Web {
            component: wing(),
            number: 9,
        },
        GeometryItem::Frame { index: 99 },
        GeometryItem::Cutout { index: 99 },
    ] {
        assert!(!set(&mut p, &item, GeometryField::Y, 1.0), "{item:?}");
    }
    assert!(add_rib(&mut p, "wing", 99).is_none() && !remove_rib(&mut p, "wing", 99));
    assert!(p == original);
}

/// The contour boundaries beside the web (spar cap strip) move with it.
#[test]
fn web_moves_with_its_cap_strip() {
    let places = |p: &Project| {
        let (mut webs, mut boundaries) = (Vec::new(), Vec::new());
        for step in structure_with_spars(&p.components.wing).iter() {
            match step {
                Step::Webs(w) => webs.extend(
                    w.webs
                        .iter()
                        .map(|w| (w.number, w.upper_chord_pct, w.lower_chord_pct)),
                ),
                Step::Partition(s) => boundaries.extend(s.sections.iter().map(|s| s.chord_pct)),
                _ => {}
            }
        }
        (webs, boundaries)
    };
    let mut p = example(EXAMPLES[0]);
    let item = GeometryItem::Web {
        component: "wing".into(),
        number: 1,
    };
    assert_eq!(fields(&p, &item)[0].field, GeometryField::WebChordPct);
    let (webs, boundaries) = places(&p);
    assert!(boundaries.contains(&30.0));
    assert!(set(&mut p, &item, GeometryField::WebChordPct, 33.0));
    let (new_webs, new_boundaries) = places(&p);
    assert_eq!((webs[0], new_webs[0]), ((1, 30.0, 30.0), (1, 33.0, 33.0)));
    assert_eq!(webs[1], new_webs[1]);
    let expected: Vec<f64> = boundaries
        .iter()
        .map(|b| if *b == 30.0 { 33.0 } else { *b })
        .collect();
    assert_eq!(new_boundaries, expected);
}

/// A web whose place in the chord varies over the span is shifted parallel.
#[test]
fn web_with_varying_place_is_shifted_parallel() {
    let mut p = example("starship/STARSHIP_PROJECT.json");
    let item = GeometryItem::Web {
        component: "wing".into(),
        number: 2,
    };
    let chords = stations(&p, "wing");
    // distance behind the leading edge at the first section of every step
    let x = |p: &Project| -> Vec<f64> {
        let steps = structure_with_spars(&p.components.wing);
        let mut list = Vec::new();
        for (k, step) in steps.iter().enumerate() {
            let Step::Webs(webs) = step else { continue };
            let y = steps[k..].iter().find_map(|s| match s {
                Step::WingSections(s) => s.stations_m.first(),
                _ => None,
            });
            let (Some(web), Some(y)) = (webs.webs.iter().find(|w| w.number == 2), y) else {
                continue;
            };
            let next = chords.iter().position(|s| s.y_m >= *y).unwrap().max(1);
            let (a, b) = (chords[next - 1], chords[next]);
            let t = (y - a.y_m) / (b.y_m - a.y_m);
            let chord = a.chord_m.unwrap() * (1.0 - t) + b.chord_m.unwrap() * t;
            list.push(web.upper_chord_pct / 100.0 * chord);
        }
        list
    };
    let before = x(&p);
    assert!(before.len() > 5);
    let field = fields(&p, &item)[0];
    assert_eq!(field.field, GeometryField::WebX);
    assert!((field.value - before[0]).abs() < 1e-6);
    assert!(set(&mut p, &item, GeometryField::WebX, field.value + 0.02));
    for (a, b) in before.iter().zip(x(&p)) {
        assert!((b - a - 0.02).abs() < 1e-6, "{a} {b}");
    }
}

#[test]
fn ribs_can_be_added_and_removed() {
    let original = example(EXAMPLES[0]);
    let mut p = original.clone();
    let y = |p: &Project| -> Vec<f64> { p.components.wing.ribs.iter().map(|r| r.y_m).collect() };
    let before = y(&p);
    assert_eq!(add_rib(&mut p, "wing", 0), Some(1));
    assert_eq!(y(&p)[1], 0.5 * (before[0] + before[1]));
    assert!(remove_rib(&mut p, "wing", 1));
    assert!(p == original);
    let last = before.len() - 1;
    let new = add_rib(&mut p, "wing", last).unwrap();
    let tip = stations(&p, "wing").last().unwrap().y_m;
    assert!(y(&p)[new] > before[last] && y(&p)[new] < tip);
}

/// The changed project is valid and gives decks with the new geometry.
#[test]
fn changed_project_is_built() {
    let mut p = example(EXAMPLES[0]);
    let station = GeometryItem::Station {
        component: "wing".into(),
        index: 1,
    };
    let frame = GeometryItem::Frame { index: 3 };
    let cutout = GeometryItem::Cutout { index: 0 };
    let rib = GeometryItem::Rib {
        component: "wing".into(),
        index: 1,
    };
    assert!(set(&mut p, &station, GeometryField::Y, 4.0));
    assert!(set(&mut p, &station, GeometryField::Chord, 0.75));
    assert!(set(&mut p, &frame, GeometryField::X, 3.6));
    assert!(set(&mut p, &cutout, GeometryField::XEnd, 3.1));
    assert!(set(&mut p, &rib, GeometryField::Y, 0.95));
    let aileron = GeometryItem::ControlSurface {
        component: "wing".into(),
        index: 1,
    };
    let width = GeometryItem::HalfWidth { index: 8 };
    let height = GeometryItem::Height { index: 7 };
    assert!(set(&mut p, &aileron, GeometryField::YEnd, 3.7));
    assert!(set(&mut p, &aileron, GeometryField::SurfaceChordPct, 24.0));
    assert!(set(&mut p, &width, GeometryField::HalfWidth, 0.58));
    assert!(set(&mut p, &height, GeometryField::Upper, 0.6));
    assert!(project::validate(&p).is_empty());
    let saved = project::from_json(&project::to_json(&p)).unwrap();
    let built = project::build(&saved, "test.json").unwrap();
    assert_eq!(built.derived.wing.half_span_m, 4.0);
    assert_eq!(built.derived.wing.planform.tip_chord_m, 0.75);
}

/// Rib and actuator move with the support, the support at an end of the
/// surface with that end; a rib of two surfaces stays.
#[test]
fn supports_take_their_rib_along() {
    let ribs = |p: &Project| -> Vec<f64> { p.components.wing.ribs.iter().map(|r| r.y_m).collect() };
    let mut p = example(EXAMPLES[0]);
    let hinge = GeometryItem::Support {
        component: "wing".into(),
        surface: 0,
        index: 0,
    };
    assert!(ribs(&p).contains(&0.94));
    assert!(set(&mut p, &hinge, GeometryField::Y, 1.1));
    assert_eq!(p.components.wing.control_surfaces[0].hinges[0].y_m, 1.1);
    assert!(ribs(&p).contains(&1.1) && !ribs(&p).contains(&0.94));

    let mut p = example("starship/STARSHIP_PROJECT.json");
    let before = ribs(&p);
    let flap = GeometryItem::ControlSurface {
        component: "wing".into(),
        index: 0,
    };
    assert!(before.contains(&3.531));
    assert!(set(&mut p, &flap, GeometryField::YEnd, 3.4));
    let surfaces = &p.components.wing.control_surfaces;
    assert_eq!(surfaces[0].hinges[1].y_m, 3.4);
    assert_eq!(surfaces[1].hinges[0].y_m, 3.531);
    assert_eq!(ribs(&p), before, "the rib also carries the outer flap");
}

/// Every frame can be moved by 1 cm: the structure ranges and longerons
/// that end at it follow, and the project stays valid.
#[test]
fn structure_follows_the_frames() {
    for file in EXAMPLES {
        let original = example(file);
        for index in 0.. {
            let item = GeometryItem::Frame { index };
            let Some(old) = fields(&original, &item).first().copied() else {
                break;
            };
            for shift in [-0.01, 0.01] {
                let mut p = original.clone();
                assert!(set(&mut p, &item, GeometryField::X, old.value + shift));
                let errors = project::validate(&p);
                assert!(errors.is_empty(), "{file} {index}: {errors:?}");
            }
        }
    }
}

/// The attachment frames follow the webs, whatever moves these; the frame
/// keeps its small distance from the web.
#[test]
fn frames_follow_the_webs() {
    let frame = |p: &Project, name: &str| {
        let fuselage = p.components.fuselage.as_ref().unwrap();
        fuselage.frames.iter().find(|f| f.name == name).unwrap().x_m
    };
    for file in EXAMPLES {
        let original = example(file);
        let web = GeometryItem::Web {
            component: "wing".into(),
            number: 1,
        };
        let mut p = original.clone();
        let old = fields(&p, &web)[0];
        assert!(set(&mut p, &web, old.field, old.value + 0.02));
        let root_chord = stations(&p, "wing")[0].chord_m.unwrap();
        let shift = match old.field {
            GeometryField::WebX => 0.02,
            _ => 0.02 / 100.0 * root_chord,
        };
        let moved = frame(&p, "main_spar") - frame(&original, "main_spar");
        assert!((moved - shift).abs() < 2e-6, "{file}: {moved} {shift}");
        assert_eq!(frame(&p, "rear_spar"), frame(&original, "rear_spar"));
        let errors = project::validate(&p);
        assert!(errors.is_empty(), "{file}: {errors:?}");
        // the frame now lies between whole millimetres: segments and
        // sections still fit
        let built = project::build(&p, "test.json").unwrap();
        for d in &built.diagnostics {
            assert_ne!(d.severity, CheckSeverity::Error, "{file}: {}", d.message);
        }
    }
    // root chord: both spars
    let original = example(EXAMPLES[0]);
    let mut p = original.clone();
    let root = GeometryItem::Station {
        component: "wing".into(),
        index: 0,
    };
    assert!(set(&mut p, &root, GeometryField::Chord, 1.38));
    for (name, pct) in [("main_spar", 0.30), ("rear_spar", 0.72)] {
        let moved = frame(&p, name) - frame(&original, name);
        assert!((moved - 0.1 * pct).abs() < 2e-6, "{name}: {moved}");
    }
}

/// A bay beside a web becomes a tank whose capacity, ballast and centre of
/// gravity follow from its volume; changing the used share scales the fuel.
#[test]
fn a_bay_becomes_a_wet_zone() {
    let mut p = example("vtail4/VTAIL4_PROJECT.json");
    assert!(
        !can_add_wet_zone(&p, 2, false),
        "no web behind the last one"
    );
    assert!(remove_tank(&mut p, 0));
    // the box between the spars and the nose ahead of it
    assert_eq!(add_wet_zone(&mut p, 1, false), Some(0));
    assert_eq!(add_wet_zone(&mut p, 1, true), Some(1));
    assert!(!can_add_wet_zone(&p, 2, true), "the same bay");
    let errors = project::validate(&p);
    assert!(errors.is_empty(), "{errors:?}");

    let built = project::build(&p, "test").unwrap();
    let capacity = |p: &Project, k: usize| {
        let tank = &p.components.wing.fuel_tanks[k];
        project::fuel::capacity_kg(p, tank).unwrap()
    };
    let box_kg = capacity(&p, 0);
    let load = project::fuel::load(&p, &built.derived.wing, 2.0 * box_kg + 10.0, false);
    assert!((load[0].mass_kg() - box_kg).abs() < 1e-9);
    assert!((load[1].mass_kg() - 5.0).abs() < 1e-9);

    let tank = GeometryItem::Tank { index: 0 };
    assert!(set(&mut p, &tank, GeometryField::VolumeUsePct, 40.0));
    assert!((capacity(&p, 0) - 0.5 * box_kg).abs() < 1e-6 * box_kg);
}
