//! Adding and removing rows of the geometry tables
//! (`project::geometry_rows`).

use mulabit_core::project::geometry_edit::{planform, stations};
use mulabit_core::project::geometry_rows::{
    add_frame, add_outline_point, add_station, can_remove_frame, remove_frame,
    remove_outline_point, remove_station, Outline,
};
use mulabit_core::project::{self, FramePurpose, Project};
use std::path::PathBuf;

const EXAMPLES: [&str; 4] = [
    "legacy/LEGACY_PROJECT.json",
    "varieze/VARIEZE_PROJECT.json",
    "vtail4/VTAIL4_PROJECT.json",
    "starship/STARSHIP_PROJECT.json",
];

fn example(file: &str) -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(file);
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

/// Samples of a planform: chord and leading edge along the span.
fn shape(p: &Project, component: &str) -> Vec<(f64, f64)> {
    let outline = planform(p, component).unwrap();
    (0..=40)
        .map(|k| outline.chord_at(outline.half_span_m * k as f64 / 40.0))
        .collect()
}

/// A new station keeps the planform; removing it gives the project back.
/// Root and tip stay.
#[test]
fn stations_are_added_and_removed() {
    for file in EXAMPLES {
        let original = example(file);
        for component in ["wing", "horizontal_tail"] {
            let count = stations(&original, component).len();
            if count == 0 {
                continue;
            }
            let mut p = original.clone();
            let new = add_station(&mut p, component, 0).unwrap();
            assert_eq!(
                stations(&p, component).len(),
                count + 1,
                "{file} {component}"
            );
            for (a, b) in shape(&p, component).iter().zip(shape(&original, component)) {
                assert!(
                    (a.0 - b.0).abs() < 1e-5 && (a.1 - b.1).abs() < 1e-5,
                    "{file}"
                );
            }
            assert!(project::validate(&p).is_empty(), "{file}");
            assert!(remove_station(&mut p, component, new), "{file} {component}");
            assert_eq!(p, original, "{file} {component}");
            assert!(!remove_station(&mut p, component, 0));
            assert!(!remove_station(&mut p, component, count - 1));
        }
    }
}

/// A new point of either outline table keeps the outline; removing it
/// gives the project back. Nose and tail stay.
#[test]
fn outline_points_are_added_and_removed() {
    for file in EXAMPLES {
        let original = example(file);
        let Some(fuselage) = original.components.fuselage.as_ref() else {
            continue;
        };
        let (nose, tail) = fuselage.x_range_m().unwrap();
        let samples: Vec<f64> = (0..=50)
            .map(|k| nose + (tail - nose) * k as f64 / 50.0)
            .collect();
        for outline in [Outline::Top, Outline::Side] {
            let mut p = original.clone();
            let new = add_outline_point(&mut p, outline, 1).unwrap();
            let (now, before) = (p.components.fuselage.as_ref().unwrap(), fuselage);
            for &x in &samples {
                let (a, b) = (now.height_at(x).unwrap(), before.height_at(x).unwrap());
                assert!((a.upper_m - b.upper_m).abs() < 1e-5, "{file}");
                let (a, b) = (
                    now.half_width_at(x).unwrap(),
                    before.half_width_at(x).unwrap(),
                );
                assert!((a - b).abs() < 1e-5, "{file}");
            }
            assert!(project::validate(&p).is_empty(), "{file} {outline:?}");
            assert!(
                remove_outline_point(&mut p, outline, new),
                "{file} {outline:?}"
            );
            assert_eq!(p, original, "{file} {outline:?}");
            assert!(!remove_outline_point(&mut p, outline, 0));
        }
    }
}

/// A new frame has no purpose and can be removed again; a frame with a
/// purpose cannot.
#[test]
fn frames_are_added_and_removed() {
    for file in EXAMPLES {
        let original = example(file);
        let Some(fuselage) = original.components.fuselage.as_ref() else {
            continue;
        };
        let mut p = original.clone();
        let new = add_frame(&mut p, 0).unwrap();
        let frames = &p.components.fuselage.as_ref().unwrap().frames;
        assert_eq!(frames.len(), fuselage.frames.len() + 1);
        assert_eq!(frames[new].purpose, FramePurpose::Other);
        assert!(project::validate(&p).is_empty(), "{file}");
        assert!(remove_frame(&mut p, new), "{file}");
        assert_eq!(p, original, "{file}");
        for (index, frame) in fuselage.frames.iter().enumerate() {
            if frame.purpose != FramePurpose::Other {
                assert!(!can_remove_frame(&original, index), "{file} {}", frame.name);
            }
        }
    }
}
