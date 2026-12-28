//! Adding and removing rows of the geometry tables
//! (`project::geometry_rows`).

use mulabit_core::project::geometry_edit::{planform, stations};
use mulabit_core::project::geometry_rows::{
    add_cutout, add_frame, add_outline_point, add_station, can_remove_frame, remove_cutout,
    remove_frame, remove_outline_point, remove_station, set_frame_purpose, CutoutKind, Outline,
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

/// Only a reference to the frame keeps it, not any equal text; a frame of a
/// pressure bulkhead stays also without a purpose.
#[test]
fn only_references_keep_a_frame() {
    let mut p = example("legacy/LEGACY_PROJECT.json");
    let new = add_frame(&mut p, 0).unwrap();
    let zone = p.components.wing.layup_zones[0].name.clone();
    p.components.fuselage.as_mut().unwrap().frames[new].name = zone;
    assert!(can_remove_frame(&p, new));
    assert!(remove_frame(&mut p, new));
    assert_eq!(p, example("legacy/LEGACY_PROJECT.json"));

    let mut p = example("starship/STARSHIP_PROJECT.json");
    let fuselage = p.components.fuselage.as_mut().unwrap();
    let bulkhead = fuselage.pressurization.as_ref().unwrap();
    let name = bulkhead.forward_bulkhead.frame.clone();
    let index = fuselage.frames.iter().position(|f| f.name == name);
    let index = index.unwrap();
    fuselage.frames[index].purpose = FramePurpose::Other;
    fuselage.frames[index].carries.clear();
    assert!(!can_remove_frame(&p, index));
    let before = p.clone();
    assert!(!remove_frame(&mut p, index));
    assert_eq!(p, before);
}

/// The purpose there and back gives the project back. While the spar
/// attachment moves there are three of them: an input error, and the derived
/// segments keep their state until the old one is gone.
#[test]
fn frame_purpose_is_changed() {
    let mut file = example("legacy/LEGACY_PROJECT.json");
    // one structure range ahead of and between the spar frames: a range that
    // ends at the old spar frame would not fit the segments afterwards
    let fuselage = file.components.fuselage.as_mut().unwrap();
    let ranges = &mut fuselage.structure.as_mut().unwrap().ranges;
    ranges[0].x_end_m = ranges[1].x_end_m;
    ranges.remove(1);
    let built = project::build(&file, "test.json").unwrap();
    let original = built.input_project().clone();
    let segments = |p: &Project| p.components.fuselage.as_ref().unwrap().segments.clone();
    assert!(!segments(&original).is_empty());

    let mut p = original.clone();
    let new = add_frame(&mut p, 0).unwrap();
    let with_frame = p.clone();
    let count = p.components.fuselage.as_ref().unwrap().frames.len();
    assert!(!set_frame_purpose(&mut p, count, FramePurpose::Gear));
    assert_eq!(p, with_frame);
    assert!(set_frame_purpose(&mut p, new, FramePurpose::Gear));
    assert!(!can_remove_frame(&p, new));
    assert!(set_frame_purpose(&mut p, new, FramePurpose::Other));
    assert_eq!(p, with_frame);

    let frames = &p.components.fuselage.as_ref().unwrap().frames;
    let spar = |f: &project::Frame| f.purpose == FramePurpose::SparAttachment;
    let old = frames.iter().position(spar).unwrap();
    assert!(set_frame_purpose(&mut p, new, FramePurpose::SparAttachment));
    assert!(!project::validate(&p).is_empty());
    assert_eq!(segments(&p), segments(&with_frame));
    assert!(set_frame_purpose(&mut p, old, FramePurpose::Other));
    assert_eq!(project::validate(&p), []);
    assert_ne!(segments(&p), segments(&with_frame));
    assert!(set_frame_purpose(&mut p, old, FramePurpose::SparAttachment));
    assert!(set_frame_purpose(&mut p, new, FramePurpose::Other));
    assert_eq!(p, with_frame);
}

/// x of the spar frames and the limits of the structure ranges [m].
fn spars_and_limits(p: &Project) -> (Vec<f64>, Vec<(f64, f64)>) {
    let fuselage = p.components.fuselage.as_ref().unwrap();
    let frames = fuselage.frames.iter();
    let mut spars: Vec<f64> = frames
        .filter(|f| f.purpose == FramePurpose::SparAttachment)
        .map(|f| f.x_m)
        .collect();
    spars.sort_by(f64::total_cmp);
    let ranges = &fuselage.structure.as_ref().unwrap().ranges;
    let limits = ranges.iter().map(|r| (r.x_start_m, r.x_end_m)).collect();
    (spars, limits)
}

/// A spar attachment moves to another frame in two choices, in either order:
/// the limits of the structure ranges at the old frame follow, the project is
/// valid and, with the frame inside the wing root, can be built. The way back
/// gives the project back.
#[test]
fn ranges_follow_a_moved_spar_attachment() {
    for file in EXAMPLES {
        let file_project = example(file);
        let built = project::build(&file_project, "test.json").unwrap();
        let mut original = built.input_project().clone();
        let frames = &original.components.fuselage.as_ref().unwrap().frames;
        let spar = |f: &project::Frame| f.purpose == FramePurpose::SparAttachment;
        let front = frames.iter().position(spar).unwrap();
        // a free frame between the spars of every example
        let between = add_frame(&mut original, front).unwrap();
        let frames = original
            .components
            .fuselage
            .as_ref()
            .unwrap()
            .frames
            .clone();
        let with = |purpose| {
            let found = frames.iter().enumerate();
            let found = found.filter(move |(_, f)| f.purpose == purpose);
            found.map(|(k, _)| k).collect::<Vec<_>>()
        };
        let mut built_moves = 0;
        for old in with(FramePurpose::SparAttachment) {
            // the nearest one ahead and behind
            let free = with(FramePurpose::Other);
            let ahead = free.iter().rfind(|k| **k < old);
            let behind = free.iter().find(|k| **k > old);
            for new in ahead.into_iter().chain(behind).copied() {
                let context = format!("{file}: {} to {}", frames[old].name, frames[new].name);
                let gain = (new, FramePurpose::SparAttachment);
                let lose = (old, FramePurpose::Other);
                let mut results = Vec::new();
                for clicks in [[gain, lose], [lose, gain]] {
                    let mut p = original.clone();
                    assert!(set_frame_purpose(&mut p, clicks[0].0, clicks[0].1));
                    assert!(!project::validate(&p).is_empty(), "{context}");
                    assert_eq!(spars_and_limits(&p).1, spars_and_limits(&original).1);
                    assert!(set_frame_purpose(&mut p, clicks[1].0, clicks[1].1));
                    assert_eq!(project::validate(&p), [], "{context}");
                    let (spars, limits) = spars_and_limits(&p);
                    assert_eq!(limits[0].1, spars[0], "{context}");
                    assert_eq!(limits[1], (spars[0], spars[1]), "{context}");
                    assert_eq!(limits[2].0, spars[1], "{context}");
                    results.push(p);
                }
                assert_eq!(results[0], results[1], "{context}");
                let mut p = results.remove(0);
                if new == between {
                    if let Err(e) = project::build(&p, "test.json") {
                        panic!("{context}: {e}");
                    }
                    built_moves += 1;
                }
                assert!(set_frame_purpose(&mut p, old, gain.1));
                assert!(set_frame_purpose(&mut p, new, lose.1));
                assert_eq!(p, original, "{context}");
            }
        }
        assert!(built_moves > 0, "{file}");
    }
}

/// Limits that would not fit stay as they are, and the project is not
/// changed beyond the purpose.
#[test]
fn ranges_stay_if_the_moved_limits_do_not_fit() {
    let file_project = example("vtail4/VTAIL4_PROJECT.json");
    let built = project::build(&file_project, "test.json").unwrap();
    let mut p = built.input_project().clone();
    let fuselage = p.components.fuselage.as_mut().unwrap();
    // a limit of its own between the old and the new rear spar frame
    let ranges = &mut fuselage.structure.as_mut().unwrap().ranges;
    let mut tail = ranges[2].clone();
    ranges[2].x_end_m = 3.3;
    tail.x_start_m = 3.3;
    ranges.push(tail);
    let frames = &fuselage.frames;
    let index = |name: &str| frames.iter().position(|f| f.name == name).unwrap();
    let (old, new) = (index("rear_spar"), index("rear_seat_back"));
    let limits = spars_and_limits(&p).1;
    assert!(set_frame_purpose(&mut p, new, FramePurpose::SparAttachment));
    assert!(set_frame_purpose(&mut p, old, FramePurpose::Other));
    assert_eq!(spars_and_limits(&p).1, limits);
    assert!(!project::validate(&p).is_empty());
}

/// Longest stretch of a range without a frame or cutout, by samples of
/// 1 mm [m].
fn longest_free_stretch(f: &project::Fuselage, range: (f64, f64)) -> f64 {
    const STEP_M: f64 = 0.001;
    let (mut longest, mut run, mut x) = (0.0f64, 0.0, range.0);
    while x < range.1 {
        let frame = f.frames.iter().any(|o| (o.x_m - x).abs() < 0.5 * STEP_M);
        let cut = f.cutouts.iter().any(|c| c.x_start_m < x && x < c.x_end_m);
        run = if frame || cut { 0.0 } else { run + STEP_M };
        longest = longest.max(run);
        x += STEP_M;
    }
    longest
}

/// A new cutout lies in a free frame bay inside the contour, the project
/// with it can be built; removing it gives the project back.
#[test]
fn cutouts_are_added_and_removed() {
    for file in EXAMPLES {
        let original = example(file);
        let fuselage = original.components.fuselage.as_ref().unwrap();
        let count = fuselage.cutouts.len();
        let mut added = 0;
        for segment in &fuselage.segments {
            let range = (segment.x_start_m, segment.x_end_m);
            for kind in [CutoutKind::Canopy, CutoutKind::SideOpening] {
                let context = format!("{file} {} {kind:?}", segment.name);
                let mut p = original.clone();
                // the canopy of the Legacy leaves no room above the wing
                let Some(new) = add_cutout(&mut p, range, kind) else {
                    let free = longest_free_stretch(fuselage, range);
                    assert!(free < 0.11, "{context}: {free} m are free");
                    assert_eq!(p, original, "{context}");
                    continue;
                };
                added += 1;
                assert_eq!(new, count, "{context}");
                let f = p.components.fuselage.as_ref().unwrap();
                let c = &f.cutouts[new];
                assert!(range.0 < c.x_start_m && c.x_end_m < range.1, "{context}");
                assert!(
                    f.cutouts[..count]
                        .iter()
                        .all(|o| o.x_end_m <= c.x_start_m || c.x_end_m <= o.x_start_m),
                    "{context}"
                );
                assert!(
                    f.frames
                        .iter()
                        .all(|frame| frame.x_m < c.x_start_m || c.x_end_m < frame.x_m),
                    "{context}"
                );
                for x in [c.x_start_m, c.x_end_m] {
                    let h = f.height_at(x).unwrap();
                    assert!(c.z_above_m > h.axis_z_m, "{context}");
                    assert!(c.z_above_m < h.axis_z_m + h.upper_m, "{context}");
                    if let Some(top) = c.z_below_m {
                        assert!(top > c.z_above_m && top < h.axis_z_m + h.upper_m);
                    }
                }
                assert_eq!(c.z_below_m.is_some(), kind == CutoutKind::SideOpening);
                if let Err(e) = project::build(&p, file) {
                    panic!("{context}: {e}");
                }
                assert!(remove_cutout(&mut p, new), "{context}");
                assert_eq!(p, original, "{context}");
            }
        }
        assert!(added >= 2, "{file}");
        // the cutouts of the example can go too
        let mut p = original.clone();
        for index in (0..count).rev() {
            assert!(remove_cutout(&mut p, index), "{file} {index}");
        }
        assert!(!remove_cutout(&mut p, 0));
        if let Err(e) = project::build(&p, file) {
            panic!("{file} without cutouts: {e}");
        }
    }
}

/// No room between the stations: nothing changes.
#[test]
fn cutout_without_room_is_refused() {
    let original = example("legacy/LEGACY_PROJECT.json");
    let mut p = original.clone();
    let x = original.components.fuselage.as_ref().unwrap().frames[0].x_m;
    assert_eq!(add_cutout(&mut p, (x, x + 0.05), CutoutKind::Canopy), None);
    assert_eq!(p, original);
}

/// No opening under the cowling: it carries nothing. The VariEze has its
/// engine behind the firewall at x = 3.45 m, tail of the outline 4.32 m; the
/// longest bay of the rear segment is the cowling (0.87 m). The opening goes
/// into the bay between rear spar frame (3.156 m) and firewall, 0.294 m, with
/// 10 % of it closed at each end: 3.1854 ... 3.4206 m.
#[test]
fn no_cutout_under_the_cowling() {
    let original = example("varieze/VARIEZE_PROJECT.json");
    let fuselage = original.components.fuselage.as_ref().unwrap();
    let rear = fuselage.segments.iter().find(|s| s.name == "rear");
    let range = rear.map_or((3.156, 4.32), |s| (s.x_start_m, s.x_end_m));
    for range in [range, (3.156, 4.32)] {
        let mut p = original.clone();
        let new = add_cutout(&mut p, range, CutoutKind::SideOpening).unwrap();
        let c = &p.components.fuselage.as_ref().unwrap().cutouts[new];
        assert!((c.x_start_m - 3.1854).abs() < 1e-6, "{}", c.x_start_m);
        assert!((c.x_end_m - 3.4206).abs() < 1e-6, "{}", c.x_end_m);
    }
    // the cowling alone has no room
    let mut p = original.clone();
    assert_eq!(
        add_cutout(&mut p, (3.45, 4.32), CutoutKind::SideOpening),
        None
    );
    assert_eq!(p, original);
}
