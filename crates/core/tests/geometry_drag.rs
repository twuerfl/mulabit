//! Dragging in the drawings, dimensions that drive the geometry and the
//! shape factor per station of the fuselage (`project::geometry_drag`).

use mulabit_core::input::json::Step;
use mulabit_core::project::geometry_drag::{
    dimensions, drag, drag_moves, section_contour, section_grips, section_values, set_dimension,
    start_values, Plane,
};
use mulabit_core::project::geometry_edit::{fields, set, GeometryField, GeometryItem};
use mulabit_core::project::{self, Project};
use std::path::PathBuf;

const EXAMPLES: [&str; 4] = [
    "legacy/LEGACY_PROJECT.json",
    "varieze/VARIEZE_PROJECT.json",
    "vtail4/VTAIL4_PROJECT.json",
    "starship/STARSHIP_PROJECT.json",
];
const SURFACES: [&str; 3] = ["wing", "horizontal_tail", "vertical_tail"];
/// Length tolerance [m]: the edit rounds to micrometres.
const TOL_M: f64 = 1e-5;

fn example(file: &str) -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(file);
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

/// Every element of a project with the planes it is drawn in.
fn items(p: &Project) -> Vec<(GeometryItem, Vec<Plane>)> {
    let mut list = Vec::new();
    let planform = vec![Plane::Planform];
    for index in 0..10 {
        list.push((GeometryItem::Tank { index }, planform.clone()));
    }
    for component in SURFACES.map(String::from) {
        for index in 0..60 {
            let c = component.clone();
            list.push((
                GeometryItem::Rib {
                    component: c.clone(),
                    index,
                },
                planform.clone(),
            ));
            list.push((
                GeometryItem::Station {
                    component: c.clone(),
                    index,
                },
                planform.clone(),
            ));
            list.push((
                GeometryItem::Web {
                    component: c.clone(),
                    number: index as i64,
                },
                planform.clone(),
            ));
            list.push((
                GeometryItem::ControlSurface {
                    component: c.clone(),
                    index,
                },
                planform.clone(),
            ));
            for surface in 0..3 {
                list.push((
                    GeometryItem::Support {
                        component: c.clone(),
                        surface,
                        index,
                    },
                    planform.clone(),
                ));
            }
        }
    }
    let both = vec![Plane::FuselageTop, Plane::FuselageSide];
    for index in 0..60 {
        list.push((GeometryItem::Frame { index }, both.clone()));
        list.push((GeometryItem::Cutout { index }, both.clone()));
        list.push((GeometryItem::HalfWidth { index }, vec![Plane::FuselageTop]));
        list.push((
            GeometryItem::Height { index },
            vec![Plane::FuselageSide, Plane::FuselageSection],
        ));
    }
    list.retain(|(item, _)| !fields(p, item).is_empty());
    list
}

/// Every dimension reads its own length back, and a slightly longer length
/// entered gives that length (unless the value meets its range).
#[test]
fn dimensions_drive_the_geometry() {
    for file in EXAMPLES {
        let original = example(file);
        let mut count = 0;
        for (item, planes) in items(&original) {
            for plane in planes {
                for (k, d) in dimensions(&original, &item, plane).iter().enumerate() {
                    count += 1;
                    let context = format!("{file} {item:?} {plane:?} {d:?}");
                    let mut p = original.clone();
                    set_dimension(&mut p, &item, d, d.value);
                    assert_eq!(fields(&p, &item), fields(&original, &item), "{context}");
                    let longer = d.value + 0.01;
                    let field = fields(&original, &item)
                        .into_iter()
                        .find(|f| f.field == d.field)
                        .unwrap();
                    let target = d.offset + d.scale * longer;
                    if target < field.min || target > field.max {
                        continue;
                    }
                    assert!(set_dimension(&mut p, &item, d, longer), "{context}");
                    let after = dimensions(&p, &item, plane);
                    assert!(
                        (after[k].value - longer).abs() < TOL_M,
                        "{context}: {after:?}"
                    );
                }
            }
        }
        assert!(count > 20, "{file}: {count} dimensions");
    }
}

/// Dragging moves the named values by the pointer travel; a drag back to
/// the grab point restores the element.
#[test]
fn dragging_follows_the_pointer() {
    for file in EXAMPLES {
        let original = example(file);
        for (item, planes) in items(&original) {
            for plane in planes {
                // grab at the middle of what is there: a planform station at its
                // leading edge, the rest at their first value
                let at = [0.0, 0.0];
                let moves = drag_moves(&original, &item, plane, at);
                let Some(start) = start_values(&original, &item, &moves) else {
                    panic!("{file} {item:?}: values of {moves:?}");
                };
                let mut p = original.clone();
                let delta = [0.002, 0.001];
                drag(&mut p, &item, &moves, &start, delta);
                let now = start_values(&p, &item, &moves).unwrap();
                let limits = fields(&original, &item);
                for ((m, s), n) in moves.iter().zip(&start).zip(&now) {
                    let f = limits.iter().find(|f| f.field == m.field).unwrap();
                    let wanted =
                        (s + m.along[0] * delta[0] + m.along[1] * delta[1]).clamp(f.min, f.max);
                    let tol = if m.field == GeometryField::WebChordPct {
                        1e-4
                    } else {
                        TOL_M
                    };
                    assert!(
                        (n - wanted).abs() < tol,
                        "{file} {item:?} {m:?}: {n} {wanted}"
                    );
                }
                drag(&mut p, &item, &moves, &start, [0.0, 0.0]);
                let back = start_values(&p, &item, &moves).unwrap();
                for (b, s) in back.iter().zip(&start) {
                    assert!((b - s).abs() < 1e-4, "{file} {item:?}");
                }
            }
        }
    }
}

/// A planform station grabbed at the trailing edge changes the chord, at
/// the leading edge its position.
#[test]
fn station_grips_at_both_edges() {
    let p = example(EXAMPLES[0]);
    let station = GeometryItem::Station {
        component: "wing".into(),
        index: 1,
    };
    let y = fields(&p, &station)
        .iter()
        .find(|f| f.field == GeometryField::Y)
        .unwrap()
        .value;
    let planform = project::geometry_edit::planform(&p, "wing").unwrap();
    let (chord, le) = planform.chord_at(y);
    let fields_of = |at: [f64; 2]| -> Vec<GeometryField> {
        drag_moves(&p, &station, Plane::Planform, at)
            .iter()
            .map(|m| m.field)
            .collect()
    };
    assert_eq!(
        fields_of([y, le]),
        [GeometryField::Y, GeometryField::LeadingEdge]
    );
    assert_eq!(
        fields_of([y, le + chord]),
        [GeometryField::Y, GeometryField::Chord]
    );
}

/// The dimensions of the tip station read the entered tables, not the
/// outline shortened by the tip ellipse.
#[test]
fn tip_dimensions_without_the_ellipse() {
    let p = example(EXAMPLES[0]);
    let tip = GeometryItem::Station {
        component: "wing".into(),
        index: 1,
    };
    let values = fields(&p, &tip);
    for d in dimensions(&p, &tip, Plane::Planform) {
        let value = values.iter().find(|f| f.field == d.field).unwrap().value;
        let expected = if d.field == GeometryField::LeadingEdge {
            value
        } else {
            d.value
        };
        assert!((d.value - expected).abs() < 1e-9, "{d:?}");
        assert!((d.offset + d.scale * d.value - value).abs() < 1e-9, "{d:?}");
    }
}

/// The shape grips sit on the contour at 45 deg; dragging one changes its
/// factor, the built RUMP card follows it, and the contour stays closed.
#[test]
fn section_shape_per_station() {
    let mut p = example(EXAMPLES[0]);
    let fuselage = p.components.fuselage.as_ref().unwrap();
    let index = fuselage.height.len() / 2;
    let item = GeometryItem::Height { index };
    let s = section_values(&p, index).unwrap();
    let contour = section_contour(&p, index).unwrap();
    let grips = section_grips(&p, index);
    let upper = grips
        .iter()
        .find(|g| g.moves[0].field == GeometryField::UpperShape)
        .unwrap();
    let nearest = contour
        .iter()
        .map(|c| (c[0] - upper.at[0]).hypot(c[1] - upper.at[1]))
        .fold(f64::INFINITY, f64::min);
    assert!(nearest < 1e-9, "grip on the contour: {nearest}");
    // drag outward so that the factor grows by 0.1
    let wanted = s.upper_factor + 0.1;
    let scale = wanted / s.upper_factor - 1.0;
    let delta = [upper.at[0] * scale, (upper.at[1] - s.axis_z_m) * scale];
    let start = start_values(&p, &item, &upper.moves).unwrap();
    assert!(drag(&mut p, &item, &upper.moves, &start, delta));
    let now = section_values(&p, index).unwrap();
    assert!((now.upper_factor - wanted).abs() < 1e-6, "{now:?}");
    assert_eq!(now.lower_factor, s.lower_factor);
    assert!(project::validate(&p).is_empty());
    // every derived section takes the factor of its place; some near the
    // station differ from the factor of their range
    let built = project::build(&p, "").unwrap();
    let fuselage = p.components.fuselage.as_ref().unwrap();
    let mut changed = 0;
    for step in built.decks.iter().flat_map(|d| &d.document.steps) {
        let Step::FuselageSection(card) = step else {
            continue;
        };
        let range = fuselage.range_shape_factors_at(card.x_m).unwrap();
        let (factor, _) = fuselage.shape_factors_at(card.x_m, range);
        let a = card.half_width_m;
        let s_e = ((a * a + card.upper_height_m.powi(2)) / 2.0).sqrt();
        assert!((card.upper_shape_m - factor * s_e).abs() < 2e-3, "{card:?}");
        if (factor - range.0).abs() > 1e-3 {
            changed += 1;
        }
    }
    assert!(changed > 0);
}

/// The half width of a cross section at a station without a point of the
/// top view adds one there; the outline elsewhere stays.
#[test]
fn section_width_adds_a_point_of_the_top_view() {
    let mut p = example(EXAMPLES[0]);
    let fuselage = p.components.fuselage.as_ref().unwrap();
    let widths: Vec<f64> = fuselage.half_width.iter().map(|w| w.x_m).collect();
    let index = fuselage
        .height
        .iter()
        .position(|h| widths.iter().all(|w| (w - h.x_m).abs() > 1e-3))
        .expect("a station of the side outline without a point of the top view");
    let x = fuselage.height[index].x_m;
    let item = GeometryItem::Height { index };
    let a = section_values(&p, index).unwrap().half_width_m;
    assert!(set(&mut p, &item, GeometryField::HalfWidth, a + 0.02));
    let fuselage = p.components.fuselage.as_ref().unwrap();
    assert_eq!(fuselage.half_width.len(), widths.len() + 1);
    assert!((fuselage.half_width_at(x).unwrap() - a - 0.02).abs() < 1e-9);
    assert!(project::validate(&p).is_empty());
}

/// A shape factor out of range is an input error.
#[test]
fn shape_factor_out_of_range_is_rejected() {
    let mut p = example(EXAMPLES[0]);
    p.components.fuselage.as_mut().unwrap().height[2].upper_shape_factor = Some(2.0);
    let errors = project::validate(&p);
    assert!(
        errors
            .iter()
            .any(|e| e.to_string().contains("upper_shape_factor")),
        "{errors:?}"
    );
}
