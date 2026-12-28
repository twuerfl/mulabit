//! Ribs (wing, tails) and frames (fuselage): panel boundaries of the
//! lay-up zones (for the buckling analysis) and the check that every load
//! introduction point sits on a frame or rib (docs/PROJECT.md "Ribs and
//! frames").

use super::box_layout::structure_with_spars;
use super::checks::{CheckDiagnostic, CheckSeverity};
use super::derive::{Derived, SurfaceGeometry};
use super::model::*;
use crate::consts::{CM_PER_M, PERCENT_PER_UNIT};
use crate::input::json::{InputError, Step, Web};
use crate::tolerance::DERIVED_POSITION_M;

/// Largest distance of a load introduction point (spar attachment, gear,
/// hinge, actuator) from the frame or rib that carries it [m]. Chosen by
/// the port: a frame or rib with its flanges and fittings is 20-60 mm wide
/// in light aircraft, so a fitting within 30 mm of the station bolts to
/// it. Larger values accept a fitting that misses the frame, smaller ones
/// flag fittings on the frame flange.
pub const LOAD_INTRODUCTION_TOLERANCE_M: f64 = 0.03;

/// Axis of panel boundaries.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, schemars::JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum PanelAxis {
    /// Span station y of the component (vertical tail: height).
    Span,
    /// Fuselage station x (global).
    Fuselage,
}

/// Panel boundaries of the zones of one owner (component, control
/// surface, fuselage segment), ascending: every rib or frame and, where none
/// stands at an end, what supports the skin there (docs/PROJECT.md "Panel
/// boundaries"):
/// * symmetry plane of a wing or a tail with a continuous skin: nothing. The
///   first bay reaches from the first rib to its mirror image, so the first
///   station is negative; a rib at y = 0 closes it.
/// * surface tip, fin root, kink of a V-tail, ends of a control surface:
///   taken as supported.
/// * end of a fuselage segment: the next frame beyond it; at the nose and
///   the tail the end of the fuselage, taken as supported.
///
/// Without ribs or frames only the two ends (a long panel).
#[derive(Clone, Debug, PartialEq)]
pub struct PanelBoundaries {
    /// Owner key as in the zone reports ("wing", "wing/aileron",
    /// "fuselage/rear", "vertical_tail").
    pub owner: String,
    pub axis: PanelAxis,
    pub stations_m: Vec<f64>,
    /// The first and the last station are frames (a fuselage segment between
    /// two frames is one bay even without a frame inside).
    pub ends_on_frames: bool,
}

fn boundaries(start: f64, end: f64, inner: impl Iterator<Item = f64>) -> Vec<f64> {
    let mut stations = vec![start];
    let mut inner: Vec<f64> = inner
        .filter(|&s| s > start + DERIVED_POSITION_M && s < end - DERIVED_POSITION_M)
        .collect();
    inner.sort_by(f64::total_cmp);
    inner.dedup_by(|a, b| (*a - *b).abs() < DERIVED_POSITION_M);
    stations.extend(inner);
    stations.push(end);
    stations
}

/// [`boundaries`] of a wing or tail whose skin runs through the symmetry
/// plane: without a rib at y = 0 the first bay ends at the mirrored first rib.
fn continuous_boundaries(end: f64, ribs: &[f64]) -> Vec<f64> {
    let mut stations = boundaries(0.0, end, ribs.iter().copied());
    let supported = ribs.iter().any(|y| y.abs() <= DERIVED_POSITION_M);
    if !supported && stations.len() > 2 {
        stations[0] = -stations[1];
    }
    stations
}

/// Panel boundaries of every owner of lay-up zones (and of the vertical
/// tail). Accessor for the buckling analysis (ROADMAP step 4).
pub fn panel_boundaries(project: &Project, derived: &Derived) -> Vec<PanelBoundaries> {
    let c = &project.components;
    let mut out = Vec::new();
    let ribs = |list: &[Rib]| list.iter().map(|r| r.y_m).collect::<Vec<f64>>();
    let wing_ribs = ribs(&c.wing.ribs);
    out.push(PanelBoundaries {
        owner: "wing".into(),
        axis: PanelAxis::Span,
        stations_m: continuous_boundaries(derived.wing.half_span_m, &wing_ribs),
        ends_on_frames: false,
    });
    let tail_ribs = c.horizontal_tail.as_ref().map(|t| ribs(&t.ribs));
    if let (Some(tail_ribs), Some(geometry)) = (&tail_ribs, &derived.horizontal_tail) {
        // the kink in the middle of a V-tail holds the skin like a rib
        let kinked = project.horizontal_surface_role() == HorizontalSurfaceRole::VTail;
        out.push(PanelBoundaries {
            owner: "horizontal_tail".into(),
            axis: PanelAxis::Span,
            stations_m: if kinked {
                boundaries(0.0, geometry.half_span_m, tail_ribs.iter().copied())
            } else {
                continuous_boundaries(geometry.half_span_m, tail_ribs)
            },
            ends_on_frames: false,
        });
    }
    let fin_ribs = c.vertical_tail.as_ref().map(|f| ribs(&f.ribs));
    if let (Some(fin), Some(fin_ribs)) = (&c.vertical_tail, &fin_ribs) {
        out.push(PanelBoundaries {
            owner: "vertical_tail".into(),
            axis: PanelAxis::Span,
            stations_m: boundaries(0.0, fin.height_m, fin_ribs.iter().copied()),
            ends_on_frames: false,
        });
    }
    for (parent, surfaces) in c.control_surface_lists() {
        for surface in surfaces {
            out.push(PanelBoundaries {
                owner: format!("{}/{}", parent.key(), surface.name),
                axis: PanelAxis::Span,
                stations_m: boundaries(
                    surface.y_start_m,
                    surface.y_end_m,
                    surface
                        .ribs
                        .iter()
                        .map(|r| r.y_m)
                        .chain(surface.hinges.iter().map(|h| h.y_m)),
                ),
                ends_on_frames: false,
            });
        }
    }
    if let Some(fuselage) = &c.fuselage {
        let frames = || fuselage.frames.iter().map(|f| f.x_m);
        let (nose, tail) = fuselage
            .x_range_m()
            .unwrap_or((f64::INFINITY, f64::NEG_INFINITY));
        for segment in &fuselage.segments {
            let (start, end) = (segment.x_start_m, segment.x_end_m);
            // the last frame up to the start and the first from the end on
            let before = frames()
                .filter(|x| *x <= start + DERIVED_POSITION_M)
                .max_by(f64::total_cmp);
            let behind = frames()
                .filter(|x| *x >= end - DERIVED_POSITION_M)
                .min_by(f64::total_cmp);
            out.push(PanelBoundaries {
                owner: format!("fuselage/{}", segment.name),
                axis: PanelAxis::Fuselage,
                stations_m: boundaries(
                    before.unwrap_or(start.min(nose)),
                    behind.unwrap_or(end.max(tail)),
                    frames(),
                ),
                ends_on_frames: before.is_some() && behind.is_some(),
            });
        }
    }
    out
}

/// Panel boundaries of the owner of a zone (key as in the zone reports).
pub fn zone_panel_boundaries(
    project: &Project,
    derived: &Derived,
    owner: &str,
) -> Option<PanelBoundaries> {
    panel_boundaries(project, derived)
        .into_iter()
        .find(|p| p.owner == owner)
}

/// Webs of the cross sections along the span: one entry per section
/// station, ascending, with the webs in force when the station is computed.
/// A later `webs` step replaces the webs of the same number and, with
/// `last`, their count (the spar lines of a cranked wing are entered as
/// several `webs` steps between the `wing_sections` steps). Without
/// sections one entry at y = 0 with the final webs.
fn web_stations(structure: &[Step]) -> Vec<(f64, Vec<Web>)> {
    let mut webs: Vec<Web> = Vec::new();
    let mut stations: Vec<(f64, Vec<Web>)> = Vec::new();
    for step in structure {
        match step {
            Step::Webs(step) => {
                for web in &step.webs {
                    webs.retain(|w| w.number != web.number && !(web.last && w.number > web.number));
                    webs.push(*web);
                }
                if step.zero_web_count {
                    webs.clear();
                }
                webs.sort_by_key(|w| w.number);
            }
            Step::WingSections(sections) => {
                stations.extend(sections.stations_m.iter().map(|&y| (y, webs.clone())));
            }
            _ => {}
        }
    }
    if stations.is_empty() {
        stations.push((0.0, webs));
    }
    stations.sort_by(|a, b| a.0.total_cmp(&b.0));
    stations
}

/// The webs of a structure at span station `y_m`: linear between the
/// computed section stations (chord position and offset by web number), the
/// end stations beyond them.
pub fn webs_at(structure: &[Step], y_m: f64) -> Vec<Web> {
    let stations = web_stations(structure);
    let next = stations.partition_point(|(y, _)| *y <= y_m);
    if next == 0 {
        return stations[0].1.clone();
    }
    let (y0, inner) = &stations[next - 1];
    let Some((y1, outer)) = stations.get(next) else {
        return inner.clone();
    };
    let t = (y_m - y0) / (y1 - y0);
    let linear = |a: f64, b: f64| if a == b { a } else { a + (b - a) * t };
    inner
        .iter()
        .map(|w| {
            let Some(o) = outer.iter().find(|o| o.number == w.number) else {
                return *w;
            };
            Web {
                upper_chord_pct: linear(w.upper_chord_pct, o.upper_chord_pct),
                upper_offset_cm: linear(w.upper_offset_cm, o.upper_offset_cm),
                lower_chord_pct: linear(w.lower_chord_pct, o.lower_chord_pct),
                lower_offset_cm: linear(w.lower_offset_cm, o.lower_offset_cm),
                ..*w
            }
        })
        .collect()
}

/// Global x of the webs of a lifting surface at its root (upper ends).
fn root_web_x(surface: &LiftingSurface, geometry: &SurfaceGeometry) -> Vec<f64> {
    webs_at(&structure_with_spars(surface), 0.0)
        .into_iter()
        .map(|w| {
            geometry.global_x(0.0, w.upper_chord_pct / PERCENT_PER_UNIT)
                + w.upper_offset_cm / CM_PER_M
        })
        .collect()
}

/// A load introduction point on the fuselage.
#[derive(Clone, Debug, PartialEq)]
pub struct LoadIntroduction {
    /// German description.
    pub label: String,
    /// Global x [m].
    pub x_m: f64,
    /// Name of the point (gear, engine), for `carries`.
    pub point: Option<String>,
}

/// The load introduction points on the fuselage: wing, horizontal- and
/// vertical-tail webs at the root (spar attachments), the gear points of the nose-gear
/// input. Main gear points inside the wing root chord are carried by the
/// wing and skipped.
pub fn load_introductions(project: &Project, derived: &Derived) -> Vec<LoadIntroduction> {
    let c = &project.components;
    let mut out = Vec::new();
    for (k, x) in root_web_x(&c.wing, &derived.wing).into_iter().enumerate() {
        out.push(LoadIntroduction {
            label: format!("Flügel-Holmanschluss Steg {}", k + 1),
            x_m: x,
            point: None,
        });
    }
    if let (Some(tail), Some(geometry)) = (&c.horizontal_tail, &derived.horizontal_tail) {
        let connection = match tail.role {
            HorizontalSurfaceRole::Tail => "Höhenleitwerksanschluss",
            HorizontalSurfaceRole::Canard => "Canard-Anschluss",
            HorizontalSurfaceRole::VTail => "V-Leitwerksanschluss",
        };
        for (k, x) in root_web_x(tail, geometry).into_iter().enumerate() {
            out.push(LoadIntroduction {
                label: format!("{connection} Steg {}", k + 1),
                x_m: x,
                point: None,
            });
        }
    }
    if let (Some(fin), Some(geometry)) = (
        // fins on the wing tips do not touch the fuselage
        c.vertical_tail
            .as_ref()
            .filter(|fin| fin.wing_tips().is_none())
            .and_then(VerticalTail::structural_surface),
        &derived.vertical_tail_surface,
    ) {
        for (k, x) in root_web_x(&fin, geometry).into_iter().enumerate() {
            out.push(LoadIntroduction {
                label: format!("Seitenleitwerksanschluss Steg {}", k + 1),
                x_m: x,
                point: None,
            });
        }
    }
    let wing_root = (
        derived.wing.global_x(0.0, 0.0),
        derived.wing.global_x(0.0, 1.0),
    );
    if let Some(gear) = project
        .load_cases
        .regulation
        .as_ref()
        .and_then(|r| r.nose_gear.as_ref())
    {
        for (label, name) in [
            ("Bugfahrwerk", &gear.wheel),
            ("Hauptfahrwerk", &gear.main_gear),
        ] {
            let Some(point) = derived.points.get(name) else {
                continue;
            };
            if point.x_m >= wing_root.0 && point.x_m <= wing_root.1 {
                continue;
            }
            out.push(LoadIntroduction {
                label: format!("{label} ({name})"),
                x_m: point.x_m,
                point: Some(name.clone()),
            });
        }
    }
    out
}

/// Checks of ribs and frames.
pub fn check(project: &Project, derived: &Derived) -> Vec<CheckDiagnostic> {
    use CheckSeverity::*;
    let mut out = Vec::new();
    let mut add = |severity, component: &str, check: &str, message: String| {
        out.push(CheckDiagnostic {
            severity,
            component: component.into(),
            check: check.into(),
            message,
        })
    };
    let c = &project.components;
    // ribs inside the span
    let mut surfaces: Vec<(&str, &[Rib], f64)> =
        vec![("wing", &c.wing.ribs, derived.wing.half_span_m)];
    if let (Some(tail), Some(geometry)) = (&c.horizontal_tail, &derived.horizontal_tail) {
        surfaces.push(("horizontal_tail", &tail.ribs, geometry.half_span_m));
    }
    if let Some(fin) = &c.vertical_tail {
        surfaces.push(("vertical_tail", &fin.ribs, fin.height_m));
    }
    for (component, ribs, end) in &surfaces {
        for rib in *ribs {
            if rib.y_m < -DERIVED_POSITION_M || rib.y_m > end + DERIVED_POSITION_M {
                add(
                    Error,
                    component,
                    "rib_range",
                    format!("Rippe bei y = {} m außerhalb 0 … {end:.3} m", rib.y_m),
                );
            }
        }
    }
    for (parent, list) in c.control_surface_lists() {
        for surface in list {
            let range =
                surface.y_start_m - DERIVED_POSITION_M..=surface.y_end_m + DERIVED_POSITION_M;
            for rib in surface.ribs.iter().filter(|r| !range.contains(&r.y_m)) {
                add(
                    Error,
                    &format!("{}/{}", parent.key(), surface.name),
                    "rib_range",
                    format!(
                        "Rippe bei y = {} m außerhalb {} … {} m",
                        rib.y_m, surface.y_start_m, surface.y_end_m
                    ),
                );
            }
        }
    }
    // hinges and actuators on ribs (only where ribs are given)
    for (parent, list) in c.control_surface_lists() {
        let ribs = super::geometry_edit::ribs(project, parent.key());
        if ribs.is_empty() {
            continue;
        }
        for surface in list {
            let mut points: Vec<(String, f64)> = surface
                .hinges
                .iter()
                .enumerate()
                .map(|(k, h)| (h.support.station_label(k), h.y_m))
                .collect();
            if let Some(y) = surface.actuator.and_then(|a| a.y_m) {
                points.push(("Ruderantrieb".into(), y));
            }
            for (label, y) in points {
                let nearest = ribs
                    .iter()
                    .map(|r| (r.y_m - y).abs())
                    .fold(f64::INFINITY, f64::min);
                if nearest > LOAD_INTRODUCTION_TOLERANCE_M {
                    add(
                        Warning,
                        parent.key(),
                        "load_introduction_on_rib",
                        format!(
                            "{} „{}“: {label} bei y = {y} m liegt auf keiner Rippe (nächste {:.0} mm entfernt, Toleranz {:.0} mm)",
                            match parent {
                                ParentComponent::HorizontalTail => {
                                    project.horizontal_surface_role().label()
                                }
                                _ => parent.label(),
                            },
                            surface.label.as_deref().unwrap_or(&surface.name),
                            nearest * 1000.0,
                            LOAD_INTRODUCTION_TOLERANCE_M * 1000.0
                        ),
                    );
                }
            }
        }
    }
    let Some(fuselage) = &c.fuselage else {
        return out;
    };
    if fuselage.frames.is_empty() {
        add(
            Info,
            "fuselage",
            "frames",
            "keine Spante angegeben: Lasteinleitung nicht geprüft, Rumpfschalen als lange Felder"
                .into(),
        );
        return out;
    }
    if let Some((x0, x1)) = fuselage.x_range_m() {
        for frame in &fuselage.frames {
            if frame.x_m < x0 - DERIVED_POSITION_M || frame.x_m > x1 + DERIVED_POSITION_M {
                add(
                    Error,
                    "fuselage",
                    "frame_range",
                    format!(
                        "Spant {} bei x = {} m außerhalb des Rumpfes ({x0} … {x1} m)",
                        frame.name, frame.x_m
                    ),
                );
            }
        }
    }
    for introduction in load_introductions(project, derived) {
        let carried_by = introduction.point.as_ref().and_then(|name| {
            fuselage
                .frames
                .iter()
                .find(|f| f.carries.iter().any(|c| c == name))
        });
        let nearest = fuselage
            .frames
            .iter()
            .min_by(|a, b| {
                (a.x_m - introduction.x_m)
                    .abs()
                    .total_cmp(&(b.x_m - introduction.x_m).abs())
            })
            .expect("frames is not empty");
        let distance = (nearest.x_m - introduction.x_m).abs();
        if let Some(frame) = carried_by {
            add(
                Info,
                "fuselage",
                "load_introduction_on_frame",
                format!(
                    "{} bei x = {:.3} m: eingeleitet über Spant {} (x = {} m, carries)",
                    introduction.label, introduction.x_m, frame.name, frame.x_m
                ),
            );
        } else if distance > LOAD_INTRODUCTION_TOLERANCE_M {
            add(
                Warning,
                "fuselage",
                "load_introduction_on_frame",
                format!(
                    "{} bei x = {:.3} m liegt auf keinem Spant (nächster: {} bei x = {} m, {:.0} mm entfernt, Toleranz {:.0} mm)",
                    introduction.label,
                    introduction.x_m,
                    nearest.name,
                    nearest.x_m,
                    distance * 1000.0,
                    LOAD_INTRODUCTION_TOLERANCE_M * 1000.0
                ),
            );
        }
    }
    let has_engine = project
        .load_cases
        .regulation
        .as_ref()
        .is_some_and(|r| r.engine.is_some())
        && !super::regulation::engine_on_wing(project);
    if has_engine
        && !fuselage.frames.iter().any(|f| {
            matches!(
                f.purpose,
                FramePurpose::Firewall | FramePurpose::EngineMount
            )
        })
    {
        add(
            Warning,
            "fuselage",
            "load_introduction_on_frame",
            "Triebwerk ohne Spant für den Motorträger (purpose firewall oder engine_mount)".into(),
        );
    }
    out
}

/// Semantic rules: unique frame names, known points in `carries`.
pub fn validate(project: &Project, errors: &mut Vec<InputError>) {
    use super::derive::point_names::*;
    let derived_points = [
        WING_MAC_LEADING_EDGE,
        WING_NEUTRAL_POINT,
        HORIZONTAL_TAIL_NEUTRAL_POINT,
        VERTICAL_TAIL_CENTER_OF_PRESSURE,
    ];
    let Some(fuselage) = &project.components.fuselage else {
        return;
    };
    let mut seen = std::collections::BTreeSet::new();
    for (i, frame) in fuselage.frames.iter().enumerate() {
        let path = format!("components.fuselage.frames[{i}]");
        if !seen.insert(frame.name.as_str()) {
            errors.push(InputError::new(
                format!("{path}.name"),
                format!("name \"{}\" is used twice", frame.name),
            ));
        }
        for (k, name) in frame.carries.iter().enumerate() {
            let known = project.reference_points.iter().any(|p| &p.name == name)
                || derived_points.contains(&name.as_str());
            if !known {
                errors.push(InputError::new(
                    format!("{path}.carries[{k}]"),
                    format!("unknown point \"{name}\""),
                ));
            }
        }
    }
    super::frame_rings::validate(fuselage, project.laminates.as_ref(), errors);
    validate_engine_compartment(fuselage, errors);
    super::pressurization::validate(fuselage, project.laminates.as_ref(), errors);
}

/// The entered engine compartment: start ahead of the end, reaching the
/// nose or the tail of the outline (the structure lies on one side).
fn validate_engine_compartment(fuselage: &Fuselage, errors: &mut Vec<InputError>) {
    use super::masses::ENGINE_COMPARTMENT_END_TOLERANCE_M as TOLERANCE;
    let (Some(c), Some((nose, tail))) = (fuselage.engine_compartment, fuselage.x_range_m()) else {
        return;
    };
    let path = "components.fuselage.engine_compartment";
    if c.x_end_m <= c.x_start_m {
        errors.push(InputError::new(
            format!("{path}.x_end_m"),
            "must be > x_start_m".to_string(),
        ));
    } else if c.x_start_m > nose + TOLERANCE && c.x_end_m < tail - TOLERANCE {
        errors.push(InputError::new(
            path,
            format!(
                "must reach the nose (x_start_m <= {nose:.3} m) or the tail (x_end_m >= {tail:.3} m) of the outline"
            ),
        ));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn structure(value: serde_json::Value) -> Vec<Step> {
        serde_json::from_value(value).unwrap()
    }

    fn web(number: i64, pct: f64, last: bool) -> serde_json::Value {
        serde_json::json!({"number": number, "shell": 5, "upper_chord_pct": pct,
            "upper_offset_cm": 0.0, "lower_chord_pct": pct, "lower_offset_cm": 0.0, "last": last})
    }

    fn sections(stations: &[f64]) -> serde_json::Value {
        serde_json::json!({"type": "wing_sections", "stations_m": stations, "summary": false,
            "straight_contour": false})
    }

    fn pct(structure: &[Step], y: f64) -> Vec<f64> {
        webs_at(structure, y)
            .iter()
            .map(|w| w.upper_chord_pct)
            .collect()
    }

    /// Webs entered once (in one or several steps) hold over the span.
    #[test]
    fn constant_webs() {
        let s = structure(serde_json::json!([
            {"type": "webs", "webs": [web(1, 25.0, false)]},
            {"type": "webs", "webs": [web(2, 70.0, true)]},
            sections(&[0.0, 1.0, 2.0])
        ]));
        for y in [0.0, 0.7, 5.0] {
            assert_eq!(pct(&s, y), [25.0, 70.0]);
        }
    }

    /// Several `webs` steps: the spar lines of a cranked wing, linear
    /// between the section stations; a web that ends is dropped with `last`.
    #[test]
    fn webs_along_the_span() {
        let s = structure(serde_json::json!([
            {"type": "webs", "webs": [web(1, 26.0, false), web(2, 50.0, false), web(3, 72.0, true)]},
            sections(&[0.0]),
            {"type": "webs", "webs": [web(1, 20.0, false), web(2, 46.0, false), web(3, 80.0, true)]},
            sections(&[2.0]),
            {"type": "webs", "webs": [web(1, 15.0, false), web(2, 70.0, true)]},
            sections(&[4.0])
        ]));
        assert_eq!(pct(&s, 0.0), [26.0, 50.0, 72.0]);
        assert_eq!(pct(&s, 1.0), [23.0, 48.0, 76.0]);
        assert_eq!(pct(&s, 9.0), [15.0, 70.0]);
        let chord_m = 1.0;
        let rear = |y| crate::project::control::rear_web_fraction(&s, y, chord_m);
        assert_eq!(rear(2.0), Some(0.80));
        assert_eq!(rear(4.0), Some(0.70));
    }
}
