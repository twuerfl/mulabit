//! Geometry variables of the optimizer: web positions (STEG with the
//! attached contour boundaries of EINT) and the tapered ply groups (LIVT
//! thickness distributions realized from ply counts at the stations).
//! docs/OPTIMIZER.md, "Web positions" and "Tapered ply groups".

use super::super::model::*;
use crate::consts::PERCENT_PER_UNIT;
use crate::input::json::{SpanValue, Step, Web};

/// Largest chordwise distance between a web and a contour boundary (EINT
/// end point on the upper or lower side) that moves with the web [% of
/// chord]. The boundaries of the spar-cap strip (web position ± an offset
/// in cm) and the end of the box skin just behind a rear web lie within
/// it; a larger value would drag unrelated boundaries along, a smaller one
/// would leave a cap strip behind when its web moves.
pub const ATTACHED_BOUNDARY_PCT: f64 = 2.0;

/// Smallest spanwise length of a ply-drop ramp kept in a realized LIVT
/// distribution [m]: two LIVT points closer than this would make the
/// linear interpolation of the section code divide by a vanishing
/// interval. 0.1 mm, far below any ramp of a real drop (20 ply
/// thicknesses).
pub const MIN_RAMP_M: f64 = 1e-4;

/// Decimals of the realized LIVT values (y in m, thickness in mm) in the
/// generated deck: 0.01 mm / 0.1 mm of span, below the resolution of the
/// section analysis; keeps the free-format words short.
pub const LIVT_DECIMALS: i32 = 5;

/// Decimals of a moved contour boundary [% chord]: removes the
/// floating-point noise of the shift so the deck words stay short.
const POSITION_DECIMALS: i32 = 6;

/// The structure steps of an owner key ("wing", "horizontal_tail",
/// "vertical_tail", "wing/aileron", "fuselage/rear", ...).
pub fn owner_structure_mut<'a>(project: &'a mut Project, key: &str) -> Option<&'a mut Vec<Step>> {
    let c = &mut project.components;
    match key {
        "wing" => Some(&mut c.wing.structure),
        "horizontal_tail" => c.horizontal_tail.as_mut().map(|t| &mut t.structure),
        "vertical_tail" => c.vertical_tail.as_mut().map(|t| &mut t.structure),
        _ => {
            if let Some(segment) = key.strip_prefix("fuselage/") {
                let fuselage = c.fuselage.as_mut()?;
                // a derived segment: its structure lives in the structure range
                let range = fuselage
                    .segments
                    .iter()
                    .find(|s| s.name == segment)?
                    .derived
                    .as_ref()
                    .map(|d| d.range);
                if let (Some(range), Some(structure)) = (range, fuselage.structure.as_mut()) {
                    return structure.ranges.get_mut(range).map(|r| &mut r.structure);
                }
                return fuselage
                    .segments
                    .iter_mut()
                    .find(|s| s.name == segment)
                    .map(|s| &mut s.structure);
            }
            let (parent_key, name) = key.split_once('/')?;
            let list = match parent_key {
                "wing" => &mut c.wing.control_surfaces,
                "horizontal_tail" => &mut c.horizontal_tail.as_mut()?.control_surfaces,
                "vertical_tail" => &mut c.vertical_tail.as_mut()?.control_surfaces,
                _ => return None,
            };
            list.iter_mut()
                .find(|s| s.name == name)
                .map(|s| &mut s.structure)
        }
    }
}

/// The spar lines of an owner key.
pub fn owner_layout_mut<'a>(project: &'a mut Project, key: &str) -> Option<&'a mut BoxLayout> {
    let c = &mut project.components;
    match key {
        "wing" => c.wing.box_layout.as_mut(),
        "horizontal_tail" => c.horizontal_tail.as_mut()?.box_layout.as_mut(),
        "vertical_tail" => c.vertical_tail.as_mut()?.box_layout.as_mut(),
        _ => None,
    }
}

/// Control surfaces of a lifting-surface owner key.
fn control_surfaces<'a>(project: &'a Project, key: &str) -> &'a [ControlSurface] {
    let c = &project.components;
    match key {
        "wing" => &c.wing.control_surfaces,
        "horizontal_tail" => c
            .horizontal_tail
            .as_ref()
            .map_or(&[][..], |t| &t.control_surfaces),
        "vertical_tail" => c
            .vertical_tail
            .as_ref()
            .map_or(&[][..], |t| &t.control_surfaces),
        _ => &[],
    }
}

/// Where the position of a web is entered.
#[derive(Clone, Debug)]
pub enum WebPlace {
    /// Entry `entry` of the `webs` step `step` of the structure. `attached`:
    /// contour boundaries moving with it (step index, section index).
    Step {
        step: usize,
        entry: usize,
        attached: Vec<(usize, usize)>,
    },
    /// Line `line` of the `box_layout`; the borders on it move along. `staying`:
    /// borders beside a shell without a zone (range, region around the contour).
    Line {
        line: String,
        staying: Vec<(usize, usize)>,
    },
}

/// A web whose position is a design variable.
#[derive(Clone, Debug)]
pub struct WebPlan {
    pub number: i64,
    pub shell: i64,
    /// Main spar (the first web of the component) or auxiliary web.
    pub main: bool,
    /// Position of the upper end [% chord] as entered (the lower end moves
    /// by the same amount).
    pub initial_pct: f64,
    pub lower_pct: f64,
    pub upper_pct: f64,
    pub place: WebPlace,
    /// German remarks (bounds widened, ...).
    pub notes: Vec<String>,
}

/// The webs of a lifting surface as design variables: the first web is
/// the main spar (± `spar_position_range_pct`), the others auxiliary webs
/// between the main spar range plus `min_web_spacing_pct` and the most
/// forward hinge line of the component's control surfaces minus
/// `web_control_surface_clearance_pct`. Control surfaces, fuselage
/// segments and webs whose zone is fixed keep their webs.
pub fn plan_webs(
    project: &Project,
    key: &str,
    structure: &[Step],
    layout: Option<&BoxLayout>,
    settings: &OptimizerSettings,
    fixed_shells: &[i64],
    zoned_shells: &[i64],
) -> Vec<WebPlan> {
    if !settings.move_webs || !matches!(key, "wing" | "horizontal_tail" | "vertical_tail") {
        return Vec::new();
    }
    let parent = match key {
        "wing" => ParentComponent::Wing,
        "horizontal_tail" => ParentComponent::HorizontalTail,
        _ => ParentComponent::VerticalTail,
    };
    let parent_chord = |y: f64| project.components.parent_chord_at(parent, y);
    let hinge_pct = control_surfaces(project, key)
        .iter()
        .filter(|s| !s.nested)
        .flat_map(|s| {
            [s.y_start_m, s.y_end_m]
                .map(|y| PERCENT_PER_UNIT * s.hinge_fraction(y, parent_chord(y)))
        })
        .reduce(f64::min);
    let mut webs: Vec<(usize, usize, Web)> = Vec::new();
    for (k, step) in structure.iter().enumerate() {
        if let Step::Webs(w) = step {
            for (e, web) in w.webs.iter().enumerate() {
                webs.push((k, e, *web));
            }
        }
    }
    webs.sort_by_key(|(_, _, w)| w.number);
    let webs: Vec<(WebPlace, Web)> = match layout {
        Some(layout) => webs_on_lines(layout, zoned_shells),
        None => webs
            .into_iter()
            .map(|(step, entry, web)| {
                let attached = attached_boundaries(structure, &web, zoned_shells);
                let place = WebPlace::Step {
                    step,
                    entry,
                    attached,
                };
                (place, web)
            })
            .collect(),
    };
    let Some(main_pct) = webs.first().map(|(_, w)| w.upper_chord_pct) else {
        return Vec::new();
    };
    let range = settings.spar_position_range_pct;
    let mut plans = Vec::new();
    for (i, (place, web)) in webs.iter().enumerate() {
        if fixed_shells.contains(&web.shell)
            || super::selection::deselected(settings, &super::selection::web_id(key, web.number))
        {
            continue;
        }
        let main = i == 0;
        let initial = web.upper_chord_pct;
        let mut notes = Vec::new();
        let (mut lower, mut upper) = if main {
            (initial - range, initial + range)
        } else {
            let upper = match hinge_pct {
                Some(h) => h - settings.web_control_surface_clearance_pct,
                None => 100.0 - settings.web_control_surface_clearance_pct,
            };
            (main_pct + range + settings.min_web_spacing_pct, upper)
        };
        if main && range <= 0.0 {
            continue;
        }
        if initial > upper || initial < lower {
            notes.push(format!(
                "Steg {}: Eingabeposition {initial} % liegt außerhalb der Grenzen {lower:.1} … {upper:.1} %; die Grenzen werden auf die Eingabe erweitert",
                web.number
            ));
            lower = lower.min(initial);
            upper = upper.max(initial);
        }
        lower = lower.max(0.0);
        upper = upper.min(100.0);
        if upper - lower < settings.web_position_step_pct {
            continue;
        }
        plans.push(WebPlan {
            number: web.number,
            shell: web.shell,
            main,
            initial_pct: initial,
            lower_pct: lower,
            upper_pct: upper,
            place: place.clone(),
            notes,
        });
    }
    plans
}

/// The webs of a layout whose line is one share of the chord. A spar with kinks
/// is given by the planform and the fuselage frames and keeps its place.
fn webs_on_lines(layout: &BoxLayout, zoned_shells: &[i64]) -> Vec<(WebPlace, Web)> {
    let mut webs = Vec::new();
    for (number, line, shell) in layout.web_lines() {
        let [point] = line.points[..] else { continue };
        let mut staying = Vec::new();
        for (r, range) in layout.ranges.iter().enumerate() {
            let regions: Vec<&ShellRegion> = range.regions().collect();
            for (k, pair) in regions.windows(2).enumerate() {
                let zoned = pair.iter().all(|r| zoned_shells.contains(&r.shell));
                if pair[0].to_line.as_ref() == Some(&line.name) && !zoned {
                    staying.push((r, k));
                }
            }
        }
        webs.push((
            WebPlace::Line {
                line: line.name.clone(),
                staying,
            },
            Web {
                number,
                shell,
                upper_chord_pct: point.chord_pct,
                upper_offset_cm: 0.0,
                lower_chord_pct: point.chord_pct,
                lower_offset_cm: 0.0,
                last: false,
            },
        ));
    }
    webs
}

/// The contour boundaries on the upper or lower side within
/// [`ATTACHED_BOUNDARY_PCT`] of the web whose shells on both sides are
/// lay-up zones. A boundary next to a shell without a zone stays: moving
/// it would shift wall length into a shell whose mass the optimizer does
/// not count. The EINT sections run around the contour, so the boundary
/// of section f lies between its shell and the shell of section f + 1.
fn attached_boundaries(structure: &[Step], web: &Web, zoned_shells: &[i64]) -> Vec<(usize, usize)> {
    let sections: Vec<(usize, usize, i64, i64, f64)> = structure
        .iter()
        .enumerate()
        .filter_map(|(k, step)| match step {
            Step::Partition(p) => Some((k, p)),
            _ => None,
        })
        .flat_map(|(k, p)| {
            p.sections
                .iter()
                .enumerate()
                .map(move |(i, s)| (k, i, s.shell, s.search_mode, s.chord_pct))
        })
        .collect();
    let mut list = Vec::new();
    for (f, &(k, i, shell, mode, chord_pct)) in sections.iter().enumerate() {
        let side = match mode {
            1 => web.upper_chord_pct,
            2 => web.lower_chord_pct,
            _ => continue,
        };
        let Some(&(_, _, next_shell, _, _)) = sections.get(f + 1) else {
            continue;
        };
        if (chord_pct - side).abs() <= ATTACHED_BOUNDARY_PCT
            && zoned_shells.contains(&shell)
            && zoned_shells.contains(&next_shell)
        {
            list.push((k, i));
        }
    }
    list
}

/// Move a web (and the boundaries beside it) of the owner `key` to
/// `position_pct` (upper end; the lower end and the boundaries by the same
/// amount). The structure and the layout of `project` are those of the input.
pub fn set_web_position(project: &mut Project, key: &str, plan: &WebPlan, position_pct: f64) {
    let delta = position_pct - plan.initial_pct;
    match &plan.place {
        WebPlace::Line { line, staying } => {
            let Some(layout) = owner_layout_mut(project, key) else {
                return;
            };
            for line in layout.lines.iter_mut().filter(|l| l.name == *line) {
                for point in &mut line.points {
                    point.chord_pct = round_to(point.chord_pct + delta, POSITION_DECIMALS);
                }
            }
            for &(r, k) in staying {
                let Some(range) = layout.ranges.get_mut(r) else {
                    continue;
                };
                if let Some(region) = range.upper.iter_mut().chain(&mut range.lower).nth(k) {
                    region.offset_pct = round_to(region.offset_pct - delta, POSITION_DECIMALS);
                }
            }
        }
        WebPlace::Step {
            step,
            entry,
            attached,
        } => {
            let Some(structure) = owner_structure_mut(project, key) else {
                return;
            };
            if let Some(Step::Webs(w)) = structure.get_mut(*step) {
                if let Some(web) = w.webs.get_mut(*entry) {
                    web.lower_chord_pct += position_pct - web.upper_chord_pct;
                    web.upper_chord_pct = position_pct;
                }
            }
            for &(k, i) in attached {
                if let Some(Step::Partition(p)) = structure.get_mut(k) {
                    if let Some(section) = p.sections.get_mut(i) {
                        section.chord_pct = round_to(section.chord_pct + delta, POSITION_DECIMALS);
                    }
                }
            }
        }
    }
}

fn round_to(value: f64, decimals: i32) -> f64 {
    let scale = 10f64.powi(decimals);
    (value * scale).round() / scale
}

/// Replace distribution `index` (0-based over all `linear_distributions`
/// steps) of a structure.
pub fn set_distribution(structure: &mut [Step], index: usize, points: Vec<SpanValue>) {
    let mut k = 0;
    for step in structure.iter_mut() {
        if let Step::LinearDistributions(d) = step {
            for table in d.distributions.iter_mut() {
                if k == index {
                    *table = points;
                    return;
                }
                k += 1;
            }
        }
    }
}

/// The LIVT points of a tapered ply group: `counts[s]` plies at station
/// `stations_m[s]` (increasing), constant from `range_m.0` to the first
/// station and from the last station to `range_m.1`. A drop of k plies
/// at station s ends there (the section at s sees the outboard count) and
/// starts `k * ramp_per_ply_m` inboard; the inboard sections keep the
/// inboard count, so every computed section carries its own count.
pub fn taper_points(
    stations_m: &[f64],
    counts: &[f64],
    ply_thickness_mm: f64,
    ramp_per_ply_m: f64,
    range_m: (f64, f64),
) -> Vec<SpanValue> {
    let value = |n: f64| round_to(n * ply_thickness_mm, LIVT_DECIMALS);
    let y = |v: f64| round_to(v, LIVT_DECIMALS);
    let mut points: Vec<SpanValue> = Vec::new();
    let Some(&first) = counts.first() else {
        return points;
    };
    let start = range_m.0.min(stations_m[0]);
    points.push(SpanValue {
        y_m: y(start),
        value: value(first),
    });
    for s in 1..counts.len().min(stations_m.len()) {
        let (before, after) = (counts[s - 1], counts[s]);
        if (before - after).abs() < f64::EPSILON {
            continue;
        }
        let end = stations_m[s];
        let previous = points.last().map_or(start, |p| p.y_m);
        let ramp_start = (end - (before - after).abs() * ramp_per_ply_m).max(previous + MIN_RAMP_M);
        if ramp_start + MIN_RAMP_M <= end {
            if ramp_start > previous + MIN_RAMP_M {
                points.push(SpanValue {
                    y_m: y(ramp_start),
                    value: value(before),
                });
            }
            points.push(SpanValue {
                y_m: y(end),
                value: value(after),
            });
        } else {
            // no room for a ramp: the station takes the outboard count
            if let Some(last) = points.last_mut() {
                if (last.y_m - end).abs() < MIN_RAMP_M {
                    last.value = value(after);
                    continue;
                }
            }
            points.push(SpanValue {
                y_m: y(end),
                value: value(after),
            });
        }
    }
    let last_count = counts[counts.len().min(stations_m.len()) - 1];
    let end = range_m.1.max(stations_m[stations_m.len() - 1]);
    if points.last().is_none_or(|p| end > p.y_m + MIN_RAMP_M) {
        points.push(SpanValue {
            y_m: y(end),
            value: value(last_count),
        });
    }
    points
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tolerance::ROUNDING_NOISE;

    #[test]
    fn taper_points_end_every_drop_at_its_station() {
        let stations = [0.0, 1.0, 2.0];
        let counts = [8.0, 6.0, 6.0];
        // 0.25 mm plies, ramp 5 mm per ply
        let points = taper_points(&stations, &counts, 0.25, 0.005, (0.0, 2.5));
        let ys: Vec<f64> = points.iter().map(|p| p.y_m).collect();
        let values: Vec<f64> = points.iter().map(|p| p.value).collect();
        assert_eq!(ys, vec![0.0, 0.99, 1.0, 2.5]);
        assert_eq!(values, vec![2.0, 2.0, 1.5, 1.5]);
        for (s, n) in stations.iter().zip(counts) {
            let v = crate::project::layup::distribution_value(&points, *s).unwrap();
            assert!((v - n * 0.25).abs() < ROUNDING_NOISE, "{s}: {v}");
        }
    }
}
