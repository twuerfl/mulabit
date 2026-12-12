//! Spar lines and shells of a surface (docs/PROJECT.md "Spar lines"): every
//! line stands once in `box_layout.lines`, straight in the planform between its
//! points; `box_layout.ranges` says which shells the webs on these lines and
//! the skin between them have. The `webs` and `partition` steps of the decks
//! are made from them here, for every section station where they change. A
//! surface without `box_layout` keeps the steps of its `structure`.

use super::airfoils::HasSections;
use super::model::{BoxLayout, LayoutRange, Project, ShellRegion, SparLine};
use crate::input::json::model::{ContourSection, Partition, Step, Web, Webs};
use crate::input::json::InputError;
use std::borrow::Cow;

/// Percent of the chord per chord.
const PERCENT: f64 = 100.0;
/// Steps per percent of the chord a position is rounded to [-], as the positions
/// set by hand and by the optimizer: takes the last bits of the conversion away.
const STEPS_PER_PERCENT: f64 = 1e6;
/// Position of the trailing edge [% chord].
pub(super) const TRAILING_EDGE_PCT: f64 = 100.0;
/// Search modes of the `partition` step: where the end point lies.
pub(super) const UPPER_SIDE: i64 = 1;
pub(super) const LOWER_SIDE: i64 = 2;
pub(super) const LEADING_EDGE: i64 = 3;

fn rounded(pct: f64) -> f64 {
    (pct * STEPS_PER_PERCENT).round() / STEPS_PER_PERCENT
}

impl SparLine {
    /// Place of the line at span station `y_m` [% chord]. `edge` gives the
    /// leading edge and the chord [m] at a station. One point: the same share
    /// of the chord everywhere; between two points straight in the planform;
    /// outside of them the share at the nearest one.
    pub fn chord_pct_at(&self, edge: &dyn Fn(f64) -> (f64, f64), y_m: f64) -> Option<f64> {
        let after = self.points.partition_point(|p| p.y_m <= y_m);
        let last = self.points.len().checked_sub(1)?;
        let inner = self.points[after.saturating_sub(1).min(last)];
        let Some(outer) = self.points.get(after).filter(|_| after > 0) else {
            return Some(inner.chord_pct);
        };
        let x = |p: &super::model::SparLinePoint| {
            let (leading_edge, chord) = edge(p.y_m);
            leading_edge + p.chord_pct / PERCENT * chord
        };
        let share = (y_m - inner.y_m) / (outer.y_m - inner.y_m);
        if share == 0.0 {
            return Some(inner.chord_pct);
        }
        let here = x(&inner) + (x(outer) - x(&inner)) * share;
        let (leading_edge, chord) = edge(y_m);
        Some(rounded((here - leading_edge) / chord * PERCENT))
    }
}

impl LayoutRange {
    /// The regions around the contour: upper side to the nose, lower side back.
    pub fn regions(&self) -> impl Iterator<Item = &ShellRegion> {
        self.upper.iter().chain(&self.lower)
    }
}

impl BoxLayout {
    pub fn line(&self, name: &str) -> Option<&SparLine> {
        self.lines.iter().find(|l| l.name == name)
    }

    /// The range a section station lies in (the first one also inboard of its
    /// start).
    pub fn range_at(&self, y_m: f64) -> Option<&LayoutRange> {
        let after = self.ranges.partition_point(|r| r.y_start_m <= y_m);
        self.ranges.get(after.saturating_sub(1))
    }

    /// Number of a web (from 1, in the order of the list) with its line and the
    /// shell at the root.
    pub fn web_lines(&self) -> Vec<(i64, &SparLine, i64)> {
        let mut webs: Vec<(i64, &SparLine, i64)> = Vec::new();
        for range in &self.ranges {
            for (number, web) in (1..).zip(&range.webs) {
                if let (false, Some(line)) =
                    (webs.iter().any(|w| w.0 == number), self.line(&web.line))
                {
                    webs.push((number, line, web.shell));
                }
            }
        }
        webs.sort_by_key(|w| w.0);
        webs
    }

    /// The `webs` and `partition` steps at span station `y_m`; None for an
    /// unknown line.
    fn steps_at(&self, edge: &dyn Fn(f64) -> (f64, f64), y_m: f64) -> Option<[Step; 2]> {
        let range = self.range_at(y_m)?;
        let at = |name: &str| self.line(name)?.chord_pct_at(edge, y_m);
        let mut webs = Vec::new();
        for (number, web) in (1..).zip(&range.webs) {
            let pct = at(&web.line)?;
            webs.push(Web {
                number,
                shell: web.shell,
                upper_chord_pct: pct,
                upper_offset_cm: 0.0,
                lower_chord_pct: pct,
                lower_offset_cm: 0.0,
                last: number as usize == range.webs.len(),
            });
        }
        let mut sections = Vec::new();
        for (number, region) in (1..).zip(range.regions()) {
            let upper = number as usize <= range.upper.len();
            let (search_mode, chord_pct) = match &region.to_line {
                Some(line) => (
                    if upper { UPPER_SIDE } else { LOWER_SIDE },
                    rounded(at(line)? + region.offset_pct),
                ),
                None if upper => (LEADING_EDGE, 0.0),
                None => (LOWER_SIDE, TRAILING_EDGE_PCT),
            };
            sections.push(ContourSection {
                number,
                shell: region.shell,
                search_mode,
                chord_pct,
                offset_cm: region.offset_cm,
            });
        }
        Some([
            Step::Webs(Webs {
                comment: Default::default(),
                zero_web_count: webs.is_empty(),
                webs,
                dat_lines: None,
            }),
            Step::Partition(Partition {
                comment: Default::default(),
                sections,
                dat_lines: None,
            }),
        ])
    }
}

/// `structure` with the steps `at` gives for a section station, placed ahead of
/// the first station they hold for; a `wing_sections` step is divided where they
/// change (`same` compares them). Without sections they stand at the end.
pub(super) fn with_station_steps<T: Clone>(
    structure: &[Step],
    at: impl Fn(f64) -> Option<T>,
    same: impl Fn(&T, &T) -> bool,
    steps_of: impl Fn(T) -> Vec<Step>,
) -> Vec<Step> {
    let mut current: Option<T> = None;
    let mut steps = Vec::new();
    for step in structure {
        let Step::WingSections(sections) = step else {
            steps.push(step.clone());
            continue;
        };
        let mut part = sections.clone();
        part.stations_m.clear();
        part.summary = false;
        for &y in &sections.stations_m {
            if let Some(here) = at(y) {
                if !current.as_ref().is_some_and(|c| same(c, &here)) {
                    if !part.stations_m.is_empty() {
                        steps.push(Step::WingSections(part.clone()));
                        part.stations_m.clear();
                        part.comment = Default::default();
                    }
                    steps.extend(steps_of(here.clone()));
                    current = Some(here);
                }
            }
            part.stations_m.push(y);
        }
        part.summary = sections.summary;
        steps.push(Step::WingSections(part));
    }
    if current.is_none() {
        steps.extend(at(0.0).into_iter().flat_map(steps_of));
    }
    steps
}

/// The steps of a surface with the `webs` and `partition` steps of its layout.
pub fn structure_with_spars(surface: &dyn HasSections) -> Cow<'_, [Step]> {
    let Some(layout) = surface.box_layout() else {
        return Cow::Borrowed(surface.structure());
    };
    let edge = surface.edge();
    Cow::Owned(with_station_steps(
        surface.structure(),
        |y| layout.steps_at(&edge, y),
        |a, b| a == b,
        Vec::from,
    ))
}

/// Checks the layouts of a project.
pub(super) fn check(project: &Project, errors: &mut Vec<InputError>) {
    for (key, surface) in super::airfoils::surfaces(project) {
        let Some(layout) = surface.box_layout() else {
            continue;
        };
        let path = format!("components.{key}.box_layout");
        let mut error = |path: String, message: String| errors.push(InputError::new(path, message));
        let given = |s: &Step| matches!(s, Step::Webs(_) | Step::Partition(_));
        if surface.structure().iter().any(given) {
            error(
                path.clone(),
                "give either box_layout or webs and partition steps in structure, not both".into(),
            );
        }
        for (i, line) in layout.lines.iter().enumerate() {
            let path = format!("{path}.lines[{i}]");
            if layout.lines[..i].iter().any(|l| l.name == line.name) {
                error(
                    format!("{path}.name"),
                    format!("\"{}\" is given twice", line.name),
                );
            }
            if line.points.is_empty() {
                error(format!("{path}.points"), "needs at least one point".into());
            }
            if line.points.windows(2).any(|w| w[1].y_m <= w[0].y_m) {
                error(
                    format!("{path}.points"),
                    "the points must run from the root to the tip".into(),
                );
            }
            let inside = |pct: f64| (0.0..=TRAILING_EDGE_PCT).contains(&pct);
            if !line.points.iter().all(|p| inside(p.chord_pct)) {
                error(
                    format!("{path}.points"),
                    "chord_pct must lie between 0 and 100".into(),
                );
            }
        }
        if layout.ranges.is_empty() {
            error(format!("{path}.ranges"), "needs at least one range".into());
        }
        if layout
            .ranges
            .windows(2)
            .any(|w| w[1].y_start_m <= w[0].y_start_m)
        {
            error(
                format!("{path}.ranges"),
                "the ranges must run from the root to the tip".into(),
            );
        }
        for (i, range) in layout.ranges.iter().enumerate() {
            let path = format!("{path}.ranges[{i}]");
            let lines = range.webs.iter().map(|w| &w.line);
            for name in lines.chain(range.regions().filter_map(|r| r.to_line.as_ref())) {
                if layout.line(name).is_none() {
                    error(path.clone(), format!("no line \"{name}\" in lines"));
                }
            }
            for (side, regions, end) in [
                ("upper", &range.upper, "leading"),
                ("lower", &range.lower, "trailing"),
            ] {
                let open = regions.iter().position(|r| r.to_line.is_none());
                if open.is_none() || open != regions.len().checked_sub(1) {
                    error(
                        format!("{path}.{side}"),
                        format!(
                            "the last region, and only this one, has no to_line (it ends at the {end} edge)"
                        ),
                    );
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::optimizer::geometry::{plan_webs, set_web_position};
    use super::*;
    use crate::project::model::{OptimizerSettings, SparLinePoint};

    fn legacy() -> Project {
        let text = include_str!("../../../../examples/legacy/LEGACY_PROJECT.json");
        super::super::from_json(text).unwrap()
    }

    fn line(points: &[(f64, f64)]) -> SparLine {
        SparLine {
            name: "spar".into(),
            points: points
                .iter()
                .map(|&(y_m, chord_pct)| SparLinePoint { y_m, chord_pct })
                .collect(),
        }
    }

    /// Positions of the webs and of the borders on the upper and lower side at
    /// `y_m` [% chord].
    fn places(p: &Project, y_m: f64) -> (Vec<f64>, Vec<f64>) {
        let wing = &p.components.wing;
        let layout = wing.box_layout.as_ref().unwrap();
        let [Step::Webs(webs), Step::Partition(skin)] = layout.steps_at(&wing.edge(), y_m).unwrap()
        else {
            panic!("webs and partition");
        };
        (
            webs.webs.iter().map(|w| w.upper_chord_pct).collect(),
            skin.sections.iter().map(|s| s.chord_pct).collect(),
        )
    }

    /// A spar is straight in the top view: over a chord tapering from 2 m to
    /// 1 m with a swept leading edge the share of the chord is not linear.
    #[test]
    fn a_line_is_straight_in_the_planform() {
        let edge = |y: f64| (0.1 * y, 2.0 - 0.25 * y);
        let spar = line(&[(0.0, 20.0), (4.0, 60.0)]);
        // x = 0.4 m at the root, 0.4 + 0.6 = 1.0 m at the tip, 0.7 m midway
        assert_eq!(
            spar.chord_pct_at(&edge, 2.0),
            Some(rounded((0.7 - 0.2) / 1.5 * 100.0))
        );
        // at the points and outside of them the entered share
        for (y, pct) in [(-1.0, 20.0), (0.0, 20.0), (4.0, 60.0), (5.0, 60.0)] {
            assert_eq!(spar.chord_pct_at(&edge, y), Some(pct), "{y}");
        }
        assert_eq!(line(&[(0.0, 30.0)]).chord_pct_at(&edge, 3.0), Some(30.0));
        assert_eq!(line(&[]).chord_pct_at(&edge, 0.0), None);
    }

    /// The steps of the Legacy wing: spar at 30 % with a cap of ± 4 cm, rear web
    /// at 72 %, skin of the box up to 73 %; once, as they are the same over the
    /// span, and all stations stay.
    #[test]
    fn steps_of_a_constant_layout_stand_once() {
        let p = legacy();
        let wing = &p.components.wing;
        let steps = structure_with_spars(wing);
        let count = |f: &dyn Fn(&Step) -> bool| steps.iter().filter(|s| f(s)).count();
        assert_eq!(count(&|s| matches!(s, Step::Webs(_))), 1);
        assert_eq!(count(&|s| matches!(s, Step::Partition(_))), 1);
        assert_eq!(steps.len(), wing.structure.len() + 2);
        let (webs, borders) = places(&p, 1.0);
        assert_eq!(webs, [30.0, 72.0]);
        assert_eq!(borders, [73.0, 30.0, 30.0, 0.0, 30.0, 30.0, 73.0, 100.0]);
        let Some(Step::Partition(skin)) = steps.iter().find(|s| matches!(s, Step::Partition(_)))
        else {
            panic!("partition");
        };
        let modes: Vec<i64> = skin.sections.iter().map(|s| s.search_mode).collect();
        assert_eq!(modes, [1, 1, 1, 3, 2, 2, 2, 2]);
        let offsets: Vec<f64> = skin.sections.iter().map(|s| s.offset_cm).collect();
        assert_eq!(offsets, [0.0, 4.0, -4.0, 0.0, -4.0, 4.0, 0.0, 0.0]);
    }

    /// A change of the shells divides the sections; every station stays.
    #[test]
    fn a_new_range_divides_the_sections() {
        let mut p = legacy();
        let stations = |steps: &[Step]| -> Vec<f64> {
            steps
                .iter()
                .filter_map(|s| match s {
                    Step::WingSections(s) => Some(s.stations_m.clone()),
                    _ => None,
                })
                .flatten()
                .collect()
        };
        let before = stations(&p.components.wing.structure);
        let layout = p.components.wing.box_layout.as_mut().unwrap();
        let mut outer = layout.ranges[0].clone();
        outer.y_start_m = 2.0;
        outer.webs[0].shell = 9;
        layout.ranges.push(outer);
        let steps = structure_with_spars(&p.components.wing);
        assert_eq!(stations(&steps), before);
        let shell_at = |y: f64| super::super::frames::webs_at(&steps, y)[0].shell;
        assert_eq!((shell_at(1.0), shell_at(2.5)), (5, 9));
    }

    /// A moved web takes the borders on its line along; the end of the box skin
    /// beside the trailing-edge shell without a zone stays.
    #[test]
    fn a_border_beside_a_shell_without_a_zone_stays() {
        let mut p = legacy();
        let settings = OptimizerSettings {
            move_webs: true,
            ..Default::default()
        };
        let wing = &p.components.wing;
        let zoned: Vec<i64> = wing.layup_zones.iter().map(|z| z.shell).collect();
        let layout = wing.box_layout.as_ref();
        let plans = plan_webs(&p, "wing", &wing.structure, layout, &settings, &[], &zoned);
        assert_eq!(plans.len(), 2);
        set_web_position(&mut p, "wing", &plans[0], 33.0);
        set_web_position(&mut p, "wing", &plans[1], 70.0);
        let (webs, borders) = places(&p, 1.0);
        assert_eq!(webs, [33.0, 70.0]);
        assert_eq!(borders, [73.0, 33.0, 33.0, 0.0, 33.0, 33.0, 73.0, 100.0]);
    }

    /// The number of a web does not say where it stands: the sections, here their
    /// shear centres, do not depend on the order of the list.
    #[test]
    fn webs_stand_in_any_order() {
        let shear_center = |p: &Project| {
            let built = super::super::build(p, "test").unwrap();
            format!("{:?}", built.derived.wing.shear_center)
        };
        let mut p = legacy();
        let before = shear_center(&p);
        let layout = p.components.wing.box_layout.as_mut().unwrap();
        layout.ranges[0].webs.reverse();
        assert_eq!(shear_center(&p), before);
    }

    #[test]
    fn mistakes_are_named() {
        let mut p = legacy();
        let wing = &mut p.components.wing;
        let layout = wing.box_layout.as_mut().unwrap();
        layout.lines[0].points = vec![
            SparLinePoint {
                y_m: 1.0,
                chord_pct: 30.0,
            },
            SparLinePoint {
                y_m: 0.5,
                chord_pct: 130.0,
            },
        ];
        layout.ranges[0].webs[1].line = "nowhere".into();
        layout.ranges[0].upper.pop();
        let steps = structure_with_spars(&legacy().components.wing).into_owned();
        wing.structure = steps;
        let mut errors = Vec::new();
        check(&p, &mut errors);
        let text = format!("{errors:?}");
        for part in [
            "not both",
            "root to the tip",
            "between 0 and 100",
            "no line \\\"nowhere\\\"",
            "leading edge",
        ] {
            assert!(text.contains(part), "{part}: {text}");
        }
        errors.clear();
        check(&legacy(), &mut errors);
        assert!(errors.is_empty());
    }
}
