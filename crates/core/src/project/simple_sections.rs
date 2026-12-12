//! Cross sections given by a few values (docs/PROJECT.md "Control-surface and
//! fuselage sections"): a control surface with one hinge spar and the skin
//! around it, a fuselage with a longeron at the top and the bottom. The
//! `profile`, `webs` and `partition` steps of the decks are made from them here.

use super::airfoils;
use super::box_layout::{LEADING_EDGE, LOWER_SIDE, TRAILING_EDGE_PCT, UPPER_SIDE};
use super::model::{ControlSurface, FuselageStructureRange, LongeronWidths, Project};
use crate::input::json::model::{ContourSection, Partition, Step, Web, Webs};
use crate::input::json::InputError;
use std::borrow::Cow;

/// Shell of the skin.
pub const SKIN_SHELL: i64 = 1;
/// Shell of the hinge spar of a control surface.
pub const HINGE_SPAR_SHELL: i64 = 2;
/// Shell of the fuselage longerons.
pub const LONGERON_SHELL: i64 = 2;
/// Number of the hinge spar, the only web.
pub const HINGE_SPAR_NUMBER: i64 = 1;
/// Lower end of the fuselage contour on the side the partition starts from
/// [% of the width from the centre line].
const FUSELAGE_SIDE_PCT: f64 = 50.0;

/// Numbers the regions (shell, search mode, % chord, offset [cm]) from 1.
fn partition(regions: Vec<(i64, i64, f64, f64)>) -> Step {
    Step::Partition(Partition {
        comment: Default::default(),
        sections: (1..)
            .zip(regions)
            .map(
                |(number, (shell, search_mode, chord_pct, offset_cm))| ContourSection {
                    number,
                    shell,
                    search_mode,
                    chord_pct,
                    offset_cm,
                },
            )
            .collect(),
        dat_lines: None,
    })
}

fn webs(webs: Vec<Web>) -> Step {
    Step::Webs(Webs {
        comment: Default::default(),
        zero_web_count: webs.is_empty(),
        webs,
        dat_lines: None,
    })
}

impl ControlSurface {
    /// A cross section is given, as `section` or by steps.
    pub fn has_section(&self) -> bool {
        self.section.is_some() || !self.structure.is_empty()
    }

    /// The steps of `structure` and those of `section`.
    pub fn steps(&self, project: &Project) -> Cow<'_, [Step]> {
        let Some(section) = &self.section else {
            return Cow::Borrowed(&self.structure);
        };
        let Some(airfoil) = airfoils::airfoil(project, &section.airfoil) else {
            return Cow::Borrowed(&self.structure);
        };
        let pct = section.hinge_spar_pct;
        let mut steps = self.structure.clone();
        steps.extend([
            Step::Profile(airfoils::scaled(airfoil, section.thickness_ratio).step()),
            webs(vec![Web {
                number: HINGE_SPAR_NUMBER,
                shell: HINGE_SPAR_SHELL,
                upper_chord_pct: pct,
                upper_offset_cm: 0.0,
                lower_chord_pct: pct,
                lower_offset_cm: 0.0,
                last: true,
            }]),
            partition(vec![
                (SKIN_SHELL, LEADING_EDGE, 0.0, 0.0),
                (SKIN_SHELL, LOWER_SIDE, TRAILING_EDGE_PCT, 0.0),
            ]),
        ]);
        Cow::Owned(steps)
    }
}

impl LongeronWidths {
    /// Around the contour: upper side from the right, lower side back. A side
    /// without longeron is divided at the centre line all the same: the stress
    /// of the skin is taken per region, and one region over the whole top
    /// would smooth its peak away.
    fn steps(&self) -> [Step; 2] {
        let mut regions = Vec::new();
        for (side, half_width) in [
            (UPPER_SIDE, 0.5 * self.upper_cm),
            (LOWER_SIDE, -0.5 * self.lower_cm),
        ] {
            regions.push((SKIN_SHELL, side, 0.0, half_width));
            if half_width != 0.0 {
                regions.push((LONGERON_SHELL, side, 0.0, -half_width));
            }
        }
        regions.push((SKIN_SHELL, LOWER_SIDE, FUSELAGE_SIDE_PCT, 0.0));
        [webs(Vec::new()), partition(regions)]
    }
}

impl FuselageStructureRange {
    /// The steps of `structure` and those of `longerons`.
    pub fn steps(&self) -> Vec<Step> {
        let mut steps = self.structure.clone();
        steps.extend(self.longerons.iter().flat_map(LongeronWidths::steps));
        steps
    }
}

/// Rules of `section` and `longerons`.
pub(super) fn check(project: &Project, errors: &mut Vec<InputError>) {
    let mut error = |path: String, message: String| errors.push(InputError::new(path, message));
    let c = &project.components;
    for (parent, surfaces) in c.control_surface_lists() {
        for (i, surface) in surfaces.iter().enumerate() {
            let Some(section) = &surface.section else {
                continue;
            };
            let path = format!("components.{}.control_surfaces[{i}].section", parent.key());
            if airfoils::airfoil(project, &section.airfoil).is_none() {
                error(
                    format!("{path}.airfoil"),
                    format!("no airfoil \"{}\" in airfoils", section.airfoil),
                );
            }
            if section
                .thickness_ratio
                .is_some_and(|t| !(t > 0.0 && t < 1.0))
            {
                error(
                    format!("{path}.thickness_ratio"),
                    "must lie between 0 and 1".into(),
                );
            }
            if !(section.hinge_spar_pct > 0.0 && section.hinge_spar_pct < TRAILING_EDGE_PCT) {
                error(
                    format!("{path}.hinge_spar_pct"),
                    "must lie between 0 and 100".into(),
                );
            }
            let given_twice =
                |s: &Step| matches!(s, Step::Profile(_) | Step::Webs(_) | Step::Partition(_));
            if surface.structure.iter().any(given_twice) {
                error(
                    path,
                    "give either section or profile, webs and partition steps in structure, \
                     not both"
                        .into(),
                );
            }
        }
    }
    let ranges = c.fuselage.iter().filter_map(|f| f.structure.as_ref());
    for (i, range) in ranges.flat_map(|s| s.ranges.iter().enumerate()) {
        let Some(longerons) = &range.longerons else {
            continue;
        };
        let path = format!("components.fuselage.structure.ranges[{i}].longerons");
        for (name, width) in [
            ("upper_cm", longerons.upper_cm),
            ("lower_cm", longerons.lower_cm),
        ] {
            if !(width >= 0.0 && width.is_finite()) {
                error(format!("{path}.{name}"), "must not be negative".into());
            }
        }
        let given_twice = |s: &Step| matches!(s, Step::Webs(_) | Step::Partition(_));
        if range.structure.iter().any(given_twice) {
            error(
                path,
                "give either longerons or webs and partition steps in structure, not both".into(),
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn legacy() -> Project {
        let text = include_str!("../../../../examples/legacy/LEGACY_PROJECT.json");
        super::super::from_json(text).unwrap()
    }

    fn regions(steps: &[Step]) -> Vec<(i64, i64, f64, f64)> {
        steps
            .iter()
            .filter_map(|s| match s {
                Step::Partition(p) => Some(&p.sections),
                _ => None,
            })
            .flatten()
            .map(|r| (r.shell, r.search_mode, r.chord_pct, r.offset_cm))
            .collect()
    }

    #[test]
    fn control_surface_is_scaled_and_gets_its_spar() {
        let project = legacy();
        let fin = project.components.vertical_tail.as_ref().unwrap();
        let steps = fin.control_surfaces[0].steps(&project);
        let thickness = steps.iter().find_map(|s| match s {
            Step::Profile(p) => Some(p.points.iter().fold(0.0, |t: f64, q| t.max(2.0 * q.y_pct))),
            _ => None,
        });
        assert_eq!(thickness, Some(19.0));
        let spar = steps.iter().find_map(|s| match s {
            Step::Webs(w) => Some((w.webs[0].shell, w.webs[0].upper_chord_pct)),
            _ => None,
        });
        assert_eq!(spar, Some((HINGE_SPAR_SHELL, 10.0)));
        assert_eq!(regions(&steps), [(1, 3, 0.0, 0.0), (1, 2, 100.0, 0.0)]);
    }

    #[test]
    fn longerons_lie_at_the_centre_line() {
        let steps = |upper_cm, lower_cm| LongeronWidths { upper_cm, lower_cm }.steps();
        assert_eq!(
            regions(&steps(8.0, 4.0)),
            [
                (1, 1, 0.0, 4.0),
                (2, 1, 0.0, -4.0),
                (1, 2, 0.0, -2.0),
                (2, 2, 0.0, 2.0),
                (1, 2, 50.0, 0.0)
            ]
        );
        // without a longeron at the top the skin stays divided there
        assert_eq!(regions(&steps(0.0, 4.0))[0], (1, 1, 0.0, 0.0));
        assert_eq!(regions(&steps(0.0, 4.0)).len(), 4);
    }

    #[test]
    fn wrong_values_are_refused() {
        let mut project = legacy();
        let surface = &mut project.components.wing.control_surfaces[0];
        let steps = surface.steps(&legacy()).into_owned();
        surface.structure = steps;
        let section = surface.section.as_mut().unwrap();
        section.airfoil = "none".into();
        section.hinge_spar_pct = 0.0;
        let fuselage = project.components.fuselage.as_mut().unwrap();
        let range = &mut fuselage.structure.as_mut().unwrap().ranges[0];
        range.longerons.as_mut().unwrap().upper_cm = -1.0;
        range.structure = vec![webs(Vec::new())];
        let mut errors = Vec::new();
        check(&project, &mut errors);
        let paths: Vec<&str> = errors.iter().map(|e| e.path.as_str()).collect();
        let surface = "components.wing.control_surfaces[0].section";
        let range = "components.fuselage.structure.ranges[0].longerons";
        assert_eq!(
            paths,
            [
                &format!("{surface}.airfoil"),
                &format!("{surface}.hinge_spar_pct"),
                surface,
                &format!("{range}.upper_cm"),
                range
            ]
        );
    }
}
