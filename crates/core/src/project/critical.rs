//! Critical margin per component: the smallest margin of ALL checks
//! (strength and stability) together with the check it belongs to, so a
//! comfortable strength margin never hides a smaller buckling margin. The
//! damage tolerance of the principal structural elements is a substantiation
//! of its own and listed beside them, not mixed in.

use super::buckling::{BucklingMode, BucklingReport};
use super::build::ComponentKind;
use super::control::SurfaceResult;
use super::damage_tolerance::DamageToleranceZone;
use super::ply_strength::PlyStrengthReport;
use super::summary::ComponentSummary;
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};

/// Display name of a `margin_kind` ("rf" → "RF", "mos" → "MoS").
pub fn margin_label(kind: &str) -> &'static str {
    if kind == "mos" {
        "MoS"
    } else {
        "RF"
    }
}

/// The check a margin belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum MarginCheck {
    /// Strength: smeared walls of the section analysis (j = safety factor).
    SectionStrength,
    /// Strength: first-ply failure in the ply axes.
    PlyStrength,
    /// Strength: shear of a sandwich core (flat pressure bulkheads; the
    /// other cores are part of the section strength).
    CoreShear,
    /// Damage tolerance: fibre strain at LIMIT load against the no-growth
    /// strain (zones marked `pse` only).
    DamageTolerance,
    /// Stability: panel buckling.
    PanelBuckling,
    /// Stability: face wrinkling of a sandwich.
    Wrinkling,
    /// Stability: intracell dimpling of a honeycomb sandwich.
    Dimpling,
    /// Stability: shear crimping of a sandwich.
    Crimping,
    /// Stability: column buckling of a cap.
    ColumnBuckling,
    /// Stability: crippling of a cap profile.
    Crippling,
}

impl MarginCheck {
    /// Every check of a lay-up zone, in display order (without the core
    /// shear of the bulkheads).
    pub const ALL: [MarginCheck; 9] = [
        MarginCheck::SectionStrength,
        MarginCheck::PlyStrength,
        MarginCheck::PanelBuckling,
        MarginCheck::Wrinkling,
        MarginCheck::Dimpling,
        MarginCheck::Crimping,
        MarginCheck::ColumnBuckling,
        MarginCheck::Crippling,
        MarginCheck::DamageTolerance,
    ];

    /// A stability check.
    pub fn is_stability(self) -> bool {
        !matches!(
            self,
            MarginCheck::SectionStrength
                | MarginCheck::PlyStrength
                | MarginCheck::CoreShear
                | MarginCheck::DamageTolerance
        )
    }

    /// English name in the listing.
    pub fn name(self) -> &'static str {
        match self {
            MarginCheck::SectionStrength => "section strength",
            MarginCheck::PlyStrength => "ply strength",
            MarginCheck::CoreShear => "core shear",
            MarginCheck::DamageTolerance => "damage tolerance",
            MarginCheck::PanelBuckling => "panel buckling",
            MarginCheck::Wrinkling => "wrinkling",
            MarginCheck::Dimpling => "dimpling",
            MarginCheck::Crimping => "crimping",
            MarginCheck::ColumnBuckling => "column buckling",
            MarginCheck::Crippling => "crippling",
        }
    }

    /// German label (GUI).
    pub fn label(self) -> &'static str {
        match self {
            MarginCheck::SectionStrength => "Querschnittsfestigkeit",
            MarginCheck::PlyStrength => "Lagenfestigkeit",
            MarginCheck::CoreShear => "Kernschub",
            MarginCheck::DamageTolerance => "Schadenstoleranz",
            MarginCheck::PanelBuckling => "Plattenbeulen",
            MarginCheck::Wrinkling => "Knittern",
            MarginCheck::Dimpling => "Dimpling",
            MarginCheck::Crimping => "Crimping",
            MarginCheck::ColumnBuckling => "Gurtknicken",
            MarginCheck::Crippling => "Crippling",
        }
    }
}

impl From<BucklingMode> for MarginCheck {
    fn from(mode: BucklingMode) -> Self {
        match mode {
            BucklingMode::Panel => MarginCheck::PanelBuckling,
            BucklingMode::Wrinkling => MarginCheck::Wrinkling,
            BucklingMode::Dimpling => MarginCheck::Dimpling,
            BucklingMode::Crimping => MarginCheck::Crimping,
            BucklingMode::ColumnBuckling => MarginCheck::ColumnBuckling,
            BucklingMode::Crippling => MarginCheck::Crippling,
        }
    }
}

/// One margin with its origin.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct MarginRecord {
    pub check: MarginCheck,
    /// RF or MoS (see `margin_kind`).
    pub margin: f64,
    pub sufficient: bool,
    /// Lay-up zone; null for the section strength (whole section).
    pub zone: Option<String>,
    /// Station coordinate [m]: span of a surface, x of the fuselage.
    pub station_m: Option<f64>,
    pub load_case_title: Option<String>,
    /// Environment of the margin (docs/PROJECT.md "Material data per
    /// condition"); absent without `environments` in the project.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub environment: Option<String>,
}

/// Smallest margins of one component or control surface.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct ComponentMargins {
    /// "wing", "wing/aileron", "fuselage/rear", ...
    pub component: String,
    /// The smaller one of `strength` and `stability`; null if nothing was
    /// evaluated.
    pub critical: Option<MarginRecord>,
    /// Smallest strength margin (section and ply strength).
    pub strength: Option<MarginRecord>,
    /// Smallest stability margin (buckling, wrinkling, dimpling, column
    /// buckling, crippling).
    pub stability: Option<MarginRecord>,
    /// Smallest damage-tolerance margin of the zones marked `pse`; a
    /// separate substantiation, not part of `critical`. Absent without one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub damage_tolerance: Option<MarginRecord>,
}

impl ComponentMargins {
    /// From the strength and the stability margins of a part without lay-up
    /// zones.
    pub(super) fn from_parts(
        component: String,
        strength: [Option<MarginRecord>; 2],
        stability: [Option<MarginRecord>; 2],
    ) -> Self {
        let strength = strength.into_iter().fold(None, smaller);
        let stability = stability.into_iter().fold(None, smaller);
        ComponentMargins {
            component,
            critical: smaller(strength.clone(), stability.clone()),
            strength,
            stability,
            damage_tolerance: None,
        }
    }
}

/// Key of a component in the zone results.
pub fn component_key(component: &ComponentSummary) -> String {
    deck_key(component.kind, &component.name)
}

/// Key of a deck in the zone results.
pub fn deck_key(kind: ComponentKind, name: &str) -> String {
    if kind == ComponentKind::FuselageSegment {
        format!("fuselage/{name}")
    } else {
        name.to_string()
    }
}

/// Key of a control surface in the zone results.
pub fn surface_key(surface: &SurfaceResult) -> String {
    format!("{}/{}", surface.parent.key(), surface.name)
}

/// The smaller margin; the first one at a tie.
fn smaller(a: Option<MarginRecord>, b: Option<MarginRecord>) -> Option<MarginRecord> {
    match (a, b) {
        (Some(a), Some(b)) => Some(if b.margin < a.margin { b } else { a }),
        (a, b) => a.or(b),
    }
}

/// Critical margins of every component, then of every control surface.
pub fn evaluate(
    components: &[ComponentSummary],
    surfaces: &[SurfaceResult],
    buckling: &BucklingReport,
    ply_strength: &PlyStrengthReport,
    damage_tolerance: &[DamageToleranceZone],
) -> Vec<ComponentMargins> {
    let sections = components.iter().map(|c| {
        let record = c.governing.as_ref().and_then(|g| {
            Some(MarginRecord {
                check: MarginCheck::SectionStrength,
                margin: g.margin?,
                sufficient: g.sufficient,
                zone: None,
                station_m: Some(g.position_m),
                load_case_title: g.load_case_title.clone(),
                environment: None,
            })
        });
        (component_key(c), record)
    });
    let surface_sections = surfaces.iter().map(|s| {
        let record = s.governing_station().and_then(|g| {
            Some(MarginRecord {
                check: MarginCheck::SectionStrength,
                margin: g.margin?,
                sufficient: g.reserve_factor? >= 1.0,
                zone: None,
                station_m: Some(g.y_m),
                load_case_title: g.governing_case.clone(),
                environment: None,
            })
        });
        (surface_key(s), record)
    });
    sections
        .chain(surface_sections)
        .map(|(component, section)| {
            let ply = ply_strength
                .zones
                .iter()
                .filter(|z| z.component == component)
                .map(|z| {
                    Some(MarginRecord {
                        check: MarginCheck::PlyStrength,
                        margin: z.margin?,
                        sufficient: z.sufficient?,
                        zone: Some(z.zone.clone()),
                        station_m: z.station_m,
                        load_case_title: z.load_case_title.clone(),
                        environment: None,
                    })
                })
                .fold(None, smaller);
            let stability = buckling
                .zones
                .iter()
                .filter(|z| z.component == component)
                .map(|z| {
                    Some(MarginRecord {
                        check: z.mode?.into(),
                        margin: z.margin?,
                        sufficient: z.sufficient?,
                        zone: Some(z.zone.clone()),
                        station_m: z.station_m,
                        load_case_title: z.load_case_title.clone(),
                        environment: None,
                    })
                })
                .fold(None, smaller);
            let damage_tolerance = damage_tolerance
                .iter()
                .filter(|z| z.component == component)
                .map(|z| {
                    Some(MarginRecord {
                        check: MarginCheck::DamageTolerance,
                        margin: z.margin?,
                        sufficient: z.sufficient?,
                        zone: Some(z.zone.clone()),
                        station_m: z.station_m,
                        load_case_title: z.load_case_title.clone(),
                        environment: None,
                    })
                })
                .fold(None, smaller);
            let strength = smaller(section, ply);
            ComponentMargins {
                component,
                critical: smaller(strength.clone(), stability.clone()),
                strength,
                stability,
                damage_tolerance,
            }
        })
        .collect()
}

/// The margins with the name of their environment.
pub fn in_environment(mut margins: Vec<ComponentMargins>, name: &str) -> Vec<ComponentMargins> {
    for c in &mut margins {
        for m in [
            &mut c.critical,
            &mut c.strength,
            &mut c.stability,
            &mut c.damage_tolerance,
        ]
        .into_iter()
        .flatten()
        {
            m.environment = Some(name.to_string());
        }
    }
    margins
}

/// Envelope over the environments: per component the smallest margins
/// (the earlier environment at a tie).
pub fn envelope(environments: &[&[ComponentMargins]]) -> Vec<ComponentMargins> {
    let mut out: Vec<ComponentMargins> = Vec::new();
    for c in environments.iter().copied().flatten() {
        match out.iter_mut().find(|o| o.component == c.component) {
            None => out.push(c.clone()),
            Some(o) => {
                o.critical = smaller(o.critical.take(), c.critical.clone());
                o.strength = smaller(o.strength.take(), c.strength.clone());
                o.stability = smaller(o.stability.take(), c.stability.clone());
                o.damage_tolerance = smaller(o.damage_tolerance.take(), c.damage_tolerance.clone());
            }
        }
    }
    out
}

/// The component with the smallest margin of the aircraft.
pub fn smallest(margins: &[ComponentMargins]) -> Option<(&str, &MarginRecord)> {
    margins
        .iter()
        .filter_map(|c| Some((c.component.as_str(), c.critical.as_ref()?)))
        .min_by(|a, b| a.1.margin.total_cmp(&b.1.margin))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn record(check: MarginCheck, margin: f64) -> MarginRecord {
        MarginRecord {
            check,
            margin,
            sufficient: margin >= 1.0,
            zone: None,
            station_m: None,
            load_case_title: None,
            environment: None,
        }
    }

    #[test]
    fn the_smaller_margin_keeps_its_check() {
        let strength = Some(record(MarginCheck::SectionStrength, 4.448));
        let stability = Some(record(MarginCheck::Wrinkling, 1.399));
        let critical = smaller(strength.clone(), stability).unwrap();
        assert_eq!(critical.check, MarginCheck::Wrinkling);
        assert!(critical.check.is_stability());
        assert_eq!(smaller(None, strength.clone()), strength);
        assert_eq!(smaller(None, None), None);
    }

    #[test]
    fn the_aircraft_minimum_names_the_component() {
        let component = |name: &str, r: Option<MarginRecord>| ComponentMargins {
            component: name.into(),
            critical: r,
            strength: None,
            stability: None,
            damage_tolerance: None,
        };
        let margins = [
            component("wing", Some(record(MarginCheck::PlyStrength, 1.2))),
            component("wing/flap", None),
            component("fuselage/rear", Some(record(MarginCheck::Crippling, 1.1))),
        ];
        let (name, worst) = smallest(&margins).unwrap();
        assert_eq!(
            (name, worst.check),
            ("fuselage/rear", MarginCheck::Crippling)
        );
    }
}
