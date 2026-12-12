//! Stiffness targets: maximum tip deflection under a load case and minimum
//! torsional stiffness GJ at a station, evaluated against the computed
//! decks (deflection step BIEG, cross-section stations). LIMIT loads, no
//! safety factor (docs/PROJECT.md "Stiffness targets").

use super::checks::{CheckDiagnostic, CheckSeverity};
use super::model::*;
use super::summary::DeckRun;
use crate::consts::CM_PER_M;
use crate::input::json::InputError;
use crate::output::json::{Output, SectionRun};
use schemars::JsonSchema;
use serde::Serialize;

/// Result of one stiffness target.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct StiffnessResult {
    pub name: String,
    pub component: String,
    pub kind: StiffnessKind,
    pub reason: Option<String>,
    /// Load case of the tip deflection (title as computed); null: the
    /// largest over the computed cases (or not evaluated).
    pub load_case: Option<String>,
    /// Station of the value [m] (tip y; GJ station).
    pub station_m: Option<f64>,
    /// Computed value: |w| [m] or GJ [N m^2]; null: not evaluated.
    pub value: Option<f64>,
    /// The target: largest |w| [m] or smallest GJ [N m^2].
    pub limit: f64,
    /// limit / |w| or GJ / GJ_min: >= 1 fulfilled; null: not evaluated.
    pub ratio: Option<f64>,
    /// RF (= ratio) or MoS (= ratio - 1) as configured; null: not evaluated.
    pub margin: Option<f64>,
    /// Why the target is not evaluated (German); null if evaluated.
    pub note: Option<String>,
}

/// Title of a LAST load case of a deck output.
fn case_title(output: &Output, number: usize) -> Option<String> {
    output
        .load_cases
        .iter()
        .rfind(|c| c.number == number)
        .map(|c| c.title.trim().to_string())
}

/// Tip deflection |w| [m] (largest y of the case) per computed case:
/// (case title, y, |w|).
fn tip_deflections(output: &Output) -> Vec<(Option<String>, f64, f64)> {
    let Some(deflection) = output.deflections.last() else {
        return Vec::new();
    };
    deflection
        .load_cases
        .iter()
        .filter_map(|case| {
            let tip = case
                .stations
                .iter()
                .max_by(|a, b| a.y_m.total_cmp(&b.y_m))?;
            Some((
                case_title(output, case.load_case),
                tip.y_m,
                tip.deflection_cm.abs() / CM_PER_M,
            ))
        })
        .collect()
}

/// GJ [N m^2] at a station, linear between the computed sections; None
/// outside their range.
fn torsional_stiffness_at(output: &Output, station_m: f64) -> Option<f64> {
    let mut points: Vec<(f64, f64)> = output
        .sections
        .iter()
        .filter(|s| matches!(s.run, SectionRun::Wing | SectionRun::FuselageVertical))
        .filter_map(|s| {
            let gj = s.solution.as_ref()?.torsional_stiffness_n_cm2;
            Some((s.position_m, gj / (CM_PER_M * CM_PER_M)))
        })
        .collect();
    points.sort_by(|a, b| a.0.total_cmp(&b.0));
    let first = points.first()?;
    let last = points.last()?;
    if station_m < first.0 - crate::tolerance::DERIVED_POSITION_M
        || station_m > last.0 + crate::tolerance::DERIVED_POSITION_M
    {
        return None;
    }
    if points.len() == 1 {
        return Some(first.1);
    }
    super::derive::interpolate(&points, station_m.clamp(first.0, last.0))
}

/// Evaluate every target.
pub fn evaluate(project: &Project, runs: &[DeckRun]) -> Vec<StiffnessResult> {
    let mos = project.strength.margin == MarginSetting::Mos;
    project
        .stiffness_targets
        .iter()
        .map(|target| {
            let mut result = StiffnessResult {
                name: target.name.clone(),
                component: target.component.clone(),
                kind: target.kind,
                reason: target.reason.clone(),
                load_case: target.load_case.clone(),
                station_m: target.station_m,
                value: None,
                limit: match target.kind {
                    StiffnessKind::TipDeflection => target.max_deflection_m.unwrap_or(0.0),
                    StiffnessKind::TorsionalStiffness => {
                        target.min_torsional_stiffness_n_m2.unwrap_or(0.0)
                    }
                },
                ratio: None,
                margin: None,
                note: None,
            };
            let Some(run) = runs.iter().find(|r| r.deck.name == target.component) else {
                result.note = Some("Komponente nicht gerechnet".into());
                return result;
            };
            match target.kind {
                StiffnessKind::TipDeflection => {
                    let cases = tip_deflections(&run.output);
                    let selected = cases
                        .iter()
                        .filter(|(title, _, _)| {
                            target
                                .load_case
                                .as_ref()
                                .is_none_or(|t| title.as_deref() == Some(t.trim()))
                        })
                        .max_by(|a, b| a.2.total_cmp(&b.2));
                    match selected {
                        Some((title, y, w)) => {
                            result.load_case = title.clone();
                            result.station_m = Some(*y);
                            result.value = Some(*w);
                            result.ratio = (*w > 0.0).then(|| result.limit / w);
                            if result.ratio.is_none() {
                                result.note = Some("Durchbiegung 0".into());
                            }
                        }
                        None => {
                            result.note = Some(if cases.is_empty() {
                                "keine Biegelinie gerechnet (Schritt deflection / BIEG)".into()
                            } else {
                                "Lastfall nicht unter den Biegelinien-Lastfällen".into()
                            })
                        }
                    }
                }
                StiffnessKind::TorsionalStiffness => {
                    let station = target.station_m.unwrap_or(0.0);
                    match torsional_stiffness_at(&run.output, station) {
                        Some(gj) => {
                            result.value = Some(gj);
                            result.ratio = (result.limit > 0.0).then(|| gj / result.limit);
                        }
                        None => {
                            result.note =
                                Some("Station außerhalb der gerechneten Querschnitte".into())
                        }
                    }
                }
            }
            result.margin = result.ratio.map(|r| if mos { r - 1.0 } else { r });
            result
        })
        .collect()
}

/// Diagnostics of the targets: fulfilled (info), missed or not evaluated
/// (warning).
pub fn checks(results: &[StiffnessResult]) -> Vec<CheckDiagnostic> {
    results
        .iter()
        .map(|r| {
            let what = match r.kind {
                StiffnessKind::TipDeflection => format!(
                    "Spitzendurchbiegung {} m (höchstens {} m{})",
                    r.value.map_or("–".into(), |v| format!("{v:.4}")),
                    r.limit,
                    r.load_case
                        .as_ref()
                        .map_or(String::new(), |c| format!(", Lastfall {c}"))
                ),
                StiffnessKind::TorsionalStiffness => format!(
                    "GJ = {} N m² bei {} m (mindestens {} N m²)",
                    r.value.map_or("–".into(), |v| format!("{v:.0}")),
                    r.station_m.unwrap_or(0.0),
                    r.limit
                ),
            };
            let (severity, state) = match (r.ratio, &r.note) {
                (Some(ratio), _) if ratio >= 1.0 => (CheckSeverity::Info, "erfüllt"),
                (Some(_), _) => (CheckSeverity::Warning, "verfehlt"),
                (None, _) => (CheckSeverity::Warning, "nicht ausgewertet"),
            };
            CheckDiagnostic {
                severity,
                component: r.component.clone(),
                check: "stiffness_target".into(),
                message: format!(
                    "Steifigkeitsziel {}: {state}; {what}{}{}",
                    r.name,
                    r.ratio
                        .map_or(String::new(), |q| format!(", Verhältnis {q:.3}")),
                    r.note.as_ref().map_or(String::new(), |n| format!(" ({n})"))
                ),
            }
        })
        .collect()
}

/// Semantic rules of the targets.
pub fn validate(project: &Project, errors: &mut Vec<InputError>) {
    let mut components = vec!["wing".to_string()];
    if project.components.horizontal_tail.is_some() {
        components.push("horizontal_tail".into());
    }
    if project
        .components
        .vertical_tail
        .as_ref()
        .is_some_and(VerticalTail::has_deck)
    {
        components.push("vertical_tail".into());
    }
    if let Some(fuselage) = &project.components.fuselage {
        components.extend(fuselage.segments.iter().map(|s| s.name.clone()));
    }
    let mut seen = std::collections::BTreeSet::new();
    for (i, target) in project.stiffness_targets.iter().enumerate() {
        let path = format!("stiffness_targets[{i}]");
        let mut error = |key: &str, message: String| {
            errors.push(InputError::new(format!("{path}{key}"), message))
        };
        if !seen.insert(target.name.as_str()) {
            error(".name", format!("name \"{}\" is used twice", target.name));
        }
        if !components.contains(&target.component) {
            error(
                ".component",
                format!(
                    "unknown component \"{}\" (one of {})",
                    target.component,
                    components.join(", ")
                ),
            );
        }
        let positive = |v: Option<f64>| v.is_some_and(|v| v > 0.0);
        match target.kind {
            StiffnessKind::TipDeflection => {
                if !positive(target.max_deflection_m) {
                    error(
                        ".max_deflection_m",
                        "required for tip_deflection, > 0".into(),
                    );
                }
                if target.station_m.is_some() || target.min_torsional_stiffness_n_m2.is_some() {
                    error(
                        "",
                        "tip_deflection takes load_case and max_deflection_m only".into(),
                    );
                }
            }
            StiffnessKind::TorsionalStiffness => {
                if !positive(target.min_torsional_stiffness_n_m2) {
                    error(
                        ".min_torsional_stiffness_n_m2",
                        "required for torsional_stiffness, > 0".into(),
                    );
                }
                if target.station_m.is_none() {
                    error(".station_m", "required for torsional_stiffness".into());
                }
                if target.load_case.is_some() || target.max_deflection_m.is_some() {
                    error(
                        "",
                        "torsional_stiffness takes station_m and min_torsional_stiffness_n_m2 only"
                            .into(),
                    );
                }
            }
        }
    }
}
