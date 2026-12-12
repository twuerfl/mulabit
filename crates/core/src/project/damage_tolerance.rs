//! Damage tolerance of the principal structural elements (docs/PROJECT.md
//! "Damage tolerance"), a substantiation of its own beside strength and
//! stability.
//!
//! No-growth approach (23.573(a), AC 20-107B): a damage that may stay
//! undetected must not grow under the repeated loads of the service life.
//! It is shown here by a strain level: at LIMIT load the strain along the
//! fibres stays below the no-growth strain of the material
//! ([`NoGrowthStrain`]), RF = allowable/strain **without** safety factor.
//! Checked are only the lay-up zones marked `pse`, at the points of the
//! per-ply check (every station, segment end, load case and shear
//! direction), in a pressurized cabin with and without its operating
//! pressure, but not the pressure-only case; a fabric in both fibre directions. The strain is that of the
//! undisturbed laminate; the no-growth strain covers the damage itself.

use super::buckling::{self, Criterion};
use super::checks::{CheckDiagnostic, CheckSeverity};
use super::layup;
use super::model::*;
use super::ply_strength::{for_each_load, ZonePly};
use super::pressurization::{self, WallCheck};
use super::summary::DeckRun;
use crate::consts::MICROSTRAIN;
use schemars::JsonSchema;
use serde::Serialize;

/// Damage tolerance of one zone marked `pse`.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct DamageToleranceZone {
    /// Owner key ("wing", "wing/aileron", "fuselage/rear", ...).
    pub component: String,
    pub zone: String,
    pub stack: String,
    /// Governing station, layer (1-based in the stack), ply and load case;
    /// null if nothing was evaluated (no ply material of the stack has a
    /// no-growth strain, or no load).
    pub station_m: Option<f64>,
    pub layer: Option<usize>,
    pub ply_material: Option<String>,
    pub angle_deg: Option<f64>,
    pub load_case_title: Option<String>,
    /// Fibre strain at LIMIT load [1e-6], tension positive.
    pub strain_microstrain: Option<f64>,
    /// No-growth strain in this direction [1e-6] (magnitude).
    pub allowable_microstrain: Option<f64>,
    /// RF = allowable/strain or MoS = RF - 1 (see `margin_kind`).
    pub margin: Option<f64>,
    pub sufficient: Option<bool>,
}

/// Governing point of a zone at one station.
#[derive(Clone, Debug)]
struct Point {
    component: String,
    zone: String,
    station_m: f64,
    layer: usize,
    load_case_title: Option<String>,
    /// Fibre strain and allowable (magnitude) [-].
    strain: f64,
    allowable: f64,
}

impl Point {
    fn reserve_factor(&self) -> f64 {
        self.allowable / self.strain.abs()
    }
}

/// The governing point of every PSE zone at every station.
fn points(
    project: &Project,
    surfaces: &[super::control::SurfaceResult],
    runs: &[DeckRun],
) -> Vec<Point> {
    let Some(laminates) = &project.laminates else {
        return Vec::new();
    };
    let owners = layup::zone_owners(project);
    if !owners.iter().any(|o| o.zones.iter().any(|z| z.pse)) {
        return Vec::new();
    }
    let surface_sections = buckling::surface_sections(surfaces);
    let mut out = Vec::new();
    for owner_cuts in &buckling::owner_cuts(runs, &surface_sections) {
        let Some(owner) = owners.iter().find(|o| o.key == owner_cuts.owner) else {
            continue;
        };
        if !owner.zones.iter().any(|z| z.pse) {
            continue;
        }
        let distributions = layup::linear_distributions(owner.structure);
        for cut in &owner_cuts.cuts {
            let pressure = pressurization::section_pressure(project, owner, cut);
            let laminates_of_zones: Vec<_> = owner
                .zones
                .iter()
                .map(|zone| {
                    let stack = layup::stack(laminates, &zone.stack).filter(|_| zone.pse)?;
                    let limits: Vec<Option<(NoGrowthStrain, PlyForm)>> = stack
                        .layers
                        .iter()
                        .map(|layer| {
                            let index = layup::ply_index(laminates, layer.ply.as_deref()?)?;
                            let ply = &laminates.ply_materials[index];
                            Some((ply.no_growth_strain?, ply.form))
                        })
                        .collect();
                    if limits.iter().all(Option::is_none) {
                        return None;
                    }
                    let laminas =
                        layup::stack_laminas(laminates, stack, &distributions, cut.position_m)?;
                    let layers: Vec<_> = laminas.iter().map(|(l, _)| *l).collect();
                    Some((
                        WallCheck::new(laminates, stack, &layers, pressure.as_ref())?,
                        layers,
                        limits,
                    ))
                })
                .collect();
            let mut worst: Vec<Option<Point>> = vec![None; owner.zones.len()];
            for_each_load(project, owner, cut, pressure.as_ref(), |point| {
                // the pressure alone is a static case, not a repeated load
                if point.case.is_none() {
                    return;
                }
                let zone = point.zone;
                let Some((check, layers, limits)) = &laminates_of_zones[zone] else {
                    return;
                };
                for (layer, strains) in check
                    .at(point.pressure_factor)
                    .axis_strains(point.load)
                    .iter()
                    .enumerate()
                {
                    let Some((limit, form)) = limits[layer] else {
                        continue;
                    };
                    // a tapered ply group may have run out at this station
                    if layers[layer].thickness_mm <= 0.0 {
                        continue;
                    }
                    let directions = match form {
                        PlyForm::Unidirectional | PlyForm::SolidWood => 1,
                        PlyForm::Fabric | PlyForm::Plywood => 2,
                    };
                    for &strain in &strains[..directions] {
                        let allowable = MICROSTRAIN
                            * if strain >= 0.0 {
                                limit.tension_microstrain
                            } else {
                                limit.compression_microstrain
                            };
                        let used = strain.abs() / allowable;
                        if used
                            > worst[zone]
                                .as_ref()
                                .map_or(0.0, |p| 1.0 / p.reserve_factor())
                        {
                            worst[zone] = Some(Point {
                                component: owner.key.clone(),
                                zone: owner.zones[zone].name.clone(),
                                station_m: cut.position_m,
                                layer,
                                load_case_title: pressurization::state_title(
                                    cut,
                                    point.case,
                                    point.pressure_factor,
                                ),
                                strain,
                                allowable,
                            });
                        }
                    }
                }
            });
            out.extend(worst.into_iter().flatten());
        }
    }
    out
}

/// Damage tolerance of every zone marked `pse` of a built and run project.
pub fn evaluate(built: &super::Built, runs: &[DeckRun]) -> Vec<DamageToleranceZone> {
    let project = &built.project;
    let points = points(project, &built.surfaces, runs);
    let mut out = Vec::new();
    for owner in layup::zone_owners(project) {
        for zone in owner.zones.iter().filter(|z| z.pse) {
            let governing = points
                .iter()
                .filter(|p| p.component == owner.key && p.zone == zone.name)
                .min_by(|a, b| a.reserve_factor().total_cmp(&b.reserve_factor()));
            let layer = governing.and_then(|g| {
                layup::stack(project.laminates.as_ref()?, &zone.stack)?
                    .layers
                    .get(g.layer)
            });
            // at limit load: no safety factor
            let margin = governing.map(|g| {
                buckling::margin(
                    g.reserve_factor(),
                    Criterion::Limit,
                    project.strength.safety_factor,
                    project.strength.margin,
                )
            });
            out.push(DamageToleranceZone {
                component: owner.key.clone(),
                zone: zone.name.clone(),
                stack: zone.stack.clone(),
                station_m: governing.map(|g| g.station_m),
                layer: governing.map(|g| g.layer + 1),
                ply_material: layer.and_then(|l| l.ply.clone()),
                angle_deg: layer.and_then(|l| l.angle_deg),
                load_case_title: governing.and_then(|g| g.load_case_title.clone()),
                strain_microstrain: governing.map(|g| g.strain / MICROSTRAIN),
                allowable_microstrain: governing.map(|g| g.allowable / MICROSTRAIN),
                margin: margin.map(|m| m.0),
                sufficient: margin.map(|m| m.1),
            });
        }
    }
    out
}

/// The points as ply points of the optimizer: its load factor is compared
/// with the safety factor, so j times the reserve factor.
pub(crate) fn zone_plies(
    project: &Project,
    surfaces: &[super::control::SurfaceResult],
    runs: &[DeckRun],
) -> Vec<ZonePly> {
    let safety_factor = project.strength.safety_factor;
    points(project, surfaces, runs)
        .into_iter()
        .map(|p| ZonePly {
            load_factor: safety_factor * p.reserve_factor(),
            component: p.component,
            zone: p.zone,
            station_m: p.station_m,
            load_case_title: p.load_case_title,
        })
        .collect()
}

/// Diagnostics: per component the smallest margin, and the zones marked
/// `pse` that could not be evaluated: no allowable for their plies
/// (warning), or no section contains the zone, e.g. a longeron within a
/// cutout (info).
pub fn checks(
    zones: &[DamageToleranceZone],
    laminates: Option<&Laminates>,
    setting: MarginSetting,
) -> Vec<CheckDiagnostic> {
    let has_allowable = |name: &str| {
        laminates.is_some_and(|l| {
            layup::stack(l, name).is_some_and(|s| {
                s.layers
                    .iter()
                    .filter_map(|layer| layup::ply_index(l, layer.ply.as_deref()?))
                    .any(|i| l.ply_materials[i].no_growth_strain.is_some())
            })
        })
    };
    let label = match setting {
        MarginSetting::Rf => "RF",
        MarginSetting::Mos => "MoS",
    };
    let mut out = Vec::new();
    for z in zones {
        let (severity, message) = match (z.margin, z.strain_microstrain, z.allowable_microstrain) {
            (Some(margin), Some(strain), Some(allowable)) => {
                let smallest = zones
                    .iter()
                    .filter(|o| o.component == z.component)
                    .filter_map(|o| o.margin)
                    .fold(f64::INFINITY, f64::min);
                if margin > smallest {
                    continue;
                }
                let sufficient = z.sufficient.unwrap_or(true);
                (
                    if sufficient {
                        CheckSeverity::Info
                    } else {
                        CheckSeverity::Warning
                    },
                    format!(
                        "Schadenstoleranz (kein Schadenswachstum): kleinste {label} = {margin:.3} {}, PSE-Zone {}, Faserdehnung {strain:.0} von {allowable:.0} µm/m bei sicherer Last, {:.3} m, Lastfall {}",
                        if sufficient {
                            "(ausreichend)"
                        } else {
                            "(nicht ausreichend)"
                        },
                        z.zone,
                        z.station_m.unwrap_or_default(),
                        z.load_case_title.as_deref().unwrap_or("-"),
                    ),
                )
            }
            _ if has_allowable(&z.stack) => (
                CheckSeverity::Info,
                format!(
                    "Schadenstoleranz der PSE-Zone {}: kommt in keinem gerechneten Querschnitt belastet vor",
                    z.zone
                ),
            ),
            _ => (
                CheckSeverity::Warning,
                format!(
                    "Schadenstoleranz der PSE-Zone {} nicht nachgewiesen: kein belasteter Lagenwerkstoff im Stapel {} mit no_growth_strain",
                    z.zone, z.stack
                ),
            ),
        };
        out.push(CheckDiagnostic {
            severity,
            component: z.component.clone(),
            check: "damage_tolerance".into(),
            message,
        });
    }
    out
}
