//! Per-ply strength check of the project (docs/PROJECT.md "Per-ply
//! strength"): first-ply failure of every lamina in its material axes,
//! in addition to the smeared check of the section analysis.
//!
//! The section analysis checks every shell against one normal and one
//! shear allowable of its smeared layers (the SCHI allowables of a ply
//! group are the first-ply failure of the balanced pair under pure N_x and
//! pure N_xy, [`super::layup`]); the interaction of normal and shear load
//! in a ply, and the different stresses of the +theta and -theta plies of
//! a group under combined load, are not seen there. Here, at every
//! computed station, every contour segment with a lay-up zone gets the
//! membrane load of every load case at both segment ends (LIMIT,
//! N_x = sigma t from the bending stresses, N_xy = q_Q + q_T, N_y = 0 as
//! in the section analysis), the mid-plane strains eps = A^-1 N of the
//! whole stack, the stresses of every ply in its material axes, and the
//! failure index of [`layup::SCHI_FAILURE_CRITERION`] (the criterion of
//! the smeared allowables, so both checks use the same ply allowables
//! of the material library). Load factor lambda = 1/index (first-ply
//! failure at lambda times the limit load); RF = lambda/j (against
//! ultimate, like the section RF). Cores carry no ply allowables and are
//! not checked here (their shear is the section analysis' and the
//! buckling module's matter).
//!
//! The sign of the ply angle against the contour direction (which side
//! of the skin is "outside") is not defined by the deck geometry, so
//! both shear directions are checked; for balanced stacks they agree.
//!
//! Between the pressure bulkheads the cabin pressure is superposed on every
//! load case and acts alone in a case of its own, with N_y from the vessel
//! formula ([`super::pressurization`]).
//!
//! Evaluated in the project run only: the original-format listings of the
//! decks stay unchanged.

use super::buckling::{self, Criterion, OwnerCuts};
use super::checks::{CheckDiagnostic, CheckSeverity};
use super::frames::PanelAxis;
use super::layup;
use super::model::*;
use super::pressurization::{self, SectionPressure, WallCheck};
use super::summary::DeckRun;
use crate::consts::MM_PER_CM;
use crate::tolerance::SAME_POSITION_M;
use schemars::JsonSchema;
use serde::Serialize;

/// Governing ply of one station of an owner (component, control surface,
/// fuselage segment).
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct PlyStation {
    /// Owner key ("wing", "wing/aileron", "fuselage/rear", ...).
    pub component: String,
    pub axis: PanelAxis,
    /// Station of the cross section [m].
    pub station_m: f64,
    /// Index of the cross section (as in the buckling panels).
    pub section_index: usize,
    /// Smeared check of the section analysis at this station (RF or MoS
    /// as `margin_kind`); null: not evaluated or infinite.
    pub section_margin: Option<f64>,
    /// Governing zone, its stack and the governing ply: 1-based layer
    /// number in the stack, ply material and angle [deg]; null if no ply
    /// is loaded.
    pub zone: Option<String>,
    pub stack: Option<String>,
    pub layer: Option<usize>,
    pub ply_material: Option<String>,
    pub angle_deg: Option<f64>,
    /// Contour segment of the governing point (index into the section's
    /// `segments`).
    pub segment: Option<usize>,
    /// Governing load case and title; the number is null for the cabin
    /// pressure alone.
    pub load_case: Option<usize>,
    pub load_case_title: Option<String>,
    /// Membrane load of the governing point [N/mm] (LIMIT, N_x tension
    /// positive, N_y around the fuselage from the cabin pressure, N_xy with
    /// the governing shear direction).
    pub nx_n_per_mm: Option<f64>,
    pub ny_n_per_mm: Option<f64>,
    pub nxy_n_per_mm: Option<f64>,
    /// First-ply failure factor lambda relative to the LIMIT load.
    pub load_factor: Option<f64>,
    /// RF = lambda/j or MoS = RF - 1 (see `margin_kind`); null: no ply
    /// loaded.
    pub margin: Option<f64>,
    pub sufficient: Option<bool>,
}

/// Governing station of a zone.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct PlyZone {
    pub component: String,
    pub zone: String,
    pub stack: String,
    /// Station, ply and load case of the smallest margin; null if no ply
    /// of the zone is loaded.
    pub station_m: Option<f64>,
    pub layer: Option<usize>,
    pub ply_material: Option<String>,
    pub angle_deg: Option<f64>,
    pub load_case_title: Option<String>,
    pub load_factor: Option<f64>,
    pub margin: Option<f64>,
    pub sufficient: Option<bool>,
}

/// Per-ply section of the run document.
#[derive(Clone, Debug, Default, PartialEq, Serialize, JsonSchema)]
pub struct PlyStrengthReport {
    /// Failure criterion of the plies ("tsai_hill" or "max_stress").
    pub criterion: String,
    /// Per zone the governing station.
    pub zones: Vec<PlyZone>,
    /// Per owner and computed station the governing ply.
    pub stations: Vec<PlyStation>,
}

/// Governing point of a zone at a station.
#[derive(Clone, Debug)]
struct Governing {
    zone: usize,
    layer: usize,
    segment: usize,
    title: Option<String>,
    case_number: Option<usize>,
    load: [f64; 3],
    index: f64,
}

/// Evaluate the plies of all zones of a built and run project.
pub fn evaluate(built: &super::Built, runs: &[DeckRun]) -> PlyStrengthReport {
    evaluate_parts(&built.project, &built.surfaces, runs)
}

/// Evaluate the plies of the given deck runs and control surfaces.
pub fn evaluate_parts(
    project: &Project,
    surfaces: &[super::control::SurfaceResult],
    runs: &[DeckRun],
) -> PlyStrengthReport {
    let criterion = layup::SCHI_FAILURE_CRITERION;
    let mut report = PlyStrengthReport {
        criterion: match criterion {
            crate::laminate::FailureCriterion::TsaiHill => "tsai_hill".into(),
            crate::laminate::FailureCriterion::MaxStress => "max_stress".into(),
        },
        ..Default::default()
    };
    let Some(laminates) = &project.laminates else {
        return report;
    };
    let owners = layup::zone_owners(project);
    let surface_sections = buckling::surface_sections(surfaces);
    let all = buckling::owner_cuts(runs, &surface_sections);
    let safety_factor = project.strength.safety_factor;
    for owner_cuts in &all {
        let Some(owner) = owners.iter().find(|o| o.key == owner_cuts.owner) else {
            continue;
        };
        if owner.zones.is_empty() {
            continue;
        }
        let distributions = layup::linear_distributions(owner.structure);
        let section_margins = section_margins(owner_cuts, runs, surfaces);
        for cut in &owner_cuts.cuts {
            let (governing, _) =
                evaluate_cut(project, laminates, owner, &distributions, cut, criterion);
            let section_margin = section_margins
                .iter()
                .find(|(p, _)| (p - cut.position_m).abs() < SAME_POSITION_M)
                .and_then(|(_, m)| *m);
            let mut station = PlyStation {
                component: owner.key.clone(),
                axis: owner_cuts.axis,
                station_m: cut.position_m,
                section_index: cut.section_index,
                section_margin,
                zone: None,
                stack: None,
                layer: None,
                ply_material: None,
                angle_deg: None,
                segment: None,
                load_case: None,
                load_case_title: None,
                nx_n_per_mm: None,
                ny_n_per_mm: None,
                nxy_n_per_mm: None,
                load_factor: None,
                margin: None,
                sufficient: None,
            };
            if let Some(g) = governing {
                let zone = &owner.zones[g.zone];
                let layer = layup::stack(laminates, &zone.stack).map(|s| &s.layers[g.layer]);
                let lambda = 1.0 / g.index;
                let (margin, sufficient) = buckling::margin(
                    lambda,
                    Criterion::Ultimate,
                    safety_factor,
                    project.strength.margin,
                );
                station.zone = Some(zone.name.clone());
                station.stack = Some(zone.stack.clone());
                station.layer = Some(g.layer + 1);
                station.ply_material = layer.and_then(|l| l.ply.clone());
                station.angle_deg = layer.and_then(|l| l.angle_deg);
                station.segment = Some(g.segment);
                station.load_case = g.case_number;
                station.load_case_title = g.title;
                station.nx_n_per_mm = Some(g.load[0]);
                station.ny_n_per_mm = Some(g.load[1]);
                station.nxy_n_per_mm = Some(g.load[2]);
                station.load_factor = Some(lambda);
                station.margin = Some(margin);
                station.sufficient = Some(sufficient);
            }
            report.stations.push(station);
        }
    }
    report.zones = zone_summary(project, &report.stations);
    report
}

/// Smeared section margins of an owner by station: deck strength
/// stations, or the stations of a control surface.
fn section_margins(
    owner_cuts: &OwnerCuts,
    runs: &[DeckRun],
    surfaces: &[super::control::SurfaceResult],
) -> Vec<(f64, Option<f64>)> {
    if let Some(surface) = surfaces
        .iter()
        .find(|s| format!("{}/{}", s.parent.key(), s.name) == owner_cuts.owner)
    {
        return surface.stations.iter().map(|s| (s.y_m, s.margin)).collect();
    }
    let Some(run) = owner_cuts.run_index.and_then(|i| runs.get(i)) else {
        return Vec::new();
    };
    run.output
        .strength
        .stations
        .iter()
        .map(|s| {
            let margin = match s.margin {
                crate::output::json::MarginOut::Rf { rf } => rf,
                crate::output::json::MarginOut::Mos { mos } => mos,
            };
            (s.position_m, margin)
        })
        .collect()
}

/// First-ply failure of one zone at one station (an optimizer
/// constraint point, docs/OPTIMIZER.md).
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct ZonePly {
    /// Owner key and zone name.
    pub component: String,
    pub zone: String,
    pub station_m: f64,
    /// First-ply failure factor lambda relative to the LIMIT load.
    pub load_factor: f64,
    pub load_case_title: Option<String>,
}

/// The governing ply of every zone at every station of the given deck
/// runs and control surfaces: the points of the per-ply check per zone
/// (the run report keeps only the governing zone of a station).
pub(crate) fn zone_plies(
    project: &Project,
    surfaces: &[super::control::SurfaceResult],
    runs: &[DeckRun],
) -> Vec<ZonePly> {
    let Some(laminates) = &project.laminates else {
        return Vec::new();
    };
    let criterion = layup::SCHI_FAILURE_CRITERION;
    let owners = layup::zone_owners(project);
    let surface_sections = buckling::surface_sections(surfaces);
    let mut out = Vec::new();
    for owner_cuts in &buckling::owner_cuts(runs, &surface_sections) {
        let Some(owner) = owners.iter().find(|o| o.key == owner_cuts.owner) else {
            continue;
        };
        let distributions = layup::linear_distributions(owner.structure);
        for cut in &owner_cuts.cuts {
            let (_, zones) =
                evaluate_cut(project, laminates, owner, &distributions, cut, criterion);
            for g in zones.into_iter().flatten() {
                out.push(ZonePly {
                    component: owner.key.clone(),
                    zone: owner.zones[g.zone].name.clone(),
                    station_m: cut.position_m,
                    load_factor: 1.0 / g.index,
                    load_case_title: g.title,
                });
            }
        }
    }
    out
}

/// One load state at one end of a contour segment.
#[derive(Clone, Copy, Debug)]
pub(super) struct LoadPoint {
    /// Index of the owner's zone and of the contour segment.
    pub zone: usize,
    pub segment: usize,
    /// Index of the cut's load case; None: the cabin pressure alone.
    pub case: Option<usize>,
    /// Multiple of the cabin differential pressure.
    pub pressure_factor: f64,
    /// N_x, N_y, N_xy [N/mm].
    pub load: [f64; 3],
}

/// Membrane loads (N_x, N_y, N_xy) [N/mm] at LIMIT load of every lay-up zone
/// in a cut: calls `visit` for every contour segment, load state, segment
/// end and both shear directions. Load states: every load case, with
/// `pressure` also with the cabin pressure, and the pressure alone.
pub(super) fn for_each_load(
    project: &Project,
    owner: &layup::ZoneOwner,
    cut: &buckling::Cut,
    pressure: Option<&SectionPressure>,
    mut visit: impl FnMut(LoadPoint),
) {
    let primary = cut.runs[0].section;
    let Some(solution) = primary.solution.as_ref() else {
        return;
    };
    let segments = &solution.segments;
    // the share of N_x in the zone's own plies: a sill cap's shell has its
    // profile elements smeared in (the section's N_x is the profile's)
    let own_share: Vec<f64> = owner
        .zones
        .iter()
        .map(|zone| {
            layup::sill_profile_factors(project, &zone.name, &zone.stack)
                .map_or(1.0, |f| 1.0 / f.stiffness)
        })
        .collect();
    let per_cm_to_per_mm = 1.0 / MM_PER_CM;
    for (i, segment) in segments.iter().enumerate() {
        if segment.connector {
            continue;
        }
        let Some(zone) = owner
            .zones
            .iter()
            .position(|z| z.shell == i64::from(segment.laminate))
        else {
            continue;
        };
        for (case, _) in cut.cases.iter().enumerate() {
            for end in 0..2 {
                let mut load = [0.0; 3];
                for basis in &cut.runs {
                    let Some(s) = basis
                        .section
                        .solution
                        .as_ref()
                        .and_then(|s| s.segments.get(i))
                    else {
                        continue;
                    };
                    let f = basis.factors[case];
                    let (sigma, flow) = if end == 0 {
                        (s.sigma_start_n_per_cm2, s.shear_flow_start_n_per_cm)
                    } else {
                        (s.sigma_end_n_per_cm2, s.shear_flow_end_n_per_cm)
                    };
                    // window row: the normal stresses of the shear force and of
                    // the side-wall couple of the lower shell
                    let window = s.sigma_shear_n_per_cm2.map_or(0.0, |shear| {
                        f[1] * shear[end] + f[2] * s.sigma_torsion_n_per_cm2.map_or(0.0, |t| t[end])
                    });
                    load[0] += (f[0] * sigma + window)
                        * s.thickness_cm
                        * per_cm_to_per_mm
                        * own_share[zone];
                    load[2] += (f[1] * flow + f[2] * s.torsion_flow_n_per_cm) * per_cm_to_per_mm;
                }
                for sign in [1.0, -1.0] {
                    let mut point = LoadPoint {
                        zone,
                        segment: i,
                        case: Some(case),
                        pressure_factor: 0.0,
                        load: [load[0], load[1], sign * load[2]],
                    };
                    visit(point);
                    if let Some(p) = pressure {
                        point.pressure_factor = 1.0;
                        point.load[0] += p.nx;
                        point.load[1] += p.ny;
                        visit(point);
                    }
                }
            }
        }
        if let Some(p) = pressure {
            visit(LoadPoint {
                zone,
                segment: i,
                case: None,
                pressure_factor: p.only_factor,
                load: [p.only_factor * p.nx, p.only_factor * p.ny, 0.0],
            });
        }
    }
}

/// The governing ply of one cut: largest failure index over the
/// segments, both ends, every load case and both shear directions; and
/// the same per zone (in the order of the owner's zones).
fn evaluate_cut(
    project: &Project,
    laminates: &Laminates,
    owner: &layup::ZoneOwner,
    distributions: &[&[crate::input::json::SpanValue]],
    cut: &buckling::Cut,
    criterion: crate::laminate::FailureCriterion,
) -> (Option<Governing>, Vec<Option<Governing>>) {
    let mut per_zone: Vec<Option<Governing>> = vec![None; owner.zones.len()];
    // the stack of every zone at this station (None: not evaluable)
    let pressure = pressurization::section_pressure(project, owner, cut);
    let checks: Vec<Option<WallCheck>> = owner
        .zones
        .iter()
        .map(|zone| {
            let stack = layup::stack(laminates, &zone.stack)?;
            let laminas = layup::stack_laminas(laminates, stack, distributions, cut.position_m)?;
            let layers: Vec<_> = laminas.iter().map(|(l, _)| *l).collect();
            WallCheck::new(laminates, stack, &layers, pressure.as_ref())
        })
        .collect();
    let mut best: Option<Governing> = None;
    for_each_load(project, owner, cut, pressure.as_ref(), |point| {
        let zone = point.zone;
        let Some((layer, index)) = checks[zone].as_ref().and_then(|check| {
            check
                .at(point.pressure_factor)
                .governing(point.load, criterion)
        }) else {
            return;
        };
        let governs = |old: &Option<Governing>| old.as_ref().is_none_or(|b| index > b.index);
        let (governs_zone, governs_cut) = (governs(&per_zone[zone]), governs(&best));
        if !governs_zone && !governs_cut {
            return;
        }
        let candidate = Governing {
            zone,
            layer,
            segment: point.segment,
            title: pressurization::state_title(cut, point.case, point.pressure_factor),
            case_number: point.case.map(|c| cut.cases[c].number),
            load: point.load,
            index,
        };
        if governs_zone {
            per_zone[zone] = Some(candidate.clone());
        }
        if governs_cut {
            best = Some(candidate);
        }
    });
    (best, per_zone)
}

fn zone_summary(project: &Project, stations: &[PlyStation]) -> Vec<PlyZone> {
    let mut zones = Vec::new();
    for owner in layup::zone_owners(project) {
        let own: Vec<&PlyStation> = stations
            .iter()
            .filter(|s| s.component == owner.key)
            .collect();
        if own.is_empty() {
            continue;
        }
        for zone in owner.zones {
            let governing = own
                .iter()
                .filter(|s| s.zone.as_deref() == Some(zone.name.as_str()))
                .filter(|s| s.margin.is_some())
                .min_by(|a, b| {
                    a.margin
                        .unwrap_or(f64::INFINITY)
                        .total_cmp(&b.margin.unwrap_or(f64::INFINITY))
                });
            zones.push(PlyZone {
                component: owner.key.clone(),
                zone: zone.name.clone(),
                stack: zone.stack.clone(),
                station_m: governing.map(|g| g.station_m),
                layer: governing.and_then(|g| g.layer),
                ply_material: governing.and_then(|g| g.ply_material.clone()),
                angle_deg: governing.and_then(|g| g.angle_deg),
                load_case_title: governing.and_then(|g| g.load_case_title.clone()),
                load_factor: governing.and_then(|g| g.load_factor),
                margin: governing.and_then(|g| g.margin),
                sufficient: governing.and_then(|g| g.sufficient),
            });
        }
    }
    zones
}

/// Diagnostics: per owner the smallest ply margin (info, warning if not
/// sufficient).
pub fn checks(report: &PlyStrengthReport, setting: MarginSetting) -> Vec<CheckDiagnostic> {
    let label = match setting {
        MarginSetting::Rf => "RF",
        MarginSetting::Mos => "MoS",
    };
    let mut out = Vec::new();
    let mut owners: Vec<&str> = Vec::new();
    for s in &report.stations {
        if !owners.contains(&s.component.as_str()) {
            owners.push(&s.component);
        }
    }
    for owner in owners {
        let Some(g) = report
            .stations
            .iter()
            .filter(|s| s.component == owner && s.margin.is_some())
            .min_by(|a, b| {
                a.margin
                    .unwrap_or(f64::INFINITY)
                    .total_cmp(&b.margin.unwrap_or(f64::INFINITY))
            })
        else {
            continue;
        };
        let sufficient = g.sufficient.unwrap_or(true);
        out.push(CheckDiagnostic {
            severity: if sufficient {
                CheckSeverity::Info
            } else {
                CheckSeverity::Warning
            },
            component: owner.to_string(),
            check: "ply_strength".into(),
            message: format!(
                "Lagenfestigkeit (Erstlagenversagen): kleinste {label} = {:.3} {}, Zone {}, Lage {} ({} {}°) bei {:.3} m, Lastfall {}",
                g.margin.unwrap_or_default(),
                if sufficient {
                    "(ausreichend)"
                } else {
                    "(nicht ausreichend)"
                },
                g.zone.as_deref().unwrap_or("-"),
                g.layer.unwrap_or_default(),
                g.ply_material.as_deref().unwrap_or("-"),
                g.angle_deg.unwrap_or_default(),
                g.station_m,
                g.load_case_title.as_deref().unwrap_or("-"),
            ),
        });
    }
    out
}
