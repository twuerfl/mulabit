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
//! membrane load of every load case at both ends and at the contour points
//! between them (the shear flow of a skin from crown to belly has its peak at
//! the side; LIMIT,
//! N_x = sigma t from the bending stresses, in a window row also from the
//! shear force, there and beside a canopy cutout from the side-wall couple of
//! the torsion, N_xy = q_Q + q_T, N_y = 0 as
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
use crate::output::json::{PointStress, SegmentOut};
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

/// Governing station of a zone, over all its stations (also those where
/// another zone of the owner governs).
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
    for owner_cuts in &all {
        let Some(owner) = owners.iter().find(|o| o.key == owner_cuts.owner) else {
            continue;
        };
        if owner.zones.is_empty() {
            continue;
        }
        let distributions = layup::linear_distributions(owner.structure);
        let section_margins = section_margins(owner_cuts, runs, surfaces);
        let mut zones: Vec<PlyZone> = owner
            .zones
            .iter()
            .map(|zone| PlyZone::not_loaded(&owner.key, zone))
            .collect();
        for cut in &owner_cuts.cuts {
            let (governing, per_zone) =
                evaluate_cut(project, laminates, owner, &distributions, cut, criterion);
            for g in per_zone.iter().flatten() {
                let ply = GoverningPly::of(project, laminates, owner, g);
                let zone = &mut zones[g.zone];
                if zone.margin.is_none_or(|smallest| ply.margin < smallest) {
                    zone.station_m = Some(cut.position_m);
                    zone.layer = Some(g.layer + 1);
                    zone.ply_material = ply.material;
                    zone.angle_deg = ply.angle_deg;
                    zone.load_case_title = g.title.clone();
                    zone.load_factor = Some(ply.load_factor);
                    zone.margin = Some(ply.margin);
                    zone.sufficient = Some(ply.sufficient);
                }
            }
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
                let ply = GoverningPly::of(project, laminates, owner, &g);
                station.zone = Some(zone.name.clone());
                station.stack = Some(zone.stack.clone());
                station.layer = Some(g.layer + 1);
                station.ply_material = ply.material;
                station.angle_deg = ply.angle_deg;
                station.segment = Some(g.segment);
                station.load_case = g.case_number;
                station.load_case_title = g.title;
                station.nx_n_per_mm = Some(g.load[0]);
                station.ny_n_per_mm = Some(g.load[1]);
                station.nxy_n_per_mm = Some(g.load[2]);
                station.load_factor = Some(ply.load_factor);
                station.margin = Some(ply.margin);
                station.sufficient = Some(ply.sufficient);
            }
            report.stations.push(station);
        }
        if !owner_cuts.cuts.is_empty() {
            report.zones.extend(zones);
        }
    }
    // in the order of the zones in the project
    let position = |z: &PlyZone| owners.iter().position(|o| o.key == z.component);
    report.zones.sort_by_key(position);
    report
}

/// The ply of a governing point with its margin.
struct GoverningPly {
    material: Option<String>,
    angle_deg: Option<f64>,
    /// First-ply failure factor relative to the LIMIT load [-].
    load_factor: f64,
    /// RF or MoS as the project asks for.
    margin: f64,
    sufficient: bool,
}

impl GoverningPly {
    fn of(
        project: &Project,
        laminates: &Laminates,
        owner: &layup::ZoneOwner,
        point: &Governing,
    ) -> Self {
        let stack = layup::stack(laminates, &owner.zones[point.zone].stack);
        let layer = stack.map(|s| &s.layers[point.layer]);
        let load_factor = 1.0 / point.index;
        let (margin, sufficient) = buckling::margin(
            load_factor,
            Criterion::Ultimate,
            project.strength.safety_factor,
            project.strength.margin,
        );
        GoverningPly {
            material: layer.and_then(|l| l.ply.clone()),
            angle_deg: layer.and_then(|l| l.angle_deg),
            load_factor,
            margin,
            sufficient,
        }
    }
}

impl PlyZone {
    /// A zone none of whose plies is loaded so far.
    fn not_loaded(owner: &str, zone: &LayupZone) -> Self {
        PlyZone {
            component: owner.to_string(),
            zone: zone.name.clone(),
            stack: zone.stack.clone(),
            station_m: None,
            layer: None,
            ply_material: None,
            angle_deg: None,
            load_case_title: None,
            load_factor: None,
            margin: None,
            sufficient: None,
        }
    }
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
/// runs and control surfaces: the points of the per-ply check per zone (the
/// run report keeps the governing zone of a station and the governing station
/// of a zone).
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

/// One load state at one point of a contour segment.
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
/// in a cut: calls `visit` for every contour segment, load state, contour
/// point (its ends and the points between them, in this order) and both shear
/// directions. Load states: every load case, with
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
        // the runs of a fuselage section have the same contour points
        let runs: Vec<(usize, &SegmentOut, Vec<PointStress>)> = cut
            .runs
            .iter()
            .enumerate()
            .filter_map(|(k, basis)| {
                let solution = basis.section.solution.as_ref()?;
                let segment = solution.segments.get(i)?;
                Some((k, segment, solution.point_stresses(i).collect()))
            })
            .collect();
        let points = runs.iter().map(|r| r.2.len()).min().unwrap_or(0);
        debug_assert!(runs.iter().all(|r| r.2.len() == points));
        for (case, _) in cut.cases.iter().enumerate() {
            for point in 0..points {
                let mut load = [0.0; 3];
                for (run, s, stresses) in &runs {
                    let f = cut.runs[*run].factors[case];
                    let p = &stresses[point];
                    // normal stress of the bending moment; window row: also
                    // of the shear force; window row and canopy cutout: also
                    // of the side-wall couple of the lower shell
                    let sigma = f[0] * p.sigma_n_per_cm2
                        + f[1] * p.sigma_shear_n_per_cm2
                        + f[2] * p.sigma_torsion_n_per_cm2;
                    load[0] += sigma * s.thickness_cm * per_cm_to_per_mm * own_share[zone];
                    load[2] += (f[1] * p.shear_flow_n_per_cm + f[2] * s.torsion_flow_n_per_cm)
                        * per_cm_to_per_mm;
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
/// segments, their contour points, every load case and both shear directions; and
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

#[cfg(test)]
mod tests {
    use super::super::summary;
    use super::*;
    use crate::output::json::{SectionLoadCase, SectionOut};
    use crate::tolerance::ROUNDING_NOISE;
    use std::f64::consts::PI;
    use std::sync::OnceLock;

    /// The public Starship example; the longerons get the lay-up of the skin,
    /// so the round cabin is a tube of constant wall.
    fn starship() -> Project {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/starship/STARSHIP_PROJECT.json");
        let mut project =
            crate::project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
        let fuselage = project.components.fuselage.as_mut().unwrap();
        for range in &mut fuselage.structure.as_mut().unwrap().ranges {
            let skin = range.layup_zones[0].stack.clone();
            for zone in &mut range.layup_zones {
                zone.stack = skin.clone();
            }
        }
        let pressurization = fuselage.pressurization.as_mut().unwrap();
        pressurization.max_differential_kpa = DIFFERENTIAL_KPA;
        pressurization.pressure_only_factor = Some(ONLY_FACTOR);
        project
    }

    const DIFFERENTIAL_KPA: f64 = 50.0;
    const ONLY_FACTOR: f64 = 1.25;

    /// The example with its deck runs, computed once for both tests.
    fn example() -> &'static (super::super::Built, Vec<DeckRun>) {
        static RUN: OnceLock<(super::super::Built, Vec<DeckRun>)> = OnceLock::new();
        RUN.get_or_init(|| {
            let built = crate::project::build(&starship(), "test").unwrap();
            let options = crate::aero::cards::RunOptions {
                params: crate::project::params(&built.project),
                ..Default::default()
            };
            let runs = summary::run_decks(&built, &options);
            (built, runs)
        })
    }

    /// Box of the synthetic section [cm]: width, height, wall 0.2 cm.
    const BOX_CM: [f64; 2] = [40.0, 10.0];
    const WALL_CM: f64 = 0.2;
    /// Loads for which the stresses of the box are given: M [N m], Q [N],
    /// MT [N m].
    const REFERENCE: [f64; 3] = [2000.0, 5000.0, 800.0];

    /// Which additional normal stresses the synthetic box has.
    #[derive(Clone, Copy, Debug, PartialEq)]
    enum Opening {
        None,
        /// Side-wall couple only.
        Canopy,
        /// Side-wall couple and bending of the chords by the shear force.
        WindowRow,
    }

    /// A closed box with its stresses by hand under [`REFERENCE`]. The
    /// flanges carry the bending moment, the webs only shear, so all flows
    /// are linear along the walls. Walk: lower flange outwards, web up, upper
    /// flange back, web down (counterclockwise).
    /// * Bending: M/(b h t) = 2000 N m/(0.4 m * 0.1 m * 2 mm) = 25 MPa,
    ///   compression above.
    /// * Shear force: Q/(2 h) = 250 N/cm up in both webs, linear in the
    ///   flanges between them.
    /// * Torsion: MT/(2 A) = 80000 N cm/(2 * 400 cm^2) = 100 N/cm.
    ///
    /// `opening`: also the normal stresses beside an opening, proportional to
    /// the shear force (window row: 12.5 MPa in the flanges, a moment of
    /// Q * 0.2 m) and to the torsion (window row and canopy: 5 MPa in the
    /// webs: 1000 N each, a couple of 400 N m = MT * 0.5).
    fn box_section(template: &SectionOut, opening: Opening) -> SectionOut {
        let mut section = template.clone();
        section.loads.bending_moment_x_n_m = REFERENCE[0];
        section.loads.shear_force_n = REFERENCE[1];
        section.loads.torsion_moment_n_m = REFERENCE[2];
        section.load_case_loads = CASES
            .iter()
            .enumerate()
            .map(|(i, &[moment, shear, md])| SectionLoadCase {
                load_case: i + 1,
                bending_moment_n_m: moment,
                shear_force_n: shear,
                torsion_moment_n_m: md,
            })
            .collect();
        let solution = section.solution.as_mut().unwrap();
        let wall = |from: [f64; 2], to: [f64; 2], sigma: f64, flow: [f64; 2]| SegmentOut {
            laminate: 1,
            connector: false,
            x1_cm: from[0],
            y1_cm: from[1],
            x2_cm: to[0],
            y2_cm: to[1],
            arc_length_cm: (to[0] - from[0]).hypot(to[1] - from[1]),
            thickness_cm: WALL_CM,
            sigma_start_n_per_cm2: sigma,
            sigma_end_n_per_cm2: sigma,
            shear_flow_start_n_per_cm: flow[0],
            shear_flow_end_n_per_cm: flow[1],
            torsion_flow_n_per_cm: 100.0,
            sigma_shear_n_per_cm2: (opening == Opening::WindowRow).then_some([0.5 * sigma; 2]),
            sigma_torsion_n_per_cm2: None,
            ..solution.segments[0]
        };
        let [x, y] = BOX_CM.map(|extent| 0.5 * extent);
        let mut segments = vec![
            wall([-x, -y], [x, -y], 2500.0, [-250.0, 250.0]),
            wall([x, -y], [x, y], 0.0, [250.0, 250.0]),
            wall([x, y], [-x, y], -2500.0, [250.0, -250.0]),
            wall([-x, y], [-x, -y], 0.0, [-250.0, -250.0]),
        ];
        if opening != Opening::None {
            segments[1].sigma_torsion_n_per_cm2 = Some([500.0; 2]);
            segments[3].sigma_torsion_n_per_cm2 = Some([-500.0; 2]);
        }
        // a rigid connector is no wall: its values must not appear
        segments.push(SegmentOut {
            connector: true,
            ..wall([-x, -y], [-x, -y], 1.0e9, [1.0e9; 2])
        });
        solution.segments = segments;
        // the flows of the box are linear: no points between the ends
        solution.segment_paths.clear();
        section
    }

    /// M [N m], Q [N], MD = -MT [N m] of the load cases: none is a multiple
    /// of another, the second is torsion alone.
    const CASES: [[f64; 3]; 3] = [
        [-3000.0, 2000.0, 600.0],
        [0.0, 0.0, -1200.0],
        [5000.0, -7500.0, 100.0],
    ];

    /// Section forces of the membrane loads of one load case about the
    /// middle of the box: N [N], moments of N_x (N y, N x) [N m], shear
    /// forces along x and y [N], torsion counterclockwise [N m]. `points`:
    /// start and end of every wall; the loads are linear between them.
    fn resultants(segments: &[SegmentOut], points: &[LoadPoint]) -> [f64; 6] {
        let mut sum = [0.0; 6];
        for ends in points.chunks(2) {
            let [a, b] = [ends[0].load, ends[1].load];
            let s = &segments[ends[0].segment];
            let [x1, y1, x2, y2] = [s.x1_cm, s.y1_cm, s.x2_cm, s.y2_cm].map(|v| v * 10.0);
            let length = (x2 - x1).hypot(y2 - y1);
            // integral of N_x times a coordinate, both linear
            let moment = |u1: f64, u2: f64| {
                length / 6.0 * (a[0] * (2.0 * u1 + u2) + b[0] * (u1 + 2.0 * u2)) / 1000.0
            };
            let flow = 0.5 * (a[2] + b[2]);
            sum[0] += 0.5 * (a[0] + b[0]) * length;
            sum[1] += moment(y1, y2);
            sum[2] += moment(x1, x2);
            sum[3] += flow * (x2 - x1);
            sum[4] += flow * (y2 - y1);
            sum[5] += flow * (x1 * y2 - x2 * y1) / 1000.0;
        }
        sum
    }

    /// The membrane loads of every load case of the box give back its
    /// section forces: sum N_x ds = 0, sum N_x y ds = -M (compression above),
    /// sum N_xy dy = Q, moment of N_xy = MT = -MD.
    #[test]
    fn membrane_loads_of_a_box_are_in_equilibrium() {
        let (built, runs) = example();
        let template = runs
            .iter()
            .filter(|r| r.deck.name == "wing")
            .flat_map(|r| &r.output.sections)
            .find(|s| s.solution.is_some())
            .unwrap();
        let zones = [LayupZone {
            name: "wall".into(),
            label: None,
            shell: 1,
            stack: "any".into(),
            pse: false,
        }];
        let owner = layup::ZoneOwner {
            key: "box".into(),
            path: String::new(),
            structure: &[],
            box_layout: None,
            hinge_spar: false,
            zones: &zones,
            reference_y_m: 0.0,
            distributions_allowed: false,
        };
        for opening in [Opening::None, Opening::Canopy, Opening::WindowRow] {
            let sections = vec![(
                "box".to_string(),
                vec![box_section(template, opening)],
                Vec::new(),
            )];
            let owner_cuts = buckling::owner_cuts(&[], &sections);
            let cut = &owner_cuts[0].cuts[0];
            let segments = &sections[0].1[0].solution.as_ref().unwrap().segments;
            for (case, [moment, shear, md]) in CASES.into_iter().enumerate() {
                let mut points = Vec::new();
                for_each_load(&built.project, &owner, cut, None, |p| {
                    if p.case == Some(case) {
                        points.push(p);
                    }
                });
                // 4 walls with 2 ends each, 2 shear directions
                assert_eq!(points.len(), 16);
                // moments of the additional normal stresses (`box_section`)
                let (from_shear, from_torsion) = match opening {
                    Opening::None => (0.0, 0.0),
                    Opening::Canopy => (0.0, -0.5 * md),
                    Opening::WindowRow => (0.2 * shear, -0.5 * md),
                };
                for (offset, sign) in [(0, 1.0), (1, -1.0)] {
                    let direction: Vec<LoadPoint> =
                        points.iter().copied().skip(offset).step_by(2).collect();
                    let expected = [
                        0.0,
                        -(moment + from_shear),
                        from_torsion,
                        0.0,
                        sign * shear,
                        sign * -md,
                    ];
                    let found = resultants(segments, &direction);
                    for (f, e) in found.into_iter().zip(expected) {
                        assert!((f - e).abs() < ROUNDING_NOISE, "{found:?} {expected:?}");
                    }
                }
                if (moment, shear) == (0.0, 0.0) {
                    // Bredt: 1200 N m/(2 * 400 mm * 100 mm) = 15 N/mm
                    for p in &points {
                        assert!((p.load[2].abs() - 15.0).abs() < ROUNDING_NOISE, "{p:?}");
                    }
                }
            }
        }
    }

    /// The round cabin against a thin tube of the mean radius R in every load
    /// case: the vertical and the horizontal run together give, at the angle
    /// phi from the side,
    /// N_x = (-M_v sin phi + M_h cos phi)/(pi R^2),
    /// N_xy = (Q_v cos phi - Q_h sin phi)/(pi R) - MD/(2 pi R^2).
    /// The cabin pressure adds p r/2 along and p r around, with the radius r of
    /// the pressure state.
    #[test]
    fn membrane_loads_of_the_round_cabin_are_those_of_a_thin_tube() {
        /// Range of the constant radius [m].
        const CABIN_M: std::ops::RangeInclusive<f64> = 3.988..=8.23;
        const OUTER_RADIUS_MM: f64 = 889.0;
        let (built, runs) = example();
        let project = &built.project;
        let owners = layup::zone_owners(project);
        let surfaces = Vec::new();
        let (run, cuts) = runs
            .iter()
            .zip(buckling::owner_cuts(runs, &surfaces))
            .find(|(_, o)| o.owner == "fuselage/forward")
            .unwrap();
        let owner = owners.iter().find(|o| o.key == cuts.owner).unwrap();
        let laminates = project.laminates.as_ref().unwrap();
        let stack = layup::stack(laminates, &owner.zones[0].stack).unwrap();
        let wall_mm: f64 = layup::stack_laminas(laminates, stack, &[], 0.0)
            .unwrap()
            .iter()
            .map(|(l, _)| l.thickness_mm)
            .sum();
        let radius = OUTER_RADIUS_MM - 0.5 * wall_mm;
        // the section takes the stress of a wall at its outer surface
        let tolerance = 1.1 * (OUTER_RADIUS_MM / radius - 1.0);
        assert!(tolerance < 0.015, "{tolerance}");
        let (mut checked, mut combined) = (0, 0);
        for cut in cuts.cuts.iter().filter(|c| CABIN_M.contains(&c.position_m)) {
            let solution = cut.runs[0].section.solution.as_ref().unwrap();
            // both ends of the 5 walls and the contour points between them
            let positions: Vec<(f64, f64)> = solution
                .segments
                .iter()
                .zip(&solution.segment_paths)
                .filter(|(s, _)| !s.connector)
                .flat_map(|(s, path)| {
                    std::iter::once((s.x1_cm, s.y1_cm))
                        .chain(path.points.iter().map(|p| (p.x_cm, p.y_cm)))
                        .chain([(s.x2_cm, s.y2_cm)])
                })
                .collect();
            assert!(positions.len() > 5 * 2);
            let state = pressurization::section_pressure(project, owner, cut).unwrap();
            let mut points = Vec::new();
            for_each_load(project, owner, cut, Some(&state), |p| points.push(p));
            // p r with p = 0.05 MPa
            let hoop = 0.05 * state.radius_mm;
            let alone: Vec<_> = points.iter().filter(|p| p.case.is_none()).collect();
            assert_eq!(alone.len(), 5);
            for p in alone {
                let expected = [0.5 * hoop, hoop, 0.0].map(|n| ONLY_FACTOR * n);
                for (n, e) in p.load.into_iter().zip(expected) {
                    assert!((n - e).abs() < ROUNDING_NOISE, "{p:?}");
                }
            }
            for (case, pair) in run.output.fuselage.load_cases.iter().enumerate() {
                let row = |basis: usize, number: usize| {
                    *cut.runs[basis]
                        .section
                        .load_case_loads
                        .iter()
                        .find(|r| r.load_case == number)
                        .unwrap()
                };
                let horizontal = row(0, pair.load_case_horizontal);
                let vertical = row(1, pair.load_case_vertical);
                let (m_v, m_h) = (vertical.bending_moment_n_m, horizontal.bending_moment_n_m);
                let (q_v, q_h) = (vertical.shear_force_n, horizontal.shear_force_n);
                let md = horizontal.torsion_moment_n_m;
                if [m_v, m_h, q_v, q_h, md].iter().all(|v| *v != 0.0) {
                    combined += 1;
                }
                let bending = 1000.0 / (PI * radius * radius);
                let (shear, torsion) = (1.0 / (PI * radius), 0.5 * bending);
                let scale_x = bending * m_v.hypot(m_h);
                let scale_xy = shear * q_v.hypot(q_h) + torsion * md.abs();
                // per point: both shear directions, each without and with
                // the pressure
                let states: Vec<_> = points.iter().filter(|p| p.case == Some(case)).collect();
                assert_eq!(states.len(), positions.len() * 4);
                for (end, &(x, y)) in states.chunks(4).zip(&positions) {
                    let (sin, cos) = y.atan2(x).sin_cos();
                    let n_x = bending * (m_h * cos - m_v * sin);
                    let n_xy = shear * (q_v * cos - q_h * sin) - torsion * md;
                    for (p, sign) in [(end[0], 1.0), (end[2], -1.0)] {
                        assert!(
                            (p.load[0] - n_x).abs() <= tolerance * scale_x,
                            "{n_x} {p:?}"
                        );
                        assert_eq!(p.load[1], 0.0);
                        assert!(
                            (p.load[2] - sign * n_xy).abs() <= tolerance * scale_xy,
                            "{n_xy} {p:?}"
                        );
                    }
                    for (plain, with) in [(end[0], end[1]), (end[2], end[3])] {
                        let added = [0, 1, 2].map(|k| with.load[k] - plain.load[k]);
                        for (n, e) in added.into_iter().zip([0.5 * hoop, hoop, 0.0]) {
                            assert!((n - e).abs() < ROUNDING_NOISE, "{added:?}");
                        }
                    }
                    checked += 1;
                }
            }
        }
        assert!(checked > 0 && combined > 0);
    }
}
