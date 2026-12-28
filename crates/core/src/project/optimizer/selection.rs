//! Selection of the design variables (`optimizer.inactive_variables`,
//! docs/OPTIMIZER.md, "Selection of the design variables"): the catalog of
//! every selectable design variable of a project with its id, and whether
//! it is active.
//!
//! Id grammar (`<zone>` = "<component>/<zone name>", the key of
//! `fixed_zones`; `<layer>` = 1-based layer number in the zone's input
//! stack; `<number>` = web number of the STEG list):
//!
//! ```text
//! <zone>/plies/<layer>            ply count of a ply group (count layer)
//! <zone>/taper/<layer>            tapered ply group (LIVT layer, lifting surfaces)
//! <zone>/core_thickness/<layer>   thickness of a core layer
//! <zone>/core_material/<layer>    material of a core layer
//! <zone>/topology                 ply groups added / removed in the zone
//! <zone>/construction             core dropped: solid laminate in place of the sandwich
//! <surface>/web/<number>          web position (wing, horizontal_tail, vertical_tail)
//! ```
//!
//! An inactive variable keeps its input value; its zone still counts in
//! the constraints and the mass. With the symmetry or balance rule a
//! variable shared by several layers is inactive when one of them is;
//! likewise a taper whose distribution several layers use.

use super::super::layup;
use super::super::model::*;

/// What a selectable design variable sizes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SelectionKind {
    Plies,
    Taper,
    CoreThickness,
    CoreMaterial,
    Topology,
    /// Solid laminate in place of the sandwich (zones with a core).
    Construction,
    Web,
}

impl SelectionKind {
    /// Id segment of the kind.
    pub fn segment(self) -> &'static str {
        match self {
            SelectionKind::Plies => "plies",
            SelectionKind::Taper => "taper",
            SelectionKind::CoreThickness => "core_thickness",
            SelectionKind::CoreMaterial => "core_material",
            SelectionKind::Topology => "topology",
            SelectionKind::Construction => "construction",
            SelectionKind::Web => "web",
        }
    }
}

/// One selectable design variable of a project.
#[derive(Clone, Debug, PartialEq)]
pub struct SelectionEntry {
    /// Id (grammar in the module documentation).
    pub id: String,
    /// Owner key ("wing", "wing/aileron", "fuselage/rear", ...).
    pub component: String,
    /// Zone name; for a web the zone of its shell (if any).
    pub zone: Option<String>,
    pub kind: SelectionKind,
    /// Layer number (1-based) or web number; none for the topology.
    pub number: Option<i64>,
    /// German description ("glass_fabric 45° (Lage 2)", "Hauptholm, Steg 1").
    pub label: String,
    /// Language-neutral detail: ply material and angle ("glass_fabric
    /// 45°", "carbon_ud 0° LIVT 1"), core material, web: zone or empty.
    pub detail: String,
    /// A web position of the main spar (first web of the surface).
    pub main_spar: bool,
    /// Why the variable cannot be active regardless of the selection
    /// (master switch off, hinge spar, a single core material; German).
    pub blocked: Option<String>,
    /// The zone is listed in `fixed_zones`.
    pub zone_fixed: bool,
    /// The id is listed in `inactive_variables`.
    pub deselected: bool,
}

impl SelectionEntry {
    /// The variable is active (not blocked, zone not fixed, not
    /// deselected).
    pub fn active(&self) -> bool {
        self.blocked.is_none() && !self.zone_fixed && !self.deselected
    }

    /// The position of a control-surface hinge spar (it defines the hinge
    /// axis: never a design variable, not a valid id of
    /// `inactive_variables`; the lay-up of its zone is selectable as any
    /// other zone).
    pub fn hinge_spar(&self) -> bool {
        self.kind == SelectionKind::Web && !is_lifting_surface(&self.component)
    }
}

/// Owner keys whose webs and tapers are design variables.
pub fn is_lifting_surface(key: &str) -> bool {
    matches!(key, "wing" | "horizontal_tail" | "vertical_tail")
}

/// Id of a layer variable of a zone ("wing/spar_cap/plies/2").
pub fn layer_id(zone_key: &str, kind: SelectionKind, layer: usize) -> String {
    format!("{zone_key}/{}/{layer}", kind.segment())
}

/// Id of the topology of a zone ("wing/box_skin/topology").
pub fn topology_id(zone_key: &str) -> String {
    format!("{zone_key}/{}", SelectionKind::Topology.segment())
}

/// Id of the construction of a zone ("wing/box_skin/construction").
pub fn construction_id(zone_key: &str) -> String {
    format!("{zone_key}/{}", SelectionKind::Construction.segment())
}

/// A zone kept as it is: listed in `fixed_zones` itself or by its component.
pub fn zone_fixed(settings: &OptimizerSettings, component: &str, zone: &str) -> bool {
    let key = format!("{component}/{zone}");
    let mut fixed = settings.fixed_zones.iter();
    fixed.any(|f| *f == key || f == component)
}

/// Id of a web position ("wing/web/1").
pub fn web_id(owner_key: &str, number: i64) -> String {
    format!("{owner_key}/{}/{number}", SelectionKind::Web.segment())
}

/// The id is listed in `inactive_variables`.
pub fn deselected(settings: &OptimizerSettings, id: &str) -> bool {
    settings.inactive_variables.iter().any(|i| i == id)
}

/// All selectable design variables of a project in a fixed order
/// (owners as `layup::zone_owners`; per owner its zones with their layers
/// and topology, then its webs). Control-surface hinge spars are listed
/// blocked.
pub fn catalog(project: &Project) -> Vec<SelectionEntry> {
    let settings = project.optimizer.clone().unwrap_or_default();
    let Some(laminates) = &project.laminates else {
        return Vec::new();
    };
    let usable = |c: &&CoreMaterial| !layup::core_lacks_strengths(c);
    let single_core = laminates.core_materials.iter().filter(usable).count() < 2;
    let mut list = Vec::new();
    for owner in layup::zone_owners(project) {
        if owner.zones.is_empty() {
            continue;
        }
        let lifting = is_lifting_surface(&owner.key);
        for zone in owner.zones {
            let Some(stack) = layup::stack(laminates, &zone.stack) else {
                continue;
            };
            let zone_key = format!("{}/{}", owner.key, zone.name);
            let zone_fixed = zone_fixed(&settings, &owner.key, &zone.name);
            let mut push = |kind: SelectionKind,
                            number: Option<i64>,
                            detail: String,
                            blocked: Option<String>| {
                let (id, label) = match (number, kind) {
                    (Some(n), _) => (
                        layer_id(&zone_key, kind, n as usize),
                        format!("{detail} (Lage {n})"),
                    ),
                    (None, SelectionKind::Construction) => (
                        construction_id(&zone_key),
                        "Volllaminat statt Sandwich prüfen".to_string(),
                    ),
                    (None, _) => (
                        topology_id(&zone_key),
                        "Lagengruppen hinzufügen/entfernen".to_string(),
                    ),
                };
                list.push(SelectionEntry {
                    deselected: deselected(&settings, &id),
                    id,
                    component: owner.key.clone(),
                    zone: Some(zone.name.clone()),
                    kind,
                    number,
                    label,
                    detail,
                    main_spar: false,
                    blocked,
                    zone_fixed,
                });
            };
            for (i, layer) in stack.layers.iter().enumerate() {
                let n = Some(i as i64 + 1);
                let kept = layer.fixed.then(|| "feste Lage (fixed)".to_string());
                match (&layer.ply, &layer.core) {
                    (Some(ply), _) => {
                        let angle = layer.angle_deg.unwrap_or(0.0);
                        if layer.count.is_some() {
                            push(
                                SelectionKind::Plies,
                                n,
                                format!("{ply} {angle}°"),
                                kept.clone(),
                            );
                        } else if let Some(d) = layer.thickness_distribution {
                            if lifting {
                                push(
                                    SelectionKind::Taper,
                                    n,
                                    format!("{ply} {angle}° LIVT {d}"),
                                    kept.clone()
                                        .or((!settings.taper)
                                            .then(|| "optimizer.taper = false".into())),
                                );
                            }
                        }
                    }
                    (None, Some(core)) => {
                        push(SelectionKind::CoreThickness, n, core.clone(), kept.clone());
                        let blocked = if kept.is_some() {
                            kept
                        } else if !settings.change_topology {
                            Some("optimizer.change_topology = false".into())
                        } else if single_core {
                            Some("nur ein Kernwerkstoff im Projekt".into())
                        } else {
                            None
                        };
                        push(SelectionKind::CoreMaterial, n, core.clone(), blocked);
                    }
                    _ => {}
                }
            }
            push(
                SelectionKind::Topology,
                None,
                String::new(),
                (!settings.change_topology).then(|| "optimizer.change_topology = false".into()),
            );
            let mut cores = stack.layers.iter().filter(|l| l.core.is_some());
            if let Some(core) = cores.next() {
                let blocked = if core.fixed {
                    Some("feste Lage (fixed)".to_string())
                } else {
                    (!settings.change_topology).then(|| "optimizer.change_topology = false".into())
                };
                push(SelectionKind::Construction, None, String::new(), blocked);
            }
        }
        let mut all = owner.webs();
        all.dedup_by_key(|w| w.0);
        for (k, &(number, shell)) in all.iter().enumerate() {
            let id = web_id(&owner.key, number);
            let zone = owner.zones.iter().find(|z| z.shell == shell);
            let zone_fixed = zone.is_some_and(|z| zone_fixed(&settings, &owner.key, &z.name));
            let (label, blocked) = if lifting {
                (
                    format!(
                        "{}, Steg {number}",
                        if k == 0 { "Hauptholm" } else { "Hilfssteg" }
                    ),
                    (!settings.move_webs).then(|| "optimizer.move_webs = false".to_string()),
                )
            } else {
                (
                    format!("Scharnierholm, Steg {number}"),
                    Some("Lage = Drehachse, nicht variabel".to_string()),
                )
            };
            list.push(SelectionEntry {
                deselected: deselected(&settings, &id),
                id,
                component: owner.key.clone(),
                zone: zone.map(|z| z.name.clone()),
                kind: SelectionKind::Web,
                number: Some(number),
                label,
                detail: zone.map_or_else(String::new, |z| z.name.clone()),
                main_spar: lifting && k == 0,
                blocked,
                zone_fixed,
            });
        }
    }
    list
}

/// Active and total selectable variables of a component (hinge spars not
/// counted).
pub fn component_counts(catalog: &[SelectionEntry], component: &str) -> (usize, usize) {
    let entries = catalog
        .iter()
        .filter(|e| e.component == component && !e.hinge_spar());
    let (mut active, mut total) = (0, 0);
    for e in entries {
        total += 1;
        active += usize::from(e.active());
    }
    (active, total)
}

/// Problems of `inactive_variables` (index, German message): unknown ids
/// and hinge spars.
pub fn check(project: &Project) -> Vec<(usize, String)> {
    let Some(settings) = &project.optimizer else {
        return Vec::new();
    };
    if settings.inactive_variables.is_empty() {
        return Vec::new();
    }
    let catalog = catalog(project);
    let mut problems = Vec::new();
    for (k, id) in settings.inactive_variables.iter().enumerate() {
        match catalog.iter().find(|e| &e.id == id) {
            None => problems.push((
                k,
                format!(
                    "unbekannte Entwurfsvariable \"{id}\" (Schreibweise: <Bauteil>/<Zone>/plies|taper|core_thickness|core_material/<Lage>, <Bauteil>/<Zone>/topology|construction, <Flügel/Leitwerk>/web/<Steg>; mulabit project optimize --list-variables)"
                ),
            )),
            Some(e) if e.hinge_spar() => problems.push((
                k,
                format!("\"{id}\" ist die Position eines Scharnierholms (= Drehachse) und nie Entwurfsvariable"),
            )),
            Some(_) => {}
        }
    }
    problems
}
