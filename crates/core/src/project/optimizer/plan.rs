//! The plan of an optimization: the design variables of every owner
//! (component, control surface, fuselage segment), the linear rows
//! (construction, manufacturing, taper, web spacing) and
//! the realization of a design in a project (stacks, webs, LIVT).

use super::super::environment;
use super::super::layup::{self, Construction};
use super::super::model::*;
use super::super::owner::owner_parts;
use super::geometry::{self, WebPlan};
use super::selection::{self, SelectionKind};
use super::{RULE_RATIO_NOISE, VIOLATION_NOISE};
use crate::input::json::{SpanValue, Step};
use crate::laminate;
use std::collections::HashMap;

/// Smallest ply count of a ply group that the optimizer may not remove
/// [plies]: groups of a stack without topology changes and tapered groups
/// (a LIVT layer of thickness 0 has no meaning in the section analysis).
/// With `change_topology` other groups may go to 0 (removed) as long as
/// every face keeps [`MIN_FACE_PLIES`].
pub const MIN_GROUP_PLIES: f64 = 1.0;

/// Rounding of a sum of ply counts [plies]: the thickness of a LIVT layer
/// divided by that of its ply is no whole number.
const GROUP_PLIES_NOISE: f64 = 1e-6;

/// Smallest number of plies of a sandwich face or of a solid laminate
/// [plies]: a sandwich cannot lose a face (it would not be a sandwich any
/// more) and a solid laminate cannot vanish.
pub const MIN_FACE_PLIES: f64 = 1.0;

/// Relaxed ply count below which a group is left out of the stack in the
/// continuous stage [plies]: a vanishing layer would give a zero-thickness
/// lamina in the section analysis. One hundredth of a ply is far below the
/// resolution of the design.
pub const MIN_RELAXED_PLIES: f64 = 0.01;

/// Ply angles of added ply groups [deg] (user decision: 0/±45/90 only).
pub const ALLOWED_ANGLES_DEG: [f64; 4] = [0.0, 45.0, -45.0, 90.0];

/// Relative difference of E1 and E2 below which a ply is a balanced
/// fabric [-]: then 0° and 90°, +45° and −45° give the same lamina and
/// only 0° and 45° are added. Material data noise only.
pub const SAME_MODULUS_RATIO: f64 = 1e-6;

#[derive(Clone, Debug)]
pub(super) enum VariableKind {
    Plies {
        ply_thickness_mm: f64,
        density_g_per_cm3: f64,
    },
    Core {
        density_kg_per_m3: f64,
        /// Adhesive on both sides [kg/m^2].
        adhesive_kg_per_m2: f64,
        /// The core may go (thickness 0): the zone becomes a solid laminate.
        removable: bool,
    },
    /// Index into `options` (project core materials by increasing density).
    CoreMaterial { options: Vec<String> },
    /// Ply count of tapered group `taper` at station `station`.
    Taper { taper: usize, station: usize },
    /// Position of web `web` [% chord].
    WebPosition { web: usize },
}

impl VariableKind {
    /// Varied in the continuous stage (all but the categorical core
    /// material).
    pub(super) fn continuous(&self) -> bool {
        !matches!(self, VariableKind::CoreMaterial { .. })
    }
}

#[derive(Clone, Debug)]
pub(super) struct Variable {
    /// Owner-local zone index; None for a web position.
    pub zone: Option<usize>,
    pub kind: VariableKind,
    /// Design-stack layer indices set to this value.
    pub layers: Vec<usize>,
    pub lower: f64,
    pub upper: f64,
    /// Grid step (1 ply, core step, web step, 1 core option).
    pub step: f64,
    pub initial: f64,
    /// Mass per unit (ply, mm, station ply) [kg]; set after the first
    /// evaluation; 0 for web positions and core materials.
    pub unit_mass_kg: f64,
    /// "glass_fabric 45° (Lage 2, 4)".
    pub label: String,
    /// An added ply group (initial count 0), only varied once admitted.
    pub candidate: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum RowKind {
    Manufacturing,
    /// Construction and geometry (faces, web spacing): reported as bounds.
    Bounds,
}

/// A core variable and whether the core is there; None: always.
type CoreCondition = Option<(usize, bool)>;

/// A linear row a . x >= b on the owner variables.
#[derive(Clone, Debug)]
pub(super) struct LinearRow {
    pub coefficients: Vec<f64>,
    pub rhs: f64,
    pub kind: RowKind,
    /// Zones whose governing this row explains.
    pub zones: Vec<usize>,
    /// German description.
    pub text: String,
    /// The row counts only with (true) or without (false) the core of this
    /// variable: a solid zone that may get a core has other faces with it.
    pub only: CoreCondition,
}

impl LinearRow {
    /// Does the row count for the design x ([`LinearRow::only`])?
    pub(super) fn applies(&self, x: &[f64]) -> bool {
        self.only.is_none_or(|(core, with)| (x[core] > 0.0) == with)
    }

    pub(super) fn violation(&self, x: &[f64]) -> f64 {
        if !self.applies(x) {
            return 0.0;
        }
        let value: f64 = self.coefficients.iter().zip(x).map(|(a, v)| a * v).sum();
        (self.rhs - value).max(0.0)
    }
}

/// The core a solid zone may get (`optimizer.core_allowed_zones`): a layer
/// of thickness 0 in the design stack until the search opens it. The fields
/// are indices of the owner's variables.
#[derive(Clone, Debug)]
pub(super) struct OptionalCore {
    pub thickness: usize,
    /// None with a single core material.
    pub material: Option<usize>,
    /// Ply group that becomes the inner face where the entered laminate has
    /// no ply left for it: the ply of the outer surface.
    pub inner_face: Option<usize>,
    /// The middle ply of an odd symmetric laminate; it goes with a core.
    pub middle: Option<usize>,
    /// Core material options: density [kg/m^3] and adhesive of both sides
    /// [kg/m^2].
    pub masses: Vec<(f64, f64)>,
}

#[derive(Clone, Debug)]
pub(super) struct ZonePlan {
    pub name: String,
    /// "<component>/<zone>" (fixed_zones, selection ids).
    pub key: String,
    pub label: Option<String>,
    pub shell: i64,
    /// Stack name in the project.
    pub stack: String,
    /// Stack name in the working project (zone-private copy).
    pub working_stack: String,
    pub base_stack: Stack,
    /// The stack with the candidate groups (count 0) inserted; the
    /// variables refer to its layers.
    pub design_stack: Stack,
    pub construction: Construction,
    pub fixed: bool,
    /// Ply groups may be added and removed (master switch
    /// `change_topology` and the zone's topology selected).
    pub topology: bool,
    /// Layer of the input stack (0-based) of every design-stack layer;
    /// None for a candidate group.
    pub base_layer: Vec<Option<usize>>,
    pub notes: Vec<String>,
    pub area_m2: f64,
    /// Plies (count layers) that are not variables, for the ply drop.
    pub fixed_plies: f64,
    /// Symmetry/balance rule cannot be met by ply counts.
    pub rule_unsatisfiable: bool,
    /// The core a switched-on solid zone may get.
    pub optional_core: Option<OptionalCore>,
}

/// A tapered ply group: one LIVT distribution of one zone as ply counts
/// at the computed stations.
#[derive(Clone, Debug)]
pub(super) struct TaperPlan {
    /// 0-based number of the distribution in the owner structure.
    pub distribution: usize,
    pub zone: usize,
    pub ply: String,
    pub ply_thickness_mm: f64,
    pub density_g_per_cm3: f64,
    /// Ply counts of the input distribution at the stations (fractional).
    pub initial_counts: Vec<f64>,
    /// Variable of station s: `first_variable + s`.
    pub first_variable: usize,
    /// Largest drop per station (setting and ramp room) [plies].
    pub max_drop: Vec<f64>,
}

/// A derived carry-through segment evaluated with its host owner.
#[derive(Clone, Debug)]
pub(super) struct Companion {
    /// Owner key of the segment ("fuselage/<name>"; buckling panels).
    pub key: String,
    /// Its deck name.
    pub deck: String,
}

/// The carry-through floor in a zone of the wing: the floor is the wing
/// box upper skin (stack turned by 90°, docs/PROJECT.md "Wing
/// carry-through"), so its section strength in the carry-through deck is
/// a constraint of that zone.
#[derive(Clone, Debug)]
pub(super) struct FloorLink {
    /// The carry-through deck.
    pub deck: String,
    /// The wing zone whose stack is the floor stack.
    pub zone: usize,
    /// Shells of the carry-through segment's own zones (every other
    /// loaded shell of the deck is the floor).
    pub segment_shells: Vec<i64>,
}

#[derive(Clone, Debug)]
pub(super) struct OwnerPlan {
    pub key: String,
    pub target: super::Target,
    pub range_m: (f64, f64),
    pub zones: Vec<ZonePlan>,
    pub variables: Vec<Variable>,
    pub rows: Vec<LinearRow>,
    /// Names of the stiffness targets of the component.
    pub targets: Vec<String>,
    /// Carry-through decks that take this owner's zones (evaluated with
    /// every design; their margins are constraints of the owner).
    pub companions: Vec<Companion>,
    /// The owner gets the frequency constraints (a deck of the stick
    /// model).
    pub frequencies: bool,
    /// The carry-through floor in one of the owner's zones (wing only).
    pub floor: Option<FloorLink>,
    pub distributions: Vec<Vec<SpanValue>>,
    pub webs: Vec<WebPlan>,
    pub tapers: Vec<TaperPlan>,
    /// Computed section stations [m] (taper stations, point stations).
    pub stations_m: Vec<f64>,
    /// Ramp length of one dropped ply per taper [m].
    pub ramp_per_ply_m: Vec<f64>,
    /// Governing environment of the initial design (index; 0 without
    /// environments): the one the continuous stage works with.
    pub environment: usize,
}

impl OwnerPlan {
    pub(super) fn row_violation(&self, x: &[f64]) -> f64 {
        self.rows.iter().map(|r| r.violation(x)).sum()
    }

    /// Zones that have tapered groups (their strength and buckling
    /// constraints are per station).
    pub(super) fn taper_zone(&self, zone: usize) -> bool {
        self.tapers.iter().any(|t| t.zone == zone)
    }

    /// Does an evaluation of this owner, whose own deck is `own`, need the deck
    /// named `deck`: its own one, a carry-through on its zones, the floor?
    pub(super) fn needs_deck(&self, own: &str, deck: &str) -> bool {
        deck == own
            || self.companions.iter().any(|c| c.deck == deck)
            || self.floor.as_ref().is_some_and(|f| f.deck == deck)
    }

    /// Index of a station position in `stations_m`.
    pub(super) fn station_index(&self, y_m: f64) -> Option<usize> {
        self.stations_m
            .iter()
            .position(|s| (s - y_m).abs() < crate::tolerance::DERIVED_POSITION_M)
    }
}

/// Union-find root.
fn root(parent: &mut [usize], i: usize) -> usize {
    let mut r = i;
    while parent[r] != r {
        r = parent[r];
    }
    parent[i] = r;
    r
}

fn union(parent: &mut [usize], a: usize, b: usize) {
    let (ra, rb) = (root(parent, a), root(parent, b));
    if ra != rb {
        parent[ra.max(rb)] = ra.min(rb);
    }
}

pub(super) fn same_angle(a: f64, b: f64) -> bool {
    (layup::normalize_angle(a) - layup::normalize_angle(b)).abs() < layup::SAME_ANGLE_DEG
}

/// Is a single ply of the material at the angle balanced by itself
/// (A16 = A26 = 0, e.g. a fabric with E1 = E2 at 45°, or 0°/90°)?
fn self_balanced(ply: &PlyMaterial, angle_deg: f64) -> bool {
    let abd = laminate::abd(&[layup::ply_lamina(ply, angle_deg, ply.ply_thickness_mm)]);
    abd.shear_extension_ratio() <= RULE_RATIO_NOISE
}

/// A balanced fabric: 0°/90° and ±45° give the same lamina.
fn balanced_fabric(ply: &PlyMaterial) -> bool {
    ply.form == PlyForm::Fabric
        && (ply.e1_mpa - ply.e2_mpa).abs() <= SAME_MODULUS_RATIO * ply.e1_mpa.abs()
}

/// Same lamina: same material and angle, for a balanced fabric also 0°
/// = 90° and +45° = −45°.
fn same_group(ply: &PlyMaterial, a: f64, b: f64) -> bool {
    if !balanced_fabric(ply) {
        return same_angle(a, b);
    }
    // fabric: |theta| with 90° folded onto 0°
    let canonical = |angle: f64| {
        let magnitude = layup::normalize_angle(angle).abs();
        if (magnitude - 90.0).abs() < layup::SAME_ANGLE_DEG {
            0.0
        } else {
            magnitude
        }
    };
    (canonical(a) - canonical(b)).abs() < layup::SAME_ANGLE_DEG
}

fn empty_layer(ply: &str, angle_deg: f64) -> StackLayer {
    StackLayer {
        ply: Some(ply.to_string()),
        angle_deg: Some(angle_deg),
        count: Some(0),
        thickness_distribution: None,
        core: None,
        thickness_mm: None,
        fixed: false,
        relaxed_count: None,
    }
}

/// The design stack of a zone: the base stack with the candidate groups
/// (every project ply material at the allowed angles not yet in a face,
/// count 0) inserted next to the core (sandwich: outer face before the
/// first core, inner face mirrored after the last core) or in the middle
/// of a solid laminate (with the symmetry rule mirrored). Where a face has
/// fixed layers on both of its sides they go between them. `middle`: the
/// middle ply before an optional core, not part of a face. Returns the stack
/// and the candidate layer indices.
fn design_stack(
    laminates: &Laminates,
    stack: &Stack,
    symmetric: bool,
    middle: Option<usize>,
) -> (Stack, Vec<usize>) {
    let present = |range: &std::ops::Range<usize>, ply: &PlyMaterial, angle: f64| {
        // nothing is added to a fixed layer: its group may come once more
        stack.layers[range.clone()].iter().any(|l| {
            !l.fixed
                && l.ply.as_deref() == Some(ply.name.as_str())
                && l.angle_deg.is_some_and(|a| same_group(ply, a, angle))
        })
    };
    let candidates_for = |range: &std::ops::Range<usize>| -> Vec<StackLayer> {
        let mut list = Vec::new();
        for ply in &laminates.ply_materials {
            let angles: &[f64] = if balanced_fabric(ply) {
                &ALLOWED_ANGLES_DEG[..2]
            } else {
                &ALLOWED_ANGLES_DEG
            };
            for &angle in angles {
                if !present(range, ply, angle) {
                    list.push(empty_layer(&ply.name, angle));
                }
            }
        }
        list
    };
    let mut layers = stack.layers.clone();
    let mut inserted: Vec<(usize, Vec<StackLayer>)> = Vec::new();
    let faces = layup::faces(stack);
    if faces.len() == 2 {
        let (outer, inner) = (&(0..middle.unwrap_or(faces[0].end)), &faces[1]);
        let mut outer_list = candidates_for(outer);
        let mut inner_list = candidates_for(inner);
        inner_list.reverse();
        if inner.is_empty() {
            // nothing entered covers them: the fabric at the surface
            let fabric = |l: &StackLayer| {
                let index = l
                    .ply
                    .as_deref()
                    .and_then(|p| layup::ply_index(laminates, p));
                index.is_some_and(|k| laminates.ply_materials[k].form == PlyForm::Fabric)
            };
            inner_list.sort_by_key(fabric);
            if outer.is_empty() {
                // a middle ply alone: the outer face is the mirror image
                outer_list = inner_list.iter().rev().cloned().collect();
            }
        }
        let fixed = |l: usize| stack.layers[l].fixed;
        // `at`: the layer of the face next to the core (none in an empty face)
        let covered = |face: &std::ops::Range<usize>, at: usize| {
            face.contains(&at) && fixed(at) && face.clone().filter(|&l| fixed(l)).count() > 1
        };
        let inner_at = inner.start + usize::from(covered(inner, inner.start));
        let outer_at = outer.end - usize::from(covered(outer, outer.end.saturating_sub(1)));
        inserted.push((inner_at, inner_list));
        inserted.push((outer_at, outer_list));
    } else {
        let middle = layers.len() / 2;
        let list = candidates_for(&faces[0]);
        if symmetric {
            let mut mirrored = list.clone();
            mirrored.reverse();
            let mut both = list;
            both.extend(mirrored);
            inserted.push((middle, both));
        } else {
            inserted.push((middle, list));
        }
    }
    // insert from the back so the indices stay valid
    inserted.sort_by_key(|entry| std::cmp::Reverse(entry.0));
    for (at, list) in inserted {
        layers.splice(at..at, list);
    }
    let candidates = layers
        .iter()
        .enumerate()
        .filter(|(_, l)| l.count == Some(0))
        .map(|(i, _)| i)
        .collect();
    (
        Stack {
            layers,
            ..stack.clone()
        },
        candidates,
    )
}

/// A solid stack with the layer of an optional core.
struct OpenedStack {
    stack: Stack,
    /// Layer of the input stack of every layer; None: the core.
    base_layer: Vec<Option<usize>>,
    core: usize,
    middle: Option<usize>,
}

/// Put a core of thickness 0 into the middle of a solid stack: half of the
/// plies outside of it (an odd one more), a ply group across the middle is
/// divided. The order of the plies and with it both surfaces stay as
/// entered. With the symmetry rule the middle ply of an odd laminate stands
/// alone. `plies`: plies of a layer (a LIVT layer: at its thickest).
/// None: the rules leave no place for a core.
fn opened_stack(
    laminates: &Laminates,
    base: &Stack,
    core: &str,
    rules: &ManufacturingRules,
    plies: impl Fn(&StackLayer) -> f64,
) -> Option<OpenedStack> {
    let part = |l: usize, count: u32| {
        let layer = StackLayer {
            count: Some(count),
            ..base.layers[l].clone()
        };
        (count > 0).then_some((layer, Some(l)))
    };
    // the layer across the middle and its plies outside, in and inside of it
    let n = base.layers.len();
    let mut cut: Option<(usize, [u32; 3])> = None;
    let mut before = 0;
    if rules.symmetric {
        before = n / 2;
        if n % 2 == 1 {
            let layer = &base.layers[before];
            let count = layer.count?;
            if count % 2 == 1 && layer.fixed {
                return None;
            }
            cut = Some((before, [count / 2, count % 2, count / 2]));
        }
    } else {
        let half = (base.layers.iter().map(&plies).sum::<f64>() / 2.0).ceil();
        let mut sum = 0.0;
        while before < n && sum + plies(&base.layers[before]) <= half + GROUP_PLIES_NOISE {
            sum += plies(&base.layers[before]);
            before += 1;
        }
        if let Some(layer) = base.layers.get(before) {
            // the balance rule pairs whole groups
            let alone = layer.ply.as_deref().is_some_and(|name| {
                layup::ply_index(laminates, name).is_some_and(|k| {
                    self_balanced(&laminates.ply_materials[k], layer.angle_deg.unwrap_or(0.0))
                })
            });
            match layer.count {
                Some(count) if !rules.balanced || alone => {
                    let outside = (half - sum).round() as u32;
                    if outside > 0 {
                        cut = Some((before, [outside, 0, count - outside]));
                    }
                }
                _ if before == 0 => before = 1,
                _ => {}
            }
        }
    }
    let whole = |l: usize| (base.layers[l].clone(), Some(l));
    let mut layers: Vec<(StackLayer, Option<usize>)> = (0..before).map(whole).collect();
    let mut middle = None;
    if let Some((l, [outside, centre, _])) = cut {
        layers.extend(part(l, outside));
        middle = part(l, centre).map(|entry| {
            layers.push(entry);
            layers.len() - 1
        });
    }
    let at = layers.len();
    let empty = StackLayer {
        ply: None,
        angle_deg: None,
        count: None,
        core: Some(core.to_string()),
        thickness_mm: Some(0.0),
        ..empty_layer("", 0.0)
    };
    layers.push((empty, None));
    if let Some((l, [_, _, inside])) = cut {
        layers.extend(part(l, inside));
    }
    layers.extend((before + usize::from(cut.is_some())..n).map(whole));
    let (layers, base_layer) = layers.into_iter().unzip();
    Some(OpenedStack {
        stack: Stack {
            layers,
            ..base.clone()
        },
        base_layer,
        core: at,
        middle,
    })
}

/// Core materials the optimizer may use, by increasing density.
fn core_options(laminates: &Laminates) -> Vec<&CoreMaterial> {
    let usable = |c: &&CoreMaterial| !layup::core_lacks_strengths(c);
    let mut options: Vec<_> = laminates.core_materials.iter().filter(usable).collect();
    options.sort_by(|a, b| {
        a.density_kg_per_m3
            .total_cmp(&b.density_kg_per_m3)
            .then(a.name.cmp(&b.name))
    });
    options
}

/// The design variables of one zone (ply groups, cores, core materials;
/// not the tapered groups); their `zone` is set by the caller.
#[allow(clippy::too_many_arguments)]
fn zone_variables(
    laminates: &Laminates,
    stack: &Stack,
    candidate_layers: &[usize],
    middle: Option<usize>,
    settings: &OptimizerSettings,
    topology: bool,
    notes: &mut Vec<String>,
    rule_unsatisfiable: &mut bool,
) -> Vec<Variable> {
    let layers = &stack.layers;
    let n = layers.len();
    let mut parent: Vec<usize> = (0..n).collect();
    // the layers of the symmetry rule: the middle ply is its own mirror
    let mirrored_layers: Vec<usize> = (0..n).filter(|i| Some(*i) != middle).collect();
    let mirror = |i: usize| {
        let place = mirrored_layers.iter().position(|&l| l == i);
        place.map_or(i, |p| mirrored_layers[mirrored_layers.len() - 1 - p])
    };
    // a layer mirrored to a fixed one stays as well
    let fixed: Vec<bool> = (0..n)
        .map(|i| layers[i].fixed || settings.rules.symmetric && layers[mirror(i)].fixed)
        .collect();
    let is_count = |l: &StackLayer| l.ply.is_some() && l.count.is_some();
    if settings.rules.symmetric {
        for &i in &mirrored_layers[..mirrored_layers.len() / 2] {
            let (a, b) = (&layers[i], &layers[mirror(i)]);
            let mirrored = match (&a.ply, &b.ply) {
                (Some(pa), Some(pb)) => {
                    pa == pb
                        && same_angle(a.angle_deg.unwrap_or(0.0), b.angle_deg.unwrap_or(0.0))
                        && a.thickness_distribution == b.thickness_distribution
                        && a.count.is_some() == b.count.is_some()
                }
                (None, None) => {
                    a.core == b.core
                        && same_angle(a.angle_deg.unwrap_or(0.0), b.angle_deg.unwrap_or(0.0))
                }
                _ => false,
            };
            if !mirrored {
                *rule_unsatisfiable = true;
                notes.push(format!(
                    "Symmetrieregel: Lage {} und Lage {} sind nicht spiegelbildlich; der Stapel kann über Lagenzahlen nicht symmetrisch werden",
                    i + 1,
                    mirror(i) + 1
                ));
            } else if is_count(a) || a.core.is_some() {
                union(&mut parent, i, mirror(i));
            }
        }
    }
    if settings.rules.balanced {
        let mut used = vec![false; n];
        for i in 0..n {
            let layer = &layers[i];
            let (Some(name), Some(angle)) = (&layer.ply, layer.angle_deg) else {
                continue;
            };
            let Some(ply) = layup::ply_index(laminates, name).map(|k| &laminates.ply_materials[k])
            else {
                continue;
            };
            if used[i] || self_balanced(ply, angle) {
                continue;
            }
            let theta = layup::normalize_angle(angle);
            if theta < 0.0 {
                continue;
            }
            let candidate = candidate_layers.contains(&i);
            let partner = (0..n).find(|&j| {
                !used[j]
                    && j != i
                    && candidate_layers.contains(&j) == candidate
                    && layers[j].ply.as_deref() == Some(name.as_str())
                    && layers[j].angle_deg.is_some_and(|a| same_angle(a, -theta))
                    && is_count(&layers[j]) == is_count(layer)
                    && layers[j].thickness_distribution == layer.thickness_distribution
            });
            match partner {
                Some(j) => {
                    used[i] = true;
                    used[j] = true;
                    if is_count(layer) {
                        union(&mut parent, i, j);
                    }
                }
                None if candidate => {}
                None => {
                    *rule_unsatisfiable = true;
                    notes.push(format!(
                        "Ausgleichsregel: Lage {} ({name} {theta}°) hat keine −{theta}°-Partnerlage; der Stapel kann über Lagenzahlen nicht ausgeglichen werden",
                        i + 1
                    ));
                }
            }
        }
        // the -theta layers without a +theta partner
        for (i, layer) in layers.iter().enumerate() {
            let (Some(name), Some(angle)) = (&layer.ply, layer.angle_deg) else {
                continue;
            };
            let Some(ply) = layup::ply_index(laminates, name).map(|k| &laminates.ply_materials[k])
            else {
                continue;
            };
            if !used[i]
                && !candidate_layers.contains(&i)
                && layup::normalize_angle(angle) < 0.0
                && !self_balanced(ply, angle)
            {
                *rule_unsatisfiable = true;
                notes.push(format!(
                    "Ausgleichsregel: Lage {} ({name} {angle}°) hat keine Partnerlage",
                    i + 1
                ));
            }
        }
    }
    let core_options: Vec<String> = core_options(laminates)
        .into_iter()
        .map(|c| c.name.clone())
        .collect();
    let group_lower = if topology { 0.0 } else { MIN_GROUP_PLIES };
    let mut variables: Vec<Variable> = Vec::new();
    let mut root_variable: HashMap<usize, Vec<usize>> = HashMap::new();
    for i in 0..n {
        let layer = &layers[i];
        if fixed[i] {
            continue;
        }
        let r = root(&mut parent, i);
        if let Some(list) = root_variable.get(&r) {
            for &v in list {
                let variable = &mut variables[v];
                variable.layers.push(i);
                if let VariableKind::CoreMaterial { .. } = variable.kind {
                    continue;
                }
                let value = layer
                    .count
                    .map(f64::from)
                    .or(layer.thickness_mm)
                    .unwrap_or(0.0);
                variable.initial = variable.initial.max(value);
            }
            continue;
        }
        let candidate = candidate_layers.contains(&i);
        let mut created = Vec::new();
        if let (Some(name), Some(count)) = (&layer.ply, layer.count) {
            let Some(ply) = layup::ply_index(laminates, name).map(|k| &laminates.ply_materials[k])
            else {
                continue;
            };
            let initial = f64::from(count);
            created.push(Variable {
                zone: None,
                kind: VariableKind::Plies {
                    ply_thickness_mm: ply.ply_thickness_mm,
                    density_g_per_cm3: ply.density_g_per_cm3,
                },
                layers: vec![i],
                lower: group_lower.min(initial),
                upper: if Some(i) == middle {
                    initial
                } else {
                    f64::from(settings.max_plies_per_group).max(initial)
                },
                step: 1.0,
                initial,
                unit_mass_kg: 0.0,
                label: format!(
                    "{name} {}°{}",
                    layer.angle_deg.unwrap_or(0.0),
                    if candidate { " (neu)" } else { "" }
                ),
                candidate,
            });
        } else if let (Some(name), Some(thickness)) = (&layer.core, layer.thickness_mm) {
            let Some(core) =
                layup::core_index(laminates, name).map(|k| &laminates.core_materials[k])
            else {
                continue;
            };
            // the optional core of a solid zone is not there yet
            let there = thickness > 0.0;
            created.push(Variable {
                zone: None,
                kind: VariableKind::Core {
                    density_kg_per_m3: core.density_kg_per_m3,
                    adhesive_kg_per_m2: layup::adhesive_areal_mass(core),
                    removable: topology,
                },
                layers: vec![i],
                lower: if there {
                    settings.core_thickness_min_mm.min(thickness)
                } else {
                    settings.core_thickness_min_mm
                },
                upper: settings.core_thickness_max_mm.max(thickness),
                step: settings.core_thickness_step_mm,
                initial: thickness,
                unit_mass_kg: 0.0,
                label: if there {
                    format!("{name} (Kern)")
                } else {
                    "Kern (neu)".into()
                },
                candidate: false,
            });
            if settings.change_topology && core_options.len() > 1 {
                let index = core_options.iter().position(|c| c == name).unwrap_or(0) as f64;
                created.push(Variable {
                    zone: None,
                    kind: VariableKind::CoreMaterial {
                        options: core_options.clone(),
                    },
                    layers: vec![i],
                    lower: 0.0,
                    upper: (core_options.len() - 1) as f64,
                    step: 1.0,
                    initial: index,
                    unit_mass_kg: 0.0,
                    label: "Kernwerkstoff".into(),
                    candidate: false,
                });
            }
        } else {
            continue;
        }
        let first = variables.len();
        root_variable.insert(r, (first..first + created.len()).collect());
        variables.extend(created);
    }
    for v in &mut variables {
        if v.layers.len() > 1 {
            let list: Vec<String> = v.layers.iter().map(|l| (l + 1).to_string()).collect();
            v.label = format!("{} (Lagen {})", v.label, list.join(", "));
        } else {
            v.label = format!("{} (Lage {})", v.label, v.layers[0] + 1);
        }
    }
    variables
}

/// Layer of the design stack that becomes the inner face where the entered
/// laminate has no ply left for it: the added group of the ply at the outer
/// surface. Outer None: there is no such group and no core is possible;
/// inner None: the inner face has entered plies.
fn inner_face_layer(
    laminates: &Laminates,
    opened: &OpenedStack,
    design: &Stack,
    candidates: &[usize],
) -> Option<Option<usize>> {
    if opened.core + 1 < opened.stack.layers.len() {
        return Some(None);
    }
    let core = design.layers.iter().position(|l| l.core.is_some())?;
    let mut outer = design.layers[0..core].iter();
    let entered = outer.find(|l| l.count != Some(0))?;
    let ply = &laminates.ply_materials[layup::ply_index(laminates, entered.ply.as_deref()?)?];
    let angle = entered.angle_deg.unwrap_or(0.0);
    let same = |l: &usize| {
        let layer = &design.layers[*l];
        *l > core
            && layer.ply == entered.ply
            && layer.angle_deg.is_some_and(|a| same_group(ply, a, angle))
    };
    candidates.iter().copied().find(same).map(Some)
}

/// The optional core of a zone from its variables (`first`: number of the
/// first one in the owner; `inner_face`: layer of [`inner_face_layer`]).
fn optional_core(
    laminates: &Laminates,
    middle: Option<usize>,
    design: &Stack,
    inner_face: Option<usize>,
    variables: &[Variable],
    first: usize,
) -> Option<OptionalCore> {
    let core = design.layers.iter().position(|l| l.core.is_some())?;
    let of_layer = |layer: usize, material: bool| {
        let found = variables.iter().position(|v| {
            v.layers.contains(&layer)
                && matches!(v.kind, VariableKind::CoreMaterial { .. }) == material
        });
        found.map(|i| first + i)
    };
    let options = core_options(laminates).into_iter();
    Some(OptionalCore {
        thickness: of_layer(core, false)?,
        material: of_layer(core, true),
        inner_face: inner_face.and_then(|l| of_layer(l, false)),
        middle: middle.and_then(|l| of_layer(l, false)),
        masses: options
            .map(|c| (c.density_kg_per_m3, layup::adhesive_areal_mass(c)))
            .collect(),
    })
}

/// Input-stack layer of every design-stack layer (None: candidate group).
fn base_layers(design: &Stack, candidates: &[usize]) -> Vec<Option<usize>> {
    let mut next = 0;
    (0..design.layers.len())
        .map(|l| {
            if candidates.contains(&l) {
                None
            } else {
                next += 1;
                Some(next - 1)
            }
        })
        .collect()
}

/// A zone variable deselected in `optimizer.inactive_variables` (one of
/// its input layers is; a shared variable of the symmetry or balance rule
/// is inactive as a whole).
fn variable_deselected(
    settings: &OptimizerSettings,
    zone_key: &str,
    variable: &Variable,
    base_layer: &[Option<usize>],
) -> bool {
    let kind = match variable.kind {
        VariableKind::Plies { .. } => SelectionKind::Plies,
        VariableKind::Core { .. } => SelectionKind::CoreThickness,
        VariableKind::CoreMaterial { .. } => SelectionKind::CoreMaterial,
        VariableKind::Taper { .. } | VariableKind::WebPosition { .. } => return false,
    };
    variable.layers.iter().any(|&l| {
        base_layer[l].is_some_and(|b| {
            selection::deselected(settings, &selection::layer_id(zone_key, kind, b + 1))
        })
    })
}

/// Zone-private stack name in the working project.
fn working_stack_name(owner: &str, zone: &str) -> String {
    format!("{owner}/{zone}#optimizer")
}

/// The structure range of a derived fuselage segment owner key and
/// whether the segment is the wing carry-through.
pub(in crate::project) fn derived_range(project: &Project, key: &str) -> Option<(usize, bool)> {
    use crate::project::model::CantileverEnd;
    let name = key.strip_prefix("fuselage/")?;
    let segment = project
        .components
        .fuselage
        .as_ref()?
        .segments
        .iter()
        .find(|s| s.name == name)?;
    let derived = segment.derived.as_ref()?;
    Some((derived.range, derived.end == CantileverEnd::CarryThrough))
}

/// The derived wing carry-through segment takes the zones and stacks of
/// the structure range its forward frame lies in. It is no owner of its
/// own: the owner of that range (the forward cantilever segment) also
/// evaluates the carry-through deck, so its margins are constraints of
/// the same design. Returns (host key, carry-through key).
fn carry_through_hosts(
    project: &Project,
    owners: &[layup::ZoneOwner<'_>],
) -> Vec<(String, String)> {
    let mut hosts = Vec::new();
    for owner in owners {
        let Some((range, true)) = derived_range(project, &owner.key) else {
            continue;
        };
        let host = owners.iter().find(|o| {
            !o.zones.is_empty() && derived_range(project, &o.key) == Some((range, false))
        });
        if let Some(host) = host {
            hosts.push((host.key.clone(), owner.key.clone()));
        }
    }
    hosts
}

/// The zone list of an owner key.
pub(in crate::project) fn owner_zones_mut<'a>(
    project: &'a mut Project,
    key: &str,
) -> Option<&'a mut Vec<LayupZone>> {
    owner_parts(project, key).map(|p| p.zones)
}

/// Plans of all owners with zones; the working project gets a private
/// stack per zone. Tapers are planned after the first evaluation
/// ([`plan_tapers`]), when the stations are known.
pub(super) fn plan(
    project: &Project,
    derived: &super::super::derive::Derived,
    settings: &OptimizerSettings,
) -> (Vec<OwnerPlan>, Project) {
    let mut working = project.clone();
    let Some(laminates) = &project.laminates else {
        return (Vec::new(), working);
    };
    let mut owners = Vec::new();
    let all_owners = layup::zone_owners(project);
    let hosts = carry_through_hosts(project, &all_owners);
    // every carry-through segment, with zones of its own or of its host
    let carry_throughs: Vec<String> = all_owners
        .iter()
        .filter(|o| matches!(derived_range(project, &o.key), Some((_, true))))
        .map(|o| o.key.clone())
        .collect();
    let shells_of: Vec<(String, Vec<i64>)> = all_owners
        .iter()
        .map(|o| (o.key.clone(), o.zones.iter().map(|z| z.shell).collect()))
        .collect();
    for owner in all_owners {
        if owner.zones.is_empty() || hosts.iter().any(|(_, c)| *c == owner.key) {
            continue;
        }
        let Some((target, mut range_m)) = super::owner_target(project, derived, &owner.key) else {
            continue;
        };
        // carry-through decks evaluated with this owner's design
        let mut companions = Vec::new();
        for (_, key) in hosts.iter().filter(|(h, _)| *h == owner.key) {
            if let Some((super::Target::Deck(deck), range)) =
                super::owner_target(project, derived, key)
            {
                range_m = (range_m.0.min(range.0), range_m.1.max(range.1));
                companions.push(Companion {
                    key: key.clone(),
                    deck,
                });
            }
        }
        let distributions: Vec<Vec<SpanValue>> = layup::linear_distributions(owner.structure)
            .into_iter()
            .map(<[SpanValue]>::to_vec)
            .collect();
        let mut zones = Vec::new();
        let mut variables = Vec::new();
        let mut fixed_shells = Vec::new();
        for zone in owner.zones {
            let Some(stack) = layup::stack(laminates, &zone.stack) else {
                continue;
            };
            let key = format!("{}/{}", owner.key, zone.name);
            let fixed = selection::zone_fixed(settings, &owner.key, &zone.name);
            let topology = settings.change_topology
                && !selection::deselected(settings, &selection::topology_id(&key));
            let mut notes = Vec::new();
            let mut unsatisfiable = false;
            let zone_index = zones.len();
            // only materials with the data sets the zone needs
            let available = environment::available_laminates(project, &owner.key, &zone.name);
            let available = available.as_ref().unwrap_or(laminates);
            // the carry-through segment has the same zones
            let listed = companions
                .iter()
                .map(|c| format!("{}/{}", c.key, zone.name))
                .chain([key.clone()])
                .any(|k| settings.core_allowed_zones.contains(&k));
            let wanted =
                listed && !fixed && layup::construction(stack) == Construction::SolidLaminate;
            let mut opened = None;
            if wanted && !topology {
                notes.push("kein Kern möglich: Änderung der Lagengruppen ausgeschaltet (change_topology, topology)".into());
            } else if wanted {
                let material = |name: &str| {
                    let index = layup::ply_index(available, name)?;
                    Some(available.ply_materials[index].ply_thickness_mm)
                };
                let plies = |layer: &StackLayer| {
                    let table = layer
                        .thickness_distribution
                        .and_then(|d| distributions.get(usize::try_from(d).ok()?.checked_sub(1)?));
                    let largest = table.map(|t| t.iter().map(|p| p.value).fold(0.0, f64::max));
                    let ply_mm = layer.ply.as_deref().and_then(material);
                    match (layer.count, largest, ply_mm) {
                        (Some(count), _, _) => f64::from(count),
                        (None, Some(thickness), Some(ply_mm)) => thickness / ply_mm,
                        _ => 0.0,
                    }
                };
                let cores = core_options(available);
                opened = cores
                    .first()
                    .and_then(|c| opened_stack(available, stack, &c.name, &settings.rules, plies));
                notes.extend(opened.is_none().then(|| {
                    if cores.is_empty() {
                        "kein Kern möglich: kein verwendbarer Kernwerkstoff im Projekt".into()
                    } else {
                        "kein Kern möglich: die mittlere Lage steht fest oder ist verjüngt (Symmetrieregel)".into()
                    }
                }));
            }
            let with_groups = |opened: Option<&OpenedStack>| {
                let base = opened.map_or(stack, |o| &o.stack);
                let middle = opened.and_then(|o| o.middle);
                design_stack(available, base, settings.rules.symmetric, middle)
            };
            let (mut design, mut candidates) = if !fixed && topology {
                with_groups(opened.as_ref())
            } else {
                (stack.clone(), Vec::new())
            };
            let mut inner_face = None;
            if let Some(o) = &opened {
                match inner_face_layer(available, o, &design, &candidates) {
                    Some(layer) => inner_face = layer,
                    None => {
                        // planned like a zone that is not listed
                        notes.push(
                            "kein Kern möglich: keine Lage für die innere Deckschicht".into(),
                        );
                        opened = None;
                        (design, candidates) = with_groups(None);
                    }
                }
            }
            let middle = opened.as_ref().and_then(|o| o.middle);
            let mut base_layer = base_layers(&design, &candidates);
            if let Some(opened) = &opened {
                for layer in &mut base_layer {
                    *layer = layer.and_then(|l| opened.base_layer[l]);
                }
            }
            let core_layer = design.layers.iter().position(|l| l.core.is_some());
            let middle = middle.and(core_layer).map(|c| c - 1);
            let mut core = None;
            if !fixed {
                let mut list = zone_variables(
                    available,
                    &design,
                    &candidates,
                    middle,
                    settings,
                    topology,
                    &mut notes,
                    &mut unsatisfiable,
                );
                list.retain(|v| !variable_deselected(settings, &key, v, &base_layer));
                let sandwich = selection::deselected(settings, &selection::construction_id(&key));
                for v in &mut list {
                    v.zone = Some(zone_index);
                    if let VariableKind::Core { removable, .. } = &mut v.kind {
                        *removable &= !sandwich;
                    }
                }
                let first = variables.len();
                if opened.is_some() {
                    core = optional_core(available, middle, &design, inner_face, &list, first);
                }
                variables.extend(list);
            } else {
                fixed_shells.push(zone.shell);
                notes.push("vom Optimierer ausgenommen (optimizer.fixed_zones)".into());
            }
            zones.push(ZonePlan {
                key,
                name: zone.name.clone(),
                label: zone.label.clone(),
                shell: zone.shell,
                stack: zone.stack.clone(),
                working_stack: working_stack_name(&owner.key, &zone.name),
                base_stack: stack.clone(),
                construction: layup::construction(stack),
                design_stack: design,
                fixed,
                topology,
                base_layer,
                notes,
                area_m2: 0.0,
                fixed_plies: 0.0,
                rule_unsatisfiable: unsatisfiable,
                optional_core: core,
            });
        }
        let zoned_shells: Vec<i64> = zones.iter().map(|z| z.shell).collect();
        let webs = match target {
            super::Target::Deck(_) => geometry::plan_webs(
                project,
                &owner.key,
                owner.structure,
                owner.box_layout,
                settings,
                &fixed_shells,
                &zoned_shells,
            ),
            super::Target::Surface(..) => Vec::new(),
        };
        for (w, web) in webs.iter().enumerate() {
            let zone = zones.iter().position(|z| z.shell == web.shell);
            variables.push(Variable {
                zone: None,
                kind: VariableKind::WebPosition { web: w },
                layers: Vec::new(),
                lower: web.lower_pct,
                upper: web.upper_pct,
                step: settings.web_position_step_pct,
                initial: web.initial_pct,
                unit_mass_kg: 0.0,
                label: format!(
                    "{} {} (Position, % Tiefe)",
                    if web.main { "Hauptholm" } else { "Hilfssteg" },
                    zone.map_or_else(|| format!("Steg {}", web.number), |z| zones[z].name.clone())
                ),
                candidate: false,
            });
        }
        let frequencies =
            settings.frequency_limits.is_some() && matches!(target, super::Target::Deck(_));
        owners.push(OwnerPlan {
            key: owner.key.clone(),
            target: target.clone(),
            range_m,
            zones,
            variables,
            rows: Vec::new(),
            targets: match &target {
                super::Target::Deck(name) => project
                    .stiffness_targets
                    .iter()
                    .filter(|t| {
                        &t.component == name || companions.iter().any(|c| c.deck == t.component)
                    })
                    .map(|t| t.name.clone())
                    .collect(),
                super::Target::Surface(..) => Vec::new(),
            },
            companions,
            frequencies,
            floor: None,
            distributions,
            webs,
            tapers: Vec::new(),
            stations_m: Vec::new(),
            ramp_per_ply_m: Vec::new(),
            environment: 0,
        });
    }
    // private stacks of the zones in the working project
    let working_laminates = working.laminates.as_mut().expect("laminates present");
    for owner in &owners {
        for zone in &owner.zones {
            let mut stack = zone.base_stack.clone();
            stack.name = zone.working_stack.clone();
            working_laminates.stacks.push(stack);
        }
    }
    // a floor stack named in the input follows the wing zone that uses it
    if let Some(wing) = owners.iter().find(|o| o.key == "wing") {
        let names = wing.zones.iter().map(|z| (&z.stack, &z.working_stack));
        redirect_floor(&mut working, names);
    }
    for owner in &owners {
        if let Some(zones) = owner_zones_mut(&mut working, &owner.key) {
            for zone in zones.iter_mut() {
                zone.stack = working_stack_name(&owner.key, &zone.name);
            }
        }
    }
    // derived fuselage segments follow their structure range
    let _ = crate::project::fuselage_segments::resolve(&mut working);
    // the carry-through floor: a zone of the wing (its stack in the
    // working project is the zone's private stack)
    let floor_stack = crate::project::carry_through::floor_stack(&working.components.wing);
    for key in &carry_throughs {
        let Some((super::Target::Deck(deck), _)) = super::owner_target(project, derived, key)
        else {
            continue;
        };
        let segment_shells: Vec<i64> = shells_of
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, shells)| shells.clone())
            .unwrap_or_default();
        if let Some(wing) = owners.iter_mut().find(|o| o.key == "wing") {
            if let Some(zone) = wing
                .zones
                .iter()
                .position(|z| Some(&z.working_stack) == floor_stack.as_ref())
            {
                wing.floor = Some(FloorLink {
                    deck,
                    zone,
                    segment_shells,
                });
            }
        }
    }
    (owners, working)
}

/// The explicit carry-through floor stack (`carry_through.floor_stack`) is
/// the stack of a wing zone: give it the new name of that stack. `names`:
/// old and new stack name per wing zone; the first zone with the stack
/// counts. Without this the floor would keep the lay-up of the input while
/// the zone changes.
pub(super) fn redirect_floor<'a>(
    project: &mut Project,
    names: impl IntoIterator<Item = (&'a String, &'a String)>,
) {
    let floor = project
        .components
        .wing
        .carry_through
        .as_mut()
        .and_then(|c| c.floor_stack.as_mut());
    if let Some(floor) = floor {
        if let Some((_, new)) = names.into_iter().find(|(old, _)| *old == floor) {
            *floor = new.clone();
        }
    }
}

/// The tapered ply groups of an owner once its stations are known: every
/// LIVT distribution used only by layers of one free zone with one ply
/// material (and by no explicit shell) becomes one ply-count variable per
/// computed station (lifting surfaces only).
pub(super) fn plan_tapers(
    owner: &mut OwnerPlan,
    laminates: &Laminates,
    structure: &[Step],
    settings: &OptimizerSettings,
    stations_m: Vec<f64>,
) {
    owner.stations_m = stations_m;
    let lifting = selection::is_lifting_surface(&owner.key);
    if !settings.taper || !lifting || owner.stations_m.is_empty() {
        return;
    }
    let explicit: Vec<i64> = structure
        .iter()
        .filter_map(|s| match s {
            Step::Shell(shell) => {
                Some(shell.layers.iter().filter_map(|l| l.thickness_distribution))
            }
            _ => None,
        })
        .flatten()
        .collect();
    for d in 0..owner.distributions.len() {
        let number = d as i64 + 1;
        let users: Vec<(usize, usize)> = owner
            .zones
            .iter()
            .enumerate()
            .flat_map(|(z, zone)| {
                zone.design_stack
                    .layers
                    .iter()
                    .enumerate()
                    .filter(move |(_, l)| l.thickness_distribution == Some(number))
                    .map(move |(l, _)| (z, l))
            })
            .collect();
        let Some(&(zone, _)) = users.first() else {
            continue;
        };
        let note = |owner: &mut OwnerPlan, text: String| owner.zones[zone].notes.push(text);
        if owner.zones[zone].fixed {
            continue;
        }
        let deselected = users.iter().any(|(z, l)| {
            let zone = &owner.zones[*z];
            zone.base_layer[*l].is_some_and(|b| {
                selection::deselected(
                    settings,
                    &selection::layer_id(&zone.key, SelectionKind::Taper, b + 1),
                )
            })
        });
        let kept = |&(z, l): &(usize, usize)| owner.zones[z].design_stack.layers[l].fixed;
        if deselected || users.iter().any(kept) {
            continue;
        }
        if users.iter().any(|(z, _)| *z != zone) || explicit.contains(&number) {
            note(
                owner,
                format!("LIVT {number} wird von mehreren Zonen oder einer Schale ohne Zone benutzt; die Verteilung bleibt wie eingegeben"),
            );
            continue;
        }
        let stack = &owner.zones[zone].design_stack;
        let plies: Vec<&str> = users
            .iter()
            .filter_map(|(_, l)| stack.layers[*l].ply.as_deref())
            .collect();
        let Some(ply_name) = plies.first().copied() else {
            continue;
        };
        if plies.iter().any(|p| *p != ply_name) {
            note(
                owner,
                format!("LIVT {number} wird von Lagen verschiedener Werkstoffe benutzt; die Verteilung bleibt wie eingegeben"),
            );
            continue;
        }
        let Some(ply) = layup::ply_index(laminates, ply_name).map(|k| &laminates.ply_materials[k])
        else {
            continue;
        };
        let t = ply.ply_thickness_mm;
        let initial_counts: Vec<f64> = owner
            .stations_m
            .iter()
            .map(|y| layup::distribution_value(&owner.distributions[d], *y).unwrap_or(0.0) / t)
            .collect();
        let largest = initial_counts.iter().copied().fold(0.0, f64::max);
        let upper = f64::from(settings.max_plies_per_group).max(largest.ceil());
        let ramp_per_ply_m = settings.ply_drop_spacing_plies * t
            / (crate::consts::MM_PER_CM * crate::consts::CM_PER_M);
        let max_drop: Vec<f64> = (0..owner.stations_m.len())
            .map(|s| {
                let room = if s == 0 {
                    f64::INFINITY
                } else {
                    ((owner.stations_m[s] - owner.stations_m[s - 1]) / ramp_per_ply_m).floor()
                };
                f64::from(settings.max_plies_dropped_per_station).min(room)
            })
            .collect();
        let taper = owner.tapers.len();
        let first_variable = owner.variables.len();
        for (s, &y) in owner.stations_m.clone().iter().enumerate() {
            owner.variables.push(Variable {
                zone: Some(zone),
                kind: VariableKind::Taper { taper, station: s },
                layers: users.iter().map(|(_, l)| *l).collect(),
                lower: MIN_GROUP_PLIES.min(initial_counts[s]),
                upper,
                step: 1.0,
                initial: initial_counts[s],
                unit_mass_kg: 0.0,
                label: format!("{ply_name} {}° LIVT {number} bei y = {y:.3} m", {
                    stack.layers[users[0].1].angle_deg.unwrap_or(0.0)
                }),
                candidate: false,
            });
        }
        owner.ramp_per_ply_m.push(ramp_per_ply_m);
        owner.tapers.push(TaperPlan {
            distribution: d,
            zone,
            ply: ply_name.to_string(),
            ply_thickness_mm: t,
            density_g_per_cm3: ply.density_g_per_cm3,
            initial_counts,
            first_variable,
            max_drop,
        });
    }
}

/// The realized stack of zone `z` for the design x: counts, core
/// thicknesses and core materials set, removed groups (count 0) left out.
pub(super) fn realized_stack(
    owner: &OwnerPlan,
    z: usize,
    x: &[f64],
    relaxed: bool,
    name: &str,
) -> Stack {
    let zone = &owner.zones[z];
    let mut stack = zone.design_stack.clone();
    stack.name = name.to_string();
    let mut keep = vec![true; stack.layers.len()];
    for (v, value) in owner.variables.iter().zip(x) {
        if v.zone != Some(z) {
            continue;
        }
        for &l in &v.layers {
            let layer = &mut stack.layers[l];
            match &v.kind {
                VariableKind::Plies { .. } => {
                    if relaxed {
                        if *value < MIN_RELAXED_PLIES {
                            keep[l] = false;
                        } else {
                            layer.relaxed_count = Some(*value);
                        }
                    } else {
                        let count = value.round().max(0.0) as u32;
                        layer.relaxed_count = None;
                        layer.count = Some(count);
                        keep[l] = count > 0;
                    }
                }
                VariableKind::Core { .. } => {
                    layer.thickness_mm = Some(*value);
                    keep[l] = *value > 0.0;
                }
                VariableKind::CoreMaterial { options } => {
                    let index = (value.round().max(0.0) as usize).min(options.len() - 1);
                    layer.core = Some(options[index].clone());
                }
                VariableKind::Taper { .. } | VariableKind::WebPosition { .. } => {}
            }
        }
    }
    // candidate layers without a variable (fixed zones have none) and
    // zero counts
    for (l, layer) in stack.layers.iter().enumerate() {
        let empty = layer.count == Some(0) && layer.relaxed_count.is_none();
        if empty || layer.core.is_some() && layer.thickness_mm == Some(0.0) {
            keep[l] = false;
        }
    }
    let mut kept = keep.iter();
    let mut layers: Vec<(StackLayer, Option<usize>)> = std::mem::take(&mut stack.layers)
        .into_iter()
        .zip(zone.base_layer.iter().copied())
        .filter(|_| *kept.next().expect("one entry per layer"))
        .collect();
    if !relaxed {
        // without a core the parts of a divided group are one again
        layers.dedup_by(|(part, a), (group, b)| match (part.count, group.count) {
            (Some(count), Some(sum)) if a.is_some() && a == b => {
                group.count = Some(sum + count);
                true
            }
            _ => false,
        });
    }
    stack.layers = layers.into_iter().map(|(layer, _)| layer).collect();
    stack
}

/// Set the webs and the tapered distributions of the design x into the
/// owner's structure in `project` (the structure of the input). A taper at
/// its input counts keeps the input distribution.
pub(super) fn apply_structure(owner: &OwnerPlan, project: &mut Project, x: &[f64]) {
    for (v, value) in owner.variables.iter().zip(x) {
        if let VariableKind::WebPosition { web } = v.kind {
            if (value - v.initial).abs() > VIOLATION_NOISE {
                geometry::set_web_position(project, &owner.key, &owner.webs[web], *value);
            }
        }
    }
    let Some(structure) = geometry::owner_structure_mut(project, &owner.key) else {
        return;
    };
    for (t, taper) in owner.tapers.iter().enumerate() {
        let n = owner.stations_m.len();
        let counts = &x[taper.first_variable..taper.first_variable + n];
        if counts
            .iter()
            .zip(&taper.initial_counts)
            .all(|(a, b)| (a - b).abs() <= VIOLATION_NOISE)
        {
            continue;
        }
        let points = geometry::taper_points(
            &owner.stations_m,
            counts,
            taper.ply_thickness_mm,
            owner.ramp_per_ply_m[t],
            owner.range_m,
        );
        geometry::set_distribution(structure, taper.distribution, points);
    }
}

/// Construction, manufacturing, taper and web rows of an
/// owner; fills the zones' fixed plies.
pub(super) fn build_rows(
    owner: &mut OwnerPlan,
    laminates: &Laminates,
    settings: &OptimizerSettings,
    adjacent: &[(usize, usize)],
) {
    let n = owner.variables.len();
    let distributions: Vec<&[SpanValue]> = owner.distributions.iter().map(Vec::as_slice).collect();
    let stations = owner.stations_m.len();
    let mut rows = Vec::new();
    let mut total_plies: Vec<(Vec<f64>, f64)> = Vec::new();
    for (z, zone) in owner.zones.iter_mut().enumerate() {
        let stack = &zone.design_stack;
        let variables = &owner.variables;
        let variable_of = |layer: usize| {
            variables.iter().position(|v| {
                v.zone == Some(z)
                    && v.layers.contains(&layer)
                    && matches!(
                        v.kind,
                        VariableKind::Plies { .. } | VariableKind::Core { .. }
                    )
            })
        };
        // total plies of the zone (ply drop)
        let mut coefficients = vec![0.0; n];
        let mut fixed_plies = 0.0;
        for (l, layer) in stack.layers.iter().enumerate() {
            if layer.ply.is_none() {
                continue;
            }
            match (variable_of(l), layer.count) {
                (Some(v), _) => coefficients[v] += 1.0,
                (None, Some(c)) => fixed_plies += f64::from(c),
                _ => {}
            }
        }
        zone.fixed_plies = fixed_plies;
        total_plies.push((coefficients, fixed_plies));
        // construction: every face keeps a ply
        if !zone.fixed && zone.topology {
            // a solid zone that may get a core: both faces with it, the whole
            // laminate without it
            let core = zone.optional_core.as_ref().map(|c| c.thickness);
            let mut parts: Vec<(std::ops::Range<usize>, CoreCondition, String)> = Vec::new();
            for (f, range) in layup::faces(stack).into_iter().enumerate() {
                let side = if f == 0 { "äußere" } else { "innere" };
                let face = format!("{side} Deckschicht");
                parts.push(match (core, zone.construction) {
                    (Some(core), _) => (range, Some((core, true)), face),
                    (None, Construction::Sandwich) => (range, None, face),
                    (None, Construction::SolidLaminate) => (range, None, "das Laminat".into()),
                });
            }
            if let Some(core) = core {
                let all = 0..stack.layers.len();
                parts.push((all, Some((core, false)), "das Laminat".into()));
            }
            for (range, only, name) in parts {
                let mut coefficients = vec![0.0; n];
                let mut constant = 0.0;
                for l in range {
                    let layer = &stack.layers[l];
                    if layer.ply.is_none() {
                        continue;
                    }
                    match (variable_of(l), layer.count, layer.thickness_distribution) {
                        (Some(v), _, _) => coefficients[v] += 1.0,
                        (None, Some(c), _) => constant += f64::from(c),
                        (None, None, Some(_)) => constant += MIN_FACE_PLIES,
                        _ => {}
                    }
                }
                if coefficients.iter().any(|c| *c != 0.0) {
                    rows.push(LinearRow {
                        coefficients,
                        rhs: MIN_FACE_PLIES - constant,
                        kind: RowKind::Bounds,
                        zones: vec![z],
                        text: format!("Aufbau: {name} behält mindestens {MIN_FACE_PLIES} Lage"),
                        only,
                    });
                }
            }
        }
        // with a core a symmetric laminate has no middle ply
        if let Some((core, middle)) = zone
            .optional_core
            .as_ref()
            .and_then(|c| Some((c.thickness, c.middle?)))
        {
            let mut coefficients = vec![0.0; n];
            coefficients[middle] = -1.0;
            rows.push(LinearRow {
                coefficients,
                rhs: 0.0,
                kind: RowKind::Manufacturing,
                zones: vec![z],
                text: "Symmetrieregel: mit Kern keine mittlere Lage".into(),
                only: Some((core, true)),
            });
        }
        // manufacturing: minimum thickness
        if let Some(t_min) = settings.rules.min_thickness_mm {
            let mut coefficients = vec![0.0; n];
            let mut constant = 0.0;
            for (l, layer) in stack.layers.iter().enumerate() {
                match variable_of(l).map(|v| (v, &variables[v].kind)) {
                    Some((
                        v,
                        VariableKind::Plies {
                            ply_thickness_mm, ..
                        },
                    )) => coefficients[v] += ply_thickness_mm,
                    Some((v, _)) => coefficients[v] += 1.0,
                    None => {
                        let thickness = layup::stack_laminas(
                            laminates,
                            &Stack {
                                layers: vec![layer.clone()],
                                ..stack.clone()
                            },
                            &distributions,
                            owner.range_m.0,
                        )
                        .and_then(|l| l.first().map(|(lamina, _)| lamina.thickness_mm))
                        .unwrap_or(0.0);
                        constant += thickness;
                    }
                }
            }
            if coefficients.iter().any(|c| *c != 0.0) {
                rows.push(LinearRow {
                    coefficients,
                    rhs: t_min - constant,
                    kind: RowKind::Manufacturing,
                    zones: vec![z],
                    text: format!("Fertigung: Dicke mindestens {t_min} mm"),
                    only: None,
                });
            }
        }
        // manufacturing: consecutive equal plies
        if let Some(max) = settings.rules.max_consecutive_plies {
            let mut l = 0;
            let layers = &stack.layers;
            while l < layers.len() {
                let mut end = l + 1;
                while end < layers.len()
                    && layers[l].ply.is_some()
                    && layers[end].ply == layers[l].ply
                    && layers[end].count.is_some()
                    && layers[l].count.is_some()
                    && same_angle(
                        layers[end].angle_deg.unwrap_or(0.0),
                        layers[l].angle_deg.unwrap_or(0.0),
                    )
                {
                    end += 1;
                }
                if layers[l].ply.is_some() && layers[l].count.is_some() {
                    let mut coefficients = vec![0.0; n];
                    let mut constant = 0.0;
                    for k in l..end {
                        match variable_of(k) {
                            Some(v) => coefficients[v] -= 1.0,
                            None => constant += f64::from(layers[k].count.unwrap_or(0)),
                        }
                    }
                    if coefficients.iter().any(|c| *c != 0.0) {
                        rows.push(LinearRow {
                            coefficients,
                            rhs: -(f64::from(max) - constant),
                            kind: RowKind::Manufacturing,
                            zones: vec![z],
                            text: format!(
                                "Fertigung: höchstens {max} gleiche Lagen in Folge (Lagen {}–{})",
                                l + 1,
                                end
                            ),
                            only: None,
                        });
                    }
                }
                l = end;
            }
            // without the core the entered plies on both sides of it follow
            // each other (added groups between them are not counted)
            if let Some(core) = &zone.optional_core {
                let entered: Vec<usize> = (0..layers.len())
                    .filter(|&l| zone.base_layer[l].is_some())
                    .collect();
                let at = entered.iter().filter(|&&l| layers[l].core.is_none());
                let entered: Vec<usize> = at.copied().collect();
                let place = layers.iter().position(|l| l.core.is_some()).unwrap_or(0);
                let inside = entered.iter().position(|&l| l > place);
                if let Some(inside) = inside.filter(|&i| i > 0) {
                    let kind = |l: usize| {
                        let layer = &layers[l];
                        layer.count.is_some().then(|| {
                            (
                                layer.ply.clone(),
                                layup::normalize_angle(layer.angle_deg.unwrap_or(0.0)),
                            )
                        })
                    };
                    let own = kind(entered[inside]);
                    let same = |l: &&usize| own.is_some() && kind(**l) == own;
                    let run: Vec<usize> = (entered[..inside].iter().rev().take_while(same))
                        .chain(entered[inside..].iter().take_while(same))
                        .copied()
                        .collect();
                    let crosses = run.iter().any(|&l| l < place);
                    let mut coefficients = vec![0.0; n];
                    let mut constant = 0.0;
                    for l in run {
                        match variable_of(l) {
                            Some(v) => coefficients[v] -= 1.0,
                            None => constant += f64::from(layers[l].count.unwrap_or(0)),
                        }
                    }
                    if crosses && coefficients.iter().any(|c| *c != 0.0) {
                        rows.push(LinearRow {
                            coefficients,
                            rhs: -(f64::from(max) - constant),
                            kind: RowKind::Manufacturing,
                            zones: vec![z],
                            text: format!(
                                "Fertigung: höchstens {max} gleiche Lagen in Folge (ohne Kern)"
                            ),
                            only: Some((core.thickness, false)),
                        });
                    }
                }
            }
        }
    }
    if let Some(drop) = settings.rules.max_ply_drop {
        for &(a, b) in adjacent {
            for (from, to) in [(a, b), (b, a)] {
                // T_to - T_from >= -drop
                let coefficients: Vec<f64> = total_plies[to]
                    .0
                    .iter()
                    .zip(&total_plies[from].0)
                    .map(|(p, q)| p - q)
                    .collect();
                let constant = total_plies[to].1 - total_plies[from].1;
                if coefficients.iter().all(|c| *c == 0.0) {
                    continue;
                }
                rows.push(LinearRow {
                    coefficients,
                    rhs: -f64::from(drop) - constant,
                    kind: RowKind::Manufacturing,
                    zones: vec![a, b],
                    text: format!(
                        "Fertigung: Lagensprung zwischen {} und {} höchstens {drop}",
                        owner.zones[a].name, owner.zones[b].name
                    ),
                    only: None,
                });
            }
        }
    }
    // taper: thinner outboard, at most max_drop plies per station
    for taper in &owner.tapers {
        for s in 1..stations {
            let (inner, outer) = (taper.first_variable + s - 1, taper.first_variable + s);
            let mut monotone = vec![0.0; n];
            monotone[inner] = 1.0;
            monotone[outer] = -1.0;
            let mut drop = vec![0.0; n];
            drop[inner] = -1.0;
            drop[outer] = 1.0;
            let y = owner.stations_m[s];
            rows.push(LinearRow {
                coefficients: monotone,
                rhs: 0.0,
                kind: RowKind::Manufacturing,
                zones: vec![taper.zone],
                text: format!(
                    "Verjüngung LIVT {}: nach außen nicht dicker (y = {y:.3} m)",
                    taper.distribution + 1
                ),
                only: None,
            });
            rows.push(LinearRow {
                coefficients: drop,
                rhs: -taper.max_drop[s],
                kind: RowKind::Manufacturing,
                zones: vec![taper.zone],
                text: format!(
                    "Verjüngung LIVT {}: höchstens {} Lagen Abstufung an einer Station (y = {y:.3} m)",
                    taper.distribution + 1,
                    taper.max_drop[s]
                ),
                only: None,
            });
        }
    }
    // web spacing
    let web_variables: Vec<(usize, f64)> = owner
        .variables
        .iter()
        .enumerate()
        .filter_map(|(i, v)| match v.kind {
            VariableKind::WebPosition { web } => Some((i, owner.webs[web].initial_pct)),
            _ => None,
        })
        .collect();
    for a in 0..web_variables.len() {
        for b in a + 1..web_variables.len() {
            let ((va, pa), (vb, pb)) = (web_variables[a], web_variables[b]);
            let (front, back) = if pa <= pb { (va, vb) } else { (vb, va) };
            let mut coefficients = vec![0.0; n];
            coefficients[back] = 1.0;
            coefficients[front] = -1.0;
            rows.push(LinearRow {
                coefficients,
                rhs: settings.min_web_spacing_pct,
                kind: RowKind::Bounds,
                zones: Vec::new(),
                text: format!(
                    "Stegabstand mindestens {} % Tiefe",
                    settings.min_web_spacing_pct
                ),
                only: None,
            });
        }
    }
    owner.rows = rows;
}

/// Repair the taper rows of a grid design by raising counts: inboard at
/// least the outboard count, outboard at most `max_drop` below the
/// inboard count. Raising keeps every strength and buckling constraint.
pub(super) fn repair_taper(owner: &OwnerPlan, key: &mut [i64]) {
    let n = owner.stations_m.len();
    for taper in &owner.tapers {
        let f = taper.first_variable;
        for s in (1..n).rev() {
            key[f + s - 1] = key[f + s - 1].max(key[f + s]);
        }
        for s in 1..n {
            let floor = key[f + s - 1] - taper.max_drop[s] as i64;
            key[f + s] = key[f + s].max(floor);
        }
    }
}
