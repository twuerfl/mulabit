//! Environments: the material data set of every zone and the load cases of
//! one substantiation condition (docs/PROJECT.md "Material data per
//! condition").
//!
//! The environment is not a knock-down factor: a material has several
//! complete data sets (as a rule rt_dry, hot_wet, hot_dry), and zone and
//! load decide which one applies. [`at_environment`] turns the project
//! into the project of one environment by substituting the material
//! values; everything after it (smeared section materials, ply strength,
//! buckling, stiffness) is the ordinary chain and so uses the moduli and
//! the strengths of the same set. [`super::build`] builds every
//! environment, [`super::summary::summarize`] runs them and takes the
//! envelope of the margins.

use super::build::ComponentKind;
use super::checks::{CheckDiagnostic, CheckSeverity};
use super::layup::{self, MAX_CORE_NAME_LENGTH, MAX_PLY_NAME_LENGTH};
use super::loads::ResolvedLoads;
use super::model::*;
use super::summary::DeckRun;
use super::Built;
use crate::input::json::{InputError, Step};
use std::collections::BTreeSet;

/// Longest condition name [characters]: the name is appended to the ply
/// name (at most [`MAX_PLY_NAME_LENGTH`]) where zones of one environment
/// differ, and must leave room for it.
pub const MAX_CONDITION_LENGTH: usize = 12;

/// Modulus below which a smeared material counts as not load-carrying
/// [N/cm² or kgf/cm², the force unit of the project]. Such a covering needs
/// no data set per environment. The value only separates placeholders
/// (1 per cm²) from the softest core (foam, about 1000 kgf/cm²), so the force
/// unit does not matter. Assumption.
const NEGLIGIBLE_MODULUS_PER_CM2: f64 = 100.0;

/// The environments of a built project.
#[derive(Clone, Debug)]
pub struct EnvironmentSet {
    /// The project as entered (with every data set). [`Built::project`] is
    /// the one of the first environment, with substituted values: this one
    /// is to be edited, saved and compared with the library.
    pub input: Project,
    /// The builds of the second and further environments.
    pub others: Vec<Built>,
}

/// The environment of one build.
#[derive(Clone, Debug)]
pub struct BuiltEnvironment {
    pub environment: Environment,
    /// Components (keys as in the results) without any load case of this
    /// environment. Their decks keep all cases (a deck needs some), but
    /// nothing of them is evaluated.
    pub not_evaluated: Vec<String>,
}

impl Built {
    /// The project as entered, with all material data sets.
    pub fn input_project(&self) -> &Project {
        self.environments
            .as_ref()
            .map_or(&self.project, |e| &e.input)
    }

    /// [`Self::input_project`] for editing. Settings that do not belong to
    /// the materials have to be changed in [`Built::project`] as well.
    pub fn input_project_mut(&mut self) -> &mut Project {
        match &mut self.environments {
            Some(e) => &mut e.input,
            None => &mut self.project,
        }
    }

    /// The builds of all environments, this one first.
    pub fn all_environments(&self) -> impl Iterator<Item = &Built> {
        std::iter::once(self).chain(self.environments.iter().flat_map(|e| &e.others))
    }

    /// Is the component without a load case in this environment?
    pub(super) fn is_not_evaluated(&self, component: &str) -> bool {
        self.environment
            .as_ref()
            .is_some_and(|e| e.not_evaluated.iter().any(|c| c == component))
    }
}

/// Every condition any environment uses.
pub fn used_conditions(project: &Project) -> BTreeSet<&str> {
    project
        .environments
        .iter()
        .flat_map(|e| {
            std::iter::once(e.condition.as_str())
                .chain(e.zones.iter().map(|z| z.condition.as_str()))
        })
        .collect()
}

/// Does a ply material have the data set?
pub fn ply_has(ply: &PlyMaterial, condition: &str) -> bool {
    condition == BASE_CONDITION || ply.conditions.iter().any(|c| c.condition == condition)
}

/// Does a core material have the data set?
pub fn core_has(core: &CoreMaterial, condition: &str) -> bool {
    condition == BASE_CONDITION || core.conditions.iter().any(|c| c.condition == condition)
}

/// The ply material with the values of a condition; None without the set.
pub fn ply_at(ply: &PlyMaterial, condition: &str) -> Option<PlyMaterial> {
    let mut out = ply.clone();
    out.conditions = Vec::new();
    if condition != BASE_CONDITION {
        let set = ply.conditions.iter().find(|c| c.condition == condition)?;
        out.e1_mpa = set.e1_mpa;
        out.e2_mpa = set.e2_mpa;
        out.g12_mpa = set.g12_mpa;
        out.nu12 = set.nu12;
        out.strength = set.strength;
    }
    Some(out)
}

/// The core material with the values of a condition; None without the set.
pub fn core_at(core: &CoreMaterial, condition: &str) -> Option<CoreMaterial> {
    let mut out = core.clone();
    out.conditions = Vec::new();
    if condition != BASE_CONDITION {
        let set = core.conditions.iter().find(|c| c.condition == condition)?;
        out.shear_modulus_xz_mpa = set.shear_modulus_xz_mpa;
        out.shear_modulus_yz_mpa = set.shear_modulus_yz_mpa;
        out.e_in_plane_mpa = set.e_in_plane_mpa;
        out.g_in_plane_mpa = set.g_in_plane_mpa;
        out.shear_strength_xz_mpa = set.shear_strength_xz_mpa;
        out.shear_strength_yz_mpa = set.shear_strength_yz_mpa;
        out.compressive_strength_mpa = set.compressive_strength_mpa;
        out.e_through_thickness_mpa = set.e_through_thickness_mpa;
    }
    Some(out)
}

/// Does an entry of `Environment::zones` mean the zone `zone` of `owner`?
fn names_zone(entry: &ZoneCondition, owner: &str, zone: &str) -> bool {
    entry.zone == zone
        && (entry.component == owner
            || entry.component == "fuselage" && owner.starts_with("fuselage/"))
}

/// Condition of a zone in an environment.
pub fn zone_condition<'a>(environment: &'a Environment, owner: &str, zone: &str) -> &'a str {
    environment
        .zones
        .iter()
        .find(|z| names_zone(z, owner, zone))
        .map_or(environment.condition.as_str(), |z| z.condition.as_str())
}

/// The laminates with only those ply and core materials that have the data
/// sets a zone needs in every environment (what may replace or join its
/// materials); None without `environments` or laminates.
pub fn available_laminates(project: &Project, owner: &str, zone: &str) -> Option<Laminates> {
    if project.environments.is_empty() {
        return None;
    }
    let conditions: BTreeSet<&str> = project
        .environments
        .iter()
        .map(|e| zone_condition(e, owner, zone))
        .collect();
    let mut laminates = project.laminates.clone()?;
    laminates
        .ply_materials
        .retain(|p| conditions.iter().all(|c| ply_has(p, c)));
    laminates
        .core_materials
        .retain(|m| conditions.iter().all(|c| core_has(m, c)));
    Some(laminates)
}

/// The lay-up zones of all components with their owner keys (those of
/// [`layup::zone_owners`]), for changing the stack names.
fn zones_mut(project: &mut Project) -> Vec<(String, &mut Vec<LayupZone>)> {
    let c = &mut project.components;
    let mut list = Vec::new();
    let mut surface = |parent: ParentComponent, surfaces, zones| {
        let surfaces: &mut Vec<ControlSurface> = surfaces;
        list.push((parent.key().to_string(), zones));
        for s in surfaces {
            list.push((format!("{}/{}", parent.key(), s.name), &mut s.layup_zones));
        }
    };
    surface(
        ParentComponent::Wing,
        &mut c.wing.control_surfaces,
        &mut c.wing.layup_zones,
    );
    if let Some(tail) = &mut c.horizontal_tail {
        surface(
            ParentComponent::HorizontalTail,
            &mut tail.control_surfaces,
            &mut tail.layup_zones,
        );
    }
    if let Some(fin) = &mut c.vertical_tail {
        surface(
            ParentComponent::VerticalTail,
            &mut fin.control_surfaces,
            &mut fin.layup_zones,
        );
    }
    if let Some(fuselage) = &mut c.fuselage {
        for segment in &mut fuselage.segments {
            list.push((
                format!("fuselage/{}", segment.name),
                &mut segment.layup_zones,
            ));
        }
    }
    list
}

/// Names of entries per condition: the first condition an entry is used
/// in keeps the entry, every further one gets a copy.
#[derive(Default)]
struct Copies {
    /// (entry, condition, name)
    names: Vec<(String, String, String)>,
}

impl Copies {
    fn get(&self, entry: &str, condition: &str) -> Option<&str> {
        self.names
            .iter()
            .find(|(e, c, _)| e == entry && c == condition)
            .map(|(_, _, name)| name.as_str())
    }

    /// Name of `entry` in `condition`, registered on first use; `taken`
    /// tells whether a new name exists already.
    fn add(
        &mut self,
        entry: &str,
        condition: &str,
        max_length: usize,
        taken: impl Fn(&str) -> bool,
    ) -> bool {
        if self.get(entry, condition).is_some() {
            return false;
        }
        let name = if self.names.iter().any(|(e, _, _)| e == entry) {
            (1..)
                .map(|k| {
                    let suffix = if k == 1 {
                        format!("@{condition}")
                    } else {
                        format!("@{condition}{k}")
                    };
                    let room = max_length.saturating_sub(suffix.chars().count());
                    entry.chars().take(room).collect::<String>() + &suffix
                })
                .find(|n| !taken(n) && !self.names.iter().any(|(_, _, other)| other == n))
                .expect("an unused name")
        } else {
            entry.to_string()
        };
        self.names.push((entry.into(), condition.into(), name));
        true
    }
}

/// The project of one environment: the material values of every zone
/// replaced by those of its condition, `environments` and `conditions`
/// removed. Where zones with different conditions share a material or a
/// stack, the further conditions get copies ("<name>@<condition>").
///
/// Stacks outside the zones: the profile elements of a sill longeron take
/// the condition of its zone, the window posts, the frames with a profile and
/// a carry-through floor stack of its own the default condition of the
/// environment. A named cap
/// profile is written into the sill longerons that use it, because their
/// zones can have different conditions.
///
/// A material without the requested set is an error, never a fallback.
/// `project`: with derived fuselage segments; `path`: field path of the
/// environment.
pub fn at_environment(
    project: &Project,
    environment: &Environment,
    path: &str,
) -> Result<Project, Vec<InputError>> {
    let mut out = project.clone();
    out.environments = Vec::new();
    let Some(laminates) = &project.laminates else {
        return Ok(out);
    };
    let mut errors = Vec::new();
    let mut stacks = Copies::default();
    let mut plies = Copies::default();
    let mut cores = Copies::default();
    // stacks in use, with the German name of the place for the errors
    let default = environment.condition.as_str();
    let mut uses: Vec<(String, &str, String)> = Vec::new();
    for owner in layup::zone_owners(project) {
        for zone in owner.zones {
            uses.push((
                zone.stack.clone(),
                zone_condition(environment, &owner.key, &zone.name),
                format!("Zone „{}“ von {}", zone.name, owner.key),
            ));
        }
    }
    let sill_condition = |zone: &str| -> (&str, bool) {
        let mut found = layup::zone_owners(project)
            .into_iter()
            .filter(|o| o.key.starts_with("fuselage/") && o.zones.iter().any(|z| z.name == zone))
            .map(|o| zone_condition(environment, &o.key, zone));
        let first = found.next().unwrap_or(default);
        (first, found.all(|c| c == first))
    };
    if let Some(fuselage) = &project.components.fuselage {
        if let Some(posts) = &fuselage.window_posts {
            uses.push((posts.stack.clone(), default, "Fensterpfosten".into()));
        }
        for sill in fuselage
            .cutouts
            .iter()
            .filter_map(|c| c.sill_longeron.as_ref())
        {
            if let Some(stack) = project
                .sill_profile(sill)
                .and_then(|p| p.flange_stack.clone())
            {
                let (condition, unique) = sill_condition(&sill.zone);
                if !unique {
                    errors.push(InputError::new(
                        format!("{path}.zones"),
                        format!(
                            "Zone „{}“ ist Schwellerlängsgurt mit eigenem Profil und braucht in allen Rumpfsegmenten dieselbe Bedingung",
                            sill.zone
                        ),
                    ));
                }
                uses.push((
                    stack,
                    condition,
                    format!("Profil des Schwellerlängsgurts „{}“", sill.zone),
                ));
            }
        }
    }
    let wing = &project.components.wing;
    let floor = wing
        .carry_through
        .as_ref()
        .and_then(|c| c.floor_stack.as_ref());
    if let Some(stack) = floor {
        uses.push((stack.clone(), default, "Boden am Flügel-Durchgang".into()));
    }
    let bulkheads = project
        .components
        .fuselage
        .iter()
        .filter_map(|f| f.pressurization.as_ref())
        .flat_map(|p| p.bulkheads());
    for bulkhead in bulkheads {
        if let Some(stack) = &bulkhead.stack {
            let place = format!("Druckspant „{}“", bulkhead.frame);
            uses.push((stack.clone(), default, place));
        }
    }
    let frame_profiles = super::frame_rings::used_profiles(project);
    for profile in &frame_profiles {
        let place = format!("Spantprofil „{}“", profile.name);
        let own = [&profile.stack, &profile.profile.flange_stack];
        for stack in own.into_iter().flatten() {
            uses.push((stack.clone(), default, place.clone()));
        }
    }
    for (name, condition, place) in &uses {
        stacks.add(name, condition, usize::MAX, |n| {
            laminates.stacks.iter().any(|s| s.name == n)
        });
        let Some(stack) = layup::stack(laminates, name) else {
            continue; // reported by the validation of the zones
        };
        for layer in &stack.layers {
            let mut missing = |material: &str| {
                errors.push(InputError::new(
                    path,
                    format!(
                        "Umgebung „{}“: Werkstoff „{material}“ hat keinen Datensatz „{condition}“ ({place})",
                        environment.name
                    ),
                ));
            };
            if let Some(index) = layer
                .ply
                .as_deref()
                .and_then(|n| layup::ply_index(laminates, n))
            {
                let ply = &laminates.ply_materials[index];
                if ply_has(ply, condition) {
                    plies.add(&ply.name, condition, MAX_PLY_NAME_LENGTH, |n| {
                        layup::ply_index(laminates, n).is_some()
                    });
                } else {
                    missing(&ply.name);
                }
            } else if let Some(index) = layer
                .core
                .as_deref()
                .and_then(|n| layup::core_index(laminates, n))
            {
                let core = &laminates.core_materials[index];
                if core_has(core, condition) {
                    cores.add(&core.name, condition, MAX_CORE_NAME_LENGTH, |n| {
                        layup::core_index(laminates, n).is_some()
                    });
                } else {
                    missing(&core.name);
                }
            }
        }
    }
    if !errors.is_empty() {
        let mut seen = BTreeSet::new();
        errors.retain(|e| seen.insert(format!("{}{}", e.path, e.message)));
        return Err(errors);
    }
    let ply_name = |n: &str, c: &str| plies.get(n, c).unwrap_or(n).to_string();
    let core_name = |n: &str, c: &str| cores.get(n, c).unwrap_or(n).to_string();
    let target = out.laminates.as_mut().expect("laminates present");
    for (entry, condition, name) in &plies.names {
        let index = layup::ply_index(laminates, entry).expect("known ply material");
        let mut ply = ply_at(&laminates.ply_materials[index], condition).expect("checked set");
        ply.name.clone_from(name);
        if name == entry {
            target.ply_materials[index] = ply;
        } else {
            target.ply_materials.push(ply);
        }
    }
    for (entry, condition, name) in &cores.names {
        let index = layup::core_index(laminates, entry).expect("known core material");
        let mut core = core_at(&laminates.core_materials[index], condition).expect("checked set");
        core.name.clone_from(name);
        if name == entry {
            target.core_materials[index] = core;
        } else {
            target.core_materials.push(core);
        }
    }
    // written into the sill longerons below; the frames keep theirs
    target.profiles = Vec::new();
    for ply in &mut target.ply_materials {
        ply.conditions = Vec::new();
    }
    for core in &mut target.core_materials {
        core.conditions = Vec::new();
    }
    for (entry, condition, name) in &stacks.names {
        let Some(index) = laminates.stacks.iter().position(|s| &s.name == entry) else {
            continue;
        };
        let mut stack = laminates.stacks[index].clone();
        stack.name.clone_from(name);
        for layer in &mut stack.layers {
            layer.ply = layer.ply.as_deref().map(|n| ply_name(n, condition));
            layer.core = layer.core.as_deref().map(|n| core_name(n, condition));
        }
        if name == entry {
            target.stacks[index] = stack;
        } else {
            target.stacks.push(stack);
        }
    }
    let stack_name = |n: &str, c: &str| stacks.get(n, c).unwrap_or(n).to_string();
    target.profiles.extend(frame_profiles.into_iter().map(|p| {
        let mut profile = p.clone();
        for stack in [&mut profile.stack, &mut profile.profile.flange_stack] {
            *stack = stack.as_deref().map(|n| stack_name(n, default));
        }
        profile
    }));
    for (owner, zones) in zones_mut(&mut out) {
        for zone in zones {
            let condition = zone_condition(environment, &owner, &zone.name);
            zone.stack = stack_name(&zone.stack, condition);
        }
    }
    if let Some(fuselage) = &mut out.components.fuselage {
        if let Some(posts) = &mut fuselage.window_posts {
            posts.stack = stack_name(&posts.stack, default);
        }
        if let Some(pressurization) = &mut fuselage.pressurization {
            for stack in pressurization
                .bulkheads_mut()
                .into_iter()
                .filter_map(|b| b.stack.as_mut())
            {
                *stack = stack_name(stack, default);
            }
        }
        for sill in fuselage
            .cutouts
            .iter_mut()
            .filter_map(|c| c.sill_longeron.as_mut())
        {
            let condition = sill_condition(&sill.zone).0;
            sill.profile = project.sill_profile(sill).cloned();
            sill.profile_name = None;
            if let Some(stack) = sill.profile.as_mut().and_then(|p| p.flange_stack.as_mut()) {
                *stack = stack_name(stack, condition);
            }
        }
    }
    if let Some(stack) = out
        .components
        .wing
        .carry_through
        .as_mut()
        .and_then(|c| c.floor_stack.as_mut())
    {
        *stack = stack_name(stack, default);
    }
    // copies may exceed the number of materials a deck can hold
    let count = layup::generated_materials(&out).len() + out.materials.items.len();
    if count > crate::section::tables::MAX_LAMINATES && count > generated_count(project) {
        return Err(vec![InputError::new(
            path,
            format!(
                "Umgebung „{}“: {count} Werkstoffe mit den Kopien je Bedingung, ein Deck fasst höchstens {}",
                environment.name,
                crate::section::tables::MAX_LAMINATES
            ),
        )]);
    }
    Ok(out)
}

/// Number of materials of the decks of a project.
fn generated_count(project: &Project) -> usize {
    layup::generated_materials(project).len() + project.materials.items.len()
}

/// Semantic rules of the data sets of the materials (project and material
/// library).
pub fn validate_conditions(laminates: &Laminates, errors: &mut Vec<InputError>) {
    let mut error = |path: String, message: String| errors.push(InputError::new(path, message));
    let names = |names: Vec<&str>, path: &str, error: &mut dyn FnMut(String, String)| {
        let mut seen = BTreeSet::new();
        for (i, name) in names.into_iter().enumerate() {
            let at = format!("{path}.conditions[{i}].condition");
            let length = name.chars().count();
            if name.trim().is_empty() || length > MAX_CONDITION_LENGTH {
                error(
                    at.clone(),
                    format!("1 bis {MAX_CONDITION_LENGTH} Zeichen nötig"),
                );
            }
            if name == BASE_CONDITION {
                error(
                    at.clone(),
                    format!("„{BASE_CONDITION}“ sind die Werte des Werkstoffs selbst"),
                );
            }
            if !seen.insert(name) {
                error(at, format!("Datensatz „{name}“ ist doppelt"));
            }
        }
    };
    for (i, ply) in laminates.ply_materials.iter().enumerate() {
        let path = format!("laminates.ply_materials[{i}]");
        names(
            ply.conditions
                .iter()
                .map(|c| c.condition.as_str())
                .collect(),
            &path,
            &mut error,
        );
    }
    for (i, core) in laminates.core_materials.iter().enumerate() {
        let path = format!("laminates.core_materials[{i}]");
        names(
            core.conditions
                .iter()
                .map(|c| c.condition.as_str())
                .collect(),
            &path,
            &mut error,
        );
        // a complete set: what the material gives, every condition gives
        for (k, set) in core.conditions.iter().enumerate() {
            for (key, base, value) in [
                (
                    "e_in_plane_mpa",
                    core.e_in_plane_mpa > 0.0,
                    set.e_in_plane_mpa > 0.0,
                ),
                (
                    "g_in_plane_mpa",
                    core.g_in_plane_mpa > 0.0,
                    set.g_in_plane_mpa > 0.0,
                ),
                (
                    "shear_strength_xz_mpa",
                    core.shear_strength_xz_mpa.is_some(),
                    set.shear_strength_xz_mpa.is_some(),
                ),
                (
                    "shear_strength_yz_mpa",
                    core.shear_strength_yz_mpa.is_some(),
                    set.shear_strength_yz_mpa.is_some(),
                ),
                (
                    "compressive_strength_mpa",
                    core.compressive_strength_mpa.is_some(),
                    set.compressive_strength_mpa.is_some(),
                ),
                (
                    "e_through_thickness_mpa",
                    core.e_through_thickness_mpa.is_some(),
                    set.e_through_thickness_mpa.is_some(),
                ),
            ] {
                if base != value {
                    error(
                        format!("{path}.conditions[{k}].{key}"),
                        format!(
                            "Datensatz „{}“ von „{}“ unvollständig: Wert genau dann angeben, wenn der Werkstoff ihn hat",
                            set.condition, core.name
                        ),
                    );
                }
            }
        }
    }
}

/// Semantic rules of `environments` (with derived fuselage segments).
pub fn validate(project: &Project, errors: &mut Vec<InputError>) {
    let mut seen = BTreeSet::new();
    let owners = layup::zone_owners(project);
    for (i, environment) in project.environments.iter().enumerate() {
        let path = format!("environments[{i}]");
        if environment.name.trim().is_empty() || !seen.insert(environment.name.as_str()) {
            errors.push(InputError::new(
                format!("{path}.name"),
                format!("Name „{}“ ist leer oder doppelt", environment.name),
            ));
        }
        if environment.load_cases.as_ref().is_some_and(Vec::is_empty) {
            errors.push(InputError::new(
                format!("{path}.load_cases"),
                "leere Liste: weglassen (alle Lastfälle) oder Lastfälle angeben",
            ));
        }
        let before = errors.len();
        for (k, entry) in environment.zones.iter().enumerate() {
            let at = format!("{path}.zones[{k}]");
            let targets: Vec<(&str, &str)> = owners
                .iter()
                .flat_map(|o| o.zones.iter().map(|z| (o.key.as_str(), z.name.as_str())))
                .filter(|(o, z)| names_zone(entry, o, z))
                .collect();
            if targets.is_empty() {
                errors.push(InputError::new(
                    at,
                    format!(
                        "Zone „{}“ der Komponente „{}“ gibt es nicht",
                        entry.zone, entry.component
                    ),
                ));
            } else if environment.zones[..k]
                .iter()
                .any(|e| targets.iter().any(|(o, z)| names_zone(e, o, z)))
            {
                errors.push(InputError::new(
                    at,
                    format!(
                        "Zone „{}“ von „{}“ steht zweimal in der Liste",
                        entry.zone, entry.component
                    ),
                ));
            }
        }
        if errors.len() == before {
            if let Err(e) = at_environment(project, environment, &path) {
                errors.extend(e);
            }
        }
    }
}

/// Does an entry of `Environment::load_cases` mean the case? Paragraphs
/// include their subparagraphs: "23.473" means "23.473(d)(1)".
fn means_case(entry: &str, title: &str, paragraphs: &str) -> bool {
    let entry = entry.trim();
    if entry == title.trim() {
        return true;
    }
    let wanted = ["CS ", "FAR ", "14 CFR "]
        .iter()
        .find_map(|p| entry.strip_prefix(p))
        .unwrap_or(entry);
    let cited = |text: &str| {
        text.strip_prefix(wanted)
            .is_some_and(|rest| !wanted.is_empty() && (rest.is_empty() || rest.starts_with('(')))
    };
    // "23.421-23.425" cites every paragraph in between
    let number = |text: &str| -> Option<(u32, u32)> {
        let (part, paragraph) = text.split('(').next()?.split_once('.')?;
        Some((part.parse().ok()?, paragraph.parse().ok()?))
    };
    paragraphs
        .split(|c: char| !(c.is_ascii_alphanumeric() || "().-".contains(c)))
        .any(|token| match token.split_once('-') {
            None => cited(token),
            Some((first, last)) => {
                let within = match (number(first), number(wanted), number(last)) {
                    (Some(a), Some(w), Some(b)) => a <= w && w <= b,
                    _ => false,
                };
                cited(first) || cited(last) || within
            }
        })
}

/// A load case of a component deck or control surface.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub(super) struct CaseKey {
    /// Key as in the results ("wing", "fuselage/rear", ...).
    component: String,
    title: String,
    paragraphs: String,
}

impl CaseKey {
    fn applies(&self, list: &[String]) -> bool {
        list.iter()
            .any(|e| means_case(e, &self.title, &self.paragraphs))
    }
}

/// The load cases of all decks and control surfaces.
struct CaseNames<'a> {
    project: &'a Project,
    /// Component label of the generator, title, paragraph.
    report: Vec<(String, String, String)>,
}

impl<'a> CaseNames<'a> {
    fn new(project: &'a Project, loads: &ResolvedLoads) -> Self {
        CaseNames {
            project,
            report: loads
                .report
                .iter()
                .flat_map(|r| &r.cases)
                .map(|c| (c.component.clone(), c.title.clone(), c.paragraph.clone()))
                .collect(),
        }
    }

    /// Key of a deck case; the paragraphs come from the generator report
    /// (listed cases have none).
    fn key(&self, component: String, label: &str, title: &str) -> CaseKey {
        let paragraphs: Vec<&str> = self
            .report
            .iter()
            .filter(|(c, t, _)| c == label && t == title)
            .map(|(_, _, p)| p.as_str())
            .collect();
        CaseKey {
            component,
            title: title.to_string(),
            paragraphs: paragraphs.join(", "),
        }
    }

    fn wing(&self, title: &str) -> CaseKey {
        self.key("wing".into(), ComponentKind::Wing.label(), title)
    }

    fn tail(&self, title: &str) -> CaseKey {
        let role = self.project.horizontal_surface_role();
        self.key("horizontal_tail".into(), role.label(), title)
    }

    fn fuselage(&self, segment: usize, title: &str) -> CaseKey {
        let name = self
            .project
            .components
            .fuselage
            .as_ref()
            .and_then(|f| f.segments.get(segment))
            .map_or("", |s| s.name.as_str());
        let label = format!("{} {name}", ComponentKind::FuselageSegment.label());
        self.key(format!("fuselage/{name}"), &label, title)
    }

    fn surface(&self, parent: ParentComponent, index: usize) -> String {
        let name = self
            .project
            .components
            .control_surface_lists()
            .into_iter()
            .find(|(p, _)| *p == parent)
            .and_then(|(_, list)| list.get(index))
            .map_or("", |s| s.name.as_str());
        format!("{}/{name}", parent.key())
    }
}

/// Keep the elements that satisfy `applies`; if none does, keep all and
/// report it (a deck needs load cases).
fn restrict<T>(list: &mut Vec<T>, applies: impl Fn(&T) -> bool) -> bool {
    if list.is_empty() {
        return true;
    }
    let any = list.iter().any(&applies);
    if any {
        list.retain(applies);
    }
    any
}

/// Restrict the loads to the cases of an environment, after the load
/// generator (its stage-1 wing run sees all cases). Returns the keys of
/// all cases before the restriction and the components without a case.
pub(super) fn restrict_loads(
    project: &Project,
    loads: &mut ResolvedLoads,
    load_cases: Option<&[String]>,
) -> (Vec<CaseKey>, Vec<String>) {
    let names = CaseNames::new(project, loads);
    let fin_key = |title: &str, paragraph: &str| CaseKey {
        component: "vertical_tail".into(),
        title: title.into(),
        paragraphs: paragraph.into(),
    };
    let mut all: Vec<CaseKey> = Vec::new();
    all.extend(loads.wing.iter().map(|c| names.wing(&c.title)));
    all.extend(loads.horizontal_tail.iter().map(|c| names.tail(&c.title)));
    all.extend(
        loads
            .vertical_tail
            .iter()
            .map(|c| fin_key(&c.title, &c.paragraph)),
    );
    all.extend(
        loads
            .fuselage
            .iter()
            .map(|c| names.fuselage(c.segment, &c.title)),
    );
    for set in &loads.control_surfaces {
        let component = names.surface(set.parent, set.index);
        all.extend(set.cases.iter().map(|c| CaseKey {
            component: component.clone(),
            title: c.title.clone(),
            paragraphs: c.paragraph.clone(),
        }));
    }
    let mut without = Vec::new();
    let Some(list) = load_cases else {
        return (all, without);
    };
    if !restrict(&mut loads.wing, |c| names.wing(&c.title).applies(list)) {
        without.push("wing".into());
    }
    if !restrict(&mut loads.horizontal_tail, |c| {
        names.tail(&c.title).applies(list)
    }) {
        without.push("horizontal_tail".into());
    }
    if !restrict(&mut loads.vertical_tail, |c| {
        fin_key(&c.title, &c.paragraph).applies(list)
    }) {
        without.push("vertical_tail".into());
    }
    let segments: BTreeSet<usize> = loads.fuselage.iter().map(|c| c.segment).collect();
    for segment in segments {
        let applies = |c: &super::loads::ResolvedFuselageCase| {
            names.fuselage(c.segment, &c.title).applies(list)
        };
        if loads
            .fuselage
            .iter()
            .any(|c| c.segment == segment && applies(c))
        {
            loads
                .fuselage
                .retain(|c| c.segment != segment || applies(c));
        } else {
            without.push(names.fuselage(segment, "").component);
        }
    }
    for set in &mut loads.control_surfaces {
        if !restrict(&mut set.cases, |c| {
            list.iter().any(|e| means_case(e, &c.title, &c.paragraph))
        }) {
            without.push(names.surface(set.parent, set.index));
        }
    }
    (all, without)
}

/// Entries of `Environment::load_cases` that mean no load case.
pub(super) fn unknown_cases(
    environment: &Environment,
    cases: &[CaseKey],
    path: &str,
) -> Vec<InputError> {
    environment
        .load_cases
        .iter()
        .flatten()
        .enumerate()
        .filter(|(_, entry)| {
            !cases
                .iter()
                .any(|c| c.applies(std::slice::from_ref(*entry)))
        })
        .map(|(i, entry)| {
            InputError::new(
                format!("{path}.load_cases[{i}]"),
                format!(
                    "Umgebung „{}“: kein Lastfall mit Paragraph oder Titel „{entry}“",
                    environment.name
                ),
            )
        })
        .collect()
}

/// What an environment uses, in one line.
fn description(environment: &Environment) -> String {
    let mut text = format!("{} ({}", environment.name, environment.condition);
    for z in &environment.zones {
        text += &format!("; {}/{}: {}", z.component, z.zone, z.condition);
    }
    if let Some(cases) = &environment.load_cases {
        text += &format!("; Lastfälle {}", cases.join(", "));
    }
    text + ")"
}

/// Info check without `environments`: only the base values are evaluated.
pub(super) fn base_only_check(project: &Project) -> Option<CheckDiagnostic> {
    project.laminates.as_ref()?;
    Some(CheckDiagnostic {
        severity: CheckSeverity::Info,
        component: "laminates".into(),
        check: "environments".into(),
        message: format!(
            "keine Umgebungen angegeben: nur der Werkstoff-Datensatz {BASE_CONDITION} ist gerechnet"
        ),
    })
}

/// The checks of the environments: the sets in use, components without a
/// load case, load cases no environment covers, smeared materials without
/// data sets. `cases`: all load cases of the first environment.
pub(super) fn checks(
    project: &Project,
    cases: &[CaseKey],
    built: &[BuiltEnvironment],
) -> Vec<CheckDiagnostic> {
    let diagnostic = |severity, message| CheckDiagnostic {
        severity,
        component: "laminates".into(),
        check: "environments".into(),
        message,
    };
    let mut out = vec![diagnostic(
        CheckSeverity::Info,
        format!(
            "{} Umgebung(en) gerechnet, ausführliche Liste für die erste: {}",
            project.environments.len(),
            project
                .environments
                .iter()
                .map(description)
                .collect::<Vec<_>>()
                .join(", ")
        ),
    )];
    for b in built.iter().filter(|b| !b.not_evaluated.is_empty()) {
        out.push(diagnostic(
            CheckSeverity::Info,
            format!(
                "Umgebung „{}“: kein Lastfall für {}; dort nicht ausgewertet",
                b.environment.name,
                b.not_evaluated.join(", ")
            ),
        ));
    }
    let open: BTreeSet<String> = cases
        .iter()
        .filter(|c| {
            !project
                .environments
                .iter()
                .any(|e| e.load_cases.as_ref().is_none_or(|list| c.applies(list)))
        })
        .map(|c| format!("{}: {}", c.component, c.title))
        .collect();
    if !open.is_empty() {
        out.push(diagnostic(
            CheckSeverity::Warning,
            format!(
                "{} Lastfälle in keiner Umgebung nachgewiesen: {}",
                open.len(),
                open.into_iter().collect::<Vec<_>>().join("; ")
            ),
        ));
    }
    let smeared: BTreeSet<&str> = layup::zone_owners(project)
        .iter()
        .flat_map(|o| o.structure)
        .filter_map(|s| match s {
            Step::Shell(shell) => Some(&shell.layers),
            _ => None,
        })
        .flatten()
        .filter_map(|l| {
            let index = usize::try_from(l.material - 1).ok()?;
            let item = project.materials.items.get(index)?;
            // a covering without stiffness carries nothing in any environment
            (item.e_spanwise_per_cm2.max(item.e_chordwise_per_cm2) > NEGLIGIBLE_MODULUS_PER_CM2)
                .then_some(item.name.as_str())
        })
        .collect();
    if !smeared.is_empty()
        && used_conditions(project)
            .iter()
            .any(|c| *c != BASE_CONDITION)
    {
        out.push(diagnostic(
            CheckSeverity::Warning,
            format!(
                "Schalen mit verschmierten Werkstoffen aus materials.items ({}) haben keine Datensätze je Bedingung; ihre Werte gelten unverändert in allen Umgebungen",
                smeared.into_iter().collect::<Vec<_>>().join(", ")
            ),
        ));
    }
    out
}

/// Deck runs of every further environment.
pub fn run_others(built: &Built) -> Vec<(&Built, Vec<DeckRun>)> {
    built
        .all_environments()
        .skip(1)
        .map(|b| {
            let options = crate::aero::cards::RunOptions {
                params: super::params(&b.project),
                ..Default::default()
            };
            (b, super::summary::run_decks(b, &options))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_paragraph_includes_its_subparagraphs() {
        let cited = "23.473(d)(1), 23.479";
        assert!(means_case("23.473", "x", cited));
        assert!(means_case("CS 23.473(d)", "x", cited));
        assert!(means_case("23.479", "x", cited));
        assert!(!means_case("23.47", "x", cited));
        assert!(!means_case("23.473(e)", "x", cited));
        assert!(!means_case("", "x", cited));
        for (entry, expected) in [("23.421", true), ("23.423", true), ("23.427", false)] {
            assert_eq!(means_case(entry, "x", "23.421-23.425 (HLW-Fall)"), expected);
        }
        assert!(means_case("A Landung", "A Landung", ""));
        assert!(!means_case("A", "A Landung", ""));
    }

    #[test]
    fn copies_keep_the_name_length_and_stay_unique() {
        let mut copies = Copies::default();
        let long = "a ply with twenty-eight char";
        assert_eq!(long.chars().count(), MAX_PLY_NAME_LENGTH);
        for c in ["rt_dry", "hot_wet", "hot_dry"] {
            assert!(copies.add(long, c, MAX_PLY_NAME_LENGTH, |_| false));
            assert!(!copies.add(long, c, MAX_PLY_NAME_LENGTH, |_| false));
        }
        assert_eq!(copies.get(long, "rt_dry"), Some(long));
        let wet = copies.get(long, "hot_wet").unwrap();
        assert!(wet.ends_with("@hot_wet") && wet.chars().count() == MAX_PLY_NAME_LENGTH);
    }
}
