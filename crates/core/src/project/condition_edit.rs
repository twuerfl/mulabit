//! Changes of the material data sets and of the environments by hand
//! (GUI), independent of the display. The changed project is checked by
//! [`super::validate`]: the paths of its messages are the paths named here
//! ([`MaterialRef::path`], [`environment_path`], the keys of [`values`]),
//! so a display can show them at the field.

use super::environment::{core_has, ply_has};
use super::layup::zone_owners;
use super::model::*;
use serde::de::DeserializeOwned;
use serde::Serialize;
use serde_json::Value;

/// Test temperature of a new data set [deg C]: the usual upper structural
/// temperature of light aircraft with a white surface (hot/wet data sets of
/// the material library). A starting value, to be replaced by the one of the
/// source.
const NEW_TEMPERATURE_C: f64 = 80.0;
/// Conditions offered as names of a new data set, in this order.
const USUAL_CONDITIONS: [&str; 2] = ["hot_wet", "hot_dry"];
/// Source of a new data set: its numbers are still those of the base values.
const NEW_SOURCE: &str = "Kopie der Werte rt_dry, noch durch Werte der Bedingung zu ersetzen";

/// A ply or core material (index in `laminates`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MaterialRef {
    Ply(usize),
    Core(usize),
}

/// Numbers of a data set of a ply: keys as in the project file.
const PLY_KEYS: [&str; 9] = [
    "e1_mpa",
    "e2_mpa",
    "g12_mpa",
    "nu12",
    "strength.tension_1_mpa",
    "strength.compression_1_mpa",
    "strength.tension_2_mpa",
    "strength.compression_2_mpa",
    "strength.shear_12_mpa",
];
/// Numbers of a data set of a core.
const CORE_KEYS: [&str; 8] = [
    "shear_modulus_xz_mpa",
    "shear_modulus_yz_mpa",
    "e_in_plane_mpa",
    "g_in_plane_mpa",
    "shear_strength_xz_mpa",
    "shear_strength_yz_mpa",
    "compressive_strength_mpa",
    "e_through_thickness_mpa",
];

impl MaterialRef {
    /// Path of the material, or of its data set `set`, in the project file.
    pub fn path(self, set: Option<usize>) -> String {
        let material = match self {
            MaterialRef::Ply(i) => format!("laminates.ply_materials[{i}]"),
            MaterialRef::Core(i) => format!("laminates.core_materials[{i}]"),
        };
        match set {
            Some(k) => format!("{material}.conditions[{k}]"),
            None => material,
        }
    }

    fn keys(self) -> &'static [&'static str] {
        match self {
            MaterialRef::Ply(_) => &PLY_KEYS,
            MaterialRef::Core(_) => &CORE_KEYS,
        }
    }
}

/// Path of an environment in the project file.
pub fn environment_path(index: usize) -> String {
    format!("environments[{index}]")
}

/// What a data set besides the base values says about itself.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DataSetHead<'a> {
    pub condition: &'a str,
    pub temperature_c: f64,
    pub moisture: MoistureState,
    pub source: &'a str,
}

/// The data sets of a material besides its base values.
pub fn data_sets(project: &Project, material: MaterialRef) -> Vec<DataSetHead<'_>> {
    let Some(laminates) = &project.laminates else {
        return Vec::new();
    };
    match material {
        MaterialRef::Ply(i) => laminates.ply_materials.get(i).map_or(Vec::new(), |m| {
            let sets = m.conditions.iter();
            sets.map(|c| DataSetHead {
                condition: &c.condition,
                temperature_c: c.temperature_c,
                moisture: c.moisture,
                source: &c.source,
            })
            .collect()
        }),
        MaterialRef::Core(i) => laminates.core_materials.get(i).map_or(Vec::new(), |m| {
            let sets = m.conditions.iter();
            sets.map(|c| DataSetHead {
                condition: &c.condition,
                temperature_c: c.temperature_c,
                moisture: c.moisture,
                source: &c.source,
            })
            .collect()
        }),
    }
}

fn numbers<T: Serialize>(item: &T, keys: &[&'static str]) -> Vec<(&'static str, Option<f64>)> {
    let json = serde_json::to_value(item).unwrap_or_default();
    keys.iter()
        .map(|&key| {
            let value = key.split('.').try_fold(&json, |v, part| v.get(part));
            (key, value.and_then(Value::as_f64))
        })
        .collect()
}

/// The numbers of the base values (`set` None) or of data set `set`: key
/// and value (None: not given); empty if it does not exist.
pub fn values(
    project: &Project,
    material: MaterialRef,
    set: Option<usize>,
) -> Vec<(&'static str, Option<f64>)> {
    let keys = material.keys();
    let find = || {
        let laminates = project.laminates.as_ref()?;
        Some(match (material, set) {
            (MaterialRef::Ply(i), None) => numbers(laminates.ply_materials.get(i)?, keys),
            (MaterialRef::Ply(i), Some(k)) => {
                numbers(laminates.ply_materials.get(i)?.conditions.get(k)?, keys)
            }
            (MaterialRef::Core(i), None) => numbers(laminates.core_materials.get(i)?, keys),
            (MaterialRef::Core(i), Some(k)) => {
                numbers(laminates.core_materials.get(i)?.conditions.get(k)?, keys)
            }
        })
    };
    find().unwrap_or_default()
}

fn set_number<T: Serialize + DeserializeOwned>(item: &mut T, key: &str, value: f64) -> Option<()> {
    let mut json = serde_json::to_value(&*item).ok()?;
    let (parent, name) = match key.split_once('.') {
        Some((parent, name)) => (json.get_mut(parent)?, name),
        None => (&mut json, key),
    };
    let number = serde_json::Number::from_f64(value)?;
    parent
        .as_object_mut()?
        .insert(name.to_string(), Value::Number(number));
    *item = serde_json::from_value(json).ok()?;
    Some(())
}

/// Sets one number (key of [`values`]) of the base values or of a data set.
/// False: it does not exist or the number is not finite (the project is
/// unchanged then).
pub fn set_value(
    project: &mut Project,
    material: MaterialRef,
    set: Option<usize>,
    key: &str,
    value: f64,
) -> bool {
    if !material.keys().contains(&key) {
        return false;
    }
    let mut change = || {
        let laminates = project.laminates.as_mut()?;
        match (material, set) {
            (MaterialRef::Ply(i), None) => {
                set_number(laminates.ply_materials.get_mut(i)?, key, value)
            }
            (MaterialRef::Ply(i), Some(k)) => {
                let sets = &mut laminates.ply_materials.get_mut(i)?.conditions;
                set_number(sets.get_mut(k)?, key, value)
            }
            (MaterialRef::Core(i), None) => {
                set_number(laminates.core_materials.get_mut(i)?, key, value)
            }
            (MaterialRef::Core(i), Some(k)) => {
                let sets = &mut laminates.core_materials.get_mut(i)?.conditions;
                set_number(sets.get_mut(k)?, key, value)
            }
        }
    };
    change().is_some()
}

/// A change of what a data set says about itself.
#[derive(Clone, Debug, PartialEq)]
pub enum DataSetEdit {
    /// Name of the condition. The environments go along unless another
    /// material has a data set of the old name.
    Condition(String),
    /// Test temperature [deg C].
    Temperature(f64),
    Moisture(MoistureState),
    Source(String),
}

/// Applies `edit` to data set `set` of a material; false: it does not exist.
pub fn edit_data_set(
    project: &mut Project,
    material: MaterialRef,
    set: usize,
    edit: &DataSetEdit,
) -> bool {
    edit_data_set_inner(project, material, set, edit).is_some()
}

fn edit_data_set_inner(
    project: &mut Project,
    material: MaterialRef,
    set: usize,
    edit: &DataSetEdit,
) -> Option<()> {
    let laminates = project.laminates.as_mut()?;
    let (condition, temperature_c, moisture, source) = match material {
        MaterialRef::Ply(i) => {
            let c = laminates
                .ply_materials
                .get_mut(i)?
                .conditions
                .get_mut(set)?;
            (
                &mut c.condition,
                &mut c.temperature_c,
                &mut c.moisture,
                &mut c.source,
            )
        }
        MaterialRef::Core(i) => {
            let c = laminates
                .core_materials
                .get_mut(i)?
                .conditions
                .get_mut(set)?;
            (
                &mut c.condition,
                &mut c.temperature_c,
                &mut c.moisture,
                &mut c.source,
            )
        }
    };
    match edit {
        DataSetEdit::Temperature(value) if value.is_finite() => *temperature_c = *value,
        DataSetEdit::Temperature(_) => return None,
        DataSetEdit::Moisture(value) => *moisture = *value,
        DataSetEdit::Source(value) => source.clone_from(value),
        DataSetEdit::Condition(new) => {
            let old = std::mem::replace(condition, new.clone());
            if !conditions(project).contains(&old) {
                for environment in &mut project.environments {
                    let zones = environment.zones.iter_mut().map(|z| &mut z.condition);
                    for name in std::iter::once(&mut environment.condition).chain(zones) {
                        if *name == old {
                            name.clone_from(new);
                        }
                    }
                }
            }
        }
    }
    Some(())
}

/// Adds a data set to a material: a copy of its base values under a free
/// name, its source says so; returns its index.
pub fn add_data_set(project: &mut Project, material: MaterialRef) -> Option<usize> {
    let known: Vec<String> = data_sets(project, material)
        .iter()
        .map(|s| s.condition.to_string())
        .collect();
    let name = USUAL_CONDITIONS
        .iter()
        .map(|n| n.to_string())
        .chain((2..).map(|k| format!("set_{k}")))
        .find(|n| !known.contains(n))?;
    let moisture = if name.ends_with("dry") {
        MoistureState::Dry
    } else {
        MoistureState::Wet
    };
    let laminates = project.laminates.as_mut()?;
    match material {
        MaterialRef::Ply(i) => {
            let m = laminates.ply_materials.get_mut(i)?;
            m.conditions.push(PlyCondition {
                condition: name,
                temperature_c: NEW_TEMPERATURE_C,
                moisture,
                source: NEW_SOURCE.into(),
                e1_mpa: m.e1_mpa,
                e2_mpa: m.e2_mpa,
                g12_mpa: m.g12_mpa,
                nu12: m.nu12,
                strength: m.strength,
            });
        }
        MaterialRef::Core(i) => {
            let m = laminates.core_materials.get_mut(i)?;
            m.conditions.push(CoreCondition {
                condition: name,
                temperature_c: NEW_TEMPERATURE_C,
                moisture,
                source: NEW_SOURCE.into(),
                shear_modulus_xz_mpa: m.shear_modulus_xz_mpa,
                shear_modulus_yz_mpa: m.shear_modulus_yz_mpa,
                e_in_plane_mpa: m.e_in_plane_mpa,
                g_in_plane_mpa: m.g_in_plane_mpa,
                shear_strength_xz_mpa: m.shear_strength_xz_mpa,
                shear_strength_yz_mpa: m.shear_strength_yz_mpa,
                compressive_strength_mpa: m.compressive_strength_mpa,
                e_through_thickness_mpa: m.e_through_thickness_mpa,
            });
        }
    }
    Some(known.len())
}

/// Removes data set `set` of a material. The environments that need it stay;
/// the validation names them.
pub fn remove_data_set(project: &mut Project, material: MaterialRef, set: usize) -> bool {
    if set >= data_sets(project, material).len() {
        return false;
    }
    let Some(laminates) = project.laminates.as_mut() else {
        return false;
    };
    match material {
        MaterialRef::Ply(i) => {
            laminates.ply_materials[i].conditions.remove(set);
        }
        MaterialRef::Core(i) => {
            laminates.core_materials[i].conditions.remove(set);
        }
    }
    true
}

/// The conditions an environment can name: the base values and every data
/// set of a material, in the order of the materials.
pub fn conditions(project: &Project) -> Vec<String> {
    let mut list = vec![BASE_CONDITION.to_string()];
    let Some(laminates) = &project.laminates else {
        return list;
    };
    let plies = laminates.ply_materials.iter().flat_map(|m| &m.conditions);
    let cores = laminates.core_materials.iter().flat_map(|m| &m.conditions);
    let names = plies
        .map(|c| &c.condition)
        .chain(cores.map(|c| &c.condition));
    for name in names {
        if !list.contains(name) {
            list.push(name.clone());
        }
    }
    list
}

/// The materials without a data set for `condition` (names).
pub fn materials_without(project: &Project, condition: &str) -> Vec<String> {
    let Some(laminates) = &project.laminates else {
        return Vec::new();
    };
    let plies = laminates.ply_materials.iter();
    let cores = laminates.core_materials.iter();
    plies
        .filter(|m| !ply_has(m, condition))
        .map(|m| m.name.clone())
        .chain(
            cores
                .filter(|m| !core_has(m, condition))
                .map(|m| m.name.clone()),
        )
        .collect()
}

/// The zones an environment can name: (component, zone). A zone of the
/// fuselage segments appears once as "fuselage" and once per segment.
pub fn zones(project: &Project) -> Vec<(String, String)> {
    let mut list: Vec<(String, String)> = Vec::new();
    for owner in zone_owners(project) {
        for zone in owner.zones {
            if owner.key.starts_with("fuselage/") {
                let all = ("fuselage".to_string(), zone.name.clone());
                if !list.contains(&all) {
                    list.push(all);
                }
            }
            list.push((owner.key.clone(), zone.name.clone()));
        }
    }
    list.sort();
    list
}

/// One change of an environment. `index`: entry of its zone list.
#[derive(Clone, Debug, PartialEq)]
pub enum EnvironmentEdit {
    Name(String),
    /// Condition of every zone without an entry of its own.
    Condition(String),
    /// Paragraphs or exact case titles; empty: every load case.
    LoadCases(Vec<String>),
    /// Another condition for one zone.
    AddZone {
        component: String,
        zone: String,
        condition: String,
    },
    ZoneCondition {
        index: usize,
        condition: String,
    },
    RemoveZone {
        index: usize,
    },
}

/// Applies `edit` to an environment; false: it does not exist.
pub fn edit_environment(project: &mut Project, environment: usize, edit: &EnvironmentEdit) -> bool {
    let Some(e) = project.environments.get_mut(environment) else {
        return false;
    };
    match edit {
        EnvironmentEdit::Name(name) => e.name.clone_from(name),
        EnvironmentEdit::Condition(condition) => e.condition.clone_from(condition),
        EnvironmentEdit::LoadCases(list) => {
            e.load_cases = (!list.is_empty()).then(|| list.clone());
        }
        EnvironmentEdit::AddZone {
            component,
            zone,
            condition,
        } => e.zones.push(ZoneCondition {
            component: component.clone(),
            zone: zone.clone(),
            condition: condition.clone(),
        }),
        EnvironmentEdit::ZoneCondition { index, condition } => match e.zones.get_mut(*index) {
            Some(zone) => zone.condition.clone_from(condition),
            None => return false,
        },
        EnvironmentEdit::RemoveZone { index } => {
            if *index >= e.zones.len() {
                return false;
            }
            e.zones.remove(*index);
        }
    }
    true
}

/// Adds an environment with the first condition that no environment has yet
/// as its general one and that every material has (else the base values);
/// returns its index.
pub fn add_environment(project: &mut Project) -> usize {
    let used = |name: &String| project.environments.iter().any(|e| e.condition == *name);
    let condition = conditions(project)
        .into_iter()
        .find(|c| !used(c) && materials_without(project, c).is_empty())
        .unwrap_or_else(|| BASE_CONDITION.into());
    let taken = |name: &String| project.environments.iter().any(|e| e.name == *name);
    let mut name = condition.clone();
    let mut number = 2;
    while taken(&name) {
        name = format!("{condition} {number}");
        number += 1;
    }
    project.environments.push(Environment {
        name,
        condition,
        zones: Vec::new(),
        load_cases: None,
    });
    project.environments.len() - 1
}

/// Removes an environment; without any the base values are computed.
pub fn remove_environment(project: &mut Project, environment: usize) -> bool {
    if environment >= project.environments.len() {
        return false;
    }
    project.environments.remove(environment);
    true
}
