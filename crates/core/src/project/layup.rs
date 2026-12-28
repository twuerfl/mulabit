//! Lay-up zones: named stacks of plies (with angles) and cores, turned into
//! the shells (SCHA) and materials (SCHI) of the generated decks, and their
//! ABD matrices (classical lamination theory, [`crate::laminate`];
//! docs/PROJECT.md "Lay-up").
//!
//! Smearing for the section analysis: the section analysis homogenizes a
//! shell from layers with a spanwise modulus, a shear modulus, a density
//! and allowables. Every ply group of a stack (ply material at angle
//! +-theta) becomes one such layer. Its SCHI material is the balanced pair
//! [+theta/-theta] of that ply: E_x = 1/(h a11), E_y = 1/(h a22),
//! G = 1/(h a66) from a = A^-1, density of the ply, allowables from the
//! first-ply failure ([`SCHI_FAILURE_CRITERION`]) under Nx (smaller of
//! tension and compression) and Nxy. A core becomes a layer with its in-plane moduli.
//! The layer order of the stack is kept, so the shell depths (DS, DN) of
//! the section analysis follow the real stacking.
//!
//! The generated materials are numbered 1..n in every deck, before the
//! library materials (library material k becomes n + k; the explicit
//! `shell` steps are renumbered accordingly). The first SCHI card is the
//! reference modulus of the printed bending stresses, so with stacks it is
//! the first ply group of the first stack.

use super::checks::{CheckDiagnostic, CheckSeverity};
use super::model::*;
use super::simple_sections::{HINGE_SPAR_NUMBER, HINGE_SPAR_SHELL};
use crate::consts::{G0, MM2_PER_CM2};
use crate::input::json::{self as input, InputError, SpanValue, Step};
use crate::laminate::{self, Abd, Lamina, PlyElastic, PlyStrength};
use schemars::JsonSchema;
use serde::Serialize;

/// Longest ply-material name [characters]: the generated SCHI name is
/// "<name> <angle>" with an angle text of at most 7 characters (" +-67.5")
/// and the SCHI name field holds 35 characters (card format, docs/CARDS.md).
pub const MAX_PLY_NAME_LENGTH: usize = 28;

/// Longest core-material name [characters] (SCHI name field, docs/CARDS.md).
pub const MAX_CORE_NAME_LENGTH: usize = 35;

/// Highest shell number of a zone [-]: the original accepts shells 1..20
/// on a SCHA card (number 21 is its built-in connector).
pub const MAX_ZONE_SHELL: i64 = 20;

/// Two ply angles [deg] closer than this are the same orientation (ply
/// groups). Angles are entered with at most a few
/// decimals; 1e-6 deg only absorbs the normalization arithmetic.
pub const SAME_ANGLE_DEG: f64 = 1e-6;

/// Decimals of the generated SCHI moduli and allowables [N/cm^2 or
/// kgf/cm^2]: whole units (0.01 MPa), far below the scatter of material
/// data; keeps the card words short.
const SCHI_MODULUS_DECIMALS: usize = 0;

/// Decimals of the generated SCHI density [g/cm^3]: 0.1 kg/m^3, enough for
/// light cores (30 kg/m^3 = 0.03 g/cm^3).
const SCHI_DENSITY_DECIMALS: usize = 4;

/// Failure criterion of the generated SCHI allowables. Tsai-Hill: an
/// interactive criterion, so a +-45 group in shear (fibre stresses of both
/// signs) gets X/sqrt(3) instead of the fibre strength X of the
/// non-interactive max-stress criterion; for 0/90 groups both agree. The
/// section analysis checks one sigma and one tau allowable per layer, so a
/// conservative single value is wanted. Changing it changes every
/// generated allowable of an angled group.
pub const SCHI_FAILURE_CRITERION: laminate::FailureCriterion = laminate::FailureCriterion::TsaiHill;

/// Normalized orientation in (-90, 90] [deg].
pub fn normalize_angle(angle_deg: f64) -> f64 {
    let mut a = angle_deg % 180.0;
    if a <= -90.0 {
        a += 180.0;
    } else if a > 90.0 {
        a -= 180.0;
    }
    a
}

/// Text of a ply-group orientation |theta| in [0, 90]: "0", "90", "+-45".
pub fn group_angle_text(magnitude_deg: f64) -> String {
    let text = format!("{}", (magnitude_deg * 1e6).round() / 1e6);
    if magnitude_deg < SAME_ANGLE_DEG || (magnitude_deg - 90.0).abs() < SAME_ANGLE_DEG {
        text
    } else {
        format!("+-{text}")
    }
}

/// A generated SCHI material: a ply group (ply material at +-theta) or a
/// core.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct GeneratedMaterial {
    /// SCHI name ("<ply> <angle>" or the core name).
    pub name: String,
    /// Index into `laminates.ply_materials` (ply group) or
    /// `laminates.core_materials` (core).
    pub ply: Option<usize>,
    pub core: Option<usize>,
    /// The adhesive film in the surface of the core `core`.
    pub film: bool,
    /// |theta| of a ply group [deg], 0..90.
    pub angle_deg: f64,
    /// Smeared spanwise (x) modulus [MPa].
    pub e_x_mpa: f64,
    /// Smeared chordwise (y) modulus [MPa].
    pub e_y_mpa: f64,
    /// Smeared in-plane shear modulus [MPa].
    pub g_xy_mpa: f64,
    /// Density [g/cm^3].
    pub density_g_per_cm3: f64,
    /// Normal allowable (first-ply failure under Nx; core: compressive
    /// strength) [MPa]; null: none.
    pub sigma_allowable_mpa: Option<f64>,
    /// Shear allowable (first-ply failure under Nxy; core: shear strength)
    /// [MPa]; null: none.
    pub tau_allowable_mpa: Option<f64>,
}

fn ply_elastic(ply: &PlyMaterial) -> PlyElastic {
    PlyElastic {
        e1_mpa: ply.e1_mpa,
        e2_mpa: ply.e2_mpa,
        g12_mpa: ply.g12_mpa,
        nu12: ply.nu12,
    }
}

fn ply_strength(ply: &PlyMaterial) -> PlyStrength {
    let s = &ply.strength;
    PlyStrength {
        tension_1_mpa: s.tension_1_mpa,
        compression_1_mpa: s.compression_1_mpa,
        tension_2_mpa: s.tension_2_mpa,
        compression_2_mpa: s.compression_2_mpa,
        shear_12_mpa: s.shear_12_mpa,
    }
}

fn core_elastic(core: &CoreMaterial) -> PlyElastic {
    PlyElastic::isotropic_without_poisson(core.e_in_plane_mpa, core.g_in_plane_mpa)
}

/// Lamina of a ply material at an angle.
pub fn ply_lamina(ply: &PlyMaterial, angle_deg: f64, thickness_mm: f64) -> Lamina {
    Lamina {
        elastic: ply_elastic(ply),
        strength: Some(ply_strength(ply)),
        angle_deg,
        thickness_mm,
    }
}

/// Lamina of a core.
pub fn core_lamina(core: &CoreMaterial, thickness_mm: f64) -> Lamina {
    Lamina {
        elastic: core_elastic(core),
        strength: None,
        angle_deg: 0.0,
        thickness_mm,
    }
}

/// Smeared material of a ply group: the balanced pair [+theta/-theta].
fn ply_group_material(index: usize, ply: &PlyMaterial, magnitude_deg: f64) -> GeneratedMaterial {
    let t = ply.ply_thickness_mm;
    let pair = [
        ply_lamina(ply, magnitude_deg, t),
        ply_lamina(ply, -magnitude_deg, t),
    ];
    let h = 2.0 * t;
    let constants = laminate::abd(&pair).membrane_constants();
    let allowable = |loads: [[f64; 3]; 2]| {
        loads
            .iter()
            .filter_map(|load| laminate::first_ply_failure(&pair, *load, SCHI_FAILURE_CRITERION))
            .reduce(f64::min)
            .map(|lambda| lambda / h)
    };
    GeneratedMaterial {
        name: format!("{} {}", ply.name, group_angle_text(magnitude_deg)),
        ply: Some(index),
        core: None,
        film: false,
        angle_deg: magnitude_deg,
        e_x_mpa: constants.map_or(0.0, |c| c.e_x_mpa),
        e_y_mpa: constants.map_or(0.0, |c| c.e_y_mpa),
        g_xy_mpa: constants.map_or(0.0, |c| c.g_xy_mpa),
        density_g_per_cm3: ply.density_g_per_cm3,
        sigma_allowable_mpa: allowable([[1.0, 0.0, 0.0], [-1.0, 0.0, 0.0]]),
        tau_allowable_mpa: allowable([[0.0, 0.0, 1.0], [0.0, 0.0, -1.0]]),
    }
}

fn core_material(index: usize, core: &CoreMaterial) -> GeneratedMaterial {
    GeneratedMaterial {
        name: core.name.clone(),
        ply: None,
        core: Some(index),
        film: false,
        angle_deg: 0.0,
        e_x_mpa: core.e_in_plane_mpa,
        e_y_mpa: core.e_in_plane_mpa,
        g_xy_mpa: core.g_in_plane_mpa,
        density_g_per_cm3: core.density_kg_per_m3 / 1000.0,
        sigma_allowable_mpa: core.compressive_strength_mpa,
        tau_allowable_mpa: core.smallest_shear_strength_mpa(),
    }
}

/// Density of an epoxy film adhesive [g/cm^3]: with the mass per area it gives
/// the thickness of the film; the mass does not depend on it.
const ADHESIVE_DENSITY_G_PER_CM3: f64 = 1.15;
/// Bond lines of a core layer: to the ply above and below.
const BOND_LINES: f64 = 2.0;

/// Adhesive on both sides of a core [kg/m^2].
pub fn adhesive_areal_mass(core: &CoreMaterial) -> f64 {
    BOND_LINES * core.adhesive_kg_per_m2.unwrap_or(0.0)
}

/// Thickness of one adhesive film [mm]; 0 without adhesive.
fn film_thickness_mm(core: &CoreMaterial) -> f64 {
    // [kg/m^2] / [g/cm^3] = mm
    core.adhesive_kg_per_m2.unwrap_or(0.0) / ADHESIVE_DENSITY_G_PER_CM3
}

/// The adhesive film of a core: it reaches into the cells, so it lies inside
/// the thickness of the core, with the stiffness of the core alone
/// (conservative) and the density of both.
fn film_material(index: usize, core: &CoreMaterial) -> GeneratedMaterial {
    let material = core_material(index, core);
    GeneratedMaterial {
        name: format!("{} Klebefilm", material.name),
        film: true,
        density_g_per_cm3: material.density_g_per_cm3 + ADHESIVE_DENSITY_G_PER_CM3,
        ..material
    }
}

/// Index of a ply material by name.
pub fn ply_index(laminates: &Laminates, name: &str) -> Option<usize> {
    laminates.ply_materials.iter().position(|p| p.name == name)
}

/// Index of a core material by name.
pub fn core_index(laminates: &Laminates, name: &str) -> Option<usize> {
    laminates.core_materials.iter().position(|c| c.name == name)
}

/// Stack by name.
pub fn stack<'a>(laminates: &'a Laminates, name: &str) -> Option<&'a Stack> {
    laminates.stacks.iter().find(|s| s.name == name)
}

/// The generated materials of all stacks, in order of first use (stacks
/// in file order, layers outside to inside). Same list in every deck.
pub fn generated_materials(project: &Project) -> Vec<GeneratedMaterial> {
    let Some(laminates) = &project.laminates else {
        return Vec::new();
    };
    let mut list: Vec<GeneratedMaterial> = Vec::new();
    for stack in &laminates.stacks {
        for layer in &stack.layers {
            if let (Some(name), Some(angle)) = (&layer.ply, layer.angle_deg) {
                let Some(index) = ply_index(laminates, name) else {
                    continue;
                };
                let magnitude = normalize_angle(angle).abs();
                if !list.iter().any(|m| {
                    m.ply == Some(index) && (m.angle_deg - magnitude).abs() < SAME_ANGLE_DEG
                }) {
                    list.push(ply_group_material(
                        index,
                        &laminates.ply_materials[index],
                        magnitude,
                    ));
                }
            } else if let Some(name) = &layer.core {
                let Some(index) = core_index(laminates, name) else {
                    continue;
                };
                if !list.iter().any(|m| m.core == Some(index)) {
                    let core = &laminates.core_materials[index];
                    list.push(core_material(index, core));
                    if film_thickness_mm(core) > 0.0 {
                        list.push(film_material(index, core));
                    }
                }
            }
        }
    }
    list
}

/// 1-based SCHI number of a stack layer among the generated materials.
fn layer_material_number(
    laminates: &Laminates,
    generated: &[GeneratedMaterial],
    layer: &StackLayer,
) -> Option<usize> {
    if let (Some(name), Some(angle)) = (&layer.ply, layer.angle_deg) {
        let index = ply_index(laminates, name)?;
        let magnitude = normalize_angle(angle).abs();
        generated
            .iter()
            .position(|m| m.ply == Some(index) && (m.angle_deg - magnitude).abs() < SAME_ANGLE_DEG)
            .map(|k| k + 1)
    } else {
        let index = core_index(laminates, layer.core.as_deref()?)?;
        generated
            .iter()
            .position(|m| m.core == Some(index) && !m.film)
            .map(|k| k + 1)
    }
}

/// SCHI value [force unit/cm^2] of a value in MPa.
fn per_cm2(project: &Project, mpa: f64) -> f64 {
    let n_per_cm2 = mpa * MM2_PER_CM2;
    let value = match project.materials.force_unit {
        ForceUnit::Newton => n_per_cm2,
        ForceUnit::Kgf => n_per_cm2 / G0,
    };
    super::derive::round_decimals(value, SCHI_MODULUS_DECIMALS)
}

/// The SCHI step of a generated material.
fn generated_material_step(project: &Project, m: &GeneratedMaterial) -> Step {
    let allowables = match (m.sigma_allowable_mpa, m.tau_allowable_mpa) {
        (Some(s), Some(t)) => (Some(per_cm2(project, s)), Some(per_cm2(project, t))),
        _ => (None, None),
    };
    Step::Material(input::Material {
        comment: Vec::new(),
        name: m.name.clone(),
        restart_numbering: false,
        e_spanwise_per_cm2: per_cm2(project, m.e_x_mpa),
        e_chordwise_per_cm2: per_cm2(project, m.e_y_mpa),
        shear_modulus_per_cm2: per_cm2(project, m.g_xy_mpa),
        density_g_per_cm3: super::derive::round_decimals(
            m.density_g_per_cm3,
            SCHI_DENSITY_DECIMALS,
        ),
        sigma_allowable_per_cm2: allowables.0,
        tau_allowable_per_cm2: allowables.1,
        forces_in_newton: false,
        dat_lines: None,
    })
}

/// Angle between the wing span and the fuselage axis [deg]: the box skin
/// as the fuselage floor is turned by it (its chordwise direction runs
/// along the fuselage).
const FLOOR_TURN_DEG: f64 = 90.0;

/// The fuselage floor on the wing carry-through (docs/PROJECT.md "Wing
/// carry-through"): the SCHI steps of the layers of `stack_name` turned by
/// [`FLOOR_TURN_DEG`] with density 0 -- the box skin counts once: its mass
/// and its spanwise stiffness are in the wing (box beam), its stiffness
/// along the fuselage in the floor -- numbered from `first_number`, and
/// the SCHA step of shell `shell` with them. None if the stack is unknown
/// or has a thickness distribution (no LIVT in fuselage decks).
pub fn floor_shell_steps(
    project: &Project,
    stack_name: &str,
    first_number: i64,
    shell: i64,
) -> Option<(Vec<Step>, Step)> {
    let laminates = project.laminates.as_ref()?;
    let stack = stack(laminates, stack_name)?;
    let mut materials: Vec<GeneratedMaterial> = Vec::new();
    let mut layers = Vec::new();
    for layer in &stack.layers {
        let (material, thickness) =
            if let (Some(name), Some(angle)) = (&layer.ply, layer.angle_deg) {
                let index = ply_index(laminates, name)?;
                let ply = &laminates.ply_materials[index];
                let turned = (FLOOR_TURN_DEG - normalize_angle(angle).abs()).abs();
                let k = match materials.iter().position(|m| {
                    m.ply == Some(index) && (m.angle_deg - turned).abs() < SAME_ANGLE_DEG
                }) {
                    Some(k) => k,
                    None => {
                        let mut m = ply_group_material(index, ply, turned);
                        m.name = format!("{} (floor)", m.name);
                        m.density_g_per_cm3 = 0.0;
                        materials.push(m);
                        materials.len() - 1
                    }
                };
                (k, layer.ply_count()? * ply.ply_thickness_mm)
            } else {
                let index = core_index(laminates, layer.core.as_deref()?)?;
                let k = match materials.iter().position(|m| m.core == Some(index)) {
                    Some(k) => k,
                    None => {
                        let mut m = core_material(index, &laminates.core_materials[index]);
                        m.name = format!("{} (floor)", m.name);
                        m.density_g_per_cm3 = 0.0;
                        materials.push(m);
                        materials.len() - 1
                    }
                };
                (k, layer.thickness_mm?)
            };
        if layer.thickness_distribution.is_some() {
            return None;
        }
        layers.push(input::Layer {
            material: first_number + material as i64,
            thickness_mm: Some(thickness),
            thickness_distribution: None,
        });
    }
    let mut steps: Vec<Step> = materials
        .iter()
        .map(|m| generated_material_step(project, m))
        .collect();
    if let Some(Step::Material(first)) = steps.first_mut() {
        first.comment = vec![format!(
            "Floor on the wing carry-through: stack {stack_name} turned by 90 deg, density 0 \
             (the box skin mass is in the wing), numbered {first_number}..{}",
            first_number + materials.len() as i64 - 1
        )];
    }
    let shell_step = Step::Shell(input::Shell {
        comment: vec![format!(
            "Shell {shell}: floor = wing box upper skin (stack {stack_name}, turned, without mass)"
        )],
        number: shell,
        layers,
        dat_lines: None,
    });
    Some((steps, shell_step))
}

/// All SCHI steps of a deck: the generated materials, then the library.
pub fn material_steps(project: &Project) -> Vec<Step> {
    let library = &project.materials;
    let generated = generated_materials(project);
    let unit = match library.force_unit {
        ForceUnit::Newton => "N",
        ForceUnit::Kgf => "kgf",
    };
    let mut comment = Vec::new();
    if !generated.is_empty() {
        comment.push(format!(
            "Ply groups and cores of the lay-up stacks (CLT, balanced +-theta), numbered 1..{}",
            generated.len()
        ));
    }
    if !library.items.is_empty() {
        comment.push(format!(
            "Material library of the project (force unit {unit}), numbered {}..{}",
            generated.len() + 1,
            generated.len() + library.items.len()
        ));
    }
    let mut steps: Vec<Step> = generated
        .iter()
        .map(|m| generated_material_step(project, m))
        .collect();
    steps.extend(library.items.iter().map(|m| {
        Step::Material(input::Material {
            comment: Vec::new(),
            name: m.name.clone(),
            restart_numbering: false,
            e_spanwise_per_cm2: m.e_spanwise_per_cm2,
            e_chordwise_per_cm2: m.e_chordwise_per_cm2,
            shear_modulus_per_cm2: m.shear_modulus_per_cm2,
            density_g_per_cm3: m.density_g_per_cm3,
            sigma_allowable_per_cm2: m.sigma_allowable_per_cm2,
            tau_allowable_per_cm2: m.tau_allowable_per_cm2,
            forces_in_newton: false,
            dat_lines: None,
        })
    }));
    if let Some(Step::Material(first)) = steps.first_mut() {
        first.comment = comment;
        first.forces_in_newton = library.force_unit == ForceUnit::Newton;
    }
    steps
}

/// Construction of a zone.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Construction {
    /// A core is present.
    Sandwich,
    /// Plies only.
    SolidLaminate,
}

impl Construction {
    /// German label (GUI, listing).
    pub fn label(self) -> &'static str {
        match self {
            Construction::Sandwich => "Sandwich",
            Construction::SolidLaminate => "Monolithisch",
        }
    }
}

/// Construction of a stack.
pub fn construction(stack: &Stack) -> Construction {
    if stack.layers.iter().any(|l| l.core.is_some()) {
        Construction::Sandwich
    } else {
        Construction::SolidLaminate
    }
}

/// The SCHA step of a zone.
fn zone_shell_step(project: &Project, zone: &LayupZone) -> Option<Step> {
    let laminates = project.laminates.as_ref()?;
    let stack = stack(laminates, &zone.stack)?;
    let generated = generated_materials(project);
    let layers: Vec<input::Layer> = stack
        .layers
        .iter()
        .map(|layer| {
            let material = layer_material_number(laminates, &generated, layer)? as i64;
            if let Some(n) = layer.thickness_distribution {
                return Some(vec![input::Layer {
                    material,
                    thickness_mm: None,
                    thickness_distribution: Some(n),
                }]);
            }
            let thickness = match (&layer.ply, layer.ply_count(), layer.thickness_mm) {
                (Some(name), Some(count), _) => {
                    let ply = &laminates.ply_materials[ply_index(laminates, name)?];
                    count * ply.ply_thickness_mm
                }
                (None, _, Some(t)) => t,
                _ => return None,
            };
            let film = layer
                .core
                .as_deref()
                .and_then(|name| core_index(laminates, name))
                .map_or(0.0, |k| film_thickness_mm(&laminates.core_materials[k]));
            let part = |material, thickness| input::Layer {
                material,
                thickness_mm: Some(thickness),
                thickness_distribution: None,
            };
            Some(if film > 0.0 && thickness > 0.0 {
                // the film follows its core in the list of the materials
                vec![
                    part(material + 1, film),
                    part(material, thickness - 2.0 * film),
                    part(material + 1, film),
                ]
            } else {
                vec![part(material, thickness)]
            })
        })
        .collect::<Option<Vec<_>>>()?
        .concat();
    Some(Step::Shell(input::Shell {
        comment: vec![format!(
            "Zone {} ({}): stack {} ({})",
            zone.name,
            zone.label.as_deref().unwrap_or(&zone.name),
            stack.name,
            construction(stack).label()
        )],
        number: zone.shell,
        layers,
        dat_lines: None,
    }))
}

/// Structure steps of a deck: the materials (generated, then library)
/// before the first step that is not a profile, the explicit shells with
/// the library numbers shifted behind the generated materials, and the
/// zone shells before the first web, partition or station step.
pub fn structure_with_materials(
    structure: &[Step],
    zones: &[LayupZone],
    project: &Project,
) -> Vec<Step> {
    let shift = generated_materials(project).len() as i64;
    let at = structure
        .iter()
        .position(|s| !matches!(s, Step::Profile(_)))
        .unwrap_or(structure.len());
    let mut steps: Vec<Step> = structure[..at].to_vec();
    steps.extend(material_steps(project));
    for step in &structure[at..] {
        let mut step = step.clone();
        if let Step::Shell(shell) = &mut step {
            for layer in &mut shell.layers {
                if layer.material >= 1 {
                    layer.material += shift;
                }
            }
        }
        steps.push(step);
    }
    let zone_steps: Vec<Step> = zones
        .iter()
        .filter_map(|z| zone_shell_step(project, z))
        .collect();
    if !zone_steps.is_empty() {
        let insert = steps
            .iter()
            .position(|s| {
                matches!(
                    s,
                    Step::Webs(_)
                        | Step::Partition(_)
                        | Step::WingSections(_)
                        | Step::Deflection(_)
                )
            })
            .unwrap_or(steps.len());
        steps.splice(insert..insert, zone_steps);
    }
    for step in &mut steps {
        *step.dat_lines_mut() = None;
    }
    steps
}

/// The linear distributions (LIVT) of a structure list, numbered from 1.
pub fn linear_distributions(structure: &[Step]) -> Vec<&[SpanValue]> {
    structure
        .iter()
        .filter_map(|s| match s {
            Step::LinearDistributions(d) => Some(d.distributions.iter().map(|t| t.as_slice())),
            _ => None,
        })
        .flatten()
        .collect()
}

/// Value of a linear distribution at y (linear, constant beyond the ends). The
/// table may be entered from the tip to the root, as in the section analysis.
pub fn distribution_value(table: &[SpanValue], y_m: f64) -> Option<f64> {
    let mut points: Vec<(f64, f64)> = table.iter().map(|p| (p.y_m, p.value)).collect();
    if points.first()?.0 > points.last()?.0 {
        points.reverse();
    }
    let first = points.first()?;
    let last = points.last()?;
    if y_m <= first.0 {
        return Some(first.1);
    }
    if y_m >= last.0 {
        return Some(last.1);
    }
    super::derive::interpolate(&points, y_m)
}

/// A component (or control surface, fuselage segment) with lay-up zones.
#[derive(Clone, Debug)]
pub struct ZoneOwner<'a> {
    /// Key in reports and diagnostics: "wing", "horizontal_tail",
    /// "wing/aileron", "fuselage/rear", ...
    pub key: String,
    /// Field path of the owner ("components.wing", ...).
    pub path: String,
    /// Steps as entered; the webs and the skin regions may stand in
    /// `box_layout` instead.
    pub structure: &'a [Step],
    pub box_layout: Option<&'a BoxLayout>,
    /// The hinge spar of a control-surface `section` is the only web.
    pub hinge_spar: bool,
    pub zones: &'a [LayupZone],
    /// Station at which variable ply groups (LIVT) are evaluated for the
    /// zone report [m]: the root (control surface: its inner end).
    pub reference_y_m: f64,
    /// LIVT steps are allowed in this structure.
    pub distributions_allowed: bool,
}

impl ZoneOwner<'_> {
    /// Numbers and shells of the webs, main spar first; a web with several
    /// shells along the span is listed with each of them.
    pub fn webs(&self) -> Vec<(i64, i64)> {
        let mut webs: Vec<(i64, i64)> = match self.box_layout {
            None if self.hinge_spar => vec![(HINGE_SPAR_NUMBER, HINGE_SPAR_SHELL)],
            Some(layout) => layout
                .ranges
                .iter()
                .flat_map(|r| (1..).zip(r.webs.iter().map(|w| w.shell)))
                .collect(),
            None => self
                .structure
                .iter()
                .filter_map(|s| match s {
                    Step::Webs(w) => Some(w.webs.iter().map(|w| (w.number, w.shell))),
                    _ => None,
                })
                .flatten()
                .collect(),
        };
        let mut seen = std::collections::BTreeSet::new();
        webs.retain(|w| seen.insert(*w));
        webs.sort_by_key(|w| w.0);
        webs
    }
}

/// All owners of lay-up zones (also those without zones).
pub fn zone_owners(project: &Project) -> Vec<ZoneOwner<'_>> {
    let c = &project.components;
    let mut owners = vec![ZoneOwner {
        key: "wing".into(),
        path: "components.wing".into(),
        structure: &c.wing.structure,
        box_layout: c.wing.box_layout.as_ref(),
        hinge_spar: false,
        zones: &c.wing.layup_zones,
        reference_y_m: 0.0,
        distributions_allowed: true,
    }];
    if let Some(tail) = &c.horizontal_tail {
        owners.push(ZoneOwner {
            key: "horizontal_tail".into(),
            path: "components.horizontal_tail".into(),
            structure: &tail.structure,
            box_layout: tail.box_layout.as_ref(),
            hinge_spar: false,
            zones: &tail.layup_zones,
            reference_y_m: 0.0,
            distributions_allowed: true,
        });
    }
    if let Some(fin) = &c.vertical_tail {
        owners.push(ZoneOwner {
            key: "vertical_tail".into(),
            path: "components.vertical_tail".into(),
            structure: &fin.structure,
            box_layout: fin.box_layout.as_ref(),
            hinge_spar: false,
            zones: &fin.layup_zones,
            reference_y_m: 0.0,
            distributions_allowed: true,
        });
    }
    for (parent, surfaces) in c.control_surface_lists() {
        for (i, surface) in surfaces.iter().enumerate() {
            owners.push(ZoneOwner {
                key: format!("{}/{}", parent.key(), surface.name),
                path: format!("components.{}.control_surfaces[{i}]", parent.key()),
                structure: &surface.structure,
                box_layout: None,
                hinge_spar: surface.section.is_some(),
                zones: &surface.layup_zones,
                reference_y_m: surface.y_start_m,
                distributions_allowed: true,
            });
        }
    }
    if let Some(fuselage) = &c.fuselage {
        for (i, segment) in fuselage.segments.iter().enumerate() {
            owners.push(ZoneOwner {
                key: format!("fuselage/{}", segment.name),
                path: segment.input_path(i),
                structure: &segment.structure,
                box_layout: None,
                hinge_spar: false,
                zones: &segment.layup_zones,
                reference_y_m: 0.0,
                distributions_allowed: false,
            });
        }
    }
    owners
}

/// One row of the ply table of a zone.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct PlyRow {
    /// Ply material or core name.
    pub material: String,
    /// "ply" or "core".
    pub kind: String,
    /// Orientation [deg]; null for a core.
    pub angle_deg: Option<f64>,
    /// Number of plies; null for a core. Fractional for a thickness
    /// distribution (thickness / ply thickness at the reference station).
    pub plies: Option<f64>,
    /// Thickness at the reference station [mm].
    pub thickness_mm: f64,
    /// Number of the thickness distribution (LIVT), if variable.
    pub thickness_distribution: Option<i64>,
    /// The optimizer leaves the layer as it is.
    pub fixed: bool,
}

/// The stiffness matrices and smeared constants of a zone.
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct AbdOut {
    /// A [N/mm] (rows x, y, xy).
    pub a_n_per_mm: [[f64; 3]; 3],
    /// B [N] (first layer outside, z up).
    pub b_n: [[f64; 3]; 3],
    /// D [N mm].
    pub d_n_mm: [[f64; 3]; 3],
    /// Smeared membrane moduli [MPa]; null if A is singular.
    pub e_x_mpa: Option<f64>,
    pub e_y_mpa: Option<f64>,
    pub g_xy_mpa: Option<f64>,
    pub nu_xy: Option<f64>,
    /// max |B| / (max |A| h) [-]: 0 for a symmetric stack.
    pub coupling_ratio: f64,
    /// max(|A16|, |A26|) / A11 [-]: 0 for a balanced stack.
    pub shear_extension_ratio: f64,
}

impl AbdOut {
    /// Report form of the ABD matrices.
    pub fn new(abd: &Abd) -> Self {
        let c = abd.membrane_constants();
        AbdOut {
            a_n_per_mm: abd.a,
            b_n: abd.b,
            d_n_mm: abd.d,
            e_x_mpa: c.map(|c| c.e_x_mpa),
            e_y_mpa: c.map(|c| c.e_y_mpa),
            g_xy_mpa: c.map(|c| c.g_xy_mpa),
            nu_xy: c.map(|c| c.nu_xy),
            coupling_ratio: abd.coupling_ratio(),
            shear_extension_ratio: abd.shear_extension_ratio(),
        }
    }
}

/// Report of one lay-up zone (values at the reference station).
#[derive(Clone, Debug, PartialEq, Serialize, JsonSchema)]
pub struct ZoneReport {
    /// Owner key ("wing", "wing/aileron", "fuselage/rear", ...).
    pub component: String,
    pub zone: String,
    pub label: Option<String>,
    pub shell: i64,
    pub stack: String,
    pub construction: Construction,
    /// Station of the values (variable ply groups) [m].
    pub reference_y_m: f64,
    pub plies: Vec<PlyRow>,
    /// Total thickness [mm].
    pub thickness_mm: f64,
    /// Mass per area [kg/m^2].
    pub areal_mass_kg_per_m2: f64,
    pub abd: AbdOut,
}

/// Laminas of a stack at station y; None if a reference is unknown.
pub fn stack_laminas(
    laminates: &Laminates,
    stack: &Stack,
    distributions: &[&[SpanValue]],
    y_m: f64,
) -> Option<Vec<(Lamina, f64)>> {
    stack
        .layers
        .iter()
        .map(|layer| {
            if let Some(name) = &layer.ply {
                let ply = &laminates.ply_materials[ply_index(laminates, name)?];
                let thickness = match (layer.ply_count(), layer.thickness_distribution) {
                    (Some(count), _) => count * ply.ply_thickness_mm,
                    (None, Some(n)) => {
                        distribution_value(distributions.get(usize::try_from(n - 1).ok()?)?, y_m)?
                    }
                    _ => return None,
                };
                let lamina = ply_lamina(ply, layer.angle_deg?, thickness);
                Some((lamina, ply.density_g_per_cm3))
            } else {
                let core =
                    &laminates.core_materials[core_index(laminates, layer.core.as_deref()?)?];
                // the adhesive is in the density: t [mm] * rho [g/cm^3] = kg/m^2
                let thickness = layer.thickness_mm?;
                let adhesive = if thickness > 0.0 {
                    adhesive_areal_mass(core) / thickness
                } else {
                    0.0
                };
                Some((
                    core_lamina(core, thickness),
                    core.density_kg_per_m3 / 1000.0 + adhesive,
                ))
            }
        })
        .collect()
}

/// The faces of a stack: layer index ranges of the ply faces (sandwich:
/// outside and inside of the cores; solid: the whole stack).
pub fn faces(stack: &Stack) -> Vec<std::ops::Range<usize>> {
    let cores: Vec<usize> = stack
        .layers
        .iter()
        .enumerate()
        .filter(|(_, l)| l.core.is_some())
        .map(|(i, _)| i)
        .collect();
    match (cores.first(), cores.last()) {
        (Some(&first), Some(&last)) => vec![0..first, last + 1..stack.layers.len()],
        _ => std::iter::once(0..stack.layers.len()).collect(),
    }
}

/// Reports of all zones of the project.
pub fn zone_reports(project: &Project) -> Vec<ZoneReport> {
    let Some(laminates) = &project.laminates else {
        return Vec::new();
    };
    let mut reports = Vec::new();
    for owner in zone_owners(project) {
        let distributions = linear_distributions(owner.structure);
        for zone in owner.zones {
            let Some(stack) = stack(laminates, &zone.stack) else {
                continue;
            };
            let Some(laminas) =
                stack_laminas(laminates, stack, &distributions, owner.reference_y_m)
            else {
                continue;
            };
            let layers: Vec<Lamina> = laminas.iter().map(|(l, _)| *l).collect();
            let abd = laminate::abd(&layers);
            let areal_mass = laminas
                .iter()
                .map(|(l, density)| l.thickness_mm * density)
                .sum::<f64>();
            let plies = stack
                .layers
                .iter()
                .zip(&laminas)
                .map(|(layer, (lamina, _))| {
                    let ply_t = layer
                        .ply
                        .as_deref()
                        .and_then(|n| ply_index(laminates, n))
                        .map(|i| laminates.ply_materials[i].ply_thickness_mm);
                    PlyRow {
                        material: layer
                            .ply
                            .clone()
                            .or_else(|| layer.core.clone())
                            .unwrap_or_default(),
                        kind: if layer.ply.is_some() { "ply" } else { "core" }.into(),
                        angle_deg: layer.angle_deg,
                        plies: ply_t.map(|t| lamina.thickness_mm / t),
                        thickness_mm: lamina.thickness_mm,
                        thickness_distribution: layer.thickness_distribution,
                        fixed: layer.fixed,
                    }
                })
                .collect();
            reports.push(ZoneReport {
                component: owner.key.clone(),
                zone: zone.name.clone(),
                label: zone.label.clone(),
                shell: zone.shell,
                stack: stack.name.clone(),
                construction: construction(stack),
                reference_y_m: owner.reference_y_m,
                plies,
                thickness_mm: abd.thickness_mm,
                // t [mm] * rho [g/cm^3] = kg/m^2
                areal_mass_kg_per_m2: areal_mass,
                abd: AbdOut::new(&abd),
            });
        }
    }
    reports
}

/// Diagnostics of the zones: unbalanced or unsymmetric stacks (info).
pub fn zone_checks(reports: &[ZoneReport]) -> Vec<CheckDiagnostic> {
    /// Coupling ratios below this value count as symmetric / balanced [-]
    /// (rounding of the summation only).
    const SYMMETRY_NOISE: f64 = 1e-9;
    let mut out = Vec::new();
    for report in reports {
        let zone = format!("Zone {} (Schale {})", report.zone, report.shell);
        if report.abd.shear_extension_ratio > SYMMETRY_NOISE {
            out.push(CheckDiagnostic {
                severity: CheckSeverity::Info,
                component: report.component.clone(),
                check: "layup_balance".into(),
                message: format!(
                    "{zone}: Stapel {} ist nicht ausgeglichen (|A16|/A11 = {:.3}); die Schnittrechnung verschmiert jede Lagengruppe als ±θ",
                    report.stack, report.abd.shear_extension_ratio
                ),
            });
        }
    }
    out
}

/// Difference of the two thicknesses of a ply group [mm] from which a short
/// table is reported ([`distribution_range_checks`]): a micrometre, far below a
/// ply and above the rounding of the table values. Larger values hide a table
/// that ends a little before the last station.
const DISTRIBUTION_DIFFERENCE_MM: f64 = 1e-3;

/// Computed stations a thickness distribution of a stack does not cover: beyond
/// the ends of its table the section analysis (LIVT card) goes straight on with
/// the last interval, the lay-up ([`distribution_value`]: buckling, ply check,
/// damage tolerance) keeps the end value. `stations`: owner key and the
/// positions of its sections [m], also of those that could not be solved. One
/// error per table, with the station of the largest difference.
pub fn distribution_range_checks(
    project: &Project,
    stations: &[(String, Vec<f64>)],
) -> Vec<CheckDiagnostic> {
    let mut out = Vec::new();
    let Some(laminates) = &project.laminates else {
        return out;
    };
    for owner in zone_owners(project) {
        let positions = stations
            .iter()
            .filter(|(key, _)| *key == owner.key)
            .flat_map(|(_, positions)| positions);
        let positions: Vec<f64> = positions.copied().collect();
        for (index, table) in linear_distributions(owner.structure)
            .into_iter()
            .enumerate()
        {
            let number = index as i64 + 1;
            let zones: Vec<&str> = owner
                .zones
                .iter()
                .filter(|zone| {
                    stack(laminates, &zone.stack).is_some_and(|s| {
                        let mut layers = s.layers.iter();
                        layers.any(|l| l.thickness_distribution == Some(number))
                    })
                })
                .map(|zone| zone.name.as_str())
                .collect();
            let (Some(first), Some(last)) = (table.first(), table.last()) else {
                continue;
            };
            if zones.is_empty() {
                continue;
            }
            let pairs: Vec<f64> = table.iter().flat_map(|p| [p.y_m, p.value]).collect();
            let largest = positions
                .iter()
                .filter_map(|&y| {
                    let section = crate::section::tables::interpolate_pairs(&pairs, y);
                    let wall = distribution_value(table, y)?;
                    Some((y, section, wall))
                })
                .filter(|(_, section, wall)| (section - wall).abs() > DISTRIBUTION_DIFFERENCE_MM)
                .max_by(|a, b| (a.1 - a.2).abs().total_cmp(&(b.1 - b.2).abs()));
            if let Some((y, section, wall)) = largest {
                out.push(CheckDiagnostic {
                    severity: CheckSeverity::Error,
                    component: owner.key.clone(),
                    check: "distribution_range".into(),
                    message: format!(
                        "LIVT {number} (Zonen {}) reicht von y = {} bis {} m und deckt nicht alle gerechneten Schnitte: bei y = {y:.3} m rechnet der Schnitt mit {section:.3} mm, Beulen, Lagen und Schadenstoleranz mit {wall:.3} mm; Tabelle bis zum letzten Schnitt ergänzen",
                        zones.join(", "),
                        first.y_m,
                        last.y_m
                    ),
                });
            }
        }
    }
    out
}

/// Reports every name that occurs more than once.
fn unique(names: Vec<&str>, path: &str, error: &mut dyn FnMut(String, String)) {
    let mut seen = std::collections::BTreeSet::new();
    for name in names {
        if !seen.insert(name) {
            error(path.into(), format!("name \"{name}\" is used twice"));
        }
    }
}

/// The named cap profile `name`.
pub fn section_profile<'a>(laminates: &'a Laminates, name: &str) -> Option<&'a SectionProfile> {
    laminates.profiles.iter().find(|p| p.name == name)
}

impl Project {
    /// The cross-section of a sill longeron, its own or the named one; None:
    /// a flat rectangle (or an unknown name, an input error).
    pub fn sill_profile<'a>(&'a self, sill: &'a SillLongeron) -> Option<&'a CapProfile> {
        sill.profile.as_ref().or_else(|| {
            let name = sill.profile_name.as_deref()?;
            Some(&section_profile(self.laminates.as_ref()?, name)?.profile)
        })
    }
}

/// Path of the named cap profiles in the project file.
const PROFILES_PATH: &str = "laminates.profiles";

/// The named cap profiles.
fn validate_profiles(laminates: &Laminates, error: &mut dyn FnMut(String, String)) {
    let names = laminates.profiles.iter().map(|p| p.name.as_str());
    unique(names.collect(), PROFILES_PATH, error);
    for (i, definition) in laminates.profiles.iter().enumerate() {
        let path = format!("{PROFILES_PATH}[{i}]");
        if definition.name.trim().is_empty() {
            error(format!("{path}.name"), "Name fehlt".into());
        }
        if definition.width_m.is_some_and(|w| w.is_nan() || w <= 0.0) {
            error(format!("{path}.width_m"), "muss größer als 0 sein".into());
        }
        if let Some(name) = &definition.stack {
            if stack(laminates, name).is_none() {
                let message = format!("Lagenaufbau „{name}“ nicht in laminates.stacks");
                error(format!("{path}.stack"), message);
            }
        }
        let path = format!("{path}.profile");
        validate_profile_values(laminates, &definition.profile, &path, error);
    }
}

/// The values of a named cap profile. A profile at the sill longeron itself
/// need not keep these rules: such files load today.
pub(super) fn validate_profile_values(
    laminates: &Laminates,
    profile: &CapProfile,
    path: &str,
    error: &mut dyn FnMut(String, String),
) {
    let path = |key: &str| format!("{path}.{key}");
    if profile.shape != ProfileShape::Rectangle && profile.flange_width_m.is_none() {
        let message = "fehlt: „angle“ und „hat“ brauchen eine Flanschbreite";
        error(path("flange_width_m"), message.into());
    }
    for (key, width) in [
        ("flange_width_m", profile.flange_width_m),
        ("crown_width_m", profile.crown_width_m),
    ] {
        if width.is_some_and(|w| w.is_nan() || w <= 0.0) {
            error(path(key), "muss größer als 0 sein".into());
        }
    }
    let height = profile.effective_wall_height_m;
    if height.is_some_and(|h| h.is_nan() || h < 0.0) {
        let message = "darf nicht negativ sein";
        error(path("effective_wall_height_m"), message.into());
    }
    if let Some(name) = &profile.flange_stack {
        if stack(laminates, name).is_none() {
            let message = format!("Lagenaufbau „{name}“ nicht in laminates.stacks");
            error(path("flange_stack"), message);
        }
    }
    if let Some(name) = &profile.crippling_curve {
        if !laminates.crippling_curves.iter().any(|c| c.name == *name) {
            let message = format!("Kurve „{name}“ nicht in laminates.crippling_curves");
            error(path("crippling_curve"), message);
        }
    }
}

/// The names of cap profiles at the sill longerons.
fn validate_profile_names(project: &Project, laminates: &Laminates, errors: &mut Vec<InputError>) {
    let cutouts = project.components.fuselage.iter().flat_map(|f| &f.cutouts);
    for (i, cutout) in cutouts.enumerate() {
        let Some(sill) = &cutout.sill_longeron else {
            continue;
        };
        let Some(name) = &sill.profile_name else {
            continue;
        };
        let path = format!("components.fuselage.cutouts[{i}].sill_longeron.profile_name");
        if sill.profile.is_some() {
            let message = "nur eines von beiden: profile oder profile_name";
            errors.push(InputError::new(path.as_str(), message));
        }
        if section_profile(laminates, name).is_none() {
            let message = format!("Gurtprofil „{name}“ nicht in {PROFILES_PATH}");
            errors.push(InputError::new(path, message));
        }
    }
}

/// Semantic rules of the laminates and zones.
pub fn validate(project: &Project, errors: &mut Vec<InputError>) {
    let empty = Laminates::default();
    let laminates = project.laminates.as_ref().unwrap_or(&empty);
    validate_laminates(laminates, errors);
    validate_profile_names(project, laminates, errors);
    validate_zones(project, laminates, errors);
}

/// A core that carries load in its plane limits the smeared wall of the section
/// check. Without strengths its allowable would be 0 and the wall not checked at
/// all: no such core may stand in a stack.
pub(super) fn core_lacks_strengths(core: &CoreMaterial) -> bool {
    let in_plane = core.e_in_plane_mpa > 0.0 || core.g_in_plane_mpa > 0.0;
    in_plane && core.shear_strength_yz_mpa.is_none() && core.compressive_strength_mpa.is_none()
}

/// Semantic rules of the ply materials, core materials, stacks and named cap
/// profiles alone (paths below `laminates`); shared by the project and the
/// material library files ([`super::library`]).
pub fn validate_laminates(laminates: &Laminates, errors: &mut Vec<InputError>) {
    super::environment::validate_conditions(laminates, errors);
    let mut error = |path: String, message: String| errors.push(InputError::new(path, message));
    let base = "laminates";
    unique(
        laminates
            .ply_materials
            .iter()
            .map(|p| p.name.as_str())
            .collect(),
        "laminates.ply_materials",
        &mut error,
    );
    unique(
        laminates
            .core_materials
            .iter()
            .map(|p| p.name.as_str())
            .collect(),
        "laminates.core_materials",
        &mut error,
    );
    unique(
        laminates.stacks.iter().map(|p| p.name.as_str()).collect(),
        "laminates.stacks",
        &mut error,
    );
    validate_profiles(laminates, &mut error);
    for (i, ply) in laminates.ply_materials.iter().enumerate() {
        let path = format!("{base}.ply_materials[{i}]");
        if ply.name.chars().count() > MAX_PLY_NAME_LENGTH {
            error(
                format!("{path}.name"),
                format!("at most {MAX_PLY_NAME_LENGTH} characters"),
            );
        }
        if let Some(limit) = &ply.no_growth_strain {
            for (key, value) in [
                ("tension_microstrain", limit.tension_microstrain),
                ("compression_microstrain", limit.compression_microstrain),
            ] {
                if value.is_nan() || value <= 0.0 {
                    error(
                        format!("{path}.no_growth_strain.{key}"),
                        "must be > 0".into(),
                    );
                }
            }
        }
        // the base values, then every data set
        let sets = ply.conditions.iter().enumerate().map(|(k, c)| {
            let values = super::environment::ply_at(ply, &c.condition);
            (format!("{path}.conditions[{k}]"), values)
        });
        for (path, ply) in std::iter::once((path.clone(), Some(ply.clone()))).chain(sets) {
            let Some(ply) = ply else { continue };
            let s = &ply.strength;
            for (key, value) in [
                ("e1_mpa", ply.e1_mpa),
                ("e2_mpa", ply.e2_mpa),
                ("g12_mpa", ply.g12_mpa),
                ("density_g_per_cm3", ply.density_g_per_cm3),
                ("ply_thickness_mm", ply.ply_thickness_mm),
                ("strength.tension_1_mpa", s.tension_1_mpa),
                ("strength.compression_1_mpa", s.compression_1_mpa),
                ("strength.tension_2_mpa", s.tension_2_mpa),
                ("strength.compression_2_mpa", s.compression_2_mpa),
                ("strength.shear_12_mpa", s.shear_12_mpa),
            ] {
                if value.is_nan() || value <= 0.0 {
                    error(format!("{path}.{key}"), "must be > 0".into());
                }
            }
            // positive definite Q: nu12^2 < E1/E2
            if ply.nu12 < 0.0 || ply.e2_mpa > 0.0 && ply.nu12 * ply.nu12 >= ply.e1_mpa / ply.e2_mpa
            {
                error(
                    format!("{path}.nu12"),
                    "must be >= 0 and nu12^2 < e1/e2".into(),
                );
            }
        }
    }
    for (i, core) in laminates.core_materials.iter().enumerate() {
        let path = format!("{base}.core_materials[{i}]");
        if core.name.chars().count() > MAX_CORE_NAME_LENGTH {
            error(
                format!("{path}.name"),
                format!("at most {MAX_CORE_NAME_LENGTH} characters"),
            );
        }
        if core
            .adhesive_kg_per_m2
            .is_some_and(|m| m.is_nan() || m < 0.0)
        {
            error(format!("{path}.adhesive_kg_per_m2"), "must be >= 0".into());
        }
        let factors = &core.shear_strength_thickness_factors;
        if factors
            .iter()
            .any(|e| !(e.thickness_mm > 0.0 && e.factor > 0.0))
            || factors
                .windows(2)
                .any(|w| w[1].thickness_mm <= w[0].thickness_mm)
        {
            error(
                format!("{path}.shear_strength_thickness_factors"),
                "needs rising thicknesses and factors, all > 0".into(),
            );
        }
        let sets = core.conditions.iter().enumerate().map(|(k, c)| {
            let values = super::environment::core_at(core, &c.condition);
            (format!("{path}.conditions[{k}]"), values)
        });
        for (path, core) in std::iter::once((path.clone(), Some(core.clone()))).chain(sets) {
            let Some(core) = core else { continue };
            for (key, value) in [
                ("density_kg_per_m3", core.density_kg_per_m3),
                ("shear_modulus_xz_mpa", core.shear_modulus_xz_mpa),
                ("shear_modulus_yz_mpa", core.shear_modulus_yz_mpa),
            ] {
                if value.is_nan() || value <= 0.0 {
                    error(format!("{path}.{key}"), "must be > 0".into());
                }
            }
            for (key, value) in [
                ("e_in_plane_mpa", core.e_in_plane_mpa),
                ("g_in_plane_mpa", core.g_in_plane_mpa),
            ] {
                if value.is_nan() || value < 0.0 {
                    error(format!("{path}.{key}"), "must be >= 0".into());
                }
            }
            if core
                .shear_strength_xz_mpa
                .is_some_and(|v| v.is_nan() || v <= 0.0)
                || (core.shear_strength_xz_mpa.is_some() && core.shear_strength_yz_mpa.is_none())
            {
                error(
                    format!("{path}.shear_strength_xz_mpa"),
                    "must be > 0 and given together with shear_strength_yz_mpa".into(),
                );
            }
            if core_lacks_strengths(&core) {
                let stacks: Vec<&str> = laminates
                    .stacks
                    .iter()
                    .filter(|s| {
                        let mut cores = s.layers.iter().filter_map(|l| l.core.as_deref());
                        cores.any(|name| name == core.name)
                    })
                    .map(|s| s.name.as_str())
                    .collect();
                if !stacks.is_empty() {
                    error(
                        format!("{path}.compressive_strength_mpa"),
                        format!(
                            "core \"{}\" with e_in_plane_mpa or g_in_plane_mpa > 0 needs \
                             shear_strength_yz_mpa and compressive_strength_mpa: without them the \
                             section strength of the walls with stack {} is not checked",
                            core.name,
                            stacks.join(", ")
                        ),
                    );
                }
            }
            let pair = [
                ("shear_strength_yz_mpa", core.shear_strength_yz_mpa),
                ("compressive_strength_mpa", core.compressive_strength_mpa),
            ];
            if pair.iter().any(|(_, value)| value.is_some()) {
                for (key, value) in pair {
                    if !value.is_some_and(|v| v > 0.0) {
                        error(
                            format!("{path}.{key}"),
                            "give shear_strength_yz_mpa and compressive_strength_mpa together, both > 0"
                                .into(),
                        );
                    }
                }
            }
        }
    }
    let angle_ok = |a: f64| (-90.0..=90.0).contains(&a);
    for (i, stack) in laminates.stacks.iter().enumerate() {
        let path = format!("{base}.stacks[{i}]");
        if stack.layers.is_empty() {
            error(
                format!("{path}.layers"),
                "at least one layer is needed".into(),
            );
        }
        for (k, layer) in stack.layers.iter().enumerate() {
            let path = format!("{path}.layers[{k}]");
            match (&layer.ply, &layer.core) {
                (Some(name), None) => {
                    if ply_index(laminates, name).is_none() {
                        error(
                            format!("{path}.ply"),
                            format!("unknown ply material \"{name}\""),
                        );
                    }
                    match layer.angle_deg {
                        Some(a) if angle_ok(a) => {}
                        Some(_) => error(format!("{path}.angle_deg"), "must be in -90..90".into()),
                        None => error(format!("{path}.angle_deg"), "required for a ply".into()),
                    }
                    match (layer.count, layer.thickness_distribution) {
                        (Some(c), None) if c >= 1 => {}
                        (None, Some(n)) if n >= 1 => {}
                        _ => error(
                            format!("{path}.count"),
                            "give count (>= 1) or thickness_distribution (>= 1)".into(),
                        ),
                    }
                    if layer.thickness_mm.is_some() {
                        error(
                            format!("{path}.thickness_mm"),
                            "only for a core (plies: count or thickness_distribution)".into(),
                        );
                    }
                }
                (None, Some(name)) => {
                    if core_index(laminates, name).is_none() {
                        error(
                            format!("{path}.core"),
                            format!("unknown core material \"{name}\""),
                        );
                    }
                    if !layer.thickness_mm.is_some_and(|t| t > 0.0) {
                        error(
                            format!("{path}.thickness_mm"),
                            "required for a core, > 0".into(),
                        );
                    }
                    if layer.angle_deg.is_some_and(|a| !angle_ok(a)) {
                        error(format!("{path}.angle_deg"), "must be in -90..90".into());
                    }
                    if layer.count.is_some() || layer.thickness_distribution.is_some() {
                        error(
                            path.clone(),
                            "a core has only core, angle_deg and thickness_mm".into(),
                        );
                    }
                }
                _ => error(path.clone(), "give either ply or core".into()),
            }
        }
    }
}

/// Semantic rules of the zones of every component.
fn validate_zones(project: &Project, laminates: &Laminates, errors: &mut Vec<InputError>) {
    let mut error = |path: String, message: String| errors.push(InputError::new(path, message));
    for owner in zone_owners(project) {
        let distributions = linear_distributions(owner.structure);
        let explicit_shells: Vec<i64> = owner
            .structure
            .iter()
            .filter_map(|s| match s {
                Step::Shell(shell) => Some(shell.number),
                _ => None,
            })
            .collect();
        unique(
            owner.zones.iter().map(|z| z.name.as_str()).collect(),
            &format!("{}.layup_zones", owner.path),
            &mut error,
        );
        let mut shells = std::collections::BTreeSet::new();
        for (i, zone) in owner.zones.iter().enumerate() {
            let path = format!("{}.layup_zones[{i}]", owner.path);
            if !(1..=MAX_ZONE_SHELL).contains(&zone.shell) {
                error(
                    format!("{path}.shell"),
                    format!("must be in 1..{MAX_ZONE_SHELL}"),
                );
            } else if explicit_shells.contains(&zone.shell) || !shells.insert(zone.shell) {
                error(
                    format!("{path}.shell"),
                    format!("shell {} is given twice (zone or shell step)", zone.shell),
                );
            }
            match stack(laminates, &zone.stack) {
                None => error(
                    format!("{path}.stack"),
                    format!("unknown stack \"{}\"", zone.stack),
                ),
                Some(s) => {
                    for layer in &s.layers {
                        let core = layer.core.as_deref().and_then(|n| core_index(laminates, n));
                        let films = core.map_or(0.0, |k| {
                            BOND_LINES * film_thickness_mm(&laminates.core_materials[k])
                        });
                        if layer.thickness_mm.is_some_and(|t| t > 0.0 && t <= films) {
                            error(
                                format!("{path}.stack"),
                                format!(
                                    "stack \"{}\": the core is thinner than its two adhesive films ({films:.2} mm)",
                                    s.name
                                ),
                            );
                        }
                    }
                    // buckling, wrinkling and crimping know one core
                    if s.layers.iter().filter(|l| l.core.is_some()).count() > 1 {
                        error(
                            format!("{path}.stack"),
                            format!(
                                "stack \"{}\" has more than one core: only for pressure bulkheads",
                                s.name
                            ),
                        );
                    }
                    for (k, layer) in s.layers.iter().enumerate() {
                        let Some(n) = layer.thickness_distribution else {
                            continue;
                        };
                        if !owner.distributions_allowed {
                            error(
                                format!("{path}.stack"),
                                format!(
                                    "stack \"{}\" layer {k} uses a thickness distribution; this component has no linear distributions",
                                    s.name
                                ),
                            );
                        } else if usize::try_from(n).map_or(true, |n| n > distributions.len()) {
                            error(
                                format!("{path}.stack"),
                                format!(
                                    "stack \"{}\" layer {k}: linear distribution {n} does not exist (the structure has {})",
                                    s.name,
                                    distributions.len()
                                ),
                            );
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tolerance::{FLOAT_EXACT, ROUNDING_NOISE};

    #[test]
    fn core_shear_strength_over_thickness() {
        let text = include_str!("../../../../library/composites.json");
        let library = crate::project::library::from_json(text).unwrap();
        let core = library.core("nomex_hrh10_1_8_3_0").unwrap();
        let close = |t: f64, f: f64| assert!((core.shear_strength_factor(t) - f).abs() < 1e-12);
        close(5.0, 1.0);
        close(12.7, 1.0);
        close(19.05, 0.94); // halfway between 1 and 0.88
        close(100.0, 0.70);
        let foam = library.core("pvc_h60").unwrap();
        assert_eq!(foam.shear_strength_factor(50.0), 1.0);
    }

    #[test]
    fn core_shear_strength_in_both_directions() {
        let text = include_str!("../../../../library/composites.json");
        let core = |text: &str| {
            let library = crate::project::library::from_json(text).unwrap();
            library.core("nomex_hrh10_1_8_3_0").unwrap().clone()
        };
        let both = core(text);
        assert_eq!(both.shear_strengths_mpa(), Some([1.07, 0.59]));
        assert_eq!(both.smallest_shear_strength_mpa(), Some(0.59));
        // the single value of older files is the weaker one, holds for both
        // directions, and is read in the data sets as well
        let mut value: serde_json::Value = serde_json::from_str(text).unwrap();
        for c in value["laminates"]["core_materials"].as_array_mut().unwrap() {
            let former = |set: &mut serde_json::Value| {
                let set = set.as_object_mut().unwrap();
                set.remove("shear_strength_xz_mpa");
                let w = set.remove("shear_strength_yz_mpa").unwrap();
                set.insert("shear_strength_mpa".into(), w);
            };
            former(c);
            if let Some(sets) = c.get_mut("conditions") {
                sets.as_array_mut().unwrap().iter_mut().for_each(former);
            }
        }
        let former = core(&value.to_string());
        assert_eq!(former.shear_strengths_mpa(), Some([0.59, 0.59]));
        assert_eq!(former.conditions[0].shear_strength_yz_mpa, Some(0.53));
    }

    #[test]
    fn angles() {
        assert_eq!(normalize_angle(135.0), -45.0);
        assert_eq!(normalize_angle(-90.0), 90.0);
        assert_eq!(normalize_angle(45.0), 45.0);
        assert_eq!(group_angle_text(45.0), "+-45");
        assert_eq!(group_angle_text(0.0), "0");
        assert_eq!(group_angle_text(90.0), "90");
    }

    fn fabric() -> PlyMaterial {
        PlyMaterial {
            name: "fabric".into(),
            label: None,
            source: None,
            form: PlyForm::Fabric,
            e1_mpa: 20_000.0,
            e2_mpa: 20_000.0,
            g12_mpa: 4_000.0,
            nu12: 0.15,
            density_g_per_cm3: 1.9,
            ply_thickness_mm: 0.2,
            strength: PlyStrengths {
                tension_1_mpa: 300.0,
                compression_1_mpa: 250.0,
                tension_2_mpa: 300.0,
                compression_2_mpa: 250.0,
                shear_12_mpa: 50.0,
            },
            no_growth_strain: None,
            conditions: Vec::new(),
        }
    }

    #[test]
    fn ply_group_smearing() {
        // fabric at 0: the pair of two equal 0 plies has E_x = E1,
        // G = G12; allowables = min(X_t, X_c) and S
        let m = ply_group_material(0, &fabric(), 0.0);
        assert!(
            (m.e_x_mpa / 20_000.0 - 1.0).abs() < FLOAT_EXACT,
            "{}",
            m.e_x_mpa
        );
        assert!((m.g_xy_mpa / 4_000.0 - 1.0).abs() < FLOAT_EXACT);
        assert!((m.sigma_allowable_mpa.unwrap() - 250.0).abs() < ROUNDING_NOISE);
        assert!((m.tau_allowable_mpa.unwrap() - 50.0).abs() < ROUNDING_NOISE);
        // at +-45: a single ply has 4/E45 = 1/E1 + 1/E2 + 1/G12 -
        // 2 nu12/E1 (Jones eq. 2.97); the balanced pair is at least as stiff
        // (equal for a fabric with E1 = E2: Q-bar16(45) = 0)
        let m45 = ply_group_material(0, &fabric(), 45.0);
        let single = 1.0 / ((2.0 / 20_000.0 + 1.0 / 4_000.0 - 0.3 / 20_000.0) / 4.0);
        assert!(
            m45.e_x_mpa >= single * (1.0 - ROUNDING_NOISE),
            "{} vs {single}",
            m45.e_x_mpa
        );
        // shear of the 45 pair: Q-bar66(45) = (Q11 + Q22 - 2 Q12)/4
        let q = ply_elastic(&fabric()).reduced_stiffness();
        let g45 = (q[0][0] + q[1][1] - 2.0 * q[0][1]) / 4.0;
        assert!((m45.g_xy_mpa - g45).abs() < FLOAT_EXACT * g45);
        // in shear the 45 plies are loaded along the fibres: tau_allow
        // well above S
        assert!(m45.tau_allowable_mpa.unwrap() > 50.0);
    }
}

/// Factors of a sill cap's shell for the profile elements outside the
/// wall (docs/PROJECT.md "Sill longerons"): the axial stiffness and the
/// mass of the cap run including the flanges, legs and crown smeared over
/// the cap height, as multiples of the run alone.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ProfileFactors {
    /// (EA_run + SUM E_xc t b) / EA_run [-], E_xc t = 1/a11 per stack.
    pub stiffness: f64,
    /// (m_run + SUM m b) / m_run [-] (areal masses).
    pub mass: f64,
}

/// Membrane stiffness per width 1/a11 [N/mm] and areal mass [kg/m^2] of a
/// stack (no thickness distributions).
fn stack_membrane(laminates: &Laminates, name: &str) -> Option<(f64, f64)> {
    let laminas = stack_laminas(laminates, stack(laminates, name)?, &[], 0.0)?;
    let layers: Vec<_> = laminas.iter().map(|(l, _)| *l).collect();
    let a = crate::laminate::invert3(&crate::laminate::abd(&layers).a)?;
    let areal = laminas.iter().map(|(l, rho)| l.thickness_mm * rho).sum();
    (a[0][0] > 0.0).then(|| (1.0 / a[0][0], areal))
}

/// The profile factors of the sill caps of zone `zone` with stack
/// `zone_stack` (the first cutout whose sill longeron uses the zone);
/// None without a sill longeron on the zone, a profile with elements
/// outside the wall or a computable stack.
pub fn sill_profile_factors(
    project: &Project,
    zone: &str,
    zone_stack: &str,
) -> Option<ProfileFactors> {
    let laminates = project.laminates.as_ref()?;
    let sill = project
        .components
        .fuselage
        .as_ref()?
        .cutouts
        .iter()
        .filter_map(|c| c.sill_longeron.as_ref())
        .find(|s| s.zone == zone)?;
    let profile = project.sill_profile(sill)?;
    let widths = profile.outside_widths_m(sill.width_m);
    if widths.is_empty() || sill.width_m <= 0.0 {
        return None;
    }
    let (cap_ea, cap_mass) = stack_membrane(laminates, zone_stack)?;
    let (flange_ea, flange_mass) = stack_membrane(
        laminates,
        profile.flange_stack.as_deref().unwrap_or(zone_stack),
    )?;
    let outside: f64 = widths.iter().sum();
    Some(ProfileFactors {
        stiffness: 1.0 + flange_ea * outside / (cap_ea * sill.width_m),
        mass: if cap_mass > 0.0 {
            1.0 + flange_mass * outside / (cap_mass * sill.width_m)
        } else {
            1.0
        },
    })
}

/// The SCHA step of a sill cap zone with its profile smeared in, and the
/// SCHI steps it needs: the zone's materials copied with the spanwise
/// modulus and the normal allowable times `factors.stiffness` (the
/// allowable strain is unchanged) and the density times `factors.mass`;
/// shear modulus, chordwise modulus and thickness unchanged (the
/// elements outside the wall carry no wall shear and do not change the
/// contour). Numbered from `first_number`; None if the zone's shell
/// cannot be generated.
pub fn sill_profile_shell_steps(
    project: &Project,
    zone: &LayupZone,
    factors: ProfileFactors,
    first_number: i64,
) -> Option<(Vec<Step>, Step)> {
    let Step::Shell(mut shell) = zone_shell_step(project, zone)? else {
        return None;
    };
    let generated = generated_materials(project);
    let mut used: Vec<i64> = Vec::new();
    for layer in &mut shell.layers {
        if layer.thickness_distribution.is_some() {
            return None;
        }
        let k = match used.iter().position(|m| *m == layer.material) {
            Some(k) => k,
            None => {
                used.push(layer.material);
                used.len() - 1
            }
        };
        layer.material = first_number + k as i64;
    }
    let steps: Vec<Step> = used
        .iter()
        .map(|&number| {
            let mut m = generated.get(usize::try_from(number - 1).ok()?)?.clone();
            m.name = format!("{} (sill profile)", m.name);
            m.e_x_mpa *= factors.stiffness;
            m.sigma_allowable_mpa = m.sigma_allowable_mpa.map(|s| s * factors.stiffness);
            m.density_g_per_cm3 *= factors.mass;
            Some(generated_material_step(project, &m))
        })
        .collect::<Option<_>>()?;
    shell.comment.push(format!(
        "Sill cap profile smeared in: axial stiffness x {:.4}, mass x {:.4} (materials {}..{})",
        factors.stiffness,
        factors.mass,
        first_number,
        first_number + used.len() as i64 - 1
    ));
    Some((steps, Step::Shell(shell)))
}
