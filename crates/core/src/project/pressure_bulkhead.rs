//! Pressure bulkheads (docs/PROJECT.md "Cabin pressure"): the bulkheads of
//! `components.fuselage.pressurization` that have a lay-up, checked under
//! the pressure alone ([`Pressurization::only_factor`] times the
//! differential pressure, LIMIT load).
//!
//! * Domed: sphere with the radius R, membrane load p R/2 in every
//!   direction, in TENSION: the pressure acts on the hollow side, the dome
//!   curves away from the cabin. The input does not state the direction; a
//!   dome that curves into the cabin is compressed and can buckle, which is
//!   not checked (info diagnostic).
//! * Flat: round plate with the radius a of the fuselage, simply supported
//!   at its edge, moment (3 + nu) p a^2/16 in the middle, shear force p a/2
//!   at the edge (S. Timoshenko, S. Woinowsky-Krieger, *Theory of Plates and
//!   Shells*, 2nd ed., 1959, §16). Besides the plies: wrinkling of the
//!   compressed face, its dimpling into the cells of a honeycomb and shear of
//!   the core. (No crimping: the plate carries no membrane load.) A stack may have several cores
//!   with plies between them: a thick core carries less shear stress
//!   ([`CoreMaterial::shear_strength_factor`]).
//!
//! Not covered: buckling of a dome that curves into the cabin, the joint to the shell with the ring under the edge of a
//! dome, beams on a flat bulkhead, passages.

use super::checks::{CheckDiagnostic, CheckSeverity};
use super::critical::{ComponentMargins, MarginCheck, MarginRecord};
use super::layup;
use super::model::*;
use super::pressurization::MPA_PER_KPA;
use crate::buckling::sandwich::{self, FaceStability};
use crate::laminate::{self, Lamina, PlyCheck};

/// Poisson's ratio in the plate moment [-]: a quasi-isotropic laminate;
/// from 0 to 0.3 the moment grows by 10 %.
const PLATE_POISSON: f64 = 0.3;

const MM_PER_M: f64 = 1000.0;

/// Load factors (to failure, relative to the LIMIT load) of one bulkhead.
#[derive(Clone, Debug, Default, PartialEq)]
struct LoadFactors {
    ply: Option<f64>,
    core_shear: Option<f64>,
    wrinkling: Option<f64>,
    dimpling: Option<f64>,
    /// Checks that could not be made (German, user-visible).
    not_evaluated: Vec<String>,
}

/// Dome of the radius `radius_mm` under the pressure `p` [MPa].
fn dome(layers: &[Lamina], p: f64, radius_mm: f64) -> LoadFactors {
    let n = 0.5 * p * radius_mm;
    LoadFactors {
        ply: laminate::first_ply_failure(layers, [n, n, 0.0], layup::SCHI_FAILURE_CRITERION),
        ..Default::default()
    }
}

/// Flat round plate of the radius `radius_mm` under the pressure `p` [MPa];
/// `honeycomb_coefficient`: `buckling.honeycomb_wrinkling_coefficient`.
fn plate(
    layers: &[Lamina],
    cores: &[(usize, &CoreMaterial)],
    p: f64,
    radius_mm: f64,
    honeycomb_coefficient: f64,
) -> LoadFactors {
    let moment = (3.0 + PLATE_POISSON) / 16.0 * p * radius_mm * radius_mm;
    // the stack does not say which face is on the cabin side
    let ply = [1.0, -1.0]
        .into_iter()
        .filter_map(|sign| {
            let m = sign * moment;
            PlyCheck::bending(layers, [m, m, 0.0], layup::SCHI_FAILURE_CRITERION)
        })
        .map(|(_, index)| 1.0 / index)
        .reduce(f64::min);
    let mut out = LoadFactors {
        ply,
        ..Default::default()
    };
    let shear = 0.5 * p * radius_mm;
    sandwich_checks(
        layers,
        cores,
        moment,
        shear,
        honeycomb_coefficient,
        &mut out,
    );
    out
}

/// Ply group of a sandwich (face, or the plies between two cores) as a thin
/// sheet in the plate bending.
struct Sheet {
    /// Smaller membrane modulus of both directions [MPa].
    modulus_mpa: f64,
    thickness_mm: f64,
    /// Middle of the group from the outer surface [mm].
    z_mm: f64,
}

/// Wrinkling and dimpling of the faces and shear of the cores of a plate with one or more
/// cores under the moment `moment` [N] and the shear force `shear` [N/mm].
/// The ply groups are thin sheets: D = sum E t e^2 with the distance e from
/// the neutral axis; the shear stress in a core is Q sum(E t e)/D over the
/// groups outside of it. With one core this is Q/d, M/d with the distance d
/// of the faces. Plies in the middle of two equal cores carry nothing of it;
/// they halve the thickness of a core, and with it its loss of strength.
///
/// For the wrinkling on a honeycomb they halve nothing: both faces wrinkle
/// against each other over all cores, and thin plies between them move along.
/// The cores are springs in series, sum t/E_c.
fn sandwich_checks(
    layers: &[Lamina],
    cores: &[(usize, &CoreMaterial)],
    moment: f64,
    shear: f64,
    honeycomb_coefficient: f64,
    out: &mut LoadFactors,
) {
    if cores.is_empty() {
        return;
    }
    let total = |l: &[Lamina]| l.iter().map(|l| l.thickness_mm).sum::<f64>();
    let starts = std::iter::once(0).chain(cores.iter().map(|(c, _)| c + 1));
    let ends = cores.iter().map(|(c, _)| *c).chain([layers.len()]);
    let sheets: Option<Vec<Sheet>> = starts
        .zip(ends)
        .map(|(start, end)| {
            let group = &layers[start..end];
            let thickness_mm = total(group);
            let modulus_mpa = if group.is_empty() {
                0.0 // two cores without plies between them
            } else {
                let e = laminate::abd(group).membrane_constants()?;
                e.e_x_mpa.min(e.e_y_mpa)
            };
            Some(Sheet {
                modulus_mpa,
                thickness_mm,
                z_mm: total(&layers[..start]) + 0.5 * thickness_mm,
            })
        })
        .collect();
    let Some(sheets) = sheets else { return };
    let stiffness = |s: &Sheet| s.modulus_mpa * s.thickness_mm;
    let neutral = sheets.iter().map(|s| stiffness(s) * s.z_mm).sum::<f64>()
        / sheets.iter().map(stiffness).sum::<f64>();
    let first_moment = |s: &Sheet| stiffness(s) * (s.z_mm - neutral);
    let bending: f64 = sheets
        .iter()
        .map(|s| first_moment(s) * (s.z_mm - neutral))
        .sum();
    // the shear at the edge is the same in every direction, so the weaker
    // strength (W) governs at any ribbon angle
    out.core_shear = cores
        .iter()
        .enumerate()
        .filter_map(|(k, (c, core))| {
            let outside: f64 = sheets[..=k].iter().map(first_moment).sum();
            let strength = core.smallest_shear_strength_mpa()?
                * core.shear_strength_factor(layers[*c].thickness_mm);
            Some(strength * bending / (shear * outside.abs()))
        })
        .reduce(f64::min);
    for (_, core) in cores {
        if core.smallest_shear_strength_mpa().is_none() {
            let note = format!(
                "Kernschub nicht bewertet: Kern {} ohne shear_strength_yz_mpa",
                core.name
            );
            if !out.not_evaluated.contains(&note) {
                out.not_evaluated.push(note);
            }
        }
    }
    // the two faces; plies between cores are held on both sides and lie near
    // the neutral axis
    let (first, last) = (cores[0], cores[cores.len() - 1]);
    let faces = [
        (&sheets[0], &layers[..first.0], first),
        (&sheets[sheets.len() - 1], &layers[last.0 + 1..], last),
    ];
    let compliance: Option<f64> = cores
        .iter()
        .map(|(c, core)| Some(layers[*c].thickness_mm / core.through_thickness_modulus_mpa()?))
        .sum();
    let without_modulus = cores
        .iter()
        .find(|(_, core)| core.through_thickness_modulus_mpa().is_none());
    // either face may be the compressed one: the stack does not say which
    // side the cabin is on
    let smaller = |a: Option<f64>, b: f64| Some(a.map_or(b, |a| a.min(b)));
    for (face, plies, (core_layer, core)) in faces {
        let stress = moment * first_moment(face).abs() / bending / face.thickness_mm;
        let Some(stability) = FaceStability::new(&laminate::abd(plies)) else {
            continue; // a face without stiffness has no result above
        };
        let core_shear = sandwich::turned_shear_moduli(
            core.shear_modulus_xz_mpa,
            core.shear_modulus_yz_mpa,
            layers[core_layer].angle_deg,
        );
        let mut missing = |check: &str, core: &CoreMaterial, field: &str| {
            let note = format!(
                "{check} nicht bewertet: Wabenkern {} ohne {field}",
                core.name
            );
            if !out.not_evaluated.contains(&note) {
                out.not_evaluated.push(note);
            }
        };
        // the middle of the plate is compressed equally in every direction, so
        // the direction with the smallest allowable counts
        let support = compliance
            .zip(core.through_thickness_modulus_mpa())
            .and_then(|(sum, modulus)| {
                core.face_support(core_shear, sum * modulus, honeycomb_coefficient)
            });
        match support {
            Some(support) => {
                let allowable = stability
                    .clone()
                    .with_wrinkling(&support)
                    .smallest_wrinkling();
                out.wrinkling = smaller(out.wrinkling, allowable / stress);
            }
            None => {
                let core = without_modulus.map_or(core, |(_, c)| *c);
                missing("Knittern", core, "e_through_thickness_mpa");
            }
        }
        match (core.kind, core.cell_size_mm) {
            (CoreKind::Honeycomb, Some(cell)) => {
                if let Some(allowable) = stability.with_dimpling(cell).dimpling_mpa() {
                    out.dimpling = smaller(out.dimpling, allowable / stress);
                }
            }
            (CoreKind::Honeycomb, None) => missing("Dimpling", core, "cell_size_mm"),
            (CoreKind::Foam, _) => {}
        }
    }
}

/// Margins and diagnostics of the bulkheads with a lay-up; a bulkhead
/// without one is named in a diagnostic.
pub fn evaluate(project: &Project) -> (Vec<ComponentMargins>, Vec<CheckDiagnostic>) {
    let (mut margins, mut notes) = (Vec::new(), Vec::new());
    let Some(fuselage) = &project.components.fuselage else {
        return (margins, notes);
    };
    let Some(pressurization) = &fuselage.pressurization else {
        return (margins, notes);
    };
    let factor = pressurization.only_factor();
    let p = factor * pressurization.max_differential_kpa * MPA_PER_KPA;
    let j = project.strength.safety_factor;
    let buckling = project.buckling.clone().unwrap_or_default();
    let honeycomb_coefficient = buckling.honeycomb_wrinkling_coefficient;
    for bulkhead in pressurization.bulkheads() {
        let component = format!("fuselage/{}", bulkhead.frame);
        let Some(frame) = fuselage.frames.iter().find(|f| f.name == bulkhead.frame) else {
            continue; // input error
        };
        let mut note = |severity, message| {
            notes.push(CheckDiagnostic {
                severity,
                component: component.clone(),
                check: "cabin_pressure".into(),
                message,
            });
        };
        let label = frame.label.as_deref().unwrap_or(&frame.name);
        let parts = bulkhead.stack.as_ref().and_then(|name| {
            let laminates = project.laminates.as_ref()?;
            let stack = layup::stack(laminates, name)?;
            let laminas = layup::stack_laminas(laminates, stack, &[], frame.x_m)?;
            let cores: Vec<_> = stack
                .layers
                .iter()
                .enumerate()
                .filter_map(|(i, l)| {
                    let core = layup::core_index(laminates, l.core.as_deref()?)?;
                    Some((i, &laminates.core_materials[core]))
                })
                .collect();
            let radius = fuselage.half_width_at(frame.x_m)?.max(
                fuselage
                    .height_at(frame.x_m)
                    .map(|h| 0.5 * (h.upper_m + h.lower_m))?,
            );
            Some((laminas, cores, radius))
        });
        let Some((laminas, cores, fuselage_radius)) = parts else {
            note(
                CheckSeverity::Info,
                format!("Druckspant „{label}“ ohne Lagenaufbau: nicht nachgewiesen"),
            );
            continue;
        };
        let layers: Vec<Lamina> = laminas.iter().map(|(l, _)| *l).collect();
        let (factors, area, shape) = match bulkhead.dome_radius_m {
            Some(r) => {
                let a = fuselage_radius.min(r);
                let height = r - (r * r - a * a).sqrt();
                (
                    dome(&layers, p, r * MM_PER_M),
                    std::f64::consts::TAU * r * height,
                    format!("gewölbt, Radius {r:.3} m"),
                )
            }
            None => (
                plate(
                    &layers,
                    &cores,
                    p,
                    fuselage_radius * MM_PER_M,
                    honeycomb_coefficient,
                ),
                std::f64::consts::PI * fuselage_radius * fuselage_radius,
                format!("eben, Radius {fuselage_radius:.3} m"),
            ),
        };
        // g/cm^3 x mm = kg/m^2
        let areal: f64 = laminas.iter().map(|(l, rho)| l.thickness_mm * rho).sum();
        note(
            CheckSeverity::Info,
            format!(
                "Druckspant „{label}“ ({shape}): Innendruck {factor:.2} Δp, Masse des Lagenaufbaus {:.2} kg",
                areal * area
            ),
        );
        for missing in &factors.not_evaluated {
            note(
                CheckSeverity::Info,
                format!("Druckspant „{label}“: {missing}"),
            );
        }
        if bulkhead.dome_radius_m.is_some() {
            note(
                CheckSeverity::Info,
                format!(
                    "Druckspant „{label}“: Zugmembran angenommen, die Kuppel wölbt sich von der \
                     Kabine weg; zur Kabine hin gewölbt wäre sie gedrückt, Beulen ist nicht \
                     nachgewiesen"
                ),
            );
        }
        let record = |check, load_factor: Option<f64>| {
            let (margin, sufficient) = super::buckling::margin(
                load_factor?,
                super::buckling::Criterion::Ultimate,
                j,
                project.strength.margin,
            );
            Some(MarginRecord {
                check,
                margin,
                sufficient,
                zone: bulkhead.stack.clone(),
                station_m: Some(frame.x_m),
                load_case_title: Some(format!("Innendruck {factor:.2} Δp allein")),
                environment: None,
            })
        };
        margins.push(ComponentMargins::from_parts(
            component.clone(),
            [
                record(MarginCheck::PlyStrength, factors.ply),
                record(MarginCheck::CoreShear, factors.core_shear),
            ],
            [
                record(MarginCheck::Wrinkling, factors.wrinkling),
                record(MarginCheck::Dimpling, factors.dimpling),
            ],
        ));
    }
    (margins, notes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::laminate::{PlyElastic, PlyStrength};

    const STRENGTH: f64 = 400.0;
    /// Coefficient of the honeycomb wrinkling form [-].
    const K: f64 = 0.60;

    fn layer(modulus: f64, thickness_mm: f64, strong: bool) -> Lamina {
        Lamina {
            elastic: PlyElastic::isotropic_without_poisson(modulus, 0.5 * modulus),
            strength: strong.then_some(PlyStrength {
                tension_1_mpa: STRENGTH,
                compression_1_mpa: STRENGTH,
                tension_2_mpa: STRENGTH,
                compression_2_mpa: STRENGTH,
                shear_12_mpa: STRENGTH,
            }),
            angle_deg: 0.0,
            thickness_mm,
        }
    }

    /// Sphere: sigma = p R/(2 t) in both directions.
    #[test]
    fn dome_of_one_ply() {
        let f = dome(&[layer(5.0e4, 1.0, true)], 0.1, 400.0);
        // sigma = 20 MPa in both directions: index = sigma/X
        assert!((f.ply.unwrap() - STRENGTH / 20.0).abs() < 1e-9);
    }

    /// Plate: solid laminate sigma = 6 M/t^2, sandwich sigma = M/(d t_f),
    /// core shear tau = p a/(2 d).
    #[test]
    fn flat_plate_by_hand() {
        let (p, a) = (0.05, 300.0);
        let m = 3.3 / 16.0 * p * a * a;
        let layers = vec![layer(5.0e4, 0.1, true); 100]; // 10 mm
        let f = plate(&layers, &[], p, a, K);
        // mid of the outermost 0.1 mm ply: 99 % of the edge stress
        let sigma = 6.0 * m / 100.0 * 0.99;
        assert!((f.ply.unwrap() * sigma / STRENGTH - 1.0).abs() < 1e-6);
        let core: CoreMaterial = serde_json::from_value(serde_json::json!({
            "name": "core", "kind": "honeycomb", "density_kg_per_m3": 48.0,
            "shear_modulus_xz_mpa": 40.0, "shear_modulus_yz_mpa": 24.0,
            "shear_strength_xz_mpa": 1.1, "shear_strength_yz_mpa": 0.6, "compressive_strength_mpa": 1.9,
            "shear_strength_thickness_factors": [
                {"thickness_mm": 12.7, "factor": 1.0}, {"thickness_mm": 25.4, "factor": 0.88}
            ],
            "e_through_thickness_mpa": 138.0, "cell_size_mm": 5.0
        }))
        .unwrap();
        let layers = [
            layer(5.0e4, 0.5, true),
            layer(1e-6, 19.5, false),
            layer(5.0e4, 0.5, true),
        ];
        let f = plate(&layers, &[(1, &core)], p, a, K);
        let sigma = m / (20.0 * 0.5);
        assert!((f.ply.unwrap() * sigma / STRENGTH - 1.0).abs() < 1e-3);
        assert!(
            (f.core_shear.unwrap() - 0.6 * 0.935_748_031_496_063 * 20.0 / (0.5 * p * a)).abs()
                < 1e-9
        );
        // honeycomb form 0.60 (50000 * 138 * 0.5/19.5)^(1/2) = 252.4 MPa, below
        // the solid one 0.5 (50000 * 138 * 24)^(1/3) = 274.6 MPa
        let wrinkling = |core_mm: f64| 0.60 * (5.0e4 * 138.0 * 0.5 / core_mm).sqrt() / sigma;
        assert!((f.wrinkling.unwrap() / wrinkling(19.5) - 1.0).abs() < 1e-9);
        // as a foam only the solid form
        let foam = CoreMaterial {
            kind: CoreKind::Foam,
            ..core.clone()
        };
        let solid = 0.5 * (5.0e4 * 138.0 * 24.0_f64).cbrt() / sigma;
        let g = plate(&layers, &[(1, &foam)], p, a, K);
        assert!((g.wrinkling.unwrap() / solid - 1.0).abs() < 1e-9);
        // dimpling, nu = 0: 2 E (t/s)^2 = 2 * 50000 * 0.1^2 = 1000 MPa
        assert!((f.dimpling.unwrap() * sigma / 1000.0 - 1.0).abs() < 1e-9);
        assert!(f.not_evaluated.is_empty());
        // inner face of 0.2 mm: the same force M/d in it, d = 19.85 mm,
        // stress M/(d t), 2 E (t/s)^2 = 100000 * 0.04^2 = 160 MPa
        let thin = [layers[0], layers[1], layer(5.0e4, 0.2, true)];
        let g = plate(&thin, &[(1, &core)], p, a, K);
        let sigma_inner = m / (19.85 * 0.2);
        assert!((g.dimpling.unwrap() * sigma_inner / 160.0 - 1.0).abs() < 1e-9);
        // values missing: named once for both faces, not left out silently
        let incomplete = CoreMaterial {
            e_through_thickness_mpa: None,
            cell_size_mm: None,
            shear_strength_xz_mpa: None,
            shear_strength_yz_mpa: None,
            ..core.clone()
        };
        let g = plate(&layers, &[(1, &incomplete)], p, a, K);
        assert_eq!((g.wrinkling, g.dimpling, g.core_shear), (None, None, None));
        assert_eq!(
            g.not_evaluated,
            [
                "Kernschub nicht bewertet: Kern core ohne shear_strength_yz_mpa",
                "Knittern nicht bewertet: Wabenkern core ohne e_through_thickness_mpa",
                "Dimpling nicht bewertet: Wabenkern core ohne cell_size_mm",
            ]
        );
        // two cores of the same total thickness with plies in the middle:
        // the plies carry no bending, both cores the shear Q/d; each core is
        // below 12.7 mm, so the full strength holds
        let layers = [
            layer(5.0e4, 0.5, true),
            layer(1e-6, 9.5, false),
            layer(5.0e4, 0.5, true),
            layer(1e-6, 9.5, false),
            layer(5.0e4, 0.5, true),
        ];
        let f = plate(&layers, &[(1, &core), (3, &core)], p, a, K);
        assert!((f.core_shear.unwrap() - 0.6 * 20.0 / (0.5 * p * a)).abs() < 1e-9);
        // the plies in the middle do not support the faces: both cores count
        assert!((f.wrinkling.unwrap() / wrinkling(19.0) - 1.0).abs() < 1e-9);
        // the second core half as stiff: 9.5 + 2 * 9.5 mm of the first one
        // under the outer face; under the inner one half the modulus with 14.25
        // mm, the same spring
        let soft = CoreMaterial {
            e_through_thickness_mpa: Some(69.0),
            ..core.clone()
        };
        let f = plate(&layers, &[(1, &core), (3, &soft)], p, a, K);
        assert!((f.wrinkling.unwrap() / wrinkling(28.5) - 1.0).abs() < 1e-9);
        // one core without its modulus: named, neither face evaluated
        let f = plate(&layers, &[(1, &core), (3, &incomplete)], p, a, K);
        assert_eq!(f.wrinkling, None);
        let named = |n: &String| n.starts_with("Knittern nicht bewertet");
        assert_eq!(f.not_evaluated.iter().filter(|n| named(n)).count(), 1);
    }

    /// Values of [`with_bulkheads`]: largest differential [kPa], factor of
    /// the pressure-only case, half width and (smaller) half height of the
    /// fuselage [m], radius of the dome [m].
    const DIFFERENTIAL_KPA: f64 = 50.0;
    const ONLY_FACTOR: f64 = 1.2;
    const HALF_WIDTH_M: f64 = 0.6;
    const HALF_HEIGHT_M: f64 = 0.45;
    const DOME_RADIUS_M: f64 = 0.8;
    /// Plies of 0.1 mm of both bulkheads: 10 mm.
    const PLIES: usize = 100;

    /// The public Starship example with a fuselage of constant cross section,
    /// a flat forward and a domed aft bulkhead of the same solid laminate.
    fn with_bulkheads() -> Project {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/starship/STARSHIP_PROJECT.json");
        let mut project =
            crate::project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
        project.strength.safety_factor = 1.5;
        project.strength.margin = MarginSetting::Rf;
        let laminates = project.laminates.as_mut().unwrap();
        laminates.ply_materials.push(
            serde_json::from_value(serde_json::json!({
                "name": "test_ply", "form": "fabric",
                "e1_mpa": 5.0e4, "e2_mpa": 5.0e4, "g12_mpa": 2.5e4, "nu12": 0.0,
                "density_g_per_cm3": 1.5, "ply_thickness_mm": 0.1,
                "strength": {
                    "tension_1_mpa": STRENGTH, "compression_1_mpa": STRENGTH,
                    "tension_2_mpa": STRENGTH, "compression_2_mpa": STRENGTH,
                    "shear_12_mpa": STRENGTH
                }
            }))
            .unwrap(),
        );
        let ply = serde_json::json!({"ply": "test_ply", "angle_deg": 0.0, "count": 1});
        laminates.stacks.push(
            serde_json::from_value(serde_json::json!({
                "name": "test_solid", "layers": vec![ply; PLIES]
            }))
            .unwrap(),
        );
        let fuselage = project.components.fuselage.as_mut().unwrap();
        for point in &mut fuselage.half_width {
            point.half_width_m = HALF_WIDTH_M;
        }
        for point in &mut fuselage.height {
            (point.upper_m, point.lower_m) = (Some(HALF_HEIGHT_M), Some(HALF_HEIGHT_M));
        }
        let pressurization = fuselage.pressurization.as_mut().unwrap();
        pressurization.max_differential_kpa = DIFFERENTIAL_KPA;
        pressurization.pressure_only_factor = Some(ONLY_FACTOR);
        for bulkhead in pressurization.bulkheads_mut() {
            bulkhead.stack = Some("test_solid".into());
            bulkhead.dome_radius_m = None;
        }
        pressurization.aft_bulkhead.dome_radius_m = Some(DOME_RADIUS_M);
        project
    }

    /// Ply margins of the forward (flat) and the aft (domed) bulkhead.
    fn ply_margins(project: &Project) -> [f64; 2] {
        let (margins, _) = evaluate(project);
        assert_eq!(margins.len(), 2);
        [0, 1].map(|i| {
            let record = margins[i].strength.as_ref().unwrap();
            assert_eq!(record.check, MarginCheck::PlyStrength);
            record.margin
        })
    }

    fn assert_margins(project: &Project, expected: [f64; 2]) {
        let margins = ply_margins(project);
        for (margin, expected) in margins.into_iter().zip(expected) {
            assert!(
                (margin / expected - 1.0).abs() < 1e-6,
                "{margin} {expected}"
            );
        }
    }

    /// Margins of a project by hand, p = 1.2 * 50 kPa = 0.06 MPa:
    /// * flat, a = 600 mm (the larger half axis), t = 10 mm:
    ///   M = 3.3/16 * 0.06 * 600^2 = 4455 N, 6 M/t^2 = 267.3 MPa at the
    ///   surface, 99 % of it in the middle of the outermost 0.1 mm ply:
    ///   264.627 MPa, RF = 400/264.627/1.5,
    /// * dome, R = 800 mm: p R/(2 t) = 2.4 MPa, RF = 400/2.4/1.5.
    #[test]
    fn margins_of_a_project_by_hand() {
        let expected = [400.0 / 264.627 / 1.5, 400.0 / 2.4 / 1.5];
        assert_margins(&with_bulkheads(), expected);
        // MoS = RF - 1
        let mut project = with_bulkheads();
        project.strength.margin = MarginSetting::Mos;
        assert_margins(&project, expected.map(|rf| rf - 1.0));
    }

    /// Only the domed bulkhead gets the note on the direction of its curvature.
    #[test]
    fn dome_names_the_assumed_curvature() {
        let (_, notes) = evaluate(&with_bulkheads());
        let named = |n: &&CheckDiagnostic| n.message.contains("wölbt sich von der Kabine weg");
        let named: Vec<_> = notes.iter().filter(named).collect();
        assert_eq!(named.len(), 1);
        assert_eq!(named[0].severity, CheckSeverity::Info);
        let fuselage = with_bulkheads().components.fuselage.unwrap();
        let aft = fuselage.pressurization.unwrap().aft_bulkhead.frame;
        assert_eq!(named[0].component, format!("fuselage/{aft}"));
    }

    /// Stress proportional to p; to a^2 (plate) and R (dome); the safety
    /// factor divides once; without an entered factor 1.33 applies.
    #[test]
    fn margins_of_a_project_scale_with_the_input() {
        let [flat, dome] = ply_margins(&with_bulkheads());
        let changed = |change: fn(&mut Project)| {
            let mut project = with_bulkheads();
            change(&mut project);
            project
        };
        fn pressurization(project: &mut Project) -> &mut Pressurization {
            let fuselage = project.components.fuselage.as_mut().unwrap();
            fuselage.pressurization.as_mut().unwrap()
        }
        let p = changed(|p| pressurization(p).max_differential_kpa *= 2.0);
        assert_margins(&p, [flat / 2.0, dome / 2.0]);
        let p = changed(|p| pressurization(p).pressure_only_factor = Some(2.0 * ONLY_FACTOR));
        assert_margins(&p, [flat / 2.0, dome / 2.0]);
        let p = changed(|p| pressurization(p).pressure_only_factor = None);
        let ratio = ONLY_FACTOR / 1.33;
        assert_margins(&p, [flat * ratio, dome * ratio]);
        let p = changed(|p| p.strength.safety_factor = 3.0);
        assert_margins(&p, [flat / 2.0, dome / 2.0]);
        let p = changed(|p| pressurization(p).aft_bulkhead.dome_radius_m = Some(1.6));
        assert_margins(&p, [flat, dome / 2.0]);
        // the half height becomes the larger half axis: twice the radius
        let p = changed(|p| {
            for point in &mut p.components.fuselage.as_mut().unwrap().height {
                (point.upper_m, point.lower_m) = (Some(1.3), Some(1.1));
            }
        });
        assert_margins(&p, [flat / 4.0, dome]);
    }
}
