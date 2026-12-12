//! Pressure bulkheads (docs/PROJECT.md "Cabin pressure"): the bulkheads of
//! `components.fuselage.pressurization` that have a lay-up, checked under
//! the pressure alone ([`Pressurization::only_factor`] times the
//! differential pressure, LIMIT load).
//!
//! * Domed: sphere with the radius R, membrane load p R/2 in every
//!   direction.
//! * Flat: round plate with the radius a of the fuselage, simply supported
//!   at its edge, moment (3 + nu) p a^2/16 in the middle, shear force p a/2
//!   at the edge (S. Timoshenko, S. Woinowsky-Krieger, *Theory of Plates and
//!   Shells*, 2nd ed., 1959, §16). Besides the plies: wrinkling of the
//!   compressed face and shear of the core.
//!
//! Not covered: the joint to the shell with the ring under the edge of a
//! dome, beams on a flat bulkhead, passages.

use super::checks::{CheckDiagnostic, CheckSeverity};
use super::critical::{ComponentMargins, MarginCheck, MarginRecord};
use super::layup;
use super::model::*;
use super::pressurization::MPA_PER_KPA;
use crate::buckling::sandwich;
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
}

/// Dome of the radius `radius_mm` under the pressure `p` [MPa].
fn dome(layers: &[Lamina], p: f64, radius_mm: f64) -> LoadFactors {
    let n = 0.5 * p * radius_mm;
    LoadFactors {
        ply: laminate::first_ply_failure(layers, [n, n, 0.0], layup::SCHI_FAILURE_CRITERION),
        ..Default::default()
    }
}

/// Flat round plate of the radius `radius_mm` under the pressure `p` [MPa].
fn plate(
    layers: &[Lamina],
    core: Option<(usize, &CoreMaterial)>,
    p: f64,
    radius_mm: f64,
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
    if let Some((c, core)) = core {
        let faces = [&layers[..c], &layers[c + 1..]];
        let t = faces.map(|f| f.iter().map(|l| l.thickness_mm).sum::<f64>());
        let distance = layers[c].thickness_mm + 0.5 * (t[0] + t[1]);
        out.core_shear = core
            .shear_strength_mpa
            .map(|s| s * distance / (0.5 * p * radius_mm));
        let shear = core.shear_modulus_xz_mpa.min(core.shear_modulus_yz_mpa);
        let modulus = core.e_through_thickness_mpa.or(match core.kind {
            CoreKind::Foam => Some(2.0 * (1.0 + sandwich::FOAM_POISSON) * shear),
            CoreKind::Honeycomb => None,
        });
        out.wrinkling = modulus.and_then(|e_c| {
            faces
                .iter()
                .zip(t)
                .filter_map(|(face, t)| {
                    let e = laminate::abd(face).membrane_constants()?;
                    let allowable =
                        sandwich::wrinkling_stress(e.e_x_mpa.min(e.e_y_mpa), e_c, shear);
                    Some(allowable * t * distance / moment)
                })
                .reduce(f64::min)
        });
    }
    out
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
            let core = stack.layers.iter().enumerate().find_map(|(i, l)| {
                let core = layup::core_index(laminates, l.core.as_deref()?)?;
                Some((i, &laminates.core_materials[core]))
            });
            let radius = fuselage.half_width_at(frame.x_m)?.max(
                fuselage
                    .height_at(frame.x_m)
                    .map(|h| 0.5 * (h.upper_m + h.lower_m))?,
            );
            Some((laminas, core, radius))
        });
        let Some((laminas, core, fuselage_radius)) = parts else {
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
                plate(&layers, core, p, fuselage_radius * MM_PER_M),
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
            record(MarginCheck::Wrinkling, factors.wrinkling),
        ));
    }
    (margins, notes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::laminate::{PlyElastic, PlyStrength};

    const STRENGTH: f64 = 400.0;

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
        let f = plate(&layers, None, p, a);
        // mid of the outermost 0.1 mm ply: 99 % of the edge stress
        let sigma = 6.0 * m / 100.0 * 0.99;
        assert!((f.ply.unwrap() * sigma / STRENGTH - 1.0).abs() < 1e-6);
        let core: CoreMaterial = serde_json::from_value(serde_json::json!({
            "name": "core", "kind": "honeycomb", "density_kg_per_m3": 48.0,
            "shear_modulus_xz_mpa": 40.0, "shear_modulus_yz_mpa": 24.0,
            "shear_strength_mpa": 0.6, "compressive_strength_mpa": 1.9,
            "e_through_thickness_mpa": 138.0
        }))
        .unwrap();
        let layers = [
            layer(5.0e4, 0.5, true),
            layer(1e-6, 19.5, false),
            layer(5.0e4, 0.5, true),
        ];
        let f = plate(&layers, Some((1, &core)), p, a);
        let sigma = m / (20.0 * 0.5);
        assert!((f.ply.unwrap() * sigma / STRENGTH - 1.0).abs() < 1e-3);
        assert!((f.core_shear.unwrap() - 0.6 * 20.0 / (0.5 * p * a)).abs() < 1e-9);
        let wrinkling = sandwich::wrinkling_stress(5.0e4, 138.0, 24.0) / sigma;
        assert!((f.wrinkling.unwrap() / wrinkling - 1.0).abs() < 1e-9);
    }
}
