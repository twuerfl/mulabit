//! Cabin pressure in the fuselage shell (docs/PROJECT.md "Cabin
//! pressure").
//!
//! The differential pressure `components.fuselage.pressurization` acts
//! between the forward and the aft pressure bulkhead. Load states of every
//! cross section there (14 CFR 23.365, LIMIT loads):
//!
//! * (a) every load case without and with the largest differential (the
//!   stresses are linear in the pressure, so the extremes of "zero up to
//!   the maximum" lie at its ends),
//! * (d) the differential times [`DEFAULT_PRESSURE_ONLY_FACTOR`] alone,
//!   without any other load.
//!
//! Membrane loads by the vessel formula with the radius r of the cross
//! section (its larger half extent): around the circumference N_y = p r,
//! along the fuselage N_x = p r/2, the same everywhere on the shell.
//!
//! The plies do not share the hoop load by their stiffness alone. The wall
//! moves outwards by one displacement w, so the hoop strain w/r_k of a ply
//! falls with its radius r_k; and the outer face of a sandwich gets its
//! load through the core, which is compressed by it, so the outer face
//! moves less than the inner one ([`hoop_strain_factors`]).
//!
//! Not covered: bending of the wall at frames, bulkheads, windows and
//! doors, bending of a cross section that is not round, flat bulkheads and
//! floors (the floor of the carry-through also shifts the longitudinal
//! load). The section check and the buckling check use the load cases
//! without pressure: the pressure pulls on the shell, which only raises the
//! buckling load.

use super::buckling::{self, Cut};
use super::checks::{CheckDiagnostic, CheckSeverity};
use super::layup;
use super::model::*;
use super::summary::DeckRun;
use crate::consts::{CM_PER_M, MM_PER_CM};
use crate::input::json::InputError;
use crate::laminate::{self, Lamina, PlyCheck};
use crate::tolerance::DERIVED_POSITION_M;

/// kPa to MPa (= N/mm^2).
pub(super) const MPA_PER_KPA: f64 = 1e-3;

/// Difference of the half axes of a cross section, relative to the larger
/// one, above which the missing ring bending is reported [-]. A choice: at
/// 2 % the ring moment p (a^2 - b^2)/4 is about 1 % of p r^2.
const ROUND_TOLERANCE: f64 = 0.02;

/// Pressure state of one cross section at the differential pressure.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct SectionPressure {
    /// Factor of the pressure-only case.
    pub only_factor: f64,
    /// Radius of the shell [mm].
    pub radius_mm: f64,
    /// Longitudinal load p r/2 and hoop load p r [N/mm].
    pub nx: f64,
    pub ny: f64,
}

impl SectionPressure {
    /// Vessel formula for the pressure `p` [MPa].
    fn new(p: f64, radius_mm: f64, only_factor: f64) -> Self {
        SectionPressure {
            only_factor,
            radius_mm,
            nx: 0.5 * p * radius_mm,
            ny: p * radius_mm,
        }
    }
}

/// x range between the pressure bulkheads [m]; None without
/// pressurization or with an unknown frame.
fn range_m(fuselage: &Fuselage) -> Option<(f64, f64)> {
    let p = fuselage.pressurization.as_ref()?;
    let x = |name: &str| {
        fuselage
            .frames
            .iter()
            .find(|f| f.name == name)
            .map(|f| f.x_m)
    };
    Some((x(&p.forward_bulkhead.frame)?, x(&p.aft_bulkhead.frame)?))
}

/// The pressure state of a cross section of the zone owner; None outside
/// the pressurized range (a segment that only touches a bulkhead lies
/// outside).
pub(super) fn section_pressure(
    project: &Project,
    owner: &layup::ZoneOwner,
    cut: &Cut,
) -> Option<SectionPressure> {
    let fuselage = project.components.fuselage.as_ref()?;
    let pressurization = fuselage.pressurization.as_ref()?;
    let (forward, aft) = range_m(fuselage)?;
    let segment = fuselage
        .segments
        .iter()
        .find(|s| owner.key == format!("fuselage/{}", s.name))?;
    let inside = |x: f64| x >= forward - DERIVED_POSITION_M && x <= aft + DERIVED_POSITION_M;
    if !inside(cut.position_m)
        || segment.x_start_m >= aft - DERIVED_POSITION_M
        || segment.x_end_m <= forward + DERIVED_POSITION_M
    {
        return None;
    }
    // larger half extent of the walls: the cut through the centre gives
    // 2 N_y = p x extent. The contour stations give it exactly; the end
    // points of the wall segments miss the bulge of the arcs between them
    // and serve a section without contour tables.
    let segments = &cut.runs[0].section.solution.as_ref()?.segments;
    let walls = || segments.iter().filter(|s| !s.connector);
    let extent = |values: &mut dyn Iterator<Item = f64>| {
        let (lo, hi) = values.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
            (lo.min(v), hi.max(v))
        });
        hi - lo
    };
    let width = extent(&mut walls().flat_map(|s| [s.x1_cm, s.x2_cm]));
    let height = extent(&mut walls().flat_map(|s| [s.y1_cm, s.y2_cm]));
    let mut radius_mm = 0.5 * width.max(height) * MM_PER_CM;
    let half_height = fuselage
        .height_at(cut.position_m)
        .map(|h| 0.5 * (h.upper_m + h.lower_m));
    for half_extent_m in fuselage
        .half_width_at(cut.position_m)
        .into_iter()
        .chain(half_height)
    {
        radius_mm = radius_mm.max(half_extent_m * CM_PER_M * MM_PER_CM);
    }
    (radius_mm.is_finite() && radius_mm > 0.0).then(|| {
        SectionPressure::new(
            pressurization.max_differential_kpa * MPA_PER_KPA,
            radius_mm,
            pressurization.only_factor(),
        )
    })
}

/// Hoop strain of every layer relative to that of the middle of the wall
/// [-], for a wall with the mid radius `radius_mm` under internal
/// pressure (first layer outside):
///
/// * one outward displacement w of the wall: w/r_k, i.e. r/r_k,
/// * the layers inside a core additionally move by its compression. The
///   outer face carries the pressure q = S_o w/r_o^2 (S_o: its hoop
///   stiffness), the core gets shorter by q t_c/E_c, so
///   w_inner = w_outer (1 + S_o t_c/(E_c r_o^2)).
///
/// `core_modulus` is the through-thickness modulus of every core layer
/// [MPa]; None for plies and for a core without data (rigid).
pub(super) fn hoop_strain_factors(
    layers: &[Lamina],
    core_modulus: &[Option<f64>],
    radius_mm: f64,
) -> Vec<f64> {
    let wall: f64 = layers.iter().map(|l| l.thickness_mm).sum();
    let mut depth = 0.0;
    let mut displacement = 1.0;
    let mut out = Vec::with_capacity(layers.len());
    for (k, layer) in layers.iter().enumerate() {
        let r = radius_mm + 0.5 * wall - depth - 0.5 * layer.thickness_mm;
        out.push(displacement * radius_mm / r);
        if let Some(e) = core_modulus[k].filter(|e| *e > 0.0) {
            let a = laminate::abd(&layers[..k]).a;
            if a[0][0] > 0.0 {
                let hoop = a[1][1] - a[0][1] * a[0][1] / a[0][0];
                displacement += hoop * layer.thickness_mm / (e * r * r);
            }
        }
        depth += layer.thickness_mm;
    }
    out
}

/// The ply checks of a lay-up without and with internal pressure.
#[derive(Clone, Debug)]
pub(super) struct WallCheck {
    plain: PlyCheck,
    pressurized: Option<PlyCheck>,
}

impl WallCheck {
    /// None if the stiffness of the stack is singular.
    pub(super) fn new(
        laminates: &Laminates,
        stack: &Stack,
        layers: &[Lamina],
        pressure: Option<&SectionPressure>,
    ) -> Option<Self> {
        let modulus: Vec<Option<f64>> = stack
            .layers
            .iter()
            .map(|l| {
                let index = layup::core_index(laminates, l.core.as_deref()?)?;
                laminates.core_materials[index].e_through_thickness_mpa
            })
            .collect();
        Some(WallCheck {
            plain: PlyCheck::new(layers)?,
            pressurized: pressure.and_then(|p| {
                PlyCheck::with_hoop_factors(
                    layers,
                    hoop_strain_factors(layers, &modulus, p.radius_mm),
                )
            }),
        })
    }

    /// The check for a load with the given multiple of the differential
    /// pressure.
    pub(super) fn at(&self, pressure_factor: f64) -> &PlyCheck {
        match &self.pressurized {
            Some(check) if pressure_factor > 0.0 => check,
            _ => &self.plain,
        }
    }
}

/// Title of a load state: load case of the cut (None: pressure alone) and
/// multiple of the differential pressure.
pub(super) fn state_title(cut: &Cut, case: Option<usize>, pressure_factor: f64) -> Option<String> {
    match case {
        None => Some(format!("Innendruck {pressure_factor:.2} Δp allein")),
        Some(case) => {
            let title = cut.cases[case].title.clone();
            if pressure_factor > 0.0 {
                Some(match title {
                    Some(t) => format!("{t} + Innendruck"),
                    None => "Innendruck".into(),
                })
            } else {
                title
            }
        }
    }
}

/// Input errors of the pressurization: frames, lay-ups, order, numbers.
pub(super) fn validate(
    fuselage: &Fuselage,
    laminates: Option<&Laminates>,
    errors: &mut Vec<InputError>,
) {
    let Some(p) = &fuselage.pressurization else {
        return;
    };
    let path = "components.fuselage.pressurization";
    for (field, bulkhead) in ["forward_bulkhead", "aft_bulkhead"]
        .into_iter()
        .zip(p.bulkheads())
    {
        let name = &bulkhead.frame;
        if !fuselage.frames.iter().any(|f| &f.name == name) {
            errors.push(InputError::new(
                format!("{path}.{field}.frame"),
                format!("unknown frame \"{name}\""),
            ));
        }
        if let Some(stack) = &bulkhead.stack {
            if laminates.is_none_or(|l| layup::stack(l, stack).is_none()) {
                errors.push(InputError::new(
                    format!("{path}.{field}.stack"),
                    format!("unknown stack \"{stack}\""),
                ));
            }
        }
        if let Some(r) = bulkhead
            .dome_radius_m
            .filter(|r| !(r.is_finite() && *r > 0.0))
        {
            errors.push(InputError::new(
                format!("{path}.{field}.dome_radius_m"),
                format!("must be > 0 (found {r})"),
            ));
        }
    }
    if let Some((forward, aft)) = range_m(fuselage) {
        if aft <= forward {
            errors.push(InputError::new(
                format!("{path}.aft_bulkhead.frame"),
                "must lie behind the forward bulkhead".to_string(),
            ));
        }
    }
    for (field, value) in [
        ("max_differential_kpa", p.max_differential_kpa),
        ("pressure_only_factor", p.only_factor()),
    ] {
        if !(value.is_finite() && value > 0.0) {
            errors.push(InputError::new(
                format!("{path}.{field}"),
                format!("must be > 0 (found {value})"),
            ));
        }
    }
}

/// Diagnostics: the vessel loads, and what the vessel formula does not
/// cover in this fuselage.
pub fn checks(built: &super::Built, runs: &[DeckRun]) -> Vec<CheckDiagnostic> {
    let project = &built.project;
    let mut out = Vec::new();
    let Some(fuselage) = &project.components.fuselage else {
        return out;
    };
    let (Some(p), Some((forward, aft))) = (&fuselage.pressurization, range_m(fuselage)) else {
        return out;
    };
    let mut add = |severity, message| {
        out.push(CheckDiagnostic {
            severity,
            component: "fuselage".into(),
            check: "cabin_pressure".into(),
            message,
        });
    };
    let owners = layup::zone_owners(project);
    let mut hoop = 0.0_f64;
    for owner_cuts in &buckling::owner_cuts(runs, &Vec::new()) {
        let Some(owner) = owners.iter().find(|o| o.key == owner_cuts.owner) else {
            continue;
        };
        for cut in &owner_cuts.cuts {
            if let Some(state) = section_pressure(project, owner, cut) {
                hoop = hoop.max(state.ny);
            }
        }
    }
    if hoop <= 0.0 {
        add(
            CheckSeverity::Warning,
            format!(
                "Kabinendruck: zwischen {forward:.3} und {aft:.3} m liegt kein gerechneter Rumpfquerschnitt mit Lagenaufbau, der Druck ist nicht nachgewiesen"
            ),
        );
        return out;
    }
    let j = project.strength.safety_factor;
    let factor = p.only_factor();
    add(
        CheckSeverity::Info,
        format!(
            "Kabinendruck {:.1} kPa zwischen {forward:.3} und {aft:.3} m: Umfangslast bis {hoop:.1} N/mm, Längslast bis {:.1} N/mm (sichere Last); allen Lastfällen überlagert, dazu Innendruck allein mit {factor:.2} Δp, mit j = {j:.2} also {:.2} Δp als Bruchlast",
            p.max_differential_kpa,
            0.5 * hoop,
            factor * j
        ),
    );
    let stations = fuselage
        .half_width
        .iter()
        .map(|h| h.x_m)
        .chain(fuselage.height.iter().map(|h| h.x_m))
        .chain([forward, aft])
        .filter(|x| (forward..=aft).contains(x));
    let worst = stations
        .filter_map(|x| {
            let a = fuselage.half_width_at(x)?;
            let h = fuselage.height_at(x)?;
            let b = 0.5 * (h.upper_m + h.lower_m);
            Some((x, a, b, (a - b).abs() / a.max(b)))
        })
        .max_by(|a, b| a.3.total_cmp(&b.3));
    if let Some((x, a, b, difference)) = worst {
        if difference > ROUND_TOLERANCE {
            add(
                CheckSeverity::Warning,
                format!(
                    "Kabinendruck: der Querschnitt bei {x:.3} m ist nicht rund (halbe Breite {a:.3} m, halbe Höhe {b:.3} m); die Biegung der Schale aus der Unrundheit ist nicht im Nachweis"
                ),
            );
        }
    }
    for c in &fuselage.cutouts {
        if c.x_start_m < aft && c.x_end_m > forward {
            add(
                CheckSeverity::Warning,
                format!(
                    "Kabinendruck: Ausschnitt {:.3} bis {:.3} m im Druckbereich; der Anschluss der Haube ist nicht im Nachweis",
                    c.x_start_m, c.x_end_m
                ),
            );
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::laminate::{FailureCriterion, PlyElastic, PlyStrength};

    /// Vessel formula: p r around, p r/2 along.
    #[test]
    fn vessel_formula() {
        let s = SectionPressure::new(0.0579, 889.0, 1.33);
        assert!((s.ny - 51.4731).abs() < 1e-9);
        assert!((s.nx - 25.73655).abs() < 1e-9);
    }

    fn layer(modulus: f64, thickness_mm: f64, strong: bool) -> Lamina {
        Lamina {
            elastic: PlyElastic::isotropic_without_poisson(modulus, 0.5 * modulus),
            strength: strong.then_some(PlyStrength {
                tension_1_mpa: 500.0,
                compression_1_mpa: 500.0,
                tension_2_mpa: 500.0,
                compression_2_mpa: 500.0,
                shear_12_mpa: 100.0,
            }),
            angle_deg: 0.0,
            thickness_mm,
        }
    }

    /// Sandwich ring by hand: two rings coupled by the core as springs.
    #[test]
    fn faces_share_the_hoop_load_like_two_rings_on_a_core() {
        let (ro, ri, tc) = (510.0, 490.0, 20.0);
        let (e, t_face, e_core, p) = (50_000.0, 1e-3, 1e-3, 0.06);
        // thin faces and a very soft core make the core effect visible
        let layers = [
            layer(e, t_face, true),
            layer(1e-9, tc, false),
            layer(e, t_face, true),
        ];
        let f = hoop_strain_factors(&layers, &[None, Some(e_core), None], 500.0);
        // core pressure q: w_o = q ro^2/S, w_i = (p - q) ri^2/S,
        // w_i - w_o = q tc/E_c (pressure on the mid radius of the core)
        let s = e * t_face;
        let q = p * ri * ri / (ri * ri + ro * ro + s * tc / e_core);
        let strain = [q * ro / s, (p - q) * ri / s];
        let expected = strain[1] / strain[0];
        assert!(expected > 1.5);
        assert!(
            (f[2] / f[0] / expected - 1.0).abs() < 0.05,
            "{} {expected}",
            f[2] / f[0]
        );
        // rigid core: only the radii
        let rigid = hoop_strain_factors(&layers, &[None, None, None], 500.0);
        assert!((rigid[2] / rigid[0] - ro / ri).abs() < 1e-5);
    }

    /// The factors redistribute the hoop load, they do not change it.
    #[test]
    fn inner_ply_is_strained_more_at_the_same_total_load() {
        let layers = [
            layer(50_000.0, 0.4, true),
            layer(1.0, 20.0, false),
            layer(50_000.0, 0.2, true),
        ];
        let factors = hoop_strain_factors(&layers, &[None, Some(130.0), None], 500.0);
        let check = PlyCheck::with_hoop_factors(&layers, factors).unwrap();
        let strains = check.axis_strains([0.0, 30.0, 0.0]);
        assert!(strains[2][1] > 1.03 * strains[0][1]);
        let total: f64 = strains
            .iter()
            .zip(&layers)
            .map(|(s, l)| s[1] * l.elastic.reduced_stiffness()[1][1] * l.thickness_mm)
            .sum();
        assert!((total - 30.0).abs() < 1e-9);
        let (governing, _) = check
            .governing([0.0, 30.0, 0.0], FailureCriterion::MaxStress)
            .unwrap();
        assert_eq!(governing, 2);
    }
}
