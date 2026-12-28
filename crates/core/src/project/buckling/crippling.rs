//! Column buckling and crippling of the caps (docs/BUCKLING.md): spar caps
//! on the elastic foundation of the web and the caps of sill longerons at
//! an opening.

use super::super::layup;
use super::super::model::{
    CapProfile, CripplingCurve, ProfileShape, SillLongeron, WallEdgeSupport,
    DEFAULT_EFFECTIVE_WALL_HEIGHT_M,
};
use super::{
    margin, thickness, BucklingMode, BucklingModes, CapCrippling, Criterion, Cut, CutJob,
    PanelResult, RunBasis, SegmentRun, MM_PER_M,
};
use crate::buckling::foundation;
use crate::consts::MM_PER_CM;
use crate::laminate::{self, Lamina};

/// The run is a cap of a sill longeron zone of the owner.
pub(super) fn sill_run(owner: &layup::ZoneOwner, run: &SegmentRun, sill_zones: &[String]) -> bool {
    owner
        .zones
        .iter()
        .any(|z| z.shell == i64::from(run.shell) && sill_zones.contains(&z.name))
}

/// Smallest compression (LIMIT, per load case) and its factor against
/// `critical_n`: (case, lambda, force [N]) of the cap made of `members`.
fn governing_compression(
    cut: &Cut,
    runs: &[SegmentRun],
    members: &[usize],
    critical_n: f64,
) -> Option<(usize, f64, f64)> {
    // compressive force per load case [N]: -SUM sigma t s over the cap,
    // the bending stresses and, in a cutout bay, the normal stresses of
    // the side-wall couple (the axial kick loads, torsion factor) and of
    // the shear force (window row)
    let force_of = |basis: &RunBasis| -> [f64; 3] {
        let Some(sol) = &basis.section.solution else {
            return [0.0; 3];
        };
        members
            .iter()
            .flat_map(|&r| &runs[r].segments)
            .map(|&i| {
                let s = &sol.segments[i];
                let area = s.thickness_cm * s.arc_length_cm;
                let couple = s
                    .sigma_torsion_n_per_cm2
                    .map_or(0.0, |[a, b]| 0.5 * (a + b));
                [
                    0.5 * (s.sigma_start_n_per_cm2 + s.sigma_end_n_per_cm2) * area,
                    couple * area,
                    0.5 * s.sigma_shear_n_per_cm2.map_or(0.0, |[a, b]| a + b) * area,
                ]
            })
            .fold([0.0; 3], |acc, f| {
                [acc[0] + f[0], acc[1] + f[1], acc[2] + f[2]]
            })
    };
    let basis_forces: Vec<[f64; 3]> = cut.runs.iter().map(force_of).collect();
    let mut governing: Option<(usize, f64, f64)> = None;
    for case in 0..cut.cases.len() {
        let force: f64 = -cut
            .runs
            .iter()
            .zip(&basis_forces)
            .map(|(basis, f)| {
                let factors = basis.factors[case];
                factors[0] * f[0] + factors[2] * f[1] + factors[1] * f[2]
            })
            .sum::<f64>();
        if force > 0.0 {
            let lambda = critical_n / force;
            if governing.is_none_or(|g| lambda < g.1) {
                governing = Some((case, lambda, force));
            }
        }
    }
    governing
}

/// One plate element of a cap profile (column buckling, crippling).
#[derive(Clone, Debug)]
pub(crate) struct ProfileElement {
    /// Width b [mm].
    pub width_mm: f64,
    /// Lay-up properties of the element.
    pub lay: ElementLaminate,
    /// Bending stiffness of the element itself about the axis parallel
    /// to the wall [N mm^2]: D*11 b parallel to the wall, E_xc t b^3/12
    /// perpendicular to it.
    pub own_bending_n_mm2: f64,
    /// Distance of its centroid from the wall mid-plane [mm].
    pub offset_mm: f64,
    /// One edge free (else both edges supported).
    pub one_edge_free: bool,
    /// Element of the crippling check (not the acting wall).
    pub crippling: bool,
}

/// Laminate properties of a profile element (MIL-HDBK-17-3F §5.7.2).
#[derive(Clone, Copy, Debug)]
pub(crate) struct ElementLaminate {
    /// Thickness t [mm].
    pub thickness_mm: f64,
    /// Compressive (membrane) moduli E_xc = 1/(a11 t), E_yc = 1/(a22 t)
    /// [MPa].
    pub e_x_mpa: f64,
    pub e_y_mpa: f64,
    /// Effective bending modulus Ē = 12 (1 - nu_xy nu_yx) D*11 / t^3
    /// [MPa], Eq. 5.7.2.3(b) with D* = D - B A^-1 B (Eq. 5.7.2.1(b)).
    pub e_bar_mpa: f64,
    /// Bending stiffness per width D*11 [N mm].
    pub d11_n_mm: f64,
    /// Compressive strength F_cu (first-ply failure under N_x) [MPa].
    pub f_cu_mpa: Option<f64>,
}

impl ElementLaminate {
    /// Properties of a lay-up; None: A singular.
    pub fn of(layers: &[Lamina]) -> Option<Self> {
        let abd = laminate::abd(layers);
        let a = laminate::invert3(&abd.a)?;
        let d = crate::buckling::reduced_bending_stiffness(&abd)?;
        let t = thickness(layers);
        let (nu_xy, nu_yx) = (-a[0][1] / a[0][0], -a[0][1] / a[1][1]);
        let f_cu =
            laminate::first_ply_failure(layers, [-1.0, 0.0, 0.0], layup::SCHI_FAILURE_CRITERION)
                .map(|lambda| lambda / t);
        Some(ElementLaminate {
            thickness_mm: t,
            e_x_mpa: 1.0 / (a[0][0] * t),
            e_y_mpa: 1.0 / (a[1][1] * t),
            e_bar_mpa: 12.0 * (1.0 - nu_xy * nu_yx) * d[0][0] / t.powi(3),
            d11_n_mm: d[0][0],
            f_cu_mpa: f_cu,
        })
    }

    /// Axial stiffness per width E_xc t [N/mm].
    pub fn membrane_n_per_mm(&self) -> f64 {
        self.e_x_mpa * self.thickness_mm
    }
}

/// The plate elements of a profile: first the one on the wall or skin with the
/// lay-up `base` and the width `width_mm`, then those outside of it with the
/// lay-up `flange`. false: `profile` has such elements, but their width or
/// lay-up is missing; only the first element is there then. None as `profile`:
/// a flat rectangle.
pub(crate) fn profile_elements(
    profile: Option<&CapProfile>,
    base: ElementLaminate,
    width_mm: f64,
    flange: Option<ElementLaminate>,
) -> (Vec<ProfileElement>, bool) {
    let shape = profile.map_or(ProfileShape::Rectangle, |p| p.shape);
    let mut elements = vec![ProfileElement {
        width_mm,
        lay: base,
        own_bending_n_mm2: base.d11_n_mm * width_mm,
        offset_mm: 0.0,
        one_edge_free: shape == ProfileShape::Rectangle,
        crippling: true,
    }];
    if shape == ProfileShape::Rectangle {
        return (elements, true);
    }
    let depth = profile.and_then(|p| p.flange_width_m).map(|w| w * MM_PER_M);
    let (Some(f), Some(depth)) = (flange, depth.filter(|d| *d > 0.0)) else {
        return (elements, false);
    };
    let perpendicular = ProfileElement {
        width_mm: depth,
        lay: f,
        own_bending_n_mm2: f.membrane_n_per_mm() * depth.powi(3) / 12.0,
        offset_mm: 0.5 * depth,
        one_edge_free: shape == ProfileShape::Angle,
        crippling: true,
    };
    elements.push(perpendicular.clone());
    if shape == ProfileShape::Hat {
        // the second leg and the crown at the depth
        elements.push(perpendicular);
        let crown = profile
            .and_then(|p| p.crown_width_m)
            .map_or(width_mm, |w| w * MM_PER_M);
        elements.push(ProfileElement {
            width_mm: crown,
            lay: f,
            own_bending_n_mm2: f.d11_n_mm * crown,
            offset_mm: depth,
            one_edge_free: false,
            crippling: true,
        });
    }
    (elements, true)
}

/// Axial stiffness EA [N] and lateral bending stiffness EI [N mm^2]
/// (out of the wall plane, about the profile's centroid) of the given
/// elements.
pub(crate) fn profile_stiffness<'a>(
    elements: impl Iterator<Item = &'a ProfileElement> + Clone,
) -> (f64, f64) {
    let ea_of = |e: &ProfileElement| e.lay.membrane_n_per_mm() * e.width_mm;
    let ea: f64 = elements.clone().map(ea_of).sum();
    if ea <= 0.0 {
        return (0.0, 0.0);
    }
    let first: f64 = elements.clone().map(|e| ea_of(e) * e.offset_mm).sum();
    let second: f64 = elements
        .map(|e| e.own_bending_n_mm2 + ea_of(e) * e.offset_mm.powi(2))
        .sum();
    (ea, second - first * first / ea)
}

/// Crippling stress of a profile (MIL-HDBK-17-3F §5.7.2): per element y =
/// alpha x^-beta of its edge condition (Eq. 5.7.2.3(a), Fig.
/// 5.7.2.4(a)/(b)), F_cc = y F_cu Ē/E_xc at most F_cu; the profile's
/// F_cc,st = SUM F_cc,i b_i t_i / SUM b_i t_i (Eq. 5.7.2.4). Ok: (F_cc,st
/// [MPa], area [mm^2], notes); Err: the German reason why it is not
/// evaluated.
pub(crate) fn crippling_stress(
    elements: &[ProfileElement],
    curve: &CripplingCurve,
) -> Result<(f64, f64, Vec<String>), String> {
    let mut force = 0.0;
    let mut area = 0.0;
    let mut notes = Vec::new();
    for e in elements.iter().filter(|e| e.crippling) {
        let edge = if e.one_edge_free {
            "einem freien Rand"
        } else {
            "keinem freien Rand"
        };
        let c = if e.one_edge_free {
            curve.one_edge_free
        } else {
            curve.no_edge_free
        }
        .ok_or_else(|| {
            format!(
                "Crippling-Beiwerte fehlen (MIL-HDBK-17 Bd. 3): Kurve „{}“ ohne Werte für \
                 Elemente mit {edge}",
                curve.name
            )
        })?;
        let lay = &e.lay;
        let f_cu = lay
            .f_cu_mpa
            .ok_or_else(|| "Crippling: Element ohne Druckfestigkeit".to_string())?;
        let x = e.width_mm / lay.thickness_mm * lay.e_bar_mpa / lay.e_x_mpa
            * (f_cu / (lay.e_x_mpa * lay.e_y_mpa).sqrt()).sqrt();
        if x > c.x_max {
            notes.push(format!(
                "Crippling: Element mit {edge}, x = {x:.2} außerhalb des Datenbereichs (bis {}), \
                 Kurve extrapoliert",
                c.x_max
            ));
        }
        let y = c.alpha * x.powf(-c.beta);
        let f_cc = (y * lay.e_bar_mpa / lay.e_x_mpa * f_cu).min(f_cu);
        let element_area = e.width_mm * lay.thickness_mm;
        force += f_cc * element_area;
        area += element_area;
    }
    if area <= 0.0 {
        return Err("Crippling: keine Profilelemente".into());
    }
    Ok((force / area, area, notes))
}

/// Crippling-slenderness interaction of MIL-HDBK-17-3F Eq. 5.7.2.6(a),
/// F_cr = F_cc [1 - F_cc (L'/rho)^2 / (4 pi^2 E_xc)], written with the
/// elastic critical load P_e = pi^2 E_xc A / (L'/rho)^2 of the column:
/// P_cr = P_cc (1 - P_cc / (4 P_e)) [N]. The equivalent length L' is that
/// of the elastic column (with its foundation), so the interaction also
/// holds for a bedded cap. The parabola meets the elastic load at P_e =
/// P_cc/2; below that the elastic load governs.
pub(crate) fn crippling_column_load(crippling_n: f64, elastic_n: f64) -> f64 {
    if elastic_n >= 0.5 * crippling_n {
        crippling_n * (1.0 - crippling_n / (4.0 * elastic_n))
    } else {
        elastic_n
    }
}

/// Column buckling ("Gurtknicken") and crippling of the sill caps at an
/// opening (docs/BUCKLING.md "Sill longerons"): a run of a sill
/// longeron zone with a free edge at the opening. Column buckling: the
/// profile (input `profile`, else the flat run) with the acting wall
/// height as a column bending out of the wall plane on the side wall's
/// Winkler foundation (cantilever spring 3 D22*/h^3 when the wall is
/// clamped below, none when simply supported), pinned at the frames
/// (bay of `frames::panel_boundaries`), else infinitely long; with a
/// crippling curve also the crippling-slenderness interaction of
/// MIL-HDBK-17-3F Eq. 5.7.2.6 over the half-wave, the smaller governs.
/// Crippling: the profile's plate elements on the curve named by the
/// profile (MIL-HDBK-17-3F §5.7.2). Both criterion ultimate
/// (lambda/j). Caps inside closed walls are bedded on both sides and not
/// checked.
pub(super) fn sill_crippling(
    job: &CutJob,
    runs: &[SegmentRun],
    narrow: &[usize],
    sill_zones: &[String],
    modes: BucklingModes,
    out: &mut Vec<PanelResult>,
) {
    let CutJob {
        project,
        laminates,
        owner,
        axis,
        cut,
        ..
    } = *job;
    let Some(solution) = &cut.runs[0].section.solution else {
        return;
    };
    let sills: Vec<&SillLongeron> = project
        .components
        .fuselage
        .iter()
        .flat_map(|f| &f.cutouts)
        .filter_map(|c| c.sill_longeron.as_ref())
        .collect();
    let segments = &solution.segments;
    let length_mm = job.bay_length_mm;
    let n = runs.len();
    for &r in narrow {
        let run = &runs[r];
        if !(sill_run(owner, run, sill_zones) && (run.open_start || run.open_end)) {
            continue;
        }
        let Some((zone, lay)) = job.lay_of(run.shell) else {
            continue;
        };
        let Some(cap_lay) = ElementLaminate::of(&lay.layers) else {
            continue;
        };
        let width_mm = run.width_mm(segments);
        let sill = sills.iter().find(|s| s.zone == zone.name);
        let profile = sill.and_then(|s| project.sill_profile(s));
        let shape = profile.map_or(ProfileShape::Rectangle, |p| p.shape);
        // the wall below: the run on the closed side of the cap
        let wall = &runs[if run.open_start {
            (r + 1) % n
        } else {
            (r + n - 1) % n
        }];
        let wall_height_mm = wall.width_mm(segments);
        let wall_lay = job.lay_of(wall.shell).and_then(|(_, l)| {
            let props = ElementLaminate::of(&l.layers)?;
            Some((l, props))
        });
        let edge = sill.and_then(|s| s.wall_lower_edge).unwrap_or_default();
        let mut notes = Vec::new();
        let flange_lay = match profile.and_then(|p| p.flange_stack.as_deref()) {
            Some(name) => job
                .lay_of_stack(name)
                .and_then(|l| ElementLaminate::of(&l.layers)),
            None => Some(cap_lay),
        };
        let (mut elements, complete) = profile_elements(profile, cap_lay, width_mm, flange_lay);
        if !complete {
            notes.push(
                "Gurtprofil ohne Flanschbreite oder Flanschaufbau: nur der Gurt in der Wand".into(),
            );
        }
        let acting_mm = profile
            .and_then(|p| p.effective_wall_height_m)
            .unwrap_or(DEFAULT_EFFECTIVE_WALL_HEIGHT_M)
            * MM_PER_M;
        if acting_mm > 0.0 {
            if let Some((_, w)) = &wall_lay {
                elements.push(ProfileElement {
                    width_mm: acting_mm,
                    lay: *w,
                    own_bending_n_mm2: w.d11_n_mm * acting_mm,
                    offset_mm: 0.0,
                    one_edge_free: false,
                    crippling: false,
                });
            }
        }
        let (ea, ei) = profile_stiffness(elements.iter());
        let (ea_profile, _) = profile_stiffness(elements.iter().filter(|e| e.crippling));
        // the strain of the cap run carries every element: the column's
        // force is the run's force times EA / EA_run; the run's shell has
        // the profile elements outside the wall smeared in (its force is
        // the profile's, docs/PROJECT.md "Sill longerons")
        let in_section = layup::sill_profile_factors(project, &zone.name, &zone.stack)
            .map_or(1.0, |f| f.stiffness);
        let scale = ea / (cap_lay.membrane_n_per_mm() * width_mm * in_section);
        let foundation = match edge {
            WallEdgeSupport::Clamped => wall_lay
                .as_ref()
                .and_then(|(l, _)| {
                    crate::buckling::reduced_bending_stiffness(&laminate::abd(&l.layers))
                })
                .filter(|d| d[1][1] > 0.0 && wall_height_mm > 0.0)
                .map(|d| CANTILEVER_SPRING_FACTOR * d[1][1] / wall_height_mm.powi(3)),
            WallEdgeSupport::SimplySupported => None,
        };
        let k = foundation.unwrap_or(0.0);
        let elastic = match length_mm {
            Some(l) => crate::buckling::foundation::pinned(ei, k, l),
            None => crate::buckling::foundation::infinite(ei, k),
        };
        // the crippling stress of the profile (curve of the input)
        let curve_name = profile.and_then(|p| p.crippling_curve.as_deref());
        let crippling = match curve_name {
            None => {
                Err("Crippling nicht bewertet: kein Gurtprofil mit Crippling-Kurve".to_string())
            }
            Some(name) => laminates
                .crippling_curves
                .iter()
                .find(|c| c.name == name)
                .ok_or_else(|| {
                    format!("Crippling: Kurve „{name}“ nicht in laminates.crippling_curves")
                })
                .and_then(|curve| {
                    crippling_stress(&elements, curve).map(|(f, a, n)| (f, a, n, curve))
                }),
        };
        // column: the elastic foundation column and, with a crippling
        // stress, its interaction over the half-wave (Eq. 5.7.2.6); the
        // smaller
        let interaction = match (&crippling, elastic) {
            (Ok((f_cc, area, _, _)), Some((p_e, _))) if modes.crippling => {
                // the column force when the profile elements cripple
                let p_cc = f_cc * area * ea / ea_profile;
                Some(crippling_column_load(p_cc, p_e))
            }
            _ => None,
        };
        let column_critical = match (elastic.map(|c| c.0), interaction) {
            (Some(p), Some(q)) => Some(p.min(q)),
            (p, q) => p.or(q),
        };
        notes.push(format!(
            "Gurtknicken: Profil {} (EI = {ei:.3e} N mm², EA = {ea:.3e} N, mitwirkende Wandhöhe \
             {acting_mm:.0} mm) als Knickstab aus der Wandebene auf der Seitenwand (Wand unten {}, \
             Bettung {}), gelenkig an den Spanten{}; Kriterium Bruchlast",
            match shape {
                ProfileShape::Rectangle => "Rechteck",
                ProfileShape::Angle => "Winkel",
                ProfileShape::Hat => "Hut",
            },
            match edge {
                WallEdgeSupport::Clamped => "eingespannt",
                WallEdgeSupport::SimplySupported => "gelenkig",
            },
            foundation.map_or("keine".to_string(), |k| format!("{k:.3} N/mm²")),
            match (elastic, interaction) {
                (Some((p, _)), Some(q)) => format!(
                    "; elastisch {p:.0} N, mit Crippling-Interaktion (MIL-HDBK-17-3F Gl. \
                     5.7.2.6) {q:.0} N"
                ),
                _ => String::new(),
            }
        ));
        if wall_lay.is_none() {
            notes.push("Seitenwand ohne Lagenaufbau: keine Bettung".into());
        }
        let criterion = Criterion::Ultimate;
        // the governing case: the largest compression of the run
        let compression = governing_compression(cut, runs, &[r], 1.0);
        let force = compression.map(|g| (g.0, g.2 * scale));
        let column_lambda = column_critical.zip(force).map(|(p_cr, (_, p))| p_cr / p);
        let case = force.map(|(c, _)| &cut.cases[c]);
        let push = |mode: BucklingMode,
                    lambda: Option<f64>,
                    critical_n: Option<f64>,
                    half_wave: Option<f64>,
                    notes: Vec<String>,
                    out: &mut Vec<PanelResult>| {
            let margin_value = lambda.map(|l| {
                margin(
                    l,
                    criterion,
                    project.strength.safety_factor,
                    project.strength.margin,
                )
            });
            out.push(PanelResult {
                component: owner.key.clone(),
                zone: zone.name.clone(),
                stack: zone.stack.clone(),
                construction: lay.construction,
                criterion,
                axis,
                station_m: cut.position_m,
                section_index: cut.section_index,
                segments: [run.segments[0], *run.segments.last().expect("non-empty")],
                width_mm,
                length_mm,
                radius_mm: None,
                load_case: lambda.and(case).map(|c| c.number),
                load_case_title: lambda.and(case).and_then(|c| c.title.clone()),
                mode: lambda.map(|_| mode),
                load_factor: lambda,
                panel_factor: None,
                half_wavelength_mm: lambda.and(half_wave),
                classical_panel_factor: None,
                knock_down: None,
                wrinkling_factor: None,
                dimpling_factor: None,
                crimping: None,
                nx_min_n_per_mm: force.map(|(_, p)| -p / width_mm),
                nxy_max_n_per_mm: None,
                margin: margin_value.map(|m| m.0),
                sufficient: margin_value.map(|m| m.1),
                converged: true,
                cap: Some(CapCrippling {
                    bending_stiffness_n_mm2: ei,
                    web_height_mm: wall_height_mm,
                    foundation_modulus_n_per_mm2: foundation,
                    critical_force_n: critical_n,
                    compressive_force_n: force.map(|(_, p)| p),
                    axial_stiffness_n: Some(ea),
                }),
                notes,
            });
        };
        if modes.column_buckling {
            push(
                BucklingMode::ColumnBuckling,
                column_lambda,
                column_critical,
                elastic.map(|c| c.1),
                notes,
                out,
            );
        }
        if !modes.crippling {
            continue;
        }
        // crippling of the profile's plate elements: the force on them
        // against F_cc,st A
        let (lambda, critical_n, notes) = match crippling {
            Ok((f_cc, area, mut extra, curve)) => {
                let on_profile = force.map(|(_, p)| p * ea_profile / ea);
                let load = f_cc * area;
                let mut notes = vec![format!(
                    "Crippling der Profilelemente nach MIL-HDBK-17-3F §5.7.2 (Gl. 5.7.2.3(a), \
                     Abb. 5.7.2.4(a)/(b), flächengewichtet Gl. 5.7.2.4): F_cc = {f_cc:.0} MPa, \
                     Kurve „{}“; Kriterium Bruchlast",
                    curve.name
                )];
                if let Some(text) = &curve.note {
                    notes.push(format!("Kurve: {text}"));
                }
                notes.append(&mut extra);
                (on_profile.map(|p| load / p), Some(load), notes)
            }
            Err(reason) => (None, None, vec![reason]),
        };
        push(
            BucklingMode::Crippling,
            lambda,
            critical_n,
            None,
            notes,
            out,
        );
    }
}

/// Factor of the lateral spring of a plate strip clamped at one edge and
/// loaded at the free edge, k = 3 D22/h^3 per unit length (cantilever w =
/// F h^3/(3 D)): the side wall's bedding of a sill cap (Hetényi 1946).
pub const CANTILEVER_SPRING_FACTOR: f64 = 3.0;

/// End of a web run at a cap: the web's point, its height and foundation.
struct WebEnd {
    point_cm: (f64, f64),
    thickness_cm: f64,
    height_mm: f64,
    /// k = (1/a22)/h [N/mm^2]; None without a lay-up zone of the web.
    foundation: Option<f64>,
}

/// Spar-cap crippling of the narrow runs that sit on a web: the runs of
/// one shell touching the same web end form one cap (both sides of the
/// web), checked as a column on the web's Winkler foundation, pinned at
/// the ribs (infinitely long without ribs). Narrow runs away from webs
/// (longerons, flanges) are not checked.
pub(super) fn crippling(
    job: &CutJob,
    runs: &[SegmentRun],
    narrow: &[usize],
    cap_zones: &[String],
    out: &mut Vec<PanelResult>,
) {
    let CutJob {
        project,
        owner,
        axis,
        cut,
        ..
    } = *job;
    let Some(solution) = &cut.runs[0].section.solution else {
        return;
    };
    let segments = &solution.segments;
    let web_shells: Vec<i64> = owner.webs().iter().map(|w| w.1).collect();
    // both ends of every web run
    let mut web_ends: Vec<WebEnd> = Vec::new();
    for run in runs
        .iter()
        .filter(|r| web_shells.contains(&i64::from(r.shell.abs())))
    {
        let first = &segments[run.segments[0]];
        let last = &segments[*run.segments.last().expect("non-empty run")];
        let height_mm = run.width_mm(segments);
        let foundation = job.lay_of(run.shell.abs()).and_then(|(_, lay)| {
            let a_inverse = laminate::invert3(&laminate::abd(&lay.layers).a)?;
            let stiffness = 1.0 / a_inverse[1][1];
            (stiffness > 0.0 && height_mm > 0.0).then(|| stiffness / height_mm)
        });
        for point_cm in [(first.x1_cm, first.y1_cm), (last.x2_cm, last.y2_cm)] {
            web_ends.push(WebEnd {
                point_cm,
                thickness_cm: first.thickness_cm,
                height_mm,
                foundation,
            });
        }
    }
    // caps: narrow runs grouped by (web end, shell)
    let mut caps: Vec<(usize, i32, Vec<usize>)> = Vec::new();
    let is_cap = |shell: i32| {
        owner
            .zones
            .iter()
            .any(|z| z.shell == i64::from(shell) && cap_zones.contains(&z.name))
    };
    for &run_index in narrow {
        let run = &runs[run_index];
        if !is_cap(run.shell) {
            continue;
        }
        let first = &segments[run.segments[0]];
        let last = &segments[*run.segments.last().expect("non-empty run")];
        let ends = [(first.x1_cm, first.y1_cm), (last.x2_cm, last.y2_cm)];
        // the reference lines of cap and web are offset by up to the two
        // half thicknesses (plus connectors): the web end counts as
        // touching within the sum of both thicknesses
        let touching = web_ends.iter().position(|web| {
            ends.iter().any(|&(x, y)| {
                (x - web.point_cm.0).hypot(y - web.point_cm.1)
                    <= first.thickness_cm + web.thickness_cm
            })
        });
        let Some(web) = touching else {
            continue;
        };
        match caps
            .iter_mut()
            .find(|(w, shell, _)| *w == web && *shell == run.shell)
        {
            Some((_, _, members)) => members.push(run_index),
            None => caps.push((web, run.shell, vec![run_index])),
        }
    }
    let length_mm = job.bay_length_mm;
    for (web_index, shell, members) in caps {
        let Some((zone, lay)) = job.lay_of(shell) else {
            continue;
        };
        let web = &web_ends[web_index];
        let width_mm: f64 = members
            .iter()
            .flat_map(|&r| &runs[r].segments)
            .map(|&i| segments[i].arc_length_cm * MM_PER_CM)
            .sum();
        let cap_abd = laminate::abd(&lay.layers);
        let Some(d_star) = crate::buckling::reduced_bending_stiffness(&cap_abd) else {
            continue;
        };
        let ei = d_star[0][0] * width_mm;
        let mut notes = vec![
            "Gurt als Stab auf elastischer Bettung durch den Steg; Kriterium Bruchlast (kein Nachbeulen)"
                .to_string(),
        ];
        let critical = match web.foundation {
            Some(k) => match length_mm {
                Some(length) => foundation::pinned(ei, k, length),
                None => foundation::infinite(ei, k),
            },
            None => {
                notes.push("Steg ohne Lagenaufbau: Bettung unbekannt, nicht bewertet".into());
                None
            }
        };
        let governing = critical.and_then(|c| governing_compression(cut, runs, &members, c.0));
        let criterion = Criterion::Ultimate;
        let margin_value = governing.map(|g| {
            margin(
                g.1,
                criterion,
                project.strength.safety_factor,
                project.strength.margin,
            )
        });
        let case = governing.map(|g| &cut.cases[g.0]);
        let cap = CapCrippling {
            bending_stiffness_n_mm2: ei,
            web_height_mm: web.height_mm,
            foundation_modulus_n_per_mm2: web.foundation,
            critical_force_n: critical.map(|c| c.0),
            axial_stiffness_n: None,
            compressive_force_n: governing.map(|g| g.2),
        };
        for &r in &members {
            let run = &runs[r];
            out.push(PanelResult {
                component: owner.key.clone(),
                zone: zone.name.clone(),
                stack: zone.stack.clone(),
                construction: lay.construction,
                criterion,
                axis,
                station_m: cut.position_m,
                section_index: cut.section_index,
                segments: [run.segments[0], *run.segments.last().expect("non-empty")],
                width_mm,
                length_mm,
                radius_mm: None,
                load_case: case.map(|c| c.number),
                load_case_title: case.and_then(|c| c.title.clone()),
                mode: governing.map(|_| BucklingMode::ColumnBuckling),
                load_factor: governing.map(|g| g.1),
                panel_factor: None,
                half_wavelength_mm: governing.and(critical).map(|c| c.1),
                classical_panel_factor: None,
                knock_down: None,
                wrinkling_factor: None,
                dimpling_factor: None,
                crimping: None,
                nx_min_n_per_mm: governing.map(|g| -g.2 / width_mm),
                nxy_max_n_per_mm: None,
                margin: margin_value.map(|m| m.0),
                sufficient: margin_value.map(|m| m.1),
                converged: true,
                cap: Some(cap.clone()),
                notes: notes.clone(),
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::super::super::model::CripplingCoefficients;
    use super::*;
    use crate::tolerance::{FLOAT_EXACT, ROUNDING_NOISE};

    /// An isotropic element (E, nu = 0, F_cu) of width b and thickness t.
    fn isotropic(b: f64, t: f64, e: f64, f_cu: f64, one_edge_free: bool) -> ProfileElement {
        ProfileElement {
            width_mm: b,
            lay: ElementLaminate {
                thickness_mm: t,
                e_x_mpa: e,
                e_y_mpa: e,
                e_bar_mpa: e,
                d11_n_mm: e * t.powi(3) / 12.0,
                f_cu_mpa: Some(f_cu),
            },
            own_bending_n_mm2: e * t.powi(3) / 12.0 * b,
            offset_mm: 0.0,
            one_edge_free,
            crippling: true,
        }
    }

    /// Synthetic crippling coefficients (TEST DATA, not from a source).
    fn test_curve() -> CripplingCurve {
        CripplingCurve {
            name: "test".into(),
            source: "synthetic test data".into(),
            one_edge_free: Some(CripplingCoefficients {
                alpha: 0.5,
                beta: 1.0,
                x_min: 0.5,
                x_max: 5.0,
            }),
            no_edge_free: Some(CripplingCoefficients {
                alpha: 1.0,
                beta: 1.0,
                x_min: 1.0,
                x_max: 10.0,
            }),
            note: None,
        }
    }

    #[test]
    fn crippling_of_isotropic_elements() {
        // E = 10000, F_cu = 100: x = (b/t) sqrt(100/10000) = (b/t)/10
        let free = isotropic(20.0, 1.0, 1.0e4, 100.0, true);
        // x = 2: y = 0.5/2 = 0.25 = F_cc/F_cu
        let (f, area, notes) =
            crippling_stress(std::slice::from_ref(&free), &test_curve()).unwrap();
        assert!((f - 25.0).abs() < ROUNDING_NOISE, "{f}");
        assert!((area - 20.0).abs() < FLOAT_EXACT);
        assert!(notes.is_empty());
        // stocky: y above 1 is limited to F_cu
        let stocky = isotropic(5.0, 1.0, 1.0e4, 100.0, false);
        let (f, _, _) = crippling_stress(std::slice::from_ref(&stocky), &test_curve()).unwrap();
        assert!((f - 100.0).abs() < ROUNDING_NOISE);
        // area-weighted (Eq. 5.7.2.4): (25 * 20 + 100 * 5) / 25 = 40
        let (f, _, _) = crippling_stress(&[free, stocky], &test_curve()).unwrap();
        assert!((f - 40.0).abs() < ROUNDING_NOISE, "{f}");
        // beyond the data: extrapolated with a note
        let slender = isotropic(80.0, 1.0, 1.0e4, 100.0, true);
        let (_, _, notes) = crippling_stress(&[slender], &test_curve()).unwrap();
        assert!(notes[0].contains("Datenbereich"));
        // no coefficients: not evaluated
        let mut empty = test_curve();
        empty.one_edge_free = None;
        let err = crippling_stress(&[isotropic(20.0, 1.0, 1.0e4, 100.0, true)], &empty);
        assert!(err.unwrap_err().contains("Crippling-Beiwerte fehlen"));
    }

    #[test]
    fn angle_profile_stiffness() {
        // an L of two equal legs 20 x 1, E = 1: EA = 40; centroid 5 from
        // the wall; EI = 20/12 (wall leg, plate) + 20^3/12 + 20*10^2 - 40*5^2
        let e = 1.0;
        let wall = isotropic(20.0, 1.0, e, 1.0, false);
        let mut flange = isotropic(20.0, 1.0, e, 1.0, true);
        flange.own_bending_n_mm2 = 20.0_f64.powi(3) / 12.0;
        flange.offset_mm = 10.0;
        let (ea, ei) = profile_stiffness([wall, flange].iter());
        assert!((ea - 40.0).abs() < FLOAT_EXACT);
        let expected = 20.0 / 12.0 + 8000.0 / 12.0 + 2000.0 - 1000.0;
        assert!((ei - expected).abs() < ROUNDING_NOISE, "{ei} {expected}");
    }

    #[test]
    fn crippling_column_interaction() {
        // stocky: the crippling load; at P_e = P_cc/2 both branches meet;
        // slender: the elastic load
        assert!((crippling_column_load(100.0, 1.0e15) - 100.0).abs() < ROUNDING_NOISE);
        assert!((crippling_column_load(100.0, 50.0) - 50.0).abs() < FLOAT_EXACT);
        assert!((crippling_column_load(100.0, 100.0) - 75.0).abs() < FLOAT_EXACT);
        assert!((crippling_column_load(100.0, 20.0) - 20.0).abs() < FLOAT_EXACT);
    }
}
