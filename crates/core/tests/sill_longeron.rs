//! Sill longerons with a profile (docs/BUCKLING.md "Sill longerons")
//! against values that do not come from the buckling code: the strain of
//! the cap from the moments and stiffnesses of the section output (plane
//! section and side-wall couple), axial and bending stiffness of the
//! profile from the laminate theory written out here, the cap force as
//! the integral of the section stresses, and the pinned column on an
//! elastic foundation in closed form. Everything goes through the public
//! report of the Legacy project with its canopy cutout.

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::output::json::{Output, SectionOut, SegmentOut, SolutionOut};
use mulabit_core::project::buckling::{BucklingMode, CapCrippling, PanelResult};
use mulabit_core::project::summary::{self, DeckRun, ProjectRun};
use mulabit_core::project::{self, layup, CapProfile, ProfileShape, Project, WallEdgeSupport};
use mulabit_core::tolerance::{DERIVED_POSITION_M, FLOAT_EXACT};
use std::f64::consts::PI;
use std::path::PathBuf;

const SILL_ZONE: &str = "sill_longeron";
/// Flange width of the angle and leg depth of the hat in these tests [m].
const FLANGE_WIDTH_M: f64 = 0.025;
/// Crown width of the hat in these tests [m].
const CROWN_WIDTH_M: f64 = 0.03;
/// Side wall acting with the cap where a test wants one [m].
const ACTING_WALL_M: f64 = 0.05;

/// Relative tolerance of a force from the plane-section strain [-]: the
/// strain is taken at the middle of the cap's chord, and the section uses
/// moduli rounded to whole N/cm^2; both are below 1e-5.
const STRAIN_FORCE: f64 = 1e-5;
/// Relative tolerance of stiffnesses written out from the laminate theory
/// and of forces from integrated stresses [-]: the generated cards round
/// the moduli to whole N/cm^2 (1e-7 of the moduli here).
const CARD_ROUNDING: f64 = 1e-6;

/// The Legacy project with the given profile on its sill longeron.
fn legacy_with(profile: Option<CapProfile>, edge: WallEdgeSupport) -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("tests/base_projects/legacy/LEGACY_PROJECT.json");
    let mut project = project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
    let fuselage = project.components.fuselage.as_mut().unwrap();
    let sill = fuselage
        .cutouts
        .iter_mut()
        .find_map(|c| c.sill_longeron.as_mut())
        .unwrap();
    assert_eq!(sill.zone, SILL_ZONE);
    sill.profile = profile;
    sill.wall_lower_edge = Some(edge);
    project
}

/// A profile without a crippling curve.
fn profile(shape: ProfileShape, acting_wall_m: f64) -> CapProfile {
    CapProfile {
        shape,
        flange_width_m: (shape != ProfileShape::Rectangle).then_some(FLANGE_WIDTH_M),
        crown_width_m: (shape == ProfileShape::Hat).then_some(CROWN_WIDTH_M),
        flange_stack: None,
        effective_wall_height_m: Some(acting_wall_m),
        crippling_curve: None,
    }
}

fn run(project: &Project) -> (Vec<DeckRun>, ProjectRun) {
    let errors = project::validate(project);
    assert!(errors.is_empty(), "{errors:?}");
    let built = project::build(project, "t").unwrap();
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    let document = summary::summarize(&built, &runs, "t");
    (runs, document)
}

/// The checked sill caps: (panel, its cap values, the deck of its owner).
fn sill_caps<'a>(
    runs: &'a [DeckRun],
    document: &'a ProjectRun,
    mode: Option<BucklingMode>,
) -> Vec<(&'a PanelResult, &'a CapCrippling, &'a Output)> {
    let caps: Vec<_> = document
        .buckling
        .panels
        .iter()
        .filter(|p| p.zone == SILL_ZONE && p.mode == mode)
        .filter_map(|p| {
            let deck = p.component.strip_prefix("fuselage/")?;
            let run = runs.iter().find(|r| r.deck.name == deck)?;
            Some((p, p.cap.as_ref()?, &run.output))
        })
        .collect();
    // both caps in the open sections of the rear, forward and
    // carry-through decks
    for deck in [
        "fuselage/rear",
        "fuselage/forward",
        "fuselage/carry_through",
    ] {
        let count = caps.iter().filter(|(p, _, _)| p.component == deck).count();
        assert!(count >= 2, "{deck}: {count}");
    }
    caps
}

/// The vertical and the horizontal section run of a panel's station.
fn section_runs<'a>(output: &'a Output, panel: &PanelResult) -> [&'a SectionOut; 2] {
    let station = output
        .fuselage
        .stations
        .iter()
        .find(|s| s.section_index_horizontal == Some(panel.section_index))
        .unwrap();
    [
        &output.sections[station.section_index_vertical.unwrap()],
        &output.sections[panel.section_index],
    ]
}

/// (bending moment, torsion moment MT = -MD) of a load case [N m].
fn moments(section: &SectionOut, load_case: usize) -> (f64, f64) {
    let row = section
        .load_case_loads
        .iter()
        .find(|r| r.load_case == load_case)
        .unwrap();
    (row.bending_moment_n_m, -row.torsion_moment_n_m)
}

/// The cap's only contour segment.
fn cap_segment<'a>(solution: &'a SolutionOut, panel: &PanelResult) -> &'a SegmentOut {
    let [first, last] = panel.segments;
    assert_eq!(first, last, "the cap is one straight segment");
    &solution.segments[first]
}

/// Largest compressive force [N] over the load-case pairs of the deck,
/// from the force of one pair (compression positive). The panel must name
/// a pair with this force as its governing case.
fn largest_compression(
    output: &Output,
    panel: &PanelResult,
    force: impl Fn(usize, usize) -> f64,
) -> f64 {
    let cases = &output.fuselage.load_cases;
    let forces: Vec<f64> = cases
        .iter()
        .map(|c| force(c.load_case_vertical, c.load_case_horizontal))
        .collect();
    let largest = forces.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let named = cases
        .iter()
        .position(|c| Some(&c.title) == panel.load_case_title.as_ref())
        .unwrap();
    let what = format!("{}: {}", panel.component, cases[named].title);
    assert_close(forces[named], largest, STRAIN_FORCE, &what);
    largest
}

/// Strain of the cap [-] (tension positive) in a load-case pair from the
/// stiffnesses of the section output:
/// * vertical bending: -MX (y - ys)/EI_x (MX > 0 compresses the top),
///   horizontal bending MZ (x - xs)/EI_y (the product of inertia of the
///   symmetrical section is 0);
/// * torsion in the cutout bay: the side walls carry it as the couple
///   F = MT/b, each wall bending in its plane with F times the arm from
///   the middle of the bay, opposite on the two sides.
fn cap_strain(
    runs: [&SectionOut; 2],
    panel: &PanelResult,
    vertical: usize,
    horizontal: usize,
) -> f64 {
    // N m^2 per N cm^2
    const M2_PER_CM2: f64 = 1e-4;
    const M_PER_CM: f64 = 1e-2;
    let solution = runs[1].solution.as_ref().unwrap();
    let cap = cap_segment(solution, panel);
    let x_m = 0.5 * (cap.x1_cm + cap.x2_cm) * M_PER_CM;
    let y_m = 0.5 * (cap.y1_cm + cap.y2_cm) * M_PER_CM;
    let (mx, _) = moments(runs[0], vertical);
    let (mz, mt) = moments(runs[1], horizontal);
    let ei_x = solution.bending_stiffness_chord_axis_n_cm2 * M2_PER_CM2;
    let ei_y = solution.bending_stiffness_vertical_axis_n_cm2 * M2_PER_CM2;
    let bending = -mx * (y_m - solution.centroid_y_cm * M_PER_CM) / ei_x
        + mz * (x_m - solution.centroid_x_cm * M_PER_CM) / ei_y;
    let walls = solution.cutout_walls.as_ref().unwrap();
    let (side, sign) = if x_m < 0.0 { (0, -1.0) } else { (1, 1.0) };
    let wall_moment = sign * mt / walls.width_m * walls.arm_m;
    let couple = wall_moment * (y_m - walls.centroid_y_cm[side] * M_PER_CM)
        / walls.bending_stiffness_n_m2[side];
    bending + couple
}

/// Laminate values of a stack that is symmetric and has no
/// tension-shear coupling (fabric at 0 and 45 deg, UD at 0 deg, core), so
/// that B = 0, A16 = A26 = 0: E_x t = A11 - A12^2/A22 [N/mm], D11 and D22
/// [N mm], thickness [mm].
struct HandLaminate {
    membrane_n_per_mm: f64,
    /// Sum of the E_x t of the plies, each free to contract on its own
    /// [N/mm]: the modulus of the section cards (SCHI/SCHA).
    section_membrane_n_per_mm: f64,
    d11_n_mm: f64,
    d22_n_mm: f64,
}

fn hand_laminate(project: &Project, stack: &str) -> HandLaminate {
    let laminates = project.laminates.as_ref().unwrap();
    // (thickness, Q11, Q12, Q22 in the laminate axes) from the outside
    let layers: Vec<(f64, [f64; 3])> = layup::stack(laminates, stack)
        .unwrap()
        .layers
        .iter()
        .map(|layer| {
            if let Some(name) = &layer.core {
                let core = laminates
                    .core_materials
                    .iter()
                    .find(|c| &c.name == name)
                    .unwrap();
                // a core has no Poisson coupling
                let e = core.e_in_plane_mpa;
                return (layer.thickness_mm.unwrap(), [e, 0.0, e]);
            }
            let ply = laminates
                .ply_materials
                .iter()
                .find(|p| Some(&p.name) == layer.ply.as_ref())
                .unwrap();
            let nu21 = ply.nu12 * ply.e2_mpa / ply.e1_mpa;
            let q11 = ply.e1_mpa / (1.0 - ply.nu12 * nu21);
            let q22 = ply.e2_mpa / (1.0 - ply.nu12 * nu21);
            let q12 = ply.nu12 * q22;
            let q66 = ply.g12_mpa;
            let (s, c) = layer.angle_deg.unwrap().to_radians().sin_cos();
            let (s2, c2) = (s * s, c * c);
            let mixed = 2.0 * (q12 + 2.0 * q66) * s2 * c2;
            (
                f64::from(layer.count.unwrap()) * ply.ply_thickness_mm,
                [
                    q11 * c2 * c2 + mixed + q22 * s2 * s2,
                    (q11 + q22 - 4.0 * q66) * s2 * c2 + q12 * (s2 * s2 + c2 * c2),
                    q11 * s2 * s2 + mixed + q22 * c2 * c2,
                ],
            )
        })
        .collect();
    let thickness: f64 = layers.iter().map(|l| l.0).sum();
    let (mut a, mut d) = ([0.0; 3], [0.0; 3]);
    let mut z = -0.5 * thickness;
    for (t, q) in &layers {
        for k in 0..3 {
            a[k] += q[k] * t;
            d[k] += q[k] * ((z + t).powi(3) - z.powi(3)) / 3.0;
        }
        z += t;
    }
    HandLaminate {
        membrane_n_per_mm: a[0] - a[1] * a[1] / a[2],
        section_membrane_n_per_mm: layers
            .iter()
            .map(|(t, q)| t * (q[0] - q[1] * q[1] / q[2]))
            .sum(),
        d11_n_mm: d[0],
        d22_n_mm: d[2],
    }
}

/// Stack of the side wall below the cap of a deck (input of the project:
/// the forward structure range covers the carry-through too).
fn wall_stack(component: &str) -> &'static str {
    match component {
        "fuselage/rear" => "fuselage_rear_skin",
        _ => "fuselage_front_skin",
    }
}

/// Axial stiffness [N] and bending stiffness out of the wall plane
/// [N mm^2] of a profile by hand: the cap (width b) and the acting wall in
/// the wall plane, flange or legs perpendicular to it (centroid at half
/// their depth h), the crown at h.
fn hand_profile(
    project: &Project,
    shape: ProfileShape,
    acting_wall_m: f64,
    component: &str,
    width_mm: f64,
) -> (f64, f64) {
    let cap = hand_laminate(project, "fuselage_sill_longeron");
    let wall = hand_laminate(project, wall_stack(component));
    let (h, crown) = (FLANGE_WIDTH_M * 1000.0, CROWN_WIDTH_M * 1000.0);
    let acting = acting_wall_m * 1000.0;
    let legs = match shape {
        ProfileShape::Rectangle => 0.0,
        ProfileShape::Angle => 1.0,
        ProfileShape::Hat => 2.0,
    };
    let crown = if shape == ProfileShape::Hat {
        crown
    } else {
        0.0
    };
    let ea_leg = cap.membrane_n_per_mm * h;
    let ea_crown = cap.membrane_n_per_mm * crown;
    let ea = cap.membrane_n_per_mm * width_mm
        + wall.membrane_n_per_mm * acting
        + legs * ea_leg
        + ea_crown;
    let centroid = (legs * ea_leg * 0.5 * h + ea_crown * h) / ea;
    // about the wall plane, then to the centroid (parallel axes)
    let about_wall = cap.d11_n_mm * (width_mm + crown)
        + wall.d11_n_mm * acting
        + legs * ea_leg * h * h / 3.0
        + ea_crown * h * h;
    (ea, about_wall - ea * centroid * centroid)
}

fn assert_close(value: f64, expected: f64, tolerance: f64, what: &str) {
    assert!(
        (value / expected - 1.0).abs() < tolerance,
        "{what}: {value} expected {expected}"
    );
}

/// The compressive force of the column is the strain of the cap times the
/// axial stiffness of the whole profile, with or without acting wall.
///
/// The strain comes from the section, whose cap is the sum of its plies
/// (E_x t each, contraction free); the profile's EA is that of the bonded
/// laminate (1/a11). The force must be the one the section is in
/// equilibrium with, so the ratio of the two (0.996 for this cap) stands
/// beside EA: without it the comparison would be 0.4 % off.
#[test]
fn force_is_the_section_strain_times_the_axial_stiffness() {
    for (shape, acting) in [
        (ProfileShape::Rectangle, 0.0),
        (ProfileShape::Angle, 0.0),
        (ProfileShape::Angle, ACTING_WALL_M),
        (ProfileShape::Hat, ACTING_WALL_M),
    ] {
        let project = legacy_with(Some(profile(shape, acting)), WallEdgeSupport::Clamped);
        let (runs, document) = run(&project);
        for (panel, cap, output) in sill_caps(&runs, &document, Some(BucklingMode::ColumnBuckling))
        {
            let what = format!("{shape:?} {acting} {} {}", panel.component, panel.station_m);
            let (ea, _) = hand_profile(&project, shape, acting, &panel.component, panel.width_mm);
            assert_close(cap.axial_stiffness_n.unwrap(), ea, CARD_ROUNDING, &what);
            let sections = section_runs(output, panel);
            let cap_laminate = hand_laminate(&project, "fuselage_sill_longeron");
            let section_share =
                cap_laminate.section_membrane_n_per_mm / cap_laminate.membrane_n_per_mm;
            let expected = largest_compression(output, panel, |vertical, horizontal| {
                -cap_strain(sections, panel, vertical, horizontal) * ea * section_share
            });
            assert!(expected > 0.0, "{what}");
            assert_close(
                cap.compressive_force_n.unwrap(),
                expected,
                STRAIN_FORCE,
                &what,
            );
        }
    }
}

/// Limiting case: a rectangle without flange and without acting wall is
/// the run of the section alone, so its force is the integral of the
/// section stresses over the cap; no profile at all is the same.
#[test]
fn rectangle_without_flange_and_wall_carries_the_integrated_cap_force() {
    let flat = profile(ProfileShape::Rectangle, 0.0);
    let mut forces = Vec::new();
    for given in [Some(flat), None] {
        let project = legacy_with(given, WallEdgeSupport::Clamped);
        let (runs, document) = run(&project);
        let caps = sill_caps(&runs, &document, Some(BucklingMode::ColumnBuckling));
        for (panel, cap, output) in &caps {
            let [vertical_run, horizontal_run] = section_runs(output, panel);
            let segment = |s: &SectionOut| *cap_segment(s.solution.as_ref().unwrap(), panel);
            let (v, h) = (segment(vertical_run), segment(horizontal_run));
            // no window row in this fuselage: no stress from the shear force
            assert!(v.sigma_shear_n_per_cm2.is_none() && h.sigma_shear_n_per_cm2.is_none());
            // the stresses are linear along the cap: mean x area; they
            // belong to the envelope moments and scale with the moment
            let mean = |[a, b]: [f64; 2]| 0.5 * (a + b);
            let area_cm2 = h.thickness_cm * h.arc_length_cm;
            let expected = largest_compression(output, panel, |vertical, horizontal| {
                let (mx, _) = moments(vertical_run, vertical);
                let (mz, mt) = moments(horizontal_run, horizontal);
                let scaled = |moment: f64, reference: f64, stress: [f64; 2]| {
                    if reference == 0.0 {
                        0.0
                    } else {
                        moment / reference * mean(stress)
                    }
                };
                -area_cm2
                    * (scaled(
                        mx,
                        vertical_run.loads.bending_moment_x_n_m,
                        [v.sigma_start_n_per_cm2, v.sigma_end_n_per_cm2],
                    ) + scaled(
                        mz,
                        horizontal_run.loads.bending_moment_z_n_m,
                        [h.sigma_start_n_per_cm2, h.sigma_end_n_per_cm2],
                    ) + scaled(
                        mt,
                        horizontal_run.loads.torsion_moment_n_m,
                        h.sigma_torsion_n_per_cm2.unwrap_or_default(),
                    ))
            });
            let force = cap.compressive_force_n.unwrap();
            let what = format!("{} {}", panel.component, panel.station_m);
            assert_close(force, expected, CARD_ROUNDING, &what);
            forces.push(force);
        }
    }
    let (with_profile, without) = forces.split_at(forces.len() / 2);
    assert_eq!(with_profile, without);
}

/// Without a crippling curve the critical force is that of the elastic
/// column alone: pinned at the frames, bending stiffness EI, on the side
/// wall as a cantilever strip k = 3 D22/h^3 (none on a hinged wall),
/// P_cr = min over the half-waves m of EI (m pi/L)^2 + k (L/(m pi))^2.
#[test]
fn without_a_crippling_curve_the_cap_is_a_pinned_column_on_the_wall() {
    // enough half-waves for the bays of this fuselage (m = 1 .. 2)
    const MOST_HALF_WAVES: usize = 20;
    for (shape, acting, edge) in [
        (ProfileShape::Rectangle, 0.0, WallEdgeSupport::Clamped),
        (
            ProfileShape::Rectangle,
            0.0,
            WallEdgeSupport::SimplySupported,
        ),
        (ProfileShape::Angle, 0.0, WallEdgeSupport::Clamped),
        (ProfileShape::Hat, ACTING_WALL_M, WallEdgeSupport::Clamped),
    ] {
        let project = legacy_with(Some(profile(shape, acting)), edge);
        let frames = &project.components.fuselage.as_ref().unwrap().frames;
        let frame_x = |name: &str| frames.iter().find(|f| f.name == name).unwrap().x_m;
        let (runs, document) = run(&project);
        for (panel, cap, output) in sill_caps(&runs, &document, Some(BucklingMode::ColumnBuckling))
        {
            let what = format!("{shape:?} {edge:?} {} {}", panel.component, panel.station_m);
            // the bay between the frames around the open sections
            let (from, to) = match panel.component.as_str() {
                "fuselage/forward" => ("firewall", "main_spar"),
                "fuselage/carry_through" => ("main_spar", "rear_spar"),
                _ => ("rear_spar", "baggage"),
            };
            assert!(
                panel.station_m > frame_x(from) - DERIVED_POSITION_M
                    && panel.station_m < frame_x(to) + DERIVED_POSITION_M,
                "{what}"
            );
            let length_mm = (frame_x(to) - frame_x(from)) * 1000.0;
            assert_close(panel.length_mm.unwrap(), length_mm, FLOAT_EXACT, &what);
            // the wall: from the cap away from the opening, as long as the
            // contour stays in the wall's laminate
            let segments = &section_runs(output, panel)[1]
                .solution
                .as_ref()
                .unwrap()
                .segments;
            let at = panel.segments[0];
            let below: Vec<&SegmentOut> = if segments[at].x1_cm < 0.0 {
                segments[at + 1..].iter().collect()
            } else {
                segments[..at].iter().rev().collect()
            };
            // (a rigid connector joins the two walls)
            let wall: Vec<&&SegmentOut> = below.iter().skip_while(|s| s.connector).collect();
            let height_mm: f64 = wall
                .iter()
                .take_while(|s| s.laminate == wall[0].laminate)
                .map(|s| s.arc_length_cm * 10.0)
                .sum();
            let k = match edge {
                WallEdgeSupport::Clamped => {
                    let wall = hand_laminate(&project, wall_stack(&panel.component));
                    let k = 3.0 * wall.d22_n_mm / height_mm.powi(3);
                    let reported = cap.foundation_modulus_n_per_mm2.unwrap();
                    assert_close(reported, k, CARD_ROUNDING, &what);
                    k
                }
                WallEdgeSupport::SimplySupported => {
                    assert_eq!(cap.foundation_modulus_n_per_mm2, None, "{what}");
                    0.0
                }
            };
            let (_, ei) = hand_profile(&project, shape, acting, &panel.component, panel.width_mm);
            assert_close(cap.bending_stiffness_n_mm2, ei, CARD_ROUNDING, &what);
            let (critical, half_waves) = (1..=MOST_HALF_WAVES)
                .map(|m| {
                    let wave_number = m as f64 * PI / length_mm;
                    (ei * wave_number.powi(2) + k / wave_number.powi(2), m as f64)
                })
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .unwrap();
            assert_close(
                cap.critical_force_n.unwrap(),
                critical,
                CARD_ROUNDING,
                &what,
            );
            let wave = panel.half_wavelength_mm.unwrap();
            assert_close(wave, length_mm / half_waves, FLOAT_EXACT, &what);
            let factor = critical / cap.compressive_force_n.unwrap();
            assert_close(panel.load_factor.unwrap(), factor, CARD_ROUNDING, &what);
        }
        // the crippling itself is reported as not evaluated, with the reason
        for (panel, cap, _) in sill_caps(&runs, &document, None) {
            assert!(cap.critical_force_n.is_none() && panel.margin.is_none());
            assert!(
                panel.notes.iter().any(|n| n.contains("Crippling")),
                "{panel:?}"
            );
        }
    }
}
