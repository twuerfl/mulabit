//! Control surfaces on more than two supports and on tracks in a project
//! (docs/PROJECT.md "More than two supports"): the coupling to the parent
//! through the stick model against the deflection of the parent deck, the
//! equilibrium, the influence of the fittings. The closed forms of the
//! solver are in `control/supports.rs` and `control/parent.rs`.

use mulabit_core::consts::CM_PER_M;
use mulabit_core::project::control::SurfaceResult;
use mulabit_core::project::{self, summary, Built, Hinge, Project, SupportKind, SurfaceNames};

/// Force and moment equilibrium of the strip sums [N, N m].
const EQUILIBRIUM: f64 = 1e-6;

/// Stick model against the deflection of the deck, relative to the part of
/// the bending alone [-]: linear cut loads between the output stations
/// instead of the kinks at the hinges, trapezoidal rule of the deck.
const DEFLECTION_TOLERANCE: f64 = 0.06;

/// Fitting stiffness far below that of wing and aileron [N/m].
const VERY_SOFT_N_PER_M: f64 = 1.0;
/// Deviation from the rigid surface on equal springs at that stiffness [-].
const RIGID_SURFACE_TOLERANCE: f64 = 1e-3;

fn legacy() -> Project {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/legacy/LEGACY_PROJECT.json"
    );
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

fn with_supports(name: &str, supports: &[Hinge]) -> Built {
    let mut p = legacy();
    let surface = p
        .components
        .wing
        .control_surfaces
        .iter_mut()
        .find(|s| s.name == name)
        .unwrap();
    surface.hinges = supports.to_vec();
    project::build(&p, "LEGACY_PROJECT.json").unwrap()
}

fn surface<'a>(built: &'a Built, name: &str) -> &'a SurfaceResult {
    built.surfaces.iter().find(|s| s.name == name).unwrap()
}

fn hinges(stations: &[f64], stiffness_n_per_m: Option<f64>) -> Vec<Hinge> {
    stations
        .iter()
        .map(|&y_m| Hinge {
            y_m,
            stiffness_n_per_m,
            ..Default::default()
        })
        .collect()
}

/// How far the middle of three values is off the straight line through the
/// other two.
fn sag(y: &[f64], w: &[f64]) -> f64 {
    let t = (y[1] - y[0]) / (y[2] - y[0]);
    w[1] - (1.0 - t) * w[0] - t * w[2]
}

#[test]
fn two_hinges_need_no_coupling() {
    let built = project::build(&legacy(), "LEGACY_PROJECT.json").unwrap();
    assert!(built.derived.support_couplings.is_empty());
    assert!(built.surfaces.iter().all(|s| s.indeterminate.is_none()));
}

/// The aileron on three hinges: the curve into which the wing of the stick
/// model forces it is that of the BIEG deflection of the final wing deck,
/// which already contains the reactions (so the one further pass is exact),
/// plus the shear deformation, which only the stick model has.
#[test]
fn the_surface_follows_the_deflection_of_the_deck() {
    let y = [2.57, 2.975, 3.38];
    let built = with_supports("aileron", &hinges(&y, None));
    let aileron = surface(&built, "aileron");
    let report = aileron.indeterminate.as_ref().unwrap();
    assert!(report.parent_deformation && report.surface_sections && report.rigid_fittings);
    assert_eq!(aileron.hinge_y_m, y);
    for c in &aileron.cases {
        let sum = c.hinge_reactions_n.iter().sum::<f64>() + c.air_load_n + c.inertia_n;
        assert!(sum.abs() < EQUILIBRIUM, "{}: {sum}", c.case.title);
    }
    let coupling = built.derived.support_couplings[0]
        .coupling
        .as_ref()
        .unwrap();
    assert!(!coupling.cases.is_empty());
    let runs = summary::run_decks(&built, &Default::default());
    let wing = &runs[0].output;
    let mut compared = 0;
    for motion in &coupling.cases {
        let case = aileron
            .cases
            .iter()
            .find(|c| c.case.title == motion.case)
            .unwrap();
        // the wing at the hinges: without the aileron, then its reactions
        let w: Vec<f64> = motion
            .free
            .iter()
            .zip(&coupling.compliance)
            .map(|(free, row)| {
                let own: f64 = row
                    .iter()
                    .zip(&case.hinge_reactions_n)
                    .map(|(c, r)| c * r)
                    .sum();
                free - own
            })
            .collect();
        let title = case.case.parent_case.as_deref().unwrap();
        let Some(number) = wing
            .load_cases
            .iter()
            .find(|c| c.title.trim() == title)
            .map(|c| c.number)
        else {
            continue;
        };
        let deflections = &wing.deflections.last().unwrap().load_cases;
        let Some(deflection) = deflections.iter().find(|d| d.load_case == number) else {
            continue;
        };
        let geometry = &built.derived.wing;
        let stations = &deflection.stations;
        let shear_stiffness = |y: f64| {
            let section = wing
                .sections
                .iter()
                .find(|s| (s.position_m - y).abs() < 1e-9);
            let solution = section.unwrap().solution.as_ref().unwrap();
            solution.shear_stiffness_vertical_n.unwrap()
        };
        // per interval the shear force -dMB/dy over the shear stiffness
        let mut shear = vec![0.0];
        for w in stations.windows(2) {
            let force = w[0].bending_moment_n_m - w[1].bending_moment_n_m;
            let stiffness = 0.5 * (shear_stiffness(w[0].y_m) + shear_stiffness(w[1].y_m));
            shear.push(shear[shear.len() - 1] + force / stiffness);
        }
        let (mut bending, mut total) = (Vec::new(), Vec::new());
        for &y in &y {
            // cubic between the stations from deflection and slope; a
            // nose-up twist lowers the hinge line behind the axis
            let i = stations
                .partition_point(|p| p.y_m <= y)
                .clamp(1, stations.len() - 1);
            let (a, b) = (&stations[i - 1], &stations[i]);
            let h = b.y_m - a.y_m;
            let t = (y - a.y_m) / h;
            let (wa, wb) = (a.deflection_cm / CM_PER_M, b.deflection_cm / CM_PER_M);
            let w = wa * (1.0 + 2.0 * t) * (1.0 - t).powi(2)
                + a.slope * h * t * (1.0 - t).powi(2)
                + wb * t * t * (3.0 - 2.0 * t)
                - b.slope * h * t * t * (1.0 - t);
            let twist = (a.twist_deg + t * (b.twist_deg - a.twist_deg)).to_radians();
            let arm = 0.75 * geometry.chord_at(y).0 - geometry.shear_center_offset_at(y);
            bending.push(w);
            total.push(w - twist * arm + shear[i - 1] + t * (shear[i] - shear[i - 1]));
        }
        let (stick, deck, bending) = (sag(&y, &w), sag(&y, &total), sag(&y, &bending));
        println!(
            "{}: {:.4} mm, deck {:.4} mm (bending alone {:.4} mm)",
            motion.case,
            1e3 * stick,
            1e3 * deck,
            1e3 * bending
        );
        assert!(
            (stick - deck).abs() < DEFLECTION_TOLERANCE * bending.abs(),
            "{}: {stick} vs {deck}",
            motion.case
        );
        compared += 1;
    }
    assert!(compared > 0, "no common load case with the BIEG table");
}

/// On very soft fittings the aileron is a rigid body on three equal springs
/// at equal distances: the middle one carries a third of the load, whatever
/// its distribution. Rigid fittings give something else.
#[test]
fn very_soft_fittings_share_the_load() {
    let y = [2.57, 2.975, 3.38];
    let shares = |stiffness: Option<f64>| -> Vec<f64> {
        let built = with_supports("aileron", &hinges(&y, stiffness));
        let aileron = surface(&built, "aileron");
        let loads = aileron.cases.iter().map(|c| c.air_load_n + c.inertia_n);
        let cases = aileron.cases.iter().zip(loads);
        cases
            .filter(|(_, load)| load.abs() > EQUILIBRIUM)
            .map(|(c, load)| -c.hinge_reactions_n[1] / load)
            .collect()
    };
    for share in shares(Some(VERY_SOFT_N_PER_M)) {
        assert!(
            (share - 1.0 / 3.0).abs() < RIGID_SURFACE_TOLERANCE,
            "{share}"
        );
    }
    // some load cases come close to a third by chance, not all of them
    assert!(shares(None).iter().any(|s| (s - 1.0 / 3.0).abs() > 0.01));
}

/// The flap on two tracks: the tracks carry the moment, not the control
/// system; the transfer to the wing contains force and moment.
#[test]
fn flap_on_tracks() {
    let tracks: Vec<Hinge> = [0.94, 1.96]
        .iter()
        .map(|&y_m| Hinge {
            y_m,
            support: SupportKind::Track,
            ..Default::default()
        })
        .collect();
    let built = with_supports("flap", &tracks);
    let flap = surface(&built, "flap");
    assert!(flap.indeterminate.as_ref().unwrap().parent_deformation);
    assert!(flap.control_system.is_none());
    assert_eq!(flap.support_label(1), "Schiene außen");
    let hinged = project::build(&legacy(), "LEGACY_PROJECT.json").unwrap();
    for (c, h) in flap.cases.iter().zip(&surface(&hinged, "flap").cases) {
        let sum: f64 = c.track_moments_n_m.iter().sum();
        assert!((sum + c.hinge_moment_n_m).abs() < EQUILIBRIUM);
        assert!(c.actuator_force_n.is_none());
        // two supports: the forces stay statically determinate
        for (a, b) in c.hinge_reactions_n.iter().zip(&h.hinge_reactions_n) {
            assert!((a - b).abs() < 1e-5 * b.abs().max(1.0), "{a} {b}");
        }
        for p in [c.diagram.first().unwrap(), c.diagram.last().unwrap()] {
            assert!(p.torsion_n_m.abs() < EQUILIBRIUM);
        }
    }
    assert!(flap
        .feedback
        .iter()
        .all(|f| f.track_moment_n_m.is_some() && f.actuator_moment_n_m.is_none()));
}

/// A divided flap in one lift distribution: the same wing loads as the flap
/// in one piece; a gap between the named surfaces is an input error.
#[test]
fn divided_flap_in_one_distribution() {
    const JOINT_M: f64 = 1.45;
    let flap_moments = |p: &Project| -> Vec<f64> {
        let mut p = p.clone();
        // the division changes the surface loads, not the lift distribution
        for surface in &mut p.components.wing.control_surfaces {
            surface.hinges.clear();
        }
        let built = project::build(&p, "LEGACY_PROJECT.json").unwrap();
        let runs = summary::run_decks(&built, &Default::default());
        let cases = runs[0].output.load_cases.iter();
        let flaps = cases.filter(|c| c.title.contains("Klappen"));
        flaps.map(|c| c.stations[0].bending_moment_n_m).collect()
    };
    let whole = legacy();
    let mut divided = whole.clone();
    let wing = &mut divided.components.wing;
    let mut outer = wing.control_surfaces[0].clone();
    assert_eq!(outer.name, "flap");
    wing.control_surfaces[0].y_end_m = JOINT_M;
    outer.name = "flap_outer".into();
    outer.y_start_m = JOINT_M;
    wing.control_surfaces.insert(1, outer);
    for d in &mut wing.alpha_distributions {
        if d.control_surface == Some(SurfaceNames::One("flap".into())) {
            let names = vec!["flap".into(), "flap_outer".into()];
            d.control_surface = Some(SurfaceNames::Several(names));
        }
    }
    let moments = flap_moments(&whole);
    assert!(!moments.is_empty());
    // the joint is a further limit of the strips of the lattice
    // (relative to the largest moment: the gust cases with n near 0 nearly
    // cancel at the root)
    const STRIP_LIMIT_REL: f64 = 1e-4;
    let largest = moments.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    let of_two = flap_moments(&divided);
    assert_eq!(moments.len(), of_two.len());
    for (one, two) in moments.iter().zip(&of_two) {
        assert!(
            (one - two).abs() <= STRIP_LIMIT_REL * largest,
            "{one} {two}"
        );
    }
    divided.components.wing.control_surfaces[1].y_start_m = JOINT_M + 0.1;
    let errors = project::build(&divided, "LEGACY_PROJECT.json").unwrap_err();
    assert!(errors.to_string().contains("must start where"), "{errors}");
}

/// Fowler flap (split airfoil in the middle of the flap span, docs/PROJECT.md
/// "Split airfoils"): the cases with the flap extended carry the flap load
/// at its leading edge in the extended position, lip - overlap of the split
/// airfoil (0.90 - 0.02); the flap turned up stays on the hinge line. The
/// same flap without the split airfoil carries every load on the hinge line,
/// with the same forces.
#[test]
fn fowler_flap_carries_its_load_at_the_extended_position() {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/legacy/LEGACY_PROJECT_FOWLER.json"
    );
    let fowler = project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
    let mut clean = fowler.clone();
    for station in clean.components.wing.airfoil_stations.iter_mut() {
        if station.airfoil.contains("Fowler") {
            station.airfoil = "NLF(1)-0215F".into();
        }
    }
    let built = |p: &Project| project::build(p, "LEGACY_PROJECT_FOWLER.json").unwrap();
    let (with_split, without) = (built(&fowler), built(&clean));
    let informs = |b: &Built| b.diagnostics.iter().any(|d| d.check == "fowler_travel");
    assert!(informs(&with_split) && !informs(&without));
    let (extended, retracted) = (surface(&with_split, "flap"), surface(&without, "flap"));
    let geometry = &with_split.derived.wing;
    let (mut moved, mut kept) = (0, 0);
    for (a, b) in extended.feedback.iter().zip(&retracted.feedback) {
        assert_eq!((&a.case, &a.at), (&b.case, &b.at));
        assert!(
            (a.normal_force_n - b.normal_force_n).abs() < 1e-9 * b.normal_force_n.abs().max(1.0)
        );
        let case = extended
            .cases
            .iter()
            .find(|c| c.case.title == a.case)
            .unwrap();
        let chord = geometry.chord_at(a.y_m).0;
        let hinge = 0.75;
        let fraction = if case.case.deflection_deg > 0.0 {
            0.88
        } else {
            hinge
        };
        // torsion about the shear centre: force times the chordwise arm
        let arm =
            (a.parent_torsion_n_m.unwrap() - b.parent_torsion_n_m.unwrap()) / a.normal_force_n;
        if a.normal_force_n.abs() > 1.0 {
            assert!(
                (arm - (fraction - hinge) * chord).abs() < 1e-9,
                "{} {arm}",
                a.case
            );
        }
        if fraction > hinge {
            moved += 1;
        } else {
            kept += 1;
        }
    }
    assert!(moved > 0 && kept > 0, "{moved} {kept}");
}
