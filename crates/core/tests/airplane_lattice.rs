//! The lattice of the whole airplane on the examples: fineness and the
//! mutual wash of the surfaces.

use mulabit_core::project::{
    self,
    airplane_lattice::{AirplaneLattice, LiftPlacement, Surface},
    LatticePanels, Project,
};

/// Wing, horizontal surface and what both do to each other.
struct Values {
    wing_load_m2: f64,
    wing_center_x_m: f64,
    wing_center_station_m: f64,
    horizontal_load_m2: f64,
    /// Load of the horizontal surface with / without the wing.
    wash_factor: f64,
    /// Load of the wing with / without the horizontal surface.
    wing_factor: f64,
    mac_m: f64,
    half_span_m: f64,
}

fn values(name: &str, panels: LatticePanels) -> Values {
    let path = format!("{}/../../examples/{name}", env!("CARGO_MANIFEST_DIR"));
    let project = project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
    let derived = project::derive::derive(&project, 0.25);
    let solve = |wanted: fn(Surface) -> bool, surface: Surface| {
        let model = AirplaneLattice::with_panels(&project, &derived, 0.0, wanted, panels).unwrap();
        model.load(&model.incidence(), surface).unwrap()
    };
    let wing_alone = solve(|s| s != Surface::Horizontal, Surface::Wing);
    let wing = solve(|s| s != Surface::Fin, Surface::Wing);
    let alone = solve(|s| s == Surface::Horizontal, Surface::Horizontal);
    let horizontal = solve(|s| s != Surface::Fin, Surface::Horizontal);
    Values {
        wing_load_m2: wing.load_m2,
        wing_center_x_m: wing.center_x_m,
        wing_center_station_m: wing.center_station_m,
        horizontal_load_m2: horizontal.load_m2,
        wash_factor: horizontal.load_m2 / alone.load_m2,
        wing_factor: wing.load_m2 / wing_alone.load_m2,
        mac_m: derived.wing.mac_m,
        half_span_m: derived.wing.half_span_m,
    }
}

const EXAMPLES: [(&str, bool); 4] = [
    ("legacy/LEGACY_PROJECT.json", false),
    ("vtail4/VTAIL4_PROJECT.json", false),
    ("varieze/VARIEZE_PROJECT.json", true),
    ("starship/STARSHIP_PROJECT.json", true),
];

/// The lattice of the loads against one with 1.5 times the strips and rows:
/// wing loads within 1 %, loads of the horizontal surface within 1.2 % (the
/// V-tail is at 1.05 %), wash within 1.5 %, centres within 0.5 % of MAC and half span.
#[test]
fn fine_enough() {
    let default = LatticePanels::default();
    let finer = LatticePanels {
        wing_strips: default.wing_strips * 3 / 2,
        horizontal_strips: default.horizontal_strips * 3 / 2,
        tip_fin_strips: default.tip_fin_strips * 3 / 2,
        chord_rows: default.chord_rows * 3 / 2,
    };
    for (name, _) in EXAMPLES {
        let (a, b) = (values(name, default), values(name, finer));
        for (what, change, limit) in [
            ("wing", a.wing_load_m2 / b.wing_load_m2 - 1.0, 0.01),
            (
                "horizontal",
                a.horizontal_load_m2 / b.horizontal_load_m2 - 1.0,
                0.012,
            ),
            ("wash", a.wash_factor / b.wash_factor - 1.0, 0.015),
            ("wing factor", a.wing_factor / b.wing_factor - 1.0, 0.01),
            (
                "x",
                (a.wing_center_x_m - b.wing_center_x_m) / b.mac_m,
                0.005,
            ),
            (
                "y",
                (a.wing_center_station_m - b.wing_center_station_m) / b.half_span_m,
                0.005,
            ),
        ] {
            assert!(change.abs() < limit, "{name} {what}: {change}");
        }
    }
}

/// A tail flies in the downwash of the wing, which it hardly changes; a
/// canard in its upwash, and it takes lift from the wing.
#[test]
fn surfaces_see_each_other() {
    for (name, canard) in EXAMPLES {
        let v = values(name, LatticePanels::default());
        if canard {
            assert!((1.0..1.2).contains(&v.wash_factor), "{name}");
            assert!((0.8..0.97).contains(&v.wing_factor), "{name}");
        } else {
            assert!((0.4..0.8).contains(&v.wash_factor), "{name}");
            assert!((v.wing_factor - 1.0).abs() < 0.02, "{name}");
        }
    }
}

/// The lift of the Starship wing acts behind the quarter chord (strake),
/// that of the straight wings a little ahead of it. The moments without a
/// force of a deck add up to lift times mean arm. The forces by the fuselage
/// have no resultant and move the lift of the wing a little outboard.
#[test]
fn place_of_the_lift_along_the_chord() {
    for (name, range) in [
        ("legacy/LEGACY_PROJECT.json", 0.003..0.015),
        ("vtail4/VTAIL4_PROJECT.json", 0.005..0.030),
        ("starship/STARSHIP_PROJECT.json", -0.06..-0.03),
    ] {
        let path = format!("{}/../../examples/{name}", env!("CARGO_MANIFEST_DIR"));
        let project = project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
        let derived = project::derive::derive(&project, 0.25);
        let shift = LiftPlacement::new(&project, &derived, Surface::Wing).unwrap();
        let arm = shift.mean_arm_m();
        assert!(range.contains(&arm), "{name} {arm}");
        let half = derived.wing.half_span_m;
        let grid: Vec<f64> = (0..=20).map(|k| half * f64::from(k) / 20.0).collect();
        let loads = shift.point_loads(1e4, &grid);
        let sum: f64 = loads.iter().map(|l| l.torsion_moment_n_m).sum();
        assert!((sum - 1e4 * arm).abs() < 0.2, "{name} {sum} {arm}");
        assert!(loads.iter().all(|l| l.force_n == 0.0));
        let (stations, forces) = shift.fuselage_loads(1e4);
        assert!(forces.iter().sum::<f64>().abs() < 1e-6, "{name}");
        let moment: f64 = stations.iter().zip(&forces).map(|(y, f)| y * f).sum();
        assert!((moment - 1e4 * shift.span_shift_m()).abs() < 1e-6, "{name}");
        assert!(
            (0.0..0.03).contains(&(shift.span_shift_m() / half)),
            "{name}"
        );
    }
}

/// Shift of the neutral point by the fuselage: the wide cabin ahead of the
/// small wing of the Legacy counts most. Without the fuselage in the lattice
/// it follows from the free moment, below that of the body in undisturbed
/// flow, pi/2 INT w^2 dx. An entered value has precedence.
#[test]
fn neutral_point_shift_by_the_fuselage() {
    for (name, in_lattice, range) in [
        ("legacy/LEGACY_PROJECT.json", 0.18..0.22, 0.11..0.135),
        ("vtail4/VTAIL4_PROJECT.json", 0.08..0.10, 0.03..0.04),
        ("varieze/VARIEZE_PROJECT.json", 0.095..0.115, 0.045..0.06),
        ("starship/STARSHIP_PROJECT.json", 0.045..0.06, 0.022..0.032),
    ] {
        let path = format!("{}/../../examples/{name}", env!("CARGO_MANIFEST_DIR"));
        let mut project = project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
        let derived = project::derive::derive(&project, 0.25);
        let shift = derived.fuselage_neutral_point_shift_m / derived.wing.mac_m;
        assert!(in_lattice.contains(&shift), "{name} {shift}");
        project.aerodynamics.slender_body = Some(project::SlenderBodyInput {
            active: false,
            ..Default::default()
        });
        let derived = project::derive::derive(&project, 0.25);
        let shift = derived.fuselage_neutral_point_shift_m / derived.wing.mac_m;
        assert!(range.contains(&shift), "{name} {shift}");
        let moment = project::fuselage_moment::free_moment(&project, &derived).unwrap();
        let outline = &project.components.fuselage.as_ref().unwrap().half_width;
        let free: f64 = outline
            .windows(2)
            .map(|w| {
                let (a, b) = (2.0 * w[0].half_width_m, 2.0 * w[1].half_width_m);
                (w[1].x_m - w[0].x_m) * (a * a + a * b + b * b) / 3.0
            })
            .sum::<f64>()
            * std::f64::consts::FRAC_PI_2;
        assert!(
            moment > 0.2 * free && moment < free,
            "{name} {moment} {free}"
        );
        project.aerodynamics.fuselage_neutral_point_shift_mac_pct = Some(5.0);
        let entered = project::derive::derive(&project, 0.25);
        let shift = entered.fuselage_neutral_point_shift_m / entered.wing.mac_m;
        assert!((shift - 0.05).abs() < 1e-12);
    }
}

/// The boxes cover the planform outside the fuselage, a deflected flap loads its own strips most
/// and an antisymmetric aileron gives no symmetric load; the numbers of the
/// project are used, those outside the limits are an error.
#[test]
fn panels_of_the_project() {
    let path = format!(
        "{}/../../examples/legacy/LEGACY_PROJECT.json",
        env!("CARGO_MANIFEST_DIR")
    );
    let mut project = project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
    let derived = project::derive::derive(&project, 0.25);
    let build =
        |p: &Project| AirplaneLattice::new(p, &derived, 0.0, |s| s != Surface::Fin).unwrap();
    let airplane = build(&project);
    let lattice = &airplane.lattice;
    let wing = airplane.part(Surface::Wing).unwrap();
    let area: f64 = (0..lattice.boxes.len())
        .filter(|&k| wing.strips.contains(&lattice.boxes[k].strip))
        .map(|k| {
            let [a, b, c, d] = lattice.corners(k);
            let plan = 0.5 * ((d[0] - a[0]) + (c[0] - b[0])) * (b[1] - a[1]).hypot(b[2] - a[2]);
            assert!((plan - lattice.area_m2(k)).abs() < 1e-12);
            plan
        })
        .sum();
    let inside = 0.5 * (derived.wing.chord_at(0.0).0 + derived.wing.chord_at(wing.root_m).0);
    let outside = 0.5 * derived.wing.area_m2 - inside * wing.root_m;
    assert!(wing.root_m > 0.2, "{}", wing.root_m);
    assert!((area / outside - 1.0).abs() < 0.01, "{area} {outside}");
    let flap = &project.components.wing.control_surfaces[0];
    let loads = lattice.strip_loads(&airplane.deflection(Surface::Wing, flap));
    let largest = (0..loads.len())
        .max_by(|a, b| loads[*a].total_cmp(&loads[*b]))
        .unwrap();
    let y = wing.stations[largest];
    assert!(y > flap.y_start_m && y < flap.y_end_m, "{y}");
    let boxes = lattice.boxes.len();
    project.aerodynamics.lattice = Some(LatticePanels {
        chord_rows: 4,
        ..Default::default()
    });
    assert_eq!(2 * build(&project).lattice.boxes.len(), boxes);
    project.aerodynamics.lattice = Some(LatticePanels {
        chord_rows: 2,
        ..Default::default()
    });
    assert_eq!(build(&project).lattice.boxes.len(), boxes);
    assert!(!project.aerodynamics.lattice.unwrap().valid());
}

/// The strips follow the planform: their chord is the entered one at every
/// station of the wing ahead of a round tip, under the flaps as well.
#[test]
fn strips_follow_the_planform() {
    const TOLERANCE_M: f64 = 1e-3;
    for (name, _) in EXAMPLES {
        let path = format!("{}/../../examples/{name}", env!("CARGO_MANIFEST_DIR"));
        let project = project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
        let derived = project::derive::derive(&project, 0.25);
        let airplane =
            AirplaneLattice::new(&project, &derived, 0.0, |s| s != Surface::Fin).unwrap();
        let wing = &derived.wing;
        let round_tip_m = project
            .components
            .wing
            .planform
            .tip_ellipse_length_m
            .unwrap_or(0.0);
        let part = airplane.part(Surface::Wing).unwrap();
        for (k, &middle) in part.strips.clone().zip(&part.stations) {
            let strip = &airplane.lattice.strips[k];
            if middle + 0.5 * strip.width_m() > wing.half_span_m - round_tip_m + TOLERANCE_M {
                continue; // reaches into the round tip
            }
            for t in [0.0, 0.25, 0.5, 0.75, 1.0] {
                let station = middle + (t - 0.5) * strip.width_m();
                let chord = strip.a.chord_m + t * (strip.b.chord_m - strip.a.chord_m);
                let entered = wing.chord_at(station.max(0.0)).0;
                assert!(
                    (chord - entered).abs() < TOLERANCE_M,
                    "{name} y = {station:.3} m: {chord:.3} m, planform {entered:.3} m"
                );
            }
        }
    }
}

/// The fuselage in the coefficients: it takes lift from the wing inside and
/// gives lift ahead of it, so the neutral point moves forward. The numbers of
/// elements hardly matter; input that gives no body is an error.
#[test]
fn fuselage_in_the_lattice() {
    use project::{airplane_lattice::AirplaneCoefficients, SlenderBodyInput};
    for (name, _) in EXAMPLES {
        let path = format!("{}/../../examples/{name}", env!("CARGO_MANIFEST_DIR"));
        let mut project = project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
        let mut solve = |input: SlenderBodyInput| {
            project.aerodynamics.slender_body = Some(input);
            let derived = project::derive::derive(&project, 0.25);
            let c = AirplaneCoefficients::new(&project, &derived, 0.0).unwrap();
            let h = c.horizontal.unwrap();
            [
                c.wing_lift_slope_per_rad,
                h.lift_slope_per_rad,
                h.wash_factor,
                derived.fuselage_neutral_point_shift_m / derived.wing.mac_m,
            ]
        };
        let default = SlenderBodyInput::default();
        let base = solve(default.clone());
        let without = solve(SlenderBodyInput {
            active: false,
            ..default.clone()
        });
        assert!((base[0] / without[0] - 1.0).abs() < 0.07, "{name} {base:?}");
        assert!(base[3] > without[3], "{name} {base:?} {without:?}");
        for input in [
            SlenderBodyInput {
                slender_elements: 80,
                ..default.clone()
            },
            SlenderBodyInput {
                skin_points: 48,
                ..default.clone()
            },
            SlenderBodyInput {
                tube_elements: Some(24),
                ..default.clone()
            },
        ] {
            let other = solve(input);
            for k in 0..3 {
                let change = other[k] / base[k] - 1.0;
                assert!(change.abs() < 0.03, "{name} {k}: {change}");
            }
            assert!((other[3] - base[3]).abs() < 0.004, "{name} {other:?}");
        }
    }
}

/// Stations, angles and shape entered like on the cards of a body are used as
/// they are; input that gives no body is an error of the project.
#[test]
fn entered_slender_body() {
    use mulabit_core::input::json::model::HalfWidthPoint;
    use project::SlenderBodyInput;
    let path = format!(
        "{}/../../examples/legacy/LEGACY_PROJECT.json",
        env!("CARGO_MANIFEST_DIR")
    );
    let mut project = project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
    let point = |x_m: f64, half_width_m: f64| HalfWidthPoint { x_m, half_width_m };
    let input = SlenderBodyInput {
        axis_z_m: Some(0.05),
        height_to_width: Some(1.0),
        slender_stations: vec![point(0.3, 0.0), point(2.0, 0.5), point(6.5, 0.1)],
        tube_stations: vec![point(0.3, 0.5), point(2.5, 0.5), point(6.5, 0.2)],
        skin_angles_deg: vec![30.0, 60.0, 120.0, 150.0, 210.0, 330.0],
        ..Default::default()
    };
    project.aerodynamics.slender_body = Some(input.clone());
    let errors = |project: &Project| {
        let derived = project::derive::derive(project, 0.25);
        let found = project::checks::check(project, &derived, None);
        found.iter().filter(|d| d.check == "slender_body").count()
    };
    assert_eq!(errors(&project), 0);
    let derived = project::derive::derive(&project, 0.25);
    let airplane = AirplaneLattice::new(&project, &derived, 0.0, |s| s != Surface::Fin).unwrap();
    let body = airplane.lattice.body().unwrap();
    assert_eq!((body.axis_z_m, body.height_to_width), (0.05, 1.0));
    assert_eq!((body.slender.len(), body.tube.len()), (2, 2));
    assert_eq!(body.slender[1].start_m, 0.5);
    assert!(body.skin_angles_rad.iter().all(|a| a.len() == 6));
    project.aerodynamics.slender_body = Some(SlenderBodyInput {
        slender_stations: vec![point(2.0, 0.5), point(0.3, 0.0), point(6.5, 0.1)],
        ..input
    });
    assert_eq!(errors(&project), 1);
}
