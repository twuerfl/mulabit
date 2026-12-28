//! LIMIT loads of a V-tail (`horizontal_tail.role = "v_tail"`).
//!
//! Method (docs/PROJECT.md, "V-tail"):
//!
//! * [AC 23-9] FAA Advisory Circular 23-9 (27 Jan 1988), means of
//!   compliance with 14 CFR 23.427(c): every condition of the horizontal
//!   and of the vertical tail is applied to both panels, the lateral ones
//!   always with the 1 g balancing tail load (par. 5d), plus the gust
//!   normal to one panel (par. 5d) and full elevator with full rudder
//!   (par. 5f). The 100/80 % split of 23.427(b) is for conventional tails.
//! * [NACA 823] Purser and Campbell, NACA Report 823 (1945), eq. 1-8:
//!   alpha_N = alpha cos(G) +- beta sin(G); vertical force slope
//!   a_N cos^2(G), side force slope K a_N sin^2(G), control terms
//!   a_N tau cos(G) and K a_N tau sin(G).
//!
//! The horizontal-tail conditions of [`super::cs23`] run on the equivalent
//! horizontal tail (area S, slope a_N cos^2(G), elevator angle / cos(G));
//! this module turns their vertical loads into panel loads and adds the
//! lateral conditions. Signs: a panel load is positive along the upper
//! normal of the panel. The *shown* panel is the one of the tail deck; the
//! side force of a value is positive when it loads the shown panel upward.
//!
//! [`VTailSetup`] and the functions after it connect these formulas with the
//! project: input data, deck cases and report rows of the generator.

use super::cs23::{self, Aircraft, FuselageLoad, PointMass, SurfacePoint, TailValue};
use super::cs23_controls::flap_effectiveness;
use super::{ELEVATOR_DECIMALS, TAIL_LOAD_DECIMALS};
use crate::aero::antisymmetric::{self as panel, HalfSpan, PanelSymmetry};
use crate::aero::cores::Wing;
use crate::aero::nonplanar::Symmetry;
use crate::aero::regulation::gust_alleviation;
use crate::consts::{DEG_TO_RAD, G0, PI};
use crate::project::build;
use crate::project::derive::{round_decimals, Derived, SurfaceGeometry};
use crate::project::loads::{GeneratedCase, ResolvedTailCase};
use crate::project::model::{ControlSurface, LiftingSurface, Project};
use crate::project::sweep;

/// Largest dihedral of the panels for which NACA Report 823 verifies the
/// simplified theory by wind-tunnel tests [deg] ("up to about 40").
/// Beyond it the program warns; the formulas are evaluated unchanged.
pub const VERIFIED_DIHEDRAL_MAX_DEG: f64 = 40.0;

/// Gust of the supplementary condition of AC 23-9 par. 5d [m/s]: 50 ft/s
/// at VC normal to the chord plane of one panel.
pub const PANEL_GUST_M_PER_S: f64 = cs23::GUST_VC_M_PER_S;

/// Full elevator input together with full rudder input (AC 23-9 par. 5f),
/// as effective angles of the shown panel [deg] (trailing edge down
/// positive), after the limit of the combined travel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CombinedInput {
    /// Equal part of both panels (change from the trimmed elevator).
    pub elevator_effective_deg: f64,
    /// Opposite part on the shown panel.
    pub rudder_effective_deg: f64,
}

/// V-tail data beyond the equivalent horizontal tail of [`Aircraft`].
#[derive(Clone, Debug, PartialEq)]
pub struct VTail {
    /// Dihedral G of the panels [rad].
    pub dihedral_rad: f64,
    /// Lift slope a_N of the panels in their own plane, equal angles
    /// [1/rad] (area S of both panels).
    pub panel_lift_slope_per_rad: f64,
    /// K = lift with opposite angles / lift with equal angles [-].
    pub antisymmetric_lift_ratio: f64,
    /// Root of the panels above the fuselage axis at the tail [m].
    pub root_height_m: f64,
    /// Effective angle tau delta of full rudder input [deg].
    pub rudder_full_effective_deg: f64,
    /// Full elevator and rudder input together: elevator up and down, each
    /// with the rudder in both directions.
    pub combined: Vec<CombinedInput>,
}

/// Load of the shown panel in one condition, mass case and CG.
#[derive(Clone, Debug, PartialEq)]
pub struct PanelValue {
    pub mass: usize,
    pub cg: usize,
    pub load_factor: f64,
    pub speed_kmh: f64,
    /// Aerodynamic vertical force of both panels [N] (up positive).
    pub vertical_force_n: f64,
    /// Aerodynamic side force of both panels [N] (sign: see the module).
    pub side_force_n: f64,
    /// Air load normal to the shown panel, equal part [N].
    pub symmetric_air_n: f64,
    /// Air load normal to the shown panel, opposite part [N].
    pub antisymmetric_air_n: f64,
    /// Inertia of the panel normal to it, equal part n g cos(G) m/2 [N].
    pub symmetric_inertia_n: f64,
    /// Opposite part (Y/M) sin(G) m/2 [N].
    pub antisymmetric_inertia_n: f64,
    /// Effective ruddervator angle, equal part [deg].
    pub elevator_effective_deg: f64,
    /// Effective ruddervator angle, opposite part on the shown panel [deg].
    pub rudder_effective_deg: f64,
    /// Angle of attack of the shown panel without the deflection [deg].
    pub alpha_deg: f64,
}

impl PanelValue {
    /// Net load normal to the shown panel [N].
    pub fn net_n(&self) -> f64 {
        self.symmetric_air_n + self.antisymmetric_air_n
            - self.symmetric_inertia_n
            - self.antisymmetric_inertia_n
    }

    /// Net load normal to the other panel [N].
    pub fn other_net_n(&self) -> f64 {
        self.symmetric_air_n - self.antisymmetric_air_n - self.symmetric_inertia_n
            + self.antisymmetric_inertia_n
    }
}

/// A condition evaluated for every mass case and CG.
#[derive(Clone, Debug, PartialEq)]
pub struct PanelCondition {
    pub label: String,
    pub paragraph: &'static str,
    pub values: Vec<PanelValue>,
    /// The selected value is the largest load up (true) or down of the
    /// shown panel.
    pub upward: bool,
}

impl PanelCondition {
    /// The critical value of the condition.
    pub fn critical(&self) -> Option<&PanelValue> {
        let order = |a: &&PanelValue, b: &&PanelValue| a.net_n().total_cmp(&b.net_n());
        if self.upward {
            self.values.iter().max_by(order)
        } else {
            self.values.iter().min_by(order)
        }
    }
}

/// What disturbs the 1 g balance in a lateral condition.
#[derive(Clone, Copy, Debug, Default)]
struct Disturbance {
    elevator_deg: f64,
    rudder_deg: f64,
    /// Sideslip loading the shown panel upward [deg].
    sideslip_deg: f64,
    vertical_gust_m_per_s: f64,
    /// Side gust loading the shown panel upward.
    side_gust_m_per_s: f64,
}

impl VTail {
    fn sin_cos(&self) -> (f64, f64) {
        self.dihedral_rad.sin_cos()
    }

    /// Side-force slope dC_Y/d beta = K a_N sin^2(G) [1/rad], area S.
    pub fn side_force_slope_per_rad(&self) -> f64 {
        let (sin, _) = self.sin_cos();
        self.antisymmetric_lift_ratio * self.panel_lift_slope_per_rad * sin * sin
    }

    /// Alleviation factor K_gt and mass ratio of the side gust (23.443(c))
    /// with the area S, the mean panel chord S/b and the slope
    /// K a_N sin^2(G).
    pub fn side_gust_factor(&self, ac: &Aircraft, mass: usize, cg: usize) -> (f64, f64) {
        let air = ac.gust_air(ac.vc_kmh);
        let mu = cs23::fin_gust_mass_ratio(
            ac.masses[mass].mass_kg,
            air.density,
            ac.tail_area_m2 / (2.0 * ac.tail_half_span_m),
            self.side_force_slope_per_rad() * air.tail,
            ac.tail_area_m2,
            ac.yaw_radius_m(),
            ac.tail_x_m - ac.cgs[cg].at_mass(mass),
        );
        (mu, gust_alleviation(mu))
    }

    /// The panel value of a vertical and a side force.
    #[allow(clippy::too_many_arguments)]
    fn value(
        &self,
        ac: &Aircraft,
        mass: usize,
        cg: usize,
        load_factor: f64,
        speed_kmh: f64,
        vertical_force_n: f64,
        side_force_n: f64,
        elevator_effective_deg: f64,
        rudder_effective_deg: f64,
    ) -> PanelValue {
        let (sin, cos) = self.sin_cos();
        let symmetric_air_n = vertical_force_n / (2.0 * cos);
        let antisymmetric_air_n = side_force_n / (2.0 * sin);
        let panel_mass = 0.5 * ac.tail_mass_kg;
        let reference = cs23::dynamic_pressure_pa(ac.rho0, speed_kmh)
            * 0.5
            * ac.tail_area_m2
            * self.panel_lift_slope_per_rad
            * DEG_TO_RAD;
        let alpha_deg = if reference > 0.0 {
            (symmetric_air_n + antisymmetric_air_n / self.antisymmetric_lift_ratio) / reference
                - elevator_effective_deg
                - rudder_effective_deg
        } else {
            0.0
        };
        PanelValue {
            mass,
            cg,
            load_factor,
            speed_kmh,
            vertical_force_n,
            side_force_n,
            symmetric_air_n,
            antisymmetric_air_n,
            symmetric_inertia_n: panel_mass * load_factor * G0 * cos,
            antisymmetric_inertia_n: panel_mass * side_force_n / ac.masses[mass].mass_kg * sin,
            elevator_effective_deg,
            rudder_effective_deg,
            alpha_deg,
        }
    }

    /// The panel value of a symmetric condition (23.421-23.425).
    pub fn symmetric(&self, ac: &Aircraft, v: &TailValue) -> PanelValue {
        let (_, cos) = self.sin_cos();
        self.value(
            ac,
            v.mass,
            v.cg,
            v.load_factor,
            v.speed_kmh,
            v.lift_n,
            0.0,
            v.elevator_effective_deg * cos,
            0.0,
        )
    }

    fn disturbed(
        &self,
        ac: &Aircraft,
        mass: usize,
        cg: usize,
        speed_kmh: f64,
        d: Disturbance,
    ) -> PanelValue {
        let (sin, cos) = self.sin_cos();
        let n = cs23::LEVEL_FLIGHT_LOAD_FACTOR;
        let balance = ac.balance(
            n,
            mass,
            ac.cgs[cg].at_mass(mass),
            speed_kmh,
            ac.aero.cm0_retracted(speed_kmh),
        );
        let wing_lift = n * ac.masses[mass].mass_kg * G0 - balance;
        let trim = ac.elevator_effective_deg(balance, wing_lift, speed_kmh) * cos;
        let force = cs23::dynamic_pressure_pa(ac.rho0, speed_kmh)
            * ac.tail_area_m2
            * self.panel_lift_slope_per_rad
            * DEG_TO_RAD;
        let air = ac.gust_air(speed_kmh);
        let (_, k_g) = ac.gust_factor_in(mass, &air);
        let (_, k_gt) = self.side_gust_factor(ac, mass, cg);
        let vertical = balance
            + force * cos * d.elevator_deg
            + cs23::tail_gust_increment_n(
                k_g,
                ac.rho0,
                d.vertical_gust_m_per_s,
                speed_kmh,
                ac.aero.tail_lift_slope_per_rad * air.tail,
                ac.tail_area_m2,
                ac.aero.wash_factor,
            );
        let side = self.antisymmetric_lift_ratio
            * force
            * (sin * d.rudder_deg + sin * sin * d.sideslip_deg)
            + cs23::fin_gust_load_n(
                k_gt,
                ac.rho0,
                d.side_gust_m_per_s,
                speed_kmh,
                self.side_force_slope_per_rad() * air.tail,
                ac.tail_area_m2,
            );
        self.value(
            ac,
            mass,
            cg,
            n,
            speed_kmh,
            vertical,
            side,
            trim + d.elevator_deg,
            d.rudder_deg,
        )
    }

    /// The lateral conditions, all with the 1 g balancing load of the same
    /// speed, mass case and CG (AC 23-9 par. 5d, 5f): 23.443, 23.441(a)(3),
    /// (a)(1), (a)(2) with both signs on the shown panel, the gust normal
    /// to the shown panel and the combined control input.
    pub fn lateral_conditions(&self, ac: &Aircraft) -> Vec<PanelCondition> {
        let (sin, cos) = self.sin_cos();
        let mut list: Vec<(&str, &str, &'static str, bool, Disturbance)> = Vec::new();
        for sign in [1.0, -1.0] {
            let d = Disturbance::default();
            list.push((
                "443",
                "Boe VC",
                "23.443, 23.427(c)",
                true,
                Disturbance {
                    side_gust_m_per_s: sign * cs23::GUST_VC_M_PER_S,
                    ..d
                },
            ));
            list.push((
                "441",
                "Schieben VA",
                "23.441(a)(3), 23.427(c)",
                false,
                Disturbance {
                    sideslip_deg: sign * cs23::FIN_SIDESLIP_DEG,
                    ..d
                },
            ));
            list.push((
                "441",
                "Ruder VA",
                "23.441(a)(1), 23.427(c)",
                false,
                Disturbance {
                    rudder_deg: sign * self.rudder_full_effective_deg,
                    ..d
                },
            ));
            list.push((
                "441",
                "Rud+Sch VA",
                "23.441(a)(2), 23.427(c)",
                false,
                Disturbance {
                    rudder_deg: sign * self.rudder_full_effective_deg,
                    sideslip_deg: -sign * cs23::FIN_OVERSWING_FACTOR * cs23::FIN_SIDESLIP_DEG,
                    ..d
                },
            ));
            // gust normal to the shown panel: components U cos(G) up and
            // U sin(G) to the side
            list.push((
                "5d",
                "Boe normal VC",
                "AC 23-9 5d, 23.427(c)",
                true,
                Disturbance {
                    vertical_gust_m_per_s: sign * PANEL_GUST_M_PER_S * cos,
                    side_gust_m_per_s: sign * PANEL_GUST_M_PER_S * sin,
                    ..d
                },
            ));
        }
        for input in &self.combined {
            list.push((
                "5f",
                if input.elevator_effective_deg < 0.0 {
                    "HR auf+SR VA"
                } else {
                    "HR ab+SR VA"
                },
                "AC 23-9 5f, 23.427(c)",
                false,
                Disturbance {
                    elevator_deg: input.elevator_effective_deg,
                    rudder_deg: input.rudder_effective_deg,
                    ..Default::default()
                },
            ));
        }
        list.into_iter()
            .map(|(number, what, paragraph, at_vc, d)| {
                let values: Vec<PanelValue> = (0..ac.masses.len())
                    .flat_map(|m| (0..ac.cgs.len()).map(move |c| (m, c)))
                    .map(|(m, c)| {
                        let v = if at_vc {
                            ac.vc_kmh
                        } else {
                            ac.masses[m].va_kmh
                        };
                        self.disturbed(ac, m, c, v, d)
                    })
                    .collect();
                let antisymmetric = values.first().map_or(0.0, |v| v.antisymmetric_air_n);
                PanelCondition {
                    label: format!(
                        "{number}{} {what}",
                        if antisymmetric < 0.0 { "-" } else { "+" }
                    ),
                    paragraph,
                    values,
                    // with an elevator input its direction, else the sign
                    // of the opposite part
                    upward: if d.elevator_deg != 0.0 {
                        d.elevator_deg > 0.0
                    } else {
                        antisymmetric >= 0.0
                    },
                }
            })
            .collect()
    }

    /// Rear-fuselage loads of the lateral conditions: vertical force, side
    /// force and torsion of one case act together. The tail mass relieves
    /// both directions (n g and Y/M); the other masses beyond the free end
    /// (`aft_masses`) only the vertical one (their lateral relief is
    /// neglected, conservative). Torsion about the fuselage axis from the
    /// panel loads at their spanwise centres (`antisymmetric_centers_m` per
    /// case, `symmetric_center_m` for the inertia) and the root height h:
    /// M = 2 (A y_a - I y_s) + h Y_net.
    pub fn fuselage_loads(
        &self,
        ac: &Aircraft,
        cases: &[(String, &'static str, PanelValue)],
        antisymmetric_centers_m: &[f64],
        symmetric_center_m: f64,
        aft_masses: &[PointMass],
    ) -> Vec<FuselageLoad> {
        let (aft_mass, aft_x) = cs23::mass_sum(aft_masses);
        cases
            .iter()
            .zip(antisymmetric_centers_m)
            .map(|((title, paragraph, v), &center)| {
                let n = v.load_factor;
                let vertical = v.vertical_force_n - n * ac.tail_mass_kg * G0;
                let side = v.side_force_n * (1.0 - ac.tail_mass_kg / ac.masses[v.mass].mass_kg);
                let torsion = 2.0
                    * (v.antisymmetric_air_n * center
                        - v.antisymmetric_inertia_n * symmetric_center_m)
                    + self.root_height_m * side;
                let (f, x) = cs23::resultant(vertical, ac.tail_x_m, -n * aft_mass * G0, aft_x);
                FuselageLoad {
                    title: format!("VLW {title}"),
                    paragraph,
                    vertical_force_n: f,
                    horizontal_force_n: side,
                    torsion_moment_n_m: torsion,
                    vertical_force_x_m: x,
                    horizontal_force_x_m: Some(ac.tail_x_m),
                    inertia_load_factor: n,
                    mass_case: Some(v.mass),
                    ground: false,
                    surface_points: vec![SurfacePoint {
                        x_m: ac.tail_x_m,
                        vertical_force_n: vertical,
                        horizontal_force_n: side,
                        torsion_moment_n_m: torsion,
                    }],
                    alternatives: None,
                    free_moments: Vec::new(),
                }
            })
            .collect()
    }
}

/// The effective angles of full elevator with full rudder input: the
/// panel deflections -+ elevator +- rudder, each limited to the combined
/// travel, split again into their equal and opposite parts. Equal part with
/// the effectiveness of the elevator input (`elevator_full_effective_deg` /
/// larger elevator limit), opposite part with the thin-airfoil value of the
/// chord ratio, as the rudder input alone. Empty without the limits.
pub fn combined_inputs(
    surface: &crate::project::model::ControlSurface,
    chord_ratio: f64,
    elevator_full_effective_deg: f64,
) -> Vec<CombinedInput> {
    let (Some(input), Some(travel)) = (surface.ruddervator, surface.deflection_limits_deg) else {
        return Vec::new();
    };
    let elevator = input.elevator_limits_deg;
    let largest = elevator
        .trailing_edge_down_deg
        .max(elevator.trailing_edge_up_deg);
    if largest <= 0.0 {
        return Vec::new();
    }
    let elevator_effectiveness = elevator_full_effective_deg / largest;
    let rudder_effectiveness = flap_effectiveness(chord_ratio);
    let limited =
        |delta: f64| delta.clamp(-travel.trailing_edge_up_deg, travel.trailing_edge_down_deg);
    let mut out = Vec::new();
    for elevator in [
        -elevator.trailing_edge_up_deg,
        elevator.trailing_edge_down_deg,
    ] {
        for rudder in [input.rudder_limit_deg, -input.rudder_limit_deg] {
            let (shown, other) = (limited(elevator + rudder), limited(elevator - rudder));
            out.push(CombinedInput {
                elevator_effective_deg: 0.5 * (shown + other) * elevator_effectiveness,
                rudder_effective_deg: 0.5 * (shown - other) * rudder_effectiveness,
            });
        }
    }
    out
}

/// Lifting-line model of the panels (spanwise distributions of the deck,
/// K and the load centres).
pub struct PanelModel {
    wing: Wing,
    aspect_ratio: f64,
    jump_eps: f64,
}

impl PanelModel {
    pub fn new(surface: &LiftingSurface, geometry: &SurfaceGeometry) -> PanelModel {
        PanelModel {
            wing: Wing {
                half_span_m: geometry.half_span_m,
                lift_slope_per_rad: 2.0 * PI * surface.lift_slope_fraction_of_2pi,
                // the sweep comes from `crate::project::sweep`
                sweep_deg: 0.0,
                neutral_point_chord_frac: geometry.neutral_point_chord_fraction,
                planform: geometry.planform.clone(),
            },
            aspect_ratio: geometry.aspect_ratio,
            jump_eps: crate::params::Params::default().num.alpha_jump_eps,
        }
    }

    fn solve(&self, polygon: &[(f64, f64)], symmetry: PanelSymmetry) -> HalfSpan {
        panel::circulation(&self.wing, polygon, symmetry, self.jump_eps)
    }

    fn flat(&self) -> [(f64, f64); 2] {
        [(0.0, 1.0), (self.wing.half_span_m, 1.0)]
    }

    /// K of the panels.
    pub fn antisymmetric_lift_ratio(&self) -> f64 {
        panel::antisymmetric_lift_ratio(&self.wing, self.jump_eps)
    }

    /// Circulation of the opposite part: the distribution of the rudder
    /// deflection (`rudder` polygon, effective angles) plus the one of
    /// opposite angles of attack, so that the panel load has the
    /// coefficient `coefficient` = A / (q S/2).
    fn opposite(&self, rudder: &[(f64, f64)], coefficient: f64) -> HalfSpan {
        let deflection = self.solve(rudder, PanelSymmetry::Opposite);
        let flat = self.solve(&self.flat(), PanelSymmetry::Opposite);
        let target = coefficient / (2.0 * self.aspect_ratio);
        let factor = (target - panel::half_integral(&deflection)) / panel::half_integral(&flat);
        std::array::from_fn(|i| deflection[i] + factor * flat[i])
    }

    /// Spanwise centre [m] of the opposite part; of the equal angles for a
    /// case without opposite load.
    pub fn antisymmetric_center_m(&self, rudder: &[(f64, f64)], coefficient: f64) -> f64 {
        panel::load_center_eta(&self.opposite(rudder, coefficient)).map_or_else(
            || self.symmetric_center_m(),
            |eta| eta * self.wing.half_span_m,
        )
    }

    /// Spanwise centre [m] of the load of equal angles of attack (the deck
    /// spreads the inertia like it).
    pub fn symmetric_center_m(&self) -> f64 {
        panel::load_center_eta(&self.solve(&self.flat(), PanelSymmetry::Equal)).unwrap_or(0.0)
            * self.wing.half_span_m
    }

    /// The deck distribution of the opposite part: points (y [m], alpha
    /// [deg]) at the Multhopp stations, from the centre outward, of the
    /// symmetric distribution that gives, together with the symmetric
    /// solution of the same `rudder` polygon, the circulation of the
    /// opposite part on the shown panel.
    pub fn deck_correction(&self, rudder: &[(f64, f64)], coefficient: f64) -> Vec<(f64, f64)> {
        let opposite = self.opposite(rudder, coefficient);
        let equal = self.solve(rudder, PanelSymmetry::Equal);
        let difference: HalfSpan = std::array::from_fn(|i| opposite[i] - equal[i]);
        let alpha = panel::equivalent_symmetric_alpha(&self.wing, &difference);
        (0..panel::HALF_STATIONS)
            .rev()
            .map(|i| {
                (
                    panel::station_eta(i) * self.wing.half_span_m,
                    alpha[i] / DEG_TO_RAD,
                )
            })
            .collect()
    }
}

/// The V-tail of the project for the generator.
pub(super) struct VTailSetup<'a> {
    pub(super) data: VTail,
    pub(super) panel: PanelModel,
    sweep: Option<sweep::SweepModel>,
    /// The ruddervator.
    surface: &'a ControlSurface,
    half_span_m: f64,
}

impl VTailSetup<'_> {
    /// Spanwise centre of the opposite panel load [m], sweep included.
    pub(super) fn opposite_center_m(&self, ac: &Aircraft, value: &PanelValue) -> f64 {
        let polygon =
            build::deflection_polygon(self.surface, value.rudder_effective_deg, self.half_span_m);
        let coefficient = panel_coefficient(ac, value);
        let shift = self.sweep.as_ref().map_or(0.0, |s| {
            s.center_shift_m(
                0.5 * ac.tail_area_m2 * coefficient,
                |y| crate::project::derive::interpolate(&polygon, y).unwrap_or(0.0) * DEG_TO_RAD,
                Symmetry::Antisymmetric,
            )
        });
        self.panel.antisymmetric_center_m(&polygon, coefficient) + shift
    }
}

/// V-tail data from the project and the stage-1 coefficients; None for
/// another tail ([`crate::project::validate`] has checked the input).
pub(super) fn v_tail_setup<'a>(
    project: &'a Project,
    derived: &Derived,
    ac: &Aircraft,
) -> Option<VTailSetup<'a>> {
    let tail = project
        .components
        .horizontal_tail
        .as_ref()
        .filter(|t| t.role.is_v_tail())?;
    let geometry = derived.horizontal_tail.as_ref()?;
    let surface = tail.control_surfaces.first()?;
    let dihedral_rad = tail.placement.dihedral_deg * DEG_TO_RAD;
    let panel = PanelModel::new(tail, geometry);
    let axis_z = project
        .components
        .fuselage
        .as_ref()
        .and_then(|f| f.height_at(ac.tail_x_m))
        .map_or(0.0, |h| h.axis_z_m);
    let rudder_limit_deg = surface.ruddervator.map_or(0.0, |r| r.rudder_limit_deg);
    let elevator_full_effective_deg = ac.elevator_full_effective_deg * dihedral_rad.cos();
    let chord_ratio = surface.mean_chord_ratio(&|y| geometry.chord_at(y).0);
    let sweep = sweep::SweepModel::of_surface(tail, geometry);
    // K of the swept panels: both slopes of the ratio change
    let sweep_ratio = sweep.as_ref().map_or(1.0, |s| {
        s.slope_ratio(Symmetry::Antisymmetric) / s.slope_ratio(Symmetry::Symmetric)
    });
    Some(VTailSetup {
        data: VTail {
            dihedral_rad,
            panel_lift_slope_per_rad: ac.aero.tail_lift_slope_per_rad / dihedral_rad.cos().powi(2),
            antisymmetric_lift_ratio: panel.antisymmetric_lift_ratio() * sweep_ratio,
            root_height_m: tail.placement.root_leading_edge_z_m - axis_z,
            rudder_full_effective_deg: flap_effectiveness(chord_ratio) * rudder_limit_deg,
            combined: combined_inputs(surface, chord_ratio, elevator_full_effective_deg),
        },
        panel,
        sweep,
        surface,
        half_span_m: geometry.half_span_m,
    })
}

/// Coefficient A / (q S/2) of the opposite panel load [-].
fn panel_coefficient(ac: &Aircraft, value: &PanelValue) -> f64 {
    value.antisymmetric_air_n
        / (0.5 * ac.tail_area_m2 * cs23::dynamic_pressure_pa(ac.rho0, value.speed_kmh))
}

/// The tail-deck case of a panel value: the deck shows one panel and its
/// load counts both halves, hence twice the net load normal to the panel.
pub(super) fn v_tail_deck_case(ac: &Aircraft, title: &str, value: &PanelValue) -> ResolvedTailCase {
    ResolvedTailCase {
        title: title.into(),
        mass_case: value.mass,
        speed_kmh: value.speed_kmh,
        tail_load_n: round_decimals(2.0 * value.net_n(), TAIL_LOAD_DECIMALS),
        air_load_n: 2.0 * value.symmetric_air_n,
        elevator_effective_deg: round_decimals(value.elevator_effective_deg, ELEVATOR_DECIMALS),
        panel: (value.side_force_n != 0.0).then(|| crate::project::loads::ResolvedPanelLoad {
            antisymmetric_coefficient: panel_coefficient(ac, value),
            rudder_effective_deg: round_decimals(value.rudder_effective_deg, ELEVATOR_DECIMALS),
        }),
        new_block: false,
        point_loads: Vec::new(),
    }
}

/// Report row of a panel case; the force is the net load normal to the
/// shown panel.
pub(super) fn v_tail_report(
    ac: &Aircraft,
    v: &VTailSetup,
    title: &str,
    paragraph: &str,
    value: &PanelValue,
) -> GeneratedCase {
    GeneratedCase {
        component: "V-Leitwerk".into(),
        title: title.into(),
        paragraph: paragraph.into(),
        mass_case: Some(ac.masses[value.mass].name.clone()),
        load_factor: Some(value.load_factor),
        speed_kmh: Some(value.speed_kmh),
        force_n: Some(round_decimals(value.net_n(), TAIL_LOAD_DECIMALS)),
        detail: format!(
            "Netto senkrecht zur Fläche (andere Fläche {:.0} N), SP {} ({:.3} m), L = {:.0} N, \
             Y = {:.0} N, Ruder wirksam {:.2} {:+.2} Grad, K = {:.3}",
            value.other_net_n(),
            ac.cgs[value.cg].label,
            ac.cgs[value.cg].at_mass(value.mass),
            value.vertical_force_n,
            value.side_force_n,
            value.elevator_effective_deg,
            value.rudder_effective_deg,
            v.data.antisymmetric_lift_ratio
        ),
    }
}
