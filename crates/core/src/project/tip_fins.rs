//! Fins on the wing tips (winglets, tip sails): their loads from the flow
//! of the wing and from sideslip and rudder, the change of the spanwise
//! lift distribution of the wing, and the loads of both as point loads of
//! the wing and the fin deck (docs/PROJECT.md "Fins on the wing tips").
//!
//! Everything comes from one linear lattice of wing and fins
//! ([`crate::aero::nonplanar`]). The wing deck keeps its own lifting line
//! and its prescribed lift n W; it gets the **difference** of the lattices
//! with and without fins at the same lift. The fin deck likewise.
//! Signs: a fin load N is positive along the fin normal, i.e. inboard (and
//! up with an outboard cant).

use super::canard::CanardWash;
use super::derive::{round_decimals, Derived, LENGTH_DECIMALS};
use super::loads::DeckPointLoad;
use super::model::*;
use super::regulation::{POINT_FORCE_DECIMALS, POINT_MOMENT_DECIMALS};
use super::sweep::{
    balanced, edges, line_x, lumps, station_grid, wing_angles, BOUND_CHORD_FRACTION,
    MIN_POINT_LOAD_N, SURFACE_STRIPS,
};
use crate::aero::nonplanar::{Lattice, Strip, Symmetry};
use crate::consts::{DEG_TO_RAD, G0, PI};
use crate::input::json::Symmetry as DistributionSymmetry;

/// Strips of the fin [-] (as [`SURFACE_STRIPS`] on the wing).
const FIN_STRIPS: usize = 24;

/// Flight or ground state of a wing case.
#[derive(Clone, Copy, Debug)]
pub struct FlightState {
    /// Dynamic pressure [Pa].
    pub q_pa: f64,
    /// Lift of one wing half [N], without that of the horizontal surface.
    pub half_lift_n: f64,
    /// Lift of the horizontal surface [N] (wash of a canard on the wing).
    pub horizontal_lift_n: f64,
    /// Load factor (inertia of the fin).
    pub load_factor: f64,
    /// Mass of the aircraft [kg].
    pub mass_kg: f64,
    /// Mass of one fin [kg] and its centre of gravity (global, right) [m].
    pub fin_mass: Option<(f64, [f64; 3])>,
}

/// Yaw input of a lateral case, seen from the right fin: positive angles
/// load it inboard.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LateralInput {
    /// Sideslip angle [rad].
    pub sideslip_rad: f64,
    /// Effective rudder angle tau delta of the right fin [rad].
    pub rudder_rad: f64,
    /// Rudder angle of the left fin as a multiple of it: +1 to the same
    /// side (rudders moving together), 0 neutral (outward only).
    pub other_rudder: f64,
}

/// Loads of one case on the right half.
#[derive(Clone, Debug)]
pub struct TipFinLoads {
    /// Air load of the right fin along its normal [N].
    pub fin_n: f64,
    /// Height of its centre above the fin root, N-weighted [m].
    pub center_height_m: f64,
    /// Side force of both fins, positive to the left [N].
    pub side_force_n: f64,
    /// Point loads of the wing deck.
    pub wing: Vec<DeckPointLoad>,
    /// Point loads of the fin deck (redistribution and inertia).
    pub fin: Vec<DeckPointLoad>,
}

/// The lattice model of wing and tip fins.
pub struct TipFinModel<'a> {
    project: &'a Project,
    derived: &'a Derived,
    fin: &'a VerticalTail,
    /// Wing and fins.
    lattice: Lattice,
    /// The wing alone, and the fin alone with its mirror image at the root
    /// (the planform of the fin deck).
    wing_alone: Lattice,
    fin_alone: Lattice,
    /// Wing strips at the start of the lattice.
    wing_strips: usize,
    /// Span station of every strip [m] (wing y, fin height).
    stations: Vec<f64>,
    /// Toe angle [rad].
    toe_rad: f64,
    /// Wash of a canard on the wing.
    canard: Option<CanardWash>,
}

impl<'a> TipFinModel<'a> {
    /// None without fins on the wing tips.
    pub fn new(project: &'a Project, derived: &'a Derived) -> Option<TipFinModel<'a>> {
        let (fin, tips) = project.components.wing_tip_fins()?;
        let placement = derived.vertical_tail?;
        let wing = &derived.wing;
        let slope = |fraction: f64| 2.0 * PI * fraction;
        let wing_slope = slope(project.components.wing.lift_slope_fraction_of_2pi);
        let fin_slope = slope(
            fin.lift_slope_fraction_of_2pi
                .unwrap_or(project.components.wing.lift_slope_fraction_of_2pi),
        );
        let mut strips = Vec::new();
        let mut stations = Vec::new();
        let normal = wing.panel_normal(1.0);
        // the bound vortex in the chord plane at zero incidence
        let at = |y: f64| {
            let y = y.min(wing.half_span_m);
            [
                wing.global_x(y, BOUND_CHORD_FRACTION),
                wing.global_y(y),
                wing.global_z(y),
            ]
        };
        for w in edges(SURFACE_STRIPS, false).windows(2) {
            let (y0, y1) = (w[0] * wing.half_span_m, w[1] * wing.half_span_m);
            let y = 0.5 * (y0 + y1);
            strips.push(Strip {
                a: at(y0),
                b: at(y1),
                chord_m: wing.chord_at(y).0,
                normal,
                lift_slope_per_rad: wing_slope,
            });
            stations.push(y);
        }
        let wing_strips = strips.len();
        let wing_alone = Lattice::new(strips.clone())?;
        let mut alone = Vec::new();
        let frame = placement.frame;
        let (e_h, o) = (frame.span_direction(), frame.origin_m);
        for w in edges(FIN_STRIPS, true).windows(2) {
            let (h0, h1) = (w[0] * fin.height_m, w[1] * fin.height_m);
            let h = 0.5 * (h0 + h1);
            let bound = |h: f64| {
                let (chord, x_le) = fin.chord_at(h);
                [
                    o[0] + x_le + BOUND_CHORD_FRACTION * chord,
                    o[1] + h * e_h[1],
                    o[2] + h * e_h[2],
                ]
            };
            let strip = Strip {
                a: bound(h0),
                b: bound(h1),
                chord_m: fin.chord_at(h).0,
                normal: frame.normal(),
                lift_slope_per_rad: fin_slope,
            };
            strips.push(strip);
            stations.push(h);
            let flat = |h: f64| [bound(h)[0], h, 0.0];
            alone.push(Strip {
                a: flat(h0),
                b: flat(h1),
                normal: [0.0, 0.0, 1.0],
                ..strip
            });
        }
        Some(TipFinModel {
            project,
            derived,
            fin,
            lattice: Lattice::new(strips)?,
            wing_alone,
            fin_alone: Lattice::new(alone)?,
            wing_strips,
            stations,
            toe_rad: tips.toe_in_deg * DEG_TO_RAD,
            canard: CanardWash::new(project, derived),
        })
    }

    /// Angles per strip: `wing(y)` on the wing, `fin(h)` on the fin.
    fn angles(&self, wing: impl Fn(f64) -> f64, fin: impl Fn(f64) -> f64) -> Vec<f64> {
        self.stations
            .iter()
            .enumerate()
            .map(|(k, &s)| {
                if k < self.wing_strips {
                    wing(s)
                } else {
                    fin(s)
                }
            })
            .collect()
    }

    /// Angles of 1 rad incidence of the whole wing with its fins.
    fn incidence(&self) -> Vec<f64> {
        self.lattice.strips.iter().map(|s| s.normal[2]).collect()
    }

    /// Rudder angle 1 rad (effective) over the rudder span.
    fn rudder(&self) -> Vec<f64> {
        let surface = self.fin.control_surfaces.first();
        self.angles(
            |_| 0.0,
            |h| match surface {
                Some(s) if h >= s.y_start_m && h <= s.y_end_m => 1.0,
                _ => 0.0,
            },
        )
    }

    /// Ratio of the lift slopes of the wing with and without fins
    /// (end-plate effect; lift of the wing strips only).
    pub fn wing_lift_slope_ratio(&self) -> f64 {
        let n = self.wing_strips;
        let with: f64 = self.lattice.loads(&self.incidence(), Symmetry::Symmetric)[..n]
            .iter()
            .sum();
        let alone: f64 = self
            .wing_alone
            .loads(&self.incidence()[..n], Symmetry::Symmetric)
            .iter()
            .sum();
        with / alone
    }

    /// Normal load of one fin per dynamic pressure [m^2] for 1 rad of wing
    /// incidence and for 1 rad of its own toe angle.
    pub fn unit_fin_loads_m2(&self) -> [f64; 2] {
        let sum = |angles: &[f64]| -> f64 {
            self.lattice.loads(angles, Symmetry::Symmetric)[self.wing_strips..]
                .iter()
                .sum()
        };
        [sum(&self.incidence()), sum(&self.angles(|_| 0.0, |_| 1.0))]
    }

    /// Side-force slope of both fins in sideslip, based on the area of both
    /// [1/rad] (with their mutual interference and that of the wing).
    pub fn side_force_slope_per_rad(&self) -> f64 {
        let area = self.derived.vertical_tail.map_or(0.0, |g| g.area_m2);
        let loads = self
            .lattice
            .loads(&self.sideslip(), Symmetry::Antisymmetric);
        let fin: f64 = loads[self.wing_strips..].iter().sum();
        fin * self.cos_cant() / area
    }

    fn cos_cant(&self) -> f64 {
        self.derived
            .vertical_tail
            .map_or(1.0, |g| g.frame.cant_rad.cos())
    }

    /// Angles of 1 rad sideslip that loads the right fin inboard.
    fn sideslip(&self) -> Vec<f64> {
        self.lattice.strips.iter().map(|s| -s.normal[1]).collect()
    }

    /// Strip loads of wing and right fin from a lateral input [N].
    fn lateral(&self, q: f64, input: &LateralInput) -> Vec<f64> {
        let rudder = self.rudder();
        let half = |factor: f64| -> Vec<f64> {
            rudder
                .iter()
                .map(|r| r * factor * input.rudder_rad)
                .collect()
        };
        // rudder angles of the two fins as equal and opposite parts (equal:
        // both inboard)
        let equal = half(0.5 * (1.0 - input.other_rudder));
        let mut opposite = half(0.5 * (1.0 + input.other_rudder));
        for (o, s) in opposite.iter_mut().zip(self.sideslip()) {
            *o += s * input.sideslip_rad;
        }
        let mut loads = self.lattice.loads(&opposite, Symmetry::Antisymmetric);
        for (l, e) in loads.iter_mut().zip(self.equal_loads(&equal)) {
            *l += e;
        }
        loads.iter().map(|l| q * l).collect()
    }

    /// Strip loads per dynamic pressure of equal fin angles at unchanged
    /// lift of the wing (its incidence follows; the load factor is
    /// prescribed).
    fn equal_loads(&self, angles: &[f64]) -> Vec<f64> {
        let n = self.wing_strips;
        let base = self.lattice.loads(angles, Symmetry::Symmetric);
        let unit = self.lattice.loads(&self.incidence(), Symmetry::Symmetric);
        let alpha = base[..n].iter().sum::<f64>() / unit[..n].iter().sum::<f64>();
        base.iter().zip(&unit).map(|(b, u)| b - alpha * u).collect()
    }

    /// Side force of both fins, positive to the left [N].
    pub fn side_force_n(&self, q: f64, input: &LateralInput) -> f64 {
        let right: f64 = self.lateral(q, input)[self.wing_strips..].iter().sum();
        // the left fin sees the sideslip with the other sign
        let left: f64 = self.lateral(
            q,
            &LateralInput {
                sideslip_rad: -input.sideslip_rad,
                rudder_rad: 0.0,
                other_rudder: 0.0,
            },
        )[self.wing_strips..]
            .iter()
            .sum::<f64>()
            + {
                // rudder only, seen from the left fin
                let own = -input.other_rudder * input.rudder_rad;
                self.rudder_pair(q, own, input.rudder_rad)
            };
        (right - left) * self.cos_cant()
    }

    /// Load of a fin with the rudder angle `own` while the opposite fin has
    /// `other` (both positive inboard) [N].
    fn rudder_pair(&self, q: f64, own: f64, other: f64) -> f64 {
        let rudder = self.rudder();
        let angles = |factor: f64| -> Vec<f64> { rudder.iter().map(|r| r * factor).collect() };
        let sum = |loads: Vec<f64>| loads[self.wing_strips..].iter().sum::<f64>();
        q * (sum(self.equal_loads(&angles(0.5 * (own + other))))
            + sum(self
                .lattice
                .loads(&angles(0.5 * (own - other)), Symmetry::Antisymmetric)))
    }

    /// Angles of the given wing distributions with `symmetry` per strip and
    /// `fin` on the fins.
    fn given(
        &self,
        distributions: &[String],
        symmetry: DistributionSymmetry,
        fin: f64,
    ) -> Vec<f64> {
        let half_span_m = self.derived.wing.half_span_m;
        let wing = wing_angles(self.project, half_span_m, distributions, symmetry);
        self.angles(wing, |_| fin)
    }

    /// Strip loads of wing and fin at the prescribed lift of the wing, and
    /// those of the wing alone at the same lift [N]: symmetric part.
    fn symmetric(&self, state: &FlightState, distributions: &[String]) -> (Vec<f64>, Vec<f64>) {
        let n = self.wing_strips;
        let mut given = self.given(distributions, DistributionSymmetry::Symmetric, self.toe_rad);
        if let Some(canard) = &self.canard {
            for (angle, &y) in given[..n].iter_mut().zip(&self.stations) {
                *angle += state.horizontal_lift_n / state.q_pa * canard.angle_rad(y);
            }
        }
        let incidence = self.incidence();
        let at_lift = |lattice: &Lattice, given: &[f64], incidence: &[f64]| -> Vec<f64> {
            balanced(
                &lattice.loads(given, Symmetry::Symmetric),
                &lattice.loads(incidence, Symmetry::Symmetric),
                |k| if k < n { 1.0 } else { 0.0 },
                state.half_lift_n / state.q_pa,
            )
            .iter()
            .map(|l| state.q_pa * l)
            .collect()
        };
        (
            at_lift(&self.lattice, &given, &incidence),
            at_lift(&self.wing_alone, &given[..n], &incidence[..n]),
        )
    }

    /// The same for the ailerons of `distributions` in the steady roll that
    /// makes the rolling moment of wing and fins zero (the deck balances
    /// its wing in the same way). Roll axis: the root of the wing.
    fn rolling(&self, q_pa: f64, distributions: &[String]) -> (Vec<f64>, Vec<f64>) {
        let n = self.wing_strips;
        let given = self.given(distributions, DistributionSymmetry::Antisymmetric, 0.0);
        let axis_z = self.derived.wing.global_z(0.0);
        // angle of 1 rad/m roll and lever of a strip load about the axis
        let arms: Vec<f64> = self
            .lattice
            .strips
            .iter()
            .map(|s| {
                let p = s.center();
                p[1] * s.normal[2] - (p[2] - axis_z) * s.normal[1]
            })
            .collect();
        let in_roll = |lattice: &Lattice, count: usize| -> Vec<f64> {
            balanced(
                &lattice.loads(&given[..count], Symmetry::Antisymmetric),
                &lattice.loads(&arms[..count], Symmetry::Antisymmetric),
                |k| arms[k],
                0.0,
            )
            .iter()
            .map(|l| q_pa * l)
            .collect()
        };
        (
            in_roll(&self.lattice, arms.len()),
            in_roll(&self.wing_alone, n),
        )
    }

    /// Shift of the aerodynamic centre of the wing by the fins [m], aft
    /// positive: the changed lift distribution of 1 rad on the
    /// neutral-point line.
    pub fn aerodynamic_center_shift_m(&self) -> f64 {
        let wing = &self.derived.wing;
        // zero toe: additional lift only
        let incidence = self.incidence();
        let n = self.wing_strips;
        let unit = |lattice: &Lattice, incidence: &[f64]| -> Vec<f64> {
            let loads = lattice.loads(incidence, Symmetry::Symmetric);
            let lift: f64 = loads[..n].iter().sum();
            loads.iter().map(|l| l / lift).collect()
        };
        unit(&self.lattice, &incidence)[..n]
            .iter()
            .zip(unit(&self.wing_alone, &incidence[..n]))
            .zip(&self.stations)
            .map(|((with, alone), &y)| {
                (with - alone) * wing.global_x(y, wing.neutral_point_chord_fraction)
            })
            .sum()
    }

    /// Lift per span of the wing without fins at a flight state, (y [m],
    /// [N/m]): the counterpart of the lifting line of the wing deck.
    pub fn wing_alone_lift(
        &self,
        state: &FlightState,
        distributions: &[String],
    ) -> Vec<(f64, f64)> {
        let (_, alone) = self.symmetric(state, distributions);
        alone
            .iter()
            .zip(&self.stations)
            .zip(&self.wing_alone.strips)
            .map(|((f, y), s)| (*y, f / s.width_m()))
            .collect()
    }

    /// All loads of a case: the symmetric flight state and, for the lateral
    /// cases of 23.445(d), the yaw input on top of it.
    pub fn loads(
        &self,
        state: &FlightState,
        distributions: &[String],
        lateral: Option<&LateralInput>,
    ) -> TipFinLoads {
        let n = self.wing_strips;
        let (mut strips, mut alone) = self.symmetric(state, distributions);
        // ailerons: the fins of both sides are loaded to the same side
        let (rolling, rolling_alone) = self.rolling(state.q_pa, distributions);
        for (s, r) in strips.iter_mut().zip(&rolling) {
            *s += r;
        }
        for (s, r) in alone.iter_mut().zip(&rolling_alone) {
            *s += r;
        }
        let roll_side_force_n = 2.0 * rolling[n..].iter().sum::<f64>() * self.cos_cant();
        let side_force_n = roll_side_force_n
            + lateral.map_or(0.0, |input| {
                for (s, l) in strips.iter_mut().zip(self.lateral(state.q_pa, input)) {
                    *s += l;
                }
                self.side_force_n(state.q_pa, input)
            });
        let fin_strips = &strips[n..];
        let fin_n: f64 = fin_strips.iter().sum();
        let moment: f64 = fin_strips
            .iter()
            .zip(&self.stations[n..])
            .map(|(f, h)| f * h)
            .sum();
        let wing_difference: Vec<f64> =
            strips[..n].iter().zip(&alone).map(|(a, b)| a - b).collect();
        let mut wing = vec![self.root_load(state, fin_strips, side_force_n)];
        wing.extend(lumps(
            &wing_difference,
            &self.stations[..n],
            &station_grid(
                self.derived.wing.half_span_m,
                self.project.components.wing.output_station_step_m,
            ),
            |y| line_x(&self.derived.wing, y, self.derived.wing.neutral_point_chord_fraction),
            "PKTL: change of the lift distribution by the tip fins (no resultant in symmetric flight)",
        ));
        TipFinLoads {
            fin_n,
            center_height_m: if fin_n.abs() > MIN_POINT_LOAD_N {
                moment / fin_n
            } else {
                0.0
            },
            side_force_n,
            wing,
            fin: self.fin_deck_loads(state, fin_strips, side_force_n, lateral),
        }
    }

    /// Air and inertia load of the fin at the wing tip. The weight force
    /// n g m is in the BALL card ([`super::masses::wing_items_per_side`]);
    /// here its lever outboard of the tip and the lateral inertia. The
    /// vertical force includes the part -F_y tan(dihedral), so that the
    /// bending moment about the x axis is exact at every wing station. The
    /// axial force and the in-plane moment of the side force are not carried
    /// by the wing deck.
    fn root_load(&self, state: &FlightState, fin: &[f64], side_force_n: f64) -> DeckPointLoad {
        let wing = &self.derived.wing;
        let tip = [
            0.0,
            wing.global_y(wing.half_span_m),
            wing.global_z(wing.half_span_m),
        ];
        let mut force = [0.0; 3];
        let (mut bending, mut x_moment) = (0.0, 0.0);
        let mut add = |at: [f64; 3], f: [f64; 3]| {
            force[1] += f[1];
            force[2] += f[2];
            bending += (at[1] - tip[1]) * f[2] - (at[2] - tip[2]) * f[1];
            x_moment += at[0] * f[2];
        };
        for (load, strip) in fin.iter().zip(&self.lattice.strips[self.wing_strips..]) {
            add(strip.center(), strip.normal.map(|c| c * load));
        }
        if let Some((mass, cg)) = state.fin_mass {
            // the side force to the left accelerates the aircraft to the left
            add(cg, [0.0, mass / state.mass_kg * side_force_n, 0.0]);
            let weight = -state.load_factor * G0 * mass;
            bending += (cg[1] - tip[1]) * weight;
        }
        let slope = (wing.placement.dihedral_deg * DEG_TO_RAD).tan();
        let x_tip = wing.global_x(wing.half_span_m, BOUND_CHORD_FRACTION);
        let normal_force = force[2] - force[1] * slope;
        DeckPointLoad {
            y_m: round_decimals(wing.half_span_m, LENGTH_DECIMALS),
            force_n: round_decimals(normal_force, POINT_FORCE_DECIMALS),
            x_m: Some(round_decimals(
                x_tip - wing.placement.root_leading_edge_x_m,
                LENGTH_DECIMALS,
            )),
            // nose-up moment of the vertical forces about x_tip
            torsion_moment_n_m: round_decimals(x_tip * force[2] - x_moment, POINT_MOMENT_DECIMALS),
            bending_moment_n_m: round_decimals(bending, POINT_MOMENT_DECIMALS),
            source: format!(
                "PKTL: root load of the tip fin, air load {:.0} N inboard",
                fin.iter().sum::<f64>()
            ),
        }
    }

    /// Fin deck: the difference between the fin in the lattice and the fin
    /// mirrored at its root (the distribution of the deck) at the same load,
    /// and the inertia of the fin normal to its plane, spread like its
    /// chord^2.
    fn fin_deck_loads(
        &self,
        state: &FlightState,
        fin: &[f64],
        side_force_n: f64,
        lateral: Option<&LateralInput>,
    ) -> Vec<DeckPointLoad> {
        let (Some(surface), Some(step)) = (
            &self.derived.vertical_tail_surface,
            self.fin.output_station_step_m,
        ) else {
            return Vec::new();
        };
        let n = self.wing_strips;
        let stations = &self.stations[n..];
        let rudder: Vec<f64> = self.rudder()[n..]
            .iter()
            .map(|r| r * lateral.map_or(0.0, |l| l.rudder_rad) * state.q_pa)
            .collect();
        let base = self.fin_alone.loads(&rudder, Symmetry::Symmetric);
        let unit = self
            .fin_alone
            .loads(&vec![1.0; rudder.len()], Symmetry::Symmetric);
        let sum = |l: &[f64]| l.iter().sum::<f64>();
        let factor = (sum(fin) - sum(&base)) / sum(&unit);
        let difference: Vec<f64> = fin
            .iter()
            .zip(base.iter().zip(&unit))
            .map(|(f, (b, u))| f - b - factor * u)
            .collect();
        let grid = station_grid(self.fin.height_m, step);
        let mut out = lumps(
            &difference,
            stations,
            &grid,
            |h| line_x(surface, h, surface.neutral_point_chord_fraction),
            "PKTL: load distribution of the fin beside the wing (no resultant)",
        );
        if let (Some((mass, _)), Some(placement)) = (state.fin_mass, self.derived.vertical_tail) {
            let cant = placement.frame.cant_rad;
            // inertia -m a along the normal (inboard, up)
            let inertia = -mass
                * (side_force_n / state.mass_kg * cant.cos() + state.load_factor * G0 * cant.sin());
            let weights: Vec<f64> = self.lattice.strips[n..]
                .iter()
                .map(|s| s.chord_m.powi(2) * s.width_m())
                .collect();
            let total = sum(&weights);
            let spread: Vec<f64> = weights.iter().map(|w| inertia * w / total).collect();
            out.extend(lumps(
                &spread,
                stations,
                &grid,
                |h| {
                    line_x(
                        surface,
                        h,
                        super::derive::VERTICAL_TAIL_MASS_CENTER_CHORD_FRACTION,
                    )
                },
                "PKTL: inertia of the fin normal to its plane",
            ));
        }
        out
    }
}
