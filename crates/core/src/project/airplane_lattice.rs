//! The lifting surfaces of the whole airplane in one vortex lattice
//! ([`crate::aero::lattice`]): wing, horizontal tail, canard or V-tail and
//! fins on the wing tips, with their mutual wash. The aerodynamic baseline
//! of projects (docs/ROADMAP.md, decision 2026-12-19); plain decks keep the
//! lifting line of Multhopp.
//!
//! A fin in the plane of symmetry ([`Surface::Fin`]) is taken only when it is
//! asked for: it carries nothing in symmetric flow. Zero incidence in the geometry (linear theory: angles act
//! at the control points only).
//!
//! The fuselage is a slender body with a tube ([`super::slender_body`]). A
//! surface through it has its inner end at the skin of the tube; what it
//! would carry inside acts on the fuselage.

use super::derive::{round_decimals, Derived, SurfaceGeometry, LENGTH_DECIMALS};
use super::loads::DeckPointLoad;
use super::model::*;
use super::regulation::POINT_MOMENT_DECIMALS;
use super::slender_body::{skin_station, slender_body, surface_section};
use crate::aero::lattice::{span_stations, Edge, Lattice, Strip, Symmetry};
use crate::aero::slender_body::SlenderBody;
use crate::consts::PI;
use std::sync::{Arc, Mutex, PoisonError};

/// Number of the fuselage fin among the surfaces of the lattice (wing 0,
/// horizontal surface 1).
const FIN_SURFACE: usize = 2;

/// Least rows of a control surface [-].
const MIN_SURFACE_ROWS: usize = 2;

/// Breaks closer than this fraction of the half span fall together [-].
const MIN_BREAK_DISTANCE: f64 = 2e-3;

/// Steps of the fuselage between plane of symmetry and skin, over which its
/// share of the lift is spread in a deck [-].
const CARRY_OVER_STATIONS: usize = 10;

/// Lattices kept for the next request [-]: the stages of one project run ask
/// for the same few (whole airplane, each surface alone, without fuselage).
const KEPT_LATTICES: usize = 8;

/// Geometry of a lattice and the lattice itself.
struct Kept {
    strips: Vec<Strip>,
    body: Option<SlenderBody>,
    mach: f64,
    lattice: Arc<Lattice>,
}

/// The last lattices, the newest at the end. A lattice follows from its
/// geometry alone, so a kept one has the same numbers as a new one.
static KEPT: Mutex<Vec<Kept>> = Mutex::new(Vec::new());

/// [`Lattice::new`], or the kept one of the same geometry.
fn lattice(strips: Vec<Strip>, body: Option<SlenderBody>, mach: f64) -> Option<Arc<Lattice>> {
    let kept = || KEPT.lock().unwrap_or_else(PoisonError::into_inner);
    {
        let mut all = kept();
        let same = |k: &Kept| k.mach == mach && k.body == body && k.strips == strips;
        if let Some(index) = all.iter().position(same) {
            let found = all.remove(index);
            let lattice = found.lattice.clone();
            all.push(found);
            return Some(lattice);
        }
    }
    let lattice = Arc::new(Lattice::new(strips.clone(), body.clone(), mach)?);
    let mut all = kept();
    if all.len() >= KEPT_LATTICES {
        all.remove(0);
    }
    all.push(Kept {
        strips,
        body,
        mach,
        lattice: lattice.clone(),
    });
    Some(lattice)
}

/// Lifting surface of the lattice.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Surface {
    Wing,
    /// Tail, canard or V-tail panel.
    Horizontal,
    /// Right one of the fins on the wing tips.
    TipFin,
    /// Fin of the fuselage; one on the centre line carries only in
    /// antisymmetric flow (sideslip, roll, yaw).
    Fin,
}

/// Strips of one surface in the lattice.
#[derive(Clone, Debug)]
pub struct Part {
    pub surface: Surface,
    /// Range of its strips.
    pub strips: std::ops::Range<usize>,
    /// Span station of every strip [m] (fin: height above the root).
    pub stations: Vec<f64>,
    /// Span station of the inner end [m]: the skin of the fuselage, else 0.
    pub root_m: f64,
}

/// The lattice of an airplane at one Mach number.
#[derive(Clone, Debug)]
pub struct AirplaneLattice {
    pub lattice: Arc<Lattice>,
    pub parts: Vec<Part>,
}

/// Lift of a part in a solution.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PartLoad {
    /// Load of the right half along its normal per dynamic pressure [m^2].
    pub load_m2: f64,
    /// Place of the load [m], global x and span station.
    pub center_x_m: f64,
    pub center_station_m: f64,
}

/// Row limits of a strip with a hinge line at `hinge` [chord fraction].
fn rows(hinge: Option<f64>, count: usize) -> Vec<f64> {
    let steps = |from: f64, to: f64, n: usize| {
        (1..=n).map(move |k| from + (to - from) * k as f64 / n as f64)
    };
    let mut limits = vec![0.0];
    match hinge.filter(|h| *h > 0.0 && *h < 1.0) {
        Some(h) => {
            let behind = ((1.0 - h) * count as f64).round() as usize;
            let behind = behind.clamp(MIN_SURFACE_ROWS, count - 1);
            limits.extend(steps(0.0, h, count - behind));
            limits.extend(steps(h, 1.0, behind));
        }
        None => limits.extend(steps(0.0, 1.0, count)),
    }
    limits
}

/// Geometry of a surface for its strips.
struct Panel<'a> {
    /// Inner and outer end [m].
    root_m: f64,
    span_m: f64,
    section: Option<usize>,
    /// Kinks of the planform [m].
    kinks: Vec<f64>,
    controls: &'a [ControlSurface],
    normal: [f64; 3],
    lift_slope_fraction_of_2pi: f64,
    strips: usize,
    rows: usize,
    both_ends: bool,
}

impl Panel<'_> {
    fn station(&self, fraction: f64) -> f64 {
        self.root_m + fraction * (self.span_m - self.root_m)
    }

    /// Strip limits inside the span as fractions of it.
    fn breaks(&self) -> Vec<f64> {
        let mut breaks: Vec<f64> = self
            .kinks
            .iter()
            .copied()
            .chain(self.controls.iter().flat_map(|s| [s.y_start_m, s.y_end_m]))
            .map(|y| (y - self.root_m) / (self.span_m - self.root_m))
            .filter(|f| *f > MIN_BREAK_DISTANCE && *f < 1.0 - MIN_BREAK_DISTANCE)
            .collect();
        breaks.sort_by(f64::total_cmp);
        breaks.dedup_by(|b, a| *b - *a < MIN_BREAK_DISTANCE);
        breaks
    }

    fn strips(&self, surface: usize, edge: impl Fn(f64) -> Edge) -> (Vec<Strip>, Vec<f64>) {
        span_stations(self.strips, self.both_ends, &self.breaks())
            .into_iter()
            .map(|[a, control, b]| {
                let y = self.station(0.5 * (a + b));
                let (a_edge, b_edge) = (edge(self.station(a)), edge(self.station(b)));
                let chord = 0.5 * (a_edge.chord_m + b_edge.chord_m);
                let hinge = self
                    .controls
                    .iter()
                    .find(|s| y > s.y_start_m && y < s.y_end_m)
                    .map(|s| s.hinge_fraction(y, chord));
                let strip = Strip {
                    a: a_edge,
                    b: b_edge,
                    normal: self.normal,
                    lift_slope_per_rad: 2.0 * PI * self.lift_slope_fraction_of_2pi,
                    rows: rows(hinge, self.rows),
                    control_span: (control - a) / (b - a),
                    surface,
                    body_section: self.section,
                };
                (strip, y)
            })
            .unzip()
    }
}

/// Stations of a planform table (y, value) pairs [m].
fn stations_of(pairs: &[f64]) -> impl Iterator<Item = f64> + '_ {
    pairs.chunks(2).map(|w| w[0])
}

fn lifting_surface(
    geometry: &SurfaceGeometry,
    surface: &LiftingSurface,
    (strips, rows): (usize, usize),
    number: usize,
    (section, root_m): (Option<usize>, f64),
) -> (Vec<Strip>, Vec<f64>) {
    let planform = &geometry.planform;
    let panel = Panel {
        root_m,
        span_m: geometry.half_span_m,
        section,
        kinks: stations_of(&planform.chord_pairs)
            .chain(stations_of(&planform.leading_edge_pairs))
            .collect(),
        controls: &surface.control_surfaces,
        normal: geometry.panel_normal(1.0),
        lift_slope_fraction_of_2pi: surface.lift_slope_fraction_of_2pi,
        strips,
        rows,
        both_ends: false,
    };
    panel.strips(number, |y| {
        let y = y.min(geometry.half_span_m);
        Edge {
            leading_edge: [
                geometry.global_x(y, 0.0),
                geometry.global_y(y),
                geometry.global_z(y),
            ],
            chord_m: geometry.chord_at(y).0,
        }
    })
}

/// The panels of the project; numbers outside the limits are an error of the
/// checks.
fn valid_panels(project: &Project) -> LatticePanels {
    let panels = project.aerodynamics.lattice.unwrap_or_default();
    if panels.valid() {
        panels
    } else {
        LatticePanels::default()
    }
}

impl AirplaneLattice {
    /// All surfaces `wanted` that the project has. None if none is left or
    /// the lattice is degenerate.
    pub fn new(
        project: &Project,
        derived: &Derived,
        mach: f64,
        wanted: impl Fn(Surface) -> bool,
    ) -> Option<AirplaneLattice> {
        let panels = valid_panels(project);
        AirplaneLattice::with_panels(project, derived, mach, wanted, panels)
    }

    /// [`Self::new`] as if the airplane had no fuselage.
    pub fn without_fuselage(
        project: &Project,
        derived: &Derived,
        mach: f64,
        wanted: impl Fn(Surface) -> bool,
    ) -> Option<AirplaneLattice> {
        let panels = valid_panels(project);
        AirplaneLattice::build(project, derived, mach, wanted, panels, None)
    }

    /// [`Self::new`] with other numbers of panels than the project.
    pub fn with_panels(
        project: &Project,
        derived: &Derived,
        mach: f64,
        wanted: impl Fn(Surface) -> bool,
        panels: LatticePanels,
    ) -> Option<AirplaneLattice> {
        let body = slender_body(project, derived);
        AirplaneLattice::build(project, derived, mach, wanted, panels, body)
    }

    fn build(
        project: &Project,
        derived: &Derived,
        mach: f64,
        wanted: impl Fn(Surface) -> bool,
        panels: LatticePanels,
        body: Option<SlenderBody>,
    ) -> Option<AirplaneLattice> {
        let components = &project.components;
        let rows = panels.chord_rows as usize;
        let mut strips = Vec::new();
        let mut parts = Vec::new();
        let surfaces = project.aerodynamics.slender_body.as_ref().map_or_else(
            || SlenderBodyInput::default().surfaces,
            |b| b.surfaces.clone(),
        );
        let at_body = |geometry: &SurfaceGeometry, surface: BodySurface| {
            let root = || {
                let body = body.as_ref()?;
                let section = surface_section(derived, surface);
                let mirrored = surfaces.contains(&surface).then_some(section);
                Some((mirrored, skin_station(body, geometry)?))
            };
            root().unwrap_or((None, 0.0))
        };
        let wing_root = at_body(&derived.wing, BodySurface::Wing);
        let mut add = |surface: Surface, root_m: f64, new: (Vec<Strip>, Vec<f64>)| {
            let start = strips.len();
            strips.extend(new.0);
            parts.push(Part {
                surface,
                strips: start..strips.len(),
                stations: new.1,
                root_m,
            });
        };
        if wanted(Surface::Wing) {
            add(
                Surface::Wing,
                wing_root.1,
                lifting_surface(
                    &derived.wing,
                    &components.wing,
                    (panels.wing_strips as usize, rows),
                    0,
                    wing_root,
                ),
            );
        }
        if let (Some(tail), Some(geometry), true) = (
            &components.horizontal_tail,
            &derived.horizontal_tail,
            wanted(Surface::Horizontal),
        ) {
            let root = at_body(geometry, BodySurface::HorizontalTail);
            let count = (panels.horizontal_strips as usize, rows);
            add(
                Surface::Horizontal,
                root.1,
                lifting_surface(geometry, tail, count, 1, root),
            );
        }
        if let (Some((fin, _)), Some(placement), true) = (
            components.wing_tip_fins(),
            &derived.vertical_tail,
            wanted(Surface::TipFin),
        ) {
            let (frame, up) = (placement.frame, placement.frame.span_direction());
            let panel = Panel {
                root_m: 0.0,
                span_m: fin.height_m,
                section: wing_root.0,
                kinks: Vec::new(),
                controls: &fin.control_surfaces,
                normal: frame.normal(),
                lift_slope_fraction_of_2pi: fin
                    .lift_slope_fraction_of_2pi
                    .unwrap_or(components.wing.lift_slope_fraction_of_2pi),
                strips: panels.tip_fin_strips as usize,
                rows,
                both_ends: true,
            };
            // the fin continues the sheet of the wing: the same surface, no
            // vortex core between them
            add(
                Surface::TipFin,
                0.0,
                panel.strips(0, |h| {
                    let (chord_m, x_le) = fin.chord_at(h);
                    let o = frame.origin_m;
                    Edge {
                        leading_edge: [o[0] + x_le, o[1] + h * up[1], o[2] + h * up[2]],
                        chord_m,
                    }
                }),
            );
        }
        if let (Some(fin), None, Some(placement), true) = (
            &components.vertical_tail,
            components.wing_tip_fins(),
            &derived.vertical_tail,
            wanted(Surface::Fin),
        ) {
            let (frame, up) = (placement.frame, placement.frame.span_direction());
            let panel = Panel {
                root_m: 0.0,
                span_m: fin.height_m,
                section: None,
                kinks: Vec::new(),
                controls: &fin.control_surfaces,
                normal: frame.normal(),
                lift_slope_fraction_of_2pi: fin
                    .lift_slope_fraction_of_2pi
                    .unwrap_or(components.wing.lift_slope_fraction_of_2pi),
                strips: panels.tip_fin_strips as usize,
                rows,
                both_ends: false,
            };
            add(
                Surface::Fin,
                0.0,
                panel.strips(FIN_SURFACE, |h| {
                    let (chord_m, x_le) = fin.chord_at(h);
                    let o = frame.origin_m;
                    Edge {
                        leading_edge: [o[0] + x_le, o[1] + h * up[1], o[2] + h * up[2]],
                        chord_m,
                    }
                }),
            );
        }
        Some(AirplaneLattice {
            lattice: lattice(strips, body, mach)?,
            parts,
        })
    }

    /// The strips of a surface.
    pub fn part(&self, surface: Surface) -> Option<&Part> {
        self.parts.iter().find(|p| p.surface == surface)
    }

    /// Box loads for 1 rad angle of attack of the whole airplane [m^2].
    pub fn incidence(&self) -> Vec<f64> {
        let angles = self.lattice.incidence();
        self.lattice.loads(&angles, Symmetry::Symmetric)
    }

    /// Box loads for 1 rad deflection of a control surface about its hinge
    /// line [m^2], symmetric or antisymmetric as the surface moves.
    pub fn deflection(&self, surface: Surface, control: &ControlSurface) -> Vec<f64> {
        let symmetry = match control.motion {
            // a rudder moves the flow sideways
            _ if surface == Surface::Fin => Symmetry::Antisymmetric,
            SurfaceMotion::Antisymmetric => Symmetry::Antisymmetric,
            SurfaceMotion::Symmetric => Symmetry::Symmetric,
        };
        self.deflection_in(surface, control, symmetry)
    }

    /// [`Self::deflection`] in the flow of the given symmetry.
    pub fn deflection_in(
        &self,
        surface: Surface,
        control: &ControlSurface,
        symmetry: Symmetry,
    ) -> Vec<f64> {
        let hinge = |strip: usize| {
            let part = self.part(surface)?;
            let y = *part.stations.get(strip.checked_sub(part.strips.start)?)?;
            let inside = y > control.y_start_m && y < control.y_end_m;
            inside.then(|| control.hinge_fraction(y, self.lattice.strips[strip].chord_m()))
        };
        let angles = self.lattice.angles(|strip, chord| match hinge(strip) {
            Some(hinge) if chord > hinge => 1.0,
            _ => 0.0,
        });
        self.lattice.loads(&angles, symmetry)
    }

    /// Load and centre of a part; None without the part or without load.
    pub fn load(&self, box_loads: &[f64], surface: Surface) -> Option<PartLoad> {
        let part = self.part(surface)?;
        let (mut load, mut x, mut y) = (0.0, 0.0, 0.0);
        for (l, b) in box_loads.iter().zip(&self.lattice.boxes) {
            if part.strips.contains(&b.strip) {
                load += l;
                x += l * self.lattice.strips[b.strip].point(b.bound_fraction)[0];
                y += l * part.stations[b.strip - part.strips.start];
            }
        }
        (load != 0.0).then(|| PartLoad {
            load_m2: load,
            center_x_m: x / load,
            center_station_m: y / load,
        })
    }

    /// Lift of both halves per dynamic pressure [m^2] and its global x [m]
    /// of the surfaces `wanted`, without that of the fuselage; None without
    /// lift.
    pub fn lift(&self, box_loads: &[f64], wanted: impl Fn(Surface) -> bool) -> Option<(f64, f64)> {
        let (mut lift, mut moment) = (0.0, 0.0);
        for part in self.parts.iter().filter(|p| wanted(p.surface)) {
            for (l, b) in box_loads.iter().zip(&self.lattice.boxes) {
                if part.strips.contains(&b.strip) {
                    let strip = &self.lattice.strips[b.strip];
                    let vertical = 2.0 * l * strip.normal[2];
                    lift += vertical;
                    moment += vertical * strip.point(b.bound_fraction)[0];
                }
            }
        }
        (lift != 0.0).then(|| (lift, moment / lift))
    }

    /// Lift of surfaces and fuselage per dynamic pressure [m^2] and its global
    /// x [m], with the free moment of the fuselage. None without lift.
    pub fn whole_lift(&self, loads: &[f64]) -> Option<(f64, f64)> {
        let (lift, x) = self.lift(loads, |_| true)?;
        let (on_body, moment) = self.lattice.body_load(loads);
        let whole = lift + on_body;
        (whole != 0.0).then(|| (whole, (lift * x - moment) / whole))
    }

    /// Centre of the load of every strip of a part [chord fraction].
    pub fn strip_centers(&self, box_loads: &[f64], surface: Surface) -> Vec<(f64, f64)> {
        let Some(part) = self.part(surface) else {
            return Vec::new();
        };
        let loads = self.lattice.strip_loads(box_loads);
        let moments = self.lattice.strip_moments(box_loads, 0.0);
        part.strips
            .clone()
            .zip(&part.stations)
            .map(|(k, &y)| (y, -moments[k] / loads[k] / self.lattice.strips[k].chord_m()))
            .collect()
    }
}

/// Aerodynamic coefficients of an airplane from its lattices. The lift of a
/// surface contains what it leaves on the fuselage. Slopes refer to the area
/// of their own surface.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AirplaneCoefficients {
    /// Wing with the fins on its tips, dC_L/dalpha [1/rad].
    pub wing_lift_slope_per_rad: f64,
    /// Aerodynamic centre of this wing without the fuselage, global x [m].
    pub wing_aerodynamic_center_x_m: f64,
    /// Way of the aerodynamic centre by the fuselage [m], forward positive;
    /// None without a fuselage in the lattice.
    pub fuselage_shift_m: Option<f64>,
    /// The rest for airplanes with a horizontal surface.
    pub horizontal: Option<HorizontalCoefficients>,
    /// Point of action of the added lift of the whole airplane, global x [m].
    pub neutral_point_x_m: f64,
    /// Lift of wing and tip fins alone / lift of the whole airplane [-].
    pub wing_lift_share: f64,
}

/// Coefficients of a tail, canard or V-tail.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HorizontalCoefficients {
    /// Surface without the wing, lift (not panel load) per angle of attack
    /// [1/rad].
    pub lift_slope_per_rad: f64,
    /// Lift in the presence of the wing / alone: 1 - d eps/d alpha, at a
    /// canard 1 + d eps_u/d alpha.
    pub wash_factor: f64,
}

/// Lift of the wing with the fins on its tips and of what it leaves on the
/// fuselage [m^2], its place without the fuselage and the way of the place by
/// the fuselage [m].
fn wing_lift(project: &Project, derived: &Derived, mach: f64) -> Option<(f64, f64, Option<f64>)> {
    let wanted = |s| s != Surface::Horizontal && s != Surface::Fin;
    let alone = AirplaneLattice::without_fuselage(project, derived, mach, wanted)?;
    let (lift, x) = alone.lift(&alone.incidence(), |_| true)?;
    let wing = AirplaneLattice::new(project, derived, mach, wanted)?;
    if wing.lattice.body().is_none() {
        return Some((lift, x, None));
    }
    let (lift, with_fuselage) = wing.whole_lift(&wing.incidence())?;
    Some((lift, x, Some(x - with_fuselage)))
}

/// Forward shift of the aerodynamic centre of the wing by the fuselage in the
/// lattice [m]; None without it.
pub fn fuselage_shift_m(project: &Project, derived: &Derived) -> Option<f64> {
    wing_lift(project, derived, 0.0)?.2
}

impl AirplaneCoefficients {
    /// None for a degenerate lattice.
    pub fn new(project: &Project, derived: &Derived, mach: f64) -> Option<AirplaneCoefficients> {
        let (wing_lift, wing_x, shift) = wing_lift(project, derived, mach)?;
        let mut neutral_point_x_m = wing_x - shift.unwrap_or(0.0);
        let mut horizontal = None;
        let mut wing_lift_share = 1.0;
        if let Some(geometry) = &derived.horizontal_tail {
            let is_horizontal = |s| s == Surface::Horizontal;
            let alone = AirplaneLattice::new(project, derived, mach, is_horizontal)?;
            let loads = alone.incidence();
            let (own, _) = alone.lift(&loads, |_| true)?;
            let (with_body, _) = alone.whole_lift(&loads)?;
            let airplane = AirplaneLattice::new(project, derived, mach, |s| s != Surface::Fin)?;
            let loads = airplane.incidence();
            let (total, x) = airplane.whole_lift(&loads)?;
            neutral_point_x_m = x;
            wing_lift_share = wing_lift / total;
            horizontal = Some(HorizontalCoefficients {
                lift_slope_per_rad: with_body / geometry.area_m2,
                wash_factor: airplane.lift(&loads, is_horizontal)?.0 / own,
            });
        }
        Some(AirplaneCoefficients {
            wing_lift_slope_per_rad: wing_lift / derived.wing.area_m2,
            wing_aerodynamic_center_x_m: wing_x,
            fuselage_shift_m: shift,
            horizontal,
            neutral_point_x_m,
            wing_lift_share,
        })
    }
}

/// Place of the lift by angle of attack on the surface against that in the
/// deck: along the chord, where the deck has one line (torsion), and along
/// the span by the fuselage, which the deck does not know.
#[derive(Clone, Debug)]
pub struct LiftPlacement {
    /// Span station [m] and moment of the strip about the deck's line, nose
    /// up positive, per lift of the half [m].
    moments: Vec<(f64, f64)>,
    /// Span station [m] and load per lift of the half [-]: with less without
    /// the fuselage, sum zero. Empty without a fuselage.
    forces: Vec<(f64, f64)>,
}

impl LiftPlacement {
    /// Of the wing (with the fins on its tips) or the horizontal surface,
    /// each without the other one. None without the surface.
    pub fn new(project: &Project, derived: &Derived, surface: Surface) -> Option<LiftPlacement> {
        let geometry = match surface {
            Surface::Wing => &derived.wing,
            Surface::Horizontal => derived.horizontal_tail.as_ref()?,
            Surface::TipFin | Surface::Fin => return None,
        };
        let of_horizontal = surface == Surface::Horizontal;
        let wanted = |s| s != Surface::Fin && (s == Surface::Horizontal) == of_horizontal;
        let airplane = AirplaneLattice::new(project, derived, 0.0, wanted)?;
        let boxes = airplane.incidence();
        let strips = airplane.lattice.strip_loads(&boxes);
        let part = airplane.part(surface)?;
        // force of the half on the fuselage, in the deck on the part of the
        // surface inside; its torsion stays in the fuselage
        let on_body = 0.5 * airplane.lattice.body_load(&boxes).0;
        let inside: Vec<f64> = (0..CARRY_OVER_STATIONS)
            .map(|k| (k as f64 + 0.5) / CARRY_OVER_STATIONS as f64 * part.root_m)
            .collect();
        let total = on_body + strips[part.strips.clone()].iter().sum::<f64>();
        let line = geometry.neutral_point_chord_fraction;
        let mut moments: Vec<(f64, f64)> = Vec::new();
        let mut forces: Vec<(f64, f64)> = Vec::new();
        if on_body != 0.0 {
            let share = on_body / total / inside.len() as f64;
            for &y in &inside {
                forces.push((y, share));
            }
        }
        let centers = airplane.strip_centers(&boxes, surface);
        for ((y, center), load) in centers.into_iter().zip(&strips[part.strips.clone()]) {
            let arm = (line - center) * geometry.chord_at(y).0;
            moments.push((y, load / total * arm));
            forces.push((y, load / total));
        }
        if airplane.lattice.body().is_none() {
            forces.clear();
        } else {
            let alone = AirplaneLattice::without_fuselage(project, derived, 0.0, wanted)?;
            let loads = alone.lattice.strip_loads(&alone.incidence());
            let part = alone.part(surface)?;
            let total: f64 = loads[part.strips.clone()].iter().sum();
            forces.extend(
                part.stations
                    .iter()
                    .zip(&loads[part.strips.clone()])
                    .map(|(&y, load)| (y, -load / total)),
            );
        }
        Some(LiftPlacement { moments, forces })
    }

    /// Moment of the whole half per lift [m], nose up positive.
    pub fn mean_arm_m(&self) -> f64 {
        self.moments.iter().map(|m| m.1).sum()
    }

    /// Way of the span station of the lift by the fuselage [m], outboard
    /// positive.
    pub fn span_shift_m(&self) -> f64 {
        self.forces.iter().map(|(y, f)| y * f).sum()
    }

    /// Change of the load along the span for the lift `lift_n` of the half
    /// [N]: stations [m] and forces without a resultant.
    pub fn fuselage_loads(&self, lift_n: f64) -> (Vec<f64>, Vec<f64>) {
        self.forces.iter().map(|(y, f)| (*y, f * lift_n)).unzip()
    }

    /// Moments without a force for the lift `lift_n` of the half, one per
    /// interval of the deck stations `grid`, at its middle.
    pub fn point_loads(&self, lift_n: f64, grid: &[f64]) -> Vec<DeckPointLoad> {
        let mut out: Vec<DeckPointLoad> = grid
            .windows(2)
            .filter_map(|w| {
                let last = w[1] == grid[grid.len() - 1];
                let moment: f64 = self
                    .moments
                    .iter()
                    .filter(|(y, _)| *y >= w[0] && (*y < w[1] || last))
                    .map(|(_, m)| m * lift_n)
                    .sum();
                let moment = round_decimals(moment, POINT_MOMENT_DECIMALS);
                (moment != 0.0).then(|| DeckPointLoad {
                    y_m: round_decimals(0.5 * (w[0] + w[1]), LENGTH_DECIMALS),
                    force_n: 0.0,
                    // the card wants a place before the moment
                    x_m: Some(0.0),
                    torsion_moment_n_m: moment,
                    bending_moment_n_m: 0.0,
                    source: String::new(),
                })
            })
            .collect();
        if let Some(first) = out.first_mut() {
            first.source = "PKTL: place of the lift along the chord (torsion only)".into();
        }
        out
    }
}
