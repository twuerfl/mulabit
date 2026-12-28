//! The stick model itself: stations of the computed cross sections, beams of
//! the lifting surfaces, the fin and the fuselage, control surfaces on
//! hinges, point masses, junctions and the distributed fuselage mass
//! (docs/MODES.md).

use super::*;
use crate::consts::CM_PER_M;
use crate::modal::{
    self, BeamElement, BeamSection, HingeLink, HingeTranslation, PointMass, RigidLink,
    RotationalSpring, FIRST_ROTATION_DOF,
};
use crate::output::json::{PointCm, SectionOut, SectionRun};
use crate::project::build::ComponentKind;
use crate::project::carry_through::FittingPoint;
use crate::project::control::{self, supports::Supports, ParentFrame};
use crate::project::derive::{Derived, SurfaceGeometry, VerticalTailGeometry};
use crate::project::fuel::TankFuel;
use crate::project::masses::StructureRange;

/// Longest beam element [m]: the section stations are subdivided so that
/// no element is longer. 0.25 m gives 15 to 30 elements per wing half of
/// a light aircraft — the first ten modes converge to well below 1 %
/// (cubic elements); shorter elements only cost time. Chosen for MULABIT.
pub const MAX_ELEMENT_LENGTH_M: f64 = 0.25;

/// Breaks of the node grid closer than this merge into one node [m]: an
/// element of a few millimetres between 0.25 m elements makes the
/// stiffness matrix so ill-conditioned that the dense solver returns
/// mixed mode shapes (e.g. a section station 5 mm from the wing-root
/// junction). The junctions ride on the nearest node, so the merged break
/// costs nothing. Chosen for MULABIT: a tenth of the longest element.
pub const MIN_BREAK_DISTANCE_M: f64 = 0.025;

/// Torsional radius of gyration of the fuselage shell relative to the half
/// width/height [-]: a thin elliptic shell with the half axes a, b has
/// I_x = m (a^2 + b^2)/2 per length, i.e. r^2 = (a^2 + b^2)/2. Thin-shell
/// formula; used as the torsional inertia of the distributed fuselage
/// mass.
const FUSELAGE_GYRATION_FACTOR: f64 = 0.5;

/// Centre-of-gravity deviation of the model from the mass case above which
/// a note is written [m]. Chosen: 1 cm, the resolution of CG data.
const CG_DEVIATION_NOTE_M: f64 = 0.01;

/// Static moment of a control surface about its hinge line below which it
/// counts as statically balanced [kg m]. Chosen: 1e-4 kg m (1 g at 10 cm),
/// the resolution of the mass input; only the label uses it.
const STATIC_BALANCE_TOLERANCE_KG_M: f64 = 1e-4;

/// Section data of one station along a component beam (SI).
#[derive(Clone, Copy, Debug)]
struct Station {
    /// Span y [m] (lifting surface) or x [m] (fuselage).
    coordinate_m: f64,
    /// Elastic axis: chord fraction and height above the chord [m]
    /// (lifting surface); fuselage: height of the neutral axis above the
    /// fuselage axis [m] (chord fraction unused).
    axis_chord_fraction: f64,
    axis_height_m: f64,
    /// Stiffness and mass per length; EI_12 still in the section axes
    /// (x aft, y up), turned into the element axes by [`local_product`].
    section: BeamSection,
    /// Mass centre relative to the elastic axis: aft (global x) and up [m].
    mass_aft_m: f64,
    mass_up_m: f64,
    /// Index of the deck run of the section.
    deck: usize,
}

fn lerp(a: f64, b: f64, t: f64) -> f64 {
    a + (b - a) * t
}

/// Station data at a coordinate: linear between the stations, constant
/// outside.
fn station_at(stations: &[Station], s: f64) -> Station {
    let first = stations[0];
    let last = stations[stations.len() - 1];
    if s <= first.coordinate_m {
        return Station {
            coordinate_m: s,
            ..first
        };
    }
    if s >= last.coordinate_m {
        return Station {
            coordinate_m: s,
            ..last
        };
    }
    let i = stations
        .windows(2)
        .position(|w| s <= w[1].coordinate_m)
        .unwrap_or(stations.len() - 2);
    let (a, b) = (stations[i], stations[i + 1]);
    let span = b.coordinate_m - a.coordinate_m;
    let t = if span > 0.0 {
        (s - a.coordinate_m) / span
    } else {
        0.0
    };
    Station {
        coordinate_m: s,
        axis_chord_fraction: lerp(a.axis_chord_fraction, b.axis_chord_fraction, t),
        axis_height_m: lerp(a.axis_height_m, b.axis_height_m, t),
        section: BeamSection::lerp(&a.section, &b.section, t),
        mass_aft_m: lerp(a.mass_aft_m, b.mass_aft_m, t),
        mass_up_m: lerp(a.mass_up_m, b.mass_up_m, t),
        deck: a.deck,
    }
}

/// Origin of the station data at a coordinate (see [`station_at`]):
/// computed section, interpolated between two, or the end section
/// continued.
fn section_source(stations: &[Station], s: f64, deck_names: &[String]) -> SectionSource {
    let deck_of = |list: &[&Station]| -> Vec<String> {
        let mut decks: Vec<String> = Vec::new();
        for station in list {
            let name = deck_names.get(station.deck).cloned().unwrap_or_default();
            if !decks.contains(&name) {
                decks.push(name);
            }
        }
        decks
    };
    if let Some(station) = stations
        .iter()
        .find(|st| (st.coordinate_m - s).abs() < MIRROR_TOLERANCE_M)
    {
        return SectionSource {
            kind: SectionSourceKind::Computed,
            decks: deck_of(&[station]),
            sections_m: vec![station.coordinate_m],
        };
    }
    let first = &stations[0];
    let last = &stations[stations.len() - 1];
    let end = if s < first.coordinate_m {
        Some(first)
    } else if s > last.coordinate_m {
        Some(last)
    } else {
        None
    };
    if let Some(end) = end {
        return SectionSource {
            kind: SectionSourceKind::Extrapolated,
            decks: deck_of(&[end]),
            sections_m: vec![end.coordinate_m],
        };
    }
    let i = stations
        .windows(2)
        .position(|w| s <= w[1].coordinate_m)
        .unwrap_or(stations.len() - 2);
    let (a, b) = (&stations[i], &stations[i + 1]);
    SectionSource {
        kind: SectionSourceKind::Interpolated,
        decks: deck_of(&[a, b]),
        sections_m: vec![a.coordinate_m, b.coordinate_m],
    }
}

/// Node coordinates from `start` to `end` through all `breaks`, no
/// interval longer than [`MAX_ELEMENT_LENGTH_M`].
pub(in crate::project) fn grid(start: f64, end: f64, breaks: &[f64]) -> Vec<f64> {
    let mut points: Vec<f64> = breaks
        .iter()
        .copied()
        .filter(|&b| b > start && b < end)
        .collect();
    points.push(start);
    points.push(end);
    points.sort_by(f64::total_cmp);
    // merge close breaks; the ends stay
    let mut merged: Vec<f64> = Vec::with_capacity(points.len());
    for &p in &points {
        match merged.last() {
            Some(&last) if p - last < MIN_BREAK_DISTANCE_M => {
                if p == end {
                    if merged.len() > 1 {
                        *merged.last_mut().expect("non-empty") = p;
                    } else if p > last {
                        merged.push(p);
                    }
                }
            }
            _ => merged.push(p),
        }
    }
    let points = merged;
    let mut out = vec![points[0]];
    for w in points.windows(2) {
        let pieces = ((w[1] - w[0]) / MAX_ELEMENT_LENGTH_M).ceil().max(1.0) as usize;
        for k in 1..=pieces {
            out.push(w[0] + (w[1] - w[0]) * k as f64 / pieces as f64);
        }
    }
    out
}

/// Stiffness of a computed section (SI), without mass. EI_12 is the
/// product SUM EA (x-xs)(y-ys) in the section axes (x aft, y up), turned
/// into the local element axes by [`local_product`]; the transverse shear
/// stiffness w is the section's vertical, v its horizontal one (None where
/// not evaluable: rigid in shear there).
pub(in crate::project) fn section_stiffness(section: &SectionOut) -> Option<(BeamSection, f64)> {
    let s = section.solution.as_ref()?;
    let cm2_per_m2 = CM_PER_M * CM_PER_M;
    let positive = |v: Option<f64>| v.filter(|v| v.is_finite() && *v > 0.0);
    let stiffness = BeamSection {
        ea_n: s.axial_stiffness_n,
        // window row: lower shell and roof coupled by the posts
        ei_w_n_m2: s
            .window_bay
            .as_ref()
            .map_or(s.bending_stiffness_chord_axis_n_cm2 / cm2_per_m2, |w| {
                w.effective_bending_stiffness_n_m2
            }),
        ei_v_n_m2: s.bending_stiffness_vertical_axis_n_cm2 / cm2_per_m2,
        ei_12_n_m2: s.bending_stiffness_product_n_cm2 / cm2_per_m2,
        gj_n_m2: s.torsional_stiffness_n_cm2 / cm2_per_m2,
        shear_stiffness_w_n: positive(s.shear_stiffness_vertical_n),
        shear_stiffness_v_n: positive(s.shear_stiffness_horizontal_n),
        ..Default::default()
    };
    let valid = [
        stiffness.ea_n,
        stiffness.ei_w_n_m2,
        stiffness.ei_v_n_m2,
        stiffness.gj_n_m2,
    ]
    .iter()
    .all(|v| v.is_finite() && *v > 0.0)
        && stiffness.ei_12_n_m2.is_finite()
        && stiffness.bending_is_positive_definite();
    valid.then_some((stiffness, s.mass_kg_per_m))
}

/// Chord direction (section x axis, aft) of every surface and fuselage
/// section, global.
const SECTION_AFT: [f64; 3] = [1.0, 0.0, 0.0];

/// Reference direction of the section height (section y axis) of wing and
/// fuselage, global z.
const GLOBAL_UP: [f64; 3] = [0.0, 0.0, 1.0];

/// EI_12 [N m^2] in the local element axes from the product
/// `section_product` in the section axes x (`aft`, global) and y (`up`,
/// global): the section axes map onto the nearest local axes +-e_y,
/// +-e_z, as EI_w (about the chord) and EI_v do; the small turn of the
/// streamwise section against the element (dihedral, sweep) is neglected
/// for all three alike.
fn local_product(section_product: f64, axes: &[[f64; 3]; 3], aft: [f64; 3], up: [f64; 3]) -> f64 {
    let sign = modal::beam::dot(aft, axes[1]).signum() * modal::beam::dot(up, axes[2]).signum();
    sign * section_product
}

/// Note on the sections without transverse shear stiffness (rigid in shear
/// there, Euler-Bernoulli); None if all have it.
fn shear_note(label: &str, stations: &[Station]) -> Option<String> {
    let missing = stations
        .iter()
        .filter(|s| {
            s.section.shear_stiffness_w_n.is_none() || s.section.shear_stiffness_v_n.is_none()
        })
        .count();
    (missing > 0).then(|| {
        format!(
            "{label}: {missing} von {} Querschnitt(en) ohne Schubsteifigkeit k G A, dort schubstarr (Euler-Bernoulli)",
            stations.len()
        )
    })
}

/// Twelfth: polar inertia of a thin straight segment about its middle,
/// m L^2/12.
const SEGMENT_INERTIA_DIVISOR: f64 = 12.0;

/// Exterior finish of a section (non-structural, `mass_breakdown.finish`)
/// on the closed profile contour `outline` [cm]: mass per length [kg/m],
/// centre x, y [m] in section coordinates and polar inertia about that
/// centre per length [kg m]. None without finish or contour.
fn finish_on_outline(outline: &[PointCm], areal_kg_per_m2: f64) -> Option<(f64, f64, f64, f64)> {
    let n = outline.len();
    if areal_kg_per_m2 <= 0.0 || n < 3 {
        return None;
    }
    let point = |i: usize| {
        let p = outline[i % n];
        [p.x_cm / CM_PER_M, p.y_cm / CM_PER_M]
    };
    // straight segments of the closed contour: (length, middle)
    let segments: Vec<(f64, [f64; 2])> = (0..n)
        .map(|i| {
            let (a, b) = (point(i), point(i + 1));
            (
                (b[0] - a[0]).hypot(b[1] - a[1]),
                [0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])],
            )
        })
        .collect();
    let length: f64 = segments.iter().map(|s| s.0).sum();
    if length <= 0.0 {
        return None;
    }
    let centre = [0, 1].map(|d| segments.iter().map(|s| s.0 * s.1[d]).sum::<f64>() / length);
    let polar: f64 = segments
        .iter()
        .map(|(l, m)| {
            l * ((m[0] - centre[0]).powi(2)
                + (m[1] - centre[1]).powi(2)
                + l * l / SEGMENT_INERTIA_DIVISOR)
        })
        .sum();
    Some((
        areal_kg_per_m2 * length,
        centre[0],
        centre[1],
        areal_kg_per_m2 * polar,
    ))
}

/// The surface stations from a wing-type deck output: elastic axis at the
/// shear centre (fallback: the project's shear-centre line), structural
/// mass shape, mass centre, gyration. `finish_kg_per_m2`: the areal mass
/// of the exterior finish on this surface (part of the mass shape: shells
/// and webs of the section plus the finish on its contour).
fn surface_stations(
    run: &DeckRun,
    deck: usize,
    geometry: &SurfaceGeometry,
    finish_kg_per_m2: f64,
    notes: &mut Vec<String>,
) -> Vec<Station> {
    let mut stations = Vec::new();
    let mut fallback = 0;
    for section in &run.output.sections {
        if !matches!(section.run, SectionRun::Wing) {
            continue;
        }
        let Some((stiffness, mass_shape)) = section_stiffness(section) else {
            continue;
        };
        let s = section
            .solution
            .as_ref()
            .expect("checked by section_stiffness");
        let chord = section.chord_m;
        if chord <= 0.0 || section.x_factor <= 0.0 {
            continue;
        }
        let (axis_x_m, axis_z_m) = match (s.shear_centre_x_cm, s.shear_centre_y_cm) {
            (Some(x), Some(z)) => (x / CM_PER_M, z / CM_PER_M),
            _ => {
                fallback += 1;
                // in the section plane like the computed ones
                let offset = geometry.shear_center_offset_at(section.position_m);
                (offset * section.x_factor, 0.0)
            }
        };
        // a massless section has no mass centre: it carries no mass, so
        // the offsets do not matter (0 = on the axis)
        let r_g = s.radius_of_gyration_cm.unwrap_or(0.0) / CM_PER_M;
        let structure = (
            mass_shape.max(0.0),
            s.mass_centre_x_cm.map_or(0.0, |x| x / CM_PER_M - axis_x_m),
            s.mass_centre_y_cm.map_or(0.0, |y| y / CM_PER_M - axis_z_m),
            mass_shape.max(0.0) * r_g * r_g,
        );
        // the finish adds mass only: the stiffness is the deck's
        let (mass, aft, up, inertia) = match finish_on_outline(&s.outline, finish_kg_per_m2) {
            Some((m, x, y, polar)) => combine(&[structure, (m, x - axis_x_m, y - axis_z_m, polar)]),
            None => structure,
        };
        stations.push(Station {
            coordinate_m: section.position_m,
            // the section lies normal to the beam axis: its x is the
            // streamwise one times the x_factor
            axis_chord_fraction: axis_x_m / (section.x_factor * chord),
            axis_height_m: axis_z_m,
            section: BeamSection {
                mass_kg_per_m: mass,
                torsional_inertia_kg_m: inertia,
                ..stiffness
            },
            mass_aft_m: aft,
            mass_up_m: up,
            deck,
        });
    }
    stations.sort_by(|a, b| a.coordinate_m.total_cmp(&b.coordinate_m));
    stations.dedup_by(|a, b| (a.coordinate_m - b.coordinate_m).abs() < MIRROR_TOLERANCE_M);
    if fallback > 0 {
        notes.push(format!(
            "{}: {fallback} Station(en) ohne Schubmittelpunkt, elastische Achse auf der Schubmittelpunktslinie der Eingabe",
            run.deck.deck_name
        ));
    }
    notes.extend(shear_note(&run.deck.deck_name, &stations));
    stations
}

/// Mass parts at a station: (mass per length, aft, up, inertia per length
/// about the own mass centre); combined into one mass with centre and
/// inertia about it (parallel axes).
fn combine(parts: &[(f64, f64, f64, f64)]) -> (f64, f64, f64, f64) {
    let mass: f64 = parts.iter().map(|p| p.0).sum();
    if mass <= 0.0 {
        return (0.0, 0.0, 0.0, 0.0);
    }
    let aft = parts.iter().map(|p| p.0 * p.1).sum::<f64>() / mass;
    let up = parts.iter().map(|p| p.0 * p.2).sum::<f64>() / mass;
    let inertia = parts
        .iter()
        .map(|p| p.3 + p.0 * ((p.1 - aft).powi(2) + (p.2 - up).powi(2)))
        .sum();
    (mass, aft, up, inertia)
}

/// Built beam of one lifting-surface half: node indices from root to tip.
struct SurfaceBeam {
    nodes: Vec<usize>,
}

/// Generator state.
#[derive(Default)]
struct Generator {
    model: Model,
    components: Vec<StickComponent>,
    /// Station and section origin of every node.
    node_info: Vec<(f64, Option<SectionSource>)>,
    /// Deck names of the runs (index = `Station::deck`).
    deck_names: Vec<String>,
    masses: Vec<StickMass>,
    notes: Vec<String>,
    /// Control-surface model of this build.
    surface_model: ControlSurfaceModel,
    /// Nodes of the parent beams at the supports of the surfaces.
    nodes_at_supports: bool,
    /// Half model with symmetric conditions (hinges on the plane locked).
    symmetric_half: bool,
    /// Half model with antisymmetric conditions (slides on the plane
    /// locked).
    antisymmetric_half: bool,
    control_surfaces: Vec<StickControlSurface>,
    hinges: Vec<StickHinge>,
    springs: Vec<StickSpring>,
    fittings: Vec<StickFitting>,
}

/// A control surface to be placed: its parent, index, geometry and the
/// parent's beam.
struct SurfacePlacement<'a> {
    parent: ParentComponent,
    index: usize,
    surface: &'a ControlSurface,
    frame: ParentFrame<'a>,
    /// +1 right (vertical tail: the plane), -1 left.
    side: f64,
    /// Nodes of the parent beam (masters of the hinges).
    parent_nodes: &'a [usize],
    /// Section stations of the parent (stiffness fallback of a surface
    /// without own sections).
    parent_stations: &'a [Station],
    /// 1/2 for a surface in the plane of symmetry of a half model.
    factor: f64,
    /// Up vector of the surface beam (as its parent's).
    up: [f64; 3],
}

impl SurfacePlacement<'_> {
    /// Global point at a station and chord fraction of the parent (chord
    /// plane), mirrored to the side.
    fn point(&self, y: f64, chord_fraction: f64) -> [f64; 3] {
        let mut p = self.frame.global_point(y, chord_fraction);
        p[1] *= self.side;
        p
    }
}

/// Can a control surface be modelled hinged (supports and a mass)?
fn hingeable(surface: &ControlSurface) -> bool {
    surface.mass.is_some_and(|m| m.mass_kg > 0.0) && Supports::of(surface).is_some()
}

/// Support and actuator stations of the control surfaces of a parent:
/// breaks of the parent grid, so that every support has its parent node.
/// None when they are not `wanted` (rigid control surfaces).
fn support_breaks(surfaces: &[ControlSurface], wanted: bool) -> Vec<f64> {
    surfaces
        .iter()
        .filter(|s| wanted && hingeable(s))
        .flat_map(|s| {
            let supports = Supports::of(s).map(|s| s.stations()).unwrap_or_default();
            let actuator = control::actuator_station(s);
            supports.into_iter().chain(actuator)
        })
        .collect()
}

/// Gauss integral over one element of a linear quantity product:
/// INT_0^1 f(t) dt with the 4-point rule (exact to degree 7).
fn gauss(f: impl Fn(f64) -> f64) -> f64 {
    modal::beam::GAUSS_POINTS_4
        .iter()
        .map(|&(xi, w)| w * f(xi))
        .sum()
}

/// Component of `v` normal to the unit vector `axis`.
fn normal_part(v: [f64; 3], axis: [f64; 3]) -> [f64; 3] {
    let along = modal::beam::dot(v, axis);
    std::array::from_fn(|i| v[i] - along * axis[i])
}

/// Suffix of the point-mass name of a mass balance (after the surface's
/// label; the GUI translates it).
pub const MASS_BALANCE_SUFFIX: &str = "Massenausgleich";

/// Static balance from the static moment [kg m].
fn static_balance(moment_kg_m: f64) -> StaticBalance {
    if moment_kg_m > STATIC_BALANCE_TOLERANCE_KG_M {
        StaticBalance::Underbalanced
    } else if moment_kg_m < -STATIC_BALANCE_TOLERANCE_KG_M {
        StaticBalance::Overbalanced
    } else {
        StaticBalance::Balanced
    }
}

impl Generator {
    fn add_node(
        &mut self,
        position: [f64; 3],
        component: StickComponent,
        station_m: f64,
        source: Option<SectionSource>,
    ) -> usize {
        self.components.push(component);
        self.node_info.push((station_m, source));
        self.model.add_node(position, component.index())
    }

    /// The node of `candidates` nearest to `x` along the fuselage.
    fn nearest_node_in_x(&self, x: f64, candidates: &[usize]) -> usize {
        let distance = |node: usize| (self.model.nodes[node].position_m[0] - x).abs();
        *candidates
            .iter()
            .min_by(|&&a, &&b| distance(a).total_cmp(&distance(b)))
            .expect("fuselage nodes")
    }

    /// Point mass at the nearest node of `candidates` (global position).
    fn add_point_mass(&mut self, name: &str, mass: f64, at: [f64; 3], candidates: &[usize]) {
        self.add_point_mass_with_inertia(name, mass, at, [[0.0; 3]; 3], candidates);
    }

    /// Point mass with an inertia tensor about its own centre of gravity
    /// (global axes) at the nearest node of `candidates`.
    fn add_point_mass_with_inertia(
        &mut self,
        name: &str,
        mass: f64,
        at: [f64; 3],
        inertia: [[f64; 3]; 3],
        candidates: &[usize],
    ) {
        if mass <= 0.0 || candidates.is_empty() {
            return;
        }
        let node = *candidates
            .iter()
            .min_by(|&&a, &&b| {
                let d = |n: usize| {
                    let p = self.model.nodes[n].position_m;
                    modal::beam::dot(modal::beam::sub(at, p), modal::beam::sub(at, p))
                };
                d(a).total_cmp(&d(b))
            })
            .expect("candidates not empty");
        let offset = modal::beam::sub(at, self.model.nodes[node].position_m);
        self.model.point_masses.push(PointMass {
            node,
            name: name.into(),
            mass_kg: mass,
            offset_m: offset,
            inertia_kg_m2: inertia,
        });
        self.masses.push(StickMass {
            name: name.into(),
            mass_kg: mass,
            node,
            position_m: at,
            offset_m: offset,
            inertia_kg_m2: inertia,
        });
    }

    /// Beam of a lifting surface (one half, side = +1 right, -1 left).
    /// `distributed_kg` is the structural mass of both halves; `fuel` the
    /// fuel of the tanks in one half and `tank_ends` the span stations at
    /// which any tank starts or ends (wing only).
    #[allow(clippy::too_many_arguments)]
    fn surface_beam(
        &mut self,
        component: StickComponent,
        geometry: &SurfaceGeometry,
        stations: &[Station],
        distributed_kg: f64,
        fuel: &[TankFuel],
        tank_ends: &[f64],
        side: f64,
        root_node: Option<usize>,
        extra_breaks: &[f64],
        carry_through_y: Option<f64>,
    ) -> SurfaceBeam {
        // Tail, canard, V-tail: beam axis, section axes and mass offsets in
        // the plane of the panel. The wing keeps its nodes at the projected
        // span stations with the global z axis as reference (joined to the
        // carry-through box at y = const): its small dihedral turns the
        // section axes only by dihedral times sweep.
        let in_panel = component == StickComponent::HorizontalTail;
        let up = if in_panel {
            geometry.panel_normal(side)
        } else {
            GLOBAL_UP
        };
        // the tank ends are nodes (the same mesh in every mass case), so
        // that the fuel, which starts and ends with a jump, is integrated
        // exactly; the hinges of hinged control surfaces too; the fuselage
        // side (end of the carry-through box) too
        let mut breaks: Vec<f64> = stations.iter().map(|s| s.coordinate_m).collect();
        breaks.extend_from_slice(tank_ends);
        breaks.extend_from_slice(extra_breaks);
        breaks.extend(carry_through_y);
        let ys = grid(0.0, geometry.half_span_m, &breaks);
        // the carry-through box between the fuselage sides: the root
        // section on its elements
        let in_box = |mid: f64| carry_through_y.is_some_and(|y| mid < y);
        // structural mass scale: INT shape dy over one half = distributed/2
        let shape_integral: f64 = ys
            .windows(2)
            .map(|w| {
                let mass = |y: f64| {
                    let at = if in_box(0.5 * (w[0] + w[1])) { 0.0 } else { y };
                    station_at(stations, at).section.mass_kg_per_m
                };
                0.5 * (mass(w[0]) + mass(w[1])) * (w[1] - w[0])
            })
            .sum();
        let scale = if shape_integral > 0.0 {
            0.5 * distributed_kg / shape_integral
        } else {
            0.0
        };
        // mass centre from aft (global x) and height in the section
        let offset_of = |aft: f64, height: f64| [aft, height * up[1], height * up[2]];
        let mut nodes = Vec::with_capacity(ys.len());
        // per node: the section with the fuel of the element inboard and of
        // the element outboard of it
        const INBOARD: usize = 0;
        const OUTBOARD: usize = 1;
        let mut node_stations = Vec::with_capacity(ys.len());
        for (k, &y) in ys.iter().enumerate() {
            let st = station_at(stations, y);
            let (chord, _) = geometry.chord_at(y);
            let point = if in_panel {
                // both halves meet on y = 0 and mirror exactly
                let p = geometry.axis_point(y, st.axis_chord_fraction, st.axis_height_m);
                [p[0], side * p[1], p[2]]
            } else {
                // the node sits at the span station itself (the dihedral
                // tilt of the section would shift it laterally by
                // z sin(Gamma)), so that the halves meet on y = 0
                let p = geometry.global_point(y, st.axis_chord_fraction, st.axis_height_m);
                [p[0], side * y, p[2]]
            };
            let node = match (k, root_node) {
                (0, Some(root)) => root,
                _ => {
                    let source = section_source(stations, y, &self.deck_names);
                    self.add_node(point, component, y, Some(source))
                }
            };
            // structure (scaled shape) and fuel
            let structure = st.section.mass_kg_per_m * scale;
            let parts = vec![(
                structure,
                st.mass_aft_m,
                st.mass_up_m,
                st.section.torsional_inertia_kg_m * scale,
            )];
            let at_node = |parts: &[(f64, f64, f64, f64)]| {
                let (mass, aft, up, inertia) = combine(parts);
                let mut section = st.section;
                section.mass_kg_per_m = mass;
                section.torsional_inertia_kg_m = inertia;
                (section, offset_of(aft, up))
            };
            let wet = |element: Option<(f64, f64)>| {
                let mut parts = parts.clone();
                for tank in fuel {
                    let Some((a, b)) = element else { continue };
                    let mid = 0.5 * (a + b);
                    if mid < tank.y_start_m() || mid > tank.y_end_m() {
                        continue;
                    }
                    if let Some((mass, fraction)) = tank.at(y) {
                        let fuel_aft = (fraction - st.axis_chord_fraction) * chord;
                        parts.push((mass, fuel_aft, -st.axis_height_m, 0.0));
                    }
                }
                at_node(&parts)
            };
            let inboard = (k > 0).then(|| (ys[k - 1], y));
            let outboard = ys.get(k + 1).map(|&next| (y, next));
            nodes.push(node);
            node_stations.push([wet(inboard), wet(outboard)]);
        }
        for k in 0..nodes.len() - 1 {
            let (a, b) = (nodes[k], nodes[k + 1]);
            let (pa, pb) = (
                self.model.nodes[a].position_m,
                self.model.nodes[b].position_m,
            );
            let Some((axes, length)) = modal::beam::local_axes(pa, pb, up) else {
                continue;
            };
            // the distributions are per span station y; the beam runs along
            // the elastic axis (sweep, dihedral of a projected span): mass
            // per beam length = per y times dy/ds
            let per_length = (ys[k + 1] - ys[k]) / length;
            let localize = |(section, offset): (BeamSection, [f64; 3])| BeamSection {
                ei_12_n_m2: local_product(section.ei_12_n_m2, &axes, SECTION_AFT, up),
                mass_offset_y_m: modal::beam::dot(offset, axes[1]),
                mass_offset_z_m: modal::beam::dot(offset, axes[2]),
                mass_kg_per_m: section.mass_kg_per_m * per_length,
                torsional_inertia_kg_m: section.torsional_inertia_kg_m * per_length,
                ..section
            };
            // inside the box both ends take the root node's section
            let mid = 0.5 * (ys[k] + ys[k + 1]);
            let pick = |n: usize, side: usize| {
                if in_box(mid) {
                    node_stations[0][OUTBOARD]
                } else {
                    node_stations[n][side]
                }
            };
            self.model.beams.push(BeamElement {
                node_a: a,
                node_b: b,
                up,
                section_a: localize(pick(k, OUTBOARD)),
                section_b: localize(pick(k + 1, INBOARD)),
            });
        }
        SurfaceBeam { nodes }
    }

    /// The mass items of the breakdown carried by one component, as point
    /// masses: a mirrored item on every modelled side (mass and inertia
    /// per side), any other with `half_factor` of its mass. `beams`: the
    /// candidate nodes per side (+1 right, -1 left).
    fn add_items(
        &mut self,
        items: &[(MassItem, f64, [f64; 3])],
        beams: &[(f64, Vec<usize>)],
        half_factor: f64,
    ) {
        for (item, mass, position) in items {
            let inertia = crate::project::masses::item_inertia(item, *mass);
            let label = item.label.clone().unwrap_or_else(|| item.name.clone());
            if item.mirrored {
                for (side, nodes) in beams {
                    let at = [position[0], side * position[1], position[2]];
                    let tensor = if *side > 0.0 {
                        inertia
                    } else {
                        crate::project::masses::mirror_inertia(inertia)
                    };
                    self.add_point_mass_with_inertia(&label, *mass, at, tensor, nodes);
                }
            } else {
                let side = if position[1] < 0.0 { -1.0 } else { 1.0 };
                let nodes = beams
                    .iter()
                    .find(|(s, _)| *s == side)
                    .or(beams.first())
                    .map(|b| b.1.as_slice())
                    .unwrap_or(&[]);
                let tensor = inertia.map(|row| row.map(|v| v * half_factor));
                self.add_point_mass_with_inertia(
                    &label,
                    half_factor * mass,
                    *position,
                    tensor,
                    nodes,
                );
            }
        }
    }
}

impl Generator {
    /// Beam of the vertical tail along its elastic axis from the root (a
    /// node of its own, joined rigidly to the fuselage or the wing tip by
    /// the caller) to the tip; `side` -1 mirrors a wing-tip fin to the left. Local axes: e_x up the fin, e_z the
    /// profile normal (global -y, [`VerticalTailGeometry::global_point_normal`]),
    /// so the flapwise stiffness (EI about the chord axis) is the lateral
    /// bending of the fin. `distributed_kg`: structural mass of the fin
    /// (without the rudder); `stiffness_factor` 1/2 in a half model (the
    /// fin lies in the plane of symmetry, as the fuselage). The rudder and
    /// its mass balance are point masses on the fin nodes.
    #[allow(clippy::too_many_arguments)]
    fn fin_beam(
        &mut self,
        fin: &VerticalTail,
        placement: &VerticalTailGeometry,
        side: f64,
        stations: &[Station],
        distributed_kg: f64,
        stiffness_factor: f64,
        extra_breaks: &[f64],
    ) -> SurfaceBeam {
        let mut breaks: Vec<f64> = stations.iter().map(|s| s.coordinate_m).collect();
        breaks.extend_from_slice(extra_breaks);
        let hs = grid(0.0, fin.height_m, &breaks);
        let shape_integral: f64 = hs
            .windows(2)
            .map(|w| {
                0.5 * (station_at(stations, w[0]).section.mass_kg_per_m
                    + station_at(stations, w[1]).section.mass_kg_per_m)
                    * (w[1] - w[0])
            })
            .sum();
        let scale = if shape_integral > 0.0 {
            distributed_kg / shape_integral
        } else {
            0.0
        };
        let normal = placement.frame.normal();
        let up = [0.0, side * normal[1], normal[2]];
        let mut nodes = Vec::with_capacity(hs.len());
        let mut node_stations = Vec::with_capacity(hs.len());
        for &h in &hs {
            let st = station_at(stations, h);
            let mut point =
                placement.global_point_normal(fin, h, st.axis_chord_fraction, st.axis_height_m);
            // the beam lies in the plane of symmetry (the shear centre of a
            // symmetric fin section is on the chord)
            if fin.wing_tips().is_none() {
                point[1] = 0.0;
            }
            point[1] *= side;
            let source = section_source(stations, h, &self.deck_names);
            nodes.push(self.add_node(point, StickComponent::VerticalTail, h, Some(source)));
            let mut section = st.section;
            section.scale_stiffness(stiffness_factor);
            section.mass_kg_per_m *= scale;
            section.torsional_inertia_kg_m *= scale;
            // mass centre: aft along x, "up" along the profile normal (-y)
            node_stations.push((
                section,
                [st.mass_aft_m, st.mass_up_m * up[1], st.mass_up_m * up[2]],
            ));
        }
        for k in 0..nodes.len().saturating_sub(1) {
            let (a, b) = (nodes[k], nodes[k + 1]);
            let (pa, pb) = (
                self.model.nodes[a].position_m,
                self.model.nodes[b].position_m,
            );
            let Some((axes, length)) = modal::beam::local_axes(pa, pb, up) else {
                continue;
            };
            // distributions per height; mass per beam length = per height
            // times dh/ds (tip leading-edge sweep of the elastic axis)
            let per_length = (hs[k + 1] - hs[k]).abs() / length;
            let localize = |(section, offset): (BeamSection, [f64; 3])| BeamSection {
                ei_12_n_m2: local_product(section.ei_12_n_m2, &axes, SECTION_AFT, up),
                mass_offset_y_m: modal::beam::dot(offset, axes[1]),
                mass_offset_z_m: modal::beam::dot(offset, axes[2]),
                mass_kg_per_m: section.mass_kg_per_m * per_length,
                torsional_inertia_kg_m: section.torsional_inertia_kg_m * per_length,
                ..section
            };
            self.model.beams.push(BeamElement {
                node_a: a,
                node_b: b,
                up,
                section_a: localize(node_stations[k]),
                section_b: localize(node_stations[k + 1]),
            });
        }
        SurfaceBeam { nodes }
    }
}

impl Generator {
    /// The control surfaces of a lifting-surface half (`results`: the
    /// control-surface analysis with the surface sections).
    #[allow(clippy::too_many_arguments)]
    fn lifting_control_surfaces(
        &mut self,
        parent: ParentComponent,
        surface: &LiftingSurface,
        geometry: &SurfaceGeometry,
        side: f64,
        nodes: &[usize],
        stations: &[Station],
        results: &[control::SurfaceResult],
    ) {
        for (index, cs) in surface.control_surfaces.iter().enumerate() {
            let placement = SurfacePlacement {
                parent,
                index,
                surface: cs,
                frame: ParentFrame::Lifting(geometry),
                side,
                parent_nodes: nodes,
                parent_stations: stations,
                factor: 1.0,
                // in the plane of its parent panel (as the parent beam)
                up: match parent {
                    ParentComponent::HorizontalTail => geometry.panel_normal(side),
                    _ => GLOBAL_UP,
                },
            };
            self.place_control_surface(&placement, results, true);
        }
    }

    /// The rudders of the fin (`factor` 1/2 in a half model); `hinged`:
    /// on a fin beam (false: rigid masses on the fuselage).
    #[allow(clippy::too_many_arguments)]
    fn fin_control_surfaces(
        &mut self,
        fin: &VerticalTail,
        placement: &VerticalTailGeometry,
        side: f64,
        nodes: &[usize],
        stations: &[Station],
        factor: f64,
        results: &[control::SurfaceResult],
        hinged: bool,
    ) {
        let normal = placement.frame.normal();
        for (index, cs) in fin.control_surfaces.iter().enumerate() {
            let placement = SurfacePlacement {
                parent: ParentComponent::VerticalTail,
                index,
                surface: cs,
                frame: ParentFrame::Fin(fin, placement),
                side,
                parent_nodes: nodes,
                parent_stations: stations,
                factor,
                up: [0.0, side * normal[1], normal[2]],
            };
            self.place_control_surface(&placement, results, hinged);
        }
    }

    /// One control surface: a hinged beam (hinged model with two hinges
    /// and a mass) or rigid point masses on the parent nodes.
    fn place_control_surface(
        &mut self,
        p: &SurfacePlacement,
        results: &[control::SurfaceResult],
        allow_hinged: bool,
    ) {
        let cs = p.surface;
        let component = StickComponent::of_surface(control::kind(p.parent, cs));
        let label = cs.label.clone().unwrap_or_else(|| cs.name.clone());
        if self.surface_model == ControlSurfaceModel::Hinged && allow_hinged {
            if hingeable(cs) {
                let result = results
                    .iter()
                    .find(|r| r.parent == p.parent && r.index == p.index);
                self.hinged_surface(p, component, &label, result);
                return;
            }
            if p.side > 0.0 {
                self.notes.push(format!(
                    "{label}: ohne Lagerung und Masse starr als Punktmassen am Mutterbauteil"
                ));
            }
        }
        self.rigid_surface(p, component, &label);
    }

    /// Hinge axis of a surface: through the hinge points (else the ends)
    /// on the hinge line.
    fn hinge_axis(p: &SurfacePlacement) -> [f64; 3] {
        let cs = p.surface;
        let hf = |y: f64| control::hinge_line_fraction(cs, &p.frame, y);
        let supports = Supports::of(cs).map(|s| s.stations()).unwrap_or_default();
        let a = supports.first().copied().unwrap_or(cs.y_start_m);
        let b = supports.last().copied().unwrap_or(cs.y_end_m);
        let d = modal::beam::sub(p.point(b, hf(b)), p.point(a, hf(a)));
        let length = modal::beam::dot(d, d).sqrt();
        if length > 0.0 {
            d.map(|v| v / length)
        } else {
            [0.0, p.side, 0.0]
        }
    }

    /// Mass balance of a surface as a point mass at the nearest of `nodes`;
    /// returns its mass as placed and its position relative to the hinge
    /// line at its station.
    fn mass_balance(&mut self, p: &SurfacePlacement, nodes: &[usize]) -> Option<(f64, [f64; 3])> {
        let cs = p.surface;
        let balance = cs.mass_balance?;
        let hf = control::hinge_line_fraction(cs, &p.frame, balance.y_m);
        let chord = p.frame.chord_at(balance.y_m);
        let fraction = if chord > 0.0 {
            hf - balance.ahead_of_hinge_m / chord
        } else {
            hf
        };
        let at = p.point(balance.y_m, fraction);
        let before = self.model.point_masses.len();
        self.add_point_mass(
            &format!(
                "{} {MASS_BALANCE_SUFFIX}",
                cs.label.as_deref().unwrap_or(&cs.name)
            ),
            p.factor * balance.mass_kg,
            at,
            nodes,
        );
        let added = self.model.point_masses.get(before)?;
        Some((
            added.mass_kg,
            modal::beam::sub(at, p.point(balance.y_m, hf)),
        ))
    }

    /// The surface mass and its mass balance as rigid point masses on the
    /// parent nodes (mass ∝ surface chord, centre of gravity
    /// `cg_chord_fraction` behind the hinge line).
    fn rigid_surface(&mut self, p: &SurfacePlacement, component: StickComponent, label: &str) {
        let cs = p.surface;
        let hf = |y: f64| control::hinge_line_fraction(cs, &p.frame, y);
        let axis = Self::hinge_axis(p);
        let (mut moment, mut inertia, mut surface_kg) = (0.0, 0.0, 0.0);
        if let Some(mass) = cs.mass {
            let ys = grid(cs.y_start_m, cs.y_end_m, &[]);
            let chord_of = |y: f64| p.frame.chord_at(y) * cs.chord_ratio(y, p.frame.chord_at(y));
            let total: f64 = ys
                .windows(2)
                .map(|w| 0.5 * (chord_of(w[0]) + chord_of(w[1])) * (w[1] - w[0]))
                .sum();
            if total > 0.0 {
                let fraction = |y: f64| hf(y) + mass.cg_chord_fraction * (1.0 - hf(y));
                for w in ys.windows(2) {
                    let piece = p.factor
                        * mass.mass_kg
                        * 0.5
                        * (chord_of(w[0]) + chord_of(w[1]))
                        * (w[1] - w[0])
                        / total;
                    let y = 0.5 * (w[0] + w[1]);
                    let at = p.point(y, fraction(y));
                    self.add_point_mass(&cs.name, piece, at, p.parent_nodes);
                    let r = normal_part(modal::beam::sub(at, p.point(y, hf(y))), axis);
                    let d = modal::beam::dot(r, r).sqrt();
                    moment += piece * d;
                    inertia += piece * d * d;
                    surface_kg += piece;
                }
            }
        }
        let mut balance_kg = 0.0;
        if let Some((m, arm)) = self.mass_balance(p, p.parent_nodes) {
            let r = normal_part(arm, axis);
            let d = modal::beam::dot(r, r).sqrt();
            moment -= m * d;
            inertia += m * d * d;
            balance_kg = m;
        }
        self.control_surfaces.push(StickControlSurface {
            name: cs.name.clone(),
            label: label.into(),
            component,
            side: p.side,
            hinged: false,
            nodes: Vec::new(),
            trailing_edge_offsets_m: Vec::new(),
            mass_kg: surface_kg,
            mass_balance_kg: balance_kg,
            static_moment_kg_m: moment,
            static_balance: static_balance(moment),
            hinge_inertia_kg_m2: inertia,
            actuator_stiffness_n_m_per_rad: None,
            uncoupled_rotation_frequency_hz: None,
        });
    }

    /// The nearest node of `candidates` to a point.
    fn nearest_node(&self, at: [f64; 3], candidates: &[usize]) -> Option<usize> {
        candidates.iter().copied().min_by(|&a, &b| {
            let d = |n: usize| {
                let r = modal::beam::sub(at, self.model.nodes[n].position_m);
                modal::beam::dot(r, r)
            };
            d(a).total_cmp(&d(b))
        })
    }

    /// A hinged control surface: a beam of its own on the hinge line with
    /// the surface sections' stiffness (else the parent's, noted), mass ∝
    /// surface chord at `cg_chord_fraction` behind the hinge line (mass
    /// offset of the beam), the mass balance as a point mass; joined at the
    /// spherical hinges to the nearest parent node by the translations only
    /// (all but the inner one sliding along the axis), every rotation
    /// released (tracks: the rotation about the axis held); the rotation about the hinge axis held at the actuator
    /// station by the actuator spring (or locked: that rotation only).
    fn hinged_surface(
        &mut self,
        p: &SurfacePlacement,
        component: StickComponent,
        label: &str,
        result: Option<&control::SurfaceResult>,
    ) {
        let cs = p.surface;
        let Some(mass) = cs.mass else { return };
        let Some(supports) = Supports::of(cs) else {
            return;
        };
        let hinges = supports.stations();
        let on_tracks = supports.hold_rotation();
        let actuator_y = control::actuator_station(cs).unwrap_or(hinges[0]);
        let hf = |y: f64| control::hinge_line_fraction(cs, &p.frame, y);
        // stiffness stations: the surface's own sections
        let mut own = Vec::new();
        if let Some(r) = result {
            let deck = self.deck_names.len();
            for (i, (station, section)) in r.stations.iter().zip(&r.sections).enumerate() {
                let out = crate::output::json::section_output(i, section);
                if let Some((stiffness, _)) = section_stiffness(&out) {
                    own.push(Station {
                        coordinate_m: station.y_m,
                        axis_chord_fraction: hf(station.y_m),
                        axis_height_m: 0.0,
                        section: stiffness,
                        mass_aft_m: 0.0,
                        mass_up_m: 0.0,
                        deck,
                    });
                }
            }
            if !own.is_empty() {
                self.deck_names.push(format!("{label} (Ruderquerschnitte)"));
                if p.side > 0.0 {
                    self.notes.extend(shear_note(label, &own));
                }
            }
        }
        own.sort_by(|a, b| a.coordinate_m.total_cmp(&b.coordinate_m));
        own.dedup_by(|a, b| (a.coordinate_m - b.coordinate_m).abs() < MIRROR_TOLERANCE_M);
        let stations: Vec<Station> = if own.is_empty() {
            if p.side > 0.0 {
                self.notes.push(format!(
                    "{label}: keine gerechneten Ruderquerschnitte, Steifigkeit des Mutterbauteils angenommen"
                ));
            }
            p.parent_stations.to_vec()
        } else {
            own
        };
        if stations.is_empty() {
            return;
        }
        let mut breaks = hinges.clone();
        breaks.push(actuator_y);
        breaks.extend(cs.mass_balance.map(|b| b.y_m));
        breaks.extend(stations.iter().map(|s| s.coordinate_m));
        let ys = grid(cs.y_start_m, cs.y_end_m, &breaks);
        let chord_of = |y: f64| (1.0 - hf(y)) * p.frame.chord_at(y);
        let total: f64 = ys
            .windows(2)
            .map(|w| 0.5 * (chord_of(w[0]) + chord_of(w[1])) * (w[1] - w[0]))
            .sum();
        if total <= 0.0 {
            return;
        }
        let per_station = |y: f64| p.factor * mass.mass_kg * chord_of(y) / total;
        let cg_fraction = |y: f64| hf(y) + mass.cg_chord_fraction * (1.0 - hf(y));
        let offset = |y: f64| modal::beam::sub(p.point(y, cg_fraction(y)), p.point(y, hf(y)));
        let nodes: Vec<usize> = ys
            .iter()
            .map(|&y| {
                let source = section_source(&stations, y, &self.deck_names);
                self.add_node(p.point(y, hf(y)), component, y, Some(source))
            })
            .collect();
        let stiffness_at = |y: f64| {
            let mut s = station_at(&stations, y).section;
            s.scale_stiffness(p.factor);
            BeamSection {
                mass_kg_per_m: 0.0,
                torsional_inertia_kg_m: 0.0,
                mass_offset_y_m: 0.0,
                mass_offset_z_m: 0.0,
                ..s
            }
        };
        let (mut moment, mut inertia) = (0.0, 0.0);
        for k in 0..nodes.len().saturating_sub(1) {
            let (a, b) = (nodes[k], nodes[k + 1]);
            let (pa, pb) = (
                self.model.nodes[a].position_m,
                self.model.nodes[b].position_m,
            );
            let Some((axes, length)) = modal::beam::local_axes(pa, pb, p.up) else {
                continue;
            };
            let dy = ys[k + 1] - ys[k];
            let per_length = dy.abs() / length;
            let end = |y: f64| {
                let stiffness = stiffness_at(y);
                BeamSection {
                    ei_12_n_m2: local_product(stiffness.ei_12_n_m2, &axes, SECTION_AFT, p.up),
                    mass_kg_per_m: per_station(y) * per_length,
                    mass_offset_y_m: modal::beam::dot(offset(y), axes[1]),
                    mass_offset_z_m: modal::beam::dot(offset(y), axes[2]),
                    ..stiffness
                }
            };
            let (sa, sb) = (end(ys[k]), end(ys[k + 1]));
            // static moment and inertia about the beam axis (the hinge line)
            let arm = |t: f64| {
                let s = BeamSection::lerp(&sa, &sb, t);
                (s.mass_offset_y_m.powi(2) + s.mass_offset_z_m.powi(2)).sqrt()
            };
            let m = |t: f64| lerp(per_station(ys[k]), per_station(ys[k + 1]), t);
            moment += dy * gauss(|t| m(t) * arm(t));
            inertia += dy * gauss(|t| m(t) * arm(t).powi(2));
            self.model.beams.push(BeamElement {
                node_a: a,
                node_b: b,
                up: p.up,
                section_a: sa,
                section_b: sb,
            });
        }
        let axis = {
            let node_at = |y: f64| {
                let i = (0..ys.len())
                    .min_by(|&i, &j| (ys[i] - y).abs().total_cmp(&(ys[j] - y).abs()))
                    .expect("grid not empty");
                nodes[i]
            };
            let (h0, h1) = (node_at(hinges[0]), node_at(hinges[hinges.len() - 1]));
            let d = modal::beam::sub(
                self.model.nodes[h1].position_m,
                self.model.nodes[h0].position_m,
            );
            let l = modal::beam::dot(d, d).sqrt();
            if l > 0.0 {
                d.map(|v| v / l)
            } else {
                Self::hinge_axis(p)
            }
        };
        let mut balance_kg = 0.0;
        if let Some((m, r)) = self.mass_balance(p, &nodes) {
            let r = normal_part(r, axis);
            let d = modal::beam::dot(r, r).sqrt();
            moment -= m * d;
            inertia += m * d * d;
            balance_kg = m;
        }
        // hinges and actuator
        let node_at = |y: f64| {
            let i = (0..ys.len())
                .min_by(|&i, &j| (ys[i] - y).abs().total_cmp(&(ys[j] - y).abs()))
                .expect("grid not empty");
            nodes[i]
        };
        let actuator_node = node_at(actuator_y);
        let stiffness = cs
            .actuator_stiffness_n_m_per_rad
            .filter(|&k| k > 0.0 && !on_tracks)
            .map(|k| k * p.factor);
        // spherical hinges (forces only): the inner one (nearer the parent
        // root; rudder: the lower one) locates the surface axially, the
        // others slide along the axis; every rotation of the surface is
        // free at all of them, the one about the axis is held by the
        // actuator; tracks hold the rotation about the axis each
        let actuator_at_hinge = hinges.iter().any(|&h| node_at(h) == actuator_node);
        for (k, &h) in hinges.iter().enumerate() {
            let surface_node = node_at(h);
            let at = self.model.nodes[surface_node].position_m;
            let Some(parent_node) = self.nearest_node(at, p.parent_nodes) else {
                continue;
            };
            let on_plane = at[1].abs() < MIRROR_TOLERANCE_M;
            let sliding = k > 0;
            // a slide along an axis in the plane of symmetry is antisymmetric
            // motion only under symmetric conditions (u_x, u_z free)
            let axial_released = sliding && !(self.antisymmetric_half && on_plane);
            // a locked actuator at this hinge (only one hinge takes it)
            let locked = on_tracks
                || stiffness.is_none()
                    && surface_node == actuator_node
                    && hinges[..k].iter().all(|&o| node_at(o) != actuator_node);
            self.model.hinge_links.push(HingeLink {
                independent: parent_node,
                dependent: surface_node,
                axis,
                translation: if axial_released {
                    HingeTranslation::Sliding
                } else {
                    HingeTranslation::Located
                },
                axis_rotation_locked: locked,
            });
            self.hinges.push(StickHinge {
                parent_node,
                surface_node,
                axis,
                released: !(locked || (self.symmetric_half && on_plane)),
                axial_released,
            });
        }
        let at = self.model.nodes[actuator_node].position_m;
        if let Some(parent_node) = self.nearest_node(at, p.parent_nodes) {
            match stiffness {
                Some(k) => {
                    self.model.springs.push(RotationalSpring {
                        node_a: actuator_node,
                        node_b: parent_node,
                        axis,
                        stiffness_n_m_per_rad: k,
                    });
                    self.springs.push(StickSpring {
                        surface_node: actuator_node,
                        parent_node,
                        axis,
                        stiffness_n_m_per_rad: k,
                    });
                }
                // a locked actuator between the hinges: the rotation about
                // the axis only (the hinges carry the forces)
                None if !actuator_at_hinge && !on_tracks => {
                    self.model.hinge_links.push(HingeLink {
                        independent: parent_node,
                        dependent: actuator_node,
                        axis,
                        translation: HingeTranslation::Free,
                        axis_rotation_locked: true,
                    });
                }
                None => {}
            }
        }
        if stiffness.is_none() && !on_tracks && p.side > 0.0 {
            self.notes.push(format!(
                "{label}: keine Stellsystemsteifigkeit (actuator_stiffness_n_m_per_rad) angegeben, Stellsystem starr"
            ));
        }
        let trailing_edge_offsets_m = ys
            .iter()
            .map(|&y| modal::beam::sub(p.point(y, 1.0), p.point(y, hf(y))))
            .collect();
        self.control_surfaces.push(StickControlSurface {
            name: cs.name.clone(),
            label: label.into(),
            component,
            side: p.side,
            hinged: true,
            nodes,
            trailing_edge_offsets_m,
            mass_kg: p.factor * mass.mass_kg,
            mass_balance_kg: balance_kg,
            static_moment_kg_m: moment,
            static_balance: static_balance(moment),
            hinge_inertia_kg_m2: inertia,
            actuator_stiffness_n_m_per_rad: stiffness,
            uncoupled_rotation_frequency_hz: stiffness
                .filter(|_| inertia > 0.0)
                .map(|k| (k / inertia).sqrt() / (2.0 * std::f64::consts::PI)),
        });
    }
}

impl Generator {
    /// The vertical tail on its `carriers` (side, nodes): the fuselage, or
    /// the wing tip node of each side for wing-tip fins (`half_factor` 1:
    /// they do not lie in the plane of symmetry). With a computed fin deck a beam from the fin
    /// sections, its root joined rigidly to the nearest fuselage node, the
    /// fin mass (`mass_kg` minus the rudder) distributed with the section
    /// mass shape and the rudder as point masses on the fin; without a fin
    /// deck the rudder masses ride rigidly on the fuselage (and a note
    /// says so).
    #[allow(clippy::too_many_arguments)]
    fn vertical_tail(
        &mut self,
        fin: &VerticalTail,
        placement: &VerticalTailGeometry,
        geometry: Option<&SurfaceGeometry>,
        runs: &[DeckRun],
        carriers: &[(f64, Vec<usize>)],
        half_factor: f64,
        results: &[control::SurfaceResult],
        finish_kg_per_m2: f64,
    ) {
        let stations = match (geometry, deck_run(runs, ComponentKind::VerticalTail)) {
            (Some(geometry), Some((deck, run))) => {
                surface_stations(run, deck, geometry, finish_kg_per_m2, &mut self.notes)
            }
            _ => Vec::new(),
        };
        if stations.is_empty() {
            for (side, nodes) in carriers {
                self.fin_control_surfaces(
                    fin,
                    placement,
                    *side,
                    nodes,
                    &[],
                    half_factor,
                    results,
                    false,
                );
            }
            let note = if fin.wing_tips().is_some() {
                // the structure mass as a point mass on the tip
                let rest = fin.mass_kg.unwrap_or(0.0) - fin_control_surface_mass_kg(fin);
                for (side, nodes) in carriers {
                    let at = [
                        placement.mass_center_x_m,
                        side * placement.global_point(fin, placement.mac_height_m, 0.0)[1],
                        placement.mass_center_z_m,
                    ];
                    self.add_point_mass("Seitenleitwerk", rest.max(0.0), at, nodes);
                }
                "Seitenleitwerk: keine gerechneten Querschnitte; Flossen als Punktmassen starr an den Flügelspitzen".into()
            } else {
                "Seitenleitwerk: keine gerechneten Querschnitte; Rudermassen starr am Rumpf"
                    .to_string()
            };
            self.notes.push(note);
            return;
        }
        let rudder_kg = fin_control_surface_mass_kg(fin);
        let mass_kg = fin.mass_kg.unwrap_or(0.0);
        let distributed = mass_kg - rudder_kg;
        if fin.mass_kg.is_none() {
            self.notes.push(
                "Seitenleitwerk: keine Masse (mass_kg) angegeben; nur Steifigkeit und Rudermassen"
                    .into(),
            );
        } else if distributed < 0.0 {
            self.notes.push(format!(
                "Seitenleitwerk: Rudermassen ({rudder_kg:.1} kg) größer als die Leitwerksmasse ({mass_kg:.1} kg); verteilte Masse 0"
            ));
        }
        let breaks = support_breaks(&fin.control_surfaces, self.nodes_at_supports);
        for (side, carrier) in carriers {
            let beam = self.fin_beam(
                fin,
                placement,
                *side,
                &stations,
                half_factor * distributed.max(0.0),
                half_factor,
                &breaks,
            );
            self.fin_control_surfaces(
                fin,
                placement,
                *side,
                &beam.nodes,
                &stations,
                half_factor,
                results,
                true,
            );
            if let Some(&root) = beam.nodes.first() {
                let x = self.model.nodes[root].position_m[0];
                let nearest = carrier.iter().copied().min_by(|&a, &b| {
                    let d = |n: usize| (self.model.nodes[n].position_m[0] - x).abs();
                    d(a).total_cmp(&d(b))
                });
                if let Some(nearest) = nearest {
                    self.model.rigid_links.push(RigidLink {
                        independent: nearest,
                        dependent: root,
                    });
                }
            }
        }
        self.notes.push(format!(
            "Seitenleitwerk: Balken aus {} gerechneten Querschnitt(en), Wurzel starr {}",
            stations.len(),
            if fin.wing_tips().is_some() {
                "am Knoten der Flügelspitze (zwei Flossen)"
            } else {
                "am nächsten Rumpfknoten"
            }
        ));
    }
}

/// Rudder (control-surface) mass of the vertical tail [kg].
fn fin_control_surface_mass_kg(fin: &VerticalTail) -> f64 {
    fin.control_surfaces
        .iter()
        .filter_map(|c| c.mass.map(|m| m.mass_kg))
        .sum()
}

/// Control-surface mass of a lifting surface, both sides [kg] (part of the
/// component mass).
fn control_surface_mass_kg(surface: &LiftingSurface) -> f64 {
    2.0 * surface
        .control_surfaces
        .iter()
        .filter_map(|c| c.mass.map(|m| m.mass_kg))
        .sum::<f64>()
}

/// Fuselage stations from the fuselage segment decks (vertical runs).
fn fuselage_stations(runs: &[DeckRun]) -> Vec<Station> {
    let mut stations: Vec<Station> = runs
        .iter()
        .enumerate()
        .filter(|(_, r)| r.deck.kind == ComponentKind::FuselageSegment)
        .flat_map(|(deck, r)| r.output.sections.iter().map(move |s| (deck, s)))
        .filter(|(_, s)| matches!(s.run, SectionRun::FuselageVertical))
        .filter_map(|(deck, s)| {
            let (stiffness, _) = section_stiffness(s)?;
            // neutral axis (E-weighted centroid) above the section origin,
            // the fuselage axis of the height table
            let centroid_m = s.solution.as_ref()?.centroid_y_cm / CM_PER_M;
            Some(Station {
                coordinate_m: s.position_m,
                axis_chord_fraction: 0.0,
                axis_height_m: centroid_m,
                section: stiffness,
                mass_aft_m: 0.0,
                mass_up_m: 0.0,
                deck,
            })
        })
        .collect();
    stations.sort_by(|a, b| a.coordinate_m.total_cmp(&b.coordinate_m));
    stations.dedup_by(|a, b| (a.coordinate_m - b.coordinate_m).abs() < MIRROR_TOLERANCE_M);
    stations
}

/// Height z [m] of the fuselage beam at x: the neutral axis (E-weighted
/// centroid) of the computed fuselage sections, linear between them as
/// the stiffness; ahead of the first and behind the last computed section
/// the middle of the side outline shifted by the offset of that section
/// (constant continuation, so the beam follows the outline there, e.g.
/// the tail cone, without a jump). The section origin is the fuselage
/// axis of the height table (the RUMP contour heights are measured from
/// it). Without computed sections: the middle of the side outline.
fn fuselage_beam_z(fuselage: &Fuselage, stations: &[Station], x: f64) -> f64 {
    let outline_z = |x: f64| crate::project::masses::fuselage_section(fuselage, x).2;
    let neutral_z = |s: &Station| {
        fuselage
            .height_at(s.coordinate_m)
            .map_or(0.0, |h| h.axis_z_m)
            + s.axis_height_m
    };
    let (Some(first), Some(last)) = (stations.first(), stations.last()) else {
        return outline_z(x);
    };
    if x <= first.coordinate_m {
        return outline_z(x) + neutral_z(first) - outline_z(first.coordinate_m);
    }
    if x >= last.coordinate_m {
        return outline_z(x) + neutral_z(last) - outline_z(last.coordinate_m);
    }
    stations
        .windows(2)
        .find(|w| w[0].coordinate_m <= x && x <= w[1].coordinate_m)
        .map_or_else(
            || outline_z(x),
            |w| {
                let span = w[1].coordinate_m - w[0].coordinate_m;
                let t = if span > 0.0 {
                    (x - w[0].coordinate_m) / span
                } else {
                    0.0
                };
                lerp(neutral_z(&w[0]), neutral_z(&w[1]), t)
            },
        )
}

/// The surface deck run of a kind and its index.
fn deck_run(runs: &[DeckRun], kind: ComponentKind) -> Option<(usize, &DeckRun)> {
    runs.iter().enumerate().find(|(_, r)| r.deck.kind == kind)
}

/// The stick model of a project with its computed decks.
pub struct StickModel {
    pub model: Model,
    /// Component of every node.
    pub components: Vec<StickComponent>,
    /// Station along the component [m] and section origin of every node.
    pub node_info: Vec<(f64, Option<SectionSource>)>,
    pub masses: Vec<StickMass>,
    /// The distributed fuselage mass [kg]: the fuselage structure of the
    /// mass breakdown plus its fuselage finish, else the remainder of the
    /// mass case.
    pub fuselage_mass_kg: Option<f64>,
    /// Name of the mass case.
    pub mass_case: String,
    pub notes: Vec<String>,
    /// Control-surface model used.
    pub control_surface_model: ControlSurfaceModel,
    /// Control surfaces (static moment, hinge inertia; hinged: nodes).
    pub control_surfaces: Vec<StickControlSurface>,
    pub hinges: Vec<StickHinge>,
    pub springs: Vec<StickSpring>,
    pub fittings: Vec<StickFitting>,
}

/// What the stick model is built from: the project with its computed decks
/// and the options in numbers. The methods add the components in the order
/// of [`build_model`]; it fixes the node numbers.
struct StickInput<'a> {
    built: &'a Built,
    runs: &'a [DeckRun],
    project: &'a Project,
    derived: &'a Derived,
    mass_case: &'a MassCase,
    /// x of the centre of gravity of the mass case [m].
    cg_x: f64,
    half: HalfModel,
    /// 1/2 in a half model: share of a part in the plane of symmetry [-].
    half_factor: f64,
    /// Modelled sides: +1 right, -1 left.
    sides: &'static [f64],
    /// Mass items of the breakdown in this mass case: item, mass per piece
    /// [kg], position [m].
    case_items: Vec<(MassItem, f64, [f64; 3])>,
}

/// The wing in the stick model.
struct WingBeams {
    /// Side and nodes from the root to the tip.
    beams: Vec<(f64, Vec<usize>)>,
    /// Root node.
    root: usize,
    /// Fittings on the spar frames; empty without a carry-through.
    fitting_points: Vec<FittingPoint>,
    /// y of the main fitting [m].
    carry_through_y: Option<f64>,
}

/// The fuselage in the stick model; empty without one.
#[derive(Default)]
struct FuselageBeam {
    /// Nodes from the nose to the tail.
    nodes: Vec<usize>,
    /// Per node: perimeter [m], squared radius of gyration of the shell
    /// [m^2], height of the outline centre above the beam [m].
    outline: Vec<(f64, f64, f64)>,
}

/// The distributed mass of the fuselage (of the half in a half model).
struct FuselageShellMass {
    /// Structure of the breakdown or remainder of the mass case [kg].
    remainder: f64,
    /// Its required centre of gravity [m].
    remainder_x: f64,
    /// Weighted linearly to that centre of gravity; else proportional to
    /// the perimeter alone.
    ramp: bool,
    /// Exterior finish of the whole fuselage [kg].
    finish_kg: f64,
    /// Range of the structure; None: the whole length.
    structure_range: Option<StructureRange>,
}

impl<'a> StickInput<'a> {
    fn new(built: &'a Built, runs: &'a [DeckRun], options: &ModesOptions) -> Result<Self, String> {
        let project = &built.project;
        let derived = &built.derived;
        let case_index = match &options.mass_case {
            Some(name) => project
                .mass_cases
                .iter()
                .position(|c| &c.name == name)
                .ok_or_else(|| format!("Massenfall \"{name}\" nicht vorhanden"))?,
            None => 0,
        };
        let mass_case = project
            .mass_cases
            .get(case_index)
            .ok_or("kein Massenfall im Projekt")?;
        let cg_x = derived.mass_cases[case_index].cg_x_m;
        let half = options.half != HalfModel::Full;
        Ok(StickInput {
            built,
            runs,
            project,
            derived,
            mass_case,
            cg_x,
            half: options.half,
            half_factor: if half { 0.5 } else { 1.0 },
            sides: if half { &[1.0] } else { &[1.0, -1.0] },
            case_items: Vec::new(),
        })
    }

    /// The mass items of the breakdown in this mass case with the sill
    /// longerons and the rings of the frames; an item without a position is
    /// left out with a note.
    fn placed_items(&self, g: &mut Generator) -> Vec<(MassItem, f64, [f64; 3])> {
        let StickInput {
            project,
            derived,
            mass_case,
            ..
        } = *self;
        // mass items of the breakdown in this case: (item, mass per piece,
        // position); the vertical-tail items without the fin control surfaces
        // (`Generator::vertical_tail` places them at their own positions)
        let breakdown = project.mass_breakdown.as_ref();
        let mut case_items: Vec<(MassItem, f64, [f64; 3])> = Vec::new();
        if let Some(b) = breakdown {
            let fin_surfaces = crate::project::masses::fin_surfaces_in_items_kg(project, b);
            let fin_items: f64 = b
                .items
                .iter()
                .filter(|i| {
                    i.category == MassCategory::Empty
                        && i.attached_to == MassAttachment::VerticalTail
                })
                .map(|i| i.mass_kg * if i.mirrored { 2.0 } else { 1.0 })
                .sum();
            for item in &b.items {
                let mass = match item.category {
                    MassCategory::Empty => item.mass_kg,
                    _ => match mass_case.loading_kg.get(&item.name) {
                        Some(&m) => m,
                        None => continue,
                    },
                };
                let mass = if item.attached_to == MassAttachment::VerticalTail
                    && item.category == MassCategory::Empty
                    && fin_items > 0.0
                {
                    mass * (1.0 - fin_surfaces / fin_items)
                } else {
                    mass
                };
                match crate::project::masses::item_position(item, derived) {
                    Some(p) => case_items.push((item.clone(), mass, p)),
                    None => g.notes.push(format!(
                        "Massenposten {}: Lage unbekannt, nicht im Modell",
                        item.name
                    )),
                }
            }
        }
        // the sill longerons of the breakdown: per piece a mirrored item with
        // the inertia of the cap as a slender cuboid along x
        if breakdown.is_some() {
            for piece in crate::project::masses::sill_longeron_pieces(project) {
                let position = [
                    0.5 * (piece.x_start_m + piece.x_end_m),
                    piece.y_m,
                    piece.z_m,
                ];
                let item = MassItem {
                    name: format!(
                        "{}{}",
                        piece.cutout,
                        crate::project::masses::SILL_LONGERON_ROW_SUFFIX
                    ),
                    label: Some(format!("Brüstungsgurt {}", piece.cutout)),
                    category: MassCategory::Empty,
                    mass_kg: 0.5 * piece.mass_kg,
                    attached_to: MassAttachment::Fuselage,
                    at: None,
                    position: Some(ItemPosition {
                        x_m: position[0],
                        y_m: position[1],
                        z_m: position[2],
                    }),
                    mirrored: true,
                    extended_position: None,
                    inertia_kg_m2: None,
                    inertia_box: Some(InertiaBox {
                        x_m: piece.x_end_m - piece.x_start_m,
                        y_m: 0.0,
                        z_m: piece.width_m,
                    }),
                    source: None,
                    note: None,
                };
                case_items.push((item, 0.5 * piece.mass_kg, position));
            }
            for ring in crate::project::frame_rings::rings(project) {
                let position = [ring.x_m, 0.0, ring.z_m];
                case_items.push((ring.mass_item(), ring.mass_kg, position));
            }
        }
        case_items
    }

    /// The mass items attached to one of `attachments`.
    fn items_on(&self, attachments: &[MassAttachment]) -> Vec<(MassItem, f64, [f64; 3])> {
        self.case_items
            .iter()
            .filter(|(i, _, _)| attachments.contains(&i.attached_to))
            .cloned()
            .collect()
    }

    /// Wing beams with their control surfaces, mass items and the fins on
    /// the wing tips.
    fn wing(&self, g: &mut Generator) -> Result<WingBeams, String> {
        let StickInput {
            built,
            runs,
            project,
            derived,
            mass_case,
            half_factor,
            sides,
            ..
        } = *self;
        let wing = &project.components.wing;
        let (wing_deck, wing_run) =
            deck_run(runs, ComponentKind::Wing).ok_or("Flügeldeck nicht gerechnet")?;
        let wing_stations = surface_stations(
            wing_run,
            wing_deck,
            &built.derived.wing,
            project.finish_areal_mass_kg_per_m2(MassAttachment::Wing),
            &mut g.notes,
        );
        if wing_stations.is_empty() {
            return Err("Flügel: keine gerechneten Querschnitte (STRT) mit Steifigkeiten".into());
        }
        let wing_cs_kg = control_surface_mass_kg(wing);
        let wing_distributed = wing.mass_kg - wing_cs_kg;
        if wing_distributed < 0.0 {
            g.notes.push(format!(
            "Flügel: Rudermassen ({wing_cs_kg:.1} kg) größer als die Flügelmasse ({:.1} kg); verteilte Masse 0",
            wing.mass_kg
        ));
        }
        // the ends of all tanks, so that every mass case has the same mesh
        let fuel = crate::project::fuel::load(project, &derived.wing, mass_case.fuel_kg, false);
        let tank_ends: Vec<f64> = wing
            .fuel_tanks
            .iter()
            .flat_map(|t| [t.y_start_m, t.y_end_m])
            .collect();
        // wing carry-through: the box ends at the fuselage side (the main
        // fitting), fittings on the two spar frames
        let fitting_points = if project.components.fuselage.is_some() {
            crate::project::carry_through::fitting_points(project, &derived.wing)
        } else {
            Vec::new()
        };
        let carry_through_y = fitting_points.iter().find(|f| f.main).map(|f| f.point_m[1]);
        let mut wing_root = None;
        let mut wing_beams = Vec::new();
        for &side in sides {
            let beam = g.surface_beam(
                StickComponent::Wing,
                &derived.wing,
                &wing_stations,
                wing_distributed.max(0.0),
                &fuel,
                &tank_ends,
                side,
                wing_root,
                &support_breaks(&wing.control_surfaces, g.nodes_at_supports),
                carry_through_y,
            );
            wing_root = beam.nodes.first().copied();
            g.lifting_control_surfaces(
                ParentComponent::Wing,
                wing,
                &derived.wing,
                side,
                &beam.nodes,
                &wing_stations,
                &built.surfaces,
            );
            wing_beams.push((side, beam.nodes));
        }
        g.add_items(
            &self.items_on(&[MassAttachment::Wing]),
            &wing_beams,
            half_factor,
        );
        // fins on the wing tips: rigidly on the tip node of each wing beam
        if let Some((fin, placement)) = project
            .components
            .vertical_tail
            .as_ref()
            .zip(derived.vertical_tail.as_ref())
            .filter(|(fin, _)| fin.wing_tips().is_some())
        {
            let tips: Vec<(f64, Vec<usize>)> = wing_beams
                .iter()
                .filter_map(|(side, nodes)| Some((*side, vec![*nodes.last()?])))
                .collect();
            g.vertical_tail(
                fin,
                placement,
                derived.vertical_tail_surface.as_ref(),
                runs,
                &tips,
                1.0,
                &built.surfaces,
                project.finish_areal_mass_kg_per_m2(MassAttachment::VerticalTail),
            );
        }
        Ok(WingBeams {
            beams: wing_beams,
            root: wing_root.expect("the wing beam has nodes"),
            fitting_points,
            carry_through_y,
        })
    }

    /// Beams of the horizontal surface with its control surfaces and mass
    /// items; the root node, None without the surface in the model.
    fn horizontal_tail(&self, g: &mut Generator) -> Option<usize> {
        let StickInput {
            built,
            runs,
            project,
            derived,
            half_factor,
            sides,
            ..
        } = *self;
        let tail_name = project.horizontal_surface_role().label();
        let mut tail_root = None;
        if let (Some(surface), Some(geometry)) = (
            project.components.horizontal_tail.as_ref(),
            derived.horizontal_tail.as_ref(),
        ) {
            match deck_run(runs, ComponentKind::HorizontalTail) {
                Some((deck, run)) => {
                    let stations = surface_stations(
                        run,
                        deck,
                        geometry,
                        project.finish_areal_mass_kg_per_m2(MassAttachment::HorizontalTail),
                        &mut g.notes,
                    );
                    if stations.is_empty() {
                        g.notes.push(format!(
                            "{tail_name}: keine gerechneten Querschnitte, nicht im Modell"
                        ));
                    } else {
                        let cs_kg = control_surface_mass_kg(surface);
                        let mut tail_beams = Vec::new();
                        for &side in sides {
                            let beam = g.surface_beam(
                                StickComponent::HorizontalTail,
                                geometry,
                                &stations,
                                (surface.mass_kg - cs_kg).max(0.0),
                                &[],
                                &[],
                                side,
                                tail_root,
                                &support_breaks(&surface.control_surfaces, g.nodes_at_supports),
                                None,
                            );
                            tail_root = beam.nodes.first().copied();
                            g.lifting_control_surfaces(
                                ParentComponent::HorizontalTail,
                                surface,
                                geometry,
                                side,
                                &beam.nodes,
                                &stations,
                                &built.surfaces,
                            );
                            tail_beams.push((side, beam.nodes));
                        }
                        g.add_items(
                            &self.items_on(&[MassAttachment::HorizontalTail]),
                            &tail_beams,
                            half_factor,
                        );
                    }
                }
                None => g.notes.push(format!(
                    "{tail_name}: Deck nicht gerechnet, nicht im Modell"
                )),
            }
        }
        tail_root
    }

    /// The fuselage beam with the wing and the horizontal surface on it, the
    /// masses of the fuselage and the vertical tail.
    fn fuselage(
        &self,
        g: &mut Generator,
        wing: &WingBeams,
        tail_root: Option<usize>,
    ) -> Result<FuselageBeam, String> {
        let StickInput { runs, project, .. } = *self;
        let stations = fuselage_stations(runs);
        let fuselage = project
            .components
            .fuselage
            .as_ref()
            .filter(|_| !stations.is_empty());
        if project.components.fuselage.is_some() && fuselage.is_none() {
            g.notes
                .push("Rumpf: keine gerechneten Querschnitte, nicht im Modell".into());
        }
        let Some(fuselage) = fuselage else {
            if tail_root.is_some() {
                let tail_name = self.project.horizontal_surface_role().label();
                g.notes.push(format!(
                    "{tail_name} ohne Rumpf nicht verbunden: nicht im Modell"
                ));
                return Err(format!(
                    "{tail_name} ohne Rumpf: keine Verbindung zum Flügel"
                ));
            }
            return Ok(FuselageBeam::default());
        };
        let (x_start, x_end) = fuselage.x_range_m().ok_or("Rumpf: keine Umrisstabellen")?;
        let breaks = self.fuselage_breaks(g, fuselage, &stations, wing, tail_root);
        let xs = grid(x_start, x_end, &breaks);
        let beam = self.fuselage_beam(g, fuselage, &stations, &xs);
        // the wing on its fittings (carry-through), else its root rides on
        // the fuselage node at its x like the tail root
        self.wing_fittings(g, wing, &beam.nodes);
        let wing_junction = wing.fitting_points.is_empty().then_some(wing.root);
        for root in [wing_junction, tail_root].into_iter().flatten() {
            let x = g.model.nodes[root].position_m[0];
            let independent = g.nearest_node_in_x(x, &beam.nodes);
            g.model.rigid_links.push(RigidLink {
                independent,
                dependent: root,
            });
        }
        self.fuselage_masses(g, &beam.nodes);
        Ok(beam)
    }

    /// Breaks of the fuselage grid [m]: the computed sections, the junctions
    /// of the other components and the ends of the structure.
    fn fuselage_breaks(
        &self,
        g: &Generator,
        fuselage: &Fuselage,
        stations: &[Station],
        wing: &WingBeams,
        tail_root: Option<usize>,
    ) -> Vec<f64> {
        let StickInput {
            project, derived, ..
        } = *self;
        let mut breaks: Vec<f64> = stations.iter().map(|s| s.coordinate_m).collect();
        let mut junctions = if wing.fitting_points.is_empty() {
            vec![g.model.nodes[wing.root].position_m[0]]
        } else {
            wing.fitting_points.iter().map(|f| f.point_m[0]).collect()
        };
        if let Some(root) = tail_root {
            junctions.push(g.model.nodes[root].position_m[0]);
        }
        // the fin root on its shear-centre line (node of the junction)
        if let Some((fin, fraction)) = project
            .components
            .vertical_tail
            .as_ref()
            .filter(|fin| fin.wing_tips().is_none())
            .zip(derived.vertical_tail_surface.as_ref())
            .map(|(f, g)| (f, g.shear_center_offset_at(0.0) / g.chord_at(0.0).0))
        {
            let (chord, x_le) = fin.chord_at(0.0);
            let root_x = fin.placement.map_or(0.0, |p| p.root_leading_edge_x_m);
            junctions.push(root_x + x_le + fraction * chord);
        }
        // the start of the fuselage structure (firewall) is a node: the
        // shell mass begins there
        // (and so is its end ahead of the tail: engine compartment of a
        // pusher)
        if project.mass_breakdown.is_some() {
            if let Some(range) = crate::project::masses::fuselage_structure_range(project) {
                junctions.push(range.start_m);
                if fuselage
                    .x_range_m()
                    .is_some_and(|(_, tail)| range.end_m < tail)
                {
                    junctions.push(range.end_m);
                }
            }
        }
        // a junction next to a computed section rides on the section node
        // (no millimetre element, the section keeps its node)
        for x in junctions {
            if stations
                .iter()
                .all(|s| (s.coordinate_m - x).abs() >= MIN_BREAK_DISTANCE_M)
            {
                breaks.push(x);
            }
        }
        breaks
    }

    /// Nodes and elements of the fuselage at the stations `xs` (still
    /// without mass).
    fn fuselage_beam(
        &self,
        g: &mut Generator,
        fuselage: &Fuselage,
        stations: &[Station],
        xs: &[f64],
    ) -> FuselageBeam {
        let StickInput {
            runs, half_factor, ..
        } = *self;
        let mut fuselage_nodes = Vec::new();
        let mut fuselage_outline = Vec::new();
        g.notes.push(format!(
            "Rumpf: Steifigkeiten aus {} Querschnitt(en) x = {:.2} … {:.2} m, davor/dahinter konstant fortgesetzt, dazwischen linear",
            stations.len(),
            stations[0].coordinate_m,
            stations[stations.len() - 1].coordinate_m
        ));
        g.notes.extend(shear_note("Rumpf", stations));
        // open sections in a canopy cutout: GJ_eq of the side-wall couple
        let mut bays: Vec<(f64, f64)> = runs
            .iter()
            .filter(|r| r.deck.kind == ComponentKind::FuselageSegment)
            .flat_map(|r| r.output.sections.iter())
            .filter(|s| matches!(s.run, SectionRun::FuselageVertical))
            .filter_map(|s| {
                let w = s.solution.as_ref()?.cutout_walls.as_ref()?;
                Some((s.position_m, w.torsional_stiffness_n_m2))
            })
            .collect();
        bays.sort_by(|a, b| a.0.total_cmp(&b.0));
        if !bays.is_empty() {
            g.notes.push(format!(
                "Rumpf: offene Querschnitte im Ausschnitt ({}): Torsionssteifigkeit GJ_eq = b² L / (c_l + c_r), c = L³/(12 EI) + L/(G A) aus der Differenzbiegung der Seitenwände zwischen den Feldspanten statt Saint-Venant",
                bays.iter()
                    .map(|(x, gj)| format!("x = {x:.3} m: {gj:.3e} N m²"))
                    .collect::<Vec<_>>()
                    .join(", ")
            ));
        }
        for &x in xs {
            // beam on the neutral axis of the computed sections; Ramanujan's
            // perimeter of the elliptic section; the shell mass stays at
            // the middle of the side outline (offset from the beam)
            let (perimeter, axes_squared, outline_z) =
                crate::project::masses::fuselage_section(fuselage, x);
            let z = fuselage_beam_z(fuselage, stations, x);
            fuselage_outline.push((
                perimeter,
                FUSELAGE_GYRATION_FACTOR * axes_squared,
                outline_z - z,
            ));
            let source = section_source(stations, x, &g.deck_names);
            let node = g.add_node([x, 0.0, z], StickComponent::Fuselage, x, Some(source));
            fuselage_nodes.push(node);
        }
        for k in 0..xs.len() - 1 {
            let section = |x: f64| {
                let mut s = station_at(stations, x).section;
                s.scale_stiffness(half_factor);
                // fuselage section x lateral (+y global), y up; local axes
                // e_x = +x, e_y = +y, e_z = +z: the product stays
                s
            };
            g.model.beams.push(BeamElement {
                node_a: fuselage_nodes[k],
                node_b: fuselage_nodes[k + 1],
                up: GLOBAL_UP,
                section_a: section(xs[k]),
                section_b: section(xs[k + 1]),
            });
        }
        FuselageBeam {
            nodes: fuselage_nodes,
            outline: fuselage_outline,
        }
    }

    /// Fittings of the wing carry-through between the wing beams and the
    /// fuselage nodes.
    fn wing_fittings(&self, g: &mut Generator, placed_wing: &WingBeams, fuselage_nodes: &[usize]) {
        let wing = &self.project.components.wing;
        let WingBeams {
            beams: wing_beams,
            fitting_points,
            carry_through_y,
            ..
        } = placed_wing;
        let stiffness = |main: bool| {
            wing.carry_through.as_ref().and_then(|c| {
                if main {
                    c.main_fitting_stiffness_n_per_m
                } else {
                    c.rear_fitting_stiffness_n_per_m
                }
            })
        };
        let directions_of = wing
            .carry_through
            .clone()
            .unwrap_or_default()
            .fitting_directions();
        let letters = |d: &[FittingDirection]| -> String { d.iter().map(|a| a.letter()).collect() };
        let listed = |d: &[FittingDirection]| -> String {
            d.iter().map(|a| a.letter()).collect::<Vec<_>>().join(", ")
        };
        for (side, wing_nodes) in wing_beams {
            for point in fitting_points {
                // the node at the fuselage side (a break of the wing grid;
                // the nearest one if it merged with a section station)
                let Some(&box_node) = wing_nodes.iter().min_by(|&&a, &&b| {
                    let off = |n: usize| {
                        (g.model.nodes[n].position_m[1] - side * carry_through_y.unwrap_or(0.0))
                            .abs()
                    };
                    off(a).total_cmp(&off(b))
                }) else {
                    continue;
                };
                let fuselage_node = g.nearest_node_in_x(point.point_m[0], fuselage_nodes);
                let at = [point.point_m[0], side * point.point_m[1], point.point_m[2]];
                let axes = &directions_of[usize::from(!point.main)];
                let directions: Vec<[f64; 3]> = axes.iter().map(|a| a.unit()).collect();
                let label = letters(axes);
                g.model.fittings.push(modal::Fitting {
                    node_a: box_node,
                    node_b: fuselage_node,
                    point_m: at,
                    directions,
                    stiffness_n_per_m: stiffness(point.main),
                });
                g.fittings.push(StickFitting {
                    frame: point.frame.clone(),
                    box_node,
                    fuselage_node,
                    point_m: at,
                    directions: label,
                    stiffness_n_per_m: stiffness(point.main),
                });
            }
        }
        if !fitting_points.is_empty() {
            g.notes.push(format!(
                "Flügel-Durchgang: Kasten bis y = ±{:.3} m mit dem Wurzelquerschnitt, Beschläge an {} \
                 (Hauptholm {}; Hilfsholm {}; {})",
                carry_through_y.unwrap_or(0.0),
                fitting_points
                    .iter()
                    .map(|f| format!("{} x = {:.3} m", f.frame, f.point_m[0]))
                    .collect::<Vec<_>>()
                    .join(", "),
                listed(&directions_of[0]),
                listed(&directions_of[1]),
                if wing
                    .carry_through
                    .as_ref()
                    .is_some_and(|c| c.main_fitting_stiffness_n_per_m.is_some()
                        || c.rear_fitting_stiffness_n_per_m.is_some())
                {
                    "Federn"
                } else {
                    "starr"
                }
            ));
        }
    }

    /// Mass items (or concentrated masses) of the fuselage and the vertical
    /// tail on it.
    fn fuselage_masses(&self, g: &mut Generator, fuselage_nodes: &[usize]) {
        let StickInput {
            built,
            runs,
            project,
            derived,
            half_factor,
            sides,
            ..
        } = *self;
        // mass items (breakdown) or the concentrated masses (regulation
        // input), and the rudder
        let fuselage_beams: Vec<(f64, Vec<usize>)> = sides
            .iter()
            .map(|&side| (side, fuselage_nodes.to_vec()))
            .collect();
        g.add_items(
            &self.items_on(&[MassAttachment::Fuselage, MassAttachment::VerticalTail]),
            &fuselage_beams,
            half_factor,
        );
        let concentrated = project
            .load_cases
            .regulation
            .as_ref()
            .filter(|_| project.mass_breakdown.is_none())
            .map(|r| r.concentrated_masses.clone())
            .unwrap_or_default();
        for (i, c) in concentrated.iter().enumerate() {
            let path = format!("load_cases.regulation.concentrated_masses[{i}].at");
            let Ok(x) = derived.point_x_m(&c.at, &path) else {
                g.notes.push(format!(
                    "Einzelmasse {}: Lage unbekannt, nicht im Modell",
                    c.name
                ));
                continue;
            };
            let z = match &c.at {
                ValueRef::Name(name) => derived.points.get(name).map_or(0.0, |p| p.z_m),
                ValueRef::Value(_) => 0.0,
            };
            g.add_point_mass(
                &c.name,
                half_factor * c.mass_kg,
                [x, 0.0, z],
                fuselage_nodes,
            );
        }
        if let Some((fin, placement)) = project
            .components
            .vertical_tail
            .as_ref()
            .zip(derived.vertical_tail.as_ref())
            .filter(|(fin, _)| fin.wing_tips().is_none())
        {
            g.vertical_tail(
                fin,
                placement,
                derived.vertical_tail_surface.as_ref(),
                runs,
                &[(1.0, fuselage_nodes.to_vec())],
                half_factor,
                &built.surfaces,
                project.finish_areal_mass_kg_per_m2(MassAttachment::VerticalTail),
            );
        }
    }

    /// The distributed fuselage mass: the fuselage structure of the mass
    /// breakdown, else the remainder of the mass case; without a fuselage
    /// a point mass at the wing root. Returns the mass of both halves on the
    /// fuselage beam [kg].
    fn fuselage_mass(
        &self,
        g: &mut Generator,
        beam: &FuselageBeam,
        wing_root: usize,
    ) -> Result<Option<f64>, String> {
        let StickInput {
            project,
            derived,
            mass_case,
            cg_x,
            half_factor,
            ..
        } = *self;
        let (placed, placed_cg) = g.model.mass_properties().map_err(|e| e.to_string())?;
        // breakdown: its fuselage structure, weighted to the CG required by an
        // entered empty CG (else proportional to the perimeter alone)
        let structure = derived.mass_breakdown.as_ref().map(|b| {
            (
                b.fuselage_structure_kg,
                b.fuselage_structure_target_x_m,
                b.fuselage_structure_cg_m.map_or(cg_x, |p| p[0]),
            )
        });
        let (remainder, remainder_x, ramp) = match structure {
            Some((kg, target, x)) => {
                if kg < 0.0 {
                    g.notes.push(format!(
                        "Rumpfstruktur der Massenaufstellung negativ ({kg:.1} kg): nicht im Modell"
                    ));
                }
                (
                    half_factor * kg.max(0.0),
                    target.unwrap_or(x),
                    target.is_some(),
                )
            }
            None => {
                let target = half_factor * mass_case.mass_kg;
                let remainder = target - placed;
                if remainder < 0.0 {
                    g.notes.push(format!(
                    "Massenfall {}: modellierte Massen ({:.1} kg) größer als die Gesamtmasse ({:.1} kg); keine Restmasse",
                    mass_case.name,
                    placed / half_factor,
                    mass_case.mass_kg
                ));
                }
                let remainder = remainder.max(0.0);
                let remainder_x = if remainder > 0.0 {
                    (target * cg_x - placed * placed_cg[0]) / remainder
                } else {
                    cg_x
                };
                (remainder, remainder_x, true)
            }
        };
        // the fuselage finish of the breakdown (distributed with the shell)
        let fuselage_finish_kg = derived
            .mass_breakdown
            .as_ref()
            .and_then(|b| b.finish.as_ref())
            .and_then(|f| f.components.iter().find(|c| c.component == "fuselage"))
            .map_or(0.0, |c| c.mass_kg);
        let structure_range = structure
            .is_some()
            .then(|| crate::project::masses::fuselage_structure_range(project))
            .flatten();
        let mut fuselage_mass_kg = None;
        if !beam.nodes.is_empty() {
            let mass = FuselageShellMass {
                remainder,
                remainder_x,
                ramp,
                finish_kg: fuselage_finish_kg,
                structure_range,
            };
            fuselage_mass_kg = Some(self.fuselage_shell_mass(g, beam, &mass));
        } else if remainder > 0.0 {
            // no fuselage: the remainder as a point mass at the wing root
            let root = g.model.nodes[wing_root].position_m;
            g.add_point_mass(
                if structure.is_none() {
                    "Restmasse"
                } else {
                    "Rumpfstruktur"
                },
                remainder,
                [remainder_x, 0.0, root[2]],
                &[wing_root],
            );
            g.notes.push(format!(
                "ohne Rumpf: {} {:.1} kg als Punktmasse an der Flügelwurzel",
                if structure.is_none() {
                    "Restmasse"
                } else {
                    "Rumpfstruktur"
                },
                remainder / half_factor
            ));
        }
        if structure.is_some() {
            if let Ok((model_mass, _)) = g.model.mass_properties() {
                let model_mass = model_mass / half_factor;
                if (model_mass - mass_case.mass_kg).abs()
                    > crate::project::masses::MASS_SUM_TOLERANCE_KG
                {
                    g.notes.push(format!(
                    "Massenfall {}: Modellmasse {model_mass:.1} kg ≠ Masse des Massenfalls {:.1} kg (Massenaufstellung prüfen)",
                    mass_case.name, mass_case.mass_kg
                ));
                }
            }
        }
        Ok(fuselage_mass_kg)
    }

    /// Spreads the mass of the fuselage shell over its elements; the mass of
    /// both halves [kg].
    fn fuselage_shell_mass(
        &self,
        g: &mut Generator,
        beam: &FuselageBeam,
        mass: &FuselageShellMass,
    ) -> f64 {
        let StickInput {
            mass_case,
            half_factor,
            ..
        } = *self;
        let FuselageBeam {
            nodes: beam_nodes,
            outline,
        } = beam;
        let &FuselageShellMass {
            remainder,
            remainder_x,
            ramp,
            finish_kg: fuselage_finish_kg,
            structure_range,
        } = mass;
        let xs: Vec<f64> = beam_nodes
            .iter()
            .map(|&n| g.model.nodes[n].position_m[0])
            .collect();
        // the structure of the breakdown lies outside the engine
        // compartment (the engine group covers mount and cowling): zero
        // weight outside the nodes nearest to its range; the remainder of
        // a mass case without a breakdown spans the whole length
        let nearest = |x: f64| {
            (0..xs.len())
                .min_by(|&i, &j| (xs[i] - x).abs().total_cmp(&(xs[j] - x).abs()))
                .expect("fuselage nodes")
        };
        let first = structure_range.map_or(0, |r| nearest(r.start_m));
        let last = structure_range.map_or(xs.len() - 1, |r| nearest(r.end_m).max(first));
        let perimeter: Vec<f64> = outline.iter().map(|o| o.0).collect();
        let inside = if ramp {
            crate::project::masses::fuselage_weights(
                &xs[first..=last],
                &perimeter[first..=last],
                remainder_x,
            )
        } else {
            perimeter[first..=last].to_vec()
        };
        let weights: Vec<f64> = std::iter::repeat_n(0.0, first)
            .chain(inside)
            .chain(std::iter::repeat_n(0.0, xs.len() - 1 - last))
            .collect();
        // weights at both ends of element k (none outside `first` …
        // `last`: a step)
        let element_weights = |k: usize| {
            if k < first || k >= last {
                [0.0, 0.0]
            } else {
                [weights[k], weights[k + 1]]
            }
        };
        // mass per length at the nodes: weights scaled to the remainder
        let integral: f64 = (0..xs.len() - 1)
            .map(|k| {
                let [wa, wb] = element_weights(k);
                0.5 * (wa + wb) * (xs[k + 1] - xs[k])
            })
            .sum();
        let scale = if integral > 0.0 {
            remainder / integral
        } else {
            0.0
        };
        // the exterior finish of the fuselage: the same shell, not
        // weighted to an entered empty CG
        let finish_kg = half_factor * fuselage_finish_kg;
        let shell_integral: f64 = (first..last)
            .map(|k| 0.5 * (perimeter[k] + perimeter[k + 1]) * (xs[k + 1] - xs[k]))
            .sum();
        let finish_scale = if finish_kg > 0.0 && shell_integral > 0.0 {
            finish_kg / shell_integral
        } else {
            0.0
        };
        let element_finish = |k: usize| {
            if k < first || k >= last {
                [0.0, 0.0]
            } else {
                [perimeter[k], perimeter[k + 1]].map(|p| finish_scale * p)
            }
        };
        let fuselage_beams: Vec<usize> = (0..g.model.beams.len())
            .filter(|&b| g.components[g.model.beams[b].node_a] == StickComponent::Fuselage)
            .collect();
        for (k, &b) in fuselage_beams.iter().enumerate() {
            // weights per x; mass per beam length = per x times dx/ds
            let per_length = match g.model.beam_axes(b) {
                Ok((_, length)) => (xs[k + 1] - xs[k]).abs() / length,
                Err(_) => 0.0,
            };
            let [wa, wb] = element_weights(k);
            let [fa, fb] = element_finish(k);
            let beam = &mut g.model.beams[b];
            for (section, node, w, f) in [
                (&mut beam.section_a, k, wa, fa),
                (&mut beam.section_b, k + 1, wb, fb),
            ] {
                section.mass_kg_per_m = (scale * w + f) * per_length;
                section.mass_offset_z_m = outline[node].2;
                section.torsional_inertia_kg_m = section.mass_kg_per_m * outline[node].1;
            }
        }
        if finish_kg > 0.0 {
            g.notes.push(format!(
                "Rumpf: Lackierung {fuselage_finish_kg:.1} kg (nichttragend) wie die Schale verteilt, ohne Gewichtung"
            ));
        }
        let structure_span = |a: f64, b: f64| {
            structure_range.map_or_else(|| "über die ganze Länge".to_string(), |r| r.describe(a, b))
        };
        g.notes.push(if self.derived.mass_breakdown.is_none() {
            format!(
                "Rumpf: Restmasse {:.1} kg (Massenfall {} abzüglich aller modellierten Massen) längs verteilt proportional zum Umfang, linear gewichtet auf den Schwerpunkt des Massenfalls (keine Massenaufstellung im Projekt)",
                remainder / half_factor,
                mass_case.name
            )
        } else if ramp {
            format!(
                "Rumpf: Rumpfstruktur {:.1} kg aus der Massenaufstellung (Leermasse abzüglich aller modellierten Posten) {} längs verteilt proportional zum Umfang, linear gewichtet auf ihren Schwerpunkt x = {remainder_x:.3} m (aus dem eingegebenen Leermassenschwerpunkt)",
                remainder / half_factor,
                structure_span(xs[first], xs[last])
            )
        } else {
            format!(
                "Rumpf: Rumpfstruktur {:.1} kg aus der Massenaufstellung (Leermasse abzüglich aller modellierten Posten) {} längs verteilt proportional zum Umfang",
                remainder / half_factor,
                structure_span(xs[first], xs[last])
            )
        });
        (remainder + finish_kg) / half_factor
    }

    /// Constraints of a half model on the plane of symmetry.
    fn plane_of_symmetry(&self, g: &mut Generator) {
        let fixed: &[usize] = match self.half {
            HalfModel::Symmetric => &[1, 3, 5],
            _ => &[0, 2, 4],
        };
        // dependent nodes of the junctions follow their fuselage node (a
        // constraint on them would be redundant, NASTRAN rejects it); the
        // hinged nodes keep their own DOFs (rotations, a free translation)
        // and take the constraints on those
        let dependent: Vec<usize> = g.model.rigid_links.iter().map(|l| l.dependent).collect();
        let own_dofs = |node: usize| -> std::ops::Range<usize> {
            match g.model.hinge_links.iter().find(|l| l.dependent == node) {
                Some(l) if l.translation != HingeTranslation::Free => {
                    FIRST_ROTATION_DOF..DOFS_PER_NODE
                }
                _ => 0..DOFS_PER_NODE,
            }
        };
        let mut constraints = Vec::new();
        for node in 0..g.model.nodes.len() {
            if g.model.nodes[node].position_m[1].abs() < MIRROR_TOLERANCE_M
                && !dependent.contains(&node)
            {
                let own = own_dofs(node);
                for &dof in fixed.iter().filter(|d| own.contains(d)) {
                    constraints.push((node, dof));
                }
            }
        }
        g.model.constraints.extend(constraints);
    }

    /// Note when the centre of gravity of the model is off the mass case.
    fn center_of_gravity_note(&self, g: &mut Generator) {
        let cg_x = self.cg_x;
        if let Ok((_, cg)) = g.model.mass_properties() {
            if (cg[0] - cg_x).abs() > CG_DEVIATION_NOTE_M {
                g.notes.push(format!(
                "Schwerpunkt des Modells x = {:.3} m weicht vom Massenfall ({cg_x:.3} m) ab: {}",
                cg[0],
                if self.derived.mass_breakdown.is_some() {
                    "Verteilung der Bauteilmassen im Modell (Querschnitte) gegenüber der Massenaufstellung"
                } else {
                    "Restmasse reicht nicht aus"
                }
            ));
            }
        }
    }
}

/// Build the stick model of a project with its computed decks.
pub fn build_model(
    built: &Built,
    runs: &[DeckRun],
    options: &ModesOptions,
) -> Result<StickModel, String> {
    let mut input = StickInput::new(built, runs, options)?;
    let surface_model = options
        .control_surfaces
        .or(built.project.modes.as_ref().map(|m| m.control_surfaces))
        .unwrap_or_default();
    let mut g = Generator {
        deck_names: runs.iter().map(|r| r.deck.deck_name.clone()).collect(),
        surface_model,
        nodes_at_supports: options.nodes_at_supports
            || surface_model == ControlSurfaceModel::Hinged,
        symmetric_half: options.half == HalfModel::Symmetric,
        antisymmetric_half: options.half == HalfModel::Antisymmetric,
        ..Default::default()
    };
    g.model.mass_formulation = options.mass_formulation;
    input.case_items = input.placed_items(&mut g);
    let wing = input.wing(&mut g)?;
    let tail_root = input.horizontal_tail(&mut g);
    let fuselage = input.fuselage(&mut g, &wing, tail_root)?;
    let fuselage_mass_kg = input.fuselage_mass(&mut g, &fuselage, wing.root)?;
    if options.half != HalfModel::Full {
        input.plane_of_symmetry(&mut g);
    }
    input.center_of_gravity_note(&mut g);
    Ok(StickModel {
        model: g.model,
        components: g.components,
        node_info: g.node_info,
        masses: g.masses,
        fuselage_mass_kg,
        mass_case: input.mass_case.name.clone(),
        notes: g.notes,
        control_surface_model: surface_model,
        control_surfaces: g.control_surfaces,
        hinges: g.hinges,
        springs: g.springs,
        fittings: g.fittings,
    })
}
