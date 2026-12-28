//! Generation of the component decks from a project.
//!
//! Every component deck is an ordinary input document (and `.dat` deck):
//! the shared and derived quantities are written into the cards where the
//! program expects them. The decks are derived artefacts: their header says
//! so, and they are regenerated rather than edited.

use super::carry_through;
use super::derive::*;
pub use super::layup::structure_with_materials;
use super::loads::{ResolvedFuselageCase, ResolvedLoads, ResolvedTailCase, ResolvedWingCase};
use super::model::*;
use super::window_row;
use crate::aero::cards::ORIGINAL_MAX_DISTRIBUTIONS;
use crate::consts::{G0, PI};
use crate::input::json as input;
use crate::input::json::{
    AlphaPoint, InputDocument, InputError, PositionPoint, SpanValue, StationSpacing, Step, Symmetry,
};
use crate::section::fuselage::POST_STIFFNESS_CARD_UNIT;

/// Width of the ramps at the ends of the fuel distribution [m]: the
/// ballast mass is a trapezoidal sum over the corner points, so a step in
/// the mass per length needs two points; a jump with equal y would be
/// smeared. 1 mm is the card resolution ([`LENGTH_DECIMALS`]): smaller
/// values round to a zero-width ramp, larger ones move fuel outside the
/// tank (see [`super::checks::FUEL_MASS_TOLERANCE`]).
pub const FUEL_RAMP_WIDTH_M: f64 = 0.001;

/// Resolution of the fuel mass per length on the BALL card [decimals of
/// kg/m] (0.1 kg/m): the rounding error stays below the
/// [`super::checks::FUEL_MASS_TOLERANCE`] for real tanks.
pub const FUEL_MASS_PER_LENGTH_DECIMALS: usize = 1;

/// Unit tail load of the horizontal-tail deck [N]. Chosen by the port: the
/// deck mass weighs this much, so the load factor N of a LAST card is the
/// tail load in kN. Changing it changes the meaning of N on every
/// generated tail LAST card.
pub const TAIL_UNIT_LOAD_N: f64 = 1000.0;

/// Unit load of the fin deck [N]. The fin deck is the fin planform
/// mirrored at its root (the fuselage as a reflection plane), so the deck
/// lift of both halves is twice the fin load; with a deck mass weighing
/// 2 kN the load factor N of a fin LAST card is the fin side force in kN.
/// Changing it changes the meaning of N on every generated fin LAST card.
pub const FIN_UNIT_LOAD_N: f64 = 2.0 * TAIL_UNIT_LOAD_N;

/// Resolution of the tail unit mass [decimals of kg] (1 g of the
/// 1000 N / g0 = 101.972 kg unit mass).
pub const TAIL_UNIT_MASS_DECIMALS: usize = 3;

/// Resolution of the tail load on the LAST card [decimals of kN]
/// (0.1 N).
pub const TAIL_LOAD_KN_DECIMALS: usize = 4;

/// First alpha-distribution number of ALS/ALA cards [-]: number 1 is the
/// base distribution of the UMR card (card format, docs/CARDS.md), the
/// cards count on from 2.
const FIRST_DISTRIBUTION_NUMBER: i64 = 2;

/// Tail cases (one ALS distribution each) per planform block [-]: the
/// original allows 15 distributions per planform (base distribution + 14
/// ALS, the 16th stops it), so the tail cases are split into blocks of 14,
/// each starting with a new UMRA.
pub const TAIL_CASES_PER_BLOCK: usize = ORIGINAL_MAX_DISTRIBUTIONS - 1;

/// Kind of a generated deck.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, schemars::JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum ComponentKind {
    Wing,
    HorizontalTail,
    VerticalTail,
    FuselageSegment,
}

impl ComponentKind {
    /// German label (GUI, listing).
    pub fn label(self) -> &'static str {
        match self {
            ComponentKind::Wing => "Flügel",
            ComponentKind::HorizontalTail => "Höhenleitwerk",
            ComponentKind::VerticalTail => "Seitenleitwerk",
            ComponentKind::FuselageSegment => "Rumpf",
        }
    }

    /// German label with the role of the horizontal surface: "Canard",
    /// "V-Leitwerk" instead of "Höhenleitwerk".
    pub fn label_with_role(self, role: HorizontalSurfaceRole) -> &'static str {
        match self {
            ComponentKind::HorizontalTail => role.label(),
            _ => self.label(),
        }
    }

    /// Key of the component ("wing", "horizontal_tail", "vertical_tail";
    /// fuselage segments: "fuselage").
    pub fn key(self) -> &'static str {
        match self {
            ComponentKind::Wing => "wing",
            ComponentKind::HorizontalTail => "horizontal_tail",
            ComponentKind::VerticalTail => "vertical_tail",
            ComponentKind::FuselageSegment => "fuselage",
        }
    }

    /// The lifting surface of the deck; None for a fuselage segment.
    pub fn parent(self) -> Option<ParentComponent> {
        ParentComponent::from_key(self.key())
    }
}

/// A generated component deck.
#[derive(Clone, Debug)]
pub struct ComponentDeck {
    pub kind: ComponentKind,
    /// Segment name for fuselage decks, else the component name.
    pub name: String,
    /// File name stem.
    pub deck_name: String,
    pub document: InputDocument,
}

/// Step types allowed in `structure` of a lifting surface.
const SURFACE_STRUCTURE_STEPS: &[&str] = &["PROF", "LIVT", "SCHA", "STEG", "EINT", "STRT", "BIEG"];
/// Step types allowed in `structure` of a control surface (the stations
/// are generated along the surface).
const CONTROL_SURFACE_STRUCTURE_STEPS: &[&str] = &["PROF", "LIVT", "SCHA", "STEG", "EINT"];
/// Step types allowed in `structure` of a fuselage segment.
const FUSELAGE_STRUCTURE_STEPS: &[&str] = &["SCHA", "STEG", "EINT"];

/// Check the step types of a structure list.
pub fn check_structure(steps: &[Step], allowed: &[&str], path: &str, errors: &mut Vec<InputError>) {
    for (i, step) in steps.iter().enumerate() {
        let card = step.card_name().unwrap_or("raw");
        if !allowed.contains(&card) {
            errors.push(InputError::new(
                format!("{path}[{i}]"),
                format!(
                    "step \"{card}\" is not allowed here (allowed: {}); shared data (materials, masses, loads) comes from the project",
                    allowed.join(", ")
                ),
            ));
        }
    }
}

/// Structure checks of all components.
pub fn check_structures(project: &Project, errors: &mut Vec<InputError>) {
    let components = &project.components;
    check_structure(
        &components.wing.structure,
        SURFACE_STRUCTURE_STEPS,
        "components.wing.structure",
        errors,
    );
    if let Some(tail) = &components.horizontal_tail {
        check_structure(
            &tail.structure,
            SURFACE_STRUCTURE_STEPS,
            "components.horizontal_tail.structure",
            errors,
        );
    }
    if let Some(fin) = &components.vertical_tail {
        check_structure(
            &fin.structure,
            SURFACE_STRUCTURE_STEPS,
            "components.vertical_tail.structure",
            errors,
        );
    }
    for (parent, surfaces) in components.control_surface_lists() {
        for (i, surface) in surfaces.iter().enumerate() {
            check_structure(
                &surface.structure,
                CONTROL_SURFACE_STRUCTURE_STEPS,
                &format!(
                    "components.{}.control_surfaces[{i}].structure",
                    parent.key()
                ),
                errors,
            );
        }
    }
    if let Some(fuselage) = &components.fuselage {
        for (i, segment) in fuselage.segments.iter().enumerate() {
            check_structure(
                &segment.structure,
                FUSELAGE_STRUCTURE_STEPS,
                &format!("{}.structure", segment.input_path(i)),
                errors,
            );
        }
    }
}

/// Header comment of a generated deck.
fn header(project: &Project, source: &str, what: &str) -> Vec<String> {
    let rule = "=".repeat(72);
    let mut lines = vec![
        rule.clone(),
        format!("{}: {what}", project.name),
        format!("GENERATED from project {source} by `mulabit project build`."),
        "DO NOT EDIT: change the project file and build again.".to_string(),
    ];
    for line in &project.description {
        lines.extend(wrap(line, COMMENT_COLUMNS));
    }
    lines.push(rule);
    lines
}

/// Width of a comment text on a card [characters]: 80 columns without the
/// "C " in front and the last two.
pub(crate) const COMMENT_COLUMNS: usize = 76;

/// Wrap a text line at word boundaries.
pub(crate) fn wrap(text: &str, width: usize) -> Vec<String> {
    let mut lines = Vec::new();
    let mut line = String::new();
    for word in text.split_whitespace() {
        if !line.is_empty() && line.len() + 1 + word.len() > width {
            lines.push(std::mem::take(&mut line));
        }
        if !line.is_empty() {
            line.push(' ');
        }
        line.push_str(word);
    }
    if !line.is_empty() || lines.is_empty() {
        lines.push(line);
    }
    lines
}

/// Points of a control-surface distribution: 0 outside [y0, y1], `angle`
/// inside (jumps as two points with the same y).
fn surface_points(surface: &ControlSurface, angle_deg: f64, half_span_m: f64) -> Vec<AlphaPoint> {
    let point = |y_m: f64, alpha_deg: f64| AlphaPoint { y_m, alpha_deg };
    let mut points = Vec::new();
    if surface.y_start_m > 0.0 {
        points.push(point(0.0, 0.0));
        points.push(point(surface.y_start_m, 0.0));
    }
    points.push(point(surface.y_start_m, angle_deg));
    points.push(point(surface.y_end_m, angle_deg));
    if surface.y_end_m < half_span_m {
        points.push(point(surface.y_end_m, 0.0));
        points.push(point(half_span_m, 0.0));
    }
    points
}

/// [`surface_points`] as (y, angle) pairs (lifting-line model of the
/// V-tail panels).
pub(crate) fn deflection_polygon(
    surface: &ControlSurface,
    angle_deg: f64,
    half_span_m: f64,
) -> Vec<(f64, f64)> {
    surface_points(surface, angle_deg, half_span_m)
        .iter()
        .map(|p| (p.y_m, p.alpha_deg))
        .collect()
}

/// Resolution of the V-tail distributions in the deck: stations [decimals
/// of m] and angles [decimals of deg]. 0.1 mm and 0.0001 deg keep the
/// circulation of the panel far inside the accuracy of the load card.
const PANEL_STATION_DECIMALS: usize = 4;
/// See [`PANEL_STATION_DECIMALS`].
const PANEL_ANGLE_DECIMALS: usize = 4;
/// Last point of the first of the two polygons of a V-tail distribution:
/// the 16 Multhopp stations of a panel exceed the corner points of one ALS
/// card, so each polygon covers half of them and ends with zero at the
/// first station of the other one; their sum is the distribution.
const PANEL_POLYGON_SPLIT: usize = 8;

/// The two ALS polygons of the opposite panel load
/// ([`super::regulation::v_tail::PanelModel::deck_correction`]).
fn panel_polygons(points: &[(f64, f64)], half_span_m: f64) -> [Vec<AlphaPoint>; 2] {
    let point = |y: f64, alpha: f64| AlphaPoint {
        y_m: round_decimals(y, PANEL_STATION_DECIMALS),
        alpha_deg: round_decimals(alpha, PANEL_ANGLE_DECIMALS) + 0.0,
    };
    let (inner, outer) = points.split_at(PANEL_POLYGON_SPLIT);
    let mut first: Vec<AlphaPoint> = inner.iter().map(|p| point(p.0, p.1)).collect();
    first.push(point(outer[0].0, 0.0));
    first.push(point(half_span_m, 0.0));
    let mut second = vec![point(0.0, 0.0), point(inner[inner.len() - 1].0, 0.0)];
    second.extend(outer.iter().map(|p| point(p.0, p.1)));
    // beyond the last station (0.995 b/2) constant
    second.push(point(half_span_m, outer[outer.len() - 1].1));
    [first, second]
}

/// ALS distributions of a tail case: the elevator; the opposite load of a
/// V-tail takes two more.
fn distribution_count(case: &ResolvedTailCase) -> usize {
    if case.panel.is_some() {
        3
    } else {
        1
    }
}

/// Shear-centre line (or any chord-fraction line) at the planform breaks.
fn chord_fraction_line(
    geometry: &SurfaceGeometry,
    fraction: f64,
    stations: &[f64],
) -> Vec<PositionPoint> {
    stations
        .iter()
        .map(|&y| {
            let (chord, x_le) = geometry.table_chord_at(y);
            PositionPoint {
                y_m: y,
                x_m: round_decimals(x_le + fraction * chord, LENGTH_DECIMALS),
            }
        })
        .collect()
}

/// Most points of the shear-centre line [-]: the card set stores 120 words.
const MAX_SHEAR_CENTER_POINTS: usize = 60;

/// Shear-centre line of a surface (LADA set 2): at the planform breaks
/// for a chord fraction, at its own knots and the other breaks for a
/// computed line.
fn shear_center_line(geometry: &SurfaceGeometry, breaks: &[f64]) -> Vec<PositionPoint> {
    match &geometry.shear_center {
        ShearCenterLine::ChordFraction(fraction) => {
            chord_fraction_line(geometry, *fraction, breaks)
        }
        ShearCenterLine::Computed { points } => {
            let with = |breaks: &[f64]| {
                let mut stations: Vec<f64> = breaks.to_vec();
                stations.extend(points.iter().map(|p| p.y_m));
                stations.sort_by(f64::total_cmp);
                stations.dedup_by(|a, b| (*a - *b).abs() < crate::tolerance::SAME_POSITION_M);
                stations
            };
            let mut stations = with(breaks);
            if let (true, [first, .., last]) = (stations.len() > MAX_SHEAR_CENTER_POINTS, breaks) {
                // the line is straight between its knots: the breaks inside
                // add nothing
                stations = with(&[*first, *last]);
            }
            stations
                .into_iter()
                .map(|y| PositionPoint {
                    y_m: y,
                    x_m: round_decimals(geometry.shear_center_x_at(y), SHEAR_CENTER_DECIMALS),
                })
                .collect()
        }
    }
}

/// Decimals of a computed shear-centre line [m]: finer than the other
/// lengths because the direction of the beam axis comes from neighbouring
/// points that can lie close together.
const SHEAR_CENTER_DECIMALS: usize = 5;

/// Span stations of the chord table (planform breaks).
fn planform_breaks(surface: &LiftingSurface) -> Vec<f64> {
    surface.planform.chord.iter().map(|p| p.y_m).collect()
}

/// MLTH step of a surface.
fn multhopp(surface: &LiftingSurface) -> Step {
    Step::Multhopp(input::Multhopp {
        comment: vec![format!(
            "MLTH: c = 1/2 dca/dalpha = {} * pi (lift slope {} * 2 pi)",
            surface.lift_slope_fraction_of_2pi, surface.lift_slope_fraction_of_2pi
        )],
        half_lift_slope_per_rad: Some(round_decimals(
            surface.lift_slope_fraction_of_2pi * PI,
            LIFT_SLOPE_DECIMALS,
        )),
        neutral_point_chord_fraction: surface.neutral_point_chord_fraction,
        // the sweep comes from the planform as point loads (`super::sweep`)
        sweep_deg: None,
        dat_lines: None,
    })
}

/// Maximum title length of UMR/UMRA [characters]: card columns 5-20, the
/// geometry data start in column 21.
pub(super) const PLANFORM_TITLE_LENGTH: usize = 16;
/// Maximum title length of LAST [characters]: card columns 5-30, the data
/// start in column 31.
pub const LOAD_CASE_TITLE_LENGTH: usize = 26;

/// A load-case title shortened to `max_length` characters by dropping
/// trailing words (e.g. the speed of "441 SLW 15 Grad Schieben VA"); a
/// single word too long is cut.
pub fn fitted_title(title: &str, max_length: usize) -> String {
    let mut words: Vec<&str> = title.split_whitespace().collect();
    while words.len() > 1 && words.join(" ").chars().count() > max_length {
        words.pop();
    }
    words.join(" ").chars().take(max_length).collect()
}

/// A title written after a blank (separates it from a 4-letter card
/// name) when it has room.
fn spaced_title(title: &str, max_length: usize) -> String {
    if title.chars().count() < max_length {
        format!(" {title}")
    } else {
        title.to_string()
    }
}

/// Planform step (UMR or UMRA; "UMR " already ends with a blank).
fn planform_step(surface: &LiftingSurface, change: bool, comment: Vec<String>) -> Step {
    let planform = input::Planform {
        comment,
        title: if change {
            spaced_title(&surface.title, PLANFORM_TITLE_LENGTH)
        } else {
            surface.title.clone()
        },
        geometry: Some(surface.planform.clone()),
        dat_lines: None,
    };
    if change {
        Step::PlanformChange(planform)
    } else {
        Step::Planform(planform)
    }
}

/// Ballast mass (both halves) of a BALL distribution: trapezoidal sum.
pub fn ballast_mass_kg(points: &[SpanValue]) -> f64 {
    2.0 * points
        .windows(2)
        .map(|w| 0.5 * (w[0].value + w[1].value) * (w[1].y_m - w[0].y_m))
        .sum::<f64>()
}

/// Spanwise width over which a mass item on the wing (e.g. the retracted
/// main gear) is spread on the BALL card [m]. The card has no point mass,
/// so the item becomes a narrow block of constant mass per length (with
/// the [`FUEL_RAMP_WIDTH_M`] ramps) centred at its y. 0.1 m is about a
/// wheel width and less than the usual output station step: shear and
/// bending outboard of the block are those of a point mass, inside the
/// block they vary linearly instead of jumping. Larger values smear the
/// inertia relief over more span, smaller ones raise the mass per length
/// (rounded to [`FUEL_MASS_PER_LENGTH_DECIMALS`]). Chosen for MULABIT.
pub const WING_ITEM_BLOCK_WIDTH_M: f64 = 0.1;

/// A piece of the wing ballast: mass per length polyline (y, kg/m) and
/// its local centre-of-gravity x as a function of y.
struct BallastPiece<'a> {
    points: Vec<(f64, f64)>,
    x_at: Box<dyn Fn(f64) -> f64 + 'a>,
}

impl BallastPiece<'_> {
    /// Mass per length at y (linear between the points, zero outside).
    fn mass_per_length(&self, y: f64) -> f64 {
        let (Some(first), Some(last)) = (self.points.first(), self.points.last()) else {
            return 0.0;
        };
        if y < first.0 || y > last.0 {
            return 0.0;
        }
        super::derive::interpolate(&self.points, y).unwrap_or(0.0)
    }
}

/// The BALL card of a wing mass case: the fuel of the tanks
/// ([`super::fuel::load`]) plus the mass items carried by the wing
/// ([`super::masses::wing_items_per_side`]) as blocks of
/// [`WING_ITEM_BLOCK_WIDTH_M`] at their x. Mass per length and centre of
/// gravity are given at the union of the corner points (both are linear
/// between them for the fuel; an item block is constant). None if there is
/// nothing to carry. `ground`: the ground cases (gear extended): without
/// the main-gear items (those with an `extended_position`, PKTL loads of
/// the case instead), and with the fuel corners of the flight card, so the
/// knots of the LADA line fit both cards.
pub(crate) fn wing_ballast(
    project: &Project,
    derived: &Derived,
    mass_case: usize,
    ground: bool,
) -> Option<input::Ballast> {
    let geometry = &derived.wing;
    let fuel_kg = project.mass_cases.get(mass_case)?.fuel_kg;
    let tanks = super::fuel::load(project, geometry, fuel_kg, true);
    let items = if ground {
        super::masses::wing_items_on_ground(project, derived, mass_case).0
    } else {
        super::masses::wing_items_per_side(project, derived, mass_case)
    };
    if items.is_empty() && tanks.is_empty() {
        return None;
    }
    let b2 = geometry.half_span_m;
    let root_x = geometry.placement.root_leading_edge_x_m;
    let mut pieces: Vec<BallastPiece> = Vec::new();
    for tank in &tanks {
        let (start, end) = (tank.y_start_m(), tank.y_end_m());
        let mut points = vec![(
            round_decimals(start - FUEL_RAMP_WIDTH_M, LENGTH_DECIMALS),
            0.0,
        )];
        points.extend(tank.points.iter().map(|p| (p[0], p[1])));
        points.push((
            round_decimals(end + FUEL_RAMP_WIDTH_M, LENGTH_DECIMALS),
            0.0,
        ));
        pieces.push(BallastPiece {
            points,
            x_at: Box::new(move |y| {
                let (chord, x_le) = geometry.table_chord_at(y);
                let fraction = tank.at(y.clamp(start, end)).map_or(0.0, |(_, f)| f);
                x_le + fraction * chord
            }),
        });
    }
    let half = 0.5 * WING_ITEM_BLOCK_WIDTH_M;
    let outer = half + FUEL_RAMP_WIDTH_M;
    for &(mass_kg, y, x) in &items {
        // block inside the half span; per side m' (w + ramp) = mass
        let centre = y.clamp(outer, (b2 - outer).max(outer));
        let per_length = mass_kg / (WING_ITEM_BLOCK_WIDTH_M + FUEL_RAMP_WIDTH_M);
        let local_x = x - root_x;
        pieces.push(BallastPiece {
            points: vec![
                (round_decimals(centre - outer, LENGTH_DECIMALS), 0.0),
                (round_decimals(centre - half, LENGTH_DECIMALS), per_length),
                (round_decimals(centre + half, LENGTH_DECIMALS), per_length),
                (round_decimals(centre + outer, LENGTH_DECIMALS), 0.0),
            ],
            x_at: Box::new(move |_| local_x),
        });
    }
    let mut ys: Vec<f64> = pieces
        .iter()
        .flat_map(|p| p.points.iter().map(|q| q.0))
        .chain([0.0, b2])
        .map(|y| round_decimals(y.clamp(0.0, b2), LENGTH_DECIMALS))
        .collect();
    ys.sort_by(f64::total_cmp);
    ys.dedup();
    let mut mass_per_length = Vec::with_capacity(ys.len());
    let mut center_of_gravity = Vec::with_capacity(ys.len());
    for &y in &ys {
        let parts: Vec<(f64, f64)> = pieces
            .iter()
            .map(|p| (p.mass_per_length(y), (p.x_at)(y)))
            .collect();
        let mass: f64 = parts.iter().map(|p| p.0).sum();
        let x = if mass > 0.0 {
            parts.iter().map(|p| p.0 * p.1).sum::<f64>() / mass
        } else {
            // no ballast here: the line of the first piece (its x does
            // not act)
            parts[0].1
        };
        mass_per_length.push(SpanValue {
            y_m: y,
            value: round_decimals(mass, FUEL_MASS_PER_LENGTH_DECIMALS),
        });
        // fuel alone: its line from the first to the last loaded station
        if mass > 0.0 || ground || !items.is_empty() {
            center_of_gravity.push(PositionPoint {
                y_m: y,
                x_m: round_decimals(x, LENGTH_DECIMALS),
            });
        }
    }
    let items_kg: f64 = items.iter().map(|i| 2.0 * i.0).sum();
    let mass = ballast_mass_kg(&mass_per_length);
    let mut comment = Vec::new();
    if !items.is_empty() {
        comment.push(format!(
            "BALL: mass items on the wing {items_kg:.1} kg (both sides) as blocks {WING_ITEM_BLOCK_WIDTH_M} m wide at their x and y"
        ));
    } else if ground {
        comment.push("BALL (ground cases, gear extended): no mass items on the wing".into());
    }
    for tank in &tanks {
        comment.push(format!(
            "BALL: fuel {:.1} kg (both sides) in the tank y = {:.3} .. {:.3} m",
            2.0 * tank.mass_kg(),
            tank.y_start_m(),
            tank.y_end_m()
        ));
    }
    comment.push(format!("ballast of this card {mass:.2} kg"));
    Some(input::Ballast {
        comment,
        mass_per_length_kg_per_m: mass_per_length,
        center_of_gravity,
        dat_lines: None,
    })
}

/// The wing deck.
pub fn wing_document(
    project: &Project,
    derived: &Derived,
    loads: &ResolvedLoads,
    source: &str,
) -> Result<InputDocument, Vec<InputError>> {
    let wing = &project.components.wing;
    let geometry = &derived.wing;
    let mut errors = Vec::new();
    let mut steps = Vec::new();
    let mut comment = header(project, source, "wing");
    comment.push(format!(
        "Wing root leading edge at x = {} m, z = {} m (global axes: x aft from the",
        wing.placement.root_leading_edge_x_m, wing.placement.root_leading_edge_z_m
    ));
    comment.push(format!(
        "datum, y right, z up). Derived: S = {:.3} m2, b = {:.3} m, MAC = {:.4} m,",
        geometry.area_m2,
        2.0 * geometry.half_span_m,
        geometry.mac_m
    ));
    comment.push(format!(
        "MAC leading edge x = {:.4} m at y = {:.3} m.",
        geometry.mac_leading_edge_x_m, geometry.mac_y_m
    ));
    steps.push(planform_step(wing, false, comment));
    // alpha distributions: symmetric first (program rule), the program
    // inserts the roll distribution before the first antisymmetric one
    let symmetry_of = |d: &NamedAlphaDistribution| -> Symmetry {
        match (&d.points, &d.control_surface) {
            (Some(_), _) => d.symmetry.unwrap_or(Symmetry::Symmetric),
            (None, Some(names)) => {
                names
                    .joined(&wing.control_surfaces)
                    .map_or(Symmetry::Symmetric, |s| match s.motion {
                        SurfaceMotion::Symmetric => Symmetry::Symmetric,
                        SurfaceMotion::Antisymmetric => Symmetry::Antisymmetric,
                    })
            }
            (None, None) => Symmetry::Symmetric,
        }
    };
    let mut ordered: Vec<(usize, &NamedAlphaDistribution)> = wing
        .alpha_distributions
        .iter()
        .enumerate()
        .filter(|(_, d)| symmetry_of(d) == Symmetry::Symmetric)
        .collect();
    let symmetric_count = ordered.len();
    ordered.extend(
        wing.alpha_distributions
            .iter()
            .enumerate()
            .filter(|(_, d)| symmetry_of(d) == Symmetry::Antisymmetric),
    );
    let mut numbers = std::collections::BTreeMap::new();
    for (k, (index, distribution)) in ordered.iter().enumerate() {
        // roll distribution between the symmetric and antisymmetric ones
        let number = FIRST_DISTRIBUTION_NUMBER + k as i64 + i64::from(k >= symmetric_count);
        numbers.insert(distribution.name.clone(), number);
        let path = format!("components.wing.alpha_distributions[{index}]");
        let symmetry = symmetry_of(distribution);
        let (points, slope, text) = match (&distribution.points, &distribution.control_surface) {
            (Some(points), None) => (
                points.clone(),
                distribution.flap_cm_slope_per_deg,
                format!("polygon \"{}\"", distribution.name),
            ),
            (None, Some(names)) => {
                let surface = match names.joined(&wing.control_surfaces) {
                    Ok(surface) => surface,
                    Err(message) => {
                        errors.push(InputError::new(format!("{path}.control_surface"), message));
                        continue;
                    }
                };
                let Some(angle) = distribution.effective_angle_deg else {
                    errors.push(InputError::new(
                        format!("{path}.effective_angle_deg"),
                        "a control-surface distribution needs effective_angle_deg",
                    ));
                    continue;
                };
                (
                    surface_points(&surface, angle, geometry.half_span_m),
                    distribution
                        .flap_cm_slope_per_deg
                        .or(surface.cm_slope_per_deg),
                    format!(
                        "\"{}\": {} y = {} .. {} m, {}, effective angle {angle} deg",
                        distribution.name,
                        surface.label.as_deref().unwrap_or(&surface.name),
                        surface.y_start_m,
                        surface.y_end_m,
                        surface.chord_text()
                    ),
                )
            }
            _ => {
                errors.push(InputError::new(
                    path,
                    "give either points or control_surface (with effective_angle_deg)",
                ));
                continue;
            }
        };
        steps.push(Step::AlphaDistribution(input::AlphaDistribution {
            comment: vec![format!(
                "{} (no. {number}): {text}",
                match symmetry {
                    Symmetry::Symmetric => "ALS",
                    Symmetry::Antisymmetric => "ALA",
                }
            )],
            symmetry,
            points,
            flap_cm_slope_per_deg: slope,
            dat_lines: None,
        }));
    }
    steps.push(multhopp(wing));
    // mass cases with their load cases
    // mass items carried by the wing (e.g. the retracted main gear): BALL
    // blocks in every mass case (inertia relief at their position)
    let wing_items = (0..project.mass_cases.len())
        .any(|m| !super::masses::wing_items_per_side(project, derived, m).is_empty());
    let mut breaks = planform_breaks(wing);
    if wing_items {
        // the corners of the ballast as knots of the LADA line: the strip
        // integration of the loads is cut at its knots, so the narrow item
        // blocks and the ramps are integrated exactly (between knots it
        // steps 0.02 m and would smear a corner over half a step)
        breaks.extend(
            (0..project.mass_cases.len())
                .filter_map(|m| wing_ballast(project, derived, m, false))
                .flat_map(|b| b.mass_per_length_kg_per_m.into_iter().map(|p| p.y_m)),
        );
        breaks.sort_by(f64::total_cmp);
        breaks.dedup();
        if breaks.len() > MAX_SHEAR_CENTER_POINTS {
            breaks = planform_breaks(wing);
        }
    }
    let shear_center = shear_center_line(geometry, &breaks);
    let tail_data = derived.tail.zip(derived.horizontal_tail.as_ref());
    let mut current_ballast: Option<input::Ballast> = None;
    for (m, mass_case) in project.mass_cases.iter().enumerate() {
        let cases: Vec<&ResolvedWingCase> =
            loads.wing.iter().filter(|c| c.mass_case == m).collect();
        if cases.is_empty() {
            continue;
        }
        let md = &derived.mass_cases[m];
        // the wing items are ballast: off the LADA masses, the program adds
        // the ballast to G and G_ntr again
        let items_kg: f64 = super::masses::wing_items_per_side(project, derived, m)
            .iter()
            .map(|i| 2.0 * i.0)
            .sum();
        let mut comment = vec![
            String::new(),
            format!(
                "Mass case {}{}: {} kg, fuel {} kg, CG x = {:.4} m = {:.2} % MAC",
                mass_case.name,
                mass_case
                    .title
                    .as_deref()
                    .map(|t| format!(" ({t})"))
                    .unwrap_or_default(),
                mass_case.mass_kg,
                mass_case.fuel_kg,
                md.cg_x_m,
                md.cg_mac_pct
            ),
            format!(
                "LADA: G = mass - fuel{}, G_ntr = G - wing mass {} kg; {}",
                if items_kg > 0.0 {
                    format!(" - wing items {items_kg:.1} kg (BALL)")
                } else {
                    String::new()
                },
                wing.mass_kg,
                geometry.shear_center.text()
            ),
        ];
        let tail = tail_data.map(|(tail, tail_geometry)| {
            comment.push(format!(
                "set 3: dx_S = SC(0) {:.4} - CG {:.4}; L_H = HT neutral point {:.4} - SC(0);",
                derived.shear_center_root_x_m, md.cg_x_m, tail.neutral_point_x_m
            ));
            comment.push(format!(
                "HT MAC {:.4} m, F_H {:.4} m2, dx_NR = {:.2} % MAC, dalpha_H = i_wing - i_HT",
                tail_geometry.mac_m,
                tail_geometry.horizontal_area_m2(),
                derived.fuselage_neutral_point_shift_m / derived.wing.mac_m * 100.0
            ));
            input::TailData {
                cg_offset_m: round_decimals(md.cg_offset_m, LENGTH_DECIMALS),
                tail_arm_m: round_decimals(tail.tail_arm_m, LENGTH_DECIMALS),
                tail_cm0: tail.tail_cm0,
                tail_chord_m: round_decimals(tail_geometry.mac_m, LENGTH_DECIMALS),
                tail_area_m2: round_decimals(tail_geometry.horizontal_area_m2(), AREA_DECIMALS),
                fuselage_neutral_point_shift_m: round_decimals(
                    derived.fuselage_neutral_point_shift_m,
                    LENGTH_DECIMALS,
                ),
                delta_alpha_h_deg: Some(round_decimals(tail.delta_alpha_h_deg, ANGLE_DECIMALS)),
            }
        });
        let lada = input::MassCase {
            comment,
            total_mass_kg: round_decimals(md.mass_without_fuel_kg - items_kg, MASS_DECIMALS),
            non_lifting_mass_kg: round_decimals(md.non_lifting_mass_kg - items_kg, MASS_DECIMALS),
            stations: vec![StationSpacing {
                y_m: 0.0,
                step_m: wing.output_station_step_m,
            }],
            shear_center: shear_center.clone(),
            tail,
            summary: None,
            dat_lines: None,
        };
        steps.push(Step::MassCase(lada.clone()));
        if mass_case.fuel_kg > 0.0 && wing.fuel_tanks.is_empty() {
            errors.push(InputError::new(
                format!("mass_cases[{m}].fuel_kg"),
                "fuel without a wing fuel tank (components.wing.fuel_tanks)",
            ));
        }
        // the ballast of this case (items and fuel) whenever it changes; the
        // first one of the deck stands with the first mass case, also when
        // only a later one uses it
        let ballast = wing_ballast(project, derived, m, false);
        let ballast_on = ballast.is_some();
        let later = || {
            let cases = m + 1..project.mass_cases.len();
            let first = cases.map(|k| wing_ballast(project, derived, k, false));
            current_ballast.is_none().then(|| first.flatten().next())?
        };
        if let Some(b) = ballast.or_else(later) {
            if current_ballast.as_ref() != Some(&b) {
                steps.push(Step::Ballast(b.clone()));
                current_ballast = Some(b);
            }
        }
        for case in cases.iter().filter(|c| c.landing_lift_fraction.is_none()) {
            steps.extend(point_load_steps(&case.point_loads));
            steps.push(wing_load_case_step(case, &numbers, ballast_on, &mut errors));
        }
        // ground cases: per lift fraction (and load factor) a LADA with the
        // ground masses and the BALL without the extended main gear
        let ground: Vec<&ResolvedWingCase> = cases
            .iter()
            .copied()
            .filter(|c| c.landing_lift_fraction.is_some())
            .collect();
        if !ground.is_empty() {
            let ballast = wing_ballast(project, derived, m, true);
            let ballast_kg = ballast
                .as_ref()
                .map_or(0.0, |b| ballast_mass_kg(&b.mass_per_length_kg_per_m));
            let mass_kg = md.mass_without_fuel_kg + mass_case.fuel_kg;
            let wing_kg = md.mass_without_fuel_kg - md.non_lifting_mass_kg;
            let mut current_non_lifting: Option<f64> = None;
            for case in ground {
                let lift_fraction = case.landing_lift_fraction.unwrap_or(0.0);
                let non_lifting = round_decimals(
                    lift_fraction * mass_kg / case.load_factor - wing_kg - ballast_kg,
                    MASS_DECIMALS,
                );
                if current_non_lifting != Some(non_lifting) {
                    let mut ground_lada = lada.clone();
                    ground_lada.comment = vec![
                        String::new(),
                        format!(
                            "Ground cases of mass case {} (gear extended, docs/PROJECT.md \"Wing landing cases\"):",
                            mass_case.name
                        ),
                        format!(
                            "wing lift {lift_fraction:.3} W at n = {}: G = M - BALL = {mass_kg:.1} - {ballast_kg:.1} kg,",
                            case.load_factor
                        ),
                        format!(
                            "G_ntr = lambda M / n - wing mass {wing_kg:.1} kg - BALL (lift-shaped net load lambda W - n m_wing g)"
                        ),
                    ];
                    ground_lada.total_mass_kg = round_decimals(mass_kg - ballast_kg, MASS_DECIMALS);
                    ground_lada.non_lifting_mass_kg = non_lifting;
                    steps.push(Step::MassCase(ground_lada));
                    if ballast != current_ballast {
                        if let Some(b) = &ballast {
                            steps.push(Step::Ballast(b.clone()));
                        }
                        current_ballast = ballast.clone();
                    }
                    current_non_lifting = Some(non_lifting);
                }
                steps.extend(point_load_steps(&case.point_loads));
                steps.push(wing_load_case_step(
                    case,
                    &numbers,
                    ballast.is_some(),
                    &mut errors,
                ));
            }
        }
    }
    if let (Some(tail), Some(tail_geometry)) = (derived.tail, derived.horizontal_tail.as_ref()) {
        let downwash = project.aerodynamics.downwash_parameter;
        if downwash.is_none() {
            errors.push(InputError::new(
                "aerodynamics.downwash_parameter",
                "needed with a horizontal tail (LSTB card before the tail height)",
            ));
        }
        let Some(elevator) = tail.elevator_chord_pct else {
            errors.push(InputError::new(
                "components.horizontal_tail.control_surfaces",
                "the horizontal tail needs a symmetric control surface (elevator) for LSTB",
            ));
            return Err(errors);
        };
        steps.push(Step::LongitudinalStability(input::LongitudinalStability {
            comment: vec![
                format!(
                    "LSTB: F_H, elevator chord %, Lambda_H, dalpha_H = {} - ({}) deg, beta_L,",
                    project.components.wing.placement.incidence_deg,
                    tail_geometry.placement.incidence_deg
                ),
                format!(
                    "z_L = z(HT root) - z(wing root) = {:.3} m (all derived from the tail)",
                    tail.tail_height_m
                ),
            ],
            tail_area_m2: Some(round_decimals(
                tail_geometry.horizontal_area_m2(),
                AREA_DECIMALS,
            )),
            elevator_chord_pct: Some(elevator),
            tail_aspect_ratio: Some(round_decimals(
                tail_geometry.aspect_ratio,
                ASPECT_RATIO_DECIMALS,
            )),
            delta_alpha_h_deg: Some(round_decimals(tail.delta_alpha_h_deg, ANGLE_DECIMALS)),
            downwash_factor: downwash,
            tail_height_m: downwash.map(|_| round_decimals(tail.tail_height_m, LENGTH_DECIMALS)),
            dat_lines: None,
        }));
    }
    steps.extend(structure_with_materials(
        &super::airfoils::structure_with_profiles(project, wing),
        &wing.layup_zones,
        project,
    ));
    steps.push(end_step());
    if errors.is_empty() {
        Ok(document(steps))
    } else {
        Err(errors)
    }
}

/// The LAST step of a wing load case.
fn wing_load_case_step(
    case: &ResolvedWingCase,
    numbers: &std::collections::BTreeMap<String, i64>,
    ballast_on: bool,
    errors: &mut Vec<InputError>,
) -> Step {
    let mut distributions = Vec::new();
    for name in &case.distributions {
        match numbers.get(name) {
            Some(&number) => distributions.push(number),
            None => errors.push(InputError::new(
                "load_cases.wing",
                format!(
                    "load case \"{}\": unknown alpha distribution \"{name}\"; known: {}",
                    case.title,
                    numbers.keys().cloned().collect::<Vec<_>>().join(", ")
                ),
            )),
        }
    }
    Step::LoadCase(input::LoadCase {
        comment: Vec::new(),
        title: spaced_title(&case.title, LOAD_CASE_TITLE_LENGTH),
        load_factor: case.load_factor,
        speed_kmh: case.speed_kmh,
        distributions,
        ballast_marker: i64::from(ballast_on),
        tail_correction: case.tail_correction,
        dat_lines: None,
    })
}

/// PKTL steps of the point loads of a load case (before its LAST card);
/// trailing zero moments are left off the card.
fn point_load_steps(loads: &[super::loads::DeckPointLoad]) -> Vec<Step> {
    loads
        .iter()
        .map(|load| {
            // + 0.0: a rounded -0 is written as 0
            let bending = (load.bending_moment_n_m != 0.0).then_some(load.bending_moment_n_m + 0.0);
            let torsion = (load.torsion_moment_n_m != 0.0 || bending.is_some())
                .then_some(load.torsion_moment_n_m + 0.0);
            Step::PointLoad(input::PointLoad {
                comment: if load.source.is_empty() {
                    Vec::new()
                } else {
                    vec![load.source.clone()]
                },
                y_m: load.y_m,
                force_n: load.force_n,
                x_m: load.x_m,
                torsion_moment_n_m: torsion,
                bending_moment_n_m: bending,
                dat_lines: None,
            })
        })
        .collect()
}

pub fn end_step() -> Step {
    Step::End(input::End {
        comment: Vec::new(),
        echo_input: None,
        dat_lines: None,
    })
}

pub fn document(steps: Vec<Step>) -> InputDocument {
    InputDocument {
        format: input::FORMAT_NAME.to_string(),
        schema_version: input::SCHEMA_VERSION.to_string(),
        encoding: input::Encoding::Cp850,
        line_ending: input::LineEnding::Crlf,
        steps,
        trailing_lines: Vec::new(),
    }
}

/// Planform blocks of the tail cases: a new block on `new_block` or when
/// the block is full.
fn tail_blocks(cases: &[ResolvedTailCase]) -> Vec<&[ResolvedTailCase]> {
    let mut blocks = Vec::new();
    let mut start = 0;
    let mut count = 0;
    for i in 0..cases.len() {
        let added = distribution_count(&cases[i]);
        if i > start && (cases[i].new_block || count + added > TAIL_CASES_PER_BLOCK) {
            blocks.push(&cases[start..i]);
            start = i;
            count = 0;
        }
        count += added;
    }
    if start < cases.len() {
        blocks.push(&cases[start..]);
    }
    blocks
}

/// The horizontal-tail deck (unit-mass convention: G = G_ntr = 1 kN / g,
/// the load factor of a LAST card is the net tail load in kN).
pub fn tail_document(
    project: &Project,
    derived: &Derived,
    loads: &ResolvedLoads,
    source: &str,
) -> Result<Option<InputDocument>, Vec<InputError>> {
    let (Some(tail), Some(geometry)) = (
        &project.components.horizontal_tail,
        &derived.horizontal_tail,
    ) else {
        return Ok(None);
    };
    if loads.horizontal_tail.is_empty() {
        return Ok(None);
    }
    let Some(elevator) = tail
        .control_surfaces
        .iter()
        .find(|s| s.motion == SurfaceMotion::Symmetric)
    else {
        return Err(vec![InputError::new(
            "components.horizontal_tail.control_surfaces",
            "the horizontal tail needs a symmetric control surface (elevator)",
        )]);
    };
    let unit_mass = round_decimals(TAIL_UNIT_LOAD_N / G0, TAIL_UNIT_MASS_DECIMALS);
    let breaks = planform_breaks(tail);
    let shear_center = shear_center_line(geometry, &breaks);
    let panel_model = super::regulation::v_tail::PanelModel::new(tail, geometry);
    let mut steps = Vec::new();
    for (b, block) in tail_blocks(&loads.horizontal_tail).into_iter().enumerate() {
        let mut comment = if b == 0 {
            let mut lines = header(project, source, tail.role.english_label());
            lines.push(format!(
                "HT root leading edge at x = {} m, z = {} m, incidence {} deg. Derived:",
                tail.placement.root_leading_edge_x_m,
                tail.placement.root_leading_edge_z_m,
                tail.placement.incidence_deg
            ));
            lines.push(format!(
                "F_H = {:.4} m2, Lambda_H = {:.3}, MAC = {:.4} m, neutral point x = {:.4} m.",
                geometry.area_m2, geometry.aspect_ratio, geometry.mac_m, geometry.neutral_point_x_m
            ));
            lines.push(
                "Unit mass: G = G_ntr = 1 kN / g, so N of a LAST card is the net tail load"
                    .to_string(),
            );
            lines.push("in kN (up positive); one elevator distribution per load case.".to_string());
            if tail.role.is_v_tail() {
                lines.push(format!(
                    "V-tail: this deck is ONE panel in its own plane, dihedral {} deg; N is twice",
                    tail.placement.dihedral_deg
                ));
                lines.push(
                    "the net load normal to the panel. Lateral cases: ruddervator (equal + opposite"
                        .to_string(),
                );
                lines.push(
                    "angle) and two distributions that add the opposite load of the other panel"
                        .to_string(),
                );
                lines.push(
                    "(symmetric distribution with the same circulation on this panel).".to_string(),
                );
            }
            lines
        } else {
            vec![
                String::new(),
                format!(
                    "Block {}: UMRA (at most {TAIL_CASES_PER_BLOCK} distributions per planform)",
                    b + 1
                ),
            ]
        };
        if b == 0 {
            comment.push(format!(
                "Block 1 (at most {TAIL_CASES_PER_BLOCK} distributions per planform)"
            ));
        }
        steps.push(planform_step(tail, b > 0, comment));
        let mut next_distribution = FIRST_DISTRIBUTION_NUMBER;
        let mut numbers: Vec<Vec<i64>> = Vec::new();
        for (k, case) in block.iter().enumerate() {
            steps.push(Step::AlphaDistribution(input::AlphaDistribution {
                comment: if k == 0 {
                    vec![format!(
                        "ALS per load case: {} y = {} .. {} m, {}, effective angle",
                        elevator.label.as_deref().unwrap_or(&elevator.name),
                        elevator.y_start_m,
                        elevator.y_end_m,
                        elevator.chord_text()
                    )]
                } else {
                    Vec::new()
                },
                symmetry: Symmetry::Symmetric,
                points: surface_points(
                    elevator,
                    case.panel.map_or(case.elevator_effective_deg, |p| {
                        round_decimals(
                            case.elevator_effective_deg + p.rudder_effective_deg,
                            PANEL_ANGLE_DECIMALS,
                        )
                    }),
                    geometry.half_span_m,
                ),
                flap_cm_slope_per_deg: elevator.cm_slope_per_deg,
                dat_lines: None,
            }));
            let first = next_distribution;
            next_distribution += distribution_count(case) as i64;
            numbers.push((first..next_distribution).collect());
            if let Some(panel) = &case.panel {
                let correction = panel_model.deck_correction(
                    &deflection_polygon(elevator, panel.rudder_effective_deg, geometry.half_span_m),
                    panel.antisymmetric_coefficient,
                );
                for points in panel_polygons(&correction, geometry.half_span_m) {
                    steps.push(Step::AlphaDistribution(input::AlphaDistribution {
                        comment: Vec::new(),
                        symmetry: Symmetry::Symmetric,
                        points,
                        flap_cm_slope_per_deg: None,
                        dat_lines: None,
                    }));
                }
            }
        }
        steps.push(multhopp(tail));
        steps.push(Step::MassCase(input::MassCase {
            comment: vec![format!(
                "LADA: unit mass 1 kN / g, {}, no tail correction",
                geometry.shear_center.text()
            )],
            total_mass_kg: unit_mass,
            non_lifting_mass_kg: unit_mass,
            stations: vec![StationSpacing {
                y_m: 0.0,
                step_m: tail.output_station_step_m,
            }],
            shear_center: shear_center.clone(),
            tail: Some(input::TailData {
                cg_offset_m: 0.0,
                tail_arm_m: 0.0,
                tail_cm0: 0.0,
                tail_chord_m: 0.0,
                tail_area_m2: 0.0,
                fuselage_neutral_point_shift_m: 0.0,
                delta_alpha_h_deg: None,
            }),
            summary: None,
            dat_lines: None,
        }));
        for (k, case) in block.iter().enumerate() {
            steps.extend(point_load_steps(&case.point_loads));
            steps.push(Step::LoadCase(input::LoadCase {
                comment: Vec::new(),
                title: spaced_title(&case.title, LOAD_CASE_TITLE_LENGTH),
                load_factor: round_decimals(
                    case.tail_load_n / TAIL_UNIT_LOAD_N,
                    TAIL_LOAD_KN_DECIMALS,
                ),
                speed_kmh: case.speed_kmh,
                distributions: numbers[k].clone(),
                ballast_marker: 0,
                tail_correction: false,
                dat_lines: None,
            }));
        }
    }
    steps.extend(structure_with_materials(
        &super::airfoils::structure_with_profiles(project, tail),
        &tail.layup_zones,
        project,
    ));
    steps.push(end_step());
    Ok(Some(document(steps)))
}

/// The fin deck: the fin planform (span y = height above the root)
/// mirrored at the root, unit-mass convention as the horizontal tail with
/// G = G_ntr = 2 kN / g ([`FIN_UNIT_LOAD_N`]), so the load factor of a
/// LAST card is the fin side force in kN and each half carries it; one
/// rudder distribution (effective angle tau delta) per load case. The
/// fin's own inertia is not applied (G_ntr = G).
pub fn fin_document(
    project: &Project,
    derived: &Derived,
    loads: &ResolvedLoads,
    source: &str,
) -> Result<Option<InputDocument>, Vec<InputError>> {
    let (Some(fin), Some(geometry)) = (
        &project.components.vertical_tail,
        &derived.vertical_tail_surface,
    ) else {
        return Ok(None);
    };
    let Some(surface) = fin.structural_surface() else {
        return Ok(None);
    };
    if loads.vertical_tail.is_empty() {
        return Ok(None);
    }
    let rudder = fin.control_surfaces.first();
    let unit_mass = round_decimals(FIN_UNIT_LOAD_N / G0, TAIL_UNIT_MASS_DECIMALS);
    let breaks = planform_breaks(&surface);
    let shear_center = shear_center_line(geometry, &breaks);
    let mut steps = Vec::new();
    for (b, block) in loads.vertical_tail.chunks(TAIL_CASES_PER_BLOCK).enumerate() {
        let mut comment = if b == 0 {
            let mut lines = header(project, source, "vertical tail (fin)");
            lines.push(format!(
                "VT root leading edge at x = {} m, z = {} m; span y = height above the root.",
                geometry.placement.root_leading_edge_x_m, geometry.placement.root_leading_edge_z_m
            ));
            lines.push(format!(
                "Planform mirrored at the root (fuselage as reflection plane): deck area {:.4} m2",
                geometry.area_m2
            ));
            lines.push(format!(
                "= 2 S_vt, aspect ratio {:.3}. Unit mass: G = 2 kN / g, so N of a LAST",
                geometry.aspect_ratio
            ));
            lines.push(
                "card is the fin side force in kN (each half carries it); one rudder".to_string(),
            );
            lines.push(
                "distribution per load case; one LADA per mass case with the fin's inertia relief."
                    .to_string(),
            );
            lines.push(format!(
                "Block 1 (at most {TAIL_CASES_PER_BLOCK} distributions per planform)"
            ));
            lines
        } else {
            vec![
                String::new(),
                format!(
                    "Block {}: UMRA (at most {TAIL_CASES_PER_BLOCK} distributions per planform)",
                    b + 1
                ),
            ]
        };
        if b == 0 && rudder.is_none() {
            comment.push("No rudder: the distributions are zero.".to_string());
        }
        steps.push(planform_step(&surface, b > 0, comment));
        for (k, case) in block.iter().enumerate() {
            let points = match rudder {
                Some(rudder) => {
                    surface_points(rudder, case.rudder_effective_deg, geometry.half_span_m)
                }
                None => vec![
                    AlphaPoint {
                        y_m: 0.0,
                        alpha_deg: 0.0,
                    },
                    AlphaPoint {
                        y_m: geometry.half_span_m,
                        alpha_deg: 0.0,
                    },
                ],
            };
            steps.push(Step::AlphaDistribution(input::AlphaDistribution {
                comment: match (k, rudder) {
                    (0, Some(rudder)) => vec![format!(
                        "ALS per load case: {} y = {} .. {} m, {}, effective angle",
                        rudder.label.as_deref().unwrap_or(&rudder.name),
                        rudder.y_start_m,
                        rudder.y_end_m,
                        rudder.chord_text()
                    )],
                    _ => Vec::new(),
                },
                symmetry: Symmetry::Symmetric,
                points,
                flap_cm_slope_per_deg: rudder.and_then(|r| r.cm_slope_per_deg),
                dat_lines: None,
            }));
        }
        steps.push(multhopp(&surface));
        // one LADA per mass case: the fin's own inertia relieves it by the
        // lateral acceleration F/M, i.e. G - G_ntr = G m_fin / M
        let mut current_mass_case = None;
        for (k, case) in block.iter().enumerate() {
            if current_mass_case != Some(case.mass_case) {
                current_mass_case = Some(case.mass_case);
                let fin_kg = super::masses::fin_mass_kg(project, derived, case.mass_case);
                let total_kg = project
                    .mass_cases
                    .get(case.mass_case)
                    .map_or(0.0, |c| c.mass_kg);
                let fraction = if total_kg > 0.0 {
                    (fin_kg / total_kg).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                steps.push(Step::MassCase(input::MassCase {
                    comment: vec![
                        format!(
                            "LADA: unit mass 2 kN / g, G_ntr = G (1 - m_fin / M): fin {fin_kg:.2} kg of mass case {} {total_kg} kg",
                            project
                                .mass_cases
                                .get(case.mass_case)
                                .map_or("?", |c| c.name.as_str())
                        ),
                        format!(
                            "(lateral inertia relief); {}, no tail correction",
                            geometry.shear_center.text()
                        ),
                    ],
                    total_mass_kg: unit_mass,
                    non_lifting_mass_kg: round_decimals(
                        unit_mass * (1.0 - fraction),
                        TAIL_UNIT_MASS_DECIMALS,
                    ),
                    stations: vec![StationSpacing {
                        y_m: 0.0,
                        step_m: surface.output_station_step_m,
                    }],
                    shear_center: shear_center.clone(),
                    tail: Some(input::TailData {
                        cg_offset_m: 0.0,
                        tail_arm_m: 0.0,
                        tail_cm0: 0.0,
                        tail_chord_m: 0.0,
                        tail_area_m2: 0.0,
                        fuselage_neutral_point_shift_m: 0.0,
                        delta_alpha_h_deg: None,
                    }),
                    summary: None,
                    dat_lines: None,
                }));
            }
            steps.extend(point_load_steps(&case.point_loads));
            steps.push(Step::LoadCase(input::LoadCase {
                comment: Vec::new(),
                title: spaced_title(
                    &fitted_title(&case.title, LOAD_CASE_TITLE_LENGTH),
                    LOAD_CASE_TITLE_LENGTH,
                ),
                load_factor: round_decimals(
                    case.side_force_n / TAIL_UNIT_LOAD_N,
                    TAIL_LOAD_KN_DECIMALS,
                ),
                speed_kmh: case.speed_kmh,
                distributions: vec![FIRST_DISTRIBUTION_NUMBER + k as i64],
                ballast_marker: 0,
                tail_correction: false,
                dat_lines: None,
            }));
        }
    }
    steps.extend(structure_with_materials(
        &super::airfoils::structure_with_profiles(project, &surface),
        &surface.layup_zones,
        project,
    ));
    steps.push(end_step());
    Ok(Some(document(steps)))
}

/// The deck of a fuselage segment.
pub fn fuselage_document(
    project: &Project,
    fuselage: &Fuselage,
    index: usize,
    cases: &[&ResolvedFuselageCase],
    source: &str,
) -> Result<InputDocument, Vec<InputError>> {
    let segment = &fuselage.segments[index];
    let path = segment.input_path(index);
    let mut errors = Vec::new();
    if cases.is_empty() {
        errors.push(InputError::new(
            path.clone(),
            format!("segment \"{}\" has no load cases", segment.name),
        ));
        return Err(errors);
    }
    let mut steps = Vec::new();
    let mut structure = structure_with_materials(&segment.structure, &segment.layup_zones, project);
    // carry-through floor and cutouts: a partition per station
    let carry_through = segment
        .derived
        .as_ref()
        .is_some_and(|d| d.end == CantileverEnd::CarryThrough);
    let geometry = carry_through::wing_geometry(project);
    let base_partition: Vec<input::ContourSection> = segment
        .structure
        .iter()
        .filter_map(|s| match s {
            Step::Partition(p) => Some(p.sections.iter().copied()),
            _ => None,
        })
        .flatten()
        .collect();
    let mut floor_shell = 0;
    if carry_through {
        match floor_shell_for(project, &structure) {
            Ok((shell, materials, shell_step)) => {
                floor_shell = shell;
                let after_materials = structure
                    .iter()
                    .rposition(|s| matches!(s, Step::Material(_)))
                    .map_or(0, |k| k + 1);
                let count = materials.len();
                structure.splice(after_materials..after_materials, materials);
                let before = structure
                    .iter()
                    .position(|s| matches!(s, Step::Webs(_) | Step::Partition(_)))
                    .unwrap_or(structure.len())
                    .max(after_materials + count);
                structure.insert(before, shell_step);
            }
            Err(message) => errors.push(InputError::new(path.clone(), message)),
        }
    }
    // sill caps with a profile: the flanges, legs and crown smeared into
    // the cap zone's shell (axial stiffness and mass; docs/PROJECT.md
    // "Sill longerons"); the zone must serve the caps only
    for zone in &segment.layup_zones {
        let Some(factors) = super::layup::sill_profile_factors(project, &zone.name, &zone.stack)
        else {
            continue;
        };
        if base_partition.iter().any(|e| e.shell == zone.shell) {
            errors.push(InputError::new(
                path.clone(),
                format!(
                    "Brüstungsgurt-Zone „{}“ mit Profil (Flansche in der Schale verschmiert) wird \
                     auch außerhalb der Gurte verwendet (Aufteilung, Schale {}): eine eigene Zone \
                     für die Gurte",
                    zone.name, zone.shell
                ),
            ));
            continue;
        }
        let materials = structure
            .iter()
            .filter(|s| matches!(s, Step::Material(_)))
            .count() as i64;
        let Some((material_steps, shell_step)) =
            super::layup::sill_profile_shell_steps(project, zone, factors, materials + 1)
        else {
            continue;
        };
        if materials + material_steps.len() as i64 > MAX_GENERATED_SHELL + 1 {
            errors.push(InputError::new(
                path.clone(),
                format!(
                    "Brüstungsgurt-Profil: {} Werkstoffe, höchstens {}",
                    materials + material_steps.len() as i64,
                    MAX_GENERATED_SHELL + 1
                ),
            ));
            continue;
        }
        let after_materials = structure
            .iter()
            .rposition(|s| matches!(s, Step::Material(_)))
            .map_or(0, |k| k + 1);
        structure.splice(after_materials..after_materials, material_steps);
        if let Some(slot) = structure
            .iter_mut()
            .find(|s| matches!(s, Step::Shell(shell) if shell.number == zone.shell))
        {
            *slot = shell_step;
        }
    }
    let mut cuts = Vec::with_capacity(segment.sections.len());
    for (k, station) in segment.sections.iter().enumerate() {
        let Some(shape) = carry_through::section_shape(fuselage, segment, station.x_m) else {
            cuts.push(carry_through::StationCut::default());
            continue;
        };
        let floor = if carry_through {
            match carry_through::floor_at(project, &geometry, &shape) {
                Ok(f) => Some(f),
                Err(message) => {
                    errors.push(InputError::new(format!("{path}.sections[{k}]"), message));
                    None
                }
            }
        } else {
            None
        };
        // the cutout opens every section in its range: the carry-through
        // above the box, a cantilever section as an open U (bottom and
        // side walls up to the sill)
        let canopy = match carry_through::opening_at(fuselage, &shape, floor) {
            Ok(o) => o,
            Err(message) => {
                errors.push(InputError::new("components.fuselage.cutouts", message));
                None
            }
        };
        // a window row cuts both side walls, the roof above carries
        let row = window_row::window_row(fuselage, project.laminates.as_ref(), station.x_m);
        let edges = row.as_ref().and_then(|row| {
            carry_through::window_edges(&shape, floor, row.edges_m)
                .map_err(|message| {
                    errors.push(InputError::new("components.fuselage.cutouts", message));
                })
                .ok()
        });
        let opening = canopy.or(edges.map(|e| e[0]));
        let sill = match carry_through::sill_at(fuselage, &shape, opening) {
            Some((zone, top_m, width_m)) => {
                match segment.layup_zones.iter().find(|z| z.name == zone) {
                    Some(z) => Some(carry_through::SillCut {
                        top_m,
                        width_m,
                        shell: z.shell,
                    }),
                    None => {
                        errors.push(InputError::new(
                            format!("{path}.sections[{k}]"),
                            format!(
                                "Brüstungsgurt bei x = {} m: Lagenzone „{zone}“ fehlt im Segment \
                                 „{}“ (structure.ranges[].layup_zones)",
                                station.x_m, segment.name
                            ),
                        ));
                        None
                    }
                }
            }
            None => None,
        };
        // torsion of an open section: the side-wall couple of its bay
        let range = row.as_ref().map(|r| (r.start_m, r.end_m));
        let bay =
            opening.and_then(|_| carry_through::cutout_bay(fuselage, segment, station.x_m, range));
        cuts.push(carry_through::StationCut {
            floor,
            opening,
            roof: edges.map(|e| e[1]),
            window: row
                .filter(|_| edges.is_some())
                .map(|r| r.bay_at(station.x_m)),
            sill,
            bay,
        });
    }
    if let Some(first) = structure.first_mut() {
        let mut comment = header(
            project,
            source,
            &format!("fuselage segment \"{}\"", segment.name),
        );
        comment.push(format!(
            "Segment x = {} .. {} m (global x = fuselage station); forces N, moments N m.",
            segment.x_start_m, segment.x_end_m
        ));
        comment.append(first.comment_mut());
        *first.comment_mut() = comment;
    }
    steps.extend(structure);
    // half width a(x) within the segment (ends interpolated if needed)
    let mut half_width: Vec<input::HalfWidthPoint> = Vec::new();
    let outline = fuselage.half_width_table();
    let push_interpolated = |x: f64, list: &mut Vec<input::HalfWidthPoint>| {
        if let Some(a) = fuselage.half_width_at(x) {
            list.push(input::HalfWidthPoint {
                x_m: x,
                half_width_m: round_decimals(a, LENGTH_DECIMALS),
            });
        }
    };
    if !outline.iter().any(|p| p.x_m == segment.x_start_m) {
        push_interpolated(segment.x_start_m, &mut half_width);
    }
    half_width.extend(
        outline
            .iter()
            .filter(|p| p.x_m >= segment.x_start_m && p.x_m <= segment.x_end_m)
            .copied(),
    );
    if !outline.iter().any(|p| p.x_m == segment.x_end_m) {
        push_interpolated(segment.x_end_m, &mut half_width);
    }
    let newton = project.materials.force_unit == ForceUnit::Newton;
    if !newton {
        errors.push(InputError::new(
            "materials.force_unit",
            "fuselage loads are entered in N: the material library must use newton",
        ));
    }
    for (k, case) in cases.iter().enumerate() {
        steps.extend(case.point_loads.iter().map(|load| {
            Step::FuselagePointLoad(input::FuselagePointLoad {
                comment: if load.source.is_empty() {
                    Vec::new()
                } else {
                    vec![load.source.clone()]
                },
                x_m: load.x_m,
                vertical_force_n: load.vertical_force_n,
                horizontal_force_n: load.horizontal_force_n,
                torsion_moment_n_m: load.torsion_moment_n_m,
                clamp_x_m: load.clamp_x_m,
                dat_lines: None,
            })
        }));
        steps.push(Step::FuselageLoadCase(input::FuselageLoadCase {
            comment: if k == 0 {
                vec![
                    String::new(),
                    "RULA: F_V F_H M_D x_FV [x_FH]; first card: a(x) of the segment and the cut"
                        .into(),
                    "positions (= the RUMP stations); load points resolved from named points"
                        .into(),
                ]
            } else {
                Vec::new()
            },
            title: case.title.clone(),
            vertical_force: case.vertical_force_n,
            horizontal_force: case.horizontal_force_n,
            torsion_moment: case.torsion_moment_n_m,
            vertical_force_x_m: case.vertical_force_x_m,
            horizontal_force_x_m: case.horizontal_force_x_m,
            geometry: (k == 0).then(|| input::FuselageGeometry {
                half_width: half_width.clone(),
                cut_positions_m: Some(segment.sections.iter().map(|s| s.x_m).collect()),
                forces_in_newton: newton,
            }),
            dat_lines: None,
        }));
    }
    let last = segment.sections.len().saturating_sub(1);
    let mut own_partition = false;
    for (k, station) in segment.sections.iter().enumerate() {
        let x = station.x_m;
        let cut = cuts.get(k).copied().unwrap_or_default();
        if cut != carry_through::StationCut::default() {
            let shape = carry_through::section_shape(fuselage, segment, x)
                .expect("a cut needs the outline");
            match carry_through::station_partition(&base_partition, &shape, &cut, floor_shell) {
                Ok(sections) => {
                    let mut comment = Vec::new();
                    if let Some((depth, corner)) = cut.floor {
                        comment.push(format!(
                            "EINT x = {x} m: floor (shell {floor_shell}, wing box upper skin) \
                             {depth} m below the axis, corners at +-{corner} %"
                        ));
                    }
                    let side = |h: f64| if h > 0.0 { "upper" } else { "lower" };
                    if let Some(sill) = cut.sill {
                        let bottom = sill.top_m - sill.width_m;
                        if let Some(edge) = carry_through::edge_position(&shape, bottom) {
                            comment.push(format!(
                                "EINT x = {x} m: sill caps (shell {}) {} m high below the sill, \
                                 lower ends at +-{edge} % ({} side)",
                                sill.shell,
                                sill.width_m,
                                side(bottom)
                            ));
                        }
                    }
                    if let Some(height) = cut.opening {
                        if let Some(edge) = carry_through::edge_position(&shape, height) {
                            comment.push(match cut.roof {
                                Some(roof) => format!(
                                    "EINT x = {x} m: side openings (shell 0) from {height} to \
                                     {roof} m over the axis, lower edges at +-{edge} % ({} side)",
                                    side(height)
                                ),
                                None => format!(
                                    "EINT x = {x} m: canopy cutout (shell 0) above {height} m over the \
                                     axis, edges at +-{edge} % ({} side)",
                                    side(height)
                                ),
                            });
                        }
                    }
                    if let Some(bay) = cut.bay {
                        comment.push(format!(
                            "RUMP x = {x} m: torsion by the side-wall couple of the cutout bay                              (lever arm {} m from its middle, length {} m)",
                            bay.arm_m, bay.length_m
                        ));
                    }
                    if let Some(w) = cut.window {
                        comment.push(format!(
                            "RUMP x = {x} m: window row, post bay {:.3} m (lever arm {:.3} m), \
                             post stiffness {:.3} MN/m^2",
                            w.post_bay_length_m,
                            w.post_arm_m,
                            w.post_stiffness_n_per_m2 / POST_STIFFNESS_CARD_UNIT
                        ));
                    }
                    steps.push(Step::Partition(input::Partition {
                        comment,
                        sections,
                        dat_lines: None,
                    }));
                    own_partition = true;
                }
                Err(message) => {
                    errors.push(InputError::new(format!("{path}.sections[{k}]"), message))
                }
            }
        } else if own_partition {
            steps.push(Step::Partition(input::Partition {
                comment: vec![format!("EINT x = {x} m: partition of the structure range")],
                sections: base_partition.clone(),
                dat_lines: None,
            }));
            own_partition = false;
        }
        let (Some(a), Some(height)) = (fuselage.half_width_at(x), fuselage.height_at(x)) else {
            errors.push(InputError::new(
                format!("{path}.sections[{k}]"),
                "fuselage outline tables are empty",
            ));
            continue;
        };
        let shape = |b: f64, factor: f64| factor * ((a * a + b * b) / 2.0).sqrt();
        let (upper_factor, lower_factor) =
            fuselage.shape_factors_at(x, (segment.upper_shape_factor, segment.lower_shape_factor));
        steps.push(Step::FuselageSection(input::FuselageSection {
            comment: if k == 0 {
                vec![
                    format!(
                        "RUMP: x a b s b' s' from the outline; s = {} s_e (top), s' = {} s_e",
                        segment.upper_shape_factor, segment.lower_shape_factor
                    ),
                    "(bottom), s_e = sqrt((a^2 + b^2)/2)".into(),
                ]
                .into_iter()
                .chain(
                    fuselage
                        .has_station_shape_factors()
                        .then(|| "factors entered at outline stations take precedence".into()),
                )
                .collect()
            } else {
                Vec::new()
            },
            x_m: x,
            half_width_m: round_decimals(a, LENGTH_DECIMALS),
            upper_height_m: round_decimals(height.upper_m, LENGTH_DECIMALS),
            upper_shape_m: round_decimals(shape(height.upper_m, upper_factor), LENGTH_DECIMALS),
            lower_height_m: round_decimals(height.lower_m, LENGTH_DECIMALS),
            lower_shape_m: round_decimals(shape(height.lower_m, lower_factor), LENGTH_DECIMALS),
            summary: segment.summary && k == last,
            straight_contour: station.straight_contour,
            torsion_detail: station.torsion_detail,
            contour_points: station.contour_points,
            floor_depth_m: cut.floor.map(|(depth, _)| depth),
            cutout_bay_arm_m: cut.bay.map(|b| b.arm_m),
            cutout_bay_length_m: cut.bay.map(|b| b.length_m),
            window_bay: cut.window.filter(|_| cut.bay.is_some()).map(|w| {
                let r = |v: f64| round_decimals(v, LENGTH_DECIMALS);
                input::WindowBayInput {
                    post_arm_m: r(w.post_arm_m),
                    post_bay_length_m: r(w.post_bay_length_m),
                    row_position_m: r(w.row_position_m),
                    row_length_m: r(w.row_length_m),
                    closed_forward: w.closed_ends[0],
                    closed_aft: w.closed_ends[1],
                    post_stiffness_mn_per_m2: r(
                        w.post_stiffness_n_per_m2 / POST_STIFFNESS_CARD_UNIT
                    ),
                }
            }),
            dat_lines: None,
        }));
    }
    steps.push(end_step());
    if errors.is_empty() {
        Ok(document(steps))
    } else {
        Err(errors)
    }
}

/// The floor shell of the carry-through deck: the next free shell number
/// after the shells of `structure`, its materials (numbered after the
/// deck's own) and its SCHA step (docs/PROJECT.md "Wing carry-through").
fn floor_shell_for(
    project: &Project,
    structure: &[Step],
) -> Result<(i64, Vec<Step>, Step), String> {
    let stack = carry_through::floor_stack(&project.components.wing).ok_or(
        "Flügel-Durchgang: kein Boden-Lagenaufbau (components.wing.carry_through.floor_stack \
         oder eine Lagenzone der Flügeloberseite zwischen den ersten beiden Stegen)",
    )?;
    let materials = structure
        .iter()
        .filter(|s| matches!(s, Step::Material(_)))
        .count() as i64;
    let shell = structure
        .iter()
        .filter_map(|s| match s {
            Step::Shell(shell) => Some(shell.number),
            Step::Partition(p) => p.sections.iter().map(|e| e.shell).max(),
            _ => None,
        })
        .max()
        .unwrap_or(0)
        + 1;
    if shell > MAX_GENERATED_SHELL {
        return Err(format!(
            "Flügel-Durchgang: keine freie Schalennummer für den Boden (höchstens {MAX_GENERATED_SHELL})"
        ));
    }
    let (steps, shell_step) =
        super::layup::floor_shell_steps(project, &stack, materials + 1, shell).ok_or_else(
            || {
                format!(
                "Flügel-Durchgang: Boden-Lagenaufbau „{stack}“ unbekannt oder mit Dickenverteilung"
            )
            },
        )?;
    if materials + steps.len() as i64 > MAX_GENERATED_SHELL + 1 {
        return Err(format!(
            "Flügel-Durchgang: {} Werkstoffe mit dem Boden, höchstens {}",
            materials + steps.len() as i64,
            MAX_GENERATED_SHELL + 1
        ));
    }
    Ok((shell, steps, shell_step))
}

/// Largest shell number of a generated deck (shell 21 is the rigid
/// connector); also one less than the largest SCHI count.
const MAX_GENERATED_SHELL: i64 = crate::section::tables::MAX_LAMINATES as i64 - 1;

/// All component decks of a project.
pub fn build_decks(
    project: &Project,
    derived: &Derived,
    loads: &ResolvedLoads,
    source: &str,
) -> Result<Vec<ComponentDeck>, Vec<InputError>> {
    build_decks_of(project, derived, loads, source, &|_| true)
}

/// [`build_decks`] for the decks whose name is `wanted` only; the others are
/// neither built nor checked.
pub(crate) fn build_decks_of(
    project: &Project,
    derived: &Derived,
    loads: &ResolvedLoads,
    source: &str,
    wanted: &dyn Fn(&str) -> bool,
) -> Result<Vec<ComponentDeck>, Vec<InputError>> {
    let mut errors = Vec::new();
    let mut decks = Vec::new();
    if wanted("wing") {
        match wing_document(project, derived, loads, source) {
            Ok(document) => decks.push(ComponentDeck {
                kind: ComponentKind::Wing,
                name: "wing".into(),
                deck_name: project.components.wing.deck_name.clone(),
                document,
            }),
            Err(e) => errors.extend(e),
        }
    }
    let tail = if wanted("horizontal_tail") {
        tail_document(project, derived, loads, source)
    } else {
        Ok(None)
    };
    match tail {
        Ok(Some(document)) => decks.push(ComponentDeck {
            kind: ComponentKind::HorizontalTail,
            name: "horizontal_tail".into(),
            deck_name: project
                .components
                .horizontal_tail
                .as_ref()
                .map(|t| t.deck_name.clone())
                .unwrap_or_default(),
            document,
        }),
        Ok(None) => {}
        Err(e) => errors.extend(e),
    }
    let fin = if wanted("vertical_tail") {
        fin_document(project, derived, loads, source)
    } else {
        Ok(None)
    };
    match fin {
        Ok(Some(document)) => decks.push(ComponentDeck {
            kind: ComponentKind::VerticalTail,
            name: "vertical_tail".into(),
            deck_name: project
                .components
                .vertical_tail
                .as_ref()
                .and_then(|f| f.deck_name.clone())
                .unwrap_or_default(),
            document,
        }),
        Ok(None) => {}
        Err(e) => errors.extend(e),
    }
    if let Some(fuselage) = &project.components.fuselage {
        for (index, segment) in fuselage.segments.iter().enumerate() {
            if !wanted(&segment.name) {
                continue;
            }
            let cases: Vec<&ResolvedFuselageCase> = loads
                .fuselage
                .iter()
                .filter(|c| c.segment == index)
                .collect();
            match fuselage_document(project, fuselage, index, &cases, source) {
                Ok(document) => decks.push(ComponentDeck {
                    kind: ComponentKind::FuselageSegment,
                    name: segment.name.clone(),
                    deck_name: segment.deck_name.clone(),
                    document,
                }),
                Err(e) => errors.extend(e),
            }
        }
    }
    // every deck must be writable (card rules, field widths)
    for deck in &decks {
        if let Err(deck_errors) = input::to_dat(&deck.document) {
            for error in deck_errors.0 {
                errors.push(InputError::new(
                    format!("(deck {}) {}", deck.deck_name, error.path),
                    error.message,
                ));
            }
        }
    }
    if errors.is_empty() {
        Ok(decks)
    } else {
        Err(errors)
    }
}

#[cfg(test)]
mod shear_center_line_tests {
    use super::*;

    /// A line of 40 knots on a planform of 30 breaks fits into the card set
    /// and keeps its shape.
    #[test]
    fn a_long_line_drops_the_planform_breaks() {
        let project = crate::project::from_json(include_str!(
            "../../../../examples/legacy/LEGACY_PROJECT.json"
        ))
        .unwrap();
        let mut geometry = SurfaceGeometry::new(&project.components.wing, 0.25);
        let span = geometry.half_span_m;
        let knot = |k: usize| span * (k as f64 + 0.5) / 40.0;
        geometry.shear_center = ShearCenterLine::Computed {
            points: (0..40)
                .map(|k| PositionPoint {
                    y_m: knot(k),
                    x_m: 0.4 + 0.01 * (k as f64).sin(),
                })
                .collect(),
        };
        let breaks: Vec<f64> = (0..30).map(|k| span * k as f64 / 29.0).collect();
        let line = shear_center_line(&geometry, &breaks);
        assert_eq!(line.len(), 42);
        let points: Vec<(f64, f64)> = line.iter().map(|p| (p.y_m, p.x_m)).collect();
        for y in breaks {
            let x = super::super::derive::interpolate(&points, y).unwrap();
            assert!((x - geometry.shear_center_x_at(y)).abs() < 2e-5, "{y}");
        }
        assert_eq!(shear_center_line(&geometry, &[0.0, span]).len(), 42);
    }
}
