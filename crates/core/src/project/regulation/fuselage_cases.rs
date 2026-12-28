//! Fuselage cases of the regulation generator: every load is routed to the
//! cantilever ahead of or behind the wing whose free side contains its
//! point of action; the carry-through between the spar frames gets the
//! loads of both cantilevers with the reaction of the spar frame.
//!
//! The regulation loads themselves come from
//! [`cs23::cantilever_fuselage_loads`] and, for a V-tail, from
//! [`v_tail::VTail::fuselage_loads`]; this module maps them onto the
//! segments, adds the inertia of the fuselage masses and writes the report
//! rows.

use super::cs23::{self, Aircraft};
use super::v_tail::{self, VTailSetup};
use super::{
    engine, engine_on_wing, point, run_document, FORCE_DECIMALS, MOMENT_DECIMALS,
    POINT_FORCE_DECIMALS, POINT_MOMENT_DECIMALS,
};
use crate::consts::G0;
use crate::input::json::InputError;
use crate::output::json::{self as out, LoadCaseKind};
use crate::project::build::{self, ComponentKind};
use crate::project::derive::{round_decimals, Derived, LENGTH_DECIMALS};
use crate::project::fuselage_mass;
use crate::project::loads::{
    FuselageDeckPointLoad, GeneratedCase, ResolvedFinCase, ResolvedFuselageCase, ResolvedLoads,
};
use crate::project::model::*;
use crate::tolerance::ROUNDING_NOISE;

/// Cuts of two segments closer than this are one [m] (the RUMP card
/// resolution, 1 mm): the spar frame sections of the cantilevers and the
/// carry-through.
const CUT_MERGE_M: f64 = 1e-3;

/// Source name of the fin deck run for the fuselage torsion lever
/// (written into its header only).
const FIN_CENTER_SOURCE: &str = "regulation fin centre of pressure";

/// Smallest |root shear| of a fin deck case [N] for which MB/Q gives its
/// centre of pressure; below it (no side force) the geometric centre is
/// kept. 1 N against fin loads of kN: only excludes a zero case, it does
/// not change a real one.
const FIN_CENTER_MIN_SHEAR_N: f64 = 1.0;

/// Name of the vertical-tail mass among the mass points of the fuselage
/// cases.
pub const VERTICAL_TAIL_MASS_NAME: &str = "vertical_tail";

/// The concentrated masses with their x. With a mass breakdown: the
/// concentrated parts of the line mass ([`fuselage_mass::line_mass`]: the
/// empty items on the fuselage, and structure, rudder, mass balances and items
/// of a fin on the fuselage), so what the lumps leave to the resultant is
/// what the resultant gets. Else `concentrated_masses`, the vertical-tail
/// component mass (with the rudder) and its mass balances. `ground`: the
/// landing gear extended, i.e. an item's `extended_position` where it has one
/// (the ground cases 23.473(g), 23.499); else the flight position.
fn mass_points(
    project: &Project,
    derived: &Derived,
    input: &RegulationLoadInput,
    ground: bool,
) -> Result<Vec<(String, cs23::PointMass)>, Vec<InputError>> {
    let mut errors = Vec::new();
    let mut points = Vec::new();
    if let Some(breakdown) = &project.mass_breakdown {
        for (i, item) in breakdown.items.iter().enumerate() {
            if item.category == MassCategory::Empty
                && matches!(
                    item.attached_to,
                    MassAttachment::Fuselage | MassAttachment::VerticalTail
                )
                && item.extended_position.filter(|_| ground).is_none()
                && crate::project::masses::item_position(item, derived).is_none()
            {
                errors.push(InputError::new(
                    format!("mass_breakdown.items[{i}].at"),
                    format!("position of \"{}\" unknown", item.name),
                ));
            }
        }
        // the empty rows are the same in every loading
        let loading = fuselage_mass::Loading::Largest;
        if let Some(mass) = fuselage_mass::line_mass(project, derived, loading, ground) {
            points.extend(mass.concentrated().map(|part| {
                (
                    part.name.clone(),
                    cs23::PointMass {
                        mass_kg: part.mass_kg,
                        x_m: part.x_m,
                    },
                )
            }));
        }
    } else {
        for (i, mass) in input.concentrated_masses.iter().enumerate() {
            match derived.point_x_m(
                &mass.at,
                &format!("load_cases.regulation.concentrated_masses[{i}].at"),
            ) {
                Ok(x_m) => points.push((
                    mass.name.clone(),
                    cs23::PointMass {
                        mass_kg: mass.mass_kg,
                        x_m,
                    },
                )),
                Err(e) => errors.push(e),
            }
        }
        points.extend(fin_mass_points(project, derived));
    }
    if errors.is_empty() {
        Ok(points)
    } else {
        Err(errors)
    }
}

/// The fin on the fuselage without a mass breakdown: its component mass (with
/// the rudder) at the assumed centre of gravity and the mass balances of its
/// control surfaces at their points. Empty for fins on the wing tips.
fn fin_mass_points(project: &Project, derived: &Derived) -> Vec<(String, cs23::PointMass)> {
    let (Some(fin), Some(geometry)) = (
        project
            .components
            .vertical_tail
            .as_ref()
            .filter(|fin| fin.wing_tips().is_none()),
        derived.vertical_tail.as_ref(),
    ) else {
        return Vec::new();
    };
    let structure = fin.mass_kg.map(|mass_kg| {
        (
            VERTICAL_TAIL_MASS_NAME.to_string(),
            cs23::PointMass {
                mass_kg,
                x_m: geometry.mass_center_x_m,
            },
        )
    });
    let balances = fin.control_surfaces.iter().filter_map(|surface| {
        let (_, position) = crate::project::masses::fin_surface_positions(fin, geometry, surface);
        Some((
            surface.name.clone(),
            cs23::PointMass {
                mass_kg: surface.mass_balance?.mass_kg,
                x_m: position?[0],
            },
        ))
    });
    structure.into_iter().chain(balances).collect()
}

/// The RUPL loads of a fuselage case from the mass lumps of a cantilever
/// (docs/PROJECT.md "Fuselage line mass"): inertia F_V = -n g m at the
/// lump, the torsion of off-centre masses M_D = -n g sum m y (moment
/// about the x axis, horizontal case of the pair). The station is rounded
/// to [`LENGTH_DECIMALS`] and kept on the free side of the cut next to it
/// on the clamp side, so the rounding never moves a lump across a cut.
/// Loads that round to zero are left out.
fn fuselage_point_loads(
    lumps: &[fuselage_mass::MassLump],
    load_factor: f64,
    cuts: &[f64],
    forward: bool,
    clamp_x_m: f64,
) -> Vec<FuselageDeckPointLoad> {
    let step = 10f64.powi(-(LENGTH_DECIMALS as i32));
    let total_kg: f64 = lumps.iter().map(|l| l.mass_kg).sum();
    let mut loads = Vec::new();
    for lump in lumps {
        let mut x = round_decimals(lump.x_m, LENGTH_DECIMALS);
        for &cut in cuts {
            // a lump not seen by this cut must stay off it
            if forward && lump.x_m > cut && x <= cut {
                x = cut + step;
            } else if !forward && lump.x_m < cut && x >= cut {
                x = cut - step;
            }
        }
        let vertical = round_decimals(-load_factor * G0 * lump.mass_kg, POINT_FORCE_DECIMALS);
        let torsion = round_decimals(
            -load_factor * G0 * lump.y_moment_kg_m,
            POINT_MOMENT_DECIMALS,
        );
        if vertical == 0.0 && torsion == 0.0 {
            continue;
        }
        loads.push(FuselageDeckPointLoad {
            x_m: x,
            // + 0.0: a rounded -0 is written as 0
            vertical_force_n: vertical + 0.0,
            horizontal_force_n: 0.0,
            torsion_moment_n_m: torsion + 0.0,
            clamp_x_m,
            source: if loads.is_empty() {
                format!(
                    "RUPL: inertia n = {load_factor:.2} of the fuselage masses on the free side \
                     outside the resultant, {total_kg:.1} kg in {} lumps (one per section \
                     interval, at its centre of gravity)",
                    lumps.len()
                )
            } else {
                String::new()
            },
        });
    }
    loads
}

/// Height of the fin centre of pressure above the fuselage axis [m] per
/// fin case (order of `cases` = order of `cs23::fin_loads`), from the fin
/// deck: the root MB/Q is the spanwise centre of the computed side-force
/// distribution above the fin root (the fin's inertia relief is spread
/// like its mass and changes the ratio little). It replaces the MAC
/// height of the geometric centre, keeping the fuselage axis z at the
/// geometric centre of pressure: h = h_geom + MB/Q - (z_cp,geom - z_root).
/// A case without side force keeps the geometric height.
fn fin_deck_center_heights(
    project: &Project,
    derived: &Derived,
    ac: &Aircraft,
    cases: &[ResolvedFinCase],
) -> Result<Option<Vec<f64>>, Vec<InputError>> {
    let (Some(vt), Some(geometry), Some(fin)) = (
        &project.components.vertical_tail,
        derived.vertical_tail,
        ac.fin,
    ) else {
        return Ok(None);
    };
    let loads = ResolvedLoads {
        vertical_tail: cases.to_vec(),
        ..Default::default()
    };
    let Some(document) = build::fin_document(project, derived, &loads, FIN_CENTER_SOURCE)? else {
        return Ok(None);
    };
    let output = run_document(project, &document, vt.deck_name.as_deref().unwrap_or("fin"))?;
    let computed: Vec<&out::LoadCaseOut> = output
        .load_cases
        .iter()
        .filter(|c| matches!(c.kind, LoadCaseKind::Last))
        .collect();
    if computed.len() != cases.len() {
        return Err(vec![InputError::new(
            "components.vertical_tail",
            format!(
                "fin deck: {} LAST cases computed, {} generated",
                computed.len(),
                cases.len()
            ),
        )]);
    }
    let mac_height_m = geometry.center_of_pressure_z_m - geometry.frame.origin_m[2];
    Ok(Some(
        computed
            .iter()
            .map(|case| match case.stations.first() {
                Some(root) if root.shear_force_n.abs() >= FIN_CENTER_MIN_SHEAR_N => {
                    fin.center_of_pressure_height_m + root.bending_moment_n_m / root.shear_force_n
                        - mac_height_m
                }
                _ => fin.center_of_pressure_height_m,
            })
            .collect(),
    ))
}

/// Largest lever arm of the force couple that stands for a free moment
/// (engine, wheel) in the fuselage deck [m]. The second force lies this far
/// beyond the point on the free side, less when a cut follows there
/// ([`couple_stations`]), so every cut between point and clamp gets the exact
/// moment and no shear force; the value only scales the two forces.
const COUPLE_ARM_M: f64 = 0.1;

/// Stations of the two forces of a couple for a moment at `x_m`: the point
/// and the second force beyond it on the free side, both on the same side of
/// every cut. (A cut between them would see one of the forces alone: a
/// shear force that does not exist, 10 times the moment per metre.) A point
/// without room for that in the 1 mm of the card counts as lying on the next
/// cut.
fn couple_stations(x_m: f64, forward: bool, cuts: &[f64]) -> (f64, f64) {
    let outward = if forward { -1.0 } else { 1.0 };
    let step = 10f64.powi(-(LENGTH_DECIMALS as i32));
    let mut x = round_decimals(x_m, LENGTH_DECIMALS);
    loop {
        let room = cuts
            .iter()
            .map(|&cut| outward * (cut - x))
            .filter(|&room| room > 0.5 * step)
            .fold(f64::INFINITY, f64::min);
        if room > 1.5 * step {
            let arm = COUPLE_ARM_M.min(room - step);
            return (x, round_decimals(x + outward * arm, LENGTH_DECIMALS));
        }
        x = round_decimals(x + outward * room, LENGTH_DECIMALS);
    }
}

/// Free moments as a RUPL couple at the point where they act.
fn moment_couple(
    m: &cs23::FreeMoments,
    forward: bool,
    clamp_x_m: f64,
    cuts: &[f64],
) -> [FuselageDeckPointLoad; 2] {
    let (x, second_x) = couple_stations(m.x_m, forward, cuts);
    let arm = second_x - x;
    // the deck moment is sum (x - x_cut) F: nose up is negative
    let vertical = round_decimals(-m.nose_up_n_m / arm, POINT_FORCE_DECIMALS);
    let horizontal = round_decimals(m.yawing_n_m / arm, POINT_FORCE_DECIMALS);
    let load = |x_m: f64, sign: f64| FuselageDeckPointLoad {
        x_m,
        vertical_force_n: sign * vertical + 0.0,
        horizontal_force_n: sign * horizontal + 0.0,
        torsion_moment_n_m: 0.0,
        clamp_x_m,
        source: if sign < 0.0 {
            format!(
                "RUPL: couple of the free moments at x = {x:.3} m, nose up {:.0} N m, yawing \
                 {:.0} N m",
                m.nose_up_n_m, m.yawing_n_m
            )
        } else {
            String::new()
        },
    };
    [load(x, -1.0), load(second_x, 1.0)]
}

/// What the generator has when it comes to the fuselage: the project and
/// the results of the wing, tail and fin cases.
#[derive(Clone, Copy)]
pub(super) struct FuselageCaseInput<'a> {
    pub project: &'a Project,
    pub derived: &'a Derived,
    pub input: &'a RegulationLoadInput,
    /// The aircraft with its final aerodynamic coefficients.
    pub ac: &'a Aircraft,
    /// The engine in numbers with the name of its mass.
    pub installation: Option<&'a (engine::Engine, String)>,
    /// The tail loads of every condition, mass case and centre of gravity
    /// with their titles (the tail deck has only the extremes of the load).
    pub tail_values: &'a [(String, cs23::TailValue)],
    pub v_tail: Option<&'a VTailSetup<'a>>,
    /// Lateral panel cases of the V-tail (title, paragraph, value) per
    /// condition, for every mass case and centre of gravity.
    pub lateral: &'a [Vec<(String, &'static str, v_tail::PanelValue)>],
    /// The fin has a deck of its own.
    pub fin_deck: bool,
    /// The generator has a lattice model of fins on the wing tips.
    pub fins_on_tips: bool,
    pub fin_cases: &'a [ResolvedFinCase],
    /// Landing load factor [-].
    pub n_landing: f64,
}

impl<'a> FuselageCaseInput<'a> {
    /// The fuselage segments of the project; empty without a fuselage.
    fn segments(&self) -> &'a [FuselageSegment] {
        self.project
            .components
            .fuselage
            .as_ref()
            .map_or(&[][..], |f| f.segments.as_slice())
    }
}

/// What loads the two cantilevers of the fuselage, in numbers.
struct Cantilevers<'a> {
    given: &'a FuselageCaseInput<'a>,
    /// Concentrated masses in flight.
    masses: Vec<(String, cs23::PointMass)>,
    /// The same with the landing gear extended.
    ground_masses: Vec<(String, cs23::PointMass)>,
    nose_gear: Option<cs23::NoseGear>,
    /// Main gear attached to the fuselage.
    main_gear: Option<cs23::FuselageMainGear>,
    /// Heights of the fin centre of pressure from the fin deck [m].
    fin_heights: Option<Vec<f64>>,
    /// Spanwise centres of the opposite panel loads of the V-tail [m], in
    /// the order of `FuselageCaseInput::lateral`.
    lateral_centers: Vec<Vec<f64>>,
    /// x of the wing root leading edge [m].
    wing_root_x: f64,
    /// The engine on the fuselage.
    installed: Option<cs23::InstalledEngine>,
    /// The fins stand on the wing tips.
    fins_on_wing: bool,
}

impl<'a> Cantilevers<'a> {
    fn new(given: &'a FuselageCaseInput<'a>) -> Result<Self, Vec<InputError>> {
        let FuselageCaseInput {
            project,
            derived,
            input,
            ac,
            ..
        } = *given;
        // fuselage segments: ahead of the wing root engine/nose gear, behind
        // it the tail loads
        let masses = mass_points(project, derived, input, false)?;
        let ground_masses = mass_points(project, derived, input, true)?;
        let mut errors = Vec::new();
        if let Some(engine) = &input.engine {
            if !engine_on_wing(project) && !masses.iter().any(|(name, _)| *name == engine.mass) {
                errors.push(InputError::new(
                    "load_cases.regulation.engine.mass",
                    format!("unknown concentrated mass \"{}\"", engine.mass),
                ));
            }
        }
        let nose_gear = nose_gear(project, derived, input, &mut errors);
        let main_gear = fuselage_main_gear(project, derived, input, &mut errors);
        if !errors.is_empty() {
            return Err(errors);
        }
        // the fuselage torsion lever of the fin cases from the fin deck's own
        // centre of pressure (unless overridden)
        let fin_heights = if given.fin_deck
            && !given.fins_on_tips
            && input.vertical_tail_center_of_pressure_height_m.is_none()
        {
            fin_deck_center_heights(project, derived, ac, given.fin_cases)?
        } else {
            None
        };
        // spanwise centres of the opposite panel loads of the V-tail
        let lateral_centers = given.v_tail.map_or(Vec::new(), |v| {
            given
                .lateral
                .iter()
                .map(|condition| {
                    condition
                        .iter()
                        .map(|(_, _, value)| v.opposite_center_m(ac, value))
                        .collect()
                })
                .collect()
        });
        let wing_root_x = project.components.wing.placement.root_leading_edge_x_m;
        // routing: each load to the cantilever whose free side (clamp frame
        // to free end and beyond) contains its point of action
        let installed = given
            .installation
            .filter(|_| !engine_on_wing(project))
            .and_then(|(engine, name)| {
                let (_, cs23::PointMass { mass_kg, x_m }) =
                    masses.iter().find(|(n, _)| n == name).cloned()?;
                Some(cs23::InstalledEngine {
                    engine: engine.clone(),
                    x_m,
                    inside_mass_kg: mass_kg,
                    axis_z_m: project
                        .components
                        .fuselage
                        .as_ref()
                        .and_then(|f| f.height_at(x_m))
                        .map_or(0.0, |h| h.axis_z_m),
                })
            });
        // fins on the wing tips load the fuselage through the wing at the spar
        // frames, not the rear cantilever
        let fins_on_wing = project
            .components
            .vertical_tail
            .as_ref()
            .is_some_and(|f| f.wing_tips().is_some());
        Ok(Cantilevers {
            given,
            masses,
            ground_masses,
            nose_gear,
            main_gear,
            fin_heights,
            lateral_centers,
            wing_root_x,
            installed,
            fins_on_wing,
        })
    }

    /// Is `x` at or beyond the free end of the cantilever?
    fn beyond_free_end(&self, segment: &FuselageSegment, x: f64) -> bool {
        if segment.is_forward(self.wing_root_x) {
            x <= segment.sections.first().map_or(0.0, |s| s.x_m)
        } else {
            x >= segment.sections.last().map_or(0.0, |s| s.x_m)
        }
    }

    /// What acts on the free side of the cantilever.
    fn content_of(&self, segment: &FuselageSegment) -> cs23::CantileverContent {
        let forward = segment.is_forward(self.wing_root_x);
        let clamp = segment.clamp_x_m(forward);
        let free_side = |x: f64| if forward { x <= clamp } else { x >= clamp };
        cs23::CantileverContent {
            horizontal_surface: free_side(self.given.ac.tail_x_m),
            fin: !self.fins_on_wing
                && self
                    .given
                    .ac
                    .fin
                    .is_some_and(|f| free_side(f.center_of_pressure_x_m)),
            landing_inertia: true,
            engine: self
                .installed
                .clone()
                .filter(|e| free_side(e.x_m))
                .map(|e| cs23::InstalledEngine {
                    inside_mass_kg: if self.beyond_free_end(segment, e.x_m) {
                        0.0
                    } else {
                        e.inside_mass_kg
                    },
                    ..e
                }),
            nose_gear: self.nose_gear.clone().filter(|g| free_side(g.wheel_x_m)),
            main_gear: self.main_gear.filter(|g| free_side(g.attachment_x_m)),
        }
    }

    /// The regulation cases of a cantilever: forward (free end first) or
    /// rear (free end last); a mass at the free-end section (e.g. on the
    /// firewall) is introduced by that frame: it counts on the free side.
    fn loads(&self, segment: &FuselageSegment) -> Vec<cs23::FuselageLoad> {
        let given = self.given;
        let masses_beyond = |masses: &[(String, cs23::PointMass)]| -> Vec<cs23::PointMass> {
            masses
                .iter()
                .filter(|(_, p)| self.beyond_free_end(segment, p.x_m))
                .map(|(_, p)| *p)
                .collect()
        };
        let content = self.content_of(segment);
        let horizontal_surface = content.horizontal_surface;
        let free_masses = masses_beyond(&self.masses);
        let mut loads = cs23::cantilever_fuselage_loads(
            given.ac,
            content,
            given.tail_values,
            &free_masses,
            &masses_beyond(&self.ground_masses),
            self.fin_heights.as_deref(),
            given.n_landing,
        );
        if let Some(v) = given.v_tail.filter(|_| horizontal_surface) {
            for (condition, centers) in given.lateral.iter().zip(&self.lateral_centers) {
                let key = condition.first().map(|(title, ..)| title.clone());
                loads.extend(
                    v.data
                        .fuselage_loads(
                            given.ac,
                            condition,
                            centers,
                            v.panel.symmetric_center_m(),
                            &free_masses,
                        )
                        .into_iter()
                        .map(|load| cs23::FuselageLoad {
                            alternatives: key.clone(),
                            ..load
                        }),
                );
            }
        }
        loads
    }
}

/// Nose wheel and main gear of the input; a point that does not resolve
/// goes to `errors`.
fn nose_gear(
    project: &Project,
    derived: &Derived,
    input: &RegulationLoadInput,
    errors: &mut Vec<InputError>,
) -> Option<cs23::NoseGear> {
    match &input.nose_gear {
        Some(gear) => {
            let wheel = point(
                derived,
                &gear.wheel,
                "load_cases.regulation.nose_gear.wheel",
            );
            let main = point(
                derived,
                &gear.main_gear,
                "load_cases.regulation.nose_gear.main_gear",
            );
            match (wheel, main) {
                (Ok((x, z)), Ok((main_x, _))) => {
                    let axis_z = project
                        .components
                        .fuselage
                        .as_ref()
                        .and_then(|f| f.height_at(x))
                        .map_or(0.0, |h| h.axis_z_m);
                    Some(cs23::NoseGear {
                        wheel_x_m: x,
                        ground_below_axis_m: axis_z - z,
                        main_gear_x_m: main_x,
                        cg_above_ground_m: (0..project.mass_cases.len())
                            .map(|m| cg_height_m(project, derived, m) - z)
                            .collect(),
                    })
                }
                (a, b) => {
                    errors.extend(a.err());
                    errors.extend(b.err());
                    None
                }
            }
        }
        None => None,
    }
}

/// Height z of the centre of gravity of a mass case [m] from the mass
/// breakdown; without one (or without a position in it) the wing root
/// leading edge as a stand-in (reported by the check `landing_gear_loads`).
fn cg_height_m(project: &Project, derived: &Derived, mass_case: usize) -> f64 {
    derived
        .mass_breakdown
        .as_ref()
        .and_then(|b| b.cases.get(mass_case)?.cg_m)
        .map_or(
            project.components.wing.placement.root_leading_edge_z_m,
            |cg| cg[2],
        )
}

/// The main gear when its mass item (`nose_gear.main_gear_mass`) is
/// attached to the fuselage; what does not resolve goes to `errors`.
fn fuselage_main_gear(
    project: &Project,
    derived: &Derived,
    input: &RegulationLoadInput,
    errors: &mut Vec<InputError>,
) -> Option<cs23::FuselageMainGear> {
    let gear = input.nose_gear.as_ref()?;
    let name = gear.main_gear_mass.as_ref()?;
    let path = "load_cases.regulation.nose_gear.main_gear_mass";
    let Some(item) = super::mass_item(project, name) else {
        errors.push(InputError::new(
            path,
            format!("unknown item \"{name}\" of the mass breakdown"),
        ));
        return None;
    };
    if item.attached_to != MassAttachment::Fuselage {
        return None;
    }
    let position = item
        .extended_position
        .map(|p| [p.x_m, p.y_m, p.z_m])
        .or_else(|| crate::project::masses::item_position(item, derived));
    let Some([x, y, _]) = position else {
        errors.push(InputError::new(
            path,
            format!("position of \"{name}\" unknown"),
        ));
        return None;
    };
    // an unknown point is reported by `nose_gear`
    let contact = derived.points.get(&gear.main_gear)?;
    let axis_z = project
        .components
        .fuselage
        .as_ref()
        .and_then(|f| f.height_at(x))
        .map_or(0.0, |h| h.axis_z_m);
    Some(cs23::FuselageMainGear {
        attachment_x_m: x,
        contact_x_m: contact.x_m,
        half_track_m: y.abs(),
        ground_below_axis_m: axis_z - contact.z_m,
    })
}

/// Loads of a cut from one fuselage case.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct CutLoads {
    /// Shear force and bending moment of the vertical case [N], [N m].
    vertical: [f64; 2],
    /// The same of the horizontal case.
    horizontal: [f64; 2],
    torsion_n_m: f64,
}

/// The loads at the cut `x` of a case as the deck computes them: the
/// resultant on every cut, a point load on the cuts between it and the
/// clamp.
fn cut_loads(case: &ResolvedFuselageCase, x: f64) -> CutLoads {
    let x_v = case.vertical_force_x_m;
    let x_h = case.horizontal_force_x_m.unwrap_or(x_v);
    let mut sum = CutLoads {
        vertical: [case.vertical_force_n, (x_v - x) * case.vertical_force_n],
        horizontal: [case.horizontal_force_n, (x_h - x) * case.horizontal_force_n],
        torsion_n_m: case.torsion_moment_n_m,
    };
    for p in &case.point_loads {
        let (low, high) = (p.x_m.min(p.clamp_x_m), p.x_m.max(p.clamp_x_m));
        // half the resolution: a load 1 mm off a cut is not on it
        if x < low - 0.5 * CUT_MERGE_M || x > high + 0.5 * CUT_MERGE_M {
            continue;
        }
        let arm = p.x_m - x;
        sum.vertical[0] += p.vertical_force_n;
        sum.vertical[1] += arm * p.vertical_force_n;
        sum.horizontal[0] += p.horizontal_force_n;
        sum.horizontal[1] += arm * p.horizontal_force_n;
        sum.torsion_n_m += p.torsion_moment_n_m;
    }
    sum
}

/// Relative difference below which a case does not count as larger than one
/// that is already chosen [-]: above the rounding of the deck loads (0.1 N of
/// some kN), far below any effect on a margin.
const SELECTION_TOLERANCE: f64 = 1e-4;

/// Indices of the alternatives that are extreme at some cut. Without side
/// force and torsion: the largest and the smallest shear force and bending
/// moment; else the largest resultant shear force, the largest resultant
/// bending moment and the largest torsion of the cut.
fn critical_alternatives(cases: &[ResolvedFuselageCase], cuts: &[f64]) -> Vec<usize> {
    let lateral = cases.iter().any(|c| {
        c.torsion_moment_n_m != 0.0
            || c.horizontal_force_n != 0.0
            || c.point_loads
                .iter()
                .any(|p| p.horizontal_force_n != 0.0 || p.torsion_moment_n_m != 0.0)
    });
    let measures = |l: &CutLoads| -> Vec<f64> {
        if lateral {
            vec![
                l.vertical[0].hypot(l.horizontal[0]),
                l.vertical[1].hypot(l.horizontal[1]),
                l.torsion_n_m.abs(),
            ]
        } else {
            vec![l.vertical[0], -l.vertical[0], l.vertical[1], -l.vertical[1]]
        }
    };
    let mut chosen: Vec<usize> = Vec::new();
    for &x in cuts {
        let values: Vec<Vec<f64>> = cases.iter().map(|c| measures(&cut_loads(c, x))).collect();
        for measure in 0..values.first().map_or(0, Vec::len) {
            let value = |k: usize| values[k][measure];
            let Some(best) = (0..cases.len()).max_by(|&a, &b| value(a).total_cmp(&value(b))) else {
                continue;
            };
            let enough = value(best) - SELECTION_TOLERANCE * value(best).abs();
            // the smallest load of cases that all act in one direction is
            // no load at all: the other cases or zero cover it
            if value(best) > 0.0 && !chosen.iter().any(|&k| value(k) >= enough) {
                chosen.push(best);
            }
        }
    }
    chosen.sort_unstable();
    chosen
}

/// Of resolved loads with their key [`cs23::FuselageLoad::alternatives`]
/// the ones for the deck: every load without a key and the critical ones of
/// each key, in the given order.
fn select(
    candidates: Vec<(Option<String>, ResolvedFuselageCase, GeneratedCase)>,
    cuts: &[f64],
) -> Vec<(ResolvedFuselageCase, GeneratedCase)> {
    let mut keep = vec![false; candidates.len()];
    let mut done: Vec<&String> = Vec::new();
    for (k, (key, ..)) in candidates.iter().enumerate() {
        let Some(key) = key else {
            keep[k] = true;
            continue;
        };
        if done.contains(&key) {
            continue;
        }
        done.push(key);
        let members: Vec<usize> = (k..candidates.len())
            .filter(|&j| candidates[j].0.as_ref() == Some(key))
            .collect();
        let cases: Vec<ResolvedFuselageCase> =
            members.iter().map(|&j| candidates[j].1.clone()).collect();
        for i in critical_alternatives(&cases, cuts) {
            keep[members[i]] = true;
        }
    }
    candidates
        .into_iter()
        .zip(keep)
        .filter_map(|((_, case, row), keep)| keep.then_some((case, row)))
        .collect()
}

/// The lumps of the line mass per loading, gear retracted and extended.
struct LumpTable {
    /// `Loading::Largest`, then the mass cases; each in flight and on the
    /// ground.
    lumps: Vec<[Vec<fuselage_mass::MassLump>; 2]>,
}

impl LumpTable {
    fn new(project: &Project, derived: &Derived, cuts: &[f64], forward: bool) -> Self {
        let of = |loading, ground| {
            fuselage_mass::line_mass(project, derived, loading, ground)
                .map(|mass| mass.lumps(cuts, forward))
                .unwrap_or_default()
        };
        let loadings = std::iter::once(fuselage_mass::Loading::Largest)
            .chain((0..project.mass_cases.len()).map(fuselage_mass::Loading::Case));
        LumpTable {
            lumps: loadings.map(|l| [of(l, false), of(l, true)]).collect(),
        }
    }

    fn get(&self, load: &cs23::FuselageLoad) -> &[fuselage_mass::MassLump] {
        &self.lumps[load.mass_case.map_or(0, |m| m + 1)][usize::from(load.ground)]
    }
}

/// The stations of the section cuts of a segment [m].
fn cuts_of(segment: &FuselageSegment) -> Vec<f64> {
    segment.sections.iter().map(|s| s.x_m).collect()
}

/// The fuselage cases of all segments in the order of the project; their
/// report rows are appended to `report`.
pub(super) fn fuselage_cases(
    given: &FuselageCaseInput,
    report: &mut Vec<GeneratedCase>,
) -> Result<Vec<ResolvedFuselageCase>, Vec<InputError>> {
    let cantilevers = Cantilevers::new(given)?;
    let mut fuselage = Vec::new();
    for (index, segment) in given.segments().iter().enumerate() {
        let (Some(first), Some(last)) = (segment.sections.first(), segment.sections.last()) else {
            continue;
        };
        let ends_x_m = (first.x_m, last.x_m);
        if segment
            .derived
            .as_ref()
            .is_some_and(|d| d.end == CantileverEnd::CarryThrough)
        {
            carry_through_cases(
                &cantilevers,
                (index, segment),
                ends_x_m,
                &mut fuselage,
                report,
            );
        } else {
            cantilever_cases(
                &cantilevers,
                (index, segment),
                ends_x_m,
                &mut fuselage,
                report,
            );
        }
    }
    Ok(fuselage)
}

/// The title of a case with `tag`, cut to the RULA title field.
fn deck_title(title: &str, tag: &str) -> String {
    let room = crate::section::fuselage::RULA_TITLE_COLS.len() - tag.len();
    let mut head = title.to_string();
    while head.len() > room {
        head.pop();
    }
    head + tag
}

/// The cases of the carry-through between the spar frames
/// (`main_x`, `rear_x`): the loads of both cantilevers with the reaction of
/// the spar frame on the loaded side.
fn carry_through_cases(
    cantilevers: &Cantilevers,
    (index, segment): (usize, &FuselageSegment),
    (main_x, rear_x): (f64, f64),
    fuselage: &mut Vec<ResolvedFuselageCase>,
    report: &mut Vec<GeneratedCase>,
) {
    let given = cantilevers.given;
    let FuselageCaseInput {
        project, derived, ..
    } = *given;
    let bay_torque_fractions =
        crate::project::carry_through::bay_torque_fractions(project, derived);
    // the spar frame whose fittings react the side load
    let side_load_main = project
        .components
        .wing
        .carry_through
        .as_ref()
        .map_or(DEFAULT_SIDE_LOAD_FRAME, CarryThrough::side_load_frame)
        == SparFrame::Main;
    for source in given.segments().iter().filter(|s| {
        s.derived
            .as_ref()
            .is_some_and(|d| d.end != CantileverEnd::CarryThrough)
    }) {
        if source.sections.is_empty() {
            continue;
        }
        let forward = source.is_forward(cantilevers.wing_root_x);
        let mut cuts = cuts_of(source);
        cuts.extend(cuts_of(segment));
        cuts.sort_by(f64::total_cmp);
        cuts.dedup_by(|b, a| (*b - *a).abs() < CUT_MERGE_M);
        // support: the spar frame on the loaded side; clamp: the
        // other one
        let (support_x, clamp_x) = if forward {
            (main_x, rear_x)
        } else {
            (rear_x, main_x)
        };
        let table = LumpTable::new(project, derived, &cuts, forward);
        let mut candidates = Vec::new();
        for load in cantilevers.loads(source) {
            let lumps = table.get(&load);
            let lumped_kg: f64 = lumps.iter().map(|l| l.mass_kg).sum();
            let mut point_loads =
                fuselage_point_loads(lumps, load.inertia_load_factor, &cuts, forward, clamp_x);
            for p in &mut point_loads {
                p.torsion_moment_n_m = 0.0;
            }
            point_loads.retain(|p| p.vertical_force_n != 0.0);
            // a yawing moment (engine, one wheel) is reacted like the
            // side force below: by the x couple of the support frame
            for &m in &load.free_moments {
                let vertical_only = cs23::FreeMoments {
                    yawing_n_m: 0.0,
                    ..m
                };
                point_loads.extend(moment_couple(&vertical_only, forward, clamp_x, &cuts));
            }
            let vertical = round_decimals(load.vertical_force_n, FORCE_DECIMALS);
            let x_v = round_decimals(load.vertical_force_x_m, LENGTH_DECIMALS);
            // the spar frame reaction from the moments about the
            // clamp frame: the cut moment vanishes there
            let moment: f64 = vertical * (x_v - clamp_x)
                + point_loads
                    .iter()
                    .map(|p| p.vertical_force_n * (p.x_m - clamp_x))
                    .sum::<f64>();
            let reaction = round_decimals(-moment / (support_x - clamp_x), POINT_FORCE_DECIMALS);
            point_loads.push(FuselageDeckPointLoad {
                x_m: support_x,
                vertical_force_n: reaction + 0.0,
                horizontal_force_n: 0.0,
                torsion_moment_n_m: 0.0,
                clamp_x_m: clamp_x,
                source: format!(
                    "RUPL: reaction of the {} spar frame x = {support_x} m (moments about \
                             the {} spar frame x = {clamp_x} m)",
                    if forward { "main" } else { "rear" },
                    if forward { "rear" } else { "main" }
                ),
            });
            // lateral force: reacted at the support frame when its
            // fittings take y, else through the bay to the y
            // fittings of the other frame (input `side_load_frame`,
            // default the main spar), its moment about z reacted
            // by the x couple of the support frame; torsion:
            // reacted at the frames (z couples)
            let horizontal = if forward == side_load_main {
                0.0
            } else {
                round_decimals(load.horizontal_force_n, FORCE_DECIMALS)
            };
            let x_h = (horizontal != 0.0).then_some(support_x);
            // torsion: the share of the torque arriving at the
            // support frame that passes the bay to the other frame
            // (input, docs/PROJECT.md "Torque between the spar
            // frames"); the rest goes into the wing at the support
            let bay_torque_fraction = bay_torque_fractions[if forward { 0 } else { 1 }];
            let torsion = round_decimals(
                bay_torque_fraction * load.torsion_moment_n_m,
                MOMENT_DECIMALS,
            ) + 0.0;
            // the source side as a tag, the title cut to the RULA
            // title field
            let tag = if forward { " [v]" } else { " [h]" };
            let title = deck_title(&load.title, tag);
            let row = GeneratedCase {
                component: format!(
                    "{} {}",
                    ComponentKind::FuselageSegment.label(),
                    segment.name
                ),
                title: title.clone(),
                paragraph: load.paragraph.into(),
                mass_case: None,
                load_factor: None,
                speed_kmh: None,
                force_n: Some(vertical),
                detail: format!(
                    "F_V bei x = {x_v:.3} m, Spantreaktion {reaction:.0} N bei x = \
                             {support_x:.3} m, F_H = {horizontal:.0} N, M_D = {torsion:.0} N m \
                             (Anteil {bay_torque_fraction} des Torsionsmoments {:.0} N m durch das \
                             Feld zwischen den Holmspanten); Rumpfmassen {lumped_kg:.1} kg mit n = \
                             {:.2}",
                    load.torsion_moment_n_m, load.inertia_load_factor
                ),
            };
            let case = ResolvedFuselageCase {
                segment: index,
                title,
                vertical_force_n: vertical,
                horizontal_force_n: horizontal,
                torsion_moment_n_m: torsion,
                vertical_force_x_m: x_v,
                horizontal_force_x_m: x_h,
                point_loads,
            };
            candidates.push((load.alternatives, case, row));
        }
        for (case, row) in select(candidates, &cuts_of(segment)) {
            fuselage.push(case);
            report.push(row);
        }
    }
}

/// The cases of a cantilever with its sections between `first_x` and
/// `last_x`.
fn cantilever_cases(
    cantilevers: &Cantilevers,
    (index, segment): (usize, &FuselageSegment),
    (first_x, last_x): (f64, f64),
    fuselage: &mut Vec<ResolvedFuselageCase>,
    report: &mut Vec<GeneratedCase>,
) {
    let FuselageCaseInput {
        project, derived, ..
    } = *cantilevers.given;
    let forward = segment.is_forward(cantilevers.wing_root_x);
    let loads = cantilevers.loads(segment);
    let cuts = cuts_of(segment);
    let clamp_x = segment.clamp_x_m(forward);
    let table = LumpTable::new(project, derived, &cuts, forward);
    let mut candidates = Vec::new();
    for load in loads {
        let lumps = table.get(&load);
        let lumped_kg: f64 = lumps.iter().map(|l| l.mass_kg).sum();
        let mut point_loads =
            fuselage_point_loads(lumps, load.inertia_load_factor, &cuts, forward, clamp_x);
        for m in &load.free_moments {
            point_loads.extend(moment_couple(m, forward, clamp_x, &cuts));
        }
        // surface or ground load points inside the segment (a canard or
        // a wheel on the forward cantilever without a
        // firewall): their part is a RUPL point load, which
        // loads only the cuts between it and the clamp; the RULA
        // resultant keeps the masses beyond the free end
        let mut load = load;
        let inside = |x: f64| {
            cuts.iter().any(|&c| {
                if forward {
                    c < x - CUT_MERGE_M
                } else {
                    c > x + CUT_MERGE_M
                }
            })
        };
        for part in std::mem::take(&mut load.surface_points) {
            if !inside(part.x_m) {
                continue;
            }
            let rest = load.vertical_force_n - part.vertical_force_n;
            let rest_moment =
                load.vertical_force_n * load.vertical_force_x_m - part.vertical_force_n * part.x_m;
            load.vertical_force_x_m = if rest.abs() > ROUNDING_NOISE {
                rest_moment / rest
            } else if forward {
                first_x
            } else {
                last_x
            };
            load.vertical_force_n = rest;
            if part.horizontal_force_n != 0.0 {
                load.horizontal_force_n -= part.horizontal_force_n;
                load.horizontal_force_x_m = None;
            }
            load.torsion_moment_n_m -= part.torsion_moment_n_m;
            point_loads.push(FuselageDeckPointLoad {
                x_m: round_decimals(part.x_m, LENGTH_DECIMALS),
                vertical_force_n: round_decimals(part.vertical_force_n, POINT_FORCE_DECIMALS) + 0.0,
                horizontal_force_n: round_decimals(part.horizontal_force_n, POINT_FORCE_DECIMALS)
                    + 0.0,
                torsion_moment_n_m: round_decimals(part.torsion_moment_n_m, POINT_MOMENT_DECIMALS)
                    + 0.0,
                clamp_x_m: clamp_x,
                source: format!(
                    "RUPL: load at its point x = {:.3} m inside the segment (acts on \
                         the cuts between it and the clamp)",
                    part.x_m
                ),
            });
        }
        let vertical = round_decimals(load.vertical_force_n, FORCE_DECIMALS);
        let horizontal = round_decimals(load.horizontal_force_n, FORCE_DECIMALS);
        let torsion = round_decimals(load.torsion_moment_n_m, MOMENT_DECIMALS);
        let x_v = round_decimals(load.vertical_force_x_m, LENGTH_DECIMALS);
        let x_h = load
            .horizontal_force_x_m
            .map(|x| round_decimals(x, LENGTH_DECIMALS));
        let title = deck_title(&load.title, "");
        let row = GeneratedCase {
            component: format!(
                "{} {}",
                ComponentKind::FuselageSegment.label(),
                segment.name
            ),
            title: title.clone(),
            paragraph: load.paragraph.into(),
            mass_case: None,
            load_factor: None,
            speed_kmh: None,
            force_n: Some(vertical),
            detail: format!(
                "F_V bei x = {x_v:.3} m, F_H = {horizontal:.0} N{}, M_D = {torsion:.0} N m{}",
                x_h.map(|x| format!(" bei x = {x:.3} m"))
                    .unwrap_or_default(),
                if point_loads.is_empty() {
                    String::new()
                } else {
                    format!(
                            "; Rumpfmassen im Segment {lumped_kg:.1} kg mit n = {:.2} als {} RUPL-Lasten",
                            load.inertia_load_factor,
                            point_loads.len()
                        )
                }
            ),
        };
        let case = ResolvedFuselageCase {
            segment: index,
            title,
            vertical_force_n: vertical,
            horizontal_force_n: horizontal,
            torsion_moment_n_m: torsion,
            vertical_force_x_m: x_v,
            horizontal_force_x_m: x_h,
            point_loads,
        };
        candidates.push((load.alternatives, case, row));
    }
    for (case, row) in select(candidates, &cuts) {
        fuselage.push(case);
        report.push(row);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn case(forces: &[(f64, f64)], resultant: (f64, f64)) -> ResolvedFuselageCase {
        ResolvedFuselageCase {
            segment: 0,
            title: String::new(),
            vertical_force_n: resultant.0,
            horizontal_force_n: 0.0,
            torsion_moment_n_m: 0.0,
            vertical_force_x_m: resultant.1,
            horizontal_force_x_m: None,
            point_loads: forces
                .iter()
                .map(|&(vertical_force_n, x_m)| FuselageDeckPointLoad {
                    x_m,
                    vertical_force_n,
                    horizontal_force_n: 0.0,
                    torsion_moment_n_m: 0.0,
                    clamp_x_m: 2.0,
                    source: String::new(),
                })
                .collect(),
        }
    }

    /// Rear cantilever with cuts at 3.45 m and 3.825 m, moment at 3.80 m: a
    /// second force 0.1 m further aft would put 1000 / 0.1 = 10000 N on the
    /// cut 3.825 m, which lies outboard of the moment and carries nothing.
    /// Cut 3.45 m: no shear force, 1000 N m nose up (deck: negative) and
    /// 500 N m yawing. At 3.8245 m (rounded to a cut or 1 mm ahead of it) the
    /// moment acts at the cut.
    #[test]
    fn no_cut_between_the_forces_of_a_couple() {
        let cuts = [3.45, 3.825, 4.2];
        let moment = |x_m| cs23::FreeMoments {
            x_m,
            nose_up_n_m: 1000.0,
            yawing_n_m: 500.0,
        };
        let at = |x_m: f64, cut: f64| {
            let mut c = case(&[], (0.0, 4.2));
            c.point_loads = moment_couple(&moment(x_m), false, 3.45, &cuts).to_vec();
            cut_loads(&c, cut)
        };
        assert_eq!(at(3.8, 3.825), CutLoads::default());
        for x in [3.8, 3.8245, 3.824, 3.9] {
            let l = at(x, 3.45);
            assert_eq!((l.vertical[0], l.horizontal[0]), (0.0, 0.0));
            // forces rounded to 0.1 N on at most 0.1 m
            assert!((l.vertical[1] + 1000.0).abs() < 0.01, "{l:?}");
            assert!((l.horizontal[1] - 500.0).abs() < 0.01, "{l:?}");
        }
        // forward cantilever, cuts ahead of the wheel at 0.35 m
        let wheel = moment_couple(&moment(0.35), true, 2.0, &[0.3, 0.4, 2.0]);
        assert_eq!([wheel[0].x_m, wheel[1].x_m], [0.35, 0.301]);
    }

    /// Rear cantilever, clamp at x = 2 m, tail at 6 m, baggage at 3 m, cuts
    /// at 2, 4 and 6 m. Case A: tail load -5000 N, no baggage. Case B: tail
    /// load -4900 N with 1000 N of baggage inertia. Clamp:
    /// A: Q = -5000 N, M = -5000 * 4 = -20000 N m;
    /// B: Q = -5900 N, M = -4900 * 4 - 1000 * 1 = -20600 N m.
    /// Cut 4 m: A -10000 N m, B -9800 N m. Both are needed; case C with
    /// -4800 N and 500 N lies between them at every cut.
    #[test]
    fn alternatives_with_their_own_line_mass() {
        let a = case(&[], (-5000.0, 6.0));
        let b = case(&[(-1000.0, 3.0)], (-4900.0, 6.0));
        let c = case(&[(-500.0, 3.0)], (-4800.0, 6.0));
        assert_eq!(cut_loads(&a, 2.0).vertical, [-5000.0, -20000.0]);
        assert_eq!(cut_loads(&b, 2.0).vertical, [-5900.0, -20600.0]);
        assert_eq!(cut_loads(&b, 4.0).vertical, [-4900.0, -9800.0]);
        assert_eq!(critical_alternatives(&[a, c, b], &[2.0, 4.0, 6.0]), [0, 2]);
    }
}
