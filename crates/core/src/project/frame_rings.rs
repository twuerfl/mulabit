//! Fuselage frames with a profile (`frames[].profile_name`, docs/PROJECT.md
//! "Frame profiles"): the mass of the ring and a check of its bending
//! stiffness. A frame without a profile has neither.
//!
//! The check is a hint for preliminary design, not a margin. The panel and
//! column buckling checks take every frame as a rigid support; the criterion
//! of Shanley says from which bending stiffness on that is likely for a
//! stiffened shell in bending ([`SHANLEY_FRAME_COEFFICIENT`]).
//!
//! Not covered: strength of the frame (load introduction, cutout bays, cabin
//! pressure), frames that are no closed rings, joints. The normal modes and the
//! cutout bay keep the frame rigid in its plane.

use super::buckling::crippling::{profile_elements, profile_stiffness, ElementLaminate};
use super::build::ComponentKind;
use super::checks::{CheckDiagnostic, CheckSeverity};
use super::critical::deck_key;
use super::layup;
use super::masses::{self, MassRow, MassRowKind};
use super::model::*;
use super::summary::DeckRun;
use super::InputError;
use crate::laminate::Lamina;
use crate::output::json::{CutLoadsOut, Output};
use crate::tolerance::DERIVED_POSITION_M;

/// Shanley's coefficient C_f = E I_f L/(M D^2) [-]: below it general
/// instability of a stiffened cylinder in bending may be expected, above it
/// the likelihood is small. E I_f: bending stiffness of a frame, L: frame
/// spacing, M: bending moment, D: diameter. Value and wording: H. Becker,
/// *Handbook of Structural Stability, Part VI - Strength of Stiffened Curved
/// Plates and Shells*, NACA TN 3786 (1958), p. 24, eq. (14) and (15), after
/// F. R. Shanley, J. Aeronautical Sciences 16 (1949), pp. 590-592 (not
/// consulted). L as the frame spacing: General Dynamics Convair GDC-DDG66-008
/// (1966), p. 98, eq. (7-1). It is the cutoff of tests with small metal
/// cylinders with stringers and frames; sandwich shells were not among them.
pub const SHANLEY_FRAME_COEFFICIENT: f64 = 1.0 / 16_000.0;

/// Suffix of the row name of a ring in the mass table (`<frame>_ring`).
pub const RING_ROW_SUFFIX: &str = "_ring";

const MM_PER_M: f64 = 1000.0;
/// N mm^2 per N m^2.
const N_MM2_PER_N_M2: f64 = MM_PER_M * MM_PER_M;

/// The ring of one frame.
#[derive(Clone, Debug, PartialEq)]
pub struct FrameRing {
    /// Name of the frame.
    pub frame: String,
    /// Display name of the frame.
    pub label: String,
    /// Name of its profile.
    pub profile: String,
    /// Station [m].
    pub x_m: f64,
    /// Middle of the ring [m].
    pub z_m: f64,
    /// Length: perimeter of the fuselage as an ellipse [m].
    pub perimeter_m: f64,
    /// Mass [kg].
    pub mass_kg: f64,
    /// Half width and half height of the fuselage [m].
    pub half_axes_m: [f64; 2],
}

impl FrameRing {
    /// The ring as an item of the stick model, with the inertia of a thin
    /// ring: points (a cos t, b sin t), evenly spread over t.
    pub(super) fn mass_item(&self) -> MassItem {
        let [a, b] = self.half_axes_m;
        MassItem {
            name: format!("{}{RING_ROW_SUFFIX}", self.frame),
            label: Some(format!("Spant {}", self.label)),
            category: MassCategory::Empty,
            mass_kg: self.mass_kg,
            attached_to: MassAttachment::Fuselage,
            at: None,
            position: Some(ItemPosition {
                x_m: self.x_m,
                y_m: 0.0,
                z_m: self.z_m,
            }),
            mirrored: false,
            extended_position: None,
            inertia_kg_m2: Some(InertiaTensor {
                xx: 0.5 * self.mass_kg * (a * a + b * b),
                yy: 0.5 * self.mass_kg * b * b,
                zz: 0.5 * self.mass_kg * a * a,
                xy: 0.0,
                xz: 0.0,
                yz: 0.0,
            }),
            inertia_box: None,
            source: None,
            note: None,
        }
    }
}

/// The profile of a frame; None: it has none, or an unknown one (an input
/// error).
fn frame_profile<'a>(laminates: &'a Laminates, frame: &Frame) -> Option<&'a SectionProfile> {
    layup::section_profile(laminates, frame.profile_name.as_deref()?)
}

/// Stack of the elements of a profile that do not lie on the skin.
fn outside_stack<'a>(
    laminates: &'a Laminates,
    definition: &SectionProfile,
    base: &'a Stack,
) -> Option<&'a Stack> {
    match definition.profile.flange_stack.as_deref() {
        Some(name) => layup::stack(laminates, name),
        None => Some(base),
    }
}

/// Mass per length of a profile for frames [kg/m]; None: it is not complete
/// ([`is_frame_profile`]).
pub fn mass_per_length_kg_per_m(laminates: &Laminates, definition: &SectionProfile) -> Option<f64> {
    let width_m = definition.width_m?;
    let base = layup::stack(laminates, definition.stack.as_deref()?)?;
    let outside = outside_stack(laminates, definition, base)?;
    let outside_m: f64 = definition.profile.outside_widths_m(width_m).iter().sum();
    let areal = |stack| masses::stack_areal_mass_kg_per_m2(laminates, stack);
    Some(areal(base)? * width_m + areal(outside)? * outside_m)
}

/// Can a frame use the profile: has it a width and a stack, and no stack with
/// a thickness that varies over a span?
pub fn is_frame_profile(laminates: &Laminates, definition: &SectionProfile) -> bool {
    mass_per_length_kg_per_m(laminates, definition).is_some()
}

/// Bending stiffness E I of a profile in the plane of the frame about its
/// centroid [N m^2], without a share of the skin; None: the profile is not
/// complete or a stack has no stiffness.
pub fn bending_stiffness_n_m2(laminates: &Laminates, definition: &SectionProfile) -> Option<f64> {
    let base = layup::stack(laminates, definition.stack.as_deref()?)?;
    let outside = outside_stack(laminates, definition, base)?;
    let laminate = |stack| {
        let layers = layup::stack_laminas(laminates, stack, &[], 0.0)?;
        let layers: Vec<Lamina> = layers.into_iter().map(|(lamina, _)| lamina).collect();
        ElementLaminate::of(&layers)
    };
    let (elements, complete) = profile_elements(
        Some(&definition.profile),
        laminate(base)?,
        definition.width_m? * MM_PER_M,
        laminate(outside),
    );
    let (_, stiffness_n_mm2) = profile_stiffness(elements.iter());
    (complete && stiffness_n_mm2 > 0.0).then_some(stiffness_n_mm2 / N_MM2_PER_N_M2)
}

/// The profiles that frames use, in file order.
pub(super) fn used_profiles(project: &Project) -> Vec<&SectionProfile> {
    let (Some(laminates), Some(fuselage)) = (&project.laminates, &project.components.fuselage)
    else {
        return Vec::new();
    };
    let is_used = |p: &&SectionProfile| {
        let mut frames = fuselage.frames.iter();
        frames.any(|f| f.profile_name.as_deref() == Some(p.name.as_str()))
    };
    laminates.profiles.iter().filter(is_used).collect()
}

/// The ring of one frame; None: no profile, or no fuselage at its station.
pub fn ring(project: &Project, frame: &Frame) -> Option<FrameRing> {
    let laminates = project.laminates.as_ref()?;
    let fuselage = project.components.fuselage.as_ref()?;
    let definition = frame_profile(laminates, frame)?;
    let (perimeter_m, _, z_m) = masses::fuselage_section(fuselage, frame.x_m);
    let mass_kg = mass_per_length_kg_per_m(laminates, definition)? * perimeter_m;
    let half_width = fuselage.half_width_at(frame.x_m)?;
    let height = fuselage.height_at(frame.x_m)?;
    (mass_kg > 0.0).then(|| FrameRing {
        frame: frame.name.clone(),
        label: frame.label.clone().unwrap_or_else(|| frame.name.clone()),
        profile: definition.name.clone(),
        x_m: frame.x_m,
        z_m,
        perimeter_m,
        mass_kg,
        half_axes_m: [half_width, 0.5 * (height.upper_m + height.lower_m)],
    })
}

/// The rings of all frames with a profile.
pub fn rings(project: &Project) -> Vec<FrameRing> {
    let frames = project.components.fuselage.iter().flat_map(|f| &f.frames);
    frames.filter_map(|f| ring(project, f)).collect()
}

/// Rows of the rings in the mass table.
pub(super) fn mass_rows(project: &Project) -> Vec<MassRow> {
    let row = |ring: FrameRing| MassRow {
        name: format!("{}{RING_ROW_SUFFIX}", ring.frame),
        label: format!("Rumpf: Spant {}", ring.label),
        kind: MassRowKind::Frame,
        category: MassCategory::Empty,
        attached_to: "fuselage".into(),
        mass_kg: ring.mass_kg,
        count: 1,
        cg_m: Some([ring.x_m, 0.0, ring.z_m]),
        note: Some(format!(
            "Profil {} über den ganzen Umfang ({:.3} m)",
            ring.profile, ring.perimeter_m
        )),
    };
    rings(project).into_iter().map(row).collect()
}

/// Bending stiffness a frame needs after Shanley [N m^2]
/// ([`SHANLEY_FRAME_COEFFICIENT`]).
pub fn required_stiffness_n_m2(moment_n_m: f64, diameter_m: f64, spacing_m: f64) -> f64 {
    SHANLEY_FRAME_COEFFICIENT * moment_n_m * diameter_m * diameter_m / spacing_m
}

/// Mean distance to the neighbouring frames [m], with one neighbour that
/// distance; None: there is no other frame. Frames at the same station count
/// as one.
fn frame_spacing_m(fuselage: &Fuselage, x_m: f64) -> Option<f64> {
    let distances = || fuselage.frames.iter().map(|f| f.x_m - x_m);
    let ahead = distances()
        .filter(|d| *d < -DERIVED_POSITION_M)
        .max_by(f64::total_cmp);
    let behind = distances()
        .filter(|d| *d > DERIVED_POSITION_M)
        .min_by(f64::total_cmp);
    match (ahead, behind) {
        (Some(a), Some(b)) => Some(0.5 * (b - a)),
        (a, b) => a.or(b).map(f64::abs),
    }
}

/// Bending moment of one load case at x, linear between the stations.
fn moment_at(stations: &[CutLoadsOut], x_m: f64) -> Option<f64> {
    let at_station = stations
        .iter()
        .find(|s| (s.position_m - x_m).abs() <= DERIVED_POSITION_M);
    if let Some(station) = at_station {
        return Some(station.bending_moment_n_m);
    }
    stations.windows(2).find_map(|pair| {
        let t = (x_m - pair[0].position_m) / (pair[1].position_m - pair[0].position_m);
        let (m0, m1) = (pair[0].bending_moment_n_m, pair[1].bending_moment_n_m);
        (0.0..=1.0).contains(&t).then_some(m0 + (m1 - m0) * t)
    })
}

/// Largest bending moment of a fuselage deck at x with the title of its load
/// case (LIMIT load), the vertical and the horizontal moment of a case
/// combined; None: the deck has no stations around x.
fn largest_moment(output: &Output, x_m: f64) -> Option<(f64, &str)> {
    let moment = |load_case: usize| {
        let mut cases = output.fuselage.section_loads.load_cases.iter();
        moment_at(&cases.find(|c| c.load_case == load_case)?.stations, x_m)
    };
    let cases = output.fuselage.load_cases.iter().filter_map(|case| {
        let vertical = moment(case.load_case_vertical)?;
        let horizontal = moment(case.load_case_horizontal).unwrap_or(0.0);
        Some((vertical.hypot(horizontal), case.title.trim()))
    });
    cases.max_by(|a, b| a.0.total_cmp(&b.0))
}

/// The bending stiffness of every frame with a profile against Shanley's
/// criterion: warning below it, else info. The moment is that at ultimate load
/// (LIMIT load times the safety factor), the diameter the larger one of width
/// and height, the spacing the mean of both neighbouring bays.
pub fn stiffness_checks(built: &super::Built, runs: &[DeckRun]) -> Vec<CheckDiagnostic> {
    let project = &built.project;
    let (Some(laminates), Some(fuselage)) = (&project.laminates, &project.components.fuselage)
    else {
        return Vec::new();
    };
    let decks: Vec<&DeckRun> = runs
        .iter()
        .filter(|run| run.deck.kind == ComponentKind::FuselageSegment)
        .filter(|run| !built.is_not_evaluated(&deck_key(run.deck.kind, &run.deck.name)))
        .collect();
    let check = |frame: &Frame| {
        let definition = frame_profile(laminates, frame)?;
        let name = frame.label.as_ref().unwrap_or(&frame.name);
        let diagnostic = |severity, message| CheckDiagnostic {
            severity,
            component: "fuselage".into(),
            check: "frame_stiffness".into(),
            message: format!("Spant {name} (x = {:.3} m): {message}", frame.x_m),
        };
        let skipped = |reason: &str| {
            let message = format!("Biegesteifigkeit nicht geprüft, {reason}");
            Some(diagnostic(CheckSeverity::Info, message))
        };
        let Some(stiffness) = bending_stiffness_n_m2(laminates, definition) else {
            return skipped("das Profil hat keine");
        };
        let Some(ring) = ring(project, frame) else {
            return skipped("kein Rumpfquerschnitt an dieser Stelle");
        };
        let Some(spacing_m) = frame_spacing_m(fuselage, frame.x_m) else {
            return skipped("kein zweiter Spant");
        };
        let moments = decks
            .iter()
            .filter_map(|run| largest_moment(&run.output, frame.x_m));
        let Some((limit_moment, case)) = moments.max_by(|a, b| a.0.total_cmp(&b.0)) else {
            return skipped("kein gerechneter Rumpfabschnitt an dieser Stelle");
        };
        let moment = limit_moment * project.strength.safety_factor;
        let [half_width, half_height] = ring.half_axes_m;
        let diameter_m = 2.0 * half_width.max(half_height);
        let required = required_stiffness_n_m2(moment, diameter_m, spacing_m);
        let (severity, verdict) = if stiffness >= required {
            (CheckSeverity::Info, "erreicht")
        } else {
            (CheckSeverity::Warning, "unterschreitet")
        };
        Some(diagnostic(
            severity,
            format!(
                "Biegesteifigkeit des Profils „{}“ {stiffness:.0} N m² {verdict} den Richtwert \
                 nach Shanley {required:.1} N m² (M D²/(16000 L) mit M = {moment:.0} N m \
                 Bruchlast, {case}, D = {diameter_m:.3} m, L = {spacing_m:.3} m); Anhalt aus \
                 Versuchen mit versteiften Metallzylindern, für Sandwichschalen nicht belegt, \
                 kein Festigkeitsnachweis des Spants",
                definition.name
            ),
        ))
    };
    fuselage.frames.iter().filter_map(check).collect()
}

/// Semantic rules: a frame names a known profile with a width and a stack.
pub(super) fn validate(
    fuselage: &Fuselage,
    laminates: Option<&Laminates>,
    errors: &mut Vec<InputError>,
) {
    let empty = Laminates::default();
    let laminates = laminates.unwrap_or(&empty);
    for (i, frame) in fuselage.frames.iter().enumerate() {
        let Some(name) = &frame.profile_name else {
            continue;
        };
        let path = format!("components.fuselage.frames[{i}].profile_name");
        let Some(definition) = layup::section_profile(laminates, name) else {
            let message = format!("Profil „{name}“ nicht in laminates.profiles");
            errors.push(InputError::new(path, message));
            continue;
        };
        if definition.width_m.is_none() || definition.stack.is_none() {
            let message = format!("Profil „{name}“ braucht für einen Spant width_m und stack");
            errors.push(InputError::new(path, message));
            continue;
        }
        let stacks = [&definition.stack, &definition.profile.flange_stack];
        for name in stacks.into_iter().flatten() {
            // an unknown stack is an error of the profile itself
            let tapered = layup::stack(laminates, name)
                .is_some_and(|s| s.layers.iter().any(|l| l.thickness_distribution.is_some()));
            if tapered {
                let message =
                    format!("Lagenaufbau „{name}“ hat eine Dickenverteilung über die Spannweite");
                errors.push(InputError::new(path.as_str(), message));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// C_f M D^2/L by hand: 16 kN m, 1.5 m, 0.5 m.
    #[test]
    fn required_stiffness() {
        let required = required_stiffness_n_m2(16_000.0, 1.5, 0.5);
        assert!((required - 4.5).abs() < 1e-12);
    }

    #[test]
    fn moment_between_and_beside_the_stations() {
        let station = |position_m, bending_moment_n_m| CutLoadsOut {
            position_m,
            shear_force_n: 0.0,
            bending_moment_n_m,
            torsion_moment_n_m: 0.0,
        };
        let stations = [station(1.0, 0.0), station(2.0, -400.0), station(4.0, 0.0)];
        assert_eq!(moment_at(&stations, 2.0), Some(-400.0));
        assert_eq!(moment_at(&stations, 3.0), Some(-200.0));
        assert_eq!(moment_at(&stations, 0.9), None);
        assert_eq!(moment_at(&stations, 4.1), None);
    }
}
