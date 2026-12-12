//! Kept coefficients of the section solver: every angle of attack of a
//! contour, control surface and flow is solved once per program run and
//! kept in the project file (`polar_cache`, docs/PROJECT.md "Kept
//! polars"). The solver solves every angle on its own, so a kept value is
//! the value a new solution gives (test `kept_equals_solved`).
//!
//! The key holds the name of the solver with its version: values of another
//! solver are never used and are not written again.
//!
//! A section of several elements (main element and flap) is kept like a
//! contour; its key runs over all elements ([`elements_key`]).

use super::{Contour, Flap, Flow, PolarError, SectionSolver};
use crate::project::model::{PolarCache, StoredPolar};
use std::collections::HashMap;
use std::sync::{Mutex, OnceLock};

/// The coefficients of a section at one angle of attack.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Coefficients {
    pub lift_coefficient: f64,
    /// About the quarter chord, nose up positive.
    pub moment_coefficient: f64,
    /// For display, not in the loads (see [`super::SectionState`]).
    pub drag_coefficient: f64,
    pub reliable: bool,
}

/// One polar: solver, contour, control surface (hinge, deflection in
/// bits), Reynolds and Mach number in bits.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
struct PolarKey {
    solver: String,
    contour: u64,
    flap: Option<(u64, u64)>,
    reynolds: u64,
    mach: u64,
}

type Kept = HashMap<PolarKey, HashMap<u64, Coefficients>>;

fn kept() -> std::sync::MutexGuard<'static, Kept> {
    static KEPT: OnceLock<Mutex<Kept>> = OnceLock::new();
    let kept = KEPT.get_or_init(|| Mutex::new(HashMap::new()));
    // a panic while holding it leaves whole entries only
    kept.lock().unwrap_or_else(|e| e.into_inner())
}

/// FNV-1a offset basis and prime (64 bit) of the contour key.
const FNV_OFFSET: u64 = 14_695_981_039_346_656_037;
const FNV_PRIME: u64 = 1_099_511_628_211;

/// Key of a contour: FNV-1a over the bits of its coordinates, the same on
/// every platform.
pub fn contour_key(contour: &Contour) -> u64 {
    elements_key(std::slice::from_ref(contour))
}

/// Key of a section of several elements: FNV-1a over the coordinates of all
/// elements in their order and their numbers of points; one element has the
/// key of its contour.
pub fn elements_key(elements: &[Contour]) -> u64 {
    let mut hash = FNV_OFFSET;
    let mut add = |value: u64| {
        for byte in value.to_le_bytes() {
            hash ^= u64::from(byte);
            hash = hash.wrapping_mul(FNV_PRIME);
        }
    };
    for (k, element) in elements.iter().enumerate() {
        if k > 0 {
            add(element.points().len() as u64);
        }
        for value in element.points().iter().flatten() {
            add(value.to_bits());
        }
    }
    hash
}

fn key(
    solver: &dyn SectionSolver,
    elements: &[Contour],
    flap: Option<Flap>,
    flow: Flow,
) -> PolarKey {
    PolarKey {
        solver: solver.name().to_string(),
        contour: elements_key(elements),
        flap: flap.map(|f| (f.hinge.to_bits(), f.deflection_rad.to_bits())),
        reynolds: flow.reynolds.to_bits(),
        mach: flow.mach.to_bits(),
    }
}

/// The coefficients at every angle `alpha_deg`, in their order: kept ones
/// as they are, the others solved together and kept.
pub fn coefficients(
    solver: &dyn SectionSolver,
    contour: &Contour,
    flap: Option<Flap>,
    alpha_deg: &[f64],
    flow: Flow,
) -> Result<Vec<Coefficients>, PolarError> {
    let elements = std::slice::from_ref(contour);
    kept_or_solved(key(solver, elements, flap, flow), alpha_deg, |missing| {
        solver.analyze(contour, flap, missing, flow)
    })
}

/// The coefficients of a section of several elements at every angle
/// `alpha_deg`, as [`coefficients`].
pub fn element_coefficients(
    solver: &dyn SectionSolver,
    elements: &[Contour],
    alpha_deg: &[f64],
    flow: Flow,
) -> Result<Vec<Coefficients>, PolarError> {
    kept_or_solved(key(solver, elements, None, flow), alpha_deg, |missing| {
        solver.analyze_elements(elements, missing, flow)
    })
}

fn kept_or_solved(
    key: PolarKey,
    alpha_deg: &[f64],
    solve: impl FnOnce(&[f64]) -> Result<Vec<super::SectionState>, PolarError>,
) -> Result<Vec<Coefficients>, PolarError> {
    let missing: Vec<f64> = {
        let kept = kept();
        let polar = kept.get(&key);
        alpha_deg
            .iter()
            .copied()
            .filter(|a| polar.is_none_or(|p| !p.contains_key(&a.to_bits())))
            .collect()
    };
    if !missing.is_empty() {
        let states = solve(&missing)?;
        let mut kept = kept();
        let polar = kept.entry(key.clone()).or_default();
        for (alpha, s) in missing.iter().zip(&states) {
            polar.insert(
                alpha.to_bits(),
                Coefficients {
                    lift_coefficient: s.lift_coefficient,
                    moment_coefficient: s.moment_coefficient,
                    drag_coefficient: s.drag_coefficient,
                    reliable: s.reliable,
                },
            );
        }
    }
    let kept = kept();
    let polar = kept.get(&key);
    alpha_deg
        .iter()
        .map(|a| {
            polar
                .and_then(|p| p.get(&a.to_bits()).copied())
                .ok_or_else(|| PolarError("solver gave fewer states than angles".into()))
        })
        .collect()
}

/// A kept polar of one contour, for a list.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct KeptPolar {
    pub reynolds: f64,
    pub mach: f64,
    /// Control surface deflected, None: without.
    pub flap: Option<Flap>,
    /// Kept angles of attack and the reliable ones among them.
    pub angles: usize,
    pub reliable: usize,
}

/// The kept polars of `contour` by the solver `solver`, by Reynolds number,
/// then hinge line and deflection.
pub fn kept_of(solver: &dyn SectionSolver, contour: &Contour) -> Vec<KeptPolar> {
    kept_of_key(solver, contour_key(contour))
}

/// The kept polars of a section with the key `wanted` ([`elements_key`]).
pub fn kept_of_key(solver: &dyn SectionSolver, wanted: u64) -> Vec<KeptPolar> {
    let kept = kept();
    let mut all: Vec<KeptPolar> = kept
        .iter()
        .filter(|(k, _)| k.solver == solver.name() && k.contour == wanted)
        .map(|(k, states)| KeptPolar {
            reynolds: f64::from_bits(k.reynolds),
            mach: f64::from_bits(k.mach),
            flap: k.flap.map(|(hinge, deflection)| Flap {
                hinge: f64::from_bits(hinge),
                deflection_rad: f64::from_bits(deflection),
            }),
            angles: states.len(),
            reliable: states.values().filter(|c| c.reliable).count(),
        })
        .collect();
    let order = |p: &KeptPolar| {
        let (hinge, deflection) = p.flap.map_or((0.0, 0.0), |f| (f.hinge, f.deflection_rad));
        [p.reynolds, p.mach, hinge, deflection]
    };
    all.sort_by(|a, b| {
        order(a)
            .iter()
            .zip(order(b).iter())
            .map(|(x, y)| x.total_cmp(y))
            .find(|o| o.is_ne())
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    all
}

/// The kept states of one polar by angle of attack [deg], without solving.
pub fn kept_states(
    solver: &dyn SectionSolver,
    elements: &[Contour],
    flap: Option<Flap>,
    flow: Flow,
) -> Vec<(f64, Coefficients)> {
    let key = key(solver, elements, flap, flow);
    let kept = kept();
    let mut states: Vec<(f64, Coefficients)> = kept
        .get(&key)
        .map(|p| p.iter().map(|(a, c)| (f64::from_bits(*a), *c)).collect())
        .unwrap_or_default();
    states.sort_by(|a, b| a.0.total_cmp(&b.0));
    states
}

/// Takes the polars of a project file.
pub fn remember(stored: &PolarCache) {
    let mut kept = kept();
    for polar in &stored.polars {
        let Ok(contour) = u64::from_str_radix(&polar.contour, 16) else {
            continue;
        };
        let key = PolarKey {
            solver: polar.solver.clone(),
            contour,
            flap: polar
                .flap
                .map(|[hinge, deflection]| (hinge.to_bits(), deflection.to_bits())),
            reynolds: polar.reynolds.to_bits(),
            mach: polar.mach.to_bits(),
        };
        let states = kept.entry(key).or_default();
        for &[alpha, lift, moment, drag, reliable] in &polar.states {
            states.insert(
                alpha.to_bits(),
                Coefficients {
                    lift_coefficient: lift,
                    moment_coefficient: moment,
                    drag_coefficient: drag,
                    reliable: reliable != 0.0,
                },
            );
        }
    }
}

/// The kept polars of the solver `solver` for the contours `contours`
/// (keys of [`contour_key`]), sorted, for the project file.
pub fn kept_for(solver: &dyn SectionSolver, contours: &[u64]) -> PolarCache {
    let kept = kept();
    let mut keys: Vec<&PolarKey> = kept
        .keys()
        .filter(|k| k.solver == solver.name() && contours.contains(&k.contour))
        .collect();
    keys.sort();
    let polars = keys
        .into_iter()
        .map(|k| {
            let mut states: Vec<[f64; 5]> = kept[k]
                .iter()
                .map(|(alpha, c)| {
                    [
                        f64::from_bits(*alpha),
                        c.lift_coefficient,
                        c.moment_coefficient,
                        c.drag_coefficient,
                        if c.reliable { 1.0 } else { 0.0 },
                    ]
                })
                .collect();
            states.sort_by(|a, b| a[0].total_cmp(&b[0]));
            StoredPolar {
                solver: k.solver.clone(),
                contour: format!("{:016x}", k.contour),
                flap: k
                    .flap
                    .map(|(hinge, deflection)| [f64::from_bits(hinge), f64::from_bits(deflection)]),
                reynolds: f64::from_bits(k.reynolds),
                mach: f64::from_bits(k.mach),
                states,
            }
        })
        .collect();
    PolarCache { polars }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aero::polar::solver;

    fn naca0012() -> Contour {
        let t = 0.12;
        let half = |x: f64| {
            5.0 * t
                * (0.2969 * x.sqrt() - 0.126 * x - 0.3516 * x * x + 0.2843 * x.powi(3)
                    - 0.1036 * x.powi(4))
        };
        let n = 80;
        let x = |k: usize| 0.5 * (1.0 - (std::f64::consts::PI * k as f64 / n as f64).cos());
        let upper = (0..=n).rev().map(|k| [x(k), half(x(k))]);
        let lower = (1..=n).map(|k| [x(k), -half(x(k))]);
        Contour::new(upper.chain(lower).collect()).unwrap()
    }

    /// An angle solved with others, kept and read again equals the angle
    /// solved alone, bit for bit; the project file gives it back.
    #[test]
    fn kept_equals_solved() {
        let contour = naca0012();
        let flow = Flow {
            reynolds: 1.234_567e6,
            mach: 0.0,
        };
        let together = coefficients(solver(), &contour, None, &[2.0, 4.0], flow).unwrap();
        let alone = solver().analyze(&contour, None, &[4.0], flow).unwrap();
        assert_eq!(
            together[1].lift_coefficient.to_bits(),
            alone[0].lift_coefficient.to_bits()
        );
        assert_eq!(
            together[1].drag_coefficient.to_bits(),
            alone[0].drag_coefficient.to_bits()
        );
        let stored = kept_for(solver(), &[contour_key(&contour)]);
        let text = serde_json::to_string(&stored).unwrap();
        let read: PolarCache = serde_json::from_str(&text).unwrap();
        assert_eq!(read.polars, stored.polars);
        assert_eq!(
            read.polars[0].states[1][1].to_bits(),
            alone[0].lift_coefficient.to_bits()
        );
        let listed = kept_of(solver(), &contour);
        assert!(listed
            .iter()
            .any(|p| p.reynolds == flow.reynolds && p.flap.is_none() && p.angles >= 2));
        let states = kept_states(solver(), std::slice::from_ref(&contour), None, flow);
        assert_eq!(states.iter().map(|s| s.0).collect::<Vec<_>>(), [2.0, 4.0]);
    }
}
