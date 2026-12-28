//! The two stages of one owner: continuous relaxation (MMA with
//! finite-difference sensitivities, ply-group admission) and the discrete
//! search on the grid, then the governing constraints.

use super::evaluate::{ConstraintId, Context, Evaluation};
use super::mma::MmaState;
use super::plan::{self, OwnerPlan, RowKind, VariableKind};
use super::{
    step, Governing, Progress, StopReason, CONVERGED_STEPS, CONVERGED_VIOLATION,
    FINITE_DIFFERENCE_STEPS, GRID_TOLERANCE, INITIAL_MOVE_STEPS, LOAD_UPDATE_EVALUATIONS,
    MAX_MOVE_STEPS, MAX_RESTARTS, MIN_MOVE_STEPS, MOVE_GROWTH, MOVE_REDUCTION, PENALTY_STEPS,
    VIOLATION_NOISE,
};
use crate::project::buckling::PanelSolve;
use crate::project::layup;
use crate::project::model::{OptimizerSettings, SensitivityMethod, StackLayer, StartDesign};
use std::collections::HashMap;
use std::sync::atomic::AtomicUsize;

pub(super) mod surrogate;

/// A candidate ply group is screened only in zones with a response
/// constraint below this reserve factor [-]: a group can only save mass
/// where a constraint is (nearly) active. Chosen by the port: the
/// continuous optimum leaves the active constraints at RF ≈ 1; 1.25 also
/// catches those held up by fixed plies or a bound.
pub const SCREENING_ACTIVE_RF: f64 = 1.25;

/// A candidate ply group is admitted when its gain of ln RF per kg for an
/// active constraint of its zone exceeds that of the best existing group
/// by this fraction [-]. Chosen by the port: 10 % keeps candidates that
/// are only as good as the existing groups (no saving, more variables)
/// out.
pub const ADMISSION_MARGIN: f64 = 0.1;

/// Score (gain of the candidate over that of the best existing group) of the
/// first-order evaluation from which a candidate ply group is solved [-]. Chosen
/// by the port, well below the 1.1 of an admission: the entering ply is a finite
/// change of the stiffness, whose prediction has an error of second order.
const ADMISSION_NEAR: f64 = 0.6;

/// Levels of partial taper moves besides the full one (halves, quarters)
/// [-]. Chosen by the port: a global constraint (tip deflection,
/// frequency) can forbid the full move; two levels give 6 partial moves
/// per taper and search iteration.
pub const TAPER_FALLBACK_TRIES: usize = 2;

/// Plies of every free ply group in the generic starting designs. Chosen by
/// the port: from a light to a very heavy skin in steps of at most a half, so
/// that the lightest one that holds is not far above what is needed.
const GENERIC_PLIES: [u32; 10] = [1, 2, 3, 4, 5, 6, 8, 11, 15, 20];
/// Core thickness of the generic starting designs: [`GENERIC_CORE_MM`] and
/// [`GENERIC_CORE_MM_PER_PLY`] more per ply [mm]; about the ratio of the sized
/// examples (3 plies per group with 12 to 14 mm).
const GENERIC_CORE_MM: f64 = 5.0;
const GENERIC_CORE_MM_PER_PLY: f64 = 3.0;

/// Ply groups the generic start adds: in every face of a zone each ply kind
/// (material and angle) that the zone has anywhere, also where only a fixed ply
/// of it stands. Without them a zone of fixed plies could not become thicker.
fn generic_groups(owner: &OwnerPlan) -> Vec<usize> {
    let kind = |l: &StackLayer| Some((l.ply.clone()?, layup::normalize_angle(l.angle_deg?)));
    let adds = |v: &plan::Variable| {
        let Some(z) = v.zone.filter(|_| v.candidate) else {
            return false;
        };
        let stack = &owner.zones[z].design_stack;
        let own = v.layers.first().and_then(|&l| kind(&stack.layers[l]));
        let mut present = stack.layers.iter().filter(|l| l.count != Some(0));
        own.is_some() && present.any(|l| kind(l) == own)
    };
    let variables = owner.variables.iter().enumerate();
    variables.filter(|(_, v)| adds(v)).map(|(i, _)| i).collect()
}

/// The active variables that move in the continuous stage from the design x:
/// not the thickness of a core that may be there and is not; there is nothing
/// between no core and the smallest one.
pub(super) fn present(owner: &OwnerPlan, active: &[bool], x: &[f64]) -> Vec<bool> {
    let variables = owner.variables.iter().zip(active).zip(x);
    variables
        .map(|((v, active), x)| *active && !(removable_core(v) && *x <= 0.0))
        .collect()
}

/// The generic design with `GENERIC_PLIES[levels[z]]` plies in every free group
/// of zone z: cores to match and of the strongest material, webs where they are.
fn generic_design(owner: &OwnerPlan, active: &[bool], levels: &[usize]) -> Vec<f64> {
    let mut key: Vec<i64> = owner
        .variables
        .iter()
        .zip(active)
        .map(|(v, active)| {
            let free = v.upper > v.lower + GRID_TOLERANCE * v.step;
            let plies = f64::from(v.zone.map_or(0, |z| GENERIC_PLIES[levels[z]]));
            let value = match v.kind {
                VariableKind::CoreMaterial { .. } if free => v.upper,
                VariableKind::Plies { .. } | VariableKind::Taper { .. } if *active => plies,
                VariableKind::Core { .. } if *active => {
                    GENERIC_CORE_MM + GENERIC_CORE_MM_PER_PLY * plies
                }
                _ => v.initial,
            };
            to_grid(v, value)
        })
        .collect();
    for core in owner.zones.iter().filter_map(|z| z.optional_core.as_ref()) {
        if let Some(middle) = core.middle.filter(|_| key[core.thickness] > 0) {
            key[middle] = 0;
        }
    }
    plan::repair_taper(owner, &mut key);
    from_key(owner, &key)
}

/// The generic start of an owner with zones that may get a core: with the core
/// in all of them and in none of them; the better one counts.
fn generic_starts(
    context: &Context,
    owner: &OwnerPlan,
    active: &[bool],
    evaluations: &mut usize,
) -> Option<(Vec<f64>, Evaluation)> {
    let first = generic_start(context, owner, active, evaluations);
    let mut solid = active.to_vec();
    for core in owner.zones.iter().filter_map(|z| z.optional_core.as_ref()) {
        solid[core.thickness] = false;
    }
    if solid.as_slice() == active {
        return first;
    }
    let second = generic_start(context, owner, &solid, evaluations);
    let score =
        |(x, e): &(Vec<f64>, Evaluation)| (e.violation() + owner.row_violation(x), e.mass_kg);
    match (first, second) {
        (Some(a), Some(b)) => Some(if better(score(&b), score(&a)) { b } else { a }),
        (a, b) => a.or(b),
    }
}

/// Starting design independent of the entered ply counts. First the lightest
/// design with the same level in every zone that holds every constraint
/// (otherwise the one closest to it), then every zone on the lowest level at
/// which it holds alone; if the zones do not hold together, all go up again
/// level by level.
fn generic_start(
    context: &Context,
    owner: &OwnerPlan,
    active: &[bool],
    evaluations: &mut usize,
) -> Option<(Vec<f64>, Evaluation)> {
    let zones = owner.zones.len();
    let mut evaluate = |levels: &[Vec<usize>]| -> Vec<(Vec<f64>, Evaluation)> {
        let designs: Vec<_> = levels
            .iter()
            .map(|l| generic_design(owner, active, l))
            .collect();
        *evaluations += designs.len();
        let results = context.evaluate_many(owner, &designs, false);
        designs.into_iter().zip(results).collect()
    };
    let violation =
        |(x, e): &(Vec<f64>, Evaluation)| -> f64 { e.violation() + owner.row_violation(x) };
    let holds = |d: &(Vec<f64>, Evaluation)| violation(d) <= VIOLATION_NOISE;
    let uniform: Vec<Vec<usize>> = (0..GENERIC_PLIES.len()).map(|l| vec![l; zones]).collect();
    let mut designs = evaluate(&uniform);
    let Some(level) = designs.iter().position(holds) else {
        return designs
            .into_iter()
            .filter(|d| d.1.failed.is_none())
            .min_by(|a, b| violation(a).total_cmp(&violation(b)));
    };
    let start = designs.swap_remove(level);
    let trials: Vec<Vec<usize>> = (0..zones)
        .flat_map(|z| {
            (0..level).map(move |l| {
                let mut levels = vec![level; zones];
                levels[z] = l;
                levels
            })
        })
        .collect();
    let single: Vec<bool> = evaluate(&trials).iter().map(holds).collect();
    let mut levels: Vec<usize> = (0..zones)
        .map(|z| {
            let tried = &single[z * level..(z + 1) * level];
            tried.iter().rposition(|held| !held).map_or(0, |l| l + 1)
        })
        .collect();
    while levels.iter().any(|l| *l < level) {
        let design = evaluate(std::slice::from_ref(&levels)).pop()?;
        if holds(&design) {
            return Some(design);
        }
        for l in &mut levels {
            *l = (*l + 1).min(level);
        }
    }
    Some(start)
}

/// Sensitivities at a design.
#[derive(Clone, Debug)]
pub(super) struct Sensitivity {
    /// (constraint, ln RF, gradient over all variables; 0 for inactive).
    pub responses: Vec<(ConstraintId, f64, Vec<f64>)>,
    /// Gradient of the zone mass [kg per variable unit].
    pub mass_gradient: Vec<f64>,
}

/// Merit of the continuous stage: mass + penalty * violations.
fn merit(owner: &OwnerPlan, x: &[f64], evaluation: &Evaluation, penalty: f64) -> f64 {
    evaluation.mass_kg + penalty * (evaluation.violation() + owner.row_violation(x))
}

/// The continuous stage finds no further step: converged if the design
/// holds its constraints, otherwise stuck.
fn settled(owner: &OwnerPlan, x: &[f64], evaluation: &Evaluation) -> StopReason {
    if evaluation.violation() + owner.row_violation(x) <= CONVERGED_VIOLATION {
        StopReason::Converged
    } else {
        StopReason::Stalled
    }
}

/// Would a ply group that is not in the design fail as soon as it enters?
/// A ply has to hold however thin it is, so the margin jumps when it
/// appears (a 0 degree UD ply in a +-45 degree skin fails first); no
/// gradient shows this and every step with it is rejected. The thin ply of
/// the sensitivities ([`FINITE_DIFFERENCE_STEPS`]) tells: it violates a
/// constraint that holds without the group.
fn fails_on_entry(sensitivity: &Sensitivity, v: &plan::Variable, i: usize, value: f64) -> bool {
    matches!(v.kind, VariableKind::Plies { .. })
        && value < plan::MIN_RELAXED_PLIES
        && sensitivity.responses.iter().any(|(_, g, gradient)| {
            *g >= 0.0 && g + gradient[i] * FINITE_DIFFERENCE_STEPS * v.step < 0.0
        })
}

/// Finite-difference step of a variable at a value (backward at the
/// upper bound). A web position takes a whole step: it changes the mesh of
/// the panels, a small step would show the noise of that.
fn fd_step(v: &plan::Variable, value: f64) -> f64 {
    let (lower, upper, step) = (v.lower, v.upper, v.step);
    let h = match v.kind {
        VariableKind::WebPosition { .. } => step,
        _ => FINITE_DIFFERENCE_STEPS * step,
    };
    if value + h <= upper + GRID_TOLERANCE * step || value - h < lower - GRID_TOLERANCE * step {
        h
    } else {
        -h
    }
}

enum Job {
    Single(usize, f64),
    Taper(Vec<(usize, usize, f64)>),
}

/// Sensitivities of the response constraints and the mass at x: one
/// forward step per active variable; all stations of a taper in one joint
/// step (the sections are independent; global responses are shared over
/// the stations in proportion to their mass).
///
/// With [`SensitivityMethod::Analytic`] a perturbed design of a lay-up
/// variable (ply count, core thickness, taper) is a linearized
/// evaluation ([`PanelSolve::Linearized`]): the decks and the section
/// analysis are re-run (strength, ply strength, stiffness and the
/// membrane loads of the panels exactly, the redistribution of the loads
/// included), the plate buckling factors follow from the eigenvalue
/// sensitivity of the recorded Ritz modes of `current` (no eigenvalue
/// solve), the closed-form buckling modes are evaluated exactly. Web
/// positions change the geometry of the sections and panels: they keep a
/// full evaluation. `current` without recorded linearizations is
/// evaluated once more with them.
pub(super) fn sensitivities(
    context: &Context,
    owner: &OwnerPlan,
    x: &[f64],
    current: &Evaluation,
    active: &[bool],
    method: SensitivityMethod,
    evaluations: &mut usize,
) -> Sensitivity {
    let recorded;
    let current = match &current.buckling {
        None => {
            recorded = context.evaluate_with(owner, x, true, PanelSolve::Record);
            *evaluations += 1;
            &recorded
        }
        _ => current,
    };
    let linearized =
        |i: usize| !matches!(owner.variables[i].kind, VariableKind::WebPosition { .. });
    let n = owner.variables.len();
    let mut points = Vec::new();
    let mut jobs = Vec::new();
    for (i, v) in owner.variables.iter().enumerate() {
        if !active[i] || matches!(v.kind, VariableKind::Taper { .. }) {
            continue;
        }
        let h = fd_step(v, x[i]);
        let mut p = x.to_vec();
        p[i] += h;
        points.push(p);
        jobs.push(Job::Single(i, h));
    }
    for taper in &owner.tapers {
        let mut p = x.to_vec();
        let mut list = Vec::new();
        for s in 0..owner.stations_m.len() {
            let i = taper.first_variable + s;
            if !active[i] {
                continue;
            }
            let v = &owner.variables[i];
            let h = fd_step(v, x[i]);
            p[i] += h;
            list.push((i, s, h));
        }
        if !list.is_empty() {
            points.push(p);
            jobs.push(Job::Taper(list));
        }
    }
    // full and linearized evaluations, results in job order
    let is_linear: Vec<bool> = jobs
        .iter()
        .map(|job| match job {
            Job::Single(i, _) => linearized(*i),
            Job::Taper(list) => list.first().is_some_and(|(i, _, _)| linearized(*i)),
        })
        .collect();
    let pick = |linear: bool| -> Vec<Vec<f64>> {
        points
            .iter()
            .zip(&is_linear)
            .filter(|(_, l)| **l == linear)
            .map(|(p, _)| p.clone())
            .collect()
    };
    let mut full = context.evaluate_many(owner, &pick(false), true).into_iter();
    let mut linear = match &current.buckling {
        Some(report) => context
            .evaluate_many_with(
                owner,
                &pick(true),
                true,
                match method {
                    SensitivityMethod::Analytic => PanelSolve::Linearized(report),
                    SensitivityMethod::FiniteDifference => PanelSolve::Redistributed(report),
                },
            )
            .into_iter(),
        None => Vec::new().into_iter(),
    };
    let results: Vec<Evaluation> = is_linear
        .iter()
        .map(|&l| {
            if l {
                linear.next().expect("a linearized evaluation per job")
            } else {
                full.next().expect("a full evaluation per job")
            }
        })
        .collect();
    *evaluations += points.len();
    let base = &current.responses;
    let mut gradients = vec![vec![0.0; n]; base.len()];
    let mut mass_gradient = vec![0.0; n];
    for (job, e) in jobs.iter().zip(&results) {
        match job {
            Job::Single(i, h) => {
                mass_gradient[*i] = if e.failed.is_some() {
                    owner.variables[*i].unit_mass_kg
                } else {
                    (e.mass_kg - current.mass_kg) / h
                };
                for (r, b) in base.iter().enumerate() {
                    if let Some(p) = e.response(b.id) {
                        gradients[r][*i] = b.change(p) / h;
                    }
                }
            }
            Job::Taper(list) => {
                for &(i, _, _) in list {
                    mass_gradient[i] = owner.variables[i].unit_mass_kg;
                }
                let weight: f64 = list
                    .iter()
                    .map(|(i, _, h)| h * owner.variables[*i].unit_mass_kg)
                    .sum();
                for (r, b) in base.iter().enumerate() {
                    let Some(p) = e.response(b.id) else { continue };
                    if b.points.is_empty() {
                        if weight.abs() > 0.0 {
                            let total = b.change(p);
                            for &(i, _, _) in list {
                                gradients[r][i] = total * owner.variables[i].unit_mass_kg / weight;
                            }
                        }
                    } else {
                        for &(i, s, h) in list {
                            gradients[r][i] = b.station_change(p, s) / h;
                        }
                    }
                }
            }
        }
    }
    let out = Sensitivity {
        responses: base
            .iter()
            .zip(gradients)
            .map(|(b, g)| (b.id, b.g, g))
            .collect(),
        mass_gradient,
    };
    out
}

/// Do the webs stand elsewhere in y than in x? Then the panels have another
/// width, and no record of the one design fits the other.
fn moves_a_web(owner: &OwnerPlan, x: &[f64], y: &[f64]) -> bool {
    let mut variables = owner.variables.iter().zip(x.iter().zip(y));
    variables.any(|(v, (a, b))| matches!(v.kind, VariableKind::WebPosition { .. }) && a != b)
}

/// Result of a continuous stage.
pub(super) struct ContinuousRun {
    pub x: Vec<f64>,
    pub evaluation: Evaluation,
    pub iterations: usize,
    pub stop: StopReason,
    pub last: Option<Sensitivity>,
    /// Move limit for the next iteration [variable steps].
    pub move_steps: f64,
    /// Memory of the method for the next iteration.
    pub state: MmaState,
}

/// Continuous stage over the active variables (the others stay).
/// `iterations_done`: iterations of earlier passes of the same component,
/// they count against `max_iterations`. `move_steps`: first move limit;
/// `state`: memory of the method when a stage goes on.
#[allow(clippy::too_many_arguments)]
pub(super) fn continuous_stage(
    context: &Context,
    owner: &OwnerPlan,
    x0: &[f64],
    initial: &Evaluation,
    settings: &OptimizerSettings,
    active: &[bool],
    iterations_done: usize,
    mut move_steps: f64,
    state: Option<MmaState>,
    evaluations: &mut usize,
    observer: &mut dyn FnMut(&Progress) -> bool,
    total_evaluations: usize,
) -> Result<ContinuousRun, String> {
    let index: Vec<usize> = (0..owner.variables.len()).filter(|&i| active[i]).collect();
    let mut x = x0.to_vec();
    let mut current = initial.clone();
    if index.is_empty() {
        return Ok(ContinuousRun {
            x,
            evaluation: current,
            iterations: 0,
            stop: StopReason::NoVariables,
            last: None,
            move_steps,
            state: MmaState::default(),
        });
    }
    if current.buckling.is_none() {
        // once for all iterations that do not leave this design
        current = context.evaluate_with(owner, &x, true, PanelSolve::Record);
        *evaluations += 1;
    }
    let heaviest = owner
        .variables
        .iter()
        .map(|v| v.unit_mass_kg * v.step)
        .fold(0.0, f64::max);
    let penalty = PENALTY_STEPS * heaviest.max(f64::MIN_POSITIVE);
    let mut phi = merit(owner, &x, &current, penalty);
    // the state belongs to these active variables only
    let state = state.filter(|s| s.xold1.len() == index.len());
    let mut method = step::method(settings.subproblem, state.unwrap_or_default());
    let limit = settings.max_evaluations as usize;
    let singles = index
        .iter()
        .filter(|&&i| !matches!(owner.variables[i].kind, VariableKind::Taper { .. }))
        .count();
    let joint = owner
        .tapers
        .iter()
        .filter(|t| (0..owner.stations_m.len()).any(|s| active[t.first_variable + s]))
        .count();
    let mut iterations = 0;
    let mut stop = StopReason::IterationLimit;
    let mut last = None;
    let room = (settings.max_iterations as usize).saturating_sub(iterations_done);
    // after a rejected step the design is the same: its sensitivities hold
    let mut known: Option<(Vec<f64>, Sensitivity)> = None;
    while iterations < room {
        let reuse = known.as_ref().is_some_and(|(at, _)| *at == x);
        let cost = if reuse { 0 } else { singles + joint };
        if *evaluations + cost + 1 > limit {
            stop = StopReason::EvaluationLimit;
            break;
        }
        iterations += 1;
        let sensitivity = match known.take() {
            Some((at, s)) if at == x => s,
            _ => sensitivities(
                context,
                owner,
                &x,
                &current,
                active,
                settings.sensitivities,
                evaluations,
            ),
        };
        known = Some((x.clone(), sensitivity.clone()));
        let reduce = |values: &[f64]| -> Vec<f64> { index.iter().map(|&i| values[i]).collect() };
        let responses: Vec<(f64, Vec<f64>)> = sensitivity
            .responses
            .iter()
            .filter(|(_, g, _)| g.is_finite())
            .map(|(_, g, gradient)| (*g, reduce(gradient)))
            .collect();
        let linear_rows: Vec<(Vec<f64>, f64)> = owner
            .rows
            .iter()
            .filter(|r| r.applies(&x))
            .filter_map(|r| {
                let a = reduce(&r.coefficients);
                if a.iter().all(|c| *c == 0.0) {
                    return None;
                }
                let fixed: f64 = (0..x.len())
                    .filter(|i| !active[*i])
                    .map(|i| r.coefficients[i] * x[i])
                    .sum();
                Some((a, r.rhs - fixed))
            })
            .collect();
        let variables: Vec<&plan::Variable> = index.iter().map(|&i| &owner.variables[i]).collect();
        let moves: Vec<f64> = variables.iter().map(|v| move_steps * v.step).collect();
        let lower: Vec<f64> = variables.iter().map(|v| v.lower).collect();
        let upper: Vec<f64> = index
            .iter()
            .zip(&variables)
            .map(|(&i, v)| {
                if fails_on_entry(&sensitivity, v, i, x[i]) {
                    x[i]
                } else {
                    v.upper
                }
            })
            .collect();
        let objective = reduce(&sensitivity.mass_gradient);
        let xr = reduce(&x);
        let trial = method.step(&step::StepInput {
            x: &xr,
            lower: &lower,
            upper: &upper,
            move_limit: &moves,
            objective_gradient: &objective,
            responses: &responses,
            linear_rows: &linear_rows,
            penalty,
        });
        last = Some(sensitivity);
        let largest = variables
            .iter()
            .zip(trial.iter().zip(&xr))
            .map(|(v, (a, b))| (a - b).abs() / v.step)
            .fold(0.0, f64::max);
        if largest < CONVERGED_STEPS {
            stop = settled(owner, &x, &current);
            break;
        }
        let mut candidate = x.clone();
        for (k, &i) in index.iter().enumerate() {
            candidate[i] = trial[k];
        }
        // the next base of the sensitivities; panels far from their limit keep
        // the prediction from their record
        let report = current.buckling.clone();
        let solve = match &report {
            Some(base) if !moves_a_web(owner, &x, &candidate) => PanelSolve::Decide(base),
            _ => PanelSolve::Record,
        };
        let evaluation = context.evaluate_with(owner, &candidate, true, solve);
        *evaluations += 1;
        let phi_new = merit(owner, &candidate, &evaluation, penalty);
        if phi_new < phi - 1e-12 {
            x = candidate;
            current = evaluation;
            phi = phi_new;
            move_steps = (move_steps * MOVE_GROWTH).min(MAX_MOVE_STEPS);
        } else {
            move_steps *= MOVE_REDUCTION;
            if move_steps < MIN_MOVE_STEPS {
                stop = settled(owner, &x, &current);
                break;
            }
        }
        let progress = Progress {
            component: owner.key.clone(),
            stage: "kontinuierlich",
            iteration: iterations_done + iterations,
            evaluations: total_evaluations + *evaluations,
            mass_kg: current.mass_kg,
        };
        if !observer(&progress) {
            return Err("Optimierung abgebrochen".into());
        }
    }
    current.runs = Vec::new();
    // the panel record stays: the admission predicts the panels of the other
    // zones from it ([`screen`])
    Ok(ContinuousRun {
        x,
        evaluation: current,
        iterations,
        stop,
        last,
        move_steps,
        state: method.state(),
    })
}

/// Admission of candidate ply groups at the continuous optimum x: every
/// candidate of a zone with an active constraint is evaluated with one
/// ply; it is admitted when its gain of ln RF per kg for an active
/// constraint beats the best existing group of the zone by
/// [`ADMISSION_MARGIN`] (at most `max_added_groups_per_zone` per zone). In two
/// stages: all candidates to first order, then the panels of the zone solved
/// for the best ones that come near the margin.
#[allow(clippy::too_many_arguments)]
pub(super) fn screen(
    context: &Context,
    owner: &OwnerPlan,
    x: &[f64],
    current: &Evaluation,
    sensitivity: &Sensitivity,
    active: &[bool],
    settings: &OptimizerSettings,
    evaluations: &mut usize,
) -> Vec<usize> {
    let threshold = SCREENING_ACTIVE_RF.ln();
    let active_responses: Vec<usize> = sensitivity
        .responses
        .iter()
        .enumerate()
        .filter(|(_, (_, g, _))| g.is_finite() && *g < threshold)
        .map(|(r, _)| r)
        .collect();
    let touches = |r: usize, z: usize| {
        sensitivity.responses[r]
            .0
            .zone()
            .is_none_or(|zone| zone == z)
    };
    let candidates: Vec<usize> = owner
        .variables
        .iter()
        .enumerate()
        .filter(|(i, v)| {
            v.candidate
                && !active[*i]
                && v.upper > v.lower
                && v.zone
                    .is_some_and(|z| active_responses.iter().any(|&r| touches(r, z)))
        })
        .map(|(i, _)| i)
        .collect();
    if candidates.is_empty() || *evaluations + candidates.len() > settings.max_evaluations as usize
    {
        return Vec::new();
    }
    let points: Vec<Vec<f64>> = candidates
        .iter()
        .map(|&c| {
            let mut p = x.to_vec();
            p[c] += owner.variables[c].step;
            p
        })
        .collect();
    let solve = match &current.buckling {
        Some(report) => PanelSolve::Redistributed(report),
        None => PanelSolve::Full,
    };
    // zone and score of candidate c, evaluated with one ply
    let rate = |c: usize, e: &Evaluation| -> Option<(usize, f64)> {
        let z = owner.variables[c].zone.expect("zone of a ply group");
        let dm = e.mass_kg - current.mass_kg;
        if e.failed.is_some() || dm <= 0.0 {
            return None;
        }
        let mut score: f64 = 0.0;
        for &r in active_responses.iter().filter(|&&r| touches(r, z)) {
            let (id, _, gradient) = &sensitivity.responses[r];
            let (Some(b), Some(p)) = (current.response(*id), e.response(*id)) else {
                continue;
            };
            let gain = b.change(p) / dm;
            let best = owner
                .variables
                .iter()
                .enumerate()
                .filter(|(i, v)| active[*i] && v.zone == Some(z))
                .filter(|(i, _)| sensitivity.mass_gradient[*i] > 0.0)
                .map(|(i, _)| gradient[i] / sensitivity.mass_gradient[i])
                .fold(f64::NEG_INFINITY, f64::max);
            let ratio = if best > 0.0 {
                gain / best
            } else if gain > 0.0 {
                f64::INFINITY
            } else {
                0.0
            };
            score = score.max(ratio);
        }
        Some((z, score))
    };
    // indices of the candidates to solve
    let mut near: Vec<usize> = (0..candidates.len()).collect();
    if let Some(report) = &current.buckling {
        let solve = PanelSolve::Linearized(report);
        let results = context.evaluate_many_with(owner, &points, true, solve);
        *evaluations += points.len();
        let first: Vec<Option<(usize, f64)>> = candidates
            .iter()
            .zip(&results)
            .map(|(&c, e)| rate(c, e))
            .collect();
        near = nearest_candidates(&first, settings.max_added_groups_per_zone as usize + 1);
        if *evaluations + near.len() > settings.max_evaluations as usize {
            return Vec::new();
        }
    }
    let solved: Vec<Vec<f64>> = near.iter().map(|&i| points[i].clone()).collect();
    let results = context.evaluate_many_with(owner, &solved, true, solve);
    *evaluations += solved.len();
    let mut scored: Vec<(usize, usize, f64)> = Vec::new();
    for (&i, e) in near.iter().zip(&results) {
        if let Some((z, score)) = rate(candidates[i], e).filter(|r| r.1 > 1.0 + ADMISSION_MARGIN) {
            scored.push((z, candidates[i], score));
        }
    }
    scored.sort_by(|a, b| b.2.total_cmp(&a.2).then(a.1.cmp(&b.1)));
    let mut per_zone: HashMap<usize, u32> = HashMap::new();
    let mut admitted = Vec::new();
    for (z, c, _) in scored {
        let count = per_zone.entry(z).or_insert(0);
        if *count < settings.max_added_groups_per_zone {
            *count += 1;
            admitted.push(c);
        }
    }
    admitted.sort_unstable();
    admitted
}

/// Indices of the candidates to solve after the first-order evaluation: those
/// above [`ADMISSION_NEAR`], the best `most` of every zone. `first`: (zone,
/// score) per candidate, None: no candidate.
fn nearest_candidates(first: &[Option<(usize, f64)>], most: usize) -> Vec<usize> {
    let rated = first.iter().enumerate();
    let mut near: Vec<(usize, usize, f64)> = rated
        .filter_map(|(i, r)| r.map(|(zone, score)| (i, zone, score)))
        .filter(|(_, _, score)| *score > ADMISSION_NEAR)
        .collect();
    near.sort_by(|a, b| b.2.total_cmp(&a.2).then(a.0.cmp(&b.0)));
    let mut taken: HashMap<usize, usize> = HashMap::new();
    near.retain(|(_, zone, _)| {
        let count = taken.entry(*zone).or_default();
        *count += 1;
        *count <= most
    });
    near.into_iter().map(|(i, _, _)| i).collect()
}

pub(super) fn from_key(owner: &OwnerPlan, key: &[i64]) -> Vec<f64> {
    owner
        .variables
        .iter()
        .zip(key)
        .map(|(v, k)| *k as f64 * v.step)
        .collect()
}

/// Grid point of a value: rounded up (plies, cores: conservative), to the
/// nearest for web positions and core materials; within the bounds.
pub(super) fn to_grid(v: &plan::Variable, value: f64) -> i64 {
    let lower = (v.lower / v.step - GRID_TOLERANCE).ceil() as i64;
    let upper = (v.upper / v.step + GRID_TOLERANCE).floor() as i64;
    if value <= 0.0 && removable_core(v) {
        // no core; the smallest thickness would bring it back
        return 0;
    }
    let k = match v.kind {
        VariableKind::WebPosition { .. } | VariableKind::CoreMaterial { .. } => {
            (value / v.step).round() as i64
        }
        _ => (value / v.step - GRID_TOLERANCE).ceil() as i64,
    };
    k.clamp(lower, upper.max(lower))
}

#[derive(Clone, Debug)]
pub(super) struct OwnerRun {
    pub x: Vec<f64>,
    /// End of the continuous stage, where a continuation goes on, and its
    /// move limit [variable steps] and memory of the method there.
    pub relaxed: Vec<f64>,
    pub move_steps: f64,
    pub state: MmaState,
    /// Iterations of the continuous and of the discrete stage.
    pub iterations: usize,
    pub search_iterations: usize,
    pub evaluations: usize,
    pub continuous_stop: StopReason,
    pub discrete_stop: StopReason,
    pub mass_continuous_kg: Option<f64>,
    /// The evaluation of the final design.
    pub evaluation: Evaluation,
    pub governing: Vec<(Governing, Vec<String>)>,
    pub web_details: Vec<Vec<String>>,
    pub taper_details: Vec<Vec<String>>,
    /// Admitted candidate groups (variable indices).
    pub admitted: Vec<usize>,
    /// Variables of the discrete stage (the load update moves the same).
    pub movable: Vec<bool>,
    /// Last sensitivities of the continuous stage: the order of the
    /// neighbours in the load update.
    pub sensitivity: Option<Sensitivity>,
}

/// Discrete cache and evaluation counter.
pub(super) struct Discrete<'a, 'b> {
    pub context: &'a Context<'b>,
    pub owner: &'a OwnerPlan,
    pub cache: HashMap<Vec<i64>, Evaluation>,
    pub evaluations: usize,
    pub limit: usize,
    /// Iterations so far and their limit.
    pub iterations: usize,
    pub max_iterations: usize,
    /// Evaluate the neighbours too that the model rules out, before the search
    /// ends ([`OptimizerSettings::confirm_all_neighbours`]).
    pub confirm_all: bool,
    /// See [`crate::project::buckling::Screen`].
    pub hint: AtomicUsize,
    /// The design the neighbours are predicted from, with its recorded panels.
    pub base: Option<(Vec<i64>, Evaluation)>,
    /// Last sensitivities of the continuous stage: the order in which the
    /// neighbours are evaluated ([`Discrete::rank`]).
    pub gradient: Option<Sensitivity>,
}

impl Discrete<'_, '_> {
    /// Evaluate grid points (cached; uncached ones in parallel). Returns
    /// false if the evaluation limit stopped it.
    fn ensure(&mut self, keys: &[Vec<i64>]) -> bool {
        self.add(keys, None)
    }

    /// [`Self::ensure`] for neighbours of a feasible design: one that
    /// violates a constraint cannot win, whatever the violation, and is
    /// evaluated only that far; one that violates a linear row (minimum
    /// lay-up, manufacturing) not at all.
    fn screen(&mut self, from: &[i64], keys: &[Vec<i64>]) -> bool {
        let keys: Vec<Vec<i64>> = keys
            .iter()
            .filter(|k| self.owner.row_violation(&from_key(self.owner, k)) <= VIOLATION_NOISE)
            .cloned()
            .collect();
        self.add(&keys, Some(from))
    }

    /// `screen`: the design the keys are neighbours of.
    fn add(&mut self, keys: &[Vec<i64>], screen: Option<&[i64]>) -> bool {
        let mut missing: Vec<Vec<i64>> = Vec::new();
        for k in keys {
            let known = self
                .cache
                .get(k)
                .is_some_and(|e| screen.is_some() || !e.partial);
            if !known && !missing.contains(k) {
                missing.push(k.clone());
            }
        }
        let room = self.limit.saturating_sub(self.evaluations);
        let limited = missing.len() > room;
        missing.truncate(room);
        if !missing.is_empty() {
            let points: Vec<Vec<f64>> = missing.iter().map(|k| from_key(self.owner, k)).collect();
            let results = if let Some(from) = screen {
                let recorded = self.base.as_ref().is_some_and(|(k, _)| k == from);
                if !recorded && missing.len() >= PREDICTED_NEIGHBOURS {
                    let x = from_key(self.owner, from);
                    let solve = PanelSolve::Record;
                    let e = self.context.evaluate_with(self.owner, &x, false, solve);
                    self.evaluations += 1;
                    self.base = Some((from.to_vec(), e));
                }
                let base = self.base.as_ref().and_then(|(_, e)| e.buckling.as_deref());
                self.context
                    .screen_many(self.owner, &points, &self.hint, base)
            } else {
                self.context.evaluate_many(self.owner, &points, false)
            };
            self.evaluations += missing.len();
            for (k, e) in missing.into_iter().zip(results) {
                self.cache.insert(k, e);
            }
        }
        !limited
    }

    /// Order in which to evaluate the neighbours `keys` of `from`: by the
    /// (violation, mass) predicted to first order from the last
    /// sensitivities of the continuous stage ([`Discrete::gradient`]),
    /// best first. The prediction costs no evaluation and only sets the
    /// order, never a decision. Without sensitivities, or before `from`
    /// is evaluated, the order stays as given.
    fn rank(&self, from: &[i64], keys: &[Vec<i64>], goal: Goal) -> Vec<usize> {
        let mut order: Vec<usize> = (0..keys.len()).collect();
        let (Some(gradient), Some(base)) = (&self.gradient, self.cache.get(from)) else {
            return order;
        };
        if keys.len() <= RANK_CHUNK {
            return order;
        }
        let x0 = from_key(self.owner, from);
        let rows: Vec<(f64, &Vec<f64>)> = gradient
            .responses
            .iter()
            .filter_map(|(id, _, g)| base.response(*id).map(|r| (r.g, g)))
            .filter(|(g, _)| g.is_finite())
            .collect();
        let predict = |k: &Vec<i64>| -> (f64, f64) {
            let x = from_key(self.owner, k);
            let changed: Vec<(usize, f64)> = x
                .iter()
                .zip(&x0)
                .enumerate()
                .filter(|(_, (a, b))| a != b)
                .map(|(i, (a, b))| (i, a - b))
                .collect();
            let violation: f64 = rows
                .iter()
                .map(|(g, grad)| {
                    let g = g + changed.iter().map(|(i, d)| grad[*i] * d).sum::<f64>();
                    (-g).max(0.0)
                })
                .sum();
            let mass = base.mass_kg
                + changed
                    .iter()
                    .map(|(i, d)| gradient.mass_gradient[*i] * d)
                    .sum::<f64>();
            (violation + self.owner.row_violation(&x), mass)
        };
        let from_score = (
            base.violation() + self.owner.row_violation(&x0),
            base.mass_kg,
        );
        // a total order (class, value), smaller first: the descent by
        // violation, then mass; the repair as in [`better_repair`]
        let sort_key = |(violation, mass): (f64, f64)| -> (u8, f64, f64) {
            match goal {
                Goal::Lightest => (0, violation, mass),
                Goal::Feasible => {
                    let (gain, cost) = (from_score.0 - violation, mass - from_score.1);
                    if violation <= VIOLATION_NOISE {
                        (0, mass, 0.0)
                    } else if gain <= 0.0 {
                        (3, -gain, 0.0)
                    } else if cost <= 0.0 {
                        (1, -gain, 0.0)
                    } else {
                        (2, -gain / cost, 0.0)
                    }
                }
            }
        };
        let scores: Vec<(u8, f64, f64)> = keys.iter().map(|k| sort_key(predict(k))).collect();
        order.sort_by(|&a, &b| {
            let (x, y) = (scores[a], scores[b]);
            x.0.cmp(&y.0)
                .then(x.1.total_cmp(&y.1))
                .then(x.2.total_cmp(&y.2))
                .then(a.cmp(&b))
        });
        order
    }

    /// (violation, mass) of a cached point.
    fn score(&self, key: &[i64]) -> Option<(f64, f64)> {
        let e = self.cache.get(key)?;
        let x = from_key(self.owner, key);
        Some((e.violation() + self.owner.row_violation(&x), e.mass_kg))
    }
}

/// Is `a` better than `b` (feasibility first, then mass)?
fn better(a: (f64, f64), b: (f64, f64)) -> bool {
    if a.0 < b.0 - VIOLATION_NOISE {
        return true;
    }
    if a.0 > b.0 + VIOLATION_NOISE {
        return false;
    }
    a.1 < b.1 - 1e-12
}

/// Is the repair step from `from` to `a` better than the one to `b`? Both
/// feasible: the lighter one; otherwise the larger decrease of the
/// violation per added mass. Ranking the violation alone adds plies in
/// every zone at once and leaves a feasible but heavy design.
fn better_repair(from: (f64, f64), a: (f64, f64), b: (f64, f64)) -> bool {
    let (feasible_a, feasible_b) = (a.0 <= VIOLATION_NOISE, b.0 <= VIOLATION_NOISE);
    if feasible_a != feasible_b {
        return feasible_a;
    }
    if feasible_a {
        return a.1 < b.1;
    }
    // decrease per mass, compared without dividing by a mass step near or
    // below zero: a repair that gets lighter always wins
    let (gain_a, gain_b) = (from.0 - a.0, from.0 - b.0);
    let (cost_a, cost_b) = (a.1 - from.1, b.1 - from.1);
    match (cost_a <= 0.0, cost_b <= 0.0) {
        (true, false) => true,
        (false, true) => false,
        (true, true) => gain_a > gain_b,
        (false, false) => gain_a * cost_b > gain_b * cost_a,
    }
}

/// A core that may go: grid point 0 is the solid laminate, below the smallest
/// thickness there is nothing in between.
fn removable_core(v: &plan::Variable) -> bool {
    matches!(
        v.kind,
        VariableKind::Core {
            removable: true,
            ..
        }
    )
}

fn in_bounds(owner: &OwnerPlan, key: &[i64]) -> bool {
    owner.variables.iter().zip(key).all(|(v, &k)| {
        if k == 0 && removable_core(v) {
            return true;
        }
        let value = k as f64 * v.step;
        value >= v.lower - GRID_TOLERANCE * v.step && value <= v.upper + GRID_TOLERANCE * v.step
    })
}

/// The taper moves at a key: per taper station-wise moves down (the
/// stations whose points all stay within RF >= 1 in the joint step down;
/// all of them, then halves down to
/// [`TAPER_FALLBACK_TRIES`] levels) and, where the design violates station
/// constraints, one up.
fn taper_moves(discrete: &mut Discrete, key: &[i64], movable: &[bool]) -> Vec<Vec<i64>> {
    let owner = discrete.owner;
    let n = owner.stations_m.len();
    let mut joints = Vec::new();
    for taper in &owner.tapers {
        let mut k = key.to_vec();
        for s in 0..n {
            let i = taper.first_variable + s;
            let v = &owner.variables[i];
            if movable[i] && (k[i] - 1) as f64 * v.step >= v.lower - GRID_TOLERANCE {
                k[i] -= 1;
            }
        }
        joints.push(k);
    }
    discrete.ensure(&joints);
    let current = discrete.cache.get(key).cloned();
    let mut moves = Vec::new();
    for (taper, joint) in owner.tapers.iter().zip(&joints) {
        let Some(e) = discrete.cache.get(joint) else {
            continue;
        };
        // stations whose points hold in the joint step
        let eligible: Vec<usize> = (0..n)
            .filter(|&s| joint[taper.first_variable + s] != key[taper.first_variable + s])
            .filter(|&s| e.station_utilization(s) <= 1.0 + VIOLATION_NOISE)
            .collect();
        // all eligible stations, then (if a global constraint fails on
        // the composite) the outboard and inboard halves, recursively
        let mut lists: Vec<&[usize]> = vec![eligible.as_slice()];
        let mut level = lists.clone();
        for _ in 0..TAPER_FALLBACK_TRIES {
            level = level
                .iter()
                .filter(|l| l.len() > 1)
                .flat_map(|l| {
                    let (inboard, outboard) = l.split_at(l.len() / 2);
                    [outboard, inboard]
                })
                .collect();
            lists.extend(level.iter().copied());
        }
        for list in lists {
            if list.is_empty() {
                continue;
            }
            let mut k = key.to_vec();
            for &s in list {
                k[taper.first_variable + s] -= 1;
            }
            plan::repair_taper(owner, &mut k);
            if k.as_slice() != key && !moves.contains(&k) {
                moves.push(k);
            }
        }
        if let Some(c) = &current {
            let violated: Vec<usize> = (0..n)
                .filter(|&s| c.station_utilization(s) > 1.0 + VIOLATION_NOISE)
                .filter(|&s| movable[taper.first_variable + s])
                .collect();
            if !violated.is_empty() {
                let mut k = key.to_vec();
                for s in violated {
                    let i = taper.first_variable + s;
                    if ((k[i] + 1) as f64) * owner.variables[i].step
                        <= owner.variables[i].upper + GRID_TOLERANCE
                    {
                        k[i] += 1;
                    }
                }
                plan::repair_taper(owner, &mut k);
                if k.as_slice() != key {
                    moves.push(k);
                }
            }
        }
    }
    moves
}

/// Movable ply and core variables with their step mass [kg].
fn sizing<'a>(
    owner: &'a OwnerPlan,
    movable: &'a [bool],
) -> impl Iterator<Item = (usize, f64)> + 'a {
    let variables = owner.variables.iter().enumerate();
    variables
        .filter(|(i, v)| {
            movable[*i]
                && matches!(
                    v.kind,
                    VariableKind::Plies { .. } | VariableKind::Core { .. }
                )
        })
        .map(|(i, v)| (i, v.unit_mass_kg * v.step))
}

/// One step less of a ply or core variable and one step more of a lighter
/// one.
fn swaps(owner: &OwnerPlan, key: &[i64], movable: &[bool]) -> Vec<Vec<i64>> {
    sizing(owner, movable)
        .flat_map(|heavy| sizing(owner, movable).map(move |light| (heavy, light)))
        .filter(|((i, heavy), (j, light))| i != j && light < heavy)
        .map(|((i, _), (j, _))| {
            let mut k = key.to_vec();
            k[i] -= 1;
            k[j] += 1;
            k
        })
        .filter(|k| in_bounds(owner, k))
        .collect()
}

/// One step less of a ply or core variable together with the next heavier
/// core material of a zone, or with one ply more of a tapered group (all
/// stations, or the inboard half) that weighs less. A web that buckles as
/// soon as any skin gets thinner holds all of them: neither step alone
/// makes the design lighter.
fn trades(owner: &OwnerPlan, key: &[i64], movable: &[bool]) -> Vec<Vec<i64>> {
    let mut supports: Vec<(Vec<i64>, f64)> = Vec::new();
    for (i, v) in owner.variables.iter().enumerate() {
        if movable[i]
            && matches!(v.kind, VariableKind::CoreMaterial { .. })
            && !idle_core_material(owner, key, i)
        {
            let mut k = key.to_vec();
            k[i] += 1;
            // its mass depends on the thickness: left to the evaluation
            supports.push((k, 0.0));
        }
    }
    let n = owner.stations_m.len();
    for taper in &owner.tapers {
        for stations in [n, n / 2] {
            let range = taper.first_variable..taper.first_variable + stations;
            let mut k = key.to_vec();
            for i in range.filter(|&i| movable[i]) {
                k[i] += 1;
            }
            plan::repair_taper(owner, &mut k);
            let added = (0..k.len()).map(|i| {
                let v = &owner.variables[i];
                (k[i] - key[i]) as f64 * v.step * v.unit_mass_kg
            });
            let mass = added.sum();
            supports.push((k, mass));
        }
    }
    supports.retain(|(k, _)| k.as_slice() != key);
    sizing(owner, movable)
        .flat_map(|heavy| supports.iter().map(move |support| (heavy, support)))
        .filter(|((_, saved), (_, added))| added < saved)
        .map(|((i, _), (k, _))| {
            let mut k = k.clone();
            k[i] -= 1;
            k
        })
        .filter(|k| in_bounds(owner, k))
        .collect()
}

/// Most plies tried in place of a core in one move [-]: core and adhesive of a
/// thin sandwich weigh as much as one or two plies.
const MAX_PLIES_FOR_CORE: i64 = 4;

/// A sandwich zone as a solid laminate: the core with its adhesive goes, alone
/// or for plies of one or two groups of the zone (a tapered group: one ply at
/// every station), as long as the zone gets lighter. No gradient leads there:
/// a thinner core bends and crimps more easily until it is gone (on a honeycomb
/// it only holds the faces better against wrinkling).
fn solids(owner: &OwnerPlan, key: &[i64], movable: &[bool]) -> Vec<Vec<i64>> {
    let mut list = Vec::new();
    for (c, v) in owner.variables.iter().enumerate() {
        let (Some(z), true, true) = (v.zone, movable[c] && key[c] > 0, removable_core(v)) else {
            continue;
        };
        let VariableKind::Core {
            adhesive_kg_per_m2, ..
        } = v.kind
        else {
            continue;
        };
        let glue = adhesive_kg_per_m2 * v.layers.len() as f64 * owner.zones[z].area_m2;
        let saved = key[c] as f64 * v.step * v.unit_mass_kg + glue;
        // one ply more: the variables to raise and the mass
        let mut groups: Vec<(Vec<usize>, f64)> = sizing(owner, movable)
            .filter(|(i, _)| {
                let v = &owner.variables[*i];
                v.zone == Some(z) && matches!(v.kind, VariableKind::Plies { .. })
            })
            .map(|(i, mass)| (vec![i], mass))
            .collect();
        for taper in owner.tapers.iter().filter(|t| t.zone == z) {
            let range = taper.first_variable..taper.first_variable + owner.stations_m.len();
            if range.clone().all(|i| movable[i]) {
                let mass = range.clone().map(|i| owner.variables[i].unit_mass_kg).sum();
                groups.push((range.collect(), mass));
            }
        }
        let mut solid = key.to_vec();
        solid[c] = 0;
        list.push(solid.clone());
        for (g, (variables, mass)) in groups.iter().enumerate() {
            for count in 1..=MAX_PLIES_FOR_CORE {
                if count as f64 * mass >= saved {
                    break;
                }
                let mut k = solid.clone();
                variables.iter().for_each(|&i| k[i] += count);
                list.push(k);
            }
            for (others, other_mass) in &groups[g + 1..] {
                if mass + other_mass < saved {
                    let mut k = solid.clone();
                    variables.iter().chain(others).for_each(|&i| k[i] += 1);
                    list.push(k);
                }
            }
        }
    }
    list.retain(|k| in_bounds(owner, k));
    list
}

/// The material of a core that is not there: a step of it changes nothing.
fn idle_core_material(owner: &OwnerPlan, key: &[i64], i: usize) -> bool {
    let v = &owner.variables[i];
    matches!(v.kind, VariableKind::CoreMaterial { .. })
        && owner.variables.iter().zip(key).any(|(core, k)| {
            *k == 0 && removable_core(core) && core.zone == v.zone && core.layers == v.layers
        })
}

/// Ratio of two neighbouring core thicknesses tried for a new core [-], from
/// the smallest to the largest allowed one. Chosen by the port: about half of
/// the step is left to the single steps of the search that follow.
const NEW_CORE_THICKNESS_RATIO: f64 = 1.5;

/// The designs with a new core in a solid zone for one core material and
/// thickness: all plies kept first, then one ply less at a time.
pub(super) struct NewCore {
    pub designs: Vec<Vec<i64>>,
    /// Mass above the solid design [kg].
    pub masses: Vec<f64>,
}

/// Sandwich designs of a solid zone that may get a core and has none
/// ([`plan::OptionalCore`]). The plies go one by one, always from the group
/// with the most plies (a tapered group: one ply at every station; of equal
/// ones the heavier), as long as the rows hold: this keeps the faces alike.
pub(super) fn new_cores(
    owner: &OwnerPlan,
    core: &plan::OptionalCore,
    key: &[i64],
    movable: &[bool],
) -> Vec<NewCore> {
    let thickness = &owner.variables[core.thickness];
    let Some(z) = thickness.zone else {
        return Vec::new();
    };
    let area = owner.zones[z].area_m2 * thickness.layers.len() as f64;
    // the plies of the faces: from the entered ones down
    let mut faces = key.to_vec();
    faces[core.thickness] = to_grid(thickness, thickness.lower);
    if let Some(middle) = core.middle {
        faces[middle] = 0;
    }
    if let Some(inner) = core.inner_face {
        faces[inner] = faces[inner].max(1);
    }
    let mut groups: Vec<(Vec<usize>, f64)> = sizing(owner, movable)
        .filter(|(i, _)| {
            let v = &owner.variables[*i];
            v.zone == Some(z) && matches!(v.kind, VariableKind::Plies { .. })
        })
        .map(|(i, mass)| (vec![i], mass))
        .collect();
    for taper in owner.tapers.iter().filter(|t| t.zone == z) {
        let range = taper.first_variable..taper.first_variable + owner.stations_m.len();
        if range.clone().all(|i| movable[i]) {
            let mass = range.clone().map(|i| owner.variables[i].unit_mass_kg).sum();
            groups.push((range.collect(), mass));
        }
    }
    let rows = |k: &[i64]| owner.row_violation(&from_key(owner, k));
    let mut chain = vec![faces];
    loop {
        let last = chain.last().expect("the entered plies");
        let violation = rows(last);
        let plies = |g: &[usize]| g.iter().map(|&i| last[i]).max().unwrap_or(0);
        let next = groups
            .iter()
            .filter_map(|(group, mass)| {
                let mut k = last.clone();
                for &i in group {
                    let one_less = (k[i] - 1) as f64 * owner.variables[i].step;
                    if one_less >= owner.variables[i].lower - GRID_TOLERANCE {
                        k[i] -= 1;
                    }
                }
                plan::repair_taper(owner, &mut k);
                let allowed = k != *last && rows(&k) <= violation + VIOLATION_NOISE;
                allowed.then(|| (plies(group), *mass, k))
            })
            // the first of equal ones
            .reduce(|a, b| if (b.0, b.1) > (a.0, a.1) { b } else { a });
        match next {
            Some((_, _, k)) => chain.push(k),
            None => break,
        }
    }
    let mut thicknesses = Vec::new();
    let mut value = thickness.lower;
    while value < thickness.upper {
        thicknesses.push(to_grid(thickness, value));
        value *= NEW_CORE_THICKNESS_RATIO;
    }
    thicknesses.push(to_grid(thickness, thickness.upper));
    thicknesses.dedup();
    let materials: Vec<Option<i64>> = match core.material.filter(|&m| movable[m]) {
        Some(_) => (0..core.masses.len() as i64).map(Some).collect(),
        None => vec![None],
    };
    let mut list = Vec::new();
    for material in materials {
        let entered = core.material.map_or(0, |m| key[m]);
        let index = material.unwrap_or(entered);
        let (density, glue) = core.masses[index as usize];
        for &t in &thicknesses {
            // [kg/m^3] * [mm] / 1000 = [kg/m^2]
            let core_mass = area * (density * t as f64 * thickness.step / 1000.0 + glue);
            let designs: Vec<Vec<i64>> = chain
                .iter()
                .map(|faces| {
                    let mut k = faces.clone();
                    k[core.thickness] = t;
                    if let Some(m) = core.material {
                        k[m] = index;
                    }
                    k
                })
                .collect();
            let plies = |k: &[i64]| -> f64 {
                let variables = owner.variables.iter().enumerate();
                variables
                    .filter(|(i, v)| *i != core.thickness && v.zone == Some(z))
                    .map(|(i, v)| (k[i] - key[i]) as f64 * v.step * v.unit_mass_kg)
                    .sum()
            };
            let masses = designs.iter().map(|k| core_mass + plies(k)).collect();
            list.push(NewCore { designs, masses });
        }
    }
    list
}

/// A sandwich in place of a switched-on solid zone, the counterpart of
/// [`solids`]: for every core material and a ladder of thicknesses the fewest
/// plies that hold (bisection: fewer plies are taken as weaker), of these the
/// best one. From a feasible design only lighter ones count; from another one
/// those that make the zone hold, for a zone that violates a constraint or
/// where a constraint of the whole component does. If none holds the one
/// nearest to it. Returns the design and whether every look was within the
/// evaluation limit.
fn open_core(discrete: &mut Discrete, key: &[i64], movable: &[bool]) -> (Option<Vec<i64>>, bool) {
    let owner = discrete.owner;
    let Some(current) = discrete.score(key) else {
        return (None, true);
    };
    let feasible = current.0 <= VIOLATION_NOISE;
    let zone_violation = |e: &Evaluation, z: usize| -> f64 {
        let own = |id: ConstraintId| id.zone().is_none_or(|zone| zone == z);
        let values = e.constraints().into_iter().filter(|(id, _)| own(*id));
        values.map(|(_, g)| (-g).max(0.0)).sum()
    };
    let mut complete = true;
    let mut found: Option<(Vec<i64>, (f64, f64))> = None;
    for (z, zone) in owner.zones.iter().enumerate() {
        let Some(core) = &zone.optional_core else {
            continue;
        };
        if key[core.thickness] > 0 || !movable[core.thickness] {
            continue;
        }
        let before = discrete
            .cache
            .get(key)
            .map_or(0.0, |e| zone_violation(e, z));
        if !feasible && before <= VIOLATION_NOISE {
            continue;
        }
        let columns = new_cores(owner, core, key, movable);
        // per column the range of ply steps still open: `strong` holds
        let mut open: Vec<(usize, usize, usize)> = Vec::new();
        let look = |discrete: &mut Discrete, keys: &[Vec<i64>]| {
            if feasible {
                discrete.screen(key, keys)
            } else {
                discrete.ensure(keys)
            }
        };
        let holds = |discrete: &Discrete, k: &[i64]| {
            let improves = discrete.score(k).is_some_and(|s| better(s, current));
            let own = discrete.cache.get(k).map(|e| zone_violation(e, z));
            improves && (feasible || own.is_some_and(|v| v <= VIOLATION_NOISE))
        };
        let mut first = Vec::new();
        for (c, column) in columns.iter().enumerate() {
            // the most plies that can win
            let start = column.masses.iter().position(|m| !feasible || *m < 0.0);
            if let Some(start) = start {
                first.push((c, start));
            }
        }
        let keys: Vec<Vec<i64>> = first
            .iter()
            .map(|&(c, r)| columns[c].designs[r].clone())
            .collect();
        complete &= look(discrete, &keys);
        for &(c, r) in &first {
            if holds(discrete, &columns[c].designs[r]) {
                open.push((c, r, columns[c].designs.len()));
            }
        }
        if open.is_empty() && !feasible {
            // nothing makes the zone hold: the nearest
            for k in keys {
                let Some(s) = discrete.score(&k) else {
                    continue;
                };
                if better(s, current) && found.as_ref().is_none_or(|f| better(s, f.1)) {
                    found = Some((k, s));
                }
            }
            continue;
        }
        while open.iter().any(|(_, strong, weak)| strong + 1 < *weak) {
            // a column that cannot become the lightest one is left
            let lightest = open.iter().map(|&(c, strong, _)| columns[c].masses[strong]);
            let lightest = lightest.fold(f64::INFINITY, f64::min);
            open.retain(|&(c, _, weak)| columns[c].masses[weak - 1] <= lightest);
            let middle = |&(_, strong, weak): &(usize, usize, usize)| (strong + weak) / 2;
            let keys: Vec<Vec<i64>> = open
                .iter()
                .filter(|(_, strong, weak)| strong + 1 < *weak)
                .map(|entry| columns[entry.0].designs[middle(entry)].clone())
                .collect();
            complete &= look(discrete, &keys);
            for entry in &mut open {
                if entry.1 + 1 < entry.2 {
                    let at = middle(entry);
                    if holds(discrete, &columns[entry.0].designs[at]) {
                        entry.1 = at;
                    } else {
                        entry.2 = at;
                    }
                }
            }
        }
        // the lightest of the zone; the lightest zone (feasible) or the
        // largest repair (not feasible) goes first
        let best = open
            .iter()
            .min_by(|a, b| columns[a.0].masses[a.1].total_cmp(&columns[b.0].masses[b.1]));
        if let Some(&(c, r, _)) = best {
            let k = columns[c].designs[r].clone();
            if let Some(s) = discrete.score(&k) {
                if found.as_ref().is_none_or(|f| better(s, f.1)) {
                    found = Some((k, s));
                }
            }
        }
    }
    (found.map(|(k, _)| k), complete)
}

/// Neighbours of the discrete search evaluated at a time, in the order of
/// their prediction ([`Discrete::rank`]); the search goes on with the next
/// chunk only if none of them improves. Chosen by the port: the best
/// neighbour is mostly among the first few predicted (Starship wing: 8
/// against 16 the same descent in half the time).
const RANK_CHUNK: usize = 8;

/// Fewest neighbours [-] for which the design they come from is evaluated once
/// more with its panels recorded; that costs as much as two to four of them.
const PREDICTED_NEIGHBOURS: usize = 6;

/// What the discrete search stops at.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Goal {
    /// A local minimum of the mass.
    Lightest,
    /// The first feasible design, reached with the least added mass
    /// ([`better_repair`]; repair in a load update: a further
    /// descent would only end at the next thin margin, which the next
    /// loads violate again).
    Feasible,
}

/// Discrete stage: local search from the rounded relaxed optimum (and
/// from the initial design if that one is feasible and lighter). Returns
/// the best key.
/// Largest number of repetitions of an accepted discrete move (pattern
/// move); bounds the walk of one search iteration.
const MAX_PATTERN_REPEATS: usize = 20;

pub(super) fn discrete_stage(
    discrete: &mut Discrete,
    start: Vec<i64>,
    initial_key: &[i64],
    movable: &[bool],
    goal: Goal,
    observer: &mut dyn FnMut(&Progress) -> bool,
    total_evaluations: usize,
) -> Result<(Vec<i64>, StopReason), String> {
    let owner = discrete.owner;
    let n = owner.variables.len();
    let mut stop = StopReason::Converged;
    let mut descend = |discrete: &mut Discrete,
                       mut key: Vec<i64>,
                       stop: &mut StopReason|
     -> Result<Vec<i64>, String> {
        if !discrete.ensure(std::slice::from_ref(&key)) {
            *stop = StopReason::EvaluationLimit;
            return Ok(key);
        }
        // many steps at a time first; the single steps, swaps and trades go on
        // from there
        let mut watch = surrogate::Watch {
            observer: &mut *observer,
            total_evaluations,
        };
        let descent = surrogate::integer_descent(discrete, key, movable, goal, &mut watch)?;
        key = descent.key;
        let mut model = descent.model;
        if descent.stop != StopReason::Converged {
            *stop = descent.stop;
            return Ok(key);
        }
        // the last pass with nothing ruled out ([`Discrete::confirm_all`])
        let mut confirming = false;
        loop {
            let mut ruled_out = 0;
            let current = discrete.score(&key).expect("evaluated");
            if goal == Goal::Feasible && current.0 <= VIOLATION_NOISE {
                return Ok(key);
            }
            if discrete.iterations >= discrete.max_iterations {
                *stop = StopReason::IterationLimit;
                return Ok(key);
            }
            discrete.iterations += 1;
            // a neighbour of a feasible design wins only if it holds and
            // is lighter: no need to look at a heavier one, nor further
            // than the first violation
            let feasible = current.0 <= VIOLATION_NOISE;
            let heavier = |i: usize, d: i64| {
                d > 0 && !matches!(owner.variables[i].kind, VariableKind::WebPosition { .. })
            };
            let look = |discrete: &mut Discrete, keys: &[Vec<i64>]| {
                if feasible {
                    discrete.screen(&key, keys)
                } else {
                    discrete.ensure(keys)
                }
            };
            // single moves (not the tapers), then the taper moves
            let singles: Vec<(usize, Vec<i64>)> = (0..n)
                .filter(|&i| {
                    movable[i] && !matches!(owner.variables[i].kind, VariableKind::Taper { .. })
                })
                .flat_map(|i| [-1, 1].map(|d| (i, d)))
                .filter(|&(i, d)| !(feasible && heavier(i, d)))
                .filter(|&(i, _)| !idle_core_material(owner, &key, i))
                .map(|(i, d)| {
                    let mut k = key.clone();
                    k[i] += d;
                    (i, k)
                })
                .filter(|(_, k)| in_bounds(owner, k))
                .collect();
            // evaluated for the model already, with the panels of the other
            // zones predicted: rejected there as in the screening
            let known = model
                .as_ref()
                .filter(|m| feasible && !confirming && m.is_at(&key));
            let (singles, rejected): (Vec<_>, Vec<_>) = singles.into_iter().partition(|(_, k)| {
                known
                    .and_then(|m| m.violation_of(k))
                    .is_none_or(|v| v <= surrogate::REJECTED)
            });
            ruled_out += rejected.len();
            let keys: Vec<Vec<i64>> = singles.iter().map(|(_, k)| k.clone()).collect();
            // the most promising first, a chunk at a time, until one improves
            // (a repair: the best of that chunk per added mass); a local
            // minimum is still confirmed on all that the model lets through
            let mut complete = true;
            let order = discrete.rank(&key, &keys, goal);
            for chunk in order.chunks(RANK_CHUNK) {
                let part: Vec<Vec<i64>> = chunk.iter().map(|&j| keys[j].clone()).collect();
                complete &= look(discrete, &part);
                let improves = part
                    .iter()
                    .any(|k| discrete.score(k).is_some_and(|s| better(s, current)));
                if !complete || improves {
                    break;
                }
            }
            let tapers = taper_moves(discrete, &key, movable);
            complete &= look(discrete, &tapers);
            let wins = |a: (f64, f64), b: (f64, f64)| match goal {
                Goal::Lightest => better(a, b),
                Goal::Feasible => better_repair(current, a, b),
            };
            let mut best: Option<(Vec<i64>, (f64, f64))> = None;
            let mut improving: Vec<(usize, Vec<i64>, (f64, f64))> = Vec::new();
            for (i, k) in &singles {
                let Some(s) = discrete.score(k) else { continue };
                if better(s, current) {
                    improving.push((*i, k.clone(), s));
                    if best.as_ref().is_none_or(|b| wins(s, b.1)) {
                        best = Some((k.clone(), s));
                    }
                }
            }
            for k in &tapers {
                let Some(s) = discrete.score(k) else { continue };
                if better(s, current) && best.as_ref().is_none_or(|b| wins(s, b.1)) {
                    best = Some((k.clone(), s));
                }
            }
            // all improving single moves together (one per variable); a
            // repair takes them one by one, the lightest way
            let mut combined = key.clone();
            let mut used = vec![false; n];
            let mut count = 0;
            improving.sort_by(|a, b| {
                if better(a.2, b.2) {
                    std::cmp::Ordering::Less
                } else if better(b.2, a.2) {
                    std::cmp::Ordering::Greater
                } else {
                    a.0.cmp(&b.0)
                }
            });
            for (i, k, _) in &improving {
                if !used[*i] {
                    used[*i] = true;
                    combined[*i] = k[*i];
                    count += 1;
                }
            }
            if goal == Goal::Lightest && count > 1 && in_bounds(owner, &combined) {
                complete &= look(discrete, std::slice::from_ref(&combined));
                if let Some(s) = discrete.score(&combined) {
                    if best.as_ref().is_none_or(|b| better(s, b.1)) {
                        best = Some((combined, s));
                    }
                }
            }
            if best.is_none() && complete {
                // a core in a solid zone where it is switched on
                let (opened, all) = open_core(discrete, &key, movable);
                complete = all;
                best = opened.and_then(|k| discrete.score(&k).map(|s| (k, s)));
            }
            if best.is_none() && complete && current.0 <= VIOLATION_NOISE {
                // a solid laminate in place of a sandwich, swaps of one step
                // of a heavy variable for a lighter one, then the trades for
                // more support
                for (list, filtered) in [
                    (solids(owner, &key, movable), false),
                    (swaps(owner, &key, movable), true),
                    (trades(owner, &key, movable), true),
                ] {
                    let mut list = list;
                    if filtered && !confirming {
                        // a model only where it costs less than it can save
                        let at_hand = model.as_ref().is_some_and(|m| m.is_at(&key));
                        if !at_hand && list.len() > surrogate::model_cost(owner, &key, movable) {
                            let mut watch = surrogate::Watch {
                                observer: &mut *observer,
                                total_evaluations,
                            };
                            model = surrogate::Model::new(discrete, &key, movable, &mut watch)?;
                        }
                        if let Some(m) = model.as_ref().filter(|m| m.is_at(&key)) {
                            let before = list.len();
                            list.retain(|k| {
                                m.violation_of(k).is_none_or(|v| v <= surrogate::RULED_OUT)
                            });
                            ruled_out += before - list.len();
                        }
                    }
                    complete = look(discrete, &list);
                    for k in &list {
                        let Some(s) = discrete.score(k) else { continue };
                        if better(s, current) && best.as_ref().is_none_or(|b| better(s, b.1)) {
                            best = Some((k.clone(), s));
                        }
                    }
                    if best.is_some() || !complete {
                        break;
                    }
                }
                if !complete {
                    *stop = StopReason::EvaluationLimit;
                }
            } else if !complete {
                *stop = StopReason::EvaluationLimit;
            }
            let progress = Progress {
                component: owner.key.clone(),
                stage: "diskret",
                iteration: discrete.iterations,
                evaluations: total_evaluations + discrete.evaluations,
                mass_kg: current.1,
            };
            if !observer(&progress) {
                return Err("Optimierung abgebrochen".into());
            }
            if best.is_none() && complete && ruled_out > 0 && discrete.confirm_all {
                confirming = true;
                continue;
            }
            match best {
                Some((k, s)) => {
                    confirming = false;
                    // pattern move: repeat the accepted change while it
                    // keeps improving (one evaluation per repetition)
                    let delta: Vec<i64> = k.iter().zip(&key).map(|(a, b)| a - b).collect();
                    let (mut k, mut s) = (k, s);
                    for _ in 0..MAX_PATTERN_REPEATS {
                        if goal == Goal::Feasible && s.0 <= VIOLATION_NOISE {
                            break;
                        }
                        let mut next: Vec<i64> = k.iter().zip(&delta).map(|(a, d)| a + d).collect();
                        plan::repair_taper(owner, &mut next);
                        if next == k || !in_bounds(owner, &next) {
                            break;
                        }
                        // from a feasible design only feasible ones count
                        let known = if s.0 <= VIOLATION_NOISE {
                            discrete.screen(&k, std::slice::from_ref(&next))
                        } else {
                            discrete.ensure(std::slice::from_ref(&next))
                        };
                        if !known {
                            *stop = StopReason::EvaluationLimit;
                            break;
                        }
                        match discrete.score(&next) {
                            Some(t) if better(t, s) => (k, s) = (next, t),
                            _ => break,
                        }
                    }
                    key = k;
                }
                None => return Ok(key),
            }
            if *stop == StopReason::EvaluationLimit {
                return Ok(key);
            }
        }
    };
    let from_relaxed = descend(discrete, start, &mut stop)?;
    let mut best = from_relaxed;
    // safeguard: the local search from the initial design, if that one is
    // feasible and lighter than the result
    if discrete.ensure(&[initial_key.to_vec()]) {
        if let (Some(a), Some(b)) = (discrete.score(initial_key), discrete.score(&best)) {
            if a.0 <= VIOLATION_NOISE && better(a, b) {
                let from_initial = descend(discrete, initial_key.to_vec(), &mut stop)?;
                if let (Some(c), Some(b)) = (discrete.score(&from_initial), discrete.score(&best)) {
                    if better(c, b) {
                        best = from_initial;
                    }
                }
            }
        }
    }
    Ok((best, stop))
}

fn fmt_value(value: f64) -> String {
    if (value - value.round()).abs() < 1e-9 {
        format!("{}", value.round())
    } else {
        format!("{value:.2}")
    }
}

/// The constraints a neighbour design violates beyond the key's own
/// violations: (kind, German text), the worst response first.
fn reasons(
    discrete: &Discrete,
    key: &[i64],
    neighbour: &[i64],
    variable: Option<usize>,
) -> Vec<(Governing, String)> {
    let owner = discrete.owner;
    let x = from_key(owner, key);
    let y = from_key(owner, neighbour);
    let mut kinds: Vec<(Governing, String)> = Vec::new();
    if !in_bounds(owner, neighbour) {
        let bound = variable.map(|i| {
            let v = &owner.variables[i];
            fmt_value(if y[i] < v.lower { v.lower } else { v.upper })
        });
        let text = bound.map_or("Grenze".into(), |b| format!("Grenze {b}"));
        kinds.push((Governing::Bounds, text));
        return kinds;
    }
    for row in &owner.rows {
        if row.violation(&y) > row.violation(&x) + VIOLATION_NOISE {
            let kind = match row.kind {
                RowKind::Manufacturing => Governing::Manufacturing,
                RowKind::Bounds => Governing::Bounds,
            };
            kinds.push((kind, row.text.clone()));
        }
    }
    // a response already violated by the key (a fixed zone of the owner)
    // stops the step only if the neighbour makes it worse
    let own: Vec<(ConstraintId, f64)> = discrete
        .cache
        .get(key)
        .map(|e| e.constraints())
        .unwrap_or_default();
    if let Some(e) = discrete.cache.get(neighbour) {
        if let Some(reason) = &e.failed {
            kinds.push((Governing::Bounds, reason.clone()));
        }
        let mut worst: Option<(f64, Governing, String)> = None;
        for (id, g) in e.constraints() {
            if g >= 0.0 {
                continue;
            }
            if own
                .iter()
                .any(|(k, g0)| *k == id && *g0 < 0.0 && g >= *g0 - VIOLATION_NOISE)
            {
                continue;
            }
            let rf = g.exp();
            let station = |s: Option<usize>| {
                s.and_then(|s| owner.stations_m.get(s))
                    .map_or(String::new(), |y| format!(" bei y = {y:.3} m"))
            };
            let (kind, text) = match id {
                ConstraintId::Strength(z, s) => (
                    Governing::Strength,
                    format!(
                        "Festigkeit {}{} RF {rf:.3}",
                        owner.zones[z].name,
                        station(s)
                    ),
                ),
                ConstraintId::Buckling(z, s) => (
                    Governing::Buckling,
                    format!("Beulen {}{} RF {rf:.3}", owner.zones[z].name, station(s)),
                ),
                ConstraintId::Ply(z, s) => (
                    Governing::Strength,
                    format!(
                        "Lagenfestigkeit/Schadenstoleranz {}{} RF {rf:.3}",
                        owner.zones[z].name,
                        station(s)
                    ),
                ),
                ConstraintId::ForeignShells => (
                    Governing::Strength,
                    format!("Festigkeit der Schalen außerhalb der Zonen (Boden) RF {rf:.3}"),
                ),
                ConstraintId::Stiffness(t) => (
                    Governing::Stiffness,
                    format!("Steifigkeitsziel {} Verhältnis {rf:.3}", owner.targets[t]),
                ),
                ConstraintId::Frequency(f) => (
                    Governing::Frequency,
                    format!(
                        "Frequenzgrenze {} Verhältnis {rf:.3}",
                        discrete
                            .context
                            .frequency_limits
                            .get(f)
                            .map_or("", |l| l.name.as_str())
                    ),
                ),
            };
            if worst.as_ref().is_none_or(|w| g < w.0) {
                worst = Some((g, kind, text));
            }
        }
        if let Some((_, kind, text)) = worst {
            kinds.insert(0, (kind, text));
        }
    }
    if kinds.is_empty() {
        let text = if discrete.cache.contains_key(neighbour) {
            "zulässig, von der Suche nicht übernommen"
        } else {
            "nicht ausgewertet (Auswertungsgrenze)"
        };
        kinds.push((Governing::Bounds, text.into()));
    }
    kinds
}

/// What stops one step less of every variable (web positions: one step
/// either way; tapers: one ply less at every station), per zone, per web
/// and per taper. Where the design itself was evaluated with its panels
/// recorded, the neighbours keep the predictions of the panels far from their
/// limit; every panel named here is solved ([`PanelSolve::Explain`]).
#[allow(clippy::type_complexity)]
pub(super) fn governing(
    discrete: &mut Discrete,
    key: &[i64],
    movable: &[bool],
) -> (
    Vec<(Governing, Vec<String>)>,
    Vec<Vec<String>>,
    Vec<Vec<String>>,
) {
    let owner = discrete.owner;
    let n_st = owner.stations_m.len();
    let mut neighbours: Vec<(Option<usize>, Vec<i64>, &'static str)> = Vec::new();
    for (i, v) in owner.variables.iter().enumerate() {
        if !movable[i] || matches!(v.kind, VariableKind::Taper { .. }) {
            continue;
        }
        // a core that is not there has no step less
        if removable_core(v) && key[i] == 0 || idle_core_material(owner, key, i) {
            continue;
        }
        let mut down = key.to_vec();
        down[i] -= 1;
        neighbours.push((Some(i), down, "−1 Schritt"));
        if matches!(v.kind, VariableKind::WebPosition { .. }) {
            let mut up = key.to_vec();
            up[i] += 1;
            neighbours.push((Some(i), up, "+1 Schritt"));
        }
    }
    let joints: Vec<Vec<i64>> = owner
        .tapers
        .iter()
        .map(|t| {
            let mut k = key.to_vec();
            for s in 0..n_st {
                k[t.first_variable + s] -= 1;
            }
            k
        })
        .collect();
    let keys: Vec<Vec<i64>> = neighbours
        .iter()
        .map(|(_, k, _)| k.clone())
        .chain(joints.iter().cloned())
        .filter(|k| in_bounds(owner, k))
        .collect();
    // the neighbours of the result are evaluated beyond `max_evaluations`
    // (the report needs them; at most two per variable and one per taper)
    let recorded = discrete.cache.get(key).and_then(|e| e.buckling.clone());
    if let Some(base) = recorded.as_deref() {
        let x = from_key(owner, key);
        let points: Vec<(&Vec<i64>, Vec<f64>)> = keys
            .iter()
            .map(|k| (k, from_key(owner, k)))
            .filter(|(_, y)| !moves_a_web(owner, &x, y))
            .collect();
        let designs: Vec<Vec<f64>> = points.iter().map(|(_, y)| y.clone()).collect();
        let solve = PanelSolve::Explain(base);
        let context = discrete.context;
        let results = context.evaluate_many_with(owner, &designs, false, solve);
        discrete.evaluations += results.len();
        // what holds is solved completely: here, or with several environments
        // in all of them afterwards ([`explain`])
        let several = context.base.environments.is_some();
        for ((k, _), e) in points.into_iter().zip(results) {
            if several || e.violation() > VIOLATION_NOISE {
                discrete.cache.insert(k.clone(), e);
            }
        }
    }
    discrete.limit = discrete.limit.max(discrete.evaluations + keys.len());
    discrete.ensure(&keys);
    let mut zones: Vec<(Option<Governing>, Vec<String>)> =
        vec![(None, Vec::new()); owner.zones.len()];
    let mut webs: Vec<Vec<String>> = vec![Vec::new(); owner.webs.len()];
    for (variable, k, what) in &neighbours {
        let i = variable.expect("variable move");
        let v = &owner.variables[i];
        let kinds = reasons(discrete, key, k, Some(i));
        let primary = kinds.iter().map(|(g, _)| *g).min().expect("one reason");
        let texts: Vec<String> = kinds.into_iter().map(|(_, t)| t).collect();
        let line = format!("{}: {what} → {}", v.label, texts.join("; "));
        match (v.zone, &v.kind) {
            (_, VariableKind::WebPosition { web }) => webs[*web].push(line),
            (Some(z), _) => {
                if v.candidate && key[i] == 0 {
                    continue;
                }
                let entry = &mut zones[z];
                entry.0 = Some(entry.0.map_or(primary, |g| g.min(primary)));
                entry.1.push(line);
            }
            (None, _) => {}
        }
    }
    // tapers: one ply less at every station
    let mut tapers: Vec<Vec<String>> = vec![Vec::new(); owner.tapers.len()];
    for (t, (taper, joint)) in owner.tapers.iter().zip(&joints).enumerate() {
        let mut counts: Vec<(Governing, usize)> = Vec::new();
        let e = discrete.cache.get(joint).cloned();
        for s in 0..n_st {
            let i = taper.first_variable + s;
            if !movable[i] {
                continue;
            }
            let mut single = key.to_vec();
            single[i] -= 1;
            let kind = if !in_bounds(owner, &single) {
                Governing::Bounds
            } else if let Some(row) = owner.rows.iter().find(|r| {
                r.coefficients[i] != 0.0
                    && r.violation(&from_key(owner, &single))
                        > r.violation(&from_key(owner, key)) + VIOLATION_NOISE
            }) {
                match row.kind {
                    RowKind::Manufacturing => Governing::Manufacturing,
                    RowKind::Bounds => Governing::Bounds,
                }
            } else if let Some(e) = e.as_ref().filter(|e| e.station_utilization(s) > 1.0) {
                let strength = e.responses.iter().any(|r| {
                    r.id.is_strength() && r.points.iter().any(|(st, u)| *st == s && *u > 1.0)
                });
                if strength {
                    Governing::Strength
                } else {
                    Governing::Buckling
                }
            } else if let Some(e) = e.as_ref().filter(|e| e.violation() > VIOLATION_NOISE) {
                // the station holds; a global response (stiffness,
                // frequency) fails in the joint step
                if e.responses
                    .iter()
                    .any(|r| matches!(r.id, ConstraintId::Frequency(..)) && r.g < -VIOLATION_NOISE)
                {
                    Governing::Frequency
                } else {
                    Governing::Stiffness
                }
            } else {
                Governing::Bounds
            };
            match counts.iter_mut().find(|(g, _)| *g == kind) {
                Some(entry) => entry.1 += 1,
                None => counts.push((kind, 1)),
            }
        }
        counts.sort();
        if let Some(&(primary, _)) = counts.first() {
            let entry = &mut zones[taper.zone];
            entry.0 = Some(entry.0.map_or(primary, |g| g.min(primary)));
        }
        let text: Vec<String> = counts
            .iter()
            .map(|(g, c)| format!("{} an {c} Stationen", g.label()))
            .collect();
        let line = format!(
            "{} LIVT {}: −1 Lage je Station → {}",
            taper.ply,
            taper.distribution + 1,
            text.join(", ")
        );
        zones[taper.zone].1.push(line.clone());
        tapers[t].push(line);
    }
    (
        zones
            .into_iter()
            .map(|(g, details)| (g.unwrap_or(Governing::Fixed), details))
            .collect(),
        webs,
        tapers,
    )
}

impl OwnerRun {
    /// Did one of the stages end at a limit, so that going on can help?
    pub fn limited(&self) -> bool {
        [self.continuous_stop, self.discrete_stop]
            .iter()
            .any(|s| matches!(s, StopReason::IterationLimit | StopReason::EvaluationLimit))
    }

    /// Has the search settled on a feasible design (or had nothing to do)?
    pub fn converged(&self, owner: &OwnerPlan) -> bool {
        let violation = self.evaluation.violation() + owner.row_violation(&self.x);
        !self.limited()
            && (self.discrete_stop == StopReason::NoVariables || violation <= VIOLATION_NOISE)
    }
}

/// Optimize one owner. `resume`: the run of the same plan that ended at a
/// limit; the search goes on from its design with the full limits again.
pub(super) fn optimize_owner(
    context: &Context,
    owner: &OwnerPlan,
    initial: &Evaluation,
    settings: &OptimizerSettings,
    resume: Option<&OwnerRun>,
    observer: &mut dyn FnMut(&Progress) -> bool,
    total_evaluations: usize,
) -> Result<OwnerRun, String> {
    let x0: Vec<f64> = owner.variables.iter().map(|v| v.initial).collect();
    let free = |v: &plan::Variable| v.upper > v.lower + GRID_TOLERANCE * v.step;
    let mut active: Vec<bool> = owner
        .variables
        .iter()
        .map(|v| v.kind.continuous() && !v.candidate && free(v))
        .collect();
    let categorical: Vec<bool> = owner
        .variables
        .iter()
        .map(|v| !v.kind.continuous() && free(v))
        .collect();
    // the ply that would be the inner face of a new sandwich
    for zone in owner.zones.iter().filter_map(|z| z.optional_core.as_ref()) {
        if let Some(inner) = zone.inner_face {
            active[inner] = active[zone.thickness] && free(&owner.variables[inner]);
        }
    }
    if !active.iter().chain(&categorical).any(|a| *a) {
        let mut evaluation = initial.clone();
        evaluation.runs = Vec::new();
        return Ok(OwnerRun {
            relaxed: x0.clone(),
            move_steps: INITIAL_MOVE_STEPS,
            state: MmaState::default(),
            x: x0,
            iterations: 0,
            search_iterations: 0,
            evaluations: 0,
            continuous_stop: StopReason::NoVariables,
            discrete_stop: StopReason::NoVariables,
            mass_continuous_kg: None,
            evaluation,
            governing: vec![(Governing::Fixed, Vec::new()); owner.zones.len()],
            web_details: vec![Vec::new(); owner.webs.len()],
            taper_details: vec![Vec::new(); owner.tapers.len()],
            admitted: Vec::new(),
            movable: vec![false; owner.variables.len()],
            sensitivity: None,
        });
    }
    let key_of = |x: &[f64]| -> Vec<i64> {
        let variables = owner.variables.iter().zip(x);
        variables.map(|(v, value)| to_grid(v, *value)).collect()
    };
    let mut admitted = resume.map_or_else(Vec::new, |r| r.admitted.clone());
    let added = match (settings.start, resume) {
        (StartDesign::Generic, None) => generic_groups(owner),
        _ => Vec::new(),
    };
    for &c in admitted.iter().chain(&added) {
        active[c] = true;
    }
    let mut evaluations = 0;
    let mut iterations = 0;
    let mut discrete = Discrete {
        context,
        owner,
        cache: HashMap::new(),
        evaluations: 0,
        limit: settings.max_evaluations as usize,
        iterations: 0,
        max_iterations: settings.max_search_iterations as usize,
        confirm_all: settings.confirm_all_neighbours,
        hint: AtomicUsize::new(0),
        base: None,
        gradient: resume.and_then(|r| r.sensitivity.clone()),
    };
    // the design the search has to beat, and where the continuous stage
    // starts (None: it had already settled, the discrete search goes on)
    let mut reference = key_of(resume.map_or(&x0, |r| &r.x));
    let mut from = match resume {
        None => match settings.start {
            StartDesign::Input => None,
            StartDesign::Generic => generic_starts(context, owner, &active, &mut evaluations),
        }
        .or_else(|| Some((x0, initial.clone()))),
        Some(r)
            if matches!(
                r.continuous_stop,
                StopReason::IterationLimit | StopReason::EvaluationLimit
            ) =>
        {
            evaluations += 1;
            // relaxed as in the stage itself: rounded to whole plies the
            // design would look like another one
            let e = context.evaluate(owner, &r.relaxed, true);
            Some((r.relaxed.clone(), e))
        }
        Some(_) => None,
    };
    let mut move_steps = resume.map_or(INITIAL_MOVE_STEPS, |r| r.move_steps);
    let mut state = resume.map(|r| r.state.clone());
    let mut relaxed = resume.map(|r| (r.relaxed.clone(), r.continuous_stop, r.mass_continuous_kg));
    let movable: Vec<bool> = active
        .iter()
        .zip(&categorical)
        .map(|(a, c)| *a || *c)
        .collect();
    let optional = owner.zones.iter().any(|z| z.optional_core.is_some());
    if optional && resume.is_none() && settings.start == StartDesign::Input {
        // a solid zone that does not hold gets its core first: otherwise the
        // continuous stage, which cannot see it, piles up plies
        let mut key = reference.clone();
        discrete.ensure(std::slice::from_ref(&key));
        while discrete.score(&key).is_some_and(|s| s.0 > VIOLATION_NOISE) {
            let (Some(next), _) = open_core(&mut discrete, &key, &movable) else {
                break;
            };
            key = next;
        }
        if key != reference {
            let x = from_key(owner, &key);
            let evaluation = discrete.cache.get(&key).cloned();
            from = evaluation.map(|e| (x, e));
        }
        evaluations += std::mem::take(&mut discrete.evaluations);
    }
    let mut restarts = 0;
    let (key, discrete_stop, movable) = loop {
        if let Some((x, evaluation)) = from.take() {
            let mut active_now = present(owner, &active, &x);
            let mut run = continuous_stage(
                context,
                owner,
                &x,
                &evaluation,
                settings,
                &active_now,
                iterations,
                move_steps,
                state.take(),
                &mut evaluations,
                observer,
                total_evaluations,
            )?;
            iterations += run.iterations;
            // admission of added ply groups at the continuous optimum
            if admitted.is_empty() && owner.variables.iter().any(|v| v.candidate) {
                let sensitivity = match run.last.clone() {
                    Some(s) => s,
                    None => sensitivities(
                        context,
                        owner,
                        &run.x,
                        &run.evaluation,
                        &active_now,
                        settings.sensitivities,
                        &mut evaluations,
                    ),
                };
                admitted = screen(
                    context,
                    owner,
                    &run.x,
                    &run.evaluation,
                    &sensitivity,
                    &active_now,
                    settings,
                    &mut evaluations,
                );
                // kept in case the second stage has no iterations left
                discrete.gradient = Some(sensitivity);
                if !admitted.is_empty() {
                    for &c in &admitted {
                        active[c] = true;
                        active_now[c] = true;
                    }
                    run = continuous_stage(
                        context,
                        owner,
                        &run.x.clone(),
                        &run.evaluation.clone(),
                        settings,
                        &active_now,
                        iterations,
                        INITIAL_MOVE_STEPS,
                        None,
                        &mut evaluations,
                        observer,
                        total_evaluations,
                    )?;
                    iterations += run.iterations;
                }
            }
            if run.last.is_some() {
                discrete.gradient = run.last.take();
            }
            move_steps = run.move_steps;
            state = Some(run.state);
            relaxed = Some((run.x, run.stop, Some(run.evaluation.mass_kg)));
        }
        let movable: Vec<bool> = active
            .iter()
            .zip(&categorical)
            .map(|(a, c)| *a || *c)
            .collect();
        let (x, continuous_stop, _) = relaxed.as_ref().expect("a continuous design");
        let settled = matches!(continuous_stop, StopReason::Converged | StopReason::Stalled);
        let mut start = match resume {
            Some(_) if settled && restarts == 0 && iterations == 0 => reference.clone(),
            _ => key_of(x),
        };
        plan::repair_taper(owner, &mut start);
        discrete.evaluations += std::mem::take(&mut evaluations);
        let (mut key, stop) = discrete_stage(
            &mut discrete,
            start,
            &reference,
            &movable,
            Goal::Lightest,
            observer,
            total_evaluations,
        )?;
        if resume.is_some() || restarts > 0 {
            // never worse than the design it goes on from
            if let (Some(a), Some(b)) = (discrete.score(&reference), discrete.score(&key)) {
                if better(a, b) {
                    key = reference.clone();
                }
            }
        }
        // stuck outside the constraints: the discrete search has found the
        // way in, but a long way round; relax once more from there
        let score = discrete.score(&key);
        let feasible = score.is_some_and(|s| s.0 <= VIOLATION_NOISE);
        let gained = restarts == 0 || key != reference;
        if *continuous_stop == StopReason::Stalled
            && stop == StopReason::Converged
            && feasible
            && gained
            && restarts < MAX_RESTARTS
        {
            restarts += 1;
            move_steps = INITIAL_MOVE_STEPS;
            state = None;
            let mut x = from_key(owner, &key);
            // with the strongest core everywhere: the continuous stage
            // cannot change the material and thickens the skins around a
            // weak web instead; the discrete search takes it back
            for (i, v) in owner.variables.iter().enumerate() {
                if movable[i] && matches!(v.kind, VariableKind::CoreMaterial { .. }) {
                    x[i] = v.upper;
                }
            }
            let evaluation = context.evaluate(owner, &x, false);
            evaluations = discrete.evaluations + 1;
            discrete.evaluations = 0;
            from = Some((x, evaluation));
            reference = key;
            continue;
        }
        break (key, stop, movable);
    };
    let (relaxed, continuous_stop, mass_continuous_kg) = relaxed.expect("a continuous design");
    // the evaluation limit can leave no room for the discrete stage: the
    // reported design (the rounded continuous optimum) is still evaluated,
    // once beyond the limit, so its mass and margins are reported
    if !discrete.cache.contains_key(&key) {
        let evaluation = context.evaluate(owner, &from_key(owner, &key), false);
        discrete.evaluations += 1;
        discrete.cache.insert(key.clone(), evaluation);
    }
    // what stops one step less: after the load update ([`explain`])
    let (governing, web_details, taper_details) = (
        vec![(Governing::Fixed, Vec::new()); owner.zones.len()],
        vec![Vec::new(); owner.webs.len()],
        vec![Vec::new(); owner.tapers.len()],
    );
    let evaluation = discrete.cache.get(&key).cloned().unwrap_or_default();
    admitted.extend(added);
    Ok(OwnerRun {
        x: from_key(owner, &key),
        relaxed,
        move_steps,
        state: state.unwrap_or_default(),
        iterations: iterations + resume.map_or(0, |r| r.iterations),
        search_iterations: discrete.iterations + resume.map_or(0, |r| r.search_iterations),
        evaluations: discrete.evaluations + resume.map_or(0, |r| r.evaluations),
        continuous_stop,
        discrete_stop,
        mass_continuous_kg,
        evaluation,
        governing,
        web_details,
        taper_details,
        admitted,
        movable,
        sensitivity: discrete.gradient.take(),
    })
}

/// Load update of one owner: `context` carries the loads of the optimized
/// project. The design is evaluated again; when it was feasible under the
/// loads it was sized with and violates a constraint now, it is repaired from
/// there: with the model of the violated environment, and if its design does not
/// hold in all of them, with the discrete search step by step (at most
/// [`LOAD_UPDATE_EVALUATIONS`] evaluations). Returns whether the design changed.
pub(super) fn update_loads(
    context: &Context,
    owner: &OwnerPlan,
    run: &mut OwnerRun,
    observer: &mut dyn FnMut(&Progress) -> bool,
    total_evaluations: &mut usize,
) -> Result<bool, String> {
    let violation = |e: &Evaluation| e.violation() + owner.row_violation(&run.x);
    if !run.movable.contains(&true) || violation(&run.evaluation) > VIOLATION_NOISE {
        return Ok(false);
    }
    let current = context.evaluate(owner, &run.x, false);
    *total_evaluations += 1;
    run.evaluations += 1;
    if violation(&current) <= VIOLATION_NOISE {
        // the margins under these loads and beside the repaired neighbours
        run.evaluation = current;
        return Ok(false);
    }
    let start: Vec<i64> = owner
        .variables
        .iter()
        .zip(&run.x)
        .map(|(v, value)| to_grid(v, *value))
        .collect();
    // many steps at a time in the environment that is violated; what comes out
    // has to hold in all of them
    let mut owner_there = owner.clone();
    owner_there.environment = current.environment;
    let single = context.in_one_environment();
    let mut there = Discrete {
        context: &single,
        owner: &owner_there,
        cache: HashMap::new(),
        evaluations: 0,
        // one left for the check
        limit: LOAD_UPDATE_EVALUATIONS - 1,
        iterations: 0,
        max_iterations: usize::MAX,
        confirm_all: false,
        hint: AtomicUsize::new(0),
        base: None,
        gradient: None,
    };
    there.ensure(std::slice::from_ref(&start));
    let mut watch = surrogate::Watch {
        observer: &mut *observer,
        total_evaluations: *total_evaluations,
    };
    let descent = surrogate::integer_descent(
        &mut there,
        start.clone(),
        &run.movable,
        Goal::Feasible,
        &mut watch,
    )?;
    let mut spent = there.evaluations;
    run.search_iterations += there.iterations;
    let repaired = (descent.key != start).then(|| {
        spent += 1;
        let x = from_key(owner, &descent.key);
        (context.evaluate(owner, &x, false), x)
    });
    run.evaluations += spent;
    *total_evaluations += spent;
    if let Some((evaluation, x)) = repaired {
        if evaluation.violation() + owner.row_violation(&x) <= VIOLATION_NOISE {
            run.evaluation = evaluation;
            run.x = x;
            return Ok(true);
        }
    }
    let mut discrete = Discrete {
        context,
        owner,
        cache: HashMap::from([(start.clone(), current)]),
        evaluations: 0,
        limit: LOAD_UPDATE_EVALUATIONS - spent,
        iterations: 0,
        // bounded by the evaluations
        max_iterations: usize::MAX,
        confirm_all: false,
        hint: AtomicUsize::new(0),
        base: None,
        gradient: run.sensitivity.clone(),
    };
    let (key, stop) = discrete_stage(
        &mut discrete,
        start.clone(),
        &start,
        &run.movable,
        Goal::Feasible,
        observer,
        *total_evaluations,
    )?;
    run.evaluation = discrete.cache.get(&key).cloned().unwrap_or_default();
    run.x = from_key(owner, &key);
    if stop != StopReason::Converged {
        run.discrete_stop = stop;
    }
    run.search_iterations += discrete.iterations;
    run.evaluations += discrete.evaluations;
    *total_evaluations += discrete.evaluations;
    Ok(key != start)
}

/// What stops one step less ([`governing`]) for the final design, under the
/// loads of `context` (those of the optimized project); once per owner
/// after the load update, the neighbours beyond the limits. They are
/// evaluated in the environment the search ran in; those that hold there
/// once more in all environments, because the design has to hold in all.
pub(super) fn explain(
    context: &mut Context,
    owner: &OwnerPlan,
    run: &mut OwnerRun,
    total_evaluations: &mut usize,
) {
    if !run.movable.contains(&true) {
        return;
    }
    let key: Vec<i64> = owner
        .variables
        .iter()
        .zip(&run.x)
        .map(|(v, value)| to_grid(v, *value))
        .collect();
    let mut cache = HashMap::new();
    let several = context.base.environments.is_some();
    for all_environments in [false, true] {
        if all_environments && !several {
            break;
        }
        context.all_environments = all_environments;
        let mut discrete = Discrete {
            context,
            owner,
            cache: std::mem::take(&mut cache),
            evaluations: 0,
            limit: usize::MAX,
            iterations: 0,
            max_iterations: 0,
            confirm_all: false,
            hint: AtomicUsize::new(0),
            base: None,
            gradient: None,
        };
        if all_environments {
            // forget what holds in one environment: evaluated again in all
            discrete
                .cache
                .retain(|k, e| *k != key && e.violation() > VIOLATION_NOISE);
        } else {
            // recorded: the neighbours are predicted from it
            let evaluation =
                context.evaluate_with(owner, &from_key(owner, &key), false, PanelSolve::Record);
            discrete.evaluations += 1;
            discrete.cache.insert(key.clone(), evaluation);
        }
        discrete.ensure(std::slice::from_ref(&key));
        (run.governing, run.web_details, run.taper_details) =
            governing(&mut discrete, &key, &run.movable);
        run.evaluations += discrete.evaluations;
        *total_evaluations += discrete.evaluations;
        cache = discrete.cache;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The admission solves the best candidates of every zone that come near
    /// the margin to first order, in the order of their score.
    #[test]
    fn only_the_nearest_candidates_are_solved() {
        let first = [
            Some((0, 0.2)),
            Some((0, 1.3)),
            None,
            Some((1, 0.7)),
            Some((0, 0.9)),
            Some((0, 1.3)),
            Some((0, f64::INFINITY)),
        ];
        assert_eq!(nearest_candidates(&first, 3), [6, 1, 5, 3]);
        assert_eq!(nearest_candidates(&first, 1), [6, 3]);
        assert!(nearest_candidates(&[None, Some((0, ADMISSION_NEAR))], 3).is_empty());
    }

    /// Repair steps from a design with violation 0.10 and mass 20 kg.
    #[test]
    fn repair_prefers_the_decrease_per_added_mass() {
        let from = (0.10, 20.0);
        // everything at once (0.09 for 6 kg) against one ply (0.04 for 1 kg)
        let (all, one) = ((0.01, 26.0), (0.06, 21.0));
        assert!(better_repair(from, one, all) && !better_repair(from, all, one));
        // a feasible design wins, of two the lighter one
        let (heavy, light) = ((0.0, 26.0), (0.0, 22.0));
        assert!(better_repair(from, heavy, one) && better_repair(from, light, heavy));
        // a step that also saves mass wins against any added mass
        let lighter = (0.09, 19.5);
        assert!(better_repair(from, lighter, one) && !better_repair(from, one, lighter));
    }
}
