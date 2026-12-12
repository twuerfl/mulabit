//! The two stages of one owner: continuous relaxation (MMA with
//! finite-difference sensitivities, ply-group admission) and the discrete
//! search on the grid, then the governing constraints.

use super::evaluate::{ConstraintId, Context, Evaluation};
use super::plan::{self, OwnerPlan, RowKind, VariableKind};
use super::{
    step, Governing, Progress, StopReason, CONVERGED_STEPS, FINITE_DIFFERENCE_STEPS,
    GRID_TOLERANCE, INITIAL_MOVE_STEPS, LOAD_UPDATE_EVALUATIONS, MAX_MOVE_STEPS, MIN_MOVE_STEPS,
    MOVE_GROWTH, MOVE_REDUCTION, PENALTY_STEPS, VIOLATION_NOISE,
};
use crate::project::buckling::PanelSolve;
use crate::project::model::{OptimizerSettings, SensitivityMethod};
use std::collections::HashMap;

/// A candidate ply group is screened only in zones with a response
/// constraint below this reserve factor [-]: a group can only save mass
/// where a constraint is (nearly) active. Chosen by the port: the
/// continuous optimum leaves the active constraints at RF ≈ 1; 1.25 also
/// catches those held up by the minimum lay-up or a bound.
pub const SCREENING_ACTIVE_RF: f64 = 1.25;

/// A candidate ply group is admitted when its gain of ln RF per kg for an
/// active constraint of its zone exceeds that of the best existing group
/// by this fraction [-]. Chosen by the port: 10 % keeps candidates that
/// are only as good as the existing groups (no saving, more variables)
/// out.
pub const ADMISSION_MARGIN: f64 = 0.1;

/// Levels of partial taper moves besides the full one (halves, quarters)
/// [-]. Chosen by the port: a global constraint (tip deflection,
/// frequency) can forbid the full move; two levels give 6 partial moves
/// per taper and search iteration.
pub const TAPER_FALLBACK_TRIES: usize = 2;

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

/// Finite-difference step of a variable at a value (backward at the
/// upper bound).
fn fd_step(lower: f64, upper: f64, step: f64, value: f64) -> f64 {
    let h = FINITE_DIFFERENCE_STEPS * step;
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
    let current = match (method, &current.buckling) {
        (SensitivityMethod::Analytic, None) => {
            recorded = context.evaluate_with(owner, x, true, PanelSolve::Record);
            *evaluations += 1;
            &recorded
        }
        _ => current,
    };
    let linearized = |i: usize| {
        method == SensitivityMethod::Analytic
            && !matches!(owner.variables[i].kind, VariableKind::WebPosition { .. })
    };
    let n = owner.variables.len();
    let mut points = Vec::new();
    let mut jobs = Vec::new();
    for (i, v) in owner.variables.iter().enumerate() {
        if !active[i] || matches!(v.kind, VariableKind::Taper { .. }) {
            continue;
        }
        let h = fd_step(v.lower, v.upper, v.step, x[i]);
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
            let h = fd_step(v.lower, v.upper, v.step, x[i]);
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
            .evaluate_many_with(owner, &pick(true), true, PanelSolve::Linearized(report))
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

/// Result of a continuous stage.
pub(super) struct ContinuousRun {
    pub x: Vec<f64>,
    pub evaluation: Evaluation,
    pub iterations: usize,
    pub stop: StopReason,
    pub last: Option<Sensitivity>,
}

/// Continuous stage over the active variables (the others stay).
#[allow(clippy::too_many_arguments)]
pub(super) fn continuous_stage(
    context: &Context,
    owner: &OwnerPlan,
    x0: &[f64],
    initial: &Evaluation,
    settings: &OptimizerSettings,
    active: &[bool],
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
        });
    }
    let heaviest = owner
        .variables
        .iter()
        .map(|v| v.unit_mass_kg * v.step)
        .fold(0.0, f64::max);
    let penalty = PENALTY_STEPS * heaviest.max(f64::MIN_POSITIVE);
    let mut phi = merit(owner, &x, &current, penalty);
    let mut move_steps = INITIAL_MOVE_STEPS;
    let mut method = step::method();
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
    while iterations < settings.max_iterations as usize {
        if *evaluations + singles + joint + 1 > limit {
            stop = StopReason::EvaluationLimit;
            break;
        }
        iterations += 1;
        let sensitivity = sensitivities(
            context,
            owner,
            &x,
            &current,
            active,
            settings.sensitivities,
            evaluations,
        );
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
        let upper: Vec<f64> = variables.iter().map(|v| v.upper).collect();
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
            stop = StopReason::Converged;
            break;
        }
        let mut candidate = x.clone();
        for (k, &i) in index.iter().enumerate() {
            candidate[i] = trial[k];
        }
        // the next base of the analytic sensitivities
        let solve = match settings.sensitivities {
            SensitivityMethod::Analytic => PanelSolve::Record,
            SensitivityMethod::FiniteDifference => PanelSolve::Full,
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
                stop = StopReason::Converged;
                break;
            }
        }
        let progress = Progress {
            component: owner.key.clone(),
            stage: "kontinuierlich",
            iteration: iterations,
            evaluations: total_evaluations + *evaluations,
            mass_kg: current.mass_kg,
        };
        if !observer(&progress) {
            return Err("Optimierung abgebrochen".into());
        }
    }
    current.runs = Vec::new();
    current.buckling = None;
    Ok(ContinuousRun {
        x,
        evaluation: current,
        iterations,
        stop,
        last,
    })
}

/// Admission of candidate ply groups at the continuous optimum x: every
/// candidate of a zone with an active constraint is evaluated with one
/// ply; it is admitted when its gain of ln RF per kg for an active
/// constraint beats the best existing group of the zone by
/// [`ADMISSION_MARGIN`] (at most `max_added_groups_per_zone` per zone).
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
    let results = context.evaluate_many(owner, &points, true);
    *evaluations += points.len();
    let mut scored: Vec<(usize, usize, f64)> = Vec::new();
    for (&c, e) in candidates.iter().zip(&results) {
        let z = owner.variables[c].zone.expect("zone of a ply group");
        let dm = e.mass_kg - current.mass_kg;
        if e.failed.is_some() || dm <= 0.0 {
            continue;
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
        if score > 1.0 + ADMISSION_MARGIN {
            scored.push((z, c, score));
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
    let k = match v.kind {
        VariableKind::WebPosition { .. } | VariableKind::CoreMaterial { .. } => {
            (value / v.step).round() as i64
        }
        _ => (value / v.step - GRID_TOLERANCE).ceil() as i64,
    };
    k.clamp(lower, upper.max(lower))
}

pub(super) struct OwnerRun {
    pub x: Vec<f64>,
    pub iterations: usize,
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
}

/// Discrete cache and evaluation counter.
pub(super) struct Discrete<'a, 'b> {
    pub context: &'a Context<'b>,
    pub owner: &'a OwnerPlan,
    pub cache: HashMap<Vec<i64>, Evaluation>,
    pub evaluations: usize,
    pub limit: usize,
}

impl Discrete<'_, '_> {
    /// Evaluate grid points (cached; uncached ones in parallel). Returns
    /// false if the evaluation limit stopped it.
    fn ensure(&mut self, keys: &[Vec<i64>]) -> bool {
        let mut missing: Vec<Vec<i64>> = Vec::new();
        for k in keys {
            if !self.cache.contains_key(k) && !missing.contains(k) {
                missing.push(k.clone());
            }
        }
        let room = self.limit.saturating_sub(self.evaluations);
        let limited = missing.len() > room;
        missing.truncate(room);
        if !missing.is_empty() {
            let points: Vec<Vec<f64>> = missing.iter().map(|k| from_key(self.owner, k)).collect();
            let results = self.context.evaluate_many(self.owner, &points, false);
            self.evaluations += missing.len();
            for (k, e) in missing.into_iter().zip(results) {
                self.cache.insert(k, e);
            }
        }
        !limited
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

fn in_bounds(owner: &OwnerPlan, key: &[i64]) -> bool {
    owner.variables.iter().zip(key).all(|(v, &k)| {
        let value = k as f64 * v.step;
        value >= v.lower - GRID_TOLERANCE * v.step && value <= v.upper + GRID_TOLERANCE * v.step
    })
}

/// The taper moves at a key: per taper station-wise moves down (the
/// stations whose points all stay within RF >= 1 in the joint step down
/// and whose minimum lay-up allows it; all of them, then halves down to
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
        // stations whose single step down keeps the rows (minimum lay-up,
        // taper rules) and whose points hold in the joint step
        let x_key = from_key(owner, key);
        let eligible: Vec<usize> = (0..n)
            .filter(|&s| joint[taper.first_variable + s] != key[taper.first_variable + s])
            .filter(|&s| e.station_utilization(s) <= 1.0 + VIOLATION_NOISE)
            .filter(|&s| {
                let mut single = key.to_vec();
                single[taper.first_variable + s] -= 1;
                let y = from_key(owner, &single);
                owner.rows.iter().all(|r| {
                    r.kind != RowKind::Minimum
                        || r.violation(&y) <= r.violation(&x_key) + VIOLATION_NOISE
                })
            })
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
        let mut iteration = 0;
        loop {
            iteration += 1;
            let current = discrete.score(&key).expect("evaluated");
            if goal == Goal::Feasible && current.0 <= VIOLATION_NOISE {
                return Ok(key);
            }
            // single moves (not the tapers), then the taper moves
            let singles: Vec<(usize, Vec<i64>)> = (0..n)
                .filter(|&i| {
                    movable[i] && !matches!(owner.variables[i].kind, VariableKind::Taper { .. })
                })
                .flat_map(|i| [-1, 1].map(|d| (i, d)))
                .map(|(i, d)| {
                    let mut k = key.clone();
                    k[i] += d;
                    (i, k)
                })
                .filter(|(_, k)| in_bounds(owner, k))
                .collect();
            let keys: Vec<Vec<i64>> = singles.iter().map(|(_, k)| k.clone()).collect();
            let mut complete = discrete.ensure(&keys);
            let tapers = taper_moves(discrete, &key, movable);
            complete &= discrete.ensure(&tapers);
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
                complete &= discrete.ensure(std::slice::from_ref(&combined));
                if let Some(s) = discrete.score(&combined) {
                    if best.as_ref().is_none_or(|b| better(s, b.1)) {
                        best = Some((combined, s));
                    }
                }
            }
            if best.is_none() && complete && current.0 <= VIOLATION_NOISE {
                // swaps of one step of a heavy variable for a lighter one
                let sizing = |i: usize| {
                    movable[i]
                        && matches!(
                            owner.variables[i].kind,
                            VariableKind::Plies { .. } | VariableKind::Core { .. }
                        )
                };
                let swaps: Vec<Vec<i64>> = (0..n)
                    .flat_map(|i| (0..n).map(move |j| (i, j)))
                    .filter(|&(i, j)| i != j && sizing(i) && sizing(j))
                    .filter(|&(i, j)| {
                        owner.variables[j].unit_mass_kg * owner.variables[j].step
                            < owner.variables[i].unit_mass_kg * owner.variables[i].step
                    })
                    .map(|(i, j)| {
                        let mut k = key.clone();
                        k[i] -= 1;
                        k[j] += 1;
                        k
                    })
                    .filter(|k| in_bounds(owner, k))
                    .collect();
                let complete = discrete.ensure(&swaps);
                for k in &swaps {
                    let Some(s) = discrete.score(k) else { continue };
                    if better(s, current) && best.as_ref().is_none_or(|b| better(s, b.1)) {
                        best = Some((k.clone(), s));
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
                iteration,
                evaluations: total_evaluations + discrete.evaluations,
                mass_kg: current.1,
            };
            if !observer(&progress) {
                return Err("Optimierung abgebrochen".into());
            }
            match best {
                Some((k, s)) => {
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
                        if !discrete.ensure(std::slice::from_ref(&next)) {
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
        let tight = variable.and_then(|i| {
            owner.rows.iter().find(|r| {
                r.kind == RowKind::Minimum
                    && r.coefficients[i] > 0.0
                    && r.violation(&y) > VIOLATION_NOISE
            })
        });
        match (tight, variable) {
            (Some(r), _) => kinds.push((Governing::MinimumLayup, r.text.clone())),
            (None, Some(i)) => {
                let v = &owner.variables[i];
                let bound = if y[i] < v.lower { v.lower } else { v.upper };
                kinds.push((Governing::Bounds, format!("Grenze {}", fmt_value(bound))));
            }
            (None, None) => kinds.push((Governing::Bounds, "Grenze".into())),
        }
        return kinds;
    }
    for row in &owner.rows {
        if row.violation(&y) > row.violation(&x) + VIOLATION_NOISE {
            let kind = match row.kind {
                RowKind::Minimum => Governing::MinimumLayup,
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
/// and per taper.
#[allow(clippy::type_complexity)]
fn governing(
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
                    RowKind::Minimum => Governing::MinimumLayup,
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

/// Optimize one owner.
pub(super) fn optimize_owner(
    context: &Context,
    owner: &OwnerPlan,
    initial: &Evaluation,
    settings: &OptimizerSettings,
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
    if !active.iter().chain(&categorical).any(|a| *a) {
        let mut evaluation = initial.clone();
        evaluation.runs = Vec::new();
        return Ok(OwnerRun {
            x: x0,
            iterations: 0,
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
        });
    }
    let mut evaluations = 0;
    let mut run = continuous_stage(
        context,
        owner,
        &x0,
        initial,
        settings,
        &active,
        &mut evaluations,
        observer,
        total_evaluations,
    )?;
    // admission of added ply groups at the continuous optimum
    let mut admitted = Vec::new();
    if owner.variables.iter().any(|v| v.candidate) {
        let sensitivity = match run.last.clone() {
            Some(s) => s,
            None => sensitivities(
                context,
                owner,
                &run.x,
                &run.evaluation,
                &active,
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
            &active,
            settings,
            &mut evaluations,
        );
        if !admitted.is_empty() {
            for &c in &admitted {
                active[c] = true;
            }
            let previous = run.iterations;
            let x1 = run.x.clone();
            let e1 = run.evaluation.clone();
            run = continuous_stage(
                context,
                owner,
                &x1,
                &e1,
                settings,
                &active,
                &mut evaluations,
                observer,
                total_evaluations,
            )?;
            run.iterations += previous;
        }
    }
    let movable: Vec<bool> = active
        .iter()
        .zip(&categorical)
        .map(|(a, c)| *a || *c)
        .collect();
    let mut discrete = Discrete {
        context,
        owner,
        cache: HashMap::new(),
        evaluations,
        limit: settings.max_evaluations as usize,
    };
    let mut start: Vec<i64> = owner
        .variables
        .iter()
        .zip(&run.x)
        .map(|(v, value)| to_grid(v, *value))
        .collect();
    plan::repair_taper(owner, &mut start);
    let initial_key: Vec<i64> = owner
        .variables
        .iter()
        .map(|v| to_grid(v, v.initial))
        .collect();
    let (key, discrete_stop) = discrete_stage(
        &mut discrete,
        start,
        &initial_key,
        &movable,
        Goal::Lightest,
        observer,
        total_evaluations,
    )?;
    // the evaluation limit can leave no room for the discrete stage: the
    // reported design (the rounded continuous optimum) is still evaluated,
    // once beyond the limit, so its mass and margins are reported
    if !discrete.cache.contains_key(&key) {
        let evaluation = context.evaluate(owner, &from_key(owner, &key), false);
        discrete.evaluations += 1;
        discrete.cache.insert(key.clone(), evaluation);
    }
    let (governing, web_details, taper_details) = governing(&mut discrete, &key, &movable);
    let evaluation = discrete.cache.get(&key).cloned().unwrap_or_default();
    Ok(OwnerRun {
        x: from_key(owner, &key),
        iterations: run.iterations,
        evaluations: discrete.evaluations,
        continuous_stop: run.stop,
        discrete_stop,
        mass_continuous_kg: Some(run.evaluation.mass_kg),
        evaluation,
        governing,
        web_details,
        taper_details,
        admitted,
        movable,
    })
}

/// Load update of one owner: `context` carries the loads of the optimized
/// project. The design is evaluated again; when it was feasible under the
/// loads it was sized with and violates a constraint now, the discrete
/// search repairs it from there (at most [`LOAD_UPDATE_EVALUATIONS`]
/// evaluations). Returns whether the design changed.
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
        return Ok(false);
    }
    let start: Vec<i64> = owner
        .variables
        .iter()
        .zip(&run.x)
        .map(|(v, value)| to_grid(v, *value))
        .collect();
    let mut discrete = Discrete {
        context,
        owner,
        cache: HashMap::from([(start.clone(), current)]),
        evaluations: 0,
        limit: LOAD_UPDATE_EVALUATIONS,
    };
    let (key, _) = discrete_stage(
        &mut discrete,
        start.clone(),
        &start,
        &run.movable,
        Goal::Feasible,
        observer,
        *total_evaluations,
    )?;
    (run.governing, run.web_details, run.taper_details) =
        governing(&mut discrete, &key, &run.movable);
    run.evaluation = discrete.cache.get(&key).cloned().unwrap_or_default();
    run.x = from_key(owner, &key);
    run.evaluations += discrete.evaluations;
    *total_evaluations += discrete.evaluations;
    Ok(key != start)
}

#[cfg(test)]
mod tests {
    use super::*;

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
