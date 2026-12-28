//! Additive model of the neighbourhood of a grid design. Every movable variable
//! is evaluated once with one step down and once with one step up, the panels
//! of the changed zone solved and the others predicted
//! ([`PanelSolve::Redistributed`]). The change of ln u (u = 1/RF) of every
//! point of every constraint is kept; a combination of steps is the sum of its
//! changes.
//!
//! Two uses: many steps at a time ([`integer_descent`]), and leaving out
//! neighbours that are far from holding ([`Model::violation_of`]). The linear
//! rows and the bounds are exact. No design is accepted on the model: the
//! search evaluates every proposal completely.

use super::super::evaluate::{parallel_map, NO_STATION};
use super::super::PARALLEL_EVALUATIONS;
use super::*;
use std::borrow::Cow;

/// Smallest utilization that is told apart [-]: far below anything that decides,
/// it only keeps the logarithm finite.
const LEAST_UTILIZATION: f64 = 1e-6;
/// ln u of a response without a finite value [-], as in
/// [`Evaluation::violation`].
const NOT_COMPUTED: f64 = 1e6;
/// Smallest change of ln u that is kept [-]: rounding of the evaluation.
const LEAST_CHANGE: f64 = 1e-9;
/// Smallest difference of ln u that a proposal or a rejected design makes [-]:
/// above the rounding of the sums, below anything that decides.
const LEAST_LESSON: f64 = 1e-6;
/// Largest distance of a variable from the design the model was made at
/// [steps]. Chosen by the port: beyond, one step says little about the change.
const TRUST_STEPS: i64 = 3;
/// Rejected proposals in a row before the model is given up [-]. Chosen by the
/// port; each costs one complete evaluation.
const MAX_REJECTED: usize = 6;
/// Smallest predicted gain of a proposal, relative to the mass [-]: less is
/// below the error of the model (the wall lengths follow the lay-up).
const LEAST_GAIN: f64 = 2e-4;
/// Fewest steps the trust region allows [-]: a lighter zone with what it needs
/// in two or three other places. Measured: with one step the Starship wing with
/// five free zones stayed at 119.79 kg per half instead of 118.24 kg.
const LEAST_TRUST: usize = 4;
/// Rounds of the descent in the model [-], one complete evaluation each. Chosen
/// by the port as a bound; the single steps go on from there.
const MAX_ROUNDS: usize = 40;
/// Steps of the repair in the model [-]; bounds it like [`MAX_ROUNDS`].
const MAX_REPAIR_STEPS: usize = 200;
/// Share of the reserve every step is taken to use besides its own [-]: keeps
/// the order "mass per used reserve" finite for steps that use none.
const LEAST_USED_RESERVE: f64 = 0.05;
/// Smallest reserve ln RF that the order by used reserve divides by [-].
const LEAST_RESERVE: f64 = 1e-3;
/// Mass a repair step is taken to cost at least [kg]: one that adds none goes
/// first, the one with the largest decrease of the violation before the others.
const LEAST_COST_KG: f64 = 1e-6;
/// Smallest mass gain of a step in the model [kg]: rounding.
const ROUNDING_KG: f64 = 1e-9;
/// Designs evaluated for the model between two reports of the progress [-]: two
/// for every thread, so that the threads wait little and cancelling is quick.
const PROGRESS_CHUNK: usize = 2 * PARALLEL_EVALUATIONS;

/// Predicted ln u beyond which a swap or trade is clearly outside the
/// constraints and not evaluated [-]. Measured on 204 pairs of four wings: 195
/// ruled out, none of them lighter; the model was wrong by up to 0.2.
pub(in super::super) const RULED_OUT: f64 = 0.03;
/// ln u beyond which a single step is rejected without the solution of the
/// other panels [-], ln 1.005 as in the screening.
pub(super) const REJECTED: f64 = 0.005;

/// Who is told about the progress and can cancel.
pub(in super::super) struct Watch<'a> {
    pub observer: &'a mut dyn FnMut(&Progress) -> bool,
    /// Evaluations of the components before this one.
    pub total_evaluations: usize,
}

impl Watch<'_> {
    pub fn report(&mut self, discrete: &Discrete, mass_kg: f64) -> Result<(), String> {
        let progress = Progress {
            component: discrete.owner.key.clone(),
            stage: "diskret",
            iteration: discrete.iterations,
            evaluations: self.total_evaluations + discrete.evaluations,
            mass_kg,
        };
        if (self.observer)(&progress) {
            Ok(())
        } else {
            Err("Optimierung abgebrochen".into())
        }
    }
}

/// ln u of every point, response by response.
fn values(e: &Evaluation) -> Vec<(ConstraintId, Vec<(usize, f64)>)> {
    let least = LEAST_UTILIZATION.ln();
    let ln = |u: f64| u.max(LEAST_UTILIZATION).ln();
    let responses = e.responses.iter();
    responses
        .map(|r| {
            let points = if !r.g.is_finite() {
                vec![(NO_STATION, NOT_COMPUTED)]
            } else if r.points.is_empty() {
                vec![(NO_STATION, (-r.g).max(least))]
            } else {
                r.points.iter().map(|(s, u)| (*s, ln(*u))).collect()
            };
            (r.id, points)
        })
        .collect()
}

fn largest(values: impl Iterator<Item = f64>) -> f64 {
    values.fold(f64::NEG_INFINITY, f64::max)
}

/// Change of ln u by point (ascending) and of the mass [kg].
#[derive(Clone, Debug, Default)]
struct Change {
    points: Vec<(usize, f64)>,
    mass_kg: f64,
}

impl Change {
    fn at(&self, point: usize) -> f64 {
        let next = self.points.partition_point(|(p, _)| *p < point);
        let found = self.points.get(next).filter(|(p, _)| *p == point);
        found.map_or(0.0, |(_, change)| *change)
    }

    fn add(&mut self, other: &Change) {
        self.points = joined(&self.points, &other.points).collect();
        self.mass_kg += other.mass_kg;
    }

    fn reversed(&self) -> Change {
        Change {
            points: self.points.iter().map(|(p, d)| (*p, -d)).collect(),
            mass_kg: -self.mass_kg,
        }
    }
}

/// Sum of two sparse changes, point by point in ascending order.
fn joined<'a>(
    a: &'a [(usize, f64)],
    b: &'a [(usize, f64)],
) -> impl Iterator<Item = (usize, f64)> + 'a {
    let (mut i, mut j) = (0, 0);
    std::iter::from_fn(move || match (a.get(i), b.get(j)) {
        (Some(x), Some(y)) if x.0 == y.0 => {
            (i, j) = (i + 1, j + 1);
            Some((x.0, x.1 + y.1))
        }
        (Some(x), y) if y.is_none_or(|y| x.0 < y.0) => {
            i += 1;
            Some(*x)
        }
        (_, y) => {
            j += 1;
            y.copied()
        }
    })
}

/// A step of the search in the model: variables that go one step the same way.
struct Move {
    variables: Vec<usize>,
    direction: i64,
    /// Its change away from the base ([`Model::steps_from`]).
    change: Change,
}

/// A step from a design in the model and its change there.
type Step<'m> = (&'m Move, Cow<'m, Change>);

/// The designs a model is made of: (variables, side, grid point); a taper goes
/// at all stations together.
fn neighbours(
    owner: &OwnerPlan,
    key: &[i64],
    movable: &[bool],
) -> Vec<(Vec<usize>, usize, Vec<i64>)> {
    let mut list = Vec::new();
    for (i, v) in owner.variables.iter().enumerate() {
        let single = !matches!(
            v.kind,
            VariableKind::Taper { .. } | VariableKind::WebPosition { .. }
        );
        if !movable[i] || !single || idle_core_material(owner, key, i) {
            continue;
        }
        for (side, direction) in [(0, -1), (1, 1)] {
            let mut k = key.to_vec();
            k[i] += direction;
            if in_bounds(owner, &k) {
                list.push((vec![i], side, k));
            }
        }
    }
    let fits = |i: usize, k: i64| {
        let (v, value) = (&owner.variables[i], k as f64 * owner.variables[i].step);
        value >= v.lower - GRID_TOLERANCE * v.step && value <= v.upper + GRID_TOLERANCE * v.step
    };
    for taper in &owner.tapers {
        let range = taper.first_variable..taper.first_variable + owner.stations_m.len();
        for (side, direction) in [(0, -1), (1, 1)] {
            let stations: Vec<usize> = range
                .clone()
                .filter(|&i| movable[i] && fits(i, key[i] + direction))
                .collect();
            if !stations.is_empty() {
                let mut k = key.to_vec();
                stations.iter().for_each(|&i| k[i] += direction);
                list.push((stations, side, k));
            }
        }
    }
    list
}

/// Evaluations a model at `key` needs; one more if `key` is not recorded.
pub(super) fn model_cost(owner: &OwnerPlan, key: &[i64], movable: &[bool]) -> usize {
    neighbours(owner, key, movable).len()
}

pub(in super::super) struct Model {
    /// The design the changes were computed at.
    at: Vec<i64>,
    /// The design `level` belongs to.
    base: Vec<i64>,
    ids: Vec<(ConstraintId, std::ops::Range<usize>)>,
    /// ln u of the points at `base`, with what the last rejected designs added.
    level: Vec<f64>,
    /// `level` without the latter.
    evaluated: Vec<f64>,
    /// Per variable [down, up] the change of one step; None: not possible.
    steps: Vec<[Option<Change>; 2]>,
    /// The steps down and up of the search ([`Self::moves`]).
    moves: [Vec<Move>; 2],
}

/// What a proposal has to keep to.
struct Terms<'a> {
    refused: &'a [Vec<i64>],
    /// Steps of the proposal at most.
    most: usize,
    goal: Goal,
    threads: usize,
}

/// A design in the model.
struct State {
    key: Vec<i64>,
    level: Vec<f64>,
}

impl State {
    fn go(&mut self, key: Vec<i64>, change: &Change) {
        self.key = key;
        change.points.iter().for_each(|(p, d)| self.level[*p] += d);
    }
}

fn excess(level: &[f64]) -> f64 {
    level.iter().map(|v| v.max(0.0)).sum()
}

impl Model {
    /// Evaluate the steps at `key`. None: not enough evaluations left, several
    /// environments at a time (no record), or a design that cannot be computed.
    pub fn new(
        discrete: &mut Discrete,
        key: &[i64],
        movable: &[bool],
        watch: &mut Watch,
    ) -> Result<Option<Model>, String> {
        let owner = discrete.owner;
        if discrete.context.all_environments {
            return Ok(None);
        }
        let jobs = neighbours(owner, key, movable);
        let room = discrete.limit.saturating_sub(discrete.evaluations);
        if jobs.is_empty() || jobs.len() + 1 > room {
            return Ok(None);
        }
        let x = from_key(owner, key);
        if discrete.base.as_ref().is_none_or(|(k, _)| k != key) {
            // panels far from their limit keep the prediction from the last
            // record where it fits
            let old = discrete.base.take();
            let old = old.filter(|(k, _)| !moves_a_web(owner, &from_key(owner, k), &x));
            let report = old.and_then(|(_, e)| e.buckling);
            let solve = report
                .as_deref()
                .map_or(PanelSolve::Record, PanelSolve::Decide);
            let e = discrete.context.evaluate_with(owner, &x, false, solve);
            discrete.evaluations += 1;
            discrete.base = Some((key.to_vec(), e));
        }
        let Some(base) = discrete.base.as_ref().map(|(_, e)| e.clone()) else {
            return Ok(None);
        };
        let Some(report) = base.buckling.as_deref().filter(|_| base.failed.is_none()) else {
            return Ok(None);
        };
        let mut results = Vec::new();
        for chunk in jobs.chunks(PROGRESS_CHUNK) {
            let points: Vec<Vec<f64>> = chunk.iter().map(|j| from_key(owner, &j.2)).collect();
            let solve = PanelSolve::Redistributed(report);
            let context = discrete.context;
            results.extend(context.evaluate_many_with(owner, &points, false, solve));
            discrete.evaluations += points.len();
            watch.report(discrete, base.mass_kg)?;
        }
        let jobs = jobs.into_iter().map(|(list, side, _)| (list, side));
        let jobs: Vec<_> = jobs.zip(results).collect();
        Ok(Some(Model::from_steps(owner, key, &base, &jobs)))
    }

    /// The model of the evaluated steps ((variables, side), evaluation).
    fn from_steps(
        owner: &OwnerPlan,
        key: &[i64],
        base: &Evaluation,
        jobs: &[((Vec<usize>, usize), Evaluation)],
    ) -> Model {
        let mut ids = Vec::new();
        let (mut stations, mut level) = (Vec::new(), Vec::new());
        for (id, list) in values(base) {
            let start = level.len();
            for (s, v) in list {
                stations.push(s);
                level.push(v);
            }
            ids.push((id, start..level.len()));
        }
        let mut steps = vec![[None, None]; owner.variables.len()];
        for ((list, side), e) in jobs {
            if e.failed.is_some() {
                continue;
            }
            let mut change = vec![0.0; level.len()];
            for (id, new) in values(e) {
                let Some((_, range)) = ids.iter().find(|i| i.0 == id) else {
                    continue;
                };
                let old = &level[range.clone()];
                if new.len() == range.len() {
                    for ((c, old), (_, v)) in change[range.clone()].iter_mut().zip(old).zip(new) {
                        *c = v - old;
                    }
                } else {
                    // other points: the largest one stands for all
                    let d = largest(new.iter().map(|p| p.1)) - largest(old.iter().copied());
                    change[range.clone()].fill(d);
                }
            }
            let shared = |share: &dyn Fn(usize) -> f64| -> Vec<(usize, f64)> {
                let points = change.iter().enumerate().map(|(p, d)| (p, d * share(p)));
                points.filter(|(_, d)| d.abs() > LEAST_CHANGE).collect()
            };
            let mass_of = |i: usize| owner.variables[i].unit_mass_kg * owner.variables[i].step;
            let total: f64 = list.iter().map(|&i| mass_of(i)).sum();
            for &i in list {
                steps[i][*side] = Some(match owner.variables[i].kind {
                    // the sections are independent; a response of the whole
                    // component is shared by mass
                    VariableKind::Taper { station, .. } => Change {
                        points: shared(&|p| match stations[p] {
                            s if s == station => 1.0,
                            NO_STATION => mass_of(i) / total.max(f64::MIN_POSITIVE),
                            _ => 0.0,
                        }),
                        mass_kg: if *side == 0 { -mass_of(i) } else { mass_of(i) },
                    },
                    _ => Change {
                        points: shared(&|_| 1.0),
                        mass_kg: e.mass_kg - base.mass_kg,
                    },
                });
            }
        }
        let moves = Model::moves(owner, &steps);
        Model {
            at: key.to_vec(),
            base: key.to_vec(),
            ids,
            evaluated: level.clone(),
            level,
            steps,
            moves,
        }
    }

    /// Steps of the search [down, up]: single variables and, per taper, the
    /// stations outboard (up: inboard) of every one.
    fn moves(owner: &OwnerPlan, steps: &[[Option<Change>; 2]]) -> [Vec<Move>; 2] {
        let n = owner.stations_m.len();
        [(0, -1), (1, 1)].map(|(side, direction)| {
            let known = |i: &usize| steps[*i][side].is_some();
            let mut lists: Vec<Vec<usize>> = (0..owner.variables.len())
                .filter(known)
                .map(|i| vec![i])
                .collect();
            for first in owner.tapers.iter().map(|t| t.first_variable) {
                for s in 1..n {
                    let range = if direction < 0 {
                        first + s - 1..first + n
                    } else {
                        first..first + s + 1
                    };
                    let part: Vec<usize> = range.filter(known).collect();
                    if part.len() > 1 {
                        lists.push(part);
                    }
                }
            }
            let of = |variables: Vec<usize>| {
                let mut change = Change::default();
                for step in variables.iter().filter_map(|&i| steps[i][side].as_ref()) {
                    change.add(step);
                }
                Move {
                    variables,
                    direction,
                    change,
                }
            };
            lists.into_iter().map(of).collect()
        })
    }

    /// Does the model belong to `key`, as it was evaluated there?
    pub fn is_at(&self, key: &[i64]) -> bool {
        self.at == key && self.base == key
    }

    /// Level and mass change of `key`; None where a step is unknown.
    fn predict(&self, key: &[i64]) -> Option<(Vec<f64>, f64)> {
        let mut level = self.level.clone();
        let mut mass = 0.0;
        for (i, (k, b)) in key.iter().zip(&self.base).enumerate() {
            let d = k - b;
            if d == 0 {
                continue;
            }
            let step = self.steps[i][usize::from(d > 0)].as_ref()?;
            let count = d.abs() as f64;
            for (p, c) in &step.points {
                level[*p] += count * c;
            }
            mass += count * step.mass_kg;
        }
        Some((level, mass))
    }

    /// Predicted mass change of `key` [kg]; infinite where it is unknown.
    fn mass_of(&self, key: &[i64]) -> f64 {
        self.predict(key).map_or(f64::INFINITY, |p| p.1)
    }

    /// Largest predicted ln u of `key`; None: not known to the model.
    pub fn violation_of(&self, key: &[i64]) -> Option<f64> {
        self.predict(key)
            .map(|(level, _)| largest(level.into_iter()))
    }

    /// Take over an evaluated design. `accepted`: it is the new base; otherwise
    /// only what the model missed at violated points is added.
    fn learn(&mut self, key: &[i64], e: &Evaluation, accepted: bool) {
        let Some((predicted, _)) = self.predict(key) else {
            return;
        };
        if accepted {
            self.level.clone_from(&predicted);
        }
        for (id, new) in values(e) {
            let Some((_, range)) = self.ids.iter().find(|i| i.0 == id) else {
                continue;
            };
            let expected = &predicted[range.clone()];
            // by how much every point was missed
            let missed: Vec<f64> = if new.len() == range.len() {
                let pairs = new.iter().zip(expected);
                pairs.map(|((_, v), q)| v - q).collect()
            } else {
                let d = largest(new.iter().map(|p| p.1)) - largest(expected.iter().copied());
                vec![d; range.len()]
            };
            for (p, d) in range.clone().zip(missed) {
                if accepted {
                    self.level[p] += d;
                } else if d > 0.0 && predicted[p] + d > 0.0 {
                    self.level[p] += d + LEAST_LESSON;
                }
            }
        }
        if accepted {
            self.base = key.to_vec();
            self.evaluated.clone_from(&self.level);
        }
    }

    /// The steps [down, up] from `key` with their changes. Back towards the base
    /// a step takes back what the way there added: a ply less and a ply more
    /// do not change ln u by the same amount.
    fn steps_from(&self, key: &[i64]) -> [Vec<Step<'_>>; 2] {
        let change = |step: &'_ Move| -> Option<Change> {
            let back = |i: usize| (key[i] - self.base[i]) * step.direction < 0;
            if !step.variables.iter().any(|&i| back(i)) {
                return None;
            }
            let side = usize::from(step.direction > 0);
            let mut sum = Change::default();
            for &i in &step.variables {
                if back(i) {
                    sum.add(&self.steps[i][1 - side].as_ref()?.reversed());
                } else {
                    sum.add(self.steps[i][side].as_ref()?);
                }
            }
            Some(sum)
        };
        [&self.moves[0], &self.moves[1]].map(|list| {
            let steps = list.iter();
            steps
                .map(|m| (m, change(m).map_or(Cow::Borrowed(&m.change), Cow::Owned)))
                .collect()
        })
    }

    /// Is `key` in the bounds and within the reach of the model?
    fn allowed(&self, owner: &OwnerPlan, key: &[i64], most: usize) -> bool {
        in_bounds(owner, key)
            && steps_between(owner, &self.base, key) <= most
            && key.iter().enumerate().all(|(i, k)| {
                let known = || self.steps[i][usize::from(*k > self.base[i])].is_some();
                (k - self.at[i]).abs() <= TRUST_STEPS && (*k == self.base[i] || known())
            })
    }

    /// Lightest design found in the model: repair, then steps and pairs of
    /// steps. `by_reserve`: the order prefers mass per used reserve.
    /// `forced`: this step down is taken whatever it violates, the repair makes
    /// up for it elsewhere (then without pairs).
    fn propose(
        &self,
        owner: &OwnerPlan,
        by_reserve: bool,
        forced: Option<usize>,
        terms: &Terms,
    ) -> Option<Vec<i64>> {
        let mut state = State {
            key: self.base.clone(),
            level: self.level.clone(),
        };
        let mut held: &[usize] = &[];
        if let Some(step) = forced {
            let step = &self.moves[0][step];
            let key = shifted(&state.key, step);
            if !self.allowed(owner, &key, terms.most) {
                return None;
            }
            state.go(key, &step.change);
            held = &step.variables;
        }
        if !self.repair(owner, &mut state, held, terms) {
            // out of reach: less violated is a design too
            let rows = |key: &[i64]| owner.row_violation(&from_key(owner, key));
            let less = excess(&state.level) + rows(&state.key)
                < excess(&self.level) + rows(&self.base) - LEAST_LESSON;
            return (forced.is_none() && less).then_some(state.key);
        }
        if terms.goal == Goal::Lightest {
            while let Some((key, change)) =
                self.lighter(owner, &state, by_reserve, forced.is_none(), terms)
            {
                state.go(key, &change);
            }
        }
        (state.key != self.base).then_some(state.key)
    }

    /// Steps with the largest decrease of the violation per mass until the
    /// design holds in the model; `held` variables do not go up. False: it
    /// cannot.
    fn repair(&self, owner: &OwnerPlan, state: &mut State, held: &[usize], terms: &Terms) -> bool {
        let rows = |key: &[i64]| owner.row_violation(&from_key(owner, key));
        for _ in 0..MAX_REPAIR_STEPS {
            let row_violation = rows(&state.key);
            if excess(&state.level) + row_violation <= VIOLATION_NOISE {
                return true;
            }
            let steps = self.steps_from(&state.key);
            let mut best: Option<(f64, Vec<i64>, &Change)> = None;
            for (step, change) in steps.iter().flatten() {
                if step.direction > 0 && step.variables.iter().any(|i| held.contains(i)) {
                    continue;
                }
                let less = |(p, d): &(usize, f64)| {
                    let v = state.level[*p];
                    v.max(0.0) - (v + d).max(0.0)
                };
                let gain: f64 = change.points.iter().map(less).sum();
                // at most this, with every row repaired: the rows are looked at
                // only where it can win
                let gain = gain + row_violation;
                let cost = change.mass_kg.max(LEAST_COST_KG);
                if gain <= LEAST_CHANGE || best.as_ref().is_some_and(|b| gain / cost <= b.0) {
                    continue;
                }
                let key = shifted(&state.key, step);
                if !self.allowed(owner, &key, terms.most) {
                    continue;
                }
                let gain = gain - rows(&key);
                let rate = gain / cost;
                if gain > LEAST_CHANGE && best.as_ref().is_none_or(|b| rate > b.0) {
                    best = Some((rate, key, change));
                }
            }
            let Some((_, key, change)) = best else {
                return false;
            };
            state.go(key, change);
        }
        false
    }

    /// The best lighter design one step from `state`, or, if there is none and
    /// `pairs`, one step down and one up. The pairs run in parallel, one task
    /// per step down; the first of equal ones wins, whatever thread was faster.
    fn lighter(
        &self,
        owner: &OwnerPlan,
        state: &State,
        by_reserve: bool,
        pairs: bool,
        terms: &Terms,
    ) -> Option<(Vec<i64>, Change)> {
        type Found = (f64, Vec<i64>, Change);
        // `violated`: the points the first change leaves violated, a cheap test
        // before the others
        let look = |(a, da): &Step, b: Option<&Step>, violated: &[(usize, f64)], least: f64| {
            let mass = da.mass_kg + b.map_or(0.0, |(_, db)| db.mass_kg);
            let bound = if by_reserve {
                -mass / LEAST_USED_RESERVE
            } else {
                -mass
            };
            if mass >= -ROUNDING_KG || bound <= least {
                return None;
            }
            let second: &[(usize, f64)] = b.map_or(&[], |(_, db)| &db.points);
            if let Some((b, db)) = b {
                let stays = |(p, d): &(usize, f64)| {
                    let d = d + db.at(*p);
                    d > 0.0 && state.level[*p] + d > 0.0
                };
                // a variable in both would stay where it is
                if violated.iter().any(stays) || a.variables.iter().any(|i| b.variables.contains(i))
                {
                    return None;
                }
            }
            let mut key = shifted(&state.key, a);
            if let Some((b, _)) = b {
                key = shifted(&key, b);
            }
            if !self.allowed(owner, &key, terms.most) {
                return None;
            }
            let mut used: f64 = 0.0;
            for (p, d) in joined(&da.points, second) {
                if d > 0.0 {
                    if state.level[p] + d > 0.0 {
                        return None;
                    }
                    used = used.max(d / (-state.level[p]).max(LEAST_RESERVE));
                }
            }
            let rate = if by_reserve {
                -mass / (LEAST_USED_RESERVE + used)
            } else {
                -mass
            };
            let holds = rate > least
                && owner.row_violation(&from_key(owner, &key)) <= VIOLATION_NOISE
                && !terms.refused.contains(&key);
            holds.then(|| {
                let change = Change {
                    points: joined(&da.points, second).collect(),
                    mass_kg: mass,
                };
                (rate, key, change)
            })
        };
        let steps = self.steps_from(&state.key);
        let mut best: Option<Found> = None;
        for step in steps.iter().flatten() {
            let least = best.as_ref().map_or(0.0, |b| b.0);
            best = look(step, None, &[], least).or(best);
        }
        if best.is_none() && pairs {
            let [down, up] = &steps;
            let of_one = |a: usize| {
                let a = &down[a];
                let points = a.1.points.iter().copied();
                let violated: Vec<(usize, f64)> = points
                    .filter(|(p, d)| *d > 0.0 && state.level[*p] + d > 0.0)
                    .collect();
                let mut own: Option<Found> = None;
                for b in up {
                    let least = own.as_ref().map_or(0.0, |o| o.0);
                    own = look(a, Some(b), &violated, least).or(own);
                }
                own
            };
            let found = parallel_map(terms.threads, down.len(), of_one);
            let first_best = |a: Found, b: Found| if b.0 > a.0 { b } else { a };
            best = found.into_iter().flatten().reduce(first_best);
        }
        best.map(|(_, key, change)| (key, change))
    }

    /// The lightest proposal that gains at least `least` kg: from both orders of
    /// the steps, and if they find nothing, from one step down after the other
    /// with what it needs elsewhere.
    fn best_proposal(&self, owner: &OwnerPlan, least: f64, terms: &Terms) -> Option<Vec<i64>> {
        let lightest = |proposals: Vec<Option<Vec<i64>>>| {
            let rated = proposals
                .into_iter()
                .flatten()
                .map(|k| (self.mass_of(&k), k));
            rated
                .filter(|(mass, k)| -*mass > least && !terms.refused.contains(k))
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .map(|(_, k)| k)
        };
        let orders = [false, true].map(|by_reserve| self.propose(owner, by_reserve, None, terms));
        lightest(orders.into()).or_else(|| {
            let of_one = |step: usize| self.propose(owner, false, Some(step), terms);
            lightest(parallel_map(terms.threads, self.moves[0].len(), of_one))
        })
    }
}

fn shifted(key: &[i64], step: &Move) -> Vec<i64> {
    let mut key = key.to_vec();
    step.variables
        .iter()
        .for_each(|&i| key[i] += step.direction);
    key
}

/// Number of steps between two designs, those of one taper counted once.
fn steps_between(owner: &OwnerPlan, a: &[i64], b: &[i64]) -> usize {
    let mut tapers = vec![0; owner.tapers.len()];
    let mut count = 0;
    for (v, (a, b)) in owner.variables.iter().zip(a.iter().zip(b)) {
        let d = (a - b).unsigned_abs() as usize;
        match v.kind {
            VariableKind::Taper { taper, .. } => tapers[taper] = d.max(tapers[taper]),
            _ => count += d,
        }
    }
    count + tapers.iter().sum::<usize>()
}

/// End of a descent in the model.
pub(in super::super) struct Descent {
    /// The best completely evaluated design.
    pub key: Vec<i64>,
    /// The model, where it still belongs to that design.
    pub model: Option<Model>,
    /// `Converged`: the model finds nothing better.
    pub stop: StopReason,
}

/// Descend from the evaluated design `start` with many steps at a time. No model
/// is made where there is nothing to do: no iterations left, or a repair of a
/// design that holds.
pub(in super::super) fn integer_descent(
    discrete: &mut Discrete,
    start: Vec<i64>,
    movable: &[bool],
    goal: Goal,
    watch: &mut Watch,
) -> Result<Descent, String> {
    let holds = discrete
        .score(&start)
        .is_some_and(|s| s.0 <= VIOLATION_NOISE);
    let stop = if discrete.iterations >= discrete.max_iterations {
        StopReason::IterationLimit
    } else {
        StopReason::Converged
    };
    if stop == StopReason::Converged && !(goal == Goal::Feasible && holds) {
        if let Some(model) = Model::new(discrete, &start, movable, watch)? {
            return follow(discrete, model, movable, goal, watch);
        }
    }
    Ok(Descent {
        key: start,
        model: None,
        stop,
    })
}

/// [`integer_descent`] with a model at hand, from its design.
fn follow(
    discrete: &mut Discrete,
    mut model: Model,
    movable: &[bool],
    goal: Goal,
    watch: &mut Watch,
) -> Result<Descent, String> {
    let owner = discrete.owner;
    let mut key = model.base.clone();
    let mut stop = StopReason::Converged;
    let mut refused: Vec<Vec<i64>> = Vec::new();
    let mut in_a_row = 0;
    // the trust region: steps of one proposal, halved after a rejection
    let mut most = usize::MAX;
    for _ in 0..MAX_ROUNDS {
        let Some(current) = discrete.score(&key) else {
            break;
        };
        let feasible = current.0 <= VIOLATION_NOISE;
        if goal == Goal::Feasible && feasible {
            break;
        }
        watch.report(discrete, current.1)?;
        // a violated design moves whatever the mass
        let least = if feasible {
            LEAST_GAIN * current.1
        } else {
            f64::NEG_INFINITY
        };
        let terms = Terms {
            refused: &refused,
            most,
            goal,
            threads: PARALLEL_EVALUATIONS,
        };
        let proposal = if in_a_row < MAX_REJECTED {
            model.best_proposal(owner, least, &terms)
        } else {
            None
        };
        if proposal.is_none() && model.at == model.base {
            break;
        }
        if discrete.iterations >= discrete.max_iterations {
            stop = StopReason::IterationLimit;
            break;
        }
        discrete.iterations += 1;
        let Some(next) = proposal else {
            // the steps evaluated again where the descent is now
            let Some(renewed) = Model::new(discrete, &key, movable, watch)? else {
                break;
            };
            model = renewed;
            in_a_row = 0;
            most = usize::MAX;
            continue;
        };
        if !discrete.ensure(std::slice::from_ref(&next)) {
            stop = StopReason::EvaluationLimit;
            break;
        }
        let (Some(new), Some(e)) = (discrete.score(&next), discrete.cache.get(&next)) else {
            break;
        };
        let accepted = better(new, current);
        model.learn(&next, e, accepted);
        if accepted {
            key = next;
            in_a_row = 0;
            most = most.saturating_mul(2);
        } else {
            most = most.min((steps_between(owner, &next, &key) / 2).max(LEAST_TRUST));
            refused.push(next);
            in_a_row += 1;
        }
    }
    model.level.clone_from(&model.evaluated);
    let model = model.is_at(&key).then_some(model);
    Ok(Descent { key, model, stop })
}

#[cfg(test)]
mod tests;
