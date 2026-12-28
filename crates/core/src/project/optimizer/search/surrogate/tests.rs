use super::super::super::tests::{initial_design, legacy, with_project};
use super::super::super::{evaluate, owner_stations, plan};
use super::*;

/// The planned owner of the Legacy with masses and rows, and its initial design.
fn with_legacy(key: &str, check: impl FnOnce(&Context, &OwnerPlan, &[f64], &Evaluation)) {
    let mut project = legacy();
    let settings = project.optimizer.take().unwrap_or_default();
    project.optimizer = Some(settings.clone());
    with_project(&project, key, |context, mut owner| {
        let laminates = project.laminates.as_ref().unwrap();
        let first = context.evaluate(&owner, &initial_design(&owner), false);
        let owners = layup::zone_owners(&project).into_iter();
        let structure = owners.filter(|o| o.key == key).flat_map(|o| o.structure);
        let structure: Vec<_> = structure.cloned().collect();
        let stations = owner_stations(&first);
        plan::plan_tapers(&mut owner, laminates, &structure, &settings, stations);
        evaluate::set_masses(&mut owner, &first.perimeters);
        plan::build_rows(&mut owner, laminates, &settings, &first.adjacent);
        // again with the stations of the tapers
        let x = initial_design(&owner);
        let first = context.evaluate(&owner, &x, false);
        check(&context, &owner, &x, &first);
    });
}

fn key_of(owner: &OwnerPlan, x: &[f64]) -> Vec<i64> {
    let variables = owner.variables.iter().zip(x);
    variables.map(|(v, value)| to_grid(v, *value)).collect()
}

fn free(owner: &OwnerPlan) -> Vec<bool> {
    let variables = owner.variables.iter();
    variables
        .map(|v| !v.candidate && v.upper > v.lower)
        .collect()
}

fn discrete<'a, 'b>(
    context: &'a Context<'b>,
    owner: &'a OwnerPlan,
    limits: (usize, usize),
) -> Discrete<'a, 'b> {
    Discrete {
        context,
        owner,
        cache: HashMap::new(),
        evaluations: 0,
        limit: limits.0,
        iterations: 0,
        max_iterations: limits.1,
        confirm_all: false,
        hint: AtomicUsize::new(0),
        base: None,
        gradient: None,
    }
}

/// Pseudo-random numbers in 0..1, the same in every run (linear congruences).
fn random(state: &mut u64) -> f64 {
    *state = (*state * 16807) % 2147483647;
    *state as f64 / 2147483647.0
}

/// A model of made-up changes: every step down uses reserve at some points,
/// every step up gives some back.
fn made_up_model(owner: &OwnerPlan, key: &[i64], movable: &[bool]) -> Model {
    const POINTS: usize = 60;
    let mut state = 4711;
    let level: Vec<f64> = (0..POINTS)
        .map(|_| 0.02 - 0.4 * random(&mut state))
        .collect();
    let mut steps = vec![[None, None]; owner.variables.len()];
    for (list, side, _) in neighbours(owner, key, movable) {
        for i in list {
            let v = &owner.variables[i];
            let sign = if side == 0 { 1.0 } else { -1.0 };
            let mut points = Vec::new();
            for p in 0..POINTS {
                if random(&mut state) < 0.2 {
                    points.push((p, sign * 0.2 * random(&mut state)));
                }
            }
            steps[i][side] = Some(Change {
                points,
                mass_kg: -sign * v.unit_mass_kg * v.step,
            });
        }
    }
    let moves = Model::moves(owner, &steps);
    Model {
        at: key.to_vec(),
        base: key.to_vec(),
        ids: Vec::new(),
        evaluated: level.clone(),
        level,
        steps,
        moves,
    }
}

#[test]
fn sparse_changes_are_added_point_by_point() {
    let a = [(1, 1.0), (3, 2.0), (4, 0.5)];
    let b = [(0, 4.0), (3, -1.0), (9, 1.0)];
    let sum: Vec<_> = joined(&a, &b).collect();
    assert_eq!(sum, [(0, 4.0), (1, 1.0), (3, 1.0), (4, 0.5), (9, 1.0)]);
    assert_eq!(joined(&[], &b).collect::<Vec<_>>(), b);
    assert_eq!(joined(&a, &[]).collect::<Vec<_>>(), a);
}

/// Every proposal keeps the linear rows (taper rules, minimum lay-up), the
/// bounds and the trust region, holds in the model, and is the same with any
/// number of threads.
#[test]
fn proposals_keep_the_rows_whatever_the_number_of_threads() {
    with_legacy("wing", |_, owner, x, _| {
        assert!(!owner.tapers.is_empty() && !owner.rows.is_empty());
        // rounded up as in the search
        let mut key = key_of(owner, x);
        plan::repair_taper(owner, &mut key);
        assert_eq!(owner.row_violation(&from_key(owner, &key)), 0.0);
        let model = made_up_model(owner, &key, &free(owner));
        assert!(excess(&model.level) > 0.0, "a design to repair");
        let mut proposals = 0;
        for most in [LEAST_TRUST, 8, usize::MAX] {
            for goal in [Goal::Lightest, Goal::Feasible] {
                let found = [1, 3, 8].map(|threads| {
                    let terms = Terms {
                        refused: &[],
                        most,
                        goal,
                        threads,
                    };
                    let mut all: Vec<_> = [false, true]
                        .map(|by_reserve| model.propose(owner, by_reserve, None, &terms))
                        .into();
                    let steps = 0..model.moves[0].len();
                    let forced = steps.map(|s| model.propose(owner, false, Some(s), &terms));
                    all.extend(forced);
                    all.push(model.best_proposal(owner, f64::NEG_INFINITY, &terms));
                    all
                });
                assert_eq!(found[0], found[1]);
                assert_eq!(found[0], found[2]);
                for k in found[0].iter().flatten() {
                    // steps there and back: as the sum from the base says
                    let (level, _) = model.predict(k).unwrap();
                    assert!(excess(&level) < excess(&model.level) + LEAST_LESSON);
                    // others only come nearer to the constraints
                    if model.violation_of(k).unwrap() <= VIOLATION_NOISE {
                        let rows = owner.row_violation(&from_key(owner, k));
                        assert!(rows <= VIOLATION_NOISE);
                        proposals += 1;
                    }
                    assert!(in_bounds(owner, k) && steps_between(owner, &key, k) <= most);
                    let reach = k.iter().zip(&key).map(|(a, b)| (a - b).abs()).max();
                    assert!(reach.unwrap() <= TRUST_STEPS);
                }
                if most == usize::MAX {
                    let k = found[0].last().unwrap().as_ref().expect("a proposal");
                    assert!(model.violation_of(k).unwrap() <= VIOLATION_NOISE);
                }
            }
        }
        assert!(proposals > 20, "{proposals}");
    });
}

/// A model with every sign wrong proposes designs that violate; none is taken.
#[test]
fn a_design_only_the_model_accepts_is_not_taken() {
    with_legacy("wing/flap", |context, owner, x, first| {
        assert!(first.violation() <= VIOLATION_NOISE);
        let (key, movable) = (key_of(owner, x), free(owner));
        let mut discrete = discrete(context, owner, (usize::MAX, usize::MAX));
        discrete.ensure(std::slice::from_ref(&key));
        let mut go = |_: &Progress| true;
        let mut watch = Watch {
            observer: &mut go,
            total_evaluations: 0,
        };
        let made = Model::new(&mut discrete, &key, &movable, &mut watch).unwrap();
        let mut model = made.expect("a model");
        for change in model.steps.iter_mut().flatten().flatten() {
            change.points.iter_mut().for_each(|(_, d)| *d = -*d);
        }
        model.moves = Model::moves(owner, &model.steps);
        let end = follow(&mut discrete, model, &movable, Goal::Lightest, &mut watch).unwrap();
        let holds = |k: &[i64]| discrete.score(k).unwrap().0 <= VIOLATION_NOISE;
        assert!(discrete.cache.keys().any(|k| !holds(k)), "a wrong proposal");
        assert!(holds(&end.key));
        assert!(discrete.score(&end.key).unwrap().1 <= first.mass_kg);
        assert!(!discrete.cache[&end.key].partial);
    });
}

/// No swap or trade that the model rules out is lighter and holds: at the
/// entered design and where the search ends.
fn ruled_out_pairs_do_not_improve(key: &str) {
    with_legacy(key, |context, owner, x, _| {
        let movable = free(owner);
        let mut discrete = discrete(context, owner, (usize::MAX, usize::MAX));
        let start = key_of(owner, x);
        let mut go = |_: &Progress| true;
        let end = discrete_stage(
            &mut discrete,
            start.clone(),
            &start,
            &movable,
            Goal::Lightest,
            &mut go,
            0,
        );
        let (end, stop) = end.unwrap();
        assert_eq!(stop, StopReason::Converged);
        let mut left_out = 0;
        for at in [start, end] {
            discrete.ensure(std::slice::from_ref(&at));
            let current = discrete.score(&at).unwrap();
            if current.0 > VIOLATION_NOISE {
                continue;
            }
            let mut go = |_: &Progress| true;
            let mut watch = Watch {
                observer: &mut go,
                total_evaluations: 0,
            };
            let model = Model::new(&mut discrete, &at, &movable, &mut watch).unwrap();
            let model = model.expect("a model");
            let mut pairs = swaps(owner, &at, &movable);
            pairs.extend(trades(owner, &at, &movable));
            pairs.retain(|k| model.violation_of(k).is_some_and(|v| v > RULED_OUT));
            left_out += pairs.len();
            discrete.screen(&at, &pairs);
            for k in &pairs {
                let better = discrete.score(k).is_some_and(|s| better(s, current));
                assert!(!better, "{key}: {k:?} from {at:?}");
            }
        }
        eprintln!("{key}: {left_out} pairs ruled out");
        assert!(left_out > 0);
    });
}

#[test]
fn ruled_out_pairs_of_the_tail_do_not_improve() {
    ruled_out_pairs_do_not_improve("horizontal_tail");
}

#[test]
#[ignore = "slow: the complete neighbourhood of the Legacy wing"]
fn ruled_out_pairs_of_the_wing_do_not_improve() {
    ruled_out_pairs_do_not_improve("wing");
}

/// The descent reports its progress, stops when it is cancelled, and keeps to
/// the limits of evaluations and iterations.
#[test]
fn the_descent_can_be_cancelled_and_keeps_its_limits() {
    with_legacy("wing/flap", |context, owner, x, _| {
        let movable = free(owner);
        // two steps heavier: there is something to do
        let mut key = key_of(owner, x);
        for (i, v) in owner.variables.iter().enumerate() {
            if movable[i] && matches!(v.kind, VariableKind::Plies { .. }) {
                key[i] += 2;
            }
        }
        assert!(in_bounds(owner, &key));
        let run = |limits: (usize, usize), calls: usize| {
            let mut discrete = discrete(context, owner, limits);
            discrete.ensure(std::slice::from_ref(&key));
            let mut reports: Vec<usize> = Vec::new();
            let mut observer = |p: &Progress| {
                reports.push(p.evaluations);
                reports.len() < calls
            };
            let mut watch = Watch {
                observer: &mut observer,
                total_evaluations: 100,
            };
            let goal = Goal::Lightest;
            let end = integer_descent(&mut discrete, key.clone(), &movable, goal, &mut watch);
            (end, discrete.evaluations, discrete.iterations, reports)
        };
        let (end, evaluations, iterations, reports) = run((usize::MAX, usize::MAX), usize::MAX);
        let end = end.unwrap();
        assert!(end.stop == StopReason::Converged && end.key != key);
        assert!(iterations > 1 && reports.len() > iterations);
        assert!(reports.windows(2).all(|r| r[0] <= r[1]) && reports[0] > 100);
        // cancelled in the evaluations of the model and between the proposals
        for calls in 1..=3 {
            let (end, ..) = run((usize::MAX, usize::MAX), calls);
            assert!(end.is_err());
        }
        // one iteration
        let (end, _, iterations, _) = run((usize::MAX, 1), usize::MAX);
        assert_eq!(iterations, 1);
        assert_eq!(end.unwrap().stop, StopReason::IterationLimit);
        // no room for a model, and none for all proposals
        let cost = model_cost(owner, &key, &movable);
        let (end, spent, ..) = run((cost, usize::MAX), usize::MAX);
        assert_eq!((end.unwrap().key, spent), (key.clone(), 1));
        for limit in [cost + 2, cost + 3, evaluations - 1] {
            let (end, spent, ..) = run((limit, usize::MAX), usize::MAX);
            assert!(end.is_ok() && spent <= limit, "{spent} of {limit}");
        }
    });
}

/// With the complete confirmation the search evaluates the neighbours that the
/// model rules out, and ends no heavier.
#[test]
fn the_complete_confirmation_evaluates_every_pair() {
    with_legacy("horizontal_tail", |context, owner, x, _| {
        let movable = free(owner);
        let start = key_of(owner, x);
        let [plain, confirmed] = [false, true].map(|confirm_all| {
            let mut discrete = discrete(context, owner, (usize::MAX, usize::MAX));
            discrete.confirm_all = confirm_all;
            let mut go = |_: &Progress| true;
            let goal = Goal::Lightest;
            let start = start.clone();
            let end = discrete_stage(
                &mut discrete,
                start.clone(),
                &start,
                &movable,
                goal,
                &mut go,
                0,
            );
            let (key, stop) = end.unwrap();
            assert_eq!(stop, StopReason::Converged);
            let mut pairs = swaps(owner, &key, &movable);
            pairs.extend(trades(owner, &key, &movable));
            pairs.retain(|k| owner.row_violation(&from_key(owner, k)) <= VIOLATION_NOISE);
            let known = pairs.iter().all(|k| discrete.cache.contains_key(k));
            let score = discrete.score(&key).unwrap();
            (discrete.evaluations, score, known)
        });
        eprintln!("evaluations {} and {}", plain.0, confirmed.0);
        assert!(!plain.2 && confirmed.2);
        assert!(confirmed.0 > plain.0);
        assert!(confirmed.1 .0 <= VIOLATION_NOISE && confirmed.1 .1 <= plain.1 .1);
    });
}
