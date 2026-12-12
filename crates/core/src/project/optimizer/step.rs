//! One step of the continuous stage behind a small trait, so the method
//! can be exchanged without touching the optimizer loop.
//!
//! The loop ([`super::continuous_stage`]) owns the evaluations, the
//! finite-difference sensitivities, the merit function and the trust
//! region; a [`ContinuousStep`] only turns the linearized data at the
//! current design into the next trial design. The method is MMA
//! ([`super::mma`], shared with rust-fea).

use super::mma;
use crate::project::model::SubproblemMethod;

/// Linearized data at the current design x (variable units: plies, mm).
pub struct StepInput<'a> {
    /// Current design.
    pub x: &'a [f64],
    /// Variable bounds.
    pub lower: &'a [f64],
    pub upper: &'a [f64],
    /// Largest move per variable (trust region).
    pub move_limit: &'a [f64],
    /// Gradient of the (linear) objective, mass per unit [kg].
    pub objective_gradient: &'a [f64],
    /// Response constraints g_j(x) >= 0 (ln RF) with their
    /// finite-difference gradients.
    pub responses: &'a [(f64, Vec<f64>)],
    /// Exact linear rows a . x >= b (minimum lay-up, manufacturing).
    pub linear_rows: &'a [(Vec<f64>, f64)],
    /// Price of a constraint violation [kg per unit of the row]: the
    /// penalty of the elastic variables.
    pub penalty: f64,
}

/// A method for one continuous step.
pub trait ContinuousStep {
    /// The next trial design.
    fn step(&mut self, input: &StepInput) -> Vec<f64>;
    /// What the method remembers, for a later continuation ([`method`]).
    fn state(&self) -> mma::MmaState;
}

/// The method of moving asymptotes (Svanberg 1987, [`mma::mma_step`]):
/// objective f0 = mass, constraints f_j = -ln RF_j <= 0, the linear rows
/// as exact rows -a . x <= -b, the trust region as its move limit. The
/// state (asymptotes, previous designs) is kept between the steps of one
/// component.
#[derive(Clone, Debug, Default)]
pub struct MmaStep {
    state: mma::MmaState,
    /// Subproblem by the interior-point method ([`mma::MmaOptions::interior_point`]).
    interior_point: bool,
}

impl ContinuousStep for MmaStep {
    fn state(&self) -> mma::MmaState {
        self.state.clone()
    }

    fn step(&mut self, input: &StepInput) -> Vec<f64> {
        let x = input.x;
        let objective: f64 = input
            .objective_gradient
            .iter()
            .zip(x)
            .map(|(w, v)| w * v)
            .sum();
        let mut f = vec![objective];
        let mut df = vec![input.objective_gradient.to_vec()];
        for (g, gradient) in input.responses {
            f.push(-g);
            df.push(gradient.iter().map(|v| -v).collect());
        }
        let evaluation = mma::Eval {
            x: x.to_vec(),
            f,
            df,
        };
        let mut rows = mma::LinearRows::default();
        for (a, b) in input.linear_rows {
            rows.push(a.iter().map(|v| -v).collect(), -b);
        }
        let options = mma::MmaOptions {
            c: input.penalty,
            interior_point: self.interior_point,
            ..mma::MmaOptions::default()
        };
        mma::mma_step(
            &mut self.state,
            &evaluation,
            &rows,
            input.lower,
            input.upper,
            input.move_limit,
            &options,
        )
    }
}

/// The method of the continuous stage (the switch point). `state`: of the
/// search it goes on with (default: a fresh one). Without it a search that
/// is interrupted after every iteration never settles: the asymptotes start
/// anew each time.
pub fn method(subproblem: SubproblemMethod, state: mma::MmaState) -> Box<dyn ContinuousStep> {
    Box::new(MmaStep {
        state,
        interior_point: subproblem == SubproblemMethod::InteriorPoint,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The minimum of 8 is five steps away, the trust region allows two:
    /// the step goes towards it instead of standing still.
    #[test]
    fn step_approaches_a_row_beyond_the_trust_region() {
        let mut method = method(SubproblemMethod::InteriorPoint, mma::MmaState::default());
        let mut x = vec![3.0];
        for _ in 0..6 {
            x = method.step(&StepInput {
                x: &x,
                lower: &[2.0],
                upper: &[30.0],
                move_limit: &[2.0],
                objective_gradient: &[0.1],
                responses: &[(1.0, vec![0.0])],
                linear_rows: &[(vec![1.0], 8.0)],
                penalty: 1000.0,
            });
        }
        assert!((x[0] - 8.0).abs() < 1e-3, "{x:?}");
    }
}
