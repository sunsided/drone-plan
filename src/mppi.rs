//! Model Predictive Path Integral control (Williams et al. 2017): a receding-horizon planner
//! that perturbs its current plan with noise many times, scores every perturbed plan, and
//! moves the plan by the cost-weighted average of the noise:
//!
//! ```text
//! w     = exp(-cost / λ)
//! w     = w / sum(w)
//! plan += sum(w * noise)
//! ```
//!
//! The interface follows `evolutionary_planning::trajectory::OnlineOptimizer`: the caller's
//! [`Objective`] rolls a control sequence out through its dynamics and returns the cost.
//!
//! ```mermaid
//! graph LR
//!     shift[shift plan one step] --> sample[sample noise]
//!     sample --> score[score plan + noise]
//!     score --> average[add weighted noise]
//!     average --> execute[execute first control]
//!     execute --> shift
//! ```

use evolutionary_planning::{Objective, sanitize, standard_normal};
use rand_core::Rng;

/// One planar control input, for example an acceleration.
pub type Control = [f64; 2];

/// Parameters of an [`Mppi`] planner.
#[derive(Debug, Clone, PartialEq)]
pub struct Config {
    /// The number of control steps in a plan, at least `1`.
    pub steps: usize,
    /// The number of perturbed plans scored per replan, at least `1`.
    pub samples: usize,
    /// The temperature `λ` in cost units, positive: small values follow the best sample,
    /// large ones average over many.
    pub lambda: f64,
    /// The standard deviation of the noise on each control component.
    pub sigma: f64,
    /// How strongly the noise of one step carries over to the next, in `[0, 1)`. Independent
    /// noise (`0`) mostly cancels itself out over a plan and explores little.
    pub smoothness: f64,
    /// Each control component is clamped to `[-limit, limit]`.
    pub limit: f64,
}

/// A receding-horizon MPPI planner.
#[derive(Debug, Clone, PartialEq)]
pub struct Mppi {
    /// The parameters.
    config: Config,
    /// The current plan, always [`Config::steps`] long.
    plan: Vec<Control>,
}

impl Mppi {
    /// A planner that starts from the all-zero plan.
    ///
    /// # Panics
    ///
    /// Panics if `steps` or `samples` is `0`, or `lambda` is not positive.
    #[must_use]
    pub fn new(config: Config) -> Self {
        assert!(
            config.steps > 0 && config.samples > 0,
            "a plan needs at least one step and one sample"
        );
        assert!(config.lambda > 0.0, "lambda must be positive");

        let plan = vec![[0.0; 2]; config.steps];

        Self { config, plan }
    }

    /// Advances the plan by one control period and improves it under `objective`, which is
    /// called exactly [`Config::samples`] times. Returns the new plan; execute its first control.
    ///
    /// The first sample is the unperturbed plan, so a good plan competes with its variations.
    pub fn replan<O, R>(&mut self, objective: &mut O, rng: &mut R) -> &[Control]
    where
        O: Objective<[Control]> + ?Sized,
        R: Rng + ?Sized,
    {
        self.shift();

        let candidates: Vec<Vec<Control>> = (0..self.config.samples)
            .map(|sample| match sample {
                0 => self.plan.clone(),
                _ => self.perturbed(rng),
            })
            .collect();
        let costs: Vec<f64> = candidates
            .iter()
            .map(|candidate| objective.evaluate(candidate))
            .collect();

        self.apply(
            &candidates,
            &path_integral_weights(&costs, self.config.lambda),
        );

        &self.plan
    }

    /// Drops the first control, which has been executed, and repeats the last one.
    fn shift(&mut self) {
        self.plan.rotate_left(1);

        if let [.., last, stale] = self.plan.as_mut_slice() {
            *stale = *last;
        }
    }

    /// The plan plus temporally correlated Gaussian noise, clamped to the control limit.
    fn perturbed<R: Rng + ?Sized>(&self, rng: &mut R) -> Vec<Control> {
        let Config {
            sigma,
            smoothness,
            limit,
            ..
        } = self.config;
        // Keeps the variance at sigma² in every step.
        let innovation = sigma * (1.0 - smoothness * smoothness).sqrt();
        let mut noise: Control = [sigma * standard_normal(rng), sigma * standard_normal(rng)];

        self.plan
            .iter()
            .map(|control| {
                let perturbed =
                    std::array::from_fn(|axis| (control[axis] + noise[axis]).clamp(-limit, limit));
                noise = noise.map(|n| smoothness * n + innovation * standard_normal(rng));

                perturbed
            })
            .collect()
    }

    /// Adds the weighted noise to the plan.
    ///
    /// The noise that counts is what is left of it after clamping, `candidate - plan`. The
    /// weights sum to one, so `plan + sum(w * (candidate - plan))` is `sum(w * candidate)`.
    fn apply(&mut self, candidates: &[Vec<Control>], weights: &[f64]) {
        self.plan.fill([0.0; 2]);

        for (candidate, weight) in candidates.iter().zip(weights) {
            for (control, sampled) in self.plan.iter_mut().zip(candidate) {
                control[0] += weight * sampled[0];
                control[1] += weight * sampled[1];
            }
        }
    }
}

/// The normalized weights `exp(-cost / lambda)`; NaN costs count as `+∞`.
///
/// Costs are taken relative to the smallest one, so the best sample always has a weight above
/// zero and the sum cannot vanish. If no cost is finite, all samples weigh the same.
fn path_integral_weights(costs: &[f64], lambda: f64) -> Vec<f64> {
    let best = costs
        .iter()
        .copied()
        .map(sanitize)
        .fold(f64::INFINITY, f64::min);
    let raw: Vec<f64> = costs
        .iter()
        .map(|&cost| {
            if best.is_finite() {
                (-(sanitize(cost) - best) / lambda).exp()
            } else {
                1.0
            }
        })
        .collect();
    let sum: f64 = raw.iter().sum();

    raw.into_iter().map(|weight| weight / sum).collect()
}

#[cfg(test)]
mod tests {
    use evolutionary_planning::SplitMix64;

    use super::*;

    /// Asserts that `weights` equals `expected` up to rounding.
    fn assert_weights(weights: &[f64], expected: &[f64]) {
        assert_eq!(weights.len(), expected.len());

        for (weight, expected) in weights.iter().zip(expected) {
            assert!((weight - expected).abs() < 1e-12, "{weight} vs {expected}");
        }
    }

    #[test]
    fn weights_survive_huge_and_non_finite_costs() {
        let third = 1.0 / 3.0;

        assert_weights(&path_integral_weights(&[1e9; 3], 1.0), &[third; 3]);
        assert_weights(
            &path_integral_weights(&[1e9, f64::NAN, f64::INFINITY], 1.0),
            &[1.0, 0.0, 0.0],
        );
        assert_weights(
            &path_integral_weights(&[f64::INFINITY; 3], 1.0),
            &[third; 3],
        );
    }

    #[test]
    fn plan_converges_to_the_optimum_within_the_limit() {
        let mut planner = Mppi::new(Config {
            steps: 5,
            samples: 200,
            lambda: 0.1,
            sigma: 0.5,
            smoothness: 0.5,
            limit: 1.0,
        });
        let mut rng = SplitMix64::new(1);
        // The optimum of the second component lies outside the limit.
        let mut objective = |plan: &[Control]| {
            plan.iter()
                .map(|u| (u[0] - 0.5).powi(2) + (u[1] + 3.0).powi(2))
                .sum::<f64>()
        };

        for _ in 0..50 {
            planner.replan(&mut objective, &mut rng);
        }

        for control in &planner.plan {
            assert!((control[0] - 0.5).abs() < 0.25, "{control:?}");
            assert!((-1.0..-0.8).contains(&control[1]), "{control:?}");
        }
    }
}
