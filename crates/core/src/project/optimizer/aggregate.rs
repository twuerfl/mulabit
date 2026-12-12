// SPDX-License-Identifier: MIT OR Apache-2.0
// Copied from rust-fea (https://github.com/twuerfl/rust-fea, private), file
// crates/fea-opt/src/aggregate.rs at commit e889a4cbcf2055d9d1749d0bfda4db8f0ab3f014, unchanged
// except this provenance note. Copied instead of a git dependency for the same reason as
// `mma.rs` (the fea-opt crate pulls in the Nastran bulk-data stack). Fixes belong into rust-fea
// first.
//! Aggregation of many stress values into one constraint (package fsz-1b; shared with the
//! topology packages).
//!
//! A free-size design has one stress per shell element and fibre, far too many for one
//! constraint row each. They are collected in the `P`-norm
//!
//! ```text
//! PN = ( sum_i v_i^P )^(1/P),      max v <= PN <= n^(1/P) max v
//! ```
//!
//! of the von Mises values `v_i`, which is smooth where the maximum is not and has the gradient
//! `d PN / d v_i = (v_i / PN)^(P-1)`. The `P`-norm over-estimates the maximum by a factor that
//! depends on the number of stressed elements, so the constraint uses the corrected value
//! `A = c PN` with `c = max v / PN` evaluated at the current design (Le, Norato, Bruns, Ha,
//! Tortorelli, "Stress-based topology optimization for continua", Structural and
//! Multidisciplinary Optimization 41 (2010) 605-620, section 3: the correction factor is held
//! constant in the sensitivity analysis and renewed every cycle). At the current design `A` is
//! the true maximum stress, so the constraint `A <= STLIM` is exact there and the gradient
//! `c d PN / d v_i` is the one of the smooth measure. The sums run in a fixed order, so the
//! result does not depend on the number of threads.

/// Exponent of the `P`-norm of a deck of the MSC dialect (there is no input word for it).
pub const PNORM_MSC: f64 = 8.0;
/// Default exponent of the `P`-norm of a deck of the OptiStruct dialect (`DOPTPRM,PNORM`).
pub const PNORM_OPTISTRUCT: f64 = 6.0;

/// Response id of the stress aggregate in the response and gradient lists (no `DRESP1` entry has
/// it: the constraint is made by the `STRESS` line of `TOMVAR` or `DSIZE`).
pub const STRESS_AGG_RID: i64 = i64::MAX - 1;
/// Item label of the corrected aggregate (the constrained value).
pub const AGG_ITEM: &str = "AGG";
/// Item label of the plain `P`-norm (reported, not constrained).
pub const PNORM_ITEM: &str = "PNORM";

/// The stress limit of a free-size design and the exponent of its aggregate.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct StressLimit {
    /// Upper bound of the von Mises stress (`STLIM` of `TOMVAR`, `UBOUND` of `DSIZE`).
    pub limit: f64,
    /// Exponent `P >= 1` of the norm.
    pub p: f64,
}

/// The `P`-norm of a list of non-negative values and the derivatives of the corrected aggregate.
#[derive(Debug, Clone, PartialEq)]
pub struct Aggregate {
    /// The plain `P`-norm `PN`.
    pub norm: f64,
    /// The largest value.
    pub max: f64,
    /// Correction factor `c = max / PN` (1 when all values vanish).
    pub correction: f64,
    /// `d A / d v_i = c (v_i / PN)^(P-1)` of the corrected aggregate `A = c PN`.
    pub weights: Vec<f64>,
}

impl Aggregate {
    /// The corrected aggregate `A = c PN`, the true maximum at the design of the values.
    pub fn value(&self) -> f64 {
        self.correction * self.norm
    }
}

/// The `P`-norm of `values` (all `>= 0`) with the gradient weights of the corrected aggregate;
/// the sum is scaled by the maximum, so large exponents do not overflow.
// DEV: FS-4
pub fn p_norm(values: &[f64], p: f64) -> Aggregate {
    let max = values.iter().copied().fold(0.0_f64, f64::max);
    if max <= 0.0 || !max.is_finite() {
        return Aggregate {
            norm: 0.0,
            max: 0.0,
            correction: 1.0,
            weights: vec![0.0; values.len()],
        };
    }
    let sum: f64 = values.iter().map(|v| (v / max).powf(p)).sum();
    let norm = max * sum.powf(1.0 / p);
    let correction = max / norm;
    // (v / PN)^(P-1) = (v / max)^(P-1) / sum^((P-1)/P)
    let denom = sum.powf((p - 1.0) / p);
    let weights = values
        .iter()
        .map(|v| correction * (v / max).powf(p - 1.0) / denom)
        .collect();
    Aggregate {
        norm,
        max,
        correction,
        weights,
    }
}

/// The gradient of the plain `P`-norm itself (`c = 1`): `(v_i / PN)^(P-1)`.
pub fn p_norm_gradient(values: &[f64], p: f64) -> Vec<f64> {
    let a = p_norm(values, p);
    a.weights
        .iter()
        .map(|w| {
            if a.correction > 0.0 {
                w / a.correction
            } else {
                0.0
            }
        })
        .collect()
}

/// The von Mises stress of the plane stress state `(sx, sy, txy)`, and its gradient over the
/// three components (`d v / d sx`, `d v / d sy`, `d v / d txy`; zero at the stress-free state).
pub fn von_mises_plane(sx: f64, sy: f64, txy: f64) -> (f64, [f64; 3]) {
    let v2 = sx * sx - sx * sy + sy * sy + 3.0 * txy * txy;
    let v = v2.max(0.0).sqrt();
    if v <= 0.0 {
        return (0.0, [0.0; 3]);
    }
    (
        v,
        [
            (2.0 * sx - sy) / (2.0 * v),
            (2.0 * sy - sx) / (2.0 * v),
            3.0 * txy / v,
        ],
    )
}
