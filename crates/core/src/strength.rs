//! Strength margin evaluation: reserve factor (RF) or margin of safety (MoS)
//! per cross-section station.
//!
//! Conventions (binding for the whole program):
//! * All loads are LIMIT loads: the LAST cases, the LFS/LAKO cases, the
//!   section loads Q/MB/MD and the stresses derived from them.
//! * The allowables of the SCHI cards (SIGMA, TAU) are DESIGN allowables:
//!   failure strength with knockdowns for scatter and environment, but
//!   WITHOUT a hidden safety factor.
//! * The safety factor j (`[strength] j`, default 1.5) is applied here and
//!   only here.
//!
//! The section analysis delivers the utilization J = sqrt(JN^2 + JT^2) with
//! JN = sigma / sigma_allow and JT = tau / tau_allow at limit load. The
//! reference listing prints J as "MAXIMUM SAFETY FACTOR", although it is a
//! utilization (J > 1 = allowable exceeded). From it:
//!
//! * RF  = allowable / (j * limit stress) = 1 / (j * J)
//! * MoS = RF - 1
//!
//! Only one of the two is reported (`[strength] margin = "rf" | "mos"`).
//!
//! A RUMP card is computed in two section runs (vertical loading, then
//! horizontal loading superposed with the vertical ratios). The original's
//! J of the card is that of the combined evaluation; here the two runs are
//! evaluated as ONE station whose J is the larger of the two runs, located
//! at the fuselage station x.

use crate::section::station_input::SectionMode;
use crate::section::stress::{DesignLoadCase, StressReport};
use crate::section::SectionStation;
use serde::{Deserialize, Serialize};

/// Default safety factor j (ultimate load = j * limit load) [-]: the
/// factor of safety of CS-23 / CS-22 / LTF-UL (CS 23.2230(a)(2), CS 22.303,
/// LTF-UL § 303), applied to the limit loads in the margin evaluation only.
/// Configurable via `[strength] j`; old decks with the factor already
/// contained in the SCHI allowables use j = 1.0.
pub const DEFAULT_SAFETY_FACTOR: f64 = 1.5;

/// Marker for a value that is not evaluable (utilization, margin, shear
/// centre of a degenerate case) in MULABIT's own text output and in the
/// degenerate rows of the reference listing blocks.
pub const NOT_EVALUATED: &str = "n.a.";

/// Which margin is reported.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum MarginKind {
    /// Reserve factor RF = 1 / (j J); sufficient strength for RF >= 1.
    #[default]
    Rf,
    /// Margin of safety MoS = RF - 1; sufficient strength for MoS >= 0.
    Mos,
}

impl MarginKind {
    /// Short label ("RF" or "MoS").
    pub fn label(self) -> &'static str {
        match self {
            MarginKind::Rf => "RF",
            MarginKind::Mos => "MoS",
        }
    }

    /// Label of the normal-stress margin ("RF_σ" or "MoS_σ").
    pub fn label_sigma(self) -> &'static str {
        match self {
            MarginKind::Rf => "RF_σ",
            MarginKind::Mos => "MoS_σ",
        }
    }

    /// Label of the shear-stress margin ("RF_τ" or "MoS_τ").
    pub fn label_tau(self) -> &'static str {
        match self {
            MarginKind::Rf => "RF_τ",
            MarginKind::Mos => "MoS_τ",
        }
    }

    /// Value at which the strength is just sufficient.
    pub fn threshold(self) -> f64 {
        match self {
            MarginKind::Rf => 1.0,
            MarginKind::Mos => 0.0,
        }
    }

    /// Defining formula, for headers and tooltips.
    pub fn formula(self) -> &'static str {
        match self {
            MarginKind::Rf => "RF = allowable / (j * limit stress) = 1 / (j * J)",
            MarginKind::Mos => "MoS = allowable / (j * limit stress) - 1 = 1 / (j * J) - 1",
        }
    }
}

/// Strength evaluation parameters (TOML `[strength]`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct StrengthParams {
    /// Safety factor j applied to the limit loads [-] (> 0).
    #[serde(rename = "j")]
    pub safety_factor: f64,
    /// Reported margin: reserve factor or margin of safety.
    pub margin: MarginKind,
}

impl Default for StrengthParams {
    fn default() -> Self {
        StrengthParams {
            safety_factor: DEFAULT_SAFETY_FACTOR,
            margin: MarginKind::Rf,
        }
    }
}

impl StrengthParams {
    /// Check the parameters (j must be positive and finite).
    pub fn validate(&self) -> Result<(), String> {
        if self.safety_factor.is_finite() && self.safety_factor > 0.0 {
            Ok(())
        } else {
            Err(format!(
                "[strength] j = {} must be a positive number",
                self.safety_factor
            ))
        }
    }

    /// Reserve factor from the utilization J at limit load. Infinite for
    /// J <= 0 (unloaded). Stations without allowables carry no J at all
    /// (`Option::None` upstream) and never reach this function.
    pub fn reserve_factor(&self, utilization: f64) -> f64 {
        if utilization > 0.0 {
            1.0 / (self.safety_factor * utilization)
        } else {
            f64::INFINITY
        }
    }

    /// The configured margin (RF or MoS) from the utilization J.
    pub fn margin_for(&self, utilization: f64) -> f64 {
        let rf = self.reserve_factor(utilization);
        match self.margin {
            MarginKind::Rf => rf,
            MarginKind::Mos => rf - 1.0,
        }
    }

    /// Strength sufficient (RF >= 1) for the utilization J?
    pub fn sufficient(&self, utilization: f64) -> bool {
        self.reserve_factor(utilization) >= 1.0
    }

    /// The configured margin (RF or MoS) from a reserve factor.
    pub fn margin_from_rf(&self, reserve_factor: f64) -> f64 {
        match self.margin {
            MarginKind::Rf => reserve_factor,
            MarginKind::Mos => reserve_factor - 1.0,
        }
    }

    /// Margin value as text with `decimals` digits; "inf" without load,
    /// [`NOT_EVALUATED`] without allowables (None).
    pub fn format_margin(&self, value: Option<f64>, decimals: usize) -> String {
        match value {
            Some(value) if value.is_finite() => format!("{value:.decimals$}"),
            Some(_) => "inf".to_string(),
            None => NOT_EVALUATED.to_string(),
        }
    }
}

/// Reserve factors of one point / load case per failure mode and combined
/// (quadratic interaction as in the original program):
/// RF_sigma = sigma_allow / (j sigma), RF_tau = tau_allow / (j tau),
/// RF = 1 / sqrt(RF_sigma^-2 + RF_tau^-2) = 1 / (j J).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ReserveFactors {
    /// Combined RF
    pub combined: f64,
    /// Normal stress RF_sigma
    pub sigma: f64,
    /// Shear stress RF_tau
    pub tau: f64,
}

impl ReserveFactors {
    /// Unloaded / not checked (all infinite).
    pub const UNLOADED: ReserveFactors = ReserveFactors {
        combined: f64::INFINITY,
        sigma: f64::INFINITY,
        tau: f64::INFINITY,
    };

    /// From the stress ratios of a design load case (J, JN, JT; the sign of
    /// JN / JT is ignored).
    pub fn of_design(design: &DesignLoadCase, params: &StrengthParams) -> Self {
        ReserveFactors {
            combined: params.reserve_factor(design.utilization),
            sigma: params.reserve_factor(design.utilization_normal.abs()),
            tau: params.reserve_factor(design.utilization_shear.abs()),
        }
    }

    /// The three values as configured margins (RF or MoS).
    pub fn margins(&self, params: &StrengthParams) -> ReserveFactors {
        ReserveFactors {
            combined: params.margin_from_rf(self.combined),
            sigma: params.margin_from_rf(self.sigma),
            tau: params.margin_from_rf(self.tau),
        }
    }
}

/// Reserve factors of a computed section run at its governing point and
/// load case (the design load case with the largest stress ratio). None if
/// no segment of the run has allowables (not evaluated).
pub fn station_reserve_factors(
    stress: &StressReport,
    params: &StrengthParams,
) -> Option<ReserveFactors> {
    let utilization = stress.max_utilization?;
    if utilization <= 0.0 {
        return Some(ReserveFactors::UNLOADED);
    }
    let combined = params.reserve_factor(utilization);
    stress
        .design_load_cases
        .iter()
        .filter(|design| design.load_case == stress.max_utilization_load_case)
        .max_by(|a, b| a.utilization.total_cmp(&b.utilization))
        .map(|design| ReserveFactors {
            combined,
            ..ReserveFactors::of_design(design, params)
        })
        .or(Some(ReserveFactors {
            combined,
            ..ReserveFactors::UNLOADED
        }))
}

/// Coordinate axis of a station position.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StationAxis {
    /// Spanwise coordinate y of a wing/tail section (STRT)
    #[default]
    Span,
    /// Fuselage station x of a RUMP card
    Fuselage,
}

impl StationAxis {
    /// Axis of a computed section station.
    pub fn of(station: &SectionStation) -> Self {
        match station.input.mode {
            SectionMode::Wing => StationAxis::Span,
            SectionMode::Vertical | SectionMode::Horizontal => StationAxis::Fuselage,
        }
    }

    /// Coordinate letter for labels ("y" or "x").
    pub fn letter(self) -> &'static str {
        match self {
            StationAxis::Span => "y",
            StationAxis::Fuselage => "x",
        }
    }

    /// Column label for a list of stations: "y", "x", or "y/x" when mixed.
    pub fn column_letter(margins: &[StationMargin]) -> &'static str {
        let has = |axis| margins.iter().any(|m| m.axis == axis);
        match (has(StationAxis::Span), has(StationAxis::Fuselage)) {
            (false, true) => "x",
            (true, true) => "y/x",
            _ => "y",
        }
    }
}

/// Margin of one computed cross-section station (a STRT station, or both
/// runs of a RUMP card combined).
#[derive(Clone, Debug, PartialEq)]
pub struct StationMargin {
    /// Index into `Results::sections` (RUMP: the run that carries J; the
    /// horizontal run on ties)
    pub section_index: usize,
    /// Line of the STRT (or RUMP) card
    pub card_line: usize,
    /// Axis of `position_m`: span y (STRT) or fuselage x (RUMP)
    pub axis: StationAxis,
    /// Station coordinate [m] along `axis`
    pub position_m: f64,
    /// Governing load case (largest utilization)
    pub governing_load_case: usize,
    /// Utilization J at limit load (the listing's "MAXIMUM SAFETY FACTOR");
    /// None = not evaluated (no segment with allowables)
    pub utilization: Option<f64>,
    /// Reserve factor 1 / (j J); None = not evaluated
    pub reserve_factor: Option<f64>,
    /// Configured margin (equal to `reserve_factor` for RF, RF - 1 for MoS);
    /// None = not evaluated
    pub margin: Option<f64>,
    /// Segments without allowables (they do not contribute to J)
    pub segments_without_allowables: usize,
}

/// `first` and `second` are the vertical and horizontal run of one RUMP card.
fn is_rump_pair(first: &SectionStation, second: &SectionStation) -> bool {
    first.input.mode == SectionMode::Vertical
        && second.input.mode == SectionMode::Horizontal
        && first.card_line == second.card_line
}

/// Margins of all successfully computed stations, in listing order. The
/// vertical and horizontal runs of a RUMP card give one entry.
pub fn evaluate(sections: &[SectionStation], params: &StrengthParams) -> Vec<StationMargin> {
    let margin_of = |section_index: usize| {
        let station = &sections[section_index];
        let output = station.result.as_ref().ok()?;
        let utilization = output.stress.max_utilization;
        Some(StationMargin {
            section_index,
            card_line: station.card_line,
            axis: StationAxis::of(station),
            position_m: station.input.y_m,
            governing_load_case: output.stress.max_utilization_load_case,
            utilization,
            reserve_factor: utilization.map(|u| params.reserve_factor(u)),
            margin: utilization.map(|u| params.margin_for(u)),
            segments_without_allowables: output.stress.zero_allowable_segments,
        })
    };
    let mut margins = Vec::new();
    let mut section_index = 0;
    while section_index < sections.len() {
        let station = &sections[section_index];
        let partner = sections.get(section_index + 1);
        if partner.is_some_and(|next| is_rump_pair(station, next)) {
            let vertical = margin_of(section_index);
            let horizontal = margin_of(section_index + 1);
            // the run with the larger J; an evaluated run beats one without
            // allowables (None < Some)
            let combined = match (vertical, horizontal) {
                (Some(v), Some(h)) => Some(if v.utilization > h.utilization { v } else { h }),
                (v, h) => h.or(v),
            };
            margins.extend(combined);
            section_index += 2;
        } else {
            margins.extend(margin_of(section_index));
            section_index += 1;
        }
    }
    margins
}

/// Station with the smallest margin (largest utilization; the first one
/// on ties). None if no station carries a positive utilization (unloaded
/// or not evaluated).
pub fn governing_station(margins: &[StationMargin]) -> Option<&StationMargin> {
    margins
        .iter()
        .fold(None, |best: Option<&StationMargin>, candidate| match best {
            Some(current) if current.utilization >= candidate.utilization => Some(current),
            _ if candidate.utilization.is_some_and(|u| u > 0.0) => Some(candidate),
            _ => best,
        })
}

/// Text block appended by the CLI after the reference listing: one line per
/// station plus the governing station. Empty without computed stations.
pub fn report(sections: &[SectionStation], params: &StrengthParams) -> String {
    let margins = evaluate(sections, params);
    if margins.is_empty() {
        return String::new();
    }
    let kind = params.margin.label();
    let axis = StationAxis::column_letter(&margins);
    let mut text = String::new();
    text.push_str("1 Strength evaluation (MULABIT, not part of the original listing)\n");
    text.push_str(
        " All loads are limit loads; SCHI allowables are design allowables (no safety factor)\n",
    );
    text.push_str(&format!(" Safety factor j = {:.3}\n", params.safety_factor));
    text.push_str(&format!(" {}\n", params.margin.formula()));
    text.push_str(
        " J = utilisation at limit load (printed above as \"MAXIMUM SAFETY FACTOR\")\n\n",
    );
    text.push_str(&format!(
        " {:>5} {:>9} {:>10} {:>9} {:>10}\n",
        "line",
        format!("{axis} [m]"),
        "J",
        "loadcase",
        kind
    ));
    for station in &margins {
        text.push_str(&format!(
            " {:>5} {:>9.3} {:>10} {:>9} {:>10}{}\n",
            station.card_line,
            station.position_m,
            station
                .utilization
                .map_or(NOT_EVALUATED.to_string(), |u| format!("{u:.3}")),
            if station.utilization.is_some_and(|u| u > 0.0) {
                station.governing_load_case.to_string()
            } else {
                "-".to_string()
            },
            params.format_margin(station.margin, 3),
            if station.utilization.is_none_or(|u| params.sufficient(u)) {
                ""
            } else {
                "  < insufficient"
            }
        ));
    }
    match governing_station(&margins) {
        Some(governing) => text.push_str(&format!(
            "\n Minimum {kind} {} at {} = {:.3} m (line {}, loadcase {})\n",
            params.format_margin(governing.margin, 3),
            governing.axis.letter(),
            governing.position_m,
            governing.card_line,
            governing.governing_load_case
        )),
        None => {
            text.push_str("\n No stress against allowables at any station: no margin evaluated\n")
        }
    }
    let station_count = sections.len()
        - sections
            .windows(2)
            .filter(|pair| is_rump_pair(&pair[0], &pair[1]))
            .count();
    let skipped = station_count - margins.len();
    if skipped > 0 {
        text.push_str(&format!(" {skipped} station(s) not computed (see above)\n"));
    }
    let zero: usize = margins
        .iter()
        .map(|station| station.segments_without_allowables)
        .sum();
    if zero > 0 {
        text.push_str(&format!(
            " {zero} segment(s) without allowables are not checked\n"
        ));
    }
    text
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tolerance::FLOAT_EXACT;

    #[test]
    fn rf_and_mos() {
        let rf = StrengthParams::default();
        assert_eq!(rf.margin, MarginKind::Rf);
        assert!((rf.reserve_factor(0.5) - 1.0 / 0.75).abs() < FLOAT_EXACT);
        assert!(rf.sufficient(1.0 / 1.5));
        assert!(!rf.sufficient(0.7));
        assert_eq!(rf.reserve_factor(0.0), f64::INFINITY);
        let mos = StrengthParams {
            safety_factor: 2.0,
            margin: MarginKind::Mos,
        };
        assert!((mos.margin_for(0.25) - 1.0).abs() < FLOAT_EXACT);
        assert_eq!(mos.format_margin(Some(f64::INFINITY), 3), "inf");
        assert_eq!(mos.format_margin(None, 3), NOT_EVALUATED);
        assert!(StrengthParams {
            safety_factor: 0.0,
            ..rf.clone()
        }
        .validate()
        .is_err());
        assert!(rf.validate().is_ok());
    }

    #[test]
    fn interaction() {
        let params = StrengthParams::default();
        let design = DesignLoadCase {
            load_case: 1,
            utilization: 0.5,
            utilization_normal: -0.4,
            utilization_shear: 0.3,
        };
        let rf = ReserveFactors::of_design(&design, &params);
        let combined = 1.0 / (rf.sigma.powi(-2) + rf.tau.powi(-2)).sqrt();
        assert!((rf.combined - combined).abs() < FLOAT_EXACT);
        assert!((rf.sigma - 1.0 / 0.6).abs() < FLOAT_EXACT);
    }
}
