//! Views (one file per navigation target).

pub mod aero_panels;
pub mod aerodynamics;
pub mod aircraft;
pub mod aircraft_legend;
pub mod airfoils;
pub mod canvas;
pub mod cap_profiles;
pub mod cards;
pub mod comparison;
pub mod conditions;
pub mod control_surface;
pub mod cross_section;
pub mod cross_sections;
pub mod definitions;
pub mod distributions;
pub mod drag_measurements;
pub mod edit_scope;
pub mod fuselage;
pub mod geometry_drag;
pub mod geometry_editor;
pub mod geometry_tables;
pub mod layup;
pub mod layup_editor;
pub mod library;
pub mod load_cases;
pub mod masses;
pub mod materials;
pub mod modes;
pub mod new_project;
pub mod optimizer;
pub mod overview;
pub mod parameters;
pub mod performance;
pub mod planform;
pub mod project_editor;
pub mod project_masses;
pub mod project_vn;
pub mod raw_text;
pub mod record_table;
pub mod section_loads;
pub mod section_values;
pub mod stall_plot;
pub mod status;
pub mod stick_plots;
pub mod stick_view;
pub mod vn;

use crate::i18n::tr;
use crate::trf;
use egui::Color32;
use mulabit_core::strength::{MarginKind, ReserveFactors, StrengthParams};

/// Number of hues in the categorical palette (more distinct hues are hard to
/// tell apart; further cases repeat the hues dashed).
const PALETTE_SIZE: usize = 8;

/// Categorical palette, light theme (8 hues as 0xRRGGBB, fixed order, tuned
/// for the background). From the 9th case on the colors repeat and the line
/// becomes dashed ([`case_dashed`]).
const LIGHT: [u32; PALETTE_SIZE] = [
    0x257de0, 0xf47230, 0x00b894, 0xf2a600, 0xee7fac, 0x008a17, 0x6a4ce2, 0xec4647,
];
/// Categorical palette, dark theme (same order as [`LIGHT`]).
const DARK: [u32; PALETTE_SIZE] = [
    0x338ced, 0xe76624, 0x00a888, 0xd28e05, 0xe24d8b, 0x0aac23, 0x9887ef, 0xeb6263,
];

/// Series color of load case / series `index` (0-based).
pub fn case_color(dark: bool, index: usize) -> Color32 {
    let rgb = if dark {
        DARK[index % PALETTE_SIZE]
    } else {
        LIGHT[index % PALETTE_SIZE]
    };
    Color32::from_rgb((rgb >> 16) as u8, (rgb >> 8) as u8, rgb as u8)
}

/// Dashed line for every second pass through the palette.
pub fn case_dashed(index: usize) -> bool {
    (index / PALETTE_SIZE) % 2 == 1
}

/// Status red for deviations (not from the series palette).
pub fn status_critical(dark: bool) -> Color32 {
    if dark {
        Color32::from_rgb(0xff, 0x6b, 0x6b)
    } else {
        Color32::from_rgb(0xc0, 0x1c, 0x1c)
    }
}

/// Status amber for warnings (not from the series palette).
pub fn status_warning(dark: bool) -> Color32 {
    if dark {
        Color32::from_rgb(0xf0, 0xb4, 0x29)
    } else {
        Color32::from_rgb(0xa0, 0x62, 0x00)
    }
}

/// Case label for legends.
pub fn case_label(case: &crate::compute::CaseView) -> String {
    format!("{:2}. {}", case.number, case.title)
}

/// Color of a numbered entity (material, laminate; number 1-based): fixed
/// order of the categorical palette. From number 9 on the hue repeats; the
/// entities are then distinguished by the fill ([`entity_tier`]) and always
/// additionally by the number in the tooltip/table.
pub fn entity_color(dark: bool, number: i64) -> Color32 {
    if number <= 0 {
        return if dark {
            Color32::from_gray(110)
        } else {
            Color32::from_gray(150)
        };
    }
    case_color(dark, (number - 1) as usize)
}

/// Fill tier: 0 = full (numbers 1-8), 1 = light (9-16), 2 = very light (17+).
pub fn entity_tier(number: i64) -> usize {
    if number <= 0 {
        0
    } else {
        (((number - 1) / PALETTE_SIZE as i64) as usize).min(2)
    }
}

/// Fill color of an entity (tier via opacity).
pub fn entity_fill(dark: bool, number: i64) -> Color32 {
    /// Fill opacity per entity tier (first, second, third round of the
    /// palette): later tiers are paler so repeated hues stay distinguishable.
    const TIER_OPACITY: [f32; 3] = [0.85, 0.45, 0.22];
    let opacity = TIER_OPACITY[entity_tier(number)];
    entity_color(dark, number).gamma_multiply(opacity)
}

/// Highlight (selection) -- neutral text color, not a series hue.
pub fn select_color(ui: &egui::Ui) -> Color32 {
    ui.visuals().strong_text_color()
}

/// Text of a value that is not evaluated (no allowables, degenerate
/// section): shown instead of a number, drawn grey.
pub const NOT_EVALUATED_TEXT: &str = "–";

/// Margin value (RF or MoS per `[strength] margin`) of a reserve factor as
/// text with three decimals; "∞" without load, [`NOT_EVALUATED_TEXT`] if
/// not evaluated (None).
pub fn margin_value_text(
    strength_params: &StrengthParams,
    reserve_factor: impl Into<Option<f64>>,
) -> String {
    let Some(reserve_factor) = reserve_factor.into() else {
        return NOT_EVALUATED_TEXT.to_string();
    };
    let margin = strength_params.margin_from_rf(reserve_factor);
    if margin.is_finite() {
        format!("{margin:.3}")
    } else {
        "∞".to_string()
    }
}

/// Margin text for a reserve factor, per the `[strength]` setting:
/// "RF = 1.335" or "MoS = 0.335" ("∞" without load, "–" not evaluated).
pub fn margin_text(
    strength_params: &StrengthParams,
    reserve_factor: impl Into<Option<f64>>,
) -> String {
    format!(
        "{} = {}",
        strength_params.margin.label(),
        margin_value_text(strength_params, reserve_factor)
    )
}

/// Combined margin with its normal / shear parts:
/// "RF = 1.335 (RF_σ = 1.402, RF_τ = 4.380)".
pub fn margins_text(strength_params: &StrengthParams, factors: &ReserveFactors) -> String {
    let kind = strength_params.margin;
    format!(
        "{} ({} = {}, {} = {})",
        margin_text(strength_params, factors.combined),
        kind.label_sigma(),
        margin_value_text(strength_params, factors.sigma),
        kind.label_tau(),
        margin_value_text(strength_params, factors.tau)
    )
}

/// Reserve factors (combined, σ, τ) of an evaluated station at its
/// governing point and load case; None if not evaluated (no allowables).
pub fn station_factors(
    sections: &[mulabit_core::section::SectionStation],
    margin: &mulabit_core::strength::StationMargin,
    strength_params: &StrengthParams,
) -> Option<ReserveFactors> {
    sections
        .get(margin.section_index)
        .and_then(|station| station.result.as_ref().ok())
        .and_then(|solution| {
            mulabit_core::strength::station_reserve_factors(&solution.stress, strength_params)
        })
}

/// [`margins_text`] of optional reserve factors ("–" if not evaluated).
pub fn optional_margins_text(
    strength_params: &StrengthParams,
    factors: Option<&ReserveFactors>,
) -> String {
    match factors {
        Some(factors) => margins_text(strength_params, factors),
        None => margin_text(strength_params, None),
    }
}

/// Reserve factor from which a margin counts as adequate [-]: below it
/// the margin colour is red. This is the strength criterion RF >= 1
/// (MoS >= 0); j is already contained in the RF.
pub const MARGIN_RF_ADEQUATE: f64 = 1.0;
/// Upper end of the yellow band of the margin colour scale [-]: adequate
/// but small margins 1.00 <= RF <= 1.25 are yellow, larger ones green.
/// Display choice (user decision); a larger value marks more designs as
/// "tight", a smaller one hides small margins in the green band.
pub const MARGIN_RF_TIGHT_MAX: f64 = 1.25;
/// RF range [-] shown by the margin colour bar: three equal bands red
/// (< 1.00), yellow (1.00 … 1.25), green (> 1.25). Display only.
pub const MARGIN_BAR_RF_RANGE: (f64, f64) = (0.75, 1.5);

/// Red anchor (sRGB 0..255) of the colour scales (ColorBrewer RdBu /
/// YlOrRd): RF <= 1 of the margin scale, positive / full-scale end of the
/// cross-section scales. Display choice, no physical meaning.
pub const SCALE_RED: [f64; 3] = [178.0, 24.0, 43.0];
/// Yellow anchor (sRGB 0..255) of the colour scales: tight band of the
/// margin scale and middle of the sequential scale.
pub const SCALE_YELLOW: [f64; 3] = [254.0, 196.0, 79.0];

/// Colour of a reserve factor in three bands: RF < 1.00 red (not
/// adequate), 1.00 … 1.25 yellow (tight), > 1.25 green; infinite
/// (unloaded) or not evaluated (None, no allowables) grey.
pub fn margin_color(reserve_factor: impl Into<Option<f64>>) -> Color32 {
    /// Green anchor (sRGB 0..255) for RF > [`MARGIN_RF_TIGHT_MAX`]; display
    /// choice, no physical meaning.
    const GREEN: [f64; 3] = [26.0, 152.0, 80.0];
    /// Unloaded (infinite RF) or not evaluated.
    const GREY: Color32 = Color32::from_rgb(160, 160, 160);
    let Some(reserve_factor) = reserve_factor.into().filter(|rf| rf.is_finite()) else {
        return GREY;
    };
    let c = if reserve_factor < MARGIN_RF_ADEQUATE {
        SCALE_RED
    } else if reserve_factor <= MARGIN_RF_TIGHT_MAX {
        SCALE_YELLOW
    } else {
        GREEN
    };
    Color32::from_rgb(c[0] as u8, c[1] as u8, c[2] as u8)
}

/// Tooltip explaining the configured margin.
pub fn margin_hover(strength_params: &StrengthParams) -> String {
    let kind = strength_params.margin;
    let (label, sigma, tau) = (kind.label(), kind.label_sigma(), kind.label_tau());
    let mos_note = if kind == MarginKind::Mos {
        tr("
MoS = RF − 1 (ebenso MoS_σ, MoS_τ).")
    } else {
        ""
    };
    trf!(
        "Alle Lasten sind sichere Lasten (limit loads); zulässige Spannungen (SCHI) sind Bemessungswerte ohne Sicherheitsfaktor.\n\
         RF_σ = σ_zul / (j·σ), RF_τ = τ_zul / (j·τ), RF = 1 / √(RF_σ⁻² + RF_τ⁻²) (quadratische Interaktion wie im Original).{mos_note}\n\
         Sicherheitsfaktor j = {} ([strength] in der Parameterdatei); ausreichend für {label} ≥ {}. \
         {sigma} / {tau}: Anteile am maßgebenden Punkt und Lastfall.",
        "All loads are limit loads; allowable stresses (SCHI) are design values without safety factor.\n\
         RF_σ = σ_allow / (j·σ), RF_τ = τ_allow / (j·τ), RF = 1 / √(RF_σ⁻² + RF_τ⁻²) (quadratic interaction as in the original).{mos_note}\n\
         Safety factor j = {} ([strength] in the parameter file); sufficient for {label} ≥ {}. \
         {sigma} / {tau}: contributions at the governing point and load case.",
        strength_params.safety_factor,
        kind.threshold()
    )
}

/// Fonts of the GUI: those of egui, with the monospace font as the last
/// choice of the normal text too (arrows, superscript minus).
pub fn fonts() -> egui::FontDefinitions {
    use egui::FontFamily::{Monospace, Proportional};
    let mut fonts = egui::FontDefinitions::default();
    let monospace = fonts.families.get(&Monospace).cloned().unwrap_or_default();
    let proportional = fonts.families.entry(Proportional).or_default();
    for name in monospace {
        if !proportional.contains(&name) {
            proportional.push(name);
        }
    }
    fonts
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn margin_text_rf_or_mos() {
        use mulabit_core::strength::{MarginKind, StrengthParams};
        let rf = StrengthParams::default();
        assert_eq!(margin_text(&rf, 4.0 / 3.0), "RF = 1.333");
        assert_eq!(margin_text(&rf, f64::INFINITY), "RF = ∞");
        let mos = StrengthParams {
            margin: MarginKind::Mos,
            ..rf
        };
        assert_eq!(margin_text(&mos, 4.0 / 3.0), "MoS = 0.333");
        // three bands: red < 1.00, yellow 1.00 … 1.25, green > 1.25
        assert_eq!(margin_color(0.5), margin_color(0.999));
        assert_ne!(margin_color(0.999), margin_color(1.0));
        assert_eq!(margin_color(1.0), margin_color(1.25));
        assert_ne!(margin_color(1.25), margin_color(1.251));
        assert_eq!(margin_color(1.251), margin_color(9.0));
    }

    #[test]
    fn entity_colors_stable() {
        for dark in [false, true] {
            assert_eq!(entity_color(dark, 1), case_color(dark, 0));
            assert_eq!(entity_color(dark, 9), entity_color(dark, 1));
            assert_ne!(entity_color(dark, 2), entity_color(dark, 1));
            assert_ne!(entity_fill(dark, 9), entity_fill(dark, 1));
        }
        assert_eq!(entity_tier(8), 0);
        assert_eq!(entity_tier(9), 1);
        assert_eq!(entity_tier(30), 2);
        assert_eq!(entity_tier(0), 0);
    }
}
