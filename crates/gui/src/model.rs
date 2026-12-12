//! Input data for the drawing views, rebuilt from the raw text on every
//! re-parse (independent of the computation): planform from UMR,
//! cross-section cards ([`mulabit_core::input::structure`]), alpha polygons,
//! LADA/BALL ([`mulabit_core::input::aero_input`]).

use crate::deck::Deck;
use crate::i18n::tr;
use crate::plausi::{Diagnostic, Severity};
use crate::trf;
use mulabit_core::consts::CM_PER_M;
use mulabit_core::input::aero_input::{
    self, AlphaDistribution, BallCard, ControlSurface, LadaCard,
};
use mulabit_core::input::structure::{self, LivtTable, Structure, XOffset};
pub use mulabit_core::section::station_input::Planform as CorePlanform;
use mulabit_core::tolerance::DERIVED_POSITION_M;

/// Planform from the last UMR card. Chord and leading edge come from the
/// same function as in the cross-section part of the core
/// ([`CorePlanform::chord_at`]: pairwise interpolation over UMR sets 1/2
/// plus the elliptic tip correction), so planform and cross-section views
/// show the same x_LE(y), T(y).
#[derive(Clone, Debug, Default)]
pub struct Planform {
    pub core: CorePlanform,
    /// half span b/2 [m]
    pub half_span_m: f64,
}

/// Number of intervals used to draw the tip ellipse [-] (drawing
/// smoothness only; the computation uses its own stations).
const ELLIPSE_STEPS: usize = 16;

impl Planform {
    pub fn from_core(core: CorePlanform) -> Planform {
        let half_span_m = core.half_span_m;
        Planform { core, half_span_m }
    }

    pub fn from_deck(deck: &Deck) -> Option<Planform> {
        let umr = deck.cards_named("UMR").last()?;
        let sets = umr.sets(2);
        let core =
            CorePlanform::from_umr(sets.first()?, sets.get(1).map_or(&[][..], |set| &set[..]));
        if core.chord_pairs.len() < 2 {
            return None;
        }
        Some(Planform::from_core(core))
    }

    /// Chord c(y) [m]
    pub fn chord_m(&self, y: f64) -> f64 {
        self.core.chord_at(y).0
    }

    /// Leading edge x_LE(y) [m] (0 without UMR set 2)
    pub fn leading_edge_x_m(&self, y: f64) -> f64 {
        self.core.chord_at(y).1
    }

    /// Trailing edge x_TE(y) = x_LE(y) + c(y) [m]
    pub fn trailing_edge_x_m(&self, y: f64) -> f64 {
        let (chord_m, leading_edge_x_m) = self.core.chord_at(y);
        leading_edge_x_m + chord_m
    }

    /// Knots (y) of both tables and of the tip ellipse, sorted, unique.
    pub fn knots(&self) -> Vec<f64> {
        let pair_ys = |words: &[f64]| words.chunks_exact(2).map(|p| p[0]).collect::<Vec<f64>>();
        let mut ys = pair_ys(&self.core.chord_pairs);
        ys.extend(pair_ys(&self.core.leading_edge_pairs));
        if self.core.ellipse_length_m > 0.0 {
            let ellipse_start_y = self.core.half_span_m - self.core.ellipse_length_m;
            ys.extend((1..ELLIPSE_STEPS).map(|i| {
                let u = i as f64 / ELLIPSE_STEPS as f64;
                ellipse_start_y + self.core.ellipse_length_m * (1.0 - (1.0 - u) * (1.0 - u))
            }));
        }
        ys.retain(|&y| y >= 0.0 && y <= self.half_span_m);
        ys.sort_by(f64::total_cmp);
        ys.dedup();
        ys
    }

    /// Knots within [y_from, y_to] including both limits.
    pub fn knots_in(&self, y_from: f64, y_to: f64) -> Vec<f64> {
        let mut ys = vec![y_from];
        ys.extend(self.knots().into_iter().filter(|&y| y > y_from && y < y_to));
        ys.push(y_to);
        ys
    }

    /// Profile x [cm from the leading edge, in flight direction] ->
    /// planform x [m]. (The core's x factor F only scales into the section
    /// plane perpendicular to the reference axis; the planform uses the
    /// unscaled position.)
    pub fn planform_x_m(&self, y: f64, x_cm: f64) -> f64 {
        self.leading_edge_x_m(y) + x_cm / CM_PER_M
    }
}

/// LIVT table that, by its card comment, describes the trailing edge of the
/// wing shell (the box), e.g. a LIVT card commented "Fluegelschale-Hinterkante".
/// Comment convention only: the cross-section part of the program does not
/// use it.
pub fn shell_trailing_edge_livt(structure: &Structure) -> Option<&LivtTable> {
    structure.final_state.livt_tables.iter().find(|table| {
        let comment = table.comment.to_lowercase();
        comment.contains("schale") && comment.contains("hinterkante")
    })
}

/// Trailing edge of the shell [cm from the leading edge] at y: the LIVT
/// shell trailing edge within the y range of its table, otherwise the
/// profile trailing edge (100 T). Second value: taken from the LIVT table.
pub fn shell_trailing_edge_cm(
    planform: &Planform,
    trailing_edge_livt: Option<&LivtTable>,
    y: f64,
) -> (f64, bool) {
    if let Some(table) = trailing_edge_livt {
        if let Some((y_min, y_max)) = table.y_range() {
            if y >= y_min - DERIVED_POSITION_M && y <= y_max + DERIVED_POSITION_M {
                return (table.value_at(y), true);
            }
        }
    }
    (CM_PER_M * planform.chord_m(y), false)
}

/// Position of one web at one STRT station.
#[derive(Clone, Debug, PartialEq)]
pub struct WebCheck {
    /// station (STRT value) [m]
    pub y_m: f64,
    pub web_number: usize,
    /// "oben"/"unten" (shown in the GUI)
    pub side: &'static str,
    /// LIVT table number of the position (None = fixed cm value)
    pub livt_table: Option<usize>,
    pub x_cm: f64,
    /// shell trailing edge [cm]
    pub trailing_edge_cm: f64,
    /// shell trailing edge taken from the LIVT table
    pub trailing_edge_from_livt: bool,
    /// 0-based line of the STEG card
    pub line: usize,
}

impl WebCheck {
    /// Web lies between the leading edge and the shell trailing edge.
    pub fn is_inside(&self) -> bool {
        self.x_cm > 0.0 && self.x_cm < self.trailing_edge_cm
    }
}

/// All web positions at all STRT stations (card state of the respective
/// STRT card), x = rel * T + abs as in the contour walk.
pub fn web_checks(model: &InputModel) -> Vec<WebCheck> {
    let Some(planform) = &model.planform else {
        return Vec::new();
    };
    let structure = &model.structure;
    let trailing_edge_livt = shell_trailing_edge_livt(structure);
    let mut out = Vec::new();
    for station in structure.stations() {
        let (card_index, y) = (station.card, station.y_m);
        let state = &structure.strt_cards[card_index].state;
        let chord_m = planform.chord_m(y);
        let (trailing_edge_cm, from_livt) = shell_trailing_edge_cm(planform, trailing_edge_livt, y);
        for web in state.active_webs() {
            for (side, position) in [(tr("oben"), &web.upper), (tr("unten"), &web.lower)] {
                let livt_table = match position.offset {
                    XOffset::Livt { table, .. } => Some(table),
                    XOffset::Cm(_) => None,
                };
                out.push(WebCheck {
                    y_m: y,
                    web_number: web.number,
                    side,
                    livt_table,
                    x_cm: state.x_cm(position, y, chord_m),
                    trailing_edge_cm,
                    trailing_edge_from_livt: from_livt,
                    line: web.line,
                });
            }
        }
    }
    out
}

/// Diagnostics: webs outside leading edge .. shell trailing edge.
pub fn web_diagnostics(model: &InputModel) -> Vec<Diagnostic> {
    let trailing_edge_table = shell_trailing_edge_livt(&model.structure).map(|table| table.number);
    web_checks(model)
        .into_iter()
        .filter(|check| !check.is_inside())
        .map(|check| {
            let position = check
                .livt_table
                .map_or(tr("feste Lage").to_string(), |n| format!("LIVT {n}"));
            let limit = match (check.trailing_edge_from_livt, trailing_edge_table) {
                (true, Some(n)) => trf!(
                    "Schalen-Hinterkante LIVT {n} = {:.2} cm",
                    "shell trailing edge LIVT {n} = {:.2} cm",
                    check.trailing_edge_cm
                ),
                _ => trf!(
                    "Profilhinterkante {:.2} cm",
                    "profile trailing edge {:.2} cm",
                    check.trailing_edge_cm
                ),
            };
            Diagnostic {
                severity: Severity::Warning,
                line: Some(check.line),
                message: trf!(
                    "STEG {} ({}, {position}) bei y = {:.3} m: x = {:.2} cm liegt nicht zwischen Vorderkante und {limit}",
                    "STEG {} ({}, {position}) at y = {:.3} m: x = {:.2} cm is not between the leading edge and the {limit}",
                    check.web_number, check.side, check.y_m, check.x_cm
                ),
            }
        })
        .collect()
}

/// Everything the input pages draw.
#[derive(Clone, Debug, Default)]
pub struct InputModel {
    pub planform: Option<Planform>,
    pub structure: Structure,
    pub alpha_distributions: Vec<AlphaDistribution>,
    pub control_surfaces: Vec<ControlSurface>,
    pub lada_cards: Vec<LadaCard>,
    pub ball_cards: Vec<BallCard>,
}

impl InputModel {
    pub fn build(deck: &Deck) -> InputModel {
        let planform = Planform::from_deck(deck);
        let half_span_m = planform.as_ref().map_or(1.0, |p| p.half_span_m);
        let (structure, _) = structure::read(deck);
        let alpha_distributions = aero_input::alpha_distributions(deck, half_span_m);
        let control_surfaces = aero_input::control_surfaces(&alpha_distributions);
        InputModel {
            planform,
            structure,
            alpha_distributions,
            control_surfaces,
            lada_cards: aero_input::lada_cards(deck),
            ball_cards: aero_input::ball_cards(deck),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mulabit_core::tolerance::FLOAT_EXACT;

    #[test]
    fn planform_from_deck() {
        let deck = Deck::parse("UMR X               0 2 1 2 5 1  F\n0 0 5 0.5\nMLTH 3\n");
        let planform = Planform::from_deck(&deck).unwrap();
        assert_eq!(planform.half_span_m, 5.0);
        assert_eq!(planform.chord_m(0.5), 2.0);
        assert!((planform.chord_m(3.0) - 1.5).abs() < FLOAT_EXACT);
        assert!((planform.trailing_edge_x_m(5.0) - 1.5).abs() < FLOAT_EXACT);
        assert_eq!(planform.knots_in(0.5, 4.0), vec![0.5, 1.0, 4.0]);
        assert!((planform.planform_x_m(0.0, 50.0) - 0.5).abs() < FLOAT_EXACT);
    }
}
