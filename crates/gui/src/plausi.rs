//! Lightweight plausibility checks (cheap checks only, see GUI_CONCEPT.md):
//! mandatory cards, card order, monotonic y values in polygons, positive
//! chords/masses, stations within the half span b/2, `C<card>` read as a
//! continuation line.
//!
//! TODO(API): diagnostics with a line reference should come from the core
//! (API_WISHLIST.md, W3); until then they are derived here from
//! [`crate::deck`].

use crate::deck::{umr_summary, Card, Deck, LineKind, KNOWN_CARDS};
use crate::i18n::tr;
use crate::trf;
use mulabit_core::tolerance::{DERIVED_POSITION_M, SAME_POSITION_M};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Severity {
    Info,
    Warning,
    Error,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Diagnostic {
    pub severity: Severity,
    /// 0-based line in the raw text
    pub line: Option<usize>,
    pub message: String,
}

fn diagnostic(severity: Severity, line: Option<usize>, message: impl Into<String>) -> Diagnostic {
    Diagnostic {
        severity,
        line,
        message: message.into(),
    }
}

/// Checks that the y values of a (y, f) pair set do not decrease and (with
/// `half_span_m`) lie within 0..b/2.
fn check_pairs_y(
    out: &mut Vec<Diagnostic>,
    card: &Card,
    set: &[f64],
    what: &str,
    half_span_m: Option<f64>,
) {
    let ys: Vec<f64> = set.chunks_exact(2).map(|pair| pair[0]).collect();
    if let Some(i) = ys.windows(2).position(|w| w[1] < w[0]) {
        out.push(diagnostic(
            Severity::Error,
            Some(card.line),
            trf!(
                "{} {what}: y nicht monoton ({} nach {})",
                "{} {what}: y not monotonic ({} after {})",
                card.name,
                ys[i + 1],
                ys[i]
            ),
        ));
    }
    if let Some(half_span_m) = half_span_m {
        if let Some(y) = ys
            .iter()
            .find(|&&y| y < -SAME_POSITION_M || y > half_span_m + DERIVED_POSITION_M)
        {
            out.push(diagnostic(
                Severity::Warning,
                Some(card.line),
                trf!(
                    "{} {what}: y = {y} außerhalb 0…b/2 = {half_span_m}",
                    "{} {what}: y = {y} outside 0…b/2 = {half_span_m}",
                    card.name
                ),
            ));
        }
    }
}

/// Runs all checks; result sorted by severity (worst first), then line.
pub fn check(deck: &Deck) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    let half_span_m = umr_summary(deck).map(|umr| umr.half_span_m);

    // --- mandatory cards --------------------------------------------------
    // A fuselage-only deck (RULA/RUMP, no planform) needs no aero cards.
    let fuselage_only = deck.first_card("RULA").is_some()
        && deck.first_card("UMR").is_none()
        && deck.first_card("UMRA").is_none();
    for name in ["UMR", "MLTH", "LADA", "LAST"] {
        if !fuselage_only && deck.first_card(name).is_none() {
            out.push(diagnostic(
                Severity::Error,
                None,
                trf!("Pflichtkarte {name} fehlt", "mandatory card {name} missing"),
            ));
        }
    }

    // --- card order -------------------------------------------------------
    let position = |name: &str| deck.cards.iter().position(|card| card.name == name);
    let order = |first: &str, later: &str, out: &mut Vec<Diagnostic>| {
        // does the first `later` card stand before the first `first` card?
        if let (Some(first_pos), Some(later_pos)) = (position(first), position(later)) {
            if later_pos < first_pos {
                let card = &deck.cards[later_pos];
                out.push(diagnostic(
                    Severity::Warning,
                    Some(card.line),
                    trf!(
                        "{later} steht vor der ersten {first}-Karte",
                        "{later} precedes the first {first} card"
                    ),
                ));
            }
        }
    };
    for later in ["ALS", "ALA", "MLTH", "LADA", "LAST"] {
        order("UMR", later, &mut out);
    }
    order("MLTH", "LADA", &mut out);
    order("MLTH", "LAST", &mut out);
    order("LADA", "LAST", &mut out);
    order("LAKO", "LFS", &mut out);
    // last MLTH: decks with several UMR/UMRA blocks (one MLTH each) are fine
    if let (Some(mlth_pos), Some(last_alpha_pos)) = (
        deck.cards.iter().rposition(|card| card.name == "MLTH"),
        deck.cards
            .iter()
            .rposition(|card| card.name == "ALS" || card.name == "ALA"),
    ) {
        if last_alpha_pos > mlth_pos {
            out.push(diagnostic(
                Severity::Warning,
                Some(deck.cards[last_alpha_pos].line),
                tr("α-Verteilung nach MLTH (wird von MLTH nicht mehr erfasst)"),
            ));
        }
    }

    // --- line level ---------------------------------------------------------
    for (i, kind) in deck.line_kinds.iter().enumerate() {
        if *kind == LineKind::CommentAsData {
            out.push(diagnostic(
                Severity::Warning,
                Some(i),
                tr("C-Zeile hinter 'F'-Fortsetzung wird als Daten gelesen, nicht als Kommentar"),
            ));
        }
    }
    for card in &deck.cards {
        if !card.is_known() {
            out.push(diagnostic(
                Severity::Info,
                Some(card.line),
                trf!(
                    "unbekannte Karte '{}' (wird ignoriert)",
                    "unknown card '{}' (ignored)",
                    card.name
                ),
            ));
        }
    }

    // --- card contents ------------------------------------------------------
    for card in &deck.cards {
        match card.name.as_str() {
            "UMR" => {
                let sets = card.sets(2);
                if let Some(chord_set) = sets.first() {
                    if chord_set.len() < 4 {
                        out.push(diagnostic(
                            Severity::Error,
                            Some(card.line),
                            tr("UMR: weniger als 2 (y, Tiefe)-Paare"),
                        ));
                    }
                    check_pairs_y(&mut out, card, chord_set, tr("Tiefe"), None);
                    if let Some(chord) = chord_set
                        .chunks_exact(2)
                        .map(|pair| pair[1])
                        .find(|&chord| chord <= 0.0)
                    {
                        out.push(diagnostic(
                            Severity::Error,
                            Some(card.line),
                            trf!("UMR: Tiefe {chord} <= 0", "UMR: chord {chord} <= 0"),
                        ));
                    }
                }
                if let Some(leading_edge_set) = sets.get(1) {
                    check_pairs_y(
                        &mut out,
                        card,
                        leading_edge_set,
                        tr("Vorderkante"),
                        half_span_m,
                    );
                }
            }
            "ALS" | "ALA" => {
                let sets = card.sets(1);
                if let Some(alpha_set) = sets.first() {
                    let even_len = alpha_set.len() / 2 * 2;
                    check_pairs_y(
                        &mut out,
                        card,
                        &alpha_set[..even_len],
                        tr("α-Polygon"),
                        half_span_m,
                    );
                }
            }
            "LADA" => {
                let sets = card.sets(2);
                if let Some(mass_set) = sets.first() {
                    let (total_mass, non_lifting_mass) = (
                        mass_set.first().copied().unwrap_or(0.0),
                        mass_set.get(1).copied().unwrap_or(0.0),
                    );
                    if total_mass <= 0.0 {
                        out.push(diagnostic(
                            Severity::Error,
                            Some(card.line),
                            trf!(
                                "LADA: Gesamtmasse {total_mass} <= 0",
                                "LADA: total mass {total_mass} <= 0"
                            ),
                        ));
                    }
                    if non_lifting_mass > total_mass {
                        out.push(diagnostic(
                            Severity::Warning,
                            Some(card.line),
                            trf!(
                                "LADA: nichttragende Masse {non_lifting_mass} nicht in 0…{total_mass}",
                                "LADA: non-lifting mass {non_lifting_mass} not in 0…{total_mass}"
                            ),
                        ));
                    } else if non_lifting_mass < 0.0 {
                        // generated ground cases: wing lift smaller than the
                        // inertia of the wing (docs/PROJECT.md "Wing landing
                        // cases"), intended
                        out.push(diagnostic(
                            Severity::Info,
                            Some(card.line),
                            trf!(
                                "LADA: nichttragende Masse {non_lifting_mass} < 0 – Bodenfall (Flügelauftrieb kleiner als die Massenkraft des Flügels)",
                                "LADA: non-lifting mass {non_lifting_mass} < 0 – ground case (wing lift below the wing inertia)"
                            ),
                        ));
                    }
                    if mass_set.len() > 2 {
                        check_pairs_y(
                            &mut out,
                            card,
                            &mass_set[2..mass_set.len() / 2 * 2],
                            tr("Stationen"),
                            half_span_m,
                        );
                        if let Some(step) = mass_set[2..]
                            .chunks_exact(2)
                            .map(|pair| pair[1])
                            .find(|&step| step <= 0.0)
                        {
                            out.push(diagnostic(
                                Severity::Error,
                                Some(card.line),
                                trf!(
                                    "LADA: Stationsschritt {step} <= 0",
                                    "LADA: station step {step} <= 0"
                                ),
                            ));
                        }
                    }
                }
                if let Some(cg_set) = sets.get(1) {
                    check_pairs_y(&mut out, card, cg_set, tr("SMP-Linie"), half_span_m);
                }
            }
            "BALL" => {
                let sets = card.sets(1);
                if let Some(ballast_set) = sets.first() {
                    check_pairs_y(
                        &mut out,
                        card,
                        ballast_set,
                        tr("Massenbelegung"),
                        half_span_m,
                    );
                    if let Some(mass_per_length) = ballast_set
                        .chunks_exact(2)
                        .map(|pair| pair[1])
                        .find(|&mass_per_length| mass_per_length < 0.0)
                    {
                        out.push(diagnostic(
                            Severity::Warning,
                            Some(card.line),
                            trf!(
                                "BALL: negative Massenbelegung {mass_per_length}",
                                "BALL: negative mass per length {mass_per_length}"
                            ),
                        ));
                    }
                }
            }
            "LAST" => {
                let sets = card.sets(1);
                let load_set = sets.first().map(Vec::as_slice).unwrap_or(&[]);
                if load_set.len() < 2 {
                    out.push(diagnostic(
                        Severity::Error,
                        Some(card.line),
                        tr("LAST: n und V fehlen"),
                    ));
                } else if load_set[1] <= 0.0 {
                    out.push(diagnostic(
                        Severity::Error,
                        Some(card.line),
                        trf!("LAST: V = {} <= 0", "LAST: V = {} <= 0", load_set[1]),
                    ));
                }
            }
            _ => {}
        }
    }
    debug_assert!(KNOWN_CARDS.contains(&"UMR"));
    out.sort_by(|a, b| b.severity.cmp(&a.severity).then(a.line.cmp(&b.line)));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn diagnostics_of(text: &str) -> Vec<Diagnostic> {
        check(&Deck::parse(text))
    }

    /// Minimal deck without any plausibility finding (baseline of the tests).
    const CLEAN_DECK: &str = "UMR X               0 2 6.5 1  F\n0 0 6.5 0.2  -0.02\nALS 0 0 6.5 1 \nMLTH 3.0\nLADA 500 300 F\n0 0.5 6 0.5  F\n0 0.3 6.5 0.3\nLAST 01 TEST                  3.5 200 1\nENDE\n";

    #[test]
    fn clean_deck_no_errors() {
        let diagnostics = diagnostics_of(CLEAN_DECK);
        assert!(
            diagnostics.iter().all(|x| x.severity < Severity::Warning),
            "{diagnostics:?}"
        );
    }

    #[test]
    fn two_blocks_no_als_warning() {
        let second_block = CLEAN_DECK.replace("ENDE\n", "").replace("UMR X", "UMRA X");
        let text = format!("{}{second_block}ENDE\n", CLEAN_DECK.replace("ENDE\n", ""));
        let diagnostics = diagnostics_of(&text);
        assert!(
            !diagnostics.iter().any(|x| x.message.contains("nach MLTH")),
            "{diagnostics:?}"
        );
        let diagnostics = diagnostics_of(&CLEAN_DECK.replace("ENDE\n", "ALS 0 0 6.5 1 \nENDE\n"));
        assert!(
            diagnostics.iter().any(|x| x.message.contains("nach MLTH")),
            "{diagnostics:?}"
        );
    }

    #[test]
    fn fuselage_deck_needs_no_aero_cards() {
        let text = "SCHA 1 1 0.5\nSTEG 0\nEINT 1 1 1 -50 0  2 1 2 50 0\nRULA T                                   100 0 0 5.0  F\n3.0 0.3 5.0 0.1  F\n3.5 4.0  N\nRUMP  3.5 0 0.3 0.3 0.3 0.3\nENDE\n";
        let diagnostics = diagnostics_of(text);
        assert!(
            !diagnostics
                .iter()
                .any(|x| x.message.contains("Pflichtkarte")),
            "{diagnostics:?}"
        );
    }

    #[test]
    fn missing_cards() {
        let diagnostics = diagnostics_of("UMR X               0 2 6.5 1\n");
        assert!(diagnostics.iter().any(|x| x.message.contains("MLTH fehlt")));
        assert!(diagnostics.iter().any(|x| x.message.contains("LAST fehlt")));
    }

    #[test]
    fn order_and_monotonic() {
        let text = "MLTH 3\nUMR X               0 2 6.5 1 3 1\nLADA 500 600\nLAST 01 T                     3.5 -1 1\n";
        let diagnostics = diagnostics_of(text);
        assert!(diagnostics
            .iter()
            .any(|x| x.message.contains("MLTH steht vor") && x.line == Some(0)));
        assert!(diagnostics
            .iter()
            .any(|x| x.message.contains("nicht monoton") && x.line == Some(1)));
        assert!(diagnostics
            .iter()
            .any(|x| x.message.contains("nichttragende Masse")));
        assert!(diagnostics.iter().any(|x| x.message.contains("V = -1")));
    }

    #[test]
    fn station_outside_span_and_c_card() {
        let text = CLEAN_DECK.replace("0 0.5 6 0.5  F", "0 0.5 8 0.5  F\nCLADA 1 2");
        let diagnostics = diagnostics_of(&text);
        assert!(
            diagnostics.iter().any(|x| x.message.contains("außerhalb")),
            "{diagnostics:?}"
        );
        assert!(diagnostics
            .iter()
            .any(|x| x.message.contains("als Daten gelesen") && x.line == Some(6)));
    }
}

#[cfg(all(test, proprietary_tests))]
#[path = "proprietary_tests/plausi.rs"]
mod proprietary_tests;

#[cfg(test)]
mod point_load_card_tests {
    use super::*;

    /// The point-load extension cards `PKTL` and `RUPL` are known cards
    /// (no "unknown card" warning in the plausibility check).
    #[test]
    fn pktl_is_known() {
        assert!(KNOWN_CARDS.contains(&"PKTL"));
        assert!(KNOWN_CARDS.contains(&"RUPL"));
    }
}
