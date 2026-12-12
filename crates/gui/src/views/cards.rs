//! Input topic pages (stage 1: read only). Cards of the group, grouped by
//! card name; per card the original text and the DLFF sets as the core
//! reads them. Clicking the line number jumps into the raw text.

use crate::app::{MulabitApp, Nav};
use crate::deck::{umr_summary, Group};
use crate::i18n::tr;
use crate::trf;

/// Maximum number of DLFF sets shown per card.
const MAX_SETS_SHOWN: usize = 4;

/// Card names with at most this many cards are expanded by default.
const MAX_CARDS_EXPANDED: usize = 12;

/// Values of a DLFF set separated by spaces.
fn format_set(values: &[f64]) -> String {
    let mut text = String::new();
    for (i, value) in values.iter().enumerate() {
        if i > 0 {
            text.push(' ');
        }
        text.push_str(&format!("{value}"));
    }
    text
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui, group: Group) {
    ui.heading(tr(group.label()));
    ui.weak(tr("Etappe 1: nur Anzeige – bearbeitet wird im Rohtext. Satzaufteilung mit dem DLFF-Leser des Kerns."));
    if group == Group::Geometry {
        if let Some(umr) = umr_summary(&app.deck) {
            ui.label(trf!(
                "b/2 = {:.3} m   S = {:.3} m²   Λ = {:.2}   ({} Stützstellen)",
                "b/2 = {:.3} m   S = {:.3} m²   Λ = {:.2}   ({} points)",
                umr.half_span_m,
                umr.area_m2,
                umr.aspect_ratio,
                umr.point_count
            ));
        }
    }
    ui.separator();
    // card names in order of first occurrence
    let mut names: Vec<String> = Vec::new();
    for card in app.deck.cards.iter().filter(|c| c.group() == group) {
        if !names.contains(&card.name) {
            names.push(card.name.clone());
        }
    }
    if names.is_empty() {
        ui.label(tr("keine Karten dieser Gruppe"));
        return;
    }
    let mut jump = None;
    egui::ScrollArea::vertical()
        .auto_shrink([false, false])
        .show(ui, |ui| {
            for name in &names {
                let cards: Vec<_> = app.deck.cards_named(name).collect();
                egui::CollapsingHeader::new(format!("{name}  ({}×)", cards.len()))
                    .default_open(cards.len() <= MAX_CARDS_EXPANDED)
                    .show(ui, |ui| {
                        for card in cards {
                            ui.horizontal_top(|ui| {
                                if ui
                                    .link(trf!("Z. {:4}", "l. {:4}", card.line + 1))
                                    .on_hover_text(tr("im Rohtext zeigen"))
                                    .clicked()
                                {
                                    jump = Some(card.line);
                                }
                                ui.vertical(|ui| {
                                    ui.monospace(card.text.trim_end());
                                    for (k, set) in card.sets(MAX_SETS_SHOWN).iter().enumerate() {
                                        ui.weak(trf!(
                                            "Satz {}: [{}] {}",
                                            "set {}: [{}] {}",
                                            k + 1,
                                            set.len(),
                                            format_set(set)
                                        ));
                                    }
                                });
                            });
                            ui.add_space(4.0);
                        }
                    });
            }
        });
    if let Some(line) = jump {
        app.pending_jump_line = Some(line);
        app.persistent.nav = Nav::RawText;
    }
}
