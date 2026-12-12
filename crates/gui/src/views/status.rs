//! Status bar: file, modified flag, computation status, diagnostics, units.

use crate::app::{CalcStatus, MulabitApp, Nav};
use crate::i18n::{tr, Lang};
use crate::plausi::Severity;
use crate::trf;
use crate::units::UnitSystem;

/// Maximum height of the diagnostics list popup [px].
const DIAGNOSTICS_LIST_MAX_HEIGHT_PX: f32 = 320.0;

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let dark = ui.visuals().dark_mode;
    // right-aligned switches first, so that a long message is truncated
    // instead of running under them
    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
        for lang in Lang::ALL.iter().rev() {
            ui.selectable_value(&mut app.persistent.lang, *lang, lang.label())
                .on_hover_text(lang.native_name());
        }
        ui.label(tr("Sprache:"));
        ui.separator();
        ui.selectable_value(&mut app.persistent.units, UnitSystem::Si, "SI");
        ui.selectable_value(
            &mut app.persistent.units,
            UnitSystem::Original,
            tr("Original"),
        );
        ui.label(tr("Einheiten:"));
        ui.separator();
        ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
            left_part(app, ui, dark);
        });
    });
}

/// File, computation status, diagnostics, message.
fn left_part(app: &mut MulabitApp, ui: &mut egui::Ui, dark: bool) {
    let name = app
        .document
        .path
        .as_ref()
        .and_then(|p| p.file_name())
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_else(|| tr("(unbenannt)").into());
    ui.label(format!("{name} [{}]", app.document.encoding.label()));
    if app.document.dirty {
        ui.colored_label(super::status_warning(dark), tr("● geändert"));
    }
    if app.project_dirty() {
        ui.colored_label(
            super::status_warning(dark),
            tr("Projekt geändert (Datei > Projekt speichern)"),
        );
    }
    ui.separator();
    match &app.calc_status {
        CalcStatus::Idle => {
            ui.weak(tr("bereit"));
        }
        CalcStatus::Running => {
            ui.spinner();
            ui.label(tr("rechnet…"));
        }
        CalcStatus::Ok {
            case_count,
            elapsed_ms,
        } => {
            let fuselage_cases = app.fuselage_cases.len();
            if fuselage_cases == 0 {
                ui.label(trf!(
                    "ok – {case_count} Lastfälle, {elapsed_ms:.0} ms",
                    "ok – {case_count} load cases, {elapsed_ms:.0} ms"
                ));
            } else if *case_count == 0 {
                ui.label(trf!(
                    "ok – {fuselage_cases} Rumpf-Lastfälle (RULA), {elapsed_ms:.0} ms",
                    "ok – {fuselage_cases} fuselage load cases (RULA), {elapsed_ms:.0} ms"
                ));
            } else {
                ui.label(trf!(
                    "ok – {case_count} Lastfälle + {fuselage_cases} Rumpf-Lastfälle, {elapsed_ms:.0} ms",
                    "ok – {case_count} load cases + {fuselage_cases} fuselage load cases, {elapsed_ms:.0} ms"
                ));
            }
        }
        CalcStatus::Error(e) => {
            ui.colored_label(
                super::status_critical(dark),
                trf!("Fehler: {e}", "Error: {e}"),
            );
        }
    }
    ui.separator();
    // deck diagnostics and the project's consistency check
    let all = app.all_diagnostics();
    let error_count = all.iter().filter(|d| d.severity == Severity::Error).count();
    let warning_count = all
        .iter()
        .filter(|d| d.severity == Severity::Warning)
        .count();
    let info_count = all.len() - error_count - warning_count;
    let text = trf!(
        "Diagnosen: {error_count} Fehler, {warning_count} Warnungen, {info_count} Hinweise",
        "Diagnostics: {error_count} errors, {warning_count} warnings, {info_count} infos"
    );
    let color = match app.worst_severity() {
        Some(Severity::Error) => super::status_critical(dark),
        Some(Severity::Warning) => super::status_warning(dark),
        _ => ui.visuals().text_color(),
    };
    let response = ui.menu_button(egui::RichText::new(text).color(color), |ui| {
        diagnostics_list(app, ui);
    });
    response
        .response
        .on_hover_text(tr("Klick: Liste, Eintrag anklicken → Zeile im Rohtext"));
    if let Some((message, is_error)) = &app.message {
        ui.separator();
        let text = if *is_error {
            egui::RichText::new(message).color(super::status_critical(dark))
        } else {
            egui::RichText::new(message).weak()
        };
        ui.add(egui::Label::new(text).truncate());
    }
}

/// Clickable diagnostics list (also used in the overview).
pub fn diagnostics_list(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let dark = ui.visuals().dark_mode;
    let all = app.all_diagnostics();
    if all.is_empty() {
        ui.label(tr("keine Auffälligkeiten"));
        return;
    }
    egui::ScrollArea::vertical()
        .max_height(DIAGNOSTICS_LIST_MAX_HEIGHT_PX)
        .show(ui, |ui| {
            for diagnostic in all {
                let (tag, color) = match diagnostic.severity {
                    Severity::Error => (tr("Fehler"), super::status_critical(dark)),
                    Severity::Warning => (tr("Warnung"), super::status_warning(dark)),
                    Severity::Info => (tr("Hinweis"), ui.visuals().weak_text_color()),
                };
                let line = diagnostic
                    .line
                    .map(|l| trf!("Z. {}: ", "l. {}: ", l + 1))
                    .unwrap_or_default();
                let text = egui::RichText::new(format!("{tag:8} {line}{}", diagnostic.message))
                    .color(color)
                    .monospace();
                let response = ui.add(egui::Button::new(text).frame(false));
                if response.clicked() {
                    if let Some(line) = diagnostic.line {
                        app.pending_jump_line = Some(line);
                        app.persistent.nav = Nav::RawText;
                        ui.close();
                    }
                }
            }
        });
}
