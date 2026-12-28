//! Run parameters (model/numerics) -- display only for now. Loaded from a
//! TOML file via the menu "Referenz -> Parameter laden".

use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    ui.heading(tr("Parameter"));
    let params = app.deck_params();
    let model = &params.model;
    ui.label(trf!(
        "Luftdichte ρ = {:.5} kg/m³ ({})   g = {} m/s²",
        "Air density ρ = {:.5} kg/m³ ({})   g = {} m/s²",
        model.air_density_kg_per_m3(),
        match model.air_density_override_kg_per_m3 {
            Some(_) => tr("fest vorgegeben").to_string(),
            None => format!("ISA, h = {} m", model.altitude_m),
        },
        model.gravity_m_per_s2
    ));
    let strength = &params.strength;
    ui.label(trf!(
        "Festigkeit: Sicherheitsfaktor j = {} auf die sicheren Lasten, Anzeige {} ({})",
        "Strength: safety factor j = {} on the limit loads, shown as {} ({})",
        strength.safety_factor,
        strength.margin.label(),
        strength.margin.formula()
    ))
    .on_hover_text(super::margin_hover(strength));
    if app.project_of_deck().is_some() {
        ui.label(tr(
            "Festigkeitseinstellungen aus der Projektdatei, wie auf allen Projektseiten",
        ));
    }
    ui.weak(tr(
        "Einheiten und Herkunft: docs/PARAMETERS.md. Ändern über eine TOML-Datei.",
    ));
    ui.separator();
    let mut text = params.to_toml();
    egui::ScrollArea::vertical()
        .auto_shrink([false, false])
        .show(ui, |ui| {
            ui.add(
                egui::TextEdit::multiline(&mut text)
                    .code_editor()
                    .interactive(false)
                    .desired_width(f32::INFINITY),
            );
        });
}
