//! Overview: file, characteristic values, short load case table,
//! longitudinal stability (LSTB), diagnostics.

use crate::app::MulabitApp;
use crate::deck::{umr_summary, Group};
use crate::i18n::tr;
use crate::trf;
use crate::units::{label, to_display, Quantity};

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    ui.heading(tr("Übersicht"));
    egui::ScrollArea::vertical()
        .auto_shrink([false, false])
        .show(ui, |ui| {
            egui::Grid::new("ov_grid")
                .num_columns(2)
                .striped(true)
                .show(ui, |ui| {
                    ui.label(tr("Datei"));
                    ui.label(
                        app.document
                            .path
                            .as_ref()
                            .map(|p| p.display().to_string())
                            .unwrap_or_else(|| tr("(unbenannt)").into()),
                    );
                    ui.end_row();
                    ui.label(tr("Kodierung"));
                    ui.label(trf!(
                        "{} (Speichern mit CRLF)",
                        "{} (saved with CRLF)",
                        app.document.encoding.label()
                    ));
                    ui.end_row();
                    ui.label(tr("Karten"));
                    let group_counts: Vec<String> = Group::ALL
                        .iter()
                        .map(|group| {
                            format!(
                                "{} {}",
                                tr(group.label()),
                                app.deck
                                    .cards
                                    .iter()
                                    .filter(|c| c.group() == *group)
                                    .count()
                            )
                        })
                        .collect();
                    ui.label(group_counts.join(" · "));
                    ui.end_row();
                    if let Some(umr) = umr_summary(&app.deck) {
                        ui.label(tr("Geometrie (UMR)"));
                        ui.label(format!(
                            "b/2 = {:.3} m, S = {:.3} m², Λ = {:.2}",
                            umr.half_span_m, umr.area_m2, umr.aspect_ratio
                        ));
                        ui.end_row();
                    }
                    if let Some(text) = super::fuselage::summary_text(app) {
                        ui.label(tr("Rumpf (RULA/RUMP)"));
                        ui.label(text);
                        ui.end_row();
                    }
                    ui.label(tr("Lastfälle"));
                    if app.fuselage_cases.is_empty() {
                        ui.label(format!("{}", app.cases.len()));
                    } else {
                        ui.label(trf!(
                            "{} Flügel/Leitwerk · {} Rumpf (RULA)",
                            "{} wing/tail · {} fuselage (RULA)",
                            app.cases.len(),
                            app.fuselage_cases.len()
                        ));
                    }
                    ui.end_row();
                });
            if !app.cases.is_empty() || app.fuselage_cases.is_empty() {
                wing_cases(app, ui);
            }
            fuselage_cases(app, ui);
            strength(app, ui);
            longitudinal_stability(app, ui);
            ui.add_space(8.0);
            ui.strong(tr("Diagnosen"));
            super::status::diagnostics_list(app, ui);
        });
}

/// Wing load cases with their root values.
fn wing_cases(app: &MulabitApp, ui: &mut egui::Ui) {
    let units = app.persistent.units;
    ui.add_space(8.0);
    ui.strong(tr("Lastfälle (Wurzelwerte, sichere Lasten)"));
    let velocity_unit = label(units, Quantity::Velocity);
    egui::Grid::new("ov_cases").striped(true).show(ui, |ui| {
        for header in [
            tr("Nr"),
            tr("Titel"),
            "N",
            "M [kg]",
            &format!("V [{velocity_unit}]"),
            "Q(0) [N]",
            "MB(0) [N·m]",
            "MD(0) [N·m]",
        ] {
            ui.strong(header);
        }
        ui.end_row();
        for case in &app.cases {
            ui.label(case.number.to_string());
            ui.label(&case.title);
            ui.monospace(format!("{:.4}", case.load_factor));
            ui.monospace(format!("{:.1}", case.mass_kg));
            ui.monospace(format!(
                "{:.1}",
                to_display(units, Quantity::Velocity, case.speed_kmh)
            ));
            if let Some(root) = case.stations.first() {
                ui.monospace(format!("{:.1}", root.shear_force_n));
                ui.monospace(format!("{:.1}", root.bending_moment_n_m));
                ui.monospace(format!("{:.1}", root.torsion_moment_n_m));
            }
            ui.end_row();
        }
    });
}

/// Fuselage load cases (RULA): card loads and the section loads at the
/// first cut x_1 (clamping point of the fuselage part).
fn fuselage_cases(app: &MulabitApp, ui: &mut egui::Ui) {
    if app.fuselage_cases.is_empty() {
        return;
    }
    let first_cut = app.fuselage.loads.y_m.get(1).copied().unwrap_or(0.0);
    ui.add_space(8.0);
    ui.strong(trf!(
        "Rumpf-Lastfälle (RULA, sichere Lasten), Schnittlasten am ersten Schnitt x₁ = {first_cut:.3} m",
        "Fuselage load cases (RULA, limit loads), section loads at the first cut x₁ = {first_cut:.3} m"
    ));
    egui::Grid::new("ov_fuselage_cases")
        .striped(true)
        .show(ui, |ui| {
            for header in [
                tr("Nr"),
                tr("Titel"),
                "F [N]",
                "x_F [m]",
                "Q(x₁) [N]",
                "MB(x₁) [N·m]",
                "MD(x₁) [N·m]",
            ] {
                ui.strong(header);
            }
            ui.end_row();
            for case in &app.fuselage_cases {
                let card = app.rula_cards.iter().find(|c| {
                    c.load_case_vertical == case.number || c.load_case_horizontal == case.number
                });
                ui.label(case.number.to_string());
                ui.label(&case.title);
                match card {
                    Some(card) if card.load_case_vertical == case.number => {
                        ui.monospace(format!("{:.0}", card.force_vertical_n));
                        ui.monospace(format!("{:.3}", card.force_vertical_x_m));
                    }
                    Some(card) => {
                        ui.monospace(format!("{:.0}", card.force_horizontal_n));
                        ui.monospace(format!("{:.3}", card.force_horizontal_x_m));
                    }
                    None => {
                        ui.label("");
                        ui.label("");
                    }
                }
                if let Some(cut) = case.stations.first() {
                    ui.monospace(format!("{:.1}", cut.shear_force_n));
                    ui.monospace(format!("{:.1}", cut.bending_moment_n_m));
                    ui.monospace(format!("{:.1}", cut.torsion_moment_n_m));
                }
                ui.end_row();
            }
        });
}

/// Strength margin per computed cross-section station (RF or MoS per the
/// `[strength]` setting) with the governing load case.
fn strength(app: &MulabitApp, ui: &mut egui::Ui) {
    let strength_params = &app.run_options.params.strength;
    let margins = mulabit_core::strength::evaluate(&app.sections, strength_params);
    if margins.is_empty() {
        return;
    }
    let dark = ui.visuals().dark_mode;
    let kind = strength_params.margin.label();
    ui.add_space(8.0);
    ui.strong(trf!(
        "Festigkeit (sichere Lasten, j = {}): {kind} je Querschnitt",
        "Strength (limit loads, j = {}): {kind} per cross section",
        strength_params.safety_factor
    ))
    .on_hover_text(super::margin_hover(strength_params));
    let governing = mulabit_core::strength::governing_station(&margins);
    match governing {
        Some(station) => {
            let color = if station.reserve_factor.is_none_or(|rf| rf >= 1.0) {
                ui.visuals().text_color()
            } else {
                super::status_critical(dark)
            };
            let factors = super::station_factors(&app.sections, station, strength_params);
            ui.label(
                egui::RichText::new(trf!(
                    "kleinster {} bei {} = {:.3} m, Lastfall {} (Zeile {})",
                    "smallest {} at {} = {:.3} m, load case {} (line {})",
                    super::optional_margins_text(strength_params, factors.as_ref()),
                    station.axis.letter(),
                    station.position_m,
                    station.governing_load_case,
                    station.card_line
                ))
                .color(color),
            );
        }
        None => {
            ui.label(trf!(
                "kein {kind} (zulässige Spannungen fehlen)",
                "no {kind} (allowable stresses missing)"
            ));
        }
    }
    egui::CollapsingHeader::new(trf!(
        "{kind} je Station ({})",
        "{kind} per station ({})",
        margins.len()
    ))
    .id_salt("ov_strength")
    .default_open(true)
    .show(ui, |ui| {
        egui::Grid::new("ov_strength_grid")
            .striped(true)
            .show(ui, |ui| {
                let position_header = format!(
                    "{} [m]",
                    mulabit_core::strength::StationAxis::column_letter(&margins)
                );
                let strength_kind = strength_params.margin;
                for header in [
                    tr("Zeile"),
                    position_header.as_str(),
                    tr("Lastfall"),
                    strength_kind.label_sigma(),
                    strength_kind.label_tau(),
                    kind,
                ] {
                    ui.strong(header);
                }
                ui.end_row();
                for station in &margins {
                    let color = if station.reserve_factor.is_none_or(|rf| rf >= 1.0) {
                        ui.visuals().text_color()
                    } else {
                        super::status_critical(dark)
                    };
                    let factors = super::station_factors(&app.sections, station, strength_params);
                    ui.label(station.card_line.to_string());
                    ui.monospace(format!("{:.3}", station.position_m));
                    ui.label(if station.reserve_factor.is_some_and(f64::is_finite) {
                        station.governing_load_case.to_string()
                    } else {
                        super::NOT_EVALUATED_TEXT.into()
                    });
                    ui.monospace(super::margin_value_text(
                        strength_params,
                        factors.map(|f| f.sigma),
                    ));
                    ui.monospace(super::margin_value_text(
                        strength_params,
                        factors.map(|f| f.tau),
                    ));
                    ui.label(
                        egui::RichText::new(super::margin_value_text(
                            strength_params,
                            station.reserve_factor,
                        ))
                        .monospace()
                        .color(color),
                    );
                    ui.end_row();
                }
            });
    });
}

/// Longitudinal stability: per LSTB card the neutral point and the control
/// deflections.
fn longitudinal_stability(app: &MulabitApp, ui: &mut egui::Ui) {
    for (k, result) in app.lstb_results.iter().enumerate() {
        ui.add_space(8.0);
        ui.strong(trf!(
            "Längsstabilität (LSTB, Zeile {})",
            "Longitudinal stability (LSTB, line {})",
            result.line
        ));
        ui.label(trf!(
            "Flugzeug-NP {:.1} % T(ERS) (Profil {:.1} %), Abwindfaktor {:.3}, dα/dη {:.3}, A(HLW) {:.3}, CV {:.3}, Hebel {:.3} m",
            "Aircraft NP {:.1} % c(ref) (profile {:.1} %), downwash factor {:.3}, dα/dη {:.3}, a(HT) {:.3}, CV {:.3}, lever arm {:.3} m",
            result.aircraft_np_pct_ref_chord,
            result.profile_np_pct_ref_chord,
            result.downwash_factor,
            result.elevator_effectiveness,
            result.tail_lift_slope_per_rad,
            result.tail_volume,
            result.wing.tail_lever_m
        ));
        if result.rows.is_empty() {
            ui.label(tr("keine Lastfälle mit N = 1 abgelegt"));
            continue;
        }
        egui::Grid::new(("ov_lstb", k))
            .striped(true)
            .show(ui, |ui| {
                for header in [
                    tr("Fall"),
                    tr("CA ges"),
                    tr("CA Flügel"),
                    tr("CA HLW"),
                    "η [°]",
                    "Δα_H [°]",
                    tr("Schwerpunkt [%]"),
                ] {
                    ui.strong(header);
                }
                ui.end_row();
                for row in &result.rows {
                    ui.label(row.case.load_case.to_string());
                    ui.monospace(format!("{:.3}", row.case.ca_total));
                    ui.monospace(format!("{:.3}", row.case.ca_wing));
                    ui.monospace(format!("{:.3}", row.ca_tail));
                    ui.monospace(format!("{:.2}", row.elevator_deg));
                    ui.monospace(format!("{:.2}", row.dalpha_h_deg));
                    ui.monospace(format!("{:.2}", row.case.cg_pct_ref_chord));
                    ui.end_row();
                }
            });
    }
}
