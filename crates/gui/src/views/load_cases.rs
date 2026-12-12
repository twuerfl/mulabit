//! Load case table as in the listing (Y, T, Q, MB, MD, CM, SMP%, CA LOK).

use crate::app::MulabitApp;
use crate::compute::CaseView;
use crate::i18n::tr;
use crate::trf;
use crate::units::{label, to_display, Quantity, UnitSystem};
use egui_extras::{Column, TableBuilder};

/// Table as TSV (for the clipboard).
pub fn to_tsv(case: &CaseView, units: UnitSystem) -> String {
    let mut text = format!(
        "{}. {}\tN={:.4}\tM={:.1} kg\tV={:.1} {}\n",
        case.number,
        case.title,
        case.load_factor,
        case.mass_kg,
        to_display(units, Quantity::Velocity, case.speed_kmh),
        label(units, Quantity::Velocity)
    );
    text.push_str("Y\tT\tQ\tMB\tMD\tCM\tSMP%\tCA LOK\n");
    for station in &case.stations {
        text.push_str(&format!(
            "{:.3}\t{:.3}\t{:.3}\t{:.3}\t{:.3}\t{:.4}\t{:.1}\t{:.3}\n",
            station.y_m,
            station.chord_m,
            station.shear_force_n,
            station.bending_moment_n_m,
            station.torsion_moment_n_m,
            station.cm,
            station.cg_percent_chord,
            station.lift_coefficient_local
        ));
    }
    text
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    if app.cases.is_empty() {
        ui.label(tr("Keine Ergebnisse."));
        return;
    }
    let units = app.persistent.units;
    if app.table_case >= app.cases.len() {
        app.table_case = 0;
    }
    ui.horizontal(|ui| {
        ui.label(tr("Lastfall:"));
        egui::ComboBox::from_id_salt("lf_case")
            .width(320.0)
            .selected_text(super::case_label(&app.cases[app.table_case]))
            .show_ui(ui, |ui| {
                for (i, case) in app.cases.iter().enumerate() {
                    ui.selectable_value(&mut app.table_case, i, super::case_label(case));
                }
            });
        if ui.button("<").clicked() && app.table_case > 0 {
            app.table_case -= 1;
        }
        if ui.button(">").clicked() && app.table_case + 1 < app.cases.len() {
            app.table_case += 1;
        }
        if ui.button(tr("Tabelle kopieren (TSV)")).clicked() {
            ui.ctx()
                .copy_text(to_tsv(&app.cases[app.table_case], units));
        }
    });
    let case = &app.cases[app.table_case];
    ui.label(trf!(
        "N = {:.4}  (Karte {:.4})   M = {:.1} {}   V = {:.1} {}   q = {:.1} {}",
        "N = {:.4}  (card {:.4})   M = {:.1} {}   V = {:.1} {}   q = {:.1} {}",
        case.load_factor,
        case.card_load_factor,
        case.mass_kg,
        label(units, Quantity::Mass),
        to_display(units, Quantity::Velocity, case.speed_kmh),
        label(units, Quantity::Velocity),
        case.dynamic_pressure_pa,
        label(units, Quantity::Pressure),
    ));
    let line = if case.line > 0 {
        trf!("   Karte: Zeile {}", "   card: line {}", case.line)
    } else {
        String::new()
    };
    ui.label(trf!(
        "CA = {:.3}   MFUS = {:.0} {}   Ballast = {:.1} {}   Verteilungen {:?}{line}",
        "CA = {:.3}   MFUS = {:.0} {}   ballast = {:.1} {}   distributions {:?}{line}",
        case.lift_coefficient,
        case.non_lifting_mass_kg,
        label(units, Quantity::Mass),
        case.ballast_kg,
        label(units, Quantity::Mass),
        case.distribution_numbers,
    ));
    if case.line > 0 && ui.small_button(tr("→ zur Eingabezeile")).clicked() {
        app.pending_jump_line = Some(case.line - 1);
        app.persistent.nav = crate::app::Nav::RawText;
    }
    let case = &app.cases[app.table_case];
    ui.separator();
    let length_unit = label(units, Quantity::Length);
    let force_unit = label(units, Quantity::Force);
    let moment_unit = label(units, Quantity::Moment);
    let headers = [
        format!("Y [{length_unit}]"),
        format!("T [{length_unit}]"),
        format!("Q [{force_unit}]"),
        format!("MB [{moment_unit}]"),
        format!("MD [{moment_unit}]"),
        "CM".into(),
        "SMP %".into(),
        "CA LOK".into(),
    ];
    TableBuilder::new(ui)
        .id_salt(("lf_table", app.table_case))
        .striped(true)
        .resizable(true)
        .cell_layout(egui::Layout::right_to_left(egui::Align::Center))
        .columns(Column::auto().at_least(70.0), headers.len())
        .header(20.0, |mut row| {
            for header in &headers {
                row.col(|ui| {
                    ui.strong(header);
                });
            }
        })
        .body(|body| {
            body.rows(18.0, case.stations.len(), |mut row| {
                let station = case.stations[row.index()];
                let cells = [
                    format!("{:.3}", to_display(units, Quantity::Length, station.y_m)),
                    format!(
                        "{:.3}",
                        to_display(units, Quantity::Length, station.chord_m)
                    ),
                    format!(
                        "{:.1}",
                        to_display(units, Quantity::Force, station.shear_force_n)
                    ),
                    format!(
                        "{:.1}",
                        to_display(units, Quantity::Moment, station.bending_moment_n_m)
                    ),
                    format!(
                        "{:.1}",
                        to_display(units, Quantity::Moment, station.torsion_moment_n_m)
                    ),
                    format!("{:.4}", station.cm),
                    format!("{:.1}", station.cg_percent_chord),
                    format!("{:.3}", station.lift_coefficient_local),
                ];
                for text in cells {
                    row.col(|ui| {
                        ui.monospace(text);
                    });
                }
            });
        });
}
