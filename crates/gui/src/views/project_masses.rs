//! Mass breakdown of the project (docs/PROJECT.md "Mass breakdown"): per
//! mass case the mass table (components, control surfaces, mass balances,
//! items, derived fuselage structure, payload, fuel) with sums, centre of
//! gravity against the CG limits and the check status; the fuselage line
//! mass m'(x) of the case as bars (docs/PROJECT.md "Fuselage line mass").

use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use egui::{Color32, RichText, Stroke};
use egui_plot::{Bar, BarChart, Legend, LineStyle, Plot, VLine};
use mulabit_core::project::checks::CheckSeverity;
use mulabit_core::project::frame_rings::RING_ROW_SUFFIX;
use mulabit_core::project::fuselage_mass::{line_mass, Loading};
use mulabit_core::project::masses::{MassCaseBreakdown, MassRowKind};
use mulabit_core::project::table_edit::Table;
use mulabit_core::project::{HorizontalSurfaceRole, MassCategory};

/// Height of the CG bar [points].
const CG_BAR_HEIGHT: f32 = 44.0;
/// Range of the CG bar beyond the limits [% MAC] on each side.
const CG_BAR_MARGIN_MAC_PCT: f64 = 5.0;
/// Bin width of the fuselage line-mass bars [m]: resolves items and
/// frames of a light aircraft fuselage without a ragged shell.
const LINE_MASS_BIN_WIDTH_M: f64 = 0.1;
/// Height of the fuselage line-mass plot [points].
const LINE_MASS_PLOT_HEIGHT: f32 = 160.0;
/// The input tables of the page.
const TABLES: [Table; 6] = [
    Table::MassCases,
    Table::MassSummary,
    Table::MassItems,
    Table::Finish,
    Table::CgLimits,
    Table::Points,
];

/// The fuselage line mass m'(x) of a mass case as bars (mass of a bin /
/// bin width), with the clamp stations of the cantilevers and the split
/// forward / wing carry-through / rear (docs/PROJECT.md "Fuselage line
/// mass").
fn line_mass_plot(state: &super::aircraft::ProjectState, ui: &mut egui::Ui, case: usize) {
    let (project, derived) = (&state.built.project, &state.built.derived);
    let Some(mass) = line_mass(project, derived, Loading::Case(case), false) else {
        return;
    };
    let dark = ui.visuals().dark_mode;
    let root_x = project.components.wing.placement.root_leading_edge_x_m;
    let clamps: Vec<(bool, f64)> = project
        .components
        .fuselage
        .as_ref()
        .map(|f| {
            f.segments
                .iter()
                .map(|s| {
                    let forward = s.is_forward(root_x);
                    (forward, s.clamp_x_m(forward))
                })
                .collect()
        })
        .unwrap_or_default();
    let clamp = |forward: bool| clamps.iter().find(|c| c.0 == forward).map(|c| c.1);
    let split = clamp(true)
        .zip(clamp(false))
        .map(|(f, r)| mass.split_kg(f, r));
    ui.label(match split {
        Some([ahead, middle, behind]) => trf!(
            "Rumpf-Linienmasse m'(x) {:.1} kg: vorderer Kragträger {:.1} kg, Flügel-Durchgang {:.1} kg (vom Flügel getragen), hinterer Kragträger {:.1} kg",
            "Fuselage line mass m'(x) {:.1} kg: forward cantilever {:.1} kg, wing carry-through {:.1} kg (carried by the wing), rear cantilever {:.1} kg",
            mass.total_kg(),
            ahead,
            middle,
            behind
        ),
        None => trf!(
            "Rumpf-Linienmasse m'(x) {:.1} kg",
            "Fuselage line mass m'(x) {:.1} kg",
            mass.total_kg()
        ),
    });
    let color = super::case_color(dark, 0);
    let bars: Vec<Bar> = mass
        .bins(LINE_MASS_BIN_WIDTH_M)
        .into_iter()
        .filter(|b| b.2 > 0.0)
        .map(|(a, b, kg)| {
            Bar::new(0.5 * (a + b), kg / (b - a))
                .width(b - a)
                .fill(color.gamma_multiply(0.35))
                .stroke(Stroke::new(0.5, color))
        })
        .collect();
    Plot::new("fuselage_line_mass")
        .height(LINE_MASS_PLOT_HEIGHT)
        .legend(Legend::default())
        .x_axis_label("x [m]")
        .y_axis_label(tr("m' [kg/m]"))
        .include_y(0.0)
        .show(ui, |plot_ui| {
            plot_ui.bar_chart(
                BarChart::new(tr("Rumpf-Linienmasse"), bars).element_formatter(Box::new(
                    |bar, _| {
                        trf!(
                            "x = {:.2} m\nm' = {:.1} kg/m ({:.2} kg je {:.1} m)",
                            "x = {:.2} m\nm' = {:.1} kg/m ({:.2} kg per {:.1} m)",
                            bar.argument,
                            bar.value,
                            bar.value * LINE_MASS_BIN_WIDTH_M,
                            LINE_MASS_BIN_WIDTH_M
                        )
                    },
                )),
            );
            for (forward, x) in &clamps {
                let (name, colour) = if *forward {
                    (tr("Einspannung vorn"), super::case_color(dark, 1))
                } else {
                    (tr("Einspannung hinten"), super::case_color(dark, 3))
                };
                plot_ui.vline(
                    VLine::new(name, *x)
                        .color(colour)
                        .style(LineStyle::dashed_dense())
                        .width(1.5),
                );
            }
        });
}

fn category_text(category: MassCategory) -> String {
    match category {
        MassCategory::Empty => tr("Leermasse").to_string(),
        MassCategory::Payload => tr("Zuladung").to_string(),
        MassCategory::Fuel => tr("Kraftstoff").to_string(),
    }
}

fn attachment_text(key: &str, role: HorizontalSurfaceRole) -> String {
    match key {
        "wing" => tr("Flügel").to_string(),
        "horizontal_tail" => tr(role.label()).to_string(),
        "vertical_tail" => tr("Seitenleitwerk").to_string(),
        "fuselage" => tr("Rumpf").to_string(),
        other => other.to_string(),
    }
}

fn kind_text(kind: MassRowKind) -> String {
    match kind {
        MassRowKind::Structure => tr("Struktur (verteilt)").to_string(),
        MassRowKind::ControlSurface => tr("Ruder").to_string(),
        MassRowKind::MassBalance => tr("Massenausgleich").to_string(),
        MassRowKind::Item => tr("Posten").to_string(),
        MassRowKind::FuselageStructure => tr("abgeleitet").to_string(),
        MassRowKind::WingFuel => tr("Tank (verteilt)").to_string(),
        MassRowKind::Finish => tr("nichttragend (verteilt)").to_string(),
        MassRowKind::SillLongeron => tr("Brüstungsgurte (verteilt)").to_string(),
        MassRowKind::Frame => tr("Spantring").to_string(),
    }
}

/// Row label in the GUI language: items with their entered label, the
/// generated rows from component and kind.
fn row_label(row: &mulabit_core::project::masses::MassRow, role: HorizontalSurfaceRole) -> String {
    let base = match row.kind {
        MassRowKind::Item => row.label.clone(),
        MassRowKind::Structure => format!(
            "{}: {}",
            attachment_text(&row.attached_to, role),
            tr("Struktur (ohne Ruder)")
        ),
        MassRowKind::ControlSurface | MassRowKind::MassBalance => {
            format!("{}: {}", attachment_text(&row.attached_to, role), row.name)
        }
        MassRowKind::FuselageStructure => tr("Rumpfstruktur (abgeleitet)").to_string(),
        MassRowKind::WingFuel => tr("Kraftstoff Flügeltank").to_string(),
        MassRowKind::Finish => tr("Rumpf: Lackierung (nichttragend)").to_string(),
        MassRowKind::SillLongeron => tr("Rumpf: Brüstungsgurte").to_string(),
        MassRowKind::Frame => {
            let name = row.name.strip_suffix(RING_ROW_SUFFIX).unwrap_or(&row.name);
            trf!("Rumpf: Spant {name}", "Fuselage: frame {name}")
        }
    };
    if row.count == 2 {
        format!("{base} (2×)")
    } else {
        base
    }
}

/// Bar of the CG range in % MAC with the limits and the case CG.
fn cg_bar(ui: &mut egui::Ui, limits_pct: Option<[f64; 2]>, cg_pct: Option<f64>, ok: Color32) {
    let (Some([forward, aft]), Some(cg)) = (limits_pct, cg_pct) else {
        return;
    };
    let low = forward.min(cg) - CG_BAR_MARGIN_MAC_PCT;
    let high = aft.max(cg) + CG_BAR_MARGIN_MAC_PCT;
    let width = ui.available_width().clamp(200.0, 600.0);
    let (rect, _) = ui.allocate_exact_size(egui::vec2(width, CG_BAR_HEIGHT), egui::Sense::hover());
    let painter = ui.painter_at(rect);
    let visuals = ui.visuals();
    let at = |pct: f64| rect.left() + ((pct - low) / (high - low)) as f32 * rect.width();
    let mid = rect.top() + 22.0;
    painter.line_segment(
        [egui::pos2(rect.left(), mid), egui::pos2(rect.right(), mid)],
        Stroke::new(1.0, visuals.weak_text_color()),
    );
    let range = egui::Rect::from_min_max(
        egui::pos2(at(forward), mid - 5.0),
        egui::pos2(at(aft), mid + 5.0),
    );
    painter.rect_filled(range, 0.0, ok.gamma_multiply(0.35));
    let font = egui::FontId::proportional(11.0);
    for (pct, anchor) in [
        (forward, egui::Align2::CENTER_TOP),
        (aft, egui::Align2::CENTER_TOP),
    ] {
        painter.text(
            egui::pos2(at(pct), mid + 6.0),
            anchor,
            format!("{pct:.0} %"),
            font.clone(),
            visuals.weak_text_color(),
        );
    }
    let inside = cg >= forward && cg <= aft;
    let colour = if inside {
        visuals.strong_text_color()
    } else {
        super::status_critical(visuals.dark_mode)
    };
    let x = at(cg);
    painter.line_segment(
        [egui::pos2(x, mid - 10.0), egui::pos2(x, mid + 4.0)],
        Stroke::new(2.0, colour),
    );
    painter.text(
        egui::pos2(x, mid - 10.0),
        egui::Align2::CENTER_BOTTOM,
        format!("{cg:.2} %"),
        font,
        colour,
    );
}

/// The table of one mass case.
fn case_table(ui: &mut egui::Ui, case: &MassCaseBreakdown, role: HorizontalSurfaceRole) {
    let total_moment: f64 = case
        .rows
        .iter()
        .filter_map(|r| r.cg_m.map(|p| r.mass_kg * p[0]))
        .sum();
    egui::Grid::new(("mass_table", &case.mass_case))
        .striped(true)
        .num_columns(9)
        .show(ui, |ui| {
            for head in [
                tr("Posten"),
                tr("Art"),
                tr("Kategorie"),
                tr("getragen von"),
                tr("Masse [kg]"),
                tr("x [m]"),
                tr("y [m]"),
                tr("z [m]"),
                tr("Moment x [kg m]"),
            ] {
                ui.strong(head);
            }
            ui.end_row();
            for row in &case.rows {
                let response = ui.label(row_label(row, role));
                let hover = match &row.note {
                    Some(note) => format!("{}\n{note}", row.label),
                    None => row.label.clone(),
                };
                response.on_hover_text(hover);
                ui.label(kind_text(row.kind));
                ui.label(category_text(row.category));
                ui.label(attachment_text(&row.attached_to, role));
                ui.monospace(format!("{:8.2}", row.mass_kg));
                match row.cg_m {
                    Some(p) => {
                        for v in p {
                            ui.monospace(format!("{v:7.3}"));
                        }
                        ui.monospace(format!("{:8.1}", row.mass_kg * p[0]));
                    }
                    None => {
                        for _ in 0..4 {
                            ui.monospace(super::NOT_EVALUATED_TEXT);
                        }
                    }
                }
                ui.end_row();
            }
            ui.strong(tr("Summe"));
            ui.label("");
            ui.label("");
            ui.label("");
            ui.monospace(RichText::new(format!("{:8.2}", case.total_kg)).strong());
            match case.cg_m {
                Some(p) => {
                    for v in p {
                        ui.monospace(RichText::new(format!("{v:7.3}")).strong());
                    }
                }
                None => {
                    for _ in 0..3 {
                        ui.monospace(super::NOT_EVALUATED_TEXT);
                    }
                }
            }
            ui.monospace(format!("{total_moment:8.1}"));
            ui.end_row();
        });
}

/// The page: with "Bearbeiten" the input tables beside the results.
pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let report = app.project.as_ref().map(|p| p.run.mass_breakdown.as_ref());
    let cases = report.flatten().map_or(&[][..], |r| &r.cases);
    let selected = &mut app.view_state.project_masses_case;
    *selected = (*selected).min(cases.len().saturating_sub(1));
    ui.horizontal_wrapped(|ui| {
        ui.heading(tr("Massenaufstellung"));
        if report.is_some() {
            ui.toggle_value(&mut app.view_state.project_masses_edit, tr("Bearbeiten"));
        }
        if !cases.is_empty() {
            ui.label(tr("Massenfall:"));
        }
        for (i, case) in cases.iter().enumerate() {
            ui.selectable_value(selected, i, &case.mass_case);
        }
    });
    if app.view_state.project_masses_edit && app.project.is_some() {
        super::record_table::show_beside(app, ui, "project_masses_editor", &TABLES, |app, ui| {
            results(app, ui)
        });
    } else {
        results(app, ui);
    }
}

fn results(app: &MulabitApp, ui: &mut egui::Ui) {
    let Some(state) = app.project.as_ref() else {
        ui.label(tr("Kein Projekt geöffnet."));
        return;
    };
    let dark = ui.visuals().dark_mode;
    let role = state.built.project.horizontal_surface_role();
    let Some(report) = state.run.mass_breakdown.as_ref() else {
        ui.label(tr(
            "Keine Massenaufstellung im Projekt (mass_breakdown): die Massenfälle geben Masse und Schwerpunkt allein vor.",
        ));
        return;
    };
    let selected = app.view_state.project_masses_case;
    let Some(case) = report.cases.get(selected) else {
        ui.label(tr("Keine Massenfälle im Projekt."));
        return;
    };
    ui.label(trf!(
        "Leermasse {:.1} kg = modellierte Posten {:.1} kg + Rumpfstruktur (abgeleitet) {:.1} kg; Leermassenschwerpunkt {}",
        "Empty mass {:.1} kg = modelled items {:.1} kg + fuselage structure (derived) {:.1} kg; empty CG {}",
        report.empty_mass_kg,
        report.modelled_empty_kg,
        report.fuselage_structure_kg,
        report
            .empty_cg_m
            .zip(report.empty_cg_mac_pct)
            .map_or(super::NOT_EVALUATED_TEXT.to_string(), |(p, pct)| format!(
                "x = {:.3} m = {pct:.1} % MAC",
                p[0]
            ))
    ));
    if let Some(finish) = &report.finish {
        let parts: Vec<String> = finish
            .components
            .iter()
            .map(|c| {
                format!(
                    "{} {:.2} kg ({:.2} m², {})",
                    attachment_text(&c.component, role),
                    c.mass_kg,
                    c.area_m2,
                    if c.in_component_mass {
                        tr("in der Bauteilmasse")
                    } else {
                        tr("modelliert, Rumpfstruktur kleiner")
                    }
                )
            })
            .collect();
        ui.label(trf!(
            "Lackierung (nichttragend) {:.3} kg/m², gesamt {:.2} kg: {}",
            "Paint (non-structural) {:.3} kg/m², total {:.2} kg: {}",
            finish.areal_mass_kg_per_m2,
            finish.total_kg,
            parts.join("; ")
        ));
    }
    let derived = &state.built.derived;
    let limits_pct = derived
        .cg_limits
        .as_ref()
        .map(|limits| limits.at(case.case_mass_kg))
        .map(|[f, a]| [derived.mac_pct(f), derived.mac_pct(a)]);
    let ok_colour = super::case_color(dark, 2);
    let critical = super::status_critical(dark);
    ui.separator();
    // status: sum and CG
    let sum_text = trf!(
        "Leermasse {:.2} + Zuladung {:.2} + Kraftstoff {:.2} = {:.2} kg; Massenfall {:.2} kg, Differenz {:+.2} kg",
        "Empty {:.2} + payload {:.2} + fuel {:.2} = {:.2} kg; mass case {:.2} kg, difference {:+.2} kg",
        case.empty_kg,
        case.payload_kg,
        case.fuel_kg,
        case.total_kg,
        case.case_mass_kg,
        case.difference_kg
    );
    ui.horizontal_wrapped(|ui| {
        if case.sum_ok {
            ui.label(RichText::new(tr("Summe ok")).strong());
        } else {
            ui.label(RichText::new(tr("Summe falsch")).strong().color(critical));
        }
        ui.label(sum_text);
    });
    let cg_text = match (case.cg_m, case.cg_mac_pct) {
        (Some(p), Some(pct)) => {
            trf!(
                "Schwerpunkt x = {:.4} m = {:.2} % MAC (aus den Massenposten)",
                "Centre of gravity x = {:.4} m = {:.2} % MAC (from the mass items)",
                p[0],
                pct
            )
        }
        _ => tr("Schwerpunkt n.a.").to_string(),
    };
    ui.horizontal_wrapped(|ui| {
        let inside = match (limits_pct, case.cg_mac_pct) {
            (Some([f, a]), Some(c)) => Some(c >= f && c <= a),
            _ => None,
        };
        match inside {
            Some(true) => ui.label(RichText::new(tr("in den Grenzen")).strong()),
            Some(false) => ui.label(
                RichText::new(tr("außerhalb der Grenzen"))
                    .strong()
                    .color(critical),
            ),
            None => ui.label(""),
        };
        ui.label(cg_text);
        if let (Some(entered), Some(deviation)) =
            (case.entered_cg_mac_pct, case.cg_deviation_mac_pct)
        {
            ui.label(trf!(
                "eingegeben {:.2} % MAC (Abweichung {:+.2} % MAC)",
                "entered {:.2} % MAC (deviation {:+.2} % MAC)",
                entered,
                deviation
            ));
        }
    });
    cg_bar(ui, limits_pct, case.cg_mac_pct, ok_colour);
    // diagnostics of the mass breakdown and the CG of this case
    let name = &case.mass_case;
    for d in state.run.diagnostics.iter().filter(|d| {
        (d.component == "mass_breakdown" || d.check == "cg_in_limits")
            && d.severity != CheckSeverity::Info
            && (d.message.contains(&format!("Massenfall {name}:"))
                || !d.message.starts_with("Massenfall"))
    }) {
        let colour = match d.severity {
            CheckSeverity::Error => critical,
            _ => super::status_warning(dark),
        };
        ui.colored_label(colour, format!("{}: {}", d.severity.label(), d.message));
    }
    ui.separator();
    line_mass_plot(state, ui, selected);
    ui.separator();
    egui::ScrollArea::both().show(ui, |ui| case_table(ui, case, role));
}
