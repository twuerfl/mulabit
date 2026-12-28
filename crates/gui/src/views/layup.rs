//! Lay-up view (project): the lay-up zones of all components
//! ([`mulabit_core::project::layup`]) with their stacks (plies, angles,
//! thickness), a stack sketch, the ABD matrices and smeared moduli, the
//! minimum lay-up status; the stiffness targets with their margins; the
//! ribs and frames; the buckling summary and panels of the zone.

use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use egui::{Color32, RichText, Sense, Stroke, StrokeKind};
use mulabit_core::project::buckling::{BucklingMode, BucklingReport, Criterion, ZoneBuckling};
use mulabit_core::project::layup::{Construction, PlyRow, ZoneReport};
use mulabit_core::project::summary::ProjectRun;
use mulabit_core::project::{HorizontalSurfaceRole, StiffnessKind};

/// Default width of the editor beside the results [px].
const EDITOR_WIDTH: f32 = 560.0;
/// Height of the stack sketch [points] (layout).
const SKETCH_HEIGHT: f32 = 170.0;
/// Width of the stack sketch [points] (layout).
const SKETCH_WIDTH: f32 = 260.0;
/// Matrix entries below this fraction of the largest entry are shown as 0
/// [-]: summation noise of terms that vanish (A16 of a balanced stack).
const MATRIX_NOISE: f64 = 1e-12;
/// Smallest drawn layer height [points]: thin plies stay visible next to
/// a thick core (sketch only, not to scale).
const MIN_LAYER_HEIGHT: f32 = 12.0;

/// Construction in the display language.
pub(crate) fn construction_label(construction: Construction) -> &'static str {
    tr(construction.label())
}

/// Component key in the display language ("wing/aileron" ->
/// "Flügel / aileron"); `role`: role of the horizontal surface.
pub(crate) fn owner_label(key: &str, role: HorizontalSurfaceRole) -> String {
    let (head, tail) = key.split_once('/').unwrap_or((key, ""));
    let head = match head {
        "wing" => tr("Flügel"),
        "horizontal_tail" => tr(role.label()),
        "vertical_tail" => tr("Seitenleitwerk"),
        "fuselage" => tr("Rumpf"),
        other => other,
    };
    if tail.is_empty() {
        head.to_string()
    } else {
        format!("{head} / {tail}")
    }
}

/// Buckling mode in the display language.
pub fn mode_label(mode: BucklingMode) -> &'static str {
    tr(mode.label())
}

/// Criterion in the display language.
fn criterion_label(criterion: Criterion, margin_kind: &str) -> &'static str {
    match (criterion, margin_kind) {
        (Criterion::Ultimate, "mos") => tr("kein Beulen bis Bruchlast (MoS = λ/j − 1)"),
        (Criterion::Limit, "mos") => tr("kein Beulen bis sichere Last (MoS = λ − 1)"),
        (Criterion::Ultimate, _) => tr("kein Beulen bis Bruchlast (RF = λ/j)"),
        (Criterion::Limit, _) => tr("kein Beulen bis sichere Last (RF = λ)"),
    }
}

/// Buckling summary of a zone; None if the zone has no panels.
fn zone_buckling<'a>(report: &'a BucklingReport, zone: &ZoneReport) -> Option<&'a ZoneBuckling> {
    report
        .zones
        .iter()
        .find(|z| z.component == zone.component && z.zone == zone.zone)
}

/// RF of a margin as reported (RF or MoS) for the colour scale.
fn margin_rf(run: &ProjectRun, margin: f64) -> f64 {
    if run.margin_kind == "mos" {
        margin + 1.0
    } else {
        margin
    }
}

/// Buckling summary and panel table of the selected zone.
/// Per-ply strength of the zone: the governing ply over all stations.
fn ply_strength_section(ui: &mut egui::Ui, run: &ProjectRun, zone: &ZoneReport) {
    let margin_label = if run.margin_kind == "mos" {
        "MoS"
    } else {
        "RF"
    };
    ui.add_space(6.0);
    ui.label(RichText::new(tr("Lagenfestigkeit (Erstlagenversagen, Bruchlast)")).strong());
    let summary = run
        .ply_strength
        .zones
        .iter()
        .find(|z| z.component == zone.component && z.zone == zone.zone);
    match summary.and_then(|z| z.margin.zip(z.load_factor).map(|m| (z, m))) {
        Some((z, (margin, factor))) => {
            ui.horizontal_wrapped(|ui| {
                ui.colored_label(
                    super::margin_color(margin_rf(run, margin)),
                    RichText::new(format!("{margin_label} = {margin:.3}")).strong(),
                );
                ui.label(trf!(
                    "λ = {:.3}, Lage {} ({} {}°) bei {} m, Lastfall {}",
                    "λ = {:.3}, layer {} ({} {}°) at {} m, load case {}",
                    factor,
                    z.layer.unwrap_or_default(),
                    z.ply_material.as_deref().unwrap_or("–"),
                    number(z.angle_deg, 1),
                    number(z.station_m, 3),
                    z.load_case_title.as_deref().unwrap_or("–")
                ));
            });
        }
        None => {
            ui.weak(tr(
                "keine belastete Lage in dieser Zone (kein berechneter Schnitt)",
            ));
        }
    }
}

/// Damage tolerance of the zone, if it is a principal structural element.
fn damage_tolerance_section(ui: &mut egui::Ui, run: &ProjectRun, zone: &ZoneReport) {
    let Some(z) = run
        .damage_tolerance
        .iter()
        .find(|z| z.component == zone.component && z.zone == zone.zone)
    else {
        return;
    };
    ui.add_space(6.0);
    ui.label(
        RichText::new(tr(
            "Schadenstoleranz der PSE (kein Schadenswachstum, sichere Last)",
        ))
        .strong(),
    );
    let (Some(margin), Some(strain), Some(allowable)) =
        (z.margin, z.strain_microstrain, z.allowable_microstrain)
    else {
        ui.weak(tr(
            "nicht nachgewiesen: kein Werkstoff mit zulässiger Dehnung",
        ));
        return;
    };
    ui.horizontal_wrapped(|ui| {
        let label = mulabit_core::project::critical::margin_label(&run.margin_kind);
        ui.colored_label(
            super::margin_color(margin_rf(run, margin)),
            RichText::new(format!("{label} = {margin:.3}")).strong(),
        );
        ui.label(trf!(
            "ε = {:.0} von {:.0} µm/m bei {} m, Lastfall {}",
            "ε = {:.0} of {:.0} µm/m at {} m, load case {}",
            strain,
            allowable,
            number(z.station_m, 3),
            z.load_case_title.as_deref().unwrap_or("–")
        ));
    });
}

fn buckling_section(
    ui: &mut egui::Ui,
    run: &ProjectRun,
    zone: &ZoneReport,
    show_panels: &mut bool,
) {
    let margin_label = if run.margin_kind == "mos" {
        "MoS"
    } else {
        "RF"
    };
    ui.add_space(6.0);
    ui.label(RichText::new(tr("Beulen (Ritz, sichere Lasten × λ)")).strong());
    let Some(summary) = zone_buckling(&run.buckling, zone) else {
        ui.weak(tr(
            "keine Beulfelder in dieser Zone (zu schmal oder kein berechneter Schnitt)",
        ));
        return;
    };
    ui.label(trf!(
        "{} – {} Felder, Ränder {}",
        "{} – {} panels, edges {}",
        criterion_label(summary.criterion, &run.margin_kind),
        summary.panel_count,
        if run.buckling.edges == "clamped" {
            tr("eingespannt")
        } else {
            tr("gelenkig")
        }
    ));
    match (summary.margin, summary.load_factor) {
        (Some(margin), Some(factor)) => {
            ui.horizontal_wrapped(|ui| {
                ui.colored_label(
                    super::margin_color(margin_rf(run, margin)),
                    RichText::new(format!("{margin_label} = {margin:.3}")).strong(),
                );
                ui.label(trf!(
                    "λ = {:.3}, {} bei {} m, Lastfall {}",
                    "λ = {:.3}, {} at {} m, load case {}",
                    factor,
                    summary.mode.map_or("–", mode_label),
                    number(summary.station_m, 3),
                    summary.load_case_title.as_deref().unwrap_or("–")
                ));
            });
        }
        _ => {
            ui.weak(tr("kein Lastfall erzeugt Druck oder Schub in den Feldern"));
        }
    }
    if let Some((m, margin)) = summary.crimping.as_ref().and_then(|m| Some((m, m.margin?))) {
        ui.horizontal_wrapped(|ui| {
            ui.label(mode_label(m.mode));
            ui.colored_label(
                super::margin_color(margin_rf(run, margin)),
                format!("{margin_label} = {margin:.3}"),
            );
            ui.label(trf!(
                "bei {} m, Lastfall {}",
                "at {} m, load case {}",
                number(Some(m.station_m), 3),
                m.load_case_title.as_deref().unwrap_or("–")
            ));
        });
    }
    // a cap: column buckling and crippling each with its margin and case
    if summary.modes.iter().any(|m| m.mode.is_cap()) {
        egui::Grid::new("buckling_modes_grid")
            .striped(true)
            .show(ui, |ui| {
                for head in [
                    tr("Versagensform"),
                    margin_label,
                    "λ",
                    tr("Stelle [m]"),
                    tr("Lastfall"),
                ] {
                    ui.label(RichText::new(head).strong());
                }
                ui.end_row();
                for m in &summary.modes {
                    ui.label(mode_label(m.mode));
                    match m.margin {
                        Some(margin) => {
                            ui.colored_label(
                                super::margin_color(margin_rf(run, margin)),
                                format!("{margin:.3}"),
                            );
                        }
                        None => {
                            ui.label("–");
                        }
                    }
                    ui.label(m.load_factor.map_or("–".into(), |l| format!("{l:.3}")));
                    ui.label(number(Some(m.station_m), 3));
                    ui.label(m.load_case_title.as_deref().unwrap_or("–"));
                    ui.end_row();
                }
            });
    }
    let panels: Vec<_> = run
        .buckling
        .panels
        .iter()
        .filter(|p| p.component == zone.component && p.zone == zone.zone)
        .collect();
    ui.checkbox(
        show_panels,
        trf!(
            "Beulfelder zeigen ({})",
            "Show buckling panels ({})",
            panels.len()
        ),
    );
    if !*show_panels {
        return;
    }
    {
        egui::Grid::new("buckling_panels_grid")
            .striped(true)
            .show(ui, |ui| {
                for head in [
                    tr("Stelle [m]"),
                    tr("b [mm]"),
                    tr("a [mm]"),
                    tr("R [mm]"),
                    tr("Lastfall"),
                    tr("Versagensform"),
                    "λ",
                    tr("λ Platte"),
                    tr("λ Knittern"),
                    tr("λ Crimping"),
                    tr("N_x min [N/mm]"),
                    tr("|N_xy| max [N/mm]"),
                    margin_label,
                ] {
                    ui.strong(head);
                }
                ui.end_row();
                for p in panels {
                    ui.label(format!("{:.3}", p.station_m));
                    ui.label(format!("{:.0}", p.width_mm));
                    ui.label(
                        p.length_mm
                            .map_or_else(|| tr("lang").to_string(), |a| format!("{a:.0}")),
                    );
                    ui.label(number(p.radius_mm, 0));
                    ui.label(p.load_case_title.as_deref().unwrap_or("–"));
                    ui.label(p.mode.map_or("–", mode_label));
                    ui.label(number(p.load_factor, 3));
                    ui.label(number(p.panel_factor, 3));
                    ui.label(number(p.wrinkling_factor, 3));
                    ui.label(number(p.crimping.as_ref().map(|c| c.load_factor), 3));
                    ui.label(number(p.nx_min_n_per_mm, 1));
                    ui.label(number(p.nxy_max_n_per_mm, 1));
                    let text = number(p.margin, 3);
                    let label = ui.colored_label(
                        super::margin_color(p.margin.map(|m| margin_rf(run, m))),
                        if p.converged {
                            text
                        } else {
                            format!("{text} *")
                        },
                    );
                    if !p.notes.is_empty() {
                        label.on_hover_text(p.notes.join("\n"));
                    }
                    ui.end_row();
                }
            });
    }
}

pub(crate) fn zone_label(zone: &ZoneReport, role: HorizontalSurfaceRole) -> String {
    format!(
        "{} – {} ({} {})",
        owner_label(&zone.component, role),
        zone.label.as_deref().unwrap_or(&zone.zone),
        tr("Schale"),
        zone.shell
    )
}

pub(crate) fn number(value: Option<f64>, decimals: usize) -> String {
    value.map_or_else(|| "–".to_string(), |v| format!("{v:.decimals$}"))
}

/// Color of a layer in the sketch: plies by angle, cores grey-yellow.
fn layer_color(dark: bool, angle: Option<f64>) -> Color32 {
    match angle {
        None => {
            if dark {
                Color32::from_rgb(150, 140, 90)
            } else {
                Color32::from_rgb(235, 220, 150)
            }
        }
        Some(a) if a.abs() < 1.0 => Color32::from_rgb(70, 120, 200),
        Some(a) if (a.abs() - 90.0).abs() < 1.0 => Color32::from_rgb(90, 170, 110),
        Some(_) => Color32::from_rgb(200, 110, 60),
    }
}

/// Sketch of the stack: layers from the outside (top) to the inside, the
/// heights proportional to the thickness with a minimum height.
pub(crate) fn sketch(ui: &mut egui::Ui, plies: &[PlyRow]) {
    let (rect, _) = ui.allocate_exact_size(egui::vec2(SKETCH_WIDTH, SKETCH_HEIGHT), Sense::hover());
    let painter = ui.painter_at(rect);
    let dark = ui.visuals().dark_mode;
    let total: f64 = plies.iter().map(|p| p.thickness_mm).sum();
    if total <= 0.0 {
        return;
    }
    let free = SKETCH_HEIGHT - MIN_LAYER_HEIGHT * plies.len() as f32;
    let mut y = rect.top();
    let text = ui.visuals().text_color();
    for ply in plies {
        let h = MIN_LAYER_HEIGHT + free.max(0.0) * (ply.thickness_mm / total) as f32;
        let layer = egui::Rect::from_min_size(
            egui::pos2(rect.left(), y),
            egui::vec2(SKETCH_WIDTH * 0.45, h),
        );
        painter.rect(
            layer,
            0.0,
            layer_color(dark, ply.angle_deg),
            Stroke::new(0.5, text.gamma_multiply(0.5)),
            StrokeKind::Inside,
        );
        let label = match ply.angle_deg {
            Some(a) => format!("{} {a}° × {}", ply.material, number(ply.plies, 1)),
            None => format!("{} {:.1} mm", ply.material, ply.thickness_mm),
        };
        painter.text(
            egui::pos2(layer.right() + 6.0, layer.center().y),
            egui::Align2::LEFT_CENTER,
            label,
            egui::FontId::proportional(11.0),
            text,
        );
        y += h;
    }
}

pub(crate) fn matrix(ui: &mut egui::Ui, id: &str, name: &str, unit: &str, m: &[[f64; 3]; 3]) {
    ui.vertical(|ui| {
        ui.label(RichText::new(format!("{name} [{unit}]")).strong());
        let largest = m.iter().flatten().fold(0.0_f64, |a, v| a.max(v.abs()));
        egui::Grid::new(id).striped(true).show(ui, |ui| {
            for row in m {
                for &v in row {
                    let v = if v.abs() <= MATRIX_NOISE * largest {
                        0.0
                    } else {
                        v
                    };
                    ui.monospace(format!("{v:>11.4e}"));
                }
                ui.end_row();
            }
        });
    });
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    ui.horizontal(|ui| {
        ui.heading(tr("Lagenaufbau"));
        if app
            .project
            .as_ref()
            .is_some_and(|p| !p.built.layup.is_empty())
        {
            ui.toggle_value(&mut app.view_state.layup_edit, tr("Bearbeiten"));
        }
    });
    let edited = app
        .project
        .as_ref()
        .and_then(|p| p.built.layup.get(app.view_state.layup_zone))
        .map(|z| (z.component.clone(), z.zone.clone()));
    if let (true, Some((component, zone))) = (app.view_state.layup_edit, edited) {
        egui::Panel::right("layup_editor")
            .resizable(true)
            .default_size(EDITOR_WIDTH)
            .show(ui, |ui| {
                egui::ScrollArea::both().auto_shrink(false).show(ui, |ui| {
                    super::layup_editor::show(app, ui, &component, &zone);
                });
            });
    }
    let Some(state) = app.project.as_ref() else {
        ui.label(tr("Kein Projekt geöffnet."));
        return;
    };
    let zones = &state.built.layup;
    let run = &state.run;
    let project = &state.built.project;
    let role = project.horizontal_surface_role();
    let mut selected = app.view_state.layup_zone.min(zones.len().saturating_sub(1));
    let mut show_panels = app.view_state.layup_show_panels;
    egui::ScrollArea::both().auto_shrink(false).show(ui, |ui| {
        if zones.is_empty() {
            ui.label(tr(
                "Keine Lagenaufbau-Zonen: die Schalen kommen aus der Werkstoffbibliothek (verschmiert).",
            ));
        } else {
            ui.horizontal(|ui| {
                ui.label(tr("Zone:"));
                egui::ComboBox::from_id_salt("layup_zone")
                    .width(420.0)
                    .selected_text(zone_label(&zones[selected], role))
                    .show_ui(ui, |ui| {
                        for (i, zone) in zones.iter().enumerate() {
                            ui.selectable_value(&mut selected, i, zone_label(zone, role));
                        }
                    });
            });
            let zone = &zones[selected];
            ui.add_space(4.0);
            ui.label(trf!(
                "Stapel {} – {}, Dicke {:.2} mm, Flächenmasse {:.3} kg/m² (bei y = {} m)",
                "Stack {} – {}, thickness {:.2} mm, areal mass {:.3} kg/m² (at y = {} m)",
                zone.stack,
                construction_label(zone.construction),
                zone.thickness_mm,
                zone.areal_mass_kg_per_m2,
                zone.reference_y_m
            ));
            buckling_section(ui, run, zone, &mut show_panels);
            ply_strength_section(ui, run, zone);
            damage_tolerance_section(ui, run, zone);
            ui.add_space(6.0);
            ui.horizontal_top(|ui| {
                sketch(ui, &zone.plies);
                ui.add_space(12.0);
                egui::Grid::new("layup_plies").striped(true).show(ui, |ui| {
                    for head in [tr("Lage"), tr("Werkstoff"), tr("Winkel [°]"), tr("Lagen"), tr("Dicke [mm]"), "LIVT", tr("Lage fest")] {
                        ui.strong(head);
                    }
                    ui.end_row();
                    for (k, ply) in zone.plies.iter().enumerate() {
                        ui.label(format!("{}", k + 1));
                        ui.label(&ply.material);
                        ui.label(number(ply.angle_deg, 1));
                        ui.label(number(ply.plies, 2));
                        ui.label(format!("{:.3}", ply.thickness_mm));
                        ui.label(ply.thickness_distribution.map_or("–".into(), |n| n.to_string()));
                        ui.label(if ply.fixed { tr("ja") } else { "–" });
                        ui.end_row();
                    }
                });
            });
            ui.add_space(6.0);
            ui.label(RichText::new(tr("Steifigkeiten (klassische Laminattheorie)")).strong());
            let abd = &zone.abd;
            ui.label(trf!(
                "verschmiert: E_x = {} MPa, E_y = {} MPa, G_xy = {} MPa, ν_xy = {}; Kopplung |B|/(|A| h) = {:.3}, |A16|/A11 = {:.3}",
                "smeared: E_x = {} MPa, E_y = {} MPa, G_xy = {} MPa, ν_xy = {}; coupling |B|/(|A| h) = {:.3}, |A16|/A11 = {:.3}",
                number(abd.e_x_mpa, 0),
                number(abd.e_y_mpa, 0),
                number(abd.g_xy_mpa, 0),
                number(abd.nu_xy, 3),
                abd.coupling_ratio,
                abd.shear_extension_ratio
            ));
            ui.horizontal_top(|ui| {
                matrix(ui, "abd_a", "A", "N/mm", &abd.a_n_per_mm);
                ui.add_space(10.0);
                matrix(ui, "abd_b", "B", "N", &abd.b_n);
                ui.add_space(10.0);
                matrix(ui, "abd_d", "D", "N mm", &abd.d_n_mm);
            });
        }
        // ---- stiffness targets
        ui.add_space(10.0);
        ui.label(RichText::new(tr("Steifigkeitsziele (sichere Lasten)")).strong());
        if run.stiffness_targets.is_empty() {
            ui.weak(tr("keine Steifigkeitsziele angegeben"));
        } else {
            let margin_label = if run.margin_kind == "mos" { "MoS" } else { "RF" };
            egui::Grid::new("stiffness_targets").striped(true).show(ui, |ui| {
                for head in [tr("Ziel"), tr("Bauteil"), tr("Größe"), tr("Wert"), tr("Grenze"), margin_label, tr("Begründung")] {
                    ui.strong(head);
                }
                ui.end_row();
                for t in &run.stiffness_targets {
                    ui.label(&t.name);
                    ui.label(owner_label(&t.component, role));
                    let (what, value, limit) = match t.kind {
                        StiffnessKind::TipDeflection => (
                            trf!(
                                "Spitzendurchbiegung [m]{}",
                                "tip deflection [m]{}",
                                t.load_case.as_ref().map_or(String::new(), |c| format!(" – {c}"))
                            ),
                            number(t.value, 4),
                            format!("≤ {}", t.limit),
                        ),
                        StiffnessKind::TorsionalStiffness => (
                            trf!(
                                "GJ [N m²] bei {} m",
                                "GJ [N m²] at {} m",
                                t.station_m.unwrap_or(0.0)
                            ),
                            number(t.value, 0),
                            format!("≥ {}", t.limit),
                        ),
                    };
                    ui.label(what);
                    ui.label(value);
                    ui.label(limit);
                    ui.colored_label(super::margin_color(t.ratio), number(t.margin, 3))
                        .on_hover_text(t.note.clone().unwrap_or_default());
                    ui.label(t.reason.clone().unwrap_or_default());
                    ui.end_row();
                }
            });
        }
        // ---- ribs and frames
        ui.add_space(10.0);
        ui.label(RichText::new(tr("Rippen und Spante")).strong());
        let c = &project.components;
        let ribs = |ui: &mut egui::Ui, name: &str, ribs: &[mulabit_core::project::Rib]| {
            if !ribs.is_empty() {
                let list: Vec<String> = ribs
                    .iter()
                    .map(|r| match &r.label {
                        Some(l) => format!("{} ({l})", r.y_m),
                        None => format!("{}", r.y_m),
                    })
                    .collect();
                ui.label(trf!("{}: Rippen bei y = {} m", "{}: ribs at y = {} m", name, list.join(", ")));
            }
        };
        ribs(ui, tr("Flügel"), &c.wing.ribs);
        if let Some(t) = &c.horizontal_tail {
            ribs(ui, tr(t.role.label()), &t.ribs);
        }
        if let Some(f) = &c.vertical_tail {
            ribs(ui, tr("Seitenleitwerk"), &f.ribs);
        }
        if let Some(fuselage) = c.fuselage.as_ref().filter(|f| !f.frames.is_empty()) {
            egui::Grid::new("frames").striped(true).show(ui, |ui| {
                for head in [tr("Spant"), "x [m]", tr("Zweck"), tr("trägt")] {
                    ui.strong(head);
                }
                ui.end_row();
                for frame in &fuselage.frames {
                    ui.label(frame.label.as_deref().unwrap_or(&frame.name));
                    ui.label(format!("{:.3}", frame.x_m));
                    ui.label(tr(frame.purpose.label()));
                    ui.label(frame.carries.join(", "));
                    ui.end_row();
                }
            });
        }
        if !zones.is_empty() {
            zones_table(ui, zones, run, role, &mut selected);
        }
    });
    app.view_state.layup_zone = selected;
    app.view_state.layup_show_panels = show_panels;
}

/// Table of all zones; a click selects the zone.
fn zones_table(
    ui: &mut egui::Ui,
    zones: &[ZoneReport],
    run: &ProjectRun,
    role: HorizontalSurfaceRole,
    selected: &mut usize,
) {
    ui.add_space(10.0);
    ui.label(RichText::new(tr("Alle Zonen")).strong());
    egui::Grid::new("layup_zones").striped(true).show(ui, |ui| {
        for head in [
            tr("Bauteil"),
            tr("Zone"),
            tr("Stapel"),
            tr("Bauweise"),
            tr("Dicke [mm]"),
            "kg/m²",
            "E_x [MPa]",
            "G_xy [MPa]",
            if run.margin_kind == "mos" {
                tr("Beulen MoS")
            } else {
                tr("Beulen RF")
            },
        ] {
            ui.strong(head);
        }
        ui.end_row();
        for (i, z) in zones.iter().enumerate() {
            if ui
                .selectable_label(i == *selected, owner_label(&z.component, role))
                .clicked()
            {
                *selected = i;
            }
            ui.label(z.label.as_deref().unwrap_or(&z.zone));
            ui.label(&z.stack);
            ui.label(construction_label(z.construction));
            ui.label(format!("{:.2}", z.thickness_mm));
            ui.label(format!("{:.3}", z.areal_mass_kg_per_m2));
            ui.label(number(z.abd.e_x_mpa, 0));
            ui.label(number(z.abd.g_xy_mpa, 0));
            match zone_buckling(&run.buckling, z).and_then(|b| b.margin) {
                Some(margin) => {
                    ui.colored_label(
                        super::margin_color(margin_rf(run, margin)),
                        format!("{margin:.3}"),
                    );
                }
                None => {
                    ui.weak("–");
                }
            }
            ui.end_row();
        }
    });
}
