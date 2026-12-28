//! Cross-section at a station: profile (PROF) scaled to the local chord,
//! shells colored by laminate (SCHA) between the EINT boundaries, wall
//! thickness from the layer stack (LIVT thicknesses at y, e.g. spar caps),
//! webs (STEG), cell numbers. Hover over a shell/web -> layer stack.
//!
//! What is drawn is a [`SectionDrawing`] from a [`SectionSource`]: at
//! computed STRT stations the exact segment stream of the core
//! ([`CoreSource`]) with stress/margin (RF/MoS) coloring, centroid, shear
//! centre, principal axes, cell flows, design load case and safety factor;
//! otherwise the marked preview ([`PreviewSource`]).

use super::canvas::{self, Hit};
use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::section::{
    color_scale, overlay_range, CellFlow, CoreSource, Overlay, PreviewSource, SectionDrawing,
    SectionSource, StressUnit,
};
use crate::trf;
use egui::RichText;
use egui_plot::{Legend, Line, Plot, PlotPoint, PlotPoints};
use mulabit_core::consts::KN_M2_PER_N_CM2;
use mulabit_core::input::structure::{LayerThickness, SectionState, StrtStation};
use mulabit_core::section::station_input::SectionMode;
use mulabit_core::strength::{ReserveFactors, StrengthParams};
use mulabit_core::tolerance::SAME_POSITION_M;

/// Selection in the cross-section.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SectionKey {
    /// index into `SectionDrawing::shells`
    Shell(usize),
    /// web (STEG) number
    Web(usize),
    /// index into `SectionDrawing::segments` (core)
    Segment(usize),
}

/// [N] per [kN].
const N_PER_KN: f64 = 1.0e3;
/// Percent per unit.
const PERCENT: f64 = 100.0;
/// Number of color steps of the overlay color bar [-] (layout).
const COLOR_BAR_STEPS: usize = 32;

/// Number of color steps along one segment (graded overlay fill) [-]
/// (layout; more steps cost more triangles per frame).
const SEGMENT_GRADIENT_STEPS: usize = 8;

/// Lower bound of the total laminate thickness for the bar widths [mm]
/// (only avoids a division by zero for an empty laminate).
const MIN_TOTAL_THICKNESS_MM: f64 = 1e-9;

fn color32(rgb: [u8; 3]) -> egui::Color32 {
    egui::Color32::from_rgb(rgb[0], rgb[1], rgb[2])
}

/// Color of an overlay value. For [`Overlay::Margin`] `value` is the
/// combined limit stress ratio; it is coloured by its reserve factor
/// RF = 1 / (j · ratio) in the bands of [`super::margin_color`].
fn overlay_color(value: f64, range: f64, overlay: Overlay, safety_factor: f64) -> egui::Color32 {
    if overlay == Overlay::Margin {
        let reserve_factor = if value > 0.0 {
            1.0 / (safety_factor * value)
        } else {
            f64::INFINITY
        };
        return super::margin_color(reserve_factor);
    }
    color32(color_scale(value / range, overlay.signed()))
}

/// Colour of the margin colour bar at t in 0..1 (RF over
/// [`super::MARGIN_BAR_RF_RANGE`]: red, yellow, green thirds).
fn margin_bar_color(t: f64) -> egui::Color32 {
    let (low, high) = super::MARGIN_BAR_RF_RANGE;
    super::margin_color(low + t * (high - low))
}

/// End labels of the margin colour bar ("< 1.00" / "> 1.25" in RF, or the
/// same limits as MoS); the yellow middle band lies between them.
fn margin_bar_labels(strength_params: &StrengthParams) -> (String, String) {
    (
        format!(
            "< {:.2}",
            strength_params.margin_from_rf(super::MARGIN_RF_ADEQUATE)
        ),
        format!(
            "> {:.2}",
            strength_params.margin_from_rf(super::MARGIN_RF_TIGHT_MAX)
        ),
    )
}

/// Title of the margin colour bar.
fn margin_bar_title(strength_params: &StrengthParams) -> String {
    trf!(
        "{} (j = {}) · grau: ∞ (unbelastet / ohne zul. Spannung)",
        "{} (j = {}) · grey: ∞ (unloaded / no allowable stress)",
        strength_params.margin.label(),
        strength_params.safety_factor
    )
}

/// Title of the buckling colour bar (`empty`: no panel at this station).
fn buckling_bar_title(strength_params: &StrengthParams, empty: bool) -> String {
    if empty {
        tr("Beulen: keine Beulfelder an dieser Stelle (nur Projekt-Decks mit Lagenaufbau)").into()
    } else {
        trf!(
            "Beulen {} (Sandwich λ/j, monolithisch λ) · grau: kein Beulfeld / nicht kritisch",
            "Buckling {} (sandwich λ/j, solid λ) · grey: no panel / not critical",
            strength_params.margin.label()
        )
    }
}

/// Value for display (stresses in the chosen unit).
fn overlay_display_value(value: f64, overlay: Overlay, unit: StressUnit) -> f64 {
    if overlay.unitless() {
        value
    } else {
        unit.from_n_per_cm2(value)
    }
}

/// Value range of the color scale: [-range, range] for signed overlays,
/// [0, range] otherwise.
fn overlay_limits(overlay: Overlay, range: f64) -> (f64, f64) {
    if overlay.signed() {
        (-range, range)
    } else {
        (0.0, range)
    }
}

/// Color bar with end values.
fn legend_bar(
    ui: &mut egui::Ui,
    overlay: Overlay,
    range: f64,
    unit: StressUnit,
    strength_params: &StrengthParams,
) {
    if matches!(overlay, Overlay::Margin | Overlay::Buckling) {
        let (low, high) = margin_bar_labels(strength_params);
        ui.label(if overlay == Overlay::Buckling {
            buckling_bar_title(strength_params, false)
        } else {
            margin_bar_title(strength_params)
        });
        ui.horizontal(|ui| {
            ui.monospace(format!("{low:>9}"));
            let (response, painter) =
                ui.allocate_painter(egui::vec2(160.0, 12.0), egui::Sense::hover());
            let n = COLOR_BAR_STEPS;
            for i in 0..n {
                let step_width = response.rect.width() / n as f32;
                let x_left = response.rect.left() + i as f32 * step_width;
                painter.rect_filled(
                    egui::Rect::from_min_size(
                        egui::pos2(x_left, response.rect.top()),
                        egui::vec2(step_width + 0.5, response.rect.height()),
                    ),
                    0.0,
                    margin_bar_color((i as f64 + 0.5) / n as f64),
                );
            }
            ui.monospace(high);
        });
        return;
    }
    let (low, high) = overlay_limits(overlay, range);
    let unit_label = if overlay.unitless() { "" } else { unit.label() };
    ui.horizontal(|ui| {
        ui.monospace(format!(
            "{:>9.3}",
            overlay_display_value(low, overlay, unit)
        ));
        let (response, painter) =
            ui.allocate_painter(egui::vec2(160.0, 12.0), egui::Sense::hover());
        let n = COLOR_BAR_STEPS;
        for i in 0..n {
            let t_left = i as f32 / n as f32;
            let x_left = response.rect.left() + t_left * response.rect.width();
            let step_width = response.rect.width() / n as f32;
            let t = (i as f64 + 0.5) / n as f64;
            let value = low + (high - low) * t;
            painter.rect_filled(
                egui::Rect::from_min_size(
                    egui::pos2(x_left, response.rect.top()),
                    egui::vec2(step_width + 0.5, response.rect.height()),
                ),
                0.0,
                overlay_color(value, range, overlay, strength_params.safety_factor),
            );
        }
        ui.monospace(format!(
            "{:<9.3} {unit_label}",
            overlay_display_value(high, overlay, unit)
        ));
    });
}

/// Layer stack of a laminate as a small table with bars.
pub fn layer_table(ui: &mut egui::Ui, state: &SectionState, laminate: i32, y: f64) {
    let dark = ui.visuals().dark_mode;
    let Some(lam) = state.laminates.get(&(laminate.unsigned_abs() as usize)) else {
        ui.weak(trf!(
            "Laminat {laminate}: keine SCHA-Karte",
            "Laminate {laminate}: no SCHA card"
        ));
        return;
    };
    ui.label(
        RichText::new(trf!(
            "Laminat {} – {}",
            "Laminate {} – {}",
            lam.number,
            lam.comment
        ))
        .strong(),
    );
    let total_mm = state
        .laminate_thickness_mm(laminate, y)
        .max(MIN_TOTAL_THICKNESS_MM);
    egui::Grid::new(("lagen", laminate))
        .striped(true)
        .show(ui, |ui| {
            ui.weak(tr("Werkstoff"));
            ui.weak("t [mm]");
            ui.weak("");
            ui.end_row();
            for layer in &lam.layers {
                let thickness_mm = state.layer_thickness_mm(layer, y);
                let name = state.material(layer.material).map_or_else(
                    || format!("{} (?)", layer.material),
                    |m| format!("{:2} {}", m.number, m.name),
                );
                ui.horizontal(|ui| {
                    let (response, painter) =
                        ui.allocate_painter(egui::vec2(10.0, 10.0), egui::Sense::hover());
                    painter.rect_filled(
                        response.rect,
                        1.0,
                        super::entity_fill(dark, layer.material as i64),
                    );
                    ui.label(name);
                });
                let source = match layer.thickness {
                    LayerThickness::Mm(_) => String::new(),
                    LayerThickness::Livt(n) => format!(" (LIVT {n})"),
                };
                ui.monospace(format!("{thickness_mm:7.3}{source}"));
                let (response, painter) =
                    ui.allocate_painter(egui::vec2(80.0, 8.0), egui::Sense::hover());
                let bar_width =
                    (thickness_mm / total_mm).clamp(0.0, 1.0) as f32 * response.rect.width();
                painter.rect_filled(
                    egui::Rect::from_min_size(
                        response.rect.min,
                        egui::vec2(bar_width, response.rect.height()),
                    ),
                    1.0,
                    super::entity_fill(dark, layer.material as i64),
                );
                ui.end_row();
            }
            ui.strong(tr("Summe"));
            ui.monospace(format!("{:7.3}", state.laminate_thickness_mm(laminate, y)));
            ui.end_row();
        });
}

/// Chord at y as in the cross-section part of the core.
fn chord_at(app: &MulabitApp, y: f64) -> Option<f64> {
    app.planform().map(|p| p.chord_m(y))
}

/// Computed core station for the card value y: a STRT station, or with
/// `section_fuselage` a RUMP card (x_R), there the horizontal (superposed)
/// or, on request, the vertical run.
fn core_station(app: &MulabitApp, y: f64) -> Option<usize> {
    let wanted = if !app.view_state.section_fuselage {
        SectionMode::Wing
    } else if app.view_state.section_fuselage_vertical {
        SectionMode::Vertical
    } else {
        SectionMode::Horizontal
    };
    app.sections
        .iter()
        .position(|s| s.input.mode == wanted && (s.card_value_m - y).abs() < SAME_POSITION_M)
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let structure = app.input.structure.clone();
    let stations = structure.stations();
    let half_span_m = app
        .geometry
        .as_ref()
        .map(|g| g.half_span_m)
        .or(app.input.planform.as_ref().map(|p| p.half_span_m))
        .unwrap_or(1.0);
    if structure.strt_cards.is_empty()
        && structure.final_state.profile.is_none()
        && app.rump_results.is_empty()
    {
        ui.heading(tr("Querschnitt"));
        ui.label(tr(
            "Keine Querschnittskarten (PROF/SCHA/EINT/STEG/STRT bzw. RUMP) in dieser Datei.",
        ));
        return;
    }
    let fuselage = app.view_state.section_fuselage;
    let core = core_station(app, app.view_state.section_y_m);
    let core_ok = core.is_some_and(|i| app.sections[i].result.is_ok());
    // ---- control bar ----
    ui.horizontal_wrapped(|ui| {
        let dark = ui.visuals().dark_mode;
        if core_ok {
            ui.label(RichText::new(tr("Segmentstrom des Kerns")).strong())
                .on_hover_text(tr("Exakte Segmentbildung (Konturlauf des Originalprogramms) mit Spannungen und Festigkeit aus der Rechnung."));
        } else {
            let reason = match core {
                Some(i) => trf!(
                    "Kern: Station nicht berechenbar ({})",
                    "Core: station cannot be computed ({})",
                    app.sections[i]
                        .result
                        .as_ref()
                        .err()
                        .map(|e| e.to_string())
                        .unwrap_or_default()
                ),
                None if app.sections.is_empty() => tr("keine Rechnung mit Querschnitten").to_string(),
                None => tr("keine gerechnete STRT-Station").to_string(),
            };
            ui.label(
                RichText::new(tr("VORSCHAU"))
                    .strong()
                    .color(super::status_warning(dark)),
            )
            .on_hover_text(trf!("Schalen/Stege aus den Karten konstruiert (Profil, EINT-Grenzen, STEG-Lagen, Lagendicken), nicht die Segmentbildung des Originalprogramms. Grund: {reason}.", "Shells/webs constructed from the cards (profile, EINT boundaries, STEG positions, ply thicknesses), not the segment generation of the original. Reason: {reason}."));
            ui.weak(reason);
        }
        ui.separator();
        ui.label(tr("Station:"));
        let current = stations
            .iter()
            .position(|station| {
                (station.y_m - app.view_state.section_y_m).abs() < SAME_POSITION_M
            })
            .filter(|_| !fuselage);
        let current_rump = app
            .rump_results
            .iter()
            .position(|r| (r.card.x_m - app.view_state.section_y_m).abs() < SAME_POSITION_M)
            .filter(|_| fuselage);
        let selected_text = match (current, current_rump) {
            (Some(i), _) => format!("STRT {:.3} m", stations[i].y_m),
            (None, Some(k)) => format!("RUMP x = {:.3} m", app.rump_results[k].card.x_m),
            _ => tr("frei (Schieber)").into(),
        };
        egui::ComboBox::from_id_salt("qs_strt")
            .selected_text(selected_text)
            .show_ui(ui, |ui| {
                for (k, rump) in app.rump_results.iter().enumerate() {
                    if ui
                        .selectable_label(
                            current_rump == Some(k),
                            trf!(
                                "Rumpf x = {:.3} m (RUMP, Z. {})",
                                "Fuselage x = {:.3} m (RUMP, l. {})",
                                rump.card.x_m, rump.card.line
                            ),
                        )
                        .clicked()
                    {
                        app.view_state.section_y_m = rump.card.x_m;
                        app.view_state.section_fuselage = true;
                    }
                }
                for (i, &StrtStation { card, y_m: y, .. }) in stations.iter().enumerate() {
                    if ui
                        .selectable_label(
                            current == Some(i),
                            trf!(
                                "y = {y:.3} m (Karte {}, Z. {})",
                                "y = {y:.3} m (card {}, l. {})",
                                card + 1,
                                structure.strt_cards[card].line + 1
                            ),
                        )
                        .clicked()
                    {
                        app.view_state.section_y_m = y;
                        app.view_state.section_fuselage = false;
                    }
                }
            });
        if let Some(i) = current {
            if ui.small_button("<").clicked() && i > 0 {
                app.view_state.section_y_m = stations[i - 1].y_m;
            }
            if ui.small_button(">").clicked() && i + 1 < stations.len() {
                app.view_state.section_y_m = stations[i + 1].y_m;
            }
        }
        if let Some(k) = current_rump {
            if ui.small_button("<").clicked() && k > 0 {
                app.view_state.section_y_m = app.rump_results[k - 1].card.x_m;
            }
            if ui.small_button(">").clicked() && k + 1 < app.rump_results.len() {
                app.view_state.section_y_m = app.rump_results[k + 1].card.x_m;
            }
            ui.selectable_value(
                &mut app.view_state.section_fuselage_vertical,
                false,
                tr("horizontal (überlagert)"),
            )
            .on_hover_text(tr("zweiter Lauf der RUMP-Karte: horizontale Lastfälle, überlagert mit den Verhältnissen des vertikalen Laufs (Design-Lastfälle)"));
            ui.selectable_value(&mut app.view_state.section_fuselage_vertical, true, tr("vertikal"))
                .on_hover_text(tr("erster Lauf der RUMP-Karte: vertikale Lastfälle (MT = 0)"));
        }
        if !fuselage || !stations.is_empty() {
            let before = app.view_state.section_y_m;
            ui.add(
                egui::Slider::new(&mut app.view_state.section_y_m, 0.0..=half_span_m)
                    .text("y [m]")
                    .max_decimals(3),
            );
            if app.view_state.section_y_m != before {
                app.view_state.section_fuselage = false;
            }
        }
        ui.add(
            egui::Slider::new(
                &mut app.view_state.section_thickness_exaggeration,
                1.0..=20.0,
            )
            .logarithmic(true)
            .text(tr("Dicke ×")),
        )
        .on_hover_text(tr("Überhöhung der Wand- und Stegdicken (nur Darstellung)"));
        if core_ok {
            ui.separator();
            let margin = app.strength_params().margin;
            egui::ComboBox::from_id_salt("qs_overlay")
                .selected_text(app.view_state.section_overlay.label(margin))
                .show_ui(ui, |ui| {
                    for overlay in Overlay::ALL {
                        ui.selectable_value(
                            &mut app.view_state.section_overlay,
                            overlay,
                            overlay.label(margin),
                        );
                    }
                });
            if app.view_state.section_overlay.signed() {
                for unit in [StressUnit::NPerCm2, StressUnit::MPa] {
                    ui.selectable_value(
                        &mut app.view_state.section_stress_unit,
                        unit,
                        unit.label(),
                    );
                }
            }
            ui.checkbox(
                &mut app.view_state.section_show_markers,
                tr("S / SM / Hauptachsen / Zellflüsse"),
            );
        }
    });
    let y = app.view_state.section_y_m;
    let state = structure.state_at(y).clone();
    if let Some(i) = core.filter(|_| core_ok) {
        show_core(app, ui, i, &state);
        return;
    }
    if fuselage {
        ui.label(tr("RUMP-Querschnitt nicht gerechnet (Diagnosen prüfen)."));
        return;
    }
    let Some(chord_m) = chord_at(app, y) else {
        ui.label(tr("Keine Tiefe: UMR-Karte fehlt."));
        return;
    };
    let source = PreviewSource { state: &state };
    let drawing: SectionDrawing =
        match source.build(y, chord_m, app.view_state.section_thickness_exaggeration) {
            Ok(drawing) => drawing,
            Err(e) => {
                ui.colored_label(super::status_critical(ui.visuals().dark_mode), e);
                return;
            }
        };
    let dark = ui.visuals().dark_mode;
    let laminate_lines: Vec<(i32, usize)> = state
        .laminates
        .values()
        .map(|l| (l.number as i32, l.line))
        .collect();
    let laminate_line = |laminate: i32| {
        laminate_lines
            .iter()
            .find(|x| x.0 == laminate.abs())
            .map(|x| x.1)
    };

    // ---- table on the right ----
    let mut table_click = None;
    let mut jump = None;
    egui::Panel::right("qs_tab")
        .resizable(true)
        .default_size(320.0)
        .show(ui, |ui| {
            ui.label(trf!(
                "y = {y:.3} m   T = {chord_m:.4} m   Profil {}",
                "y = {y:.3} m   c = {chord_m:.4} m   profile {}",
                drawing.profile
            ));
            if !drawing.notes.is_empty() {
                for note in &drawing.notes {
                    ui.colored_label(super::status_warning(dark), note);
                }
            }
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.strong(tr("Schalen (EINT-Abschnitte)"));
                egui::Grid::new("qs_shells").striped(true).show(ui, |ui| {
                    for header in ["k", tr("Lam."), tr("Seite"), "x [cm]", "t [mm]"] {
                        ui.weak(header);
                    }
                    ui.end_row();
                    for (i, shell) in drawing.shells.iter().enumerate() {
                        let selected =
                            app.view_state.section_selection == Some(SectionKey::Shell(i));
                        let response =
                            ui.selectable_label(selected, shell.eint_segment.to_string());
                        if selected && app.view_state.scroll_to_selection {
                            response.scroll_to_me(Some(egui::Align::Center));
                        }
                        ui.horizontal(|ui| {
                            let (swatch, painter) =
                                ui.allocate_painter(egui::vec2(10.0, 10.0), egui::Sense::hover());
                            painter.rect_filled(
                                swatch.rect,
                                1.0,
                                super::entity_fill(dark, shell.laminate as i64),
                            );
                            ui.label(shell.laminate.to_string());
                        });
                        ui.label(tr(shell.side.label()));
                        let (x_min, x_max) = shell.x_range();
                        ui.monospace(format!("{x_min:6.1}–{x_max:6.1}"));
                        ui.monospace(format!("{:6.2}", shell.thickness_mm));
                        ui.end_row();
                        if response.clicked() {
                            table_click = Some(SectionKey::Shell(i));
                        }
                        if response.double_clicked() {
                            jump = state.eint_segments.get(&shell.eint_segment).map(|b| b.line);
                        }
                    }
                });
                ui.add_space(6.0);
                ui.strong(tr("Stege"));
                egui::Grid::new("qs_webs").striped(true).show(ui, |ui| {
                    for header in [tr("Nr"), tr("Lam."), tr("x oben/unten [cm]"), "t [mm]"] {
                        ui.weak(header);
                    }
                    ui.end_row();
                    for web in &drawing.webs {
                        let selected =
                            app.view_state.section_selection == Some(SectionKey::Web(web.number));
                        let response = ui.selectable_label(selected, web.number.to_string());
                        ui.label(web.laminate.to_string());
                        ui.monospace(format!("{:6.1} / {:6.1}", web.top[0], web.bottom[0]));
                        ui.monospace(format!("{:6.2}", web.thickness_mm));
                        ui.end_row();
                        if response.clicked() {
                            table_click = Some(SectionKey::Web(web.number));
                        }
                        if response.double_clicked() {
                            jump = state.webs.get(&web.number).map(|x| x.line);
                        }
                    }
                });
                if let Some(key) = app.view_state.section_selection {
                    ui.add_space(6.0);
                    ui.separator();
                    let laminate = match key {
                        SectionKey::Shell(i) => drawing.shells.get(i).map(|s| s.laminate),
                        SectionKey::Web(n) => drawing
                            .webs
                            .iter()
                            .find(|w| w.number == n)
                            .map(|w| w.laminate),
                        SectionKey::Segment(_) => None,
                    };
                    if let Some(laminate) = laminate {
                        layer_table(ui, &state, laminate, y);
                    }
                }
            });
        });
    app.view_state.scroll_to_selection = false;

    // ---- drawing ----
    let mut hits: Vec<Hit<SectionKey>> = Vec::new();
    for (i, shell) in drawing.shells.iter().enumerate() {
        let (x_min, x_max) = shell.x_range();
        hits.push(Hit::area(
            SectionKey::Shell(i),
            shell.ring(),
            trf!(
                "Schale EINT {} – Laminat {} ({})\nx = {x_min:.1} … {x_max:.1} cm, t = {:.2} mm",
                "Shell EINT {} – laminate {} ({})\nx = {x_min:.1} … {x_max:.1} cm, t = {:.2} mm",
                shell.eint_segment,
                shell.laminate,
                tr(shell.side.label()),
                shell.thickness_mm
            ),
            laminate_line(shell.laminate),
        ));
    }
    for web in &drawing.webs {
        let quad = web.quad(drawing.thickness_exaggeration);
        hits.push(Hit::area(
            SectionKey::Web(web.number),
            quad.to_vec(),
            trf!(
                "Steg {} – Laminat {}\nx = {:.1} cm (oben) / {:.1} cm (unten), t = {:.2} mm",
                "Web {} – laminate {}\nx = {:.1} cm (upper) / {:.1} cm (lower), t = {:.2} mm",
                web.number,
                web.laminate,
                web.top[0],
                web.bottom[0],
                web.thickness_mm
            ),
            state.webs.get(&web.number).map(|x| x.line),
        ));
    }
    let text_color = ui.visuals().text_color();
    let weak = ui.visuals().weak_text_color();
    let response = Plot::new("querschnitt")
        .data_aspect(1.0)
        .legend(Legend::default())
        .show_x(false)
        .show_y(false)
        .x_axis_label(tr("x [cm] ab Vorderkante"))
        .y_axis_label("z [cm]")
        .show(ui, |plot_ui| {
            plot_ui.line(
                Line::new(tr("Profilkontur"), PlotPoints::new(drawing.contour.clone()))
                    .allow_band(false)
                    .color(weak)
                    .width(1.0)
                    .allow_hover(false),
            );
            // legend: laminates
            let mut seen: Vec<i32> = Vec::new();
            for laminate in drawing
                .shells
                .iter()
                .map(|s| s.laminate)
                .chain(drawing.webs.iter().map(|w| w.laminate))
            {
                if !seen.contains(&laminate) {
                    seen.push(laminate);
                }
            }
            seen.sort_by_key(|l| l.abs());
            for laminate in seen {
                plot_ui.line(
                    Line::new(
                        trf!("Laminat {:2}", "Laminate {:2}", laminate.abs()),
                        PlotPoints::new(vec![[0.0, 0.0]]),
                    )
                    .allow_band(false)
                    .color(super::entity_fill(dark, laminate.abs() as i64))
                    .width(6.0)
                    .allow_hover(false),
                );
            }
        });
    let painter = canvas::plot_painter(ui, &response);
    let transform = &response.transform;
    for shell in &drawing.shells {
        canvas::fill_strip(
            &painter,
            transform,
            &shell.outer,
            &shell.inner,
            super::entity_fill(dark, shell.laminate as i64),
        );
        canvas::polyline(
            &painter,
            transform,
            &shell.outer,
            egui::Stroke::new(1.0, super::entity_color(dark, shell.laminate as i64)),
        );
    }
    for web in &drawing.webs {
        let quad = web.quad(drawing.thickness_exaggeration);
        canvas::fill_strip(
            &painter,
            transform,
            &[quad[0], quad[1]],
            &[quad[3], quad[2]],
            super::entity_fill(dark, web.laminate.abs() as i64),
        );
        canvas::polyline(
            &painter,
            transform,
            &[web.top, web.bottom],
            egui::Stroke::new(1.0, super::entity_color(dark, web.laminate.abs() as i64)),
        );
    }
    // cell numbers above the fills
    for cell in &drawing.cells {
        let screen_pos =
            transform.position_from_point(&PlotPoint::new(cell.position[0], cell.position[1]));
        painter.text(
            screen_pos,
            egui::Align2::CENTER_CENTER,
            trf!("Zelle {}", "Cell {}", cell.number),
            egui::FontId::proportional(13.0),
            text_color,
        );
    }
    // mark the section boundaries
    for shell in &drawing.shells {
        if let (Some(outer), Some(inner)) = (shell.outer.last(), shell.inner.last()) {
            canvas::polyline(
                &painter,
                transform,
                &[*outer, *inner],
                egui::Stroke::new(1.0, text_color),
            );
        }
    }
    if let Some(key) = app.view_state.section_selection {
        if let Some(hit) = hits.iter().find(|h| h.key == key) {
            let mut points = hit.points.clone();
            points.push(points[0]);
            canvas::polyline(
                &painter,
                transform,
                &points,
                egui::Stroke::new(2.5, super::select_color(ui)),
            );
        }
    }
    let laminate_of = |key: &SectionKey| match *key {
        SectionKey::Shell(i) => drawing.shells.get(i).map(|s| s.laminate),
        SectionKey::Web(n) => drawing
            .webs
            .iter()
            .find(|w| w.number == n)
            .map(|w| w.laminate),
        SectionKey::Segment(_) => None,
    };
    let interaction = canvas::interact(&hits, &response, |ui, key| {
        if let Some(laminate) = laminate_of(key) {
            ui.separator();
            layer_table(ui, &state, laminate, y);
        }
    });
    if let Some(key) = interaction.clicked.or(table_click) {
        app.view_state.section_selection = Some(key);
        app.view_state.scroll_to_selection = interaction.clicked.is_some();
    }
    if let Some(line) = interaction.jump_line.or(jump) {
        app.jump_to_line(line);
    }
}

/// Exact cross-section (core) with overlays.
/// Values of a section with an opening: canopy (side walls as a couple) or
/// window row (lower shell and roof); nothing for a closed section.
fn opening_values(ui: &mut egui::Ui, analysis: &crate::section::Analysis) {
    if analysis.cutout_walls.is_none() && analysis.window_bay.is_none() {
        return;
    }
    ui.add_space(6.0);
    ui.strong(tr("Ausschnitt"));
    egui::Grid::new("qs_opening").striped(true).show(ui, |ui| {
        let mut row = |label: &str, value: String| {
            ui.label(label);
            ui.monospace(value);
            ui.end_row();
        };
        if let Some(walls) = &analysis.cutout_walls {
            row(
                tr("Feldlänge zwischen den Spanten"),
                format!("{:.3} m", walls.length_m),
            );
            row(
                tr("Abstand der Seitenwände b"),
                format!("{:.3} m", walls.width_m),
            );
            row(
                tr("Kräftepaar je Wand MT/b"),
                format!(
                    "{:.0} N",
                    (analysis.torsion_moment_n_m * walls.force_per_torque_per_m()).abs()
                ),
            );
            row(
                tr("Ersatz-Torsionssteifigkeit"),
                format!("{:.1} kN·m²", walls.torsional_stiffness_n_m2 / N_PER_KN),
            );
        }
        if let Some(window) = &analysis.window_bay {
            row(
                tr("Verbund Dach/Unterschale"),
                format!("{:.0} %", PERCENT * window.interaction),
            );
            row(
                tr("EI wirksam / voller Querschnitt"),
                format!(
                    "{:.1} / {:.1} kN·m²",
                    window.effective_bending_stiffness_n_m2 / N_PER_KN,
                    window.full_bending_stiffness_n_m2 / N_PER_KN
                ),
            );
        }
    });
    ui.weak(tr("sichere Lasten (limit loads)"));
}

fn show_core(app: &mut MulabitApp, ui: &mut egui::Ui, station_index: usize, state: &SectionState) {
    let dark = ui.visuals().dark_mode;
    let station = app.sections[station_index].clone();
    let fuselage_station = station.input.mode != SectionMode::Wing;
    let axis_letter = if fuselage_station { "x" } else { "y" };
    let strength_params = app.strength_params();
    let kind = strength_params.margin;
    let no_margin = if station.input.mode == SectionMode::Vertical {
        trf!(
            "vertikaler Lauf: kein {} (wie Listing) – siehe horizontalen (überlagerten) Lauf",
            "vertical run: no {} (as in the listing) – see the horizontal (superposed) run",
            kind.label()
        )
    } else {
        trf!(
            "kein {} (zulässige Spannungen fehlen: nicht ausgewertet)",
            "no {} (allowable stresses missing: not evaluated)",
            kind.label()
        )
    };
    let station_factors =
        station.result.as_ref().ok().and_then(|s| {
            mulabit_core::strength::station_reserve_factors(&s.stress, &strength_params)
        });
    let source = CoreSource {
        station: &station,
        state,
    };
    let drawing = match source.build(
        app.view_state.section_y_m,
        0.0,
        app.view_state.section_thickness_exaggeration,
    ) {
        Ok(drawing) => drawing,
        Err(e) => {
            ui.colored_label(super::status_critical(dark), e);
            return;
        }
    };
    let Some(analysis) = drawing.analysis.clone() else {
        return;
    };
    let overlay = app.view_state.section_overlay;
    let unit = app.view_state.section_stress_unit;
    let range = overlay_range(&drawing.segments, overlay);
    let y = analysis.y_m;
    // buckling panels of the project run at this station (project decks)
    let buckling_panels = app
        .project
        .as_ref()
        .map(|p| p.active_buckling_panels(y))
        .unwrap_or_default();
    let panel_of = |index: usize| buckling_panels.iter().find(|p| p.contains_segment(index));
    let buckling_color = |index: usize| {
        super::margin_color(
            panel_of(index).and_then(|p| p.reserve_factor(strength_params.safety_factor)),
        )
    };
    let format_stress = |v: f64| format!("{:.1}", unit.from_n_per_cm2(v));
    let stress_unit = unit.label();
    let j = strength_params.safety_factor;

    // ---- table on the right ----
    let mut table_click = None;
    egui::Panel::right("qs_core_tab")
        .resizable(true)
        .default_size(380.0)
        .show(ui, |ui| {
            let header = match station.input.mode {
                SectionMode::Wing => trf!(
                    "y = {y:.3} m   T = {:.4} m   F = {:.5}   Profil {}",
                    "y = {y:.3} m   c = {:.4} m   F = {:.5}   profile {}",
                    analysis.chord_m,
                    analysis.x_factor,
                    drawing.profile
                ),
                mode => trf!(
                    "Rumpf x_R = {:.3} m, Schnitt x = {y:.3} m   Breite 2a = {:.4} m   Lauf {}",
                    "Fuselage x_R = {:.3} m, section x = {y:.3} m   width 2a = {:.4} m   run {}",
                    station.card_value_m,
                    analysis.chord_m,
                    if mode == SectionMode::Vertical {
                        tr("vertikal")
                    } else {
                        tr("horizontal (überlagert)")
                    }
                ),
            };
            ui.label(RichText::new(header).strong());
            ui.label(trf!(
                "MX = {:.0} N·m (LF {})   Q = {:.1} N (LF {})   MT = {:.1} N·m (LF {})",
                "MX = {:.0} N·m (LC {})   Q = {:.1} N (LC {})   MT = {:.1} N·m (LC {})",
                analysis.moment_x_n_m,
                analysis.envelope_load_cases[0],
                analysis.shear_force_n,
                analysis.envelope_load_cases[1],
                analysis.torsion_moment_n_m,
                analysis.envelope_load_cases[2]
            ))
            .on_hover_text(tr(
                "Einhüllende der Lastfälle (nicht gleichzeitig) – wie im Listing; MT = −MD",
            ));
            for warning in &analysis.warnings {
                ui.colored_label(super::status_warning(dark), warning);
            }
            ui.add_space(4.0);
            let safety_text = if analysis.governing_load_case > 0 {
                trf!(
                    "{} · j = {}, Lastfall {}",
                    "{} · j = {}, load case {}",
                    super::optional_margins_text(&strength_params, station_factors.as_ref()),
                    strength_params.safety_factor,
                    analysis.governing_load_case
                )
            } else {
                no_margin.clone()
            };
            let color = if station_factors.is_none_or(|f| f.combined >= 1.0) {
                ui.visuals().text_color()
            } else {
                super::status_critical(dark)
            };
            ui.label(RichText::new(safety_text).strong().color(color))
                .on_hover_text(super::margin_hover(&strength_params));
            egui::ScrollArea::vertical().show(ui, |ui| {
                let selected = match app.view_state.section_selection {
                    Some(SectionKey::Segment(i)) => drawing.segments.get(i),
                    _ => None,
                };
                let zone = selected.and_then(|segment| {
                    super::layup_editor::zone_of_shell(app, i64::from(segment.laminate.abs()))
                });
                if let Some((component, zone)) = zone {
                    egui::CollapsingHeader::new(tr("Lagenaufbau bearbeiten"))
                        .default_open(true)
                        .show(ui, |ui| {
                            super::layup_editor::show(app, ui, &component, &zone);
                        });
                    ui.add_space(6.0);
                } else if app.project.is_some() {
                    ui.weak(tr("Wandstück anklicken: Lagenaufbau bearbeiten"));
                }
                ui.strong(tr("Design-Lastfälle"));
                egui::Grid::new("qs_design").striped(true).show(ui, |ui| {
                    for header in [tr("LF"), kind.label_sigma(), kind.label_tau(), kind.label()] {
                        ui.weak(header);
                    }
                    ui.end_row();
                    for design in &analysis.design_load_cases {
                        let factors = ReserveFactors::of_design(design, &strength_params);
                        ui.label(design.load_case.to_string());
                        for value in [factors.sigma, factors.tau, factors.combined] {
                            ui.monospace(super::margin_value_text(&strength_params, value));
                        }
                        ui.end_row();
                    }
                });
                ui.add_space(6.0);
                ui.strong(tr("Querschnittswerte"));
                let props = &analysis.props;
                egui::Grid::new("qs_props").striped(true).show(ui, |ui| {
                    let mut row = |label: &str, value: String| {
                        ui.label(label);
                        ui.monospace(value);
                        ui.end_row();
                    };
                    row(
                        tr("Schwerpunkt S (E-gew.)"),
                        format!(
                            "x = {:.2} cm, z = {:.2} cm",
                            props.centroid_x_cm, props.centroid_y_cm
                        ),
                    );
                    row(
                        tr("Schubmittelpunkt SM"),
                        match analysis.shear_centre_x_cm {
                            Some(x_cm) => trf!(
                                "x = {:.2} cm (z nicht berechnet)",
                                "x = {:.2} cm (z not computed)",
                                x_cm
                            ),
                            None => trf!(
                                "x = {} (Querkraft 0: nicht auswertbar)",
                                "x = {} (shear force 0: not evaluable)",
                                super::NOT_EVALUATED_TEXT
                            ),
                        },
                    );
                    row("EA", format!("{:.4e} N", props.axial_stiffness_n));
                    row(
                        tr("EI um Sehne (z)"),
                        format!("{:.4e} N·cm²", props.bending_stiffness_yy_n_cm2),
                    );
                    row(
                        tr("EI um Hochachse (x)"),
                        format!("{:.4e} N·cm²", props.bending_stiffness_xx_n_cm2),
                    );
                    row(
                        tr("EI gemischt"),
                        format!("{:.4e} N·cm²", props.bending_stiffness_xy_n_cm2),
                    );
                    row(
                        tr("Hauptachse 1"),
                        format!(
                            "{:.2}°  EI₁ = {:.4e}",
                            props.principal_angle_rad.to_degrees(),
                            props.principal_stiffness_1_n_cm2
                        ),
                    );
                    row(
                        tr("Hauptachse 2"),
                        format!("EI₂ = {:.4e} N·cm²", props.principal_stiffness_2_n_cm2),
                    );
                    row(
                        tr("Masse"),
                        trf!(
                            "{:.3} kg/m (Schwerpunkt x = {} cm)",
                            "{:.3} kg/m (CG x = {} cm)",
                            props.mass_kg_per_m,
                            props
                                .mass_centre_x_cm
                                .map_or_else(|| "n.a.".to_string(), |x| format!("{x:.2}"))
                        ),
                    );
                    let torsion = &analysis.torsion;
                    row(
                        tr("Torsionssteifigkeit GJ"),
                        format!(
                            "{:.4e} N·cm² = {:.1} kN·m²",
                            torsion.torsional_stiffness_n_cm2,
                            torsion.torsional_stiffness_n_cm2 * KN_M2_PER_N_CM2
                        ),
                    );
                    row(
                        tr("Verdrillung (MT)"),
                        format!("{:.5} °/m", torsion.twist_deg_per_m),
                    );
                    row(
                        tr("Masse (Segmente, *T)"),
                        format!("{:.3} kg/m", torsion.mass_kg_per_m),
                    );
                    row("Q(INT)", format!("{:.3} N", analysis.shear_force_check_n));
                });
                opening_values(ui, &analysis);
                ui.add_space(6.0);
                ui.strong(tr("Zellen"));
                egui::Grid::new("qs_cells").striped(true).show(ui, |ui| {
                    for header in [tr("Zelle"), "A [cm²]", "q_T [N/cm]", "q_Q,0 [N/cm]"] {
                        ui.weak(header);
                    }
                    ui.end_row();
                    for cell in &analysis.cells {
                        ui.label(cell.number.to_string());
                        ui.monospace(format!("{:8.1}", cell.area_cm2));
                        ui.monospace(format!("{:8.2}", cell.torsion_flow_n_per_cm));
                        ui.monospace(format!("{:8.2}", cell.closing_flow_n_per_cm));
                        ui.end_row();
                    }
                });
                ui.add_space(6.0);
                egui::CollapsingHeader::new(trf!(
                    "Segmente (Spannungen in {stress_unit})",
                    "Segments (stresses in {stress_unit})"
                ))
                .default_open(app.view_state.section_selection.is_some())
                .show(ui, |ui| {
                    egui::Grid::new("qs_segs").striped(true).show(ui, |ui| {
                        let margin_start = trf!("{}1 LF", "{}1 LC", kind.label());
                        let margin_end = trf!("{}2 LF", "{}2 LC", kind.label());
                        for header in [
                            "Zone",
                            "NR",
                            "A",
                            "H",
                            "σ1",
                            "σ2",
                            "τ1",
                            "τ2",
                            "τT",
                            margin_start.as_str(),
                            margin_end.as_str(),
                        ] {
                            ui.weak(header);
                        }
                        ui.end_row();
                        for (i, segment) in drawing
                            .segments
                            .iter()
                            .enumerate()
                            .filter(|(_, s)| !s.connector)
                        {
                            let selected =
                                app.view_state.section_selection == Some(SectionKey::Segment(i));
                            let response = ui.selectable_label(selected, segment.zone.to_string());
                            if selected && app.view_state.scroll_to_selection {
                                response.scroll_to_me(Some(egui::Align::Center));
                            }
                            if response.clicked() {
                                table_click = Some(SectionKey::Segment(i));
                            }
                            ui.horizontal(|ui| {
                                let (swatch, painter) = ui
                                    .allocate_painter(egui::vec2(10.0, 10.0), egui::Sense::hover());
                                painter.rect_filled(
                                    swatch.rect,
                                    1.0,
                                    super::entity_fill(dark, segment.laminate.abs() as i64),
                                );
                                ui.label(segment.laminate.to_string());
                            });
                            ui.monospace(format!("{:.2}", segment.arc_length_cm));
                            ui.monospace(format!("{:.2}", segment.thickness_cm));
                            for stress in [
                                segment.sigma_n_per_cm2[0],
                                segment.sigma_n_per_cm2[1],
                                segment.tau_shear_n_per_cm2[0],
                                segment.tau_shear_n_per_cm2[1],
                                segment.tau_torsion_n_per_cm2,
                            ] {
                                ui.monospace(format_stress(stress));
                            }
                            for end in 0..2 {
                                ui.monospace(format!(
                                    "{} {}",
                                    super::margin_value_text(
                                        &strength_params,
                                        segment.stress_ratio[end]
                                            .map(|r| strength_params.reserve_factor(r))
                                    ),
                                    segment.margin_load_case[end]
                                ));
                            }
                            ui.end_row();
                        }
                    });
                });
            });
        });
    app.view_state.scroll_to_selection = false;

    // ---- drawing ----
    let mut hits: Vec<Hit<SectionKey>> = Vec::new();
    for (i, segment) in drawing
        .segments
        .iter()
        .enumerate()
        .filter(|(_, s)| !s.connector)
    {
        let values = segment.value(overlay);
        let overlay_text = if overlay == Overlay::Buckling {
            match panel_of(segment.index) {
                Some(p) => trf!(
                    "\nBeulfeld {} ({}): b = {:.0} mm, a = {}, λ = {}, {} = {} – {}, LF {}",
                    "\nBuckling panel {} ({}): b = {:.0} mm, a = {}, λ = {}, {} = {} – {}, LC {}",
                    p.zone,
                    super::layup::construction_label(p.construction),
                    p.width_mm,
                    p.length_mm
                        .map_or_else(|| tr("lang").to_string(), |a| format!("{a:.0} mm")),
                    super::layup::number(p.load_factor, 3),
                    kind.label(),
                    super::layup::number(p.margin, 3),
                    p.mode.map_or("–", super::layup::mode_label),
                    p.load_case_title.as_deref().unwrap_or("–"),
                ),
                None => format!("\n{}", tr("kein Beulfeld")),
            }
        } else if matches!(overlay, Overlay::Laminate | Overlay::Margin) {
            String::new()
        } else {
            format!(
                "\n{}: {} … {} {stress_unit}",
                overlay.label(kind),
                format_stress(values[0]),
                format_stress(values[1])
            )
        };
        hits.push(Hit::area(
            SectionKey::Segment(i),
            segment.outline(),
            trf!(
                "Zelle {}, Zone {} – Laminat {}\nA = {:.2} cm, H = {:.2} cm{overlay_text}\nσ = {} / {} {stress_unit}, τ_Q = {} / {}, τ_T = {}\n{} = {} (LF {}) / {} (LF {})",
                "Cell {}, zone {} – laminate {}\nA = {:.2} cm, H = {:.2} cm{overlay_text}\nσ = {} / {} {stress_unit}, τ_Q = {} / {}, τ_T = {}\n{} = {} (LC {}) / {} (LC {})",
                segment.cell,
                segment.zone,
                segment.laminate,
                segment.arc_length_cm,
                segment.thickness_cm,
                format_stress(segment.sigma_n_per_cm2[0]),
                format_stress(segment.sigma_n_per_cm2[1]),
                format_stress(segment.tau_shear_n_per_cm2[0]),
                format_stress(segment.tau_shear_n_per_cm2[1]),
                format_stress(segment.tau_torsion_n_per_cm2),
                kind.label(),
                super::margin_value_text(
                    &strength_params,
                    segment.stress_ratio[0].map(|r| strength_params.reserve_factor(r))
                ),
                segment.margin_load_case[0],
                super::margin_value_text(
                    &strength_params,
                    segment.stress_ratio[1].map(|r| strength_params.reserve_factor(r))
                ),
                segment.margin_load_case[1],
            ),
            state
                .laminates
                .get(&(segment.laminate.unsigned_abs() as usize))
                .map(|l| l.line),
        ));
    }
    let text_color = ui.visuals().text_color();
    let weak = ui.visuals().weak_text_color();
    let props = analysis.props.clone();
    // axis length: extent of the contour along the axis direction (+10 %)
    let extent = |dx: f64, dz: f64| {
        1.1 * drawing
            .contour
            .iter()
            .map(|q| ((q[0] - props.centroid_x_cm) * dx + (q[1] - props.centroid_y_cm) * dz).abs())
            .fold(0.0, f64::max)
    };
    let z_top = drawing
        .contour
        .iter()
        .map(|q| q[1])
        .fold(f64::NEG_INFINITY, f64::max);
    let z_bottom = drawing
        .contour
        .iter()
        .map(|q| q[1])
        .fold(f64::INFINITY, f64::min);
    // cell labels alternately above/below the profile, with a leader line
    let label_gap = 0.6 * (z_top - z_bottom).max(1.0);
    let cell_label_pos = |cell: &CellFlow| -> [f64; 2] {
        if cell.number % 2 == 1 {
            [cell.position[0], z_top + label_gap]
        } else {
            [cell.position[0], z_bottom - label_gap]
        }
    };
    let color_centroid = super::case_color(dark, 0);
    let color_shear_centre = super::case_color(dark, 2);
    let color_axes = super::case_color(dark, 1);
    let color_opening = super::case_color(dark, 3);
    let open_contour = if analysis.cutout_walls.is_some() || analysis.window_bay.is_some() {
        drawing.open_contour()
    } else {
        Vec::new()
    };
    let response = Plot::new("querschnitt_kern")
        .data_aspect(1.0)
        .legend(Legend::default())
        .show_x(false)
        .show_y(false)
        .x_axis_label(if fuselage_station {
            tr("y [cm] quer, Rumpfmitte 0 (Schnittebene)")
        } else {
            tr("x [cm] ab Vorderkante (Schnittebene)")
        })
        .y_axis_label("z [cm]")
        .show(ui, |plot_ui| {
            plot_ui.line(
                Line::new(tr("Profilkontur"), PlotPoints::new(drawing.contour.clone()))
                    .allow_band(false)
                    .color(weak)
                    .width(1.0)
                    .allow_hover(false),
            );
            for part in &open_contour {
                plot_ui.line(
                    Line::new(tr("Ausschnitt"), PlotPoints::new(part.clone()))
                        .allow_band(false)
                        .color(color_opening)
                        .style(egui_plot::LineStyle::dashed_loose())
                        .width(3.0)
                        .allow_hover(false),
                );
            }
            if app.view_state.section_show_markers {
                plot_ui.points(
                    egui_plot::Points::new(
                        tr("Schwerpunkt S"),
                        PlotPoints::new(vec![[props.centroid_x_cm, props.centroid_y_cm]]),
                    )
                    .shape(egui_plot::MarkerShape::Plus)
                    .radius(7.0)
                    .color(color_centroid),
                );
                if let Some(x_cm) = analysis.shear_centre_x_cm {
                    plot_ui.points(
                        egui_plot::Points::new(
                            tr("Schubmittelpunkt SM (x)"),
                            PlotPoints::new(vec![[x_cm, props.centroid_y_cm]]),
                        )
                        .shape(egui_plot::MarkerShape::Diamond)
                        .radius(6.0)
                        .color(color_shear_centre),
                    );
                }
                let (cos, sin) = (
                    props.principal_angle_rad.cos(),
                    props.principal_angle_rad.sin(),
                );
                for (k, (dx, dz)) in [(cos, sin), (-sin, cos)].into_iter().enumerate() {
                    let axis_len = extent(dx, dz);
                    plot_ui.line(
                        Line::new(
                            tr("Hauptachsen"),
                            PlotPoints::new(vec![
                                [
                                    props.centroid_x_cm - axis_len * dx,
                                    props.centroid_y_cm - axis_len * dz,
                                ],
                                [
                                    props.centroid_x_cm + axis_len * dx,
                                    props.centroid_y_cm + axis_len * dz,
                                ],
                            ]),
                        )
                        .allow_band(false)
                        .color(color_axes)
                        .style(if k == 0 {
                            egui_plot::LineStyle::Solid
                        } else {
                            egui_plot::LineStyle::dashed_dense()
                        })
                        .width(1.2)
                        .allow_hover(false),
                    );
                }
            }
            if app.view_state.section_show_markers {
                // bounds for the cell labels
                let points: Vec<[f64; 2]> = analysis.cells.iter().map(&cell_label_pos).collect();
                plot_ui.points(
                    egui_plot::Points::new("", PlotPoints::new(points))
                        .color(egui::Color32::TRANSPARENT)
                        .allow_hover(false),
                );
            }
            if overlay == Overlay::Laminate {
                let mut seen: Vec<i32> = drawing
                    .segments
                    .iter()
                    .filter(|s| !s.connector)
                    .map(|s| s.laminate.abs())
                    .collect();
                seen.sort();
                seen.dedup();
                for laminate in seen {
                    plot_ui.line(
                        Line::new(
                            trf!("Laminat {laminate:2}", "Laminate {laminate:2}"),
                            PlotPoints::new(vec![[0.0, 0.0]]),
                        )
                        .allow_band(false)
                        .color(super::entity_fill(dark, laminate as i64))
                        .width(6.0)
                        .allow_hover(false),
                    );
                }
            }
        });
    let painter = canvas::plot_painter(ui, &response);
    let transform = &response.transform;
    for segment in &drawing.segments {
        if segment.connector {
            canvas::polyline(
                &painter,
                transform,
                &[segment.start_cm, segment.end_cm],
                egui::Stroke::new(1.0, weak),
            );
            continue;
        }
        if segment.outer.len() > 2 {
            // skin segment along a curved contour
            let fractions = segment.path_fractions();
            let colors: Vec<egui::Color32> = if overlay == Overlay::Laminate {
                vec![super::entity_fill(dark, segment.laminate.abs() as i64); fractions.len()]
            } else if overlay == Overlay::Buckling {
                vec![buckling_color(segment.index); fractions.len()]
            } else {
                let values = segment.value(overlay);
                fractions
                    .iter()
                    .map(|&t| {
                        overlay_color(values[0] + (values[1] - values[0]) * t, range, overlay, j)
                    })
                    .collect()
            };
            canvas::fill_strip_graded(&painter, transform, &segment.outer, &segment.inner, &colors);
            let mut outline = segment.outline();
            outline.push(outline[0]);
            canvas::polyline(&painter, transform, &outline, egui::Stroke::new(0.5, weak));
            continue;
        }
        // straight wall: outer side forward, inner side back
        let ring = [
            segment.outer[0],
            segment.outer[segment.outer.len() - 1],
            segment.inner[segment.inner.len() - 1],
            segment.inner[0],
        ];
        if matches!(overlay, Overlay::Laminate | Overlay::Buckling) {
            canvas::fill_strip(
                &painter,
                transform,
                &[ring[0], ring[1]],
                &[ring[3], ring[2]],
                if overlay == Overlay::Buckling {
                    buckling_color(segment.index)
                } else {
                    super::entity_fill(dark, segment.laminate.abs() as i64)
                },
            );
        } else {
            let values = segment.value(overlay);
            let lerp = |a: [f64; 2], b: [f64; 2], t: f64| {
                [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
            };
            let ts: Vec<f64> = (0..=SEGMENT_GRADIENT_STEPS)
                .map(|k| k as f64 / SEGMENT_GRADIENT_STEPS as f64)
                .collect();
            let outer: Vec<[f64; 2]> = ts.iter().map(|&t| lerp(ring[0], ring[1], t)).collect();
            let inner: Vec<[f64; 2]> = ts.iter().map(|&t| lerp(ring[3], ring[2], t)).collect();
            let colors: Vec<egui::Color32> = ts
                .iter()
                .map(|&t| overlay_color(values[0] + (values[1] - values[0]) * t, range, overlay, j))
                .collect();
            canvas::fill_strip_graded(&painter, transform, &outer, &inner, &colors);
        }
        canvas::polyline(
            &painter,
            transform,
            &[ring[0], ring[1], ring[2], ring[3], ring[0]],
            egui::Stroke::new(0.5, weak),
        );
    }
    if app.view_state.section_show_markers {
        for cell in &analysis.cells {
            let label_pos = cell_label_pos(cell);
            canvas::polyline(
                &painter,
                transform,
                &[cell.position, label_pos],
                egui::Stroke::new(0.6, weak),
            );
            let cell_screen =
                transform.position_from_point(&PlotPoint::new(cell.position[0], cell.position[1]));
            painter.circle_filled(cell_screen, 2.5, text_color);
            let label_screen =
                transform.position_from_point(&PlotPoint::new(label_pos[0], label_pos[1]));
            let anchor = if cell.number % 2 == 1 {
                egui::Align2::CENTER_BOTTOM
            } else {
                egui::Align2::CENTER_TOP
            };
            painter.text(
                label_screen,
                anchor,
                trf!(
                    "Zelle {}\nq_T {:.1}\nq_Q,0 {:.1} N/cm",
                    "Cell {}\nq_T {:.1}\nq_Q,0 {:.1} N/cm",
                    cell.number,
                    cell.torsion_flow_n_per_cm,
                    cell.closing_flow_n_per_cm
                ),
                egui::FontId::proportional(11.0),
                text_color,
            );
        }
        let centroid_screen = transform
            .position_from_point(&PlotPoint::new(props.centroid_x_cm, props.centroid_y_cm));
        painter.text(
            centroid_screen + egui::vec2(6.0, -6.0),
            egui::Align2::LEFT_BOTTOM,
            trf!("S", "C"),
            egui::FontId::proportional(13.0),
            color_centroid,
        );
        if let Some(x_cm) = analysis.shear_centre_x_cm {
            let shear_centre_screen =
                transform.position_from_point(&PlotPoint::new(x_cm, props.centroid_y_cm));
            painter.text(
                shear_centre_screen + egui::vec2(6.0, 6.0),
                egui::Align2::LEFT_TOP,
                trf!("SM", "SC"),
                egui::FontId::proportional(13.0),
                color_shear_centre,
            );
        }
    }
    // header in the plot: design load case + safety factor, color scale
    let frame = *transform.frame();
    let header = if analysis.governing_load_case > 0 {
        trf!(
            "{axis_letter} = {y:.3} m · {} · j = {} (LF {})",
            "{axis_letter} = {y:.3} m · {} · j = {} (LC {})",
            super::optional_margins_text(&strength_params, station_factors.as_ref()),
            strength_params.safety_factor,
            analysis.governing_load_case
        )
    } else {
        format!("{axis_letter} = {y:.3} m · {no_margin}")
    };
    painter.text(
        frame.left_top() + egui::vec2(8.0, 6.0),
        egui::Align2::LEFT_TOP,
        header,
        egui::FontId::proportional(14.0),
        text_color,
    );
    if overlay != Overlay::Laminate {
        let (low, high) = overlay_limits(overlay, range);
        let bar_width = 180.0f32;
        let bar_rect = egui::Rect::from_min_size(
            frame.left_top() + egui::vec2(10.0, 40.0),
            egui::vec2(bar_width, 12.0),
        );
        let n = COLOR_BAR_STEPS;
        for i in 0..n {
            let t = (i as f64 + 0.5) / n as f64;
            let x_left = bar_rect.left() + i as f32 * bar_width / n as f32;
            painter.rect_filled(
                egui::Rect::from_min_size(
                    egui::pos2(x_left, bar_rect.top()),
                    egui::vec2(bar_width / n as f32 + 0.5, 12.0),
                ),
                0.0,
                if matches!(overlay, Overlay::Margin | Overlay::Buckling) {
                    margin_bar_color(t)
                } else {
                    overlay_color(low + (high - low) * t, range, overlay, j)
                },
            );
        }
        let unit_label = if overlay.unitless() { "" } else { stress_unit };
        let (low_text, high_text, title) = if overlay == Overlay::Margin {
            let (low_text, high_text) = margin_bar_labels(&strength_params);
            (low_text, high_text, margin_bar_title(&strength_params))
        } else if overlay == Overlay::Buckling {
            let (low_text, high_text) = margin_bar_labels(&strength_params);
            (
                low_text,
                high_text,
                buckling_bar_title(&strength_params, buckling_panels.is_empty()),
            )
        } else {
            (
                format!("{:.1}", overlay_display_value(low, overlay, unit)),
                format!(
                    "{:.1} {unit_label}",
                    overlay_display_value(high, overlay, unit)
                ),
                overlay.label(kind).to_string(),
            )
        };
        painter.text(
            bar_rect.left_bottom() + egui::vec2(0.0, 2.0),
            egui::Align2::LEFT_TOP,
            low_text,
            egui::FontId::monospace(11.0),
            text_color,
        );
        painter.text(
            bar_rect.right_bottom() + egui::vec2(0.0, 2.0),
            egui::Align2::RIGHT_TOP,
            high_text,
            egui::FontId::monospace(11.0),
            text_color,
        );
        painter.text(
            bar_rect.left_top() + egui::vec2(0.0, -2.0),
            egui::Align2::LEFT_BOTTOM,
            title,
            egui::FontId::proportional(11.0),
            text_color,
        );
    }
    if let Some(SectionKey::Segment(i)) = app.view_state.section_selection {
        if let Some(segment) = drawing.segments.get(i) {
            let mut outline = segment.outline();
            if let Some(&first) = outline.first() {
                outline.push(first);
            }
            canvas::polyline(
                &painter,
                transform,
                &outline,
                egui::Stroke::new(2.5, super::select_color(ui)),
            );
        }
    }
    let interaction = canvas::interact(&hits, &response, |ui, _| {
        if overlay != Overlay::Laminate {
            legend_bar(ui, overlay, range, unit, &strength_params);
        }
    });
    if let Some(key) = interaction.clicked.or(table_click) {
        app.view_state.section_selection = Some(key);
        app.view_state.scroll_to_selection = interaction.clicked.is_some();
    }
    if let Some(line) = interaction.jump_line {
        app.jump_to_line(line);
    }
}
