//! Fuselage (RULA/RUMP): top view of the half width a(x) (mirrored), the
//! RULA cut stations x_i and the RUMP section positions (click -> cross
//! section), a schematic side view from the RUMP heights b/b', the load
//! points x_FV/x_FH with force arrows of the selected RULA card, tables of
//! the RULA cards and RUMP sections.
//!
//! Both views share one plot (equal scale): the top view around z = 0,
//! the side view below it. Loads are LIMIT loads as given on the cards.

use super::canvas::{self, Hit};
use crate::app::{MulabitApp, Nav};
use crate::compute::{CaseView, Station};
use crate::i18n::tr;
use crate::trf;
use egui::RichText;
use egui_plot::{
    Arrows, Legend, Line, LineStyle, Plot, PlotPoint, PlotPoints, Points, Polygon, Text,
};
use mulabit_core::section::fuselage::{Fuselage, RulaCard, RumpResult};
use mulabit_core::strength::{ReserveFactors, StationAxis, StationMargin};
use mulabit_core::tolerance::SAME_POSITION_M;

/// Selection on the fuselage page.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FuselageKey {
    /// RULA cut station (index into `Fuselage::loads.y_m`, 1-based)
    Station(usize),
    /// RUMP card (index into `MulabitApp::rump_results`)
    Rump(usize),
    /// load point of a RULA card: vertical (F_V) or horizontal (F_H, M_D)
    LoadPoint { card: usize, horizontal: bool },
}

/// Longest force arrow relative to the largest half width/height.
const ARROW_LENGTH_FRACTION: f64 = 0.9;
/// Shortest drawn arrow relative to the longest (non-zero forces).
const MIN_ARROW_FRACTION: f64 = 0.15;
/// Gap between top view and side view relative to the largest half size.
const VIEW_GAP_FRACTION: f64 = 0.9;
/// Extra x range left and right of the drawing relative to its length.
const X_PAD_FRACTION: f64 = 0.04;
/// Font size of the force and station labels in the drawing [pt].
const LABEL_SIZE: f32 = 13.0;
/// Font size of the view titles in the drawing [pt].
const VIEW_TITLE_SIZE: f32 = 12.5;
/// Fallback half size of the drawing without a(x) [m].
const DEFAULT_HALF_SIZE_M: f64 = 0.5;

/// Fuselage load cases as plot cases: one [`CaseView`] per RULA load case
/// (vertical = odd, horizontal = even number), stations = cuts x_i (stored
/// in `y_m`), chord = fuselage width 2 a(x).
pub fn case_views(fuselage: &Fuselage, cards: &[RulaCard]) -> Vec<CaseView> {
    let loads = &fuselage.loads;
    let station_count = loads.station_count();
    (1..=fuselage.load_case_count)
        .filter_map(|load_case| {
            let per_station = loads.per_load_case.get(load_case)?;
            let (title, horizontal) = cards
                .iter()
                .find_map(|card| {
                    if card.load_case_vertical == load_case {
                        Some((card.title.trim().to_owned(), false))
                    } else if card.load_case_horizontal == load_case {
                        Some((card.title.trim().to_owned(), true))
                    } else {
                        None
                    }
                })
                .unwrap_or_else(|| (String::new(), load_case % 2 == 0));
            let line = cards
                .iter()
                .find(|c| c.load_case_vertical == load_case || c.load_case_horizontal == load_case)
                .map_or(0, |c| c.line);
            let stations = (1..=station_count)
                .filter_map(|i| {
                    let cut = per_station.get(i)?;
                    let x_m = loads.y_m[i];
                    Some(Station {
                        y_m: x_m,
                        chord_m: 2.0 * fuselage.planform.chord_at(x_m).0,
                        // + 0.0: no "-0" for (x_F - x_i) * 0
                        shear_force_n: cut.shear_force_n + 0.0,
                        bending_moment_n_m: cut.bending_moment_n_m + 0.0,
                        torsion_moment_n_m: cut.torsion_moment_n_m + 0.0,
                        cm: 0.0,
                        cg_percent_chord: 0.0,
                        lift_coefficient_local: 0.0,
                    })
                })
                .collect();
            Some(CaseView {
                number: load_case,
                title: format!(
                    "{title} ({})",
                    if horizontal {
                        tr("horizontal")
                    } else {
                        tr("vertikal")
                    }
                ),
                load_factor: 0.0,
                card_load_factor: 0.0,
                mass_kg: 0.0,
                dynamic_pressure_pa: 0.0,
                speed_kmh: 0.0,
                lift_coefficient: 0.0,
                non_lifting_mass_kg: 0.0,
                ballast_kg: 0.0,
                distribution_numbers: Vec::new(),
                line,
                stations,
            })
        })
        .collect()
}

/// Margins of the RUMP stations (one per RUMP card, the run with the smaller RF of the two
/// section runs), in input order.
pub fn fuselage_margins(app: &MulabitApp) -> Vec<StationMargin> {
    mulabit_core::strength::evaluate(&app.sections, &app.run_options.params.strength)
        .into_iter()
        .filter(|m| m.axis == StationAxis::Fuselage)
        .collect()
}

/// Margin of a RUMP result (matched by card line) with its reserve
/// factors (combined, σ, τ); None if not computed or not loaded.
fn margin_of<'a>(
    margins: &'a [StationMargin],
    factors: &[Option<ReserveFactors>],
    rump: &RumpResult,
) -> Option<(&'a StationMargin, ReserveFactors)> {
    margins
        .iter()
        .zip(factors)
        .find(|(m, _)| m.card_line == rump.card.line)
        .filter(|(m, _)| m.reserve_factor.is_some_and(f64::is_finite))
        .and_then(|(m, f)| Some((m, (*f)?)))
}

/// Half width a(x) pairs (x, a) of the RULA planform.
fn half_width_pairs(fuselage: &Fuselage) -> Vec<[f64; 2]> {
    fuselage
        .planform
        .chord_pairs
        .chunks_exact(2)
        .map(|p| [p[0], p[1]])
        .collect()
}

/// Shows the cross-section of a RUMP card.
pub fn open_cross_section(app: &mut MulabitApp, rump_index: usize) {
    if let Some(rump) = app.rump_results.get(rump_index) {
        app.view_state.section_y_m = rump.card.x_m;
        app.view_state.section_fuselage = true;
        app.persistent.nav = Nav::CrossSection;
    }
}

/// Short summary for the overview (fuselage-only decks).
pub fn summary_text(app: &MulabitApp) -> Option<String> {
    let pairs = half_width_pairs(&app.fuselage);
    let (first, last) = (pairs.first()?, pairs.last()?);
    let max_width = pairs.iter().map(|p| p[1]).fold(0.0, f64::max);
    Some(trf!(
        "a(x) von x = {:.3} bis {:.3} m, größte Breite 2a = {:.3} m · {} Schnitte x_i · {} RULA-Karten ({} Lastfälle) · {} RUMP-Querschnitte",
        "a(x) from x = {:.3} to {:.3} m, max. width 2a = {:.3} m · {} cuts x_i · {} RULA cards ({} load cases) · {} RUMP cross sections",
        first[0],
        last[0],
        2.0 * max_width,
        app.fuselage.loads.station_count(),
        app.rula_cards.len(),
        app.fuselage.load_case_count,
        app.rump_results.len()
    ))
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    if app.rula_cards.is_empty() && app.rump_results.is_empty() {
        ui.heading(tr("Rumpf"));
        ui.label(tr(
            "Keine gerechneten Rumpfkarten (RULA/RUMP): Rechnung abwarten oder Diagnosen prüfen.",
        ));
        return;
    }
    let dark = ui.visuals().dark_mode;
    let units = app.persistent.units;
    let strength_params = app.run_options.params.strength.clone();
    let margins = fuselage_margins(app);
    let factors: Vec<Option<ReserveFactors>> = margins
        .iter()
        .map(|m| super::station_factors(&app.sections, m, &strength_params))
        .collect();
    let card_count = app.rula_cards.len();
    let selected_card = app
        .view_state
        .fuselage_case
        .min(card_count.saturating_sub(1));

    // ---- control bar ----
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new(tr("Rumpf (RULA/RUMP)")).strong());
        ui.separator();
        ui.label(tr("RULA-Karte:"));
        let label_of = |k: usize, card: &RulaCard| {
            trf!(
                "{}. {} (LF {}/{})",
                "{}. {} (LC {}/{})",
                k + 1,
                card.title.trim(),
                card.load_case_vertical,
                card.load_case_horizontal
            )
        };
        egui::ComboBox::from_id_salt("rumpf_case")
            .selected_text(
                app.rula_cards
                    .get(selected_card)
                    .map_or("–".into(), |c| label_of(selected_card, c)),
            )
            .show_ui(ui, |ui| {
                for (k, card) in app.rula_cards.iter().enumerate() {
                    ui.selectable_value(&mut app.view_state.fuselage_case, k, label_of(k, card));
                }
            });
        if ui.small_button("<").clicked() && selected_card > 0 {
            app.view_state.fuselage_case = selected_card - 1;
        }
        if ui.small_button(">").clicked() && selected_card + 1 < card_count {
            app.view_state.fuselage_case = selected_card + 1;
        }
        ui.separator();
        ui.weak(tr("sichere Lasten (limit loads)"))
            .on_hover_text(super::margin_hover(&strength_params));
    });
    let selected_card = app
        .view_state
        .fuselage_case
        .min(card_count.saturating_sub(1));

    let mut table_click: Option<FuselageKey> = None;
    let mut jump: Option<usize> = None;
    let mut open_section: Option<usize> = None;

    // ---- tables on the right ----
    egui::Panel::right("rumpf_tab")
        .resizable(true)
        .default_size(430.0)
        .show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                let first_line = app.rula_cards.first().map_or(0, |c| c.line);
                ui.label(trf!(
                    "a(x) und Schnitte x_i aus der ersten RULA-Karte (Zeile {first_line}); {} Schnitte, {} Lastfälle",
                    "a(x) and cuts x_i from the first RULA card (line {first_line}); {} cuts, {} load cases",
                    app.fuselage.loads.station_count(),
                    app.fuselage.load_case_count
                ));
                ui.add_space(4.0);
                ui.strong(tr("RULA-Lastfälle"));
                egui::Grid::new("rumpf_rula").striped(true).show(ui, |ui| {
                    for header in [
                        tr("Nr"), tr("LF"), tr("Titel"), "F_V [N]", "x_FV [m]", "F_H [N]", "x_FH [m]", "M_D [N·m]",
                    ] {
                        ui.weak(header);
                    }
                    ui.end_row();
                    for (k, card) in app.rula_cards.iter().enumerate() {
                        let response = ui.selectable_label(k == selected_card, (k + 1).to_string());
                        if response.clicked() {
                            app.view_state.fuselage_case = k;
                        }
                        if response.double_clicked() {
                            jump = Some(card.line.saturating_sub(1));
                        }
                        ui.label(format!(
                            "{}/{}",
                            card.load_case_vertical, card.load_case_horizontal
                        ));
                        ui.label(card.title.trim());
                        ui.monospace(format!("{:.0}", card.force_vertical_n));
                        ui.monospace(format!("{:.3}", card.force_vertical_x_m));
                        ui.monospace(format!("{:.0}", card.force_horizontal_n));
                        ui.monospace(format!("{:.3}", card.force_horizontal_x_m));
                        ui.monospace(format!("{:.0}", card.torsion_moment_n_m));
                        ui.end_row();
                    }
                });
                ui.weak(tr("LF = Lastfallnummern vertikal/horizontal; Doppelklick: Zeile im Rohtext"));
                ui.add_space(6.0);
                ui.strong(tr("RUMP-Querschnitte"));
                let kind = strength_params.margin.label();
                egui::Grid::new("rumpf_rump").striped(true).show(ui, |ui| {
                    for header in [
                        tr("Zeile"), "x_R [m]", "x_k [m]", "a [m]", "b / b' [m]", "s / s' [m]", tr("LF"),
                        strength_params.margin.label_sigma(),
                        strength_params.margin.label_tau(),
                        kind,
                    ] {
                        ui.weak(header);
                    }
                    ui.end_row();
                    for (k, rump) in app.rump_results.iter().enumerate() {
                        let selected =
                            app.view_state.fuselage_selection == Some(FuselageKey::Rump(k));
                        let response = ui.selectable_label(selected, rump.card.line.to_string());
                        if selected && app.view_state.scroll_to_selection {
                            response.scroll_to_me(Some(egui::Align::Center));
                        }
                        if response.clicked() {
                            table_click = Some(FuselageKey::Rump(k));
                        }
                        if response.double_clicked() {
                            jump = Some(rump.card.line.saturating_sub(1));
                        }
                        ui.monospace(format!("{:.3}", rump.card.x_m));
                        ui.monospace(format!("{:.3}", rump.x_m));
                        ui.monospace(format!("{:.3}", rump.half_width_m));
                        ui.monospace(format!(
                            "{:.3} / {:.3}",
                            rump.card.height_upper_m, rump.card.height_lower_m
                        ));
                        ui.monospace(format!(
                            "{:.3} / {:.3}",
                            rump.card.shape_upper_m,
                            rump.card.shape_lower_m.abs()
                        ));
                        match margin_of(&margins, &factors, rump) {
                            Some((m, f)) => {
                                let color = if m.reserve_factor.is_none_or(|rf| rf >= 1.0) {
                                    ui.visuals().text_color()
                                } else {
                                    super::status_critical(dark)
                                };
                                ui.label(m.governing_load_case.to_string());
                                ui.monospace(super::margin_value_text(&strength_params, f.sigma));
                                ui.monospace(super::margin_value_text(&strength_params, f.tau));
                                ui.label(
                                    RichText::new(super::margin_value_text(
                                        &strength_params,
                                        f.combined,
                                    ))
                                    .monospace()
                                    .color(color),
                                );
                            }
                            None => {
                                ui.label("–");
                                ui.label("–");
                                ui.label("–");
                                ui.label("–");
                            }
                        }
                        if ui
                            .small_button(tr("Querschnitt"))
                            .on_hover_text(tr("im Querschnitt zeigen (Segmentstrom des Kerns)"))
                            .clicked()
                        {
                            open_section = Some(k);
                        }
                        ui.end_row();
                    }
                });
                ui.weak(trf!(
                    "x_k = nächstkleinerer Schnitt x_i ≤ x_R (dort wird gerechnet); maßgebend ist der Lauf (vertikal / horizontal) mit dem kleineren {}; j = {} (Formeln im Tooltip der Kopfzeile)",
                    "x_k = next smaller cut x_i ≤ x_R (computed there); governing is the run (vertical / horizontal) with the smaller {}; j = {} (formulas in the header tooltip)",
                    strength_params.margin.label(),
                    strength_params.safety_factor
                ));
                if let Some(FuselageKey::Station(i)) = app.view_state.fuselage_selection {
                    station_loads_table(app, ui, i);
                }
            });
        });
    app.view_state.scroll_to_selection = false;

    // ---- geometry ----
    let pairs = half_width_pairs(&app.fuselage);
    let loads = &app.fuselage.loads;
    let stations: Vec<f64> = (1..=loads.station_count()).map(|i| loads.y_m[i]).collect();
    let half_width = |x: f64| -> f64 {
        if pairs.is_empty() {
            0.0
        } else {
            app.fuselage.planform.chord_at(x).0
        }
    };
    let mut rump_cards: Vec<&RumpResult> = app.rump_results.iter().collect();
    rump_cards.sort_by(|a, b| a.x_m.total_cmp(&b.x_m));
    let max_half_width = pairs.iter().map(|p| p[1]).fold(0.0, f64::max);
    let max_height = rump_cards
        .iter()
        .map(|r| r.card.height_upper_m.max(r.card.height_lower_m))
        .fold(0.0, f64::max);
    let half_size = {
        let size = max_half_width.max(max_height);
        if size > 0.0 {
            size
        } else {
            DEFAULT_HALF_SIZE_M
        }
    };
    // side view centre line
    let side_z0 = -(max_half_width.max(half_size)
        + VIEW_GAP_FRACTION * half_size
        + max_height.max(half_size));
    let x_values: Vec<f64> = pairs
        .iter()
        .map(|p| p[0])
        .chain(stations.iter().copied())
        .chain(
            app.rula_cards
                .iter()
                .flat_map(|c| [c.force_vertical_x_m, c.force_horizontal_x_m]),
        )
        .collect();
    let x_min = x_values.iter().copied().fold(f64::INFINITY, f64::min);
    let x_max = x_values.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let force_max = app
        .rula_cards
        .iter()
        .flat_map(|c| [c.force_vertical_n.abs(), c.force_horizontal_n.abs()])
        .fold(0.0, f64::max);
    let arrow_length = |force: f64| -> f64 {
        if force_max <= 0.0 || force == 0.0 {
            return 0.0;
        }
        let max_length = ARROW_LENGTH_FRACTION * half_size;
        force.signum() * (force.abs() / force_max).max(MIN_ARROW_FRACTION) * max_length
    };

    let text_color = ui.visuals().text_color();
    let weak = ui.visuals().weak_text_color();
    let gray = if dark {
        egui::Color32::from_gray(150)
    } else {
        egui::Color32::from_gray(120)
    };
    let color_rump = super::case_color(dark, 0);
    let color_vertical = super::case_color(dark, 1);
    let color_horizontal = super::case_color(dark, 2);
    let outline_fill = text_color.gamma_multiply(0.06);

    // outline rings
    let top_ring: Vec<[f64; 2]> = pairs
        .iter()
        .map(|p| [p[0], p[1]])
        .chain(pairs.iter().rev().map(|p| [p[0], -p[1]]))
        .collect();
    let side_upper: Vec<[f64; 2]> = rump_cards
        .iter()
        .map(|r| [r.x_m, side_z0 + r.card.height_upper_m])
        .collect();
    let side_lower: Vec<[f64; 2]> = rump_cards
        .iter()
        .map(|r| [r.x_m, side_z0 - r.card.height_lower_m])
        .collect();
    let side_ring: Vec<[f64; 2]> = side_upper
        .iter()
        .copied()
        .chain(side_lower.iter().rev().copied())
        .collect();

    // ---- hits ----
    let mut hits: Vec<Hit<FuselageKey>> = Vec::new();
    let rula_line = app.rula_cards.first().map(|c| c.line.saturating_sub(1));
    let selected_rula = app.rula_cards.get(selected_card);
    for (k, &x) in stations.iter().enumerate() {
        let a = half_width(x);
        let mut tooltip = trf!(
            "Schnitt x_{} = {x:.3} m, a = {a:.3} m",
            "Cut x_{} = {x:.3} m, a = {a:.3} m",
            k + 1
        );
        if let Some(card) = selected_rula {
            let case_loads = |lc: usize| loads.per_load_case.get(lc).and_then(|v| v.get(k + 1));
            for (lc, name) in [
                (card.load_case_vertical, tr("vertikal")),
                (card.load_case_horizontal, tr("horizontal")),
            ] {
                if let Some(cut) = case_loads(lc) {
                    tooltip.push_str(&trf!(
                        "\nLF {lc} ({name}): Q = {:.0} N, MB = {:.0} N·m, MD = {:.0} N·m",
                        "\nLC {lc} ({name}): Q = {:.0} N, MB = {:.0} N·m, MD = {:.0} N·m",
                        cut.shear_force_n + 0.0,
                        cut.bending_moment_n_m + 0.0,
                        cut.torsion_moment_n_m + 0.0
                    ));
                }
            }
        }
        hits.push(Hit::line(
            FuselageKey::Station(k + 1),
            vec![[x, -a], [x, a]],
            tooltip,
            rula_line,
        ));
    }
    for (k, rump) in app.rump_results.iter().enumerate() {
        let a = rump.half_width_m;
        let mut tooltip = trf!(
            "RUMP Zeile {}: x_R = {:.3} m, gerechnet bei Schnitt x_k = {:.3} m\na = {:.3} m, b = {:.3} m, s = {:.3} m, b' = {:.3} m, s' = {:.3} m, {} Konturpunkte",
            "RUMP line {}: x_R = {:.3} m, computed at cut x_k = {:.3} m\na = {:.3} m, b = {:.3} m, s = {:.3} m, b' = {:.3} m, s' = {:.3} m, {} contour points",
            rump.card.line,
            rump.card.x_m,
            rump.x_m,
            a,
            rump.card.height_upper_m,
            rump.card.shape_upper_m,
            rump.card.height_lower_m,
            rump.card.shape_lower_m.abs(),
            rump.card.point_count
        );
        if let Some((m, f)) = margin_of(&margins, &factors, rump) {
            tooltip.push_str(&trf!(
                "\n{} (Lastfall {})",
                "\n{} (load case {})",
                super::margins_text(&strength_params, &f),
                m.governing_load_case
            ));
        }
        tooltip.push_str(tr("\nKlick: Querschnitt anzeigen"));
        hits.push(Hit::line(
            FuselageKey::Rump(k),
            vec![[rump.x_m, -a], [rump.x_m, a]],
            tooltip.clone(),
            Some(rump.card.line.saturating_sub(1)),
        ));
        hits.push(Hit::line(
            FuselageKey::Rump(k),
            vec![
                [rump.x_m, side_z0 - rump.card.height_lower_m],
                [rump.x_m, side_z0 + rump.card.height_upper_m],
            ],
            tooltip,
            Some(rump.card.line.saturating_sub(1)),
        ));
    }
    if let Some(card) = selected_rula {
        hits.push(Hit::line(
            FuselageKey::LoadPoint {
                card: selected_card,
                horizontal: false,
            },
            vec![
                [card.force_vertical_x_m, side_z0],
                [card.force_vertical_x_m, side_z0 + arrow_length(card.force_vertical_n)],
            ],
            trf!(
                "LF {} vertikal: F_V = {:.0} N bei x_FV = {:.3} m\nMB(x_i) = (x_FV − x_i)·F_V, Q = F_V",
                "LC {} vertical: F_V = {:.0} N at x_FV = {:.3} m\nMB(x_i) = (x_FV − x_i)·F_V, Q = F_V",
                card.load_case_vertical, card.force_vertical_n, card.force_vertical_x_m
            ),
            Some(card.line.saturating_sub(1)),
        ));
        hits.push(Hit::line(
            FuselageKey::LoadPoint {
                card: selected_card,
                horizontal: true,
            },
            vec![
                [card.force_horizontal_x_m, 0.0],
                [card.force_horizontal_x_m, arrow_length(card.force_horizontal_n)],
            ],
            trf!(
                "LF {} horizontal: F_H = {:.0} N bei x_FH = {:.3} m, M_D = {:.0} N·m\nMB(x_i) = −(x_FH − x_i)·F_H, Q = F_H, MD = M_D",
                "LC {} horizontal: F_H = {:.0} N at x_FH = {:.3} m, M_D = {:.0} N·m\nMB(x_i) = −(x_FH − x_i)·F_H, Q = F_H, MD = M_D",
                card.load_case_horizontal,
                card.force_horizontal_n,
                card.force_horizontal_x_m,
                card.torsion_moment_n_m
            ),
            Some(card.line.saturating_sub(1)),
        ));
    }

    // ---- frames of the project (active segment) ----
    let frames: Vec<(f64, f64, f64, f64, String)> = app
        .project
        .as_ref()
        .map(|p| {
            p.active_frames()
                .into_iter()
                .map(|(f, a, upper, lower)| {
                    let label = f.label.clone().unwrap_or_else(|| f.name.clone());
                    (
                        f.x_m,
                        a,
                        upper,
                        lower,
                        format!("{label} ({})", tr(f.purpose.label())),
                    )
                })
                .collect()
        })
        .unwrap_or_default();
    let frame_color = super::aircraft::frame_color(dark);

    // ---- drawing ----
    let label_offset = 0.08 * half_size;
    // force labels extend towards the middle of the drawing
    let x_mid = 0.5 * (x_min + x_max);
    let label_anchor = |x: f64, below: bool| match (x > x_mid, below) {
        (true, true) => egui::Align2::RIGHT_TOP,
        (true, false) => egui::Align2::RIGHT_BOTTOM,
        (false, true) => egui::Align2::LEFT_TOP,
        (false, false) => egui::Align2::LEFT_BOTTOM,
    };
    // room for the force labels at the ends
    let (x_lo, x_hi) = if x_min.is_finite() && x_max.is_finite() {
        let pad = X_PAD_FRACTION * (x_max - x_min);
        (x_min - pad, x_max + pad)
    } else {
        (0.0, 1.0)
    };
    let response = Plot::new("rumpf")
        .data_aspect(1.0)
        .include_x(x_lo)
        .include_x(x_hi)
        .legend(Legend::default().position(egui_plot::Corner::LeftBottom))
        .show_x(false)
        .show_y(false)
        .show_axes([true, false])
        .x_axis_label(crate::units::axis(
            units,
            tr("x (Rumpfstation)"),
            crate::units::Quantity::Length,
        ))
        .show(ui, |plot_ui| {
            if x_min.is_finite() && x_max.is_finite() {
                // centre lines (load arm) of both views
                for z in [0.0, side_z0] {
                    plot_ui.line(
                        Line::new("", PlotPoints::new(vec![[x_min, z], [x_max, z]]))
                            .allow_band(false)
                            .color(gray)
                            .style(LineStyle::dashed_loose())
                            .width(1.0)
                            .allow_hover(false),
                    );
                }
                for (x, a, upper, lower, label) in &frames {
                    for line in [
                        vec![[*x, -a], [*x, *a]],
                        vec![[*x, side_z0 - lower], [*x, side_z0 + upper]],
                    ] {
                        plot_ui.line(
                            Line::new(tr("Spante"), PlotPoints::new(line))
                                .color(frame_color)
                                .width(2.0),
                        );
                    }
                    plot_ui.text(
                        Text::new(
                            "",
                            PlotPoint::new(*x, side_z0 - lower - label_offset),
                            label.as_str(),
                        )
                        .color(frame_color)
                        .anchor(egui::Align2::CENTER_TOP),
                    );
                }
                plot_ui.text(
                    Text::new(
                        "",
                        PlotPoint::new(x_min, half_size + 4.0 * label_offset),
                        RichText::new(tr("Draufsicht: halbe Breite ±a(x)")).size(VIEW_TITLE_SIZE),
                    )
                    .color(weak)
                    .anchor(egui::Align2::LEFT_BOTTOM),
                );
                plot_ui.text(
                    Text::new(
                        "",
                        PlotPoint::new(
                            x_min,
                            side_z0 + max_height.max(half_size) + 4.0 * label_offset,
                        ),
                        RichText::new(tr("Seitenansicht (schematisch): b oben, b' unten aus RUMP"))
                            .size(VIEW_TITLE_SIZE),
                    )
                    .color(weak)
                    .anchor(egui::Align2::LEFT_BOTTOM),
                );
            }
            if top_ring.len() >= 4 {
                plot_ui.polygon(
                    Polygon::new(tr("Rumpf a(x)"), PlotPoints::new(top_ring.clone()))
                        .fill_color(outline_fill)
                        .stroke(egui::Stroke::new(2.0, text_color))
                        .allow_hover(false),
                );
            }
            if side_ring.len() >= 4 {
                plot_ui.polygon(
                    Polygon::new(tr("Rumpf a(x)"), PlotPoints::new(side_ring.clone()))
                        .fill_color(outline_fill)
                        .stroke(egui::Stroke::new(2.0, text_color))
                        .allow_hover(false),
                );
            }
            for &x in &stations {
                let a = half_width(x);
                plot_ui.line(
                    Line::new(
                        tr("Schnitt x_i (RULA)"),
                        PlotPoints::new(vec![[x, -a], [x, a]]),
                    )
                    .allow_band(false)
                    .color(gray)
                    .width(1.0)
                    .allow_hover(false),
                );
            }
            for rump in &app.rump_results {
                let a = rump.half_width_m;
                let (b, b_lower) = (rump.card.height_upper_m, rump.card.height_lower_m);
                for points in [
                    vec![[rump.x_m, -a], [rump.x_m, a]],
                    vec![[rump.x_m, side_z0 - b_lower], [rump.x_m, side_z0 + b]],
                ] {
                    plot_ui.line(
                        Line::new(tr("RUMP-Querschnitt"), PlotPoints::new(points))
                            .allow_band(false)
                            .color(color_rump)
                            .width(2.5)
                            .allow_hover(false),
                    );
                }
            }
            // x_R labels: alternately above and below (close stations)
            for (k, rump) in rump_cards.iter().enumerate() {
                let a = rump.half_width_m;
                let below = k % 2 == 1;
                plot_ui.text(
                    Text::new(
                        "",
                        PlotPoint::new(
                            rump.x_m,
                            if below {
                                -a - label_offset
                            } else {
                                a + label_offset
                            },
                        ),
                        RichText::new(format!("{:.2}", rump.card.x_m)).size(LABEL_SIZE),
                    )
                    .color(color_rump)
                    .anchor(if below {
                        egui::Align2::CENTER_TOP
                    } else {
                        egui::Align2::CENTER_BOTTOM
                    }),
                );
            }
            // load points of all cards (faint), arrows of the selected card
            let all_points: Vec<[f64; 2]> = app
                .rula_cards
                .iter()
                .flat_map(|c| {
                    [
                        [c.force_horizontal_x_m, 0.0],
                        [c.force_vertical_x_m, side_z0],
                    ]
                })
                .collect();
            if !all_points.is_empty() {
                plot_ui.points(
                    Points::new(tr("Lastpunkte (alle Karten)"), PlotPoints::new(all_points))
                        .color(gray)
                        .radius(3.0)
                        .allow_hover(false),
                );
            }
            if let Some(card) = selected_rula {
                let vertical = arrow_length(card.force_vertical_n);
                let horizontal = arrow_length(card.force_horizontal_n);
                let x_v = card.force_vertical_x_m;
                let x_h = card.force_horizontal_x_m;
                if vertical != 0.0 {
                    plot_ui.arrows(
                        Arrows::new(
                            tr("F_V (vertikal, Seitenansicht)"),
                            PlotPoints::new(vec![[x_v, side_z0]]),
                            PlotPoints::new(vec![[x_v, side_z0 + vertical]]),
                        )
                        .color(color_vertical)
                        .tip_length(12.0)
                        .allow_hover(false),
                    );
                }
                if vertical != 0.0 {
                    plot_ui.text(
                        Text::new(
                            "",
                            PlotPoint::new(
                                x_v,
                                side_z0 + vertical + vertical.signum() * label_offset,
                            ),
                            RichText::new(trf!(
                                "F_V = {:.0} N (LF {})",
                                "F_V = {:.0} N (LC {})",
                                card.force_vertical_n,
                                card.load_case_vertical
                            ))
                            .size(LABEL_SIZE),
                        )
                        .color(color_vertical)
                        .anchor(label_anchor(x_v, vertical < 0.0)),
                    );
                }
                if horizontal != 0.0 {
                    plot_ui.arrows(
                        Arrows::new(
                            tr("F_H (seitlich, Draufsicht)"),
                            PlotPoints::new(vec![[x_h, 0.0]]),
                            PlotPoints::new(vec![[x_h, horizontal]]),
                        )
                        .color(color_horizontal)
                        .tip_length(12.0)
                        .allow_hover(false),
                    );
                }
                let mut text = trf!(
                    "F_H = {:.0} N (LF {})",
                    "F_H = {:.0} N (LC {})",
                    card.force_horizontal_n,
                    card.load_case_horizontal
                );
                if card.torsion_moment_n_m != 0.0 {
                    text.push_str(&format!("\nM_D = {:.0} N·m", card.torsion_moment_n_m));
                }
                let below = horizontal < 0.0;
                if horizontal != 0.0 || card.torsion_moment_n_m != 0.0 {
                    plot_ui.text(
                        Text::new(
                            "",
                            PlotPoint::new(
                                x_h,
                                horizontal + if below { -label_offset } else { label_offset },
                            ),
                            RichText::new(text).size(LABEL_SIZE),
                        )
                        .color(color_horizontal)
                        .anchor(label_anchor(x_h, below)),
                    );
                }
            }
        });
    let painter = canvas::plot_painter(ui, &response);
    if let Some(key) = app.view_state.fuselage_selection {
        for hit in hits.iter().filter(|h| h.key == key) {
            canvas::polyline(
                &painter,
                &response.transform,
                &hit.points,
                egui::Stroke::new(4.0, super::select_color(ui)),
            );
        }
    }
    let interaction = canvas::interact(&hits, &response, |_, _| {});
    if let Some(key) = interaction.clicked.or(table_click) {
        app.view_state.fuselage_selection = Some(key);
        app.view_state.scroll_to_selection = interaction.clicked.is_some();
        match key {
            FuselageKey::Rump(k) if interaction.clicked.is_some() => open_section = Some(k),
            FuselageKey::Station(i) => {
                // a RUMP card cut at this station -> also select it for the
                // cross-section page
                let x = app.fuselage.loads.y_m.get(i).copied().unwrap_or(0.0);
                if let Some(rump) = app
                    .rump_results
                    .iter()
                    .find(|r| (r.x_m - x).abs() < SAME_POSITION_M)
                {
                    app.view_state.section_y_m = rump.card.x_m;
                    app.view_state.section_fuselage = true;
                }
            }
            FuselageKey::LoadPoint { card, .. } => app.view_state.fuselage_case = card,
            _ => {}
        }
    }
    if let Some(k) = open_section {
        open_cross_section(app, k);
    }
    if let Some(line) = interaction.jump_line.or(jump) {
        app.jump_to_line(line);
    }
}

/// Loads of all RULA load cases at one cut station.
fn station_loads_table(app: &MulabitApp, ui: &mut egui::Ui, station: usize) {
    let loads = &app.fuselage.loads;
    let Some(&x) = loads.y_m.get(station) else {
        return;
    };
    ui.add_space(6.0);
    ui.separator();
    ui.strong(trf!(
        "Schnittlasten bei x_{station} = {x:.3} m",
        "Section loads at x_{station} = {x:.3} m"
    ));
    egui::Grid::new("rumpf_station")
        .striped(true)
        .show(ui, |ui| {
            for header in [tr("LF"), tr("Fall"), "Q [N]", "MB [N·m]", "MD [N·m]"] {
                ui.weak(header);
            }
            ui.end_row();
            for case in &app.fuselage_cases {
                let Some(cut) = case
                    .stations
                    .iter()
                    .find(|s| (s.y_m - x).abs() < SAME_POSITION_M)
                else {
                    continue;
                };
                ui.label(case.number.to_string());
                ui.label(&case.title);
                ui.monospace(format!("{:.0}", cut.shear_force_n));
                ui.monospace(format!("{:.0}", cut.bending_moment_n_m));
                ui.monospace(format!("{:.0}", cut.torsion_moment_n_m));
                ui.end_row();
            }
        });
}

#[cfg(test)]
mod tests {
    use super::*;
    use mulabit_core::aero::cards::RunOptions;
    use mulabit_core::tolerance::{FLOAT_EXACT, ROUNDING_NOISE};

    fn run(deck: &str) -> crate::compute::Computed {
        let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/legacy")
            .join(deck);
        crate::compute::compute_bytes(&std::fs::read(path).unwrap(), &RunOptions::default())
            .unwrap()
    }

    #[test]
    fn rula_cases_as_plot_cases() {
        let computed = run("LEGACY_RUMPF.DAT");
        let cases = case_views(&computed.fuselage, &computed.rula_cards);
        assert_eq!(computed.rula_cards.len(), 8);
        assert_eq!(cases.len(), 16);
        assert_eq!(computed.rump_results.len(), 5);
        // LF 1: vertical, F_V = -5420 N at x_FV = 6.060 m, cuts 3.5 .. 5.5
        let first = &cases[0];
        assert!(first.title.ends_with("(vertikal)"), "{}", first.title);
        assert_eq!(first.stations.len(), 5);
        assert!((first.stations[0].y_m - 3.5).abs() < FLOAT_EXACT);
        assert!((first.stations[0].shear_force_n + 5420.0).abs() < ROUNDING_NOISE);
        assert!(
            (first.stations[0].bending_moment_n_m - (6.060 - 3.5) * -5420.0).abs()
                < ROUNDING_NOISE * 5420.0,
            "{}",
            first.stations[0].bending_moment_n_m
        );
        // LF 12: horizontal of card 6, M_D = 895 N m
        assert!(cases[11].title.ends_with("(horizontal)"));
        assert!((cases[11].stations[2].torsion_moment_n_m - 895.0).abs() < ROUNDING_NOISE);
    }
}
