//! Materials & laminates: SCHI table with a bar chart per property (unit
//! switch: kgf/cm² <-> N/mm²), SCHA laminates as stacked layer bars
//! (thickness to scale, color = material). LIVT thicknesses are evaluated
//! at the cross-section station y.

use super::canvas::{self, Hit};
use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use crate::units::{label, to_display, Quantity, UnitSystem};
use egui_plot::{Bar, BarChart, Legend, Line, Plot, PlotPoints};
use mulabit_core::input::structure::{LayerThickness, Material, SectionState};
use mulabit_core::project::{
    CoreMaterial, MoistureState, PlyMaterial, PlyStrengths, BASE_CONDITION,
};

/// Half height of a laminate bar [rows] (rows are 1 apart; layout).
const LAMINATE_BAR_HALF_HEIGHT: f64 = 0.38;

/// Tolerance for "axis value is a whole row number" [rows]: only absorbs
/// floating-point noise of the plot's tick values.
const ROW_TICK_TOLERANCE: f64 = 1e-6;

/// Width of a material bar [rows] (bars are 1 apart; layout).
const MATERIAL_BAR_WIDTH: f64 = 0.7;

/// One material property shown in the table and the bar chart.
#[derive(Clone, Copy)]
pub struct MaterialProperty {
    /// column/button label (in the active language)
    pub name: fn() -> &'static str,
    /// physical quantity (None: density in g/cm³, not converted)
    pub quantity: Option<Quantity>,
    /// card value
    pub get: fn(&Material) -> f64,
}

/// The material properties (name, quantity, value).
pub const MATERIAL_PROPERTIES: [MaterialProperty; 6] = [
    MaterialProperty {
        name: || tr("E längs"),
        quantity: Some(Quantity::Modulus),
        get: |m| m.modulus_x,
    },
    MaterialProperty {
        name: || tr("E quer"),
        quantity: Some(Quantity::Modulus),
        get: |m| m.modulus_y,
    },
    MaterialProperty {
        name: || "G",
        quantity: Some(Quantity::Modulus),
        get: |m| m.shear_modulus,
    },
    MaterialProperty {
        name: || tr("Dichte"),
        quantity: None,
        get: |m| m.density_g_per_cm3,
    },
    MaterialProperty {
        name: || tr("σ zul"),
        quantity: Some(Quantity::Modulus),
        get: |m| m.sigma_allowable,
    },
    MaterialProperty {
        name: || tr("τ zul"),
        quantity: Some(Quantity::Modulus),
        get: |m| m.tau_allowable,
    },
];

/// Property in the display unit (honours the `N` marker of the card).
pub fn material_display_value(
    material: &Material,
    quantity: Option<Quantity>,
    card_value: f64,
    units: UnitSystem,
) -> f64 {
    match quantity {
        None => card_value,
        Some(quantity) => {
            // card value -> kgf/cm² (original), then possibly -> N/mm²
            let value_kgf_per_cm2 = if material.values_in_n_per_cm2 {
                card_value / mulabit_core::consts::G0
            } else {
                card_value
            };
            to_display(units, quantity, value_kgf_per_cm2)
        }
    }
}

fn unit_label(quantity: Option<Quantity>, units: UnitSystem) -> &'static str {
    quantity.map_or("g/cm³", |q| label(units, q))
}

/// One layer of a laminate stack.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StackLayer {
    /// material number (SCHI)
    pub material: i32,
    /// depth of the outer face from the outside [mm]
    pub z_start_mm: f64,
    /// depth of the inner face from the outside [mm]
    pub z_end_mm: f64,
}

/// Layers of a laminate from the outside inwards (material 0 and layers of
/// zero thickness are skipped, but still advance the depth).
pub fn layer_stack(state: &SectionState, laminate: usize, y: f64) -> Vec<StackLayer> {
    let mut depth_mm = 0.0;
    let mut out = Vec::new();
    if let Some(lam) = state.laminates.get(&laminate) {
        for layer in &lam.layers {
            let thickness_mm = state.layer_thickness_mm(layer, y).max(0.0);
            if layer.material != 0 && thickness_mm > 0.0 {
                out.push(StackLayer {
                    material: layer.material,
                    z_start_mm: depth_mm,
                    z_end_mm: depth_mm + thickness_mm,
                });
            }
            depth_mm += thickness_mm;
        }
    }
    out
}

/// Layer rectangle in the laminate plot.
struct LayerRect {
    corners: [[f64; 2]; 4],
    material: i32,
    selected: bool,
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let structure = &app.input.structure;
    // choose the card state (0 = end of file, k = after STRT card k)
    let state_count = structure.strt_cards.len();
    if app.view_state.laminate_card_state > state_count {
        app.view_state.laminate_card_state = 0;
    }
    let state: SectionState = if app.view_state.laminate_card_state == 0 {
        structure.final_state.clone()
    } else {
        structure.strt_cards[app.view_state.laminate_card_state - 1]
            .state
            .clone()
    };
    if state.materials.is_empty() && state.laminates.is_empty() {
        ui.heading(tr("Werkstoffe & Laminate"));
        ui.label(tr("Keine SCHI/SCHA-Karten in dieser Datei."));
        return;
    }
    let units = app.persistent.units;
    let dark = ui.visuals().dark_mode;
    let y = app.view_state.section_y_m;
    ui.horizontal_wrapped(|ui| {
        ui.label(tr("Kartenstand:"));
        egui::ComboBox::from_id_salt("lam_state")
            .selected_text(if app.view_state.laminate_card_state == 0 {
                tr("Dateiende").to_string()
            } else {
                trf!(
                    "STRT-Karte {} (Z. {})",
                    "STRT card {} (l. {})",
                    app.view_state.laminate_card_state,
                    structure.strt_cards[app.view_state.laminate_card_state - 1].line + 1
                )
            })
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut app.view_state.laminate_card_state, 0, tr("Dateiende"));
                for (i, card) in structure.strt_cards.iter().enumerate() {
                    let ys: Vec<String> =
                        card.stations_m.iter().map(|y| format!("{y:.3}")).collect();
                    ui.selectable_value(
                        &mut app.view_state.laminate_card_state,
                        i + 1,
                        trf!(
                            "STRT-Karte {} (Z. {}): y = {}",
                            "STRT card {} (l. {}): y = {}",
                            i + 1,
                            card.line + 1,
                            ys.join(" ")
                        ),
                    );
                }
            });
        ui.separator();
        ui.label(trf!(
            "LIVT-Dicken bei y = {y:.3} m (Querschnitts-Station)",
            "LIVT thicknesses at y = {y:.3} m (cross-section station)"
        ));
        ui.separator();
        ui.label(tr("Einheit:"));
        ui.selectable_value(&mut app.persistent.units, UnitSystem::Original, "kgf/cm²");
        ui.selectable_value(&mut app.persistent.units, UnitSystem::Si, "N/mm²");
    });
    let mut jump = None;
    // ---- material table + bars ----
    egui::Panel::top("mat_top")
        .resizable(true)
        .default_size(ui.available_height() * 0.5)
        .show(ui, |ui| {
            egui::Panel::left("mat_tab")
                .resizable(true)
                .default_size(560.0)
                .show(ui, |ui| {
                    ui.strong(trf!(
                        "Werkstoffe (SCHI) – Moduln/Festigkeiten in {}",
                        "Materials (SCHI) – moduli/strengths in {}",
                        label(units, Quantity::Modulus)
                    ));
                    egui::ScrollArea::both().show(ui, |ui| {
                        egui::Grid::new("mat_grid").striped(true).show(ui, |ui| {
                            for header in [
                                tr("Nr"),
                                tr("Bezeichnung"),
                                tr("E längs"),
                                tr("E quer"),
                                "G",
                                "ρ g/cm³",
                                tr("σ zul"),
                                tr("τ zul"),
                            ] {
                                ui.weak(header);
                            }
                            ui.end_row();
                            for material in &state.materials {
                                let selected =
                                    app.view_state.material_selection == Some(material.number);
                                ui.horizontal(|ui| {
                                    let (swatch, painter) = ui.allocate_painter(
                                        egui::vec2(10.0, 10.0),
                                        egui::Sense::hover(),
                                    );
                                    painter.rect_filled(
                                        swatch.rect,
                                        1.0,
                                        super::entity_fill(dark, material.number as i64),
                                    );
                                    let response = ui.selectable_label(
                                        selected,
                                        format!("{:2}", material.number),
                                    );
                                    if selected && app.view_state.scroll_to_selection {
                                        response.scroll_to_me(Some(egui::Align::Center));
                                    }
                                    if response.clicked() {
                                        app.view_state.material_selection = Some(material.number);
                                    }
                                    if response.double_clicked() {
                                        jump = Some(material.line);
                                    }
                                    if material.card_number.trim_start_matches('0')
                                        != material.number.to_string()
                                    {
                                        response.on_hover_text(trf!("auf der Karte steht '{}' – das Originalprogramm nummeriert nach Reihenfolge", "the card says '{}' – the original numbers by order", material.card_number));
                                    }
                                });
                                ui.label(&material.name);
                                for property in MATERIAL_PROPERTIES {
                                    let value = material_display_value(
                                        material,
                                        property.quantity,
                                        (property.get)(material),
                                        units,
                                    );
                                    ui.monospace(if property.quantity.is_none() {
                                        format!("{value:.3}")
                                    } else {
                                        format!("{value:.1}")
                                    });
                                }
                                ui.end_row();
                            }
                        });
                    });
                });
            ui.horizontal(|ui| {
                for (i, property) in MATERIAL_PROPERTIES.iter().enumerate() {
                    ui.selectable_value(&mut app.view_state.material_property, i, (property.name)());
                }
            });
            let property = MATERIAL_PROPERTIES[app
                .view_state
                .material_property
                .min(MATERIAL_PROPERTIES.len() - 1)];
            let bars: Vec<Bar> = state
                .materials
                .iter()
                .map(|material| {
                    let value = material_display_value(
                        material,
                        property.quantity,
                        (property.get)(material),
                        units,
                    );
                    Bar::new(material.number as f64, value)
                        .width(MATERIAL_BAR_WIDTH)
                        .fill(super::entity_fill(dark, material.number as i64))
                        .stroke(egui::Stroke::new(
                            if app.view_state.material_selection == Some(material.number) {
                                2.5
                            } else {
                                0.0
                            },
                            super::select_color(ui),
                        ))
                        .name(format!("{} {}", material.number, material.name))
                })
                .collect();
            let response = Plot::new("mat_bars")
                .x_axis_label(tr("Werkstoff-Nr."))
                .y_axis_label(format!(
                    "{} [{}]",
                    (property.name)(),
                    unit_label(property.quantity, units)
                ))
                .allow_scroll(false)
                .show(ui, |plot_ui| {
                    plot_ui.bar_chart(BarChart::new((property.name)(), bars).element_formatter(
                        Box::new(move |bar, _| format!("{}\n{:.4}", bar.name, bar.value)),
                    ));
                });
            if response.response.clicked() {
                if let Some(pos) = response.response.hover_pos() {
                    let value = response.transform.value_from_position(pos);
                    let number = value.x.round() as usize;
                    if number >= 1 && number <= state.materials.len() {
                        app.view_state.material_selection = Some(number);
                        app.view_state.scroll_to_selection = true;
                    }
                }
            }
        });
    // ---- laminates ----
    let laminate_numbers: Vec<usize> = state.laminates.keys().copied().collect();
    let mut hits: Vec<Hit<(usize, usize)>> = Vec::new();
    let mut rects: Vec<LayerRect> = Vec::new();
    let mut max_thickness_mm: f64 = 1.0;
    for (row, &laminate) in laminate_numbers.iter().enumerate() {
        let row_y = -(row as f64);
        let lam = &state.laminates[&laminate];
        for (layer_index, layer) in layer_stack(&state, laminate, y).into_iter().enumerate() {
            let (z_start, z_end) = (layer.z_start_mm, layer.z_end_mm);
            let corners = [
                [z_start, row_y - LAMINATE_BAR_HALF_HEIGHT],
                [z_end, row_y - LAMINATE_BAR_HALF_HEIGHT],
                [z_end, row_y + LAMINATE_BAR_HALF_HEIGHT],
                [z_start, row_y + LAMINATE_BAR_HALF_HEIGHT],
            ];
            let material = layer.material;
            let material_name = state
                .material(material)
                .map_or("?".into(), |m| m.name.clone());
            let thickness_source = lam
                .layers
                .iter()
                .filter(|x| x.material != 0)
                .nth(layer_index)
                .and_then(|x| match x.thickness {
                    LayerThickness::Livt(n) => Some(trf!(
                        " (LIVT {n} bei y = {y:.3} m)",
                        " (LIVT {n} at y = {y:.3} m)"
                    )),
                    _ => None,
                })
                .unwrap_or_default();
            hits.push(Hit::area(
                (laminate, layer_index),
                corners.to_vec(),
                trf!(
                    "Laminat {laminate}, Lage {}: Werkstoff {material} {material_name}\nt = {:.3} mm{thickness_source}, z = {z_start:.3} … {z_end:.3} mm",
                    "Laminate {laminate}, ply {}: material {material} {material_name}\nt = {:.3} mm{thickness_source}, z = {z_start:.3} … {z_end:.3} mm",
                    layer_index + 1,
                    z_end - z_start
                ),
                Some(lam.line),
            ));
            rects.push(LayerRect {
                corners,
                material,
                selected: app.view_state.material_selection == Some(material as usize),
            });
            max_thickness_mm = max_thickness_mm.max(z_end);
        }
    }
    ui.strong(tr(
        "Laminate (SCHA) – Lagen von außen nach innen, Dicke maßstäblich, Farbe = Werkstoff",
    ));
    let text_color = ui.visuals().text_color();
    let response = Plot::new("lam_bars")
        .legend(Legend::default().position(egui_plot::Corner::RightBottom))
        .show_x(false)
        .show_y(false)
        .x_axis_label(tr("Dicke [mm]"))
        .y_axis_label(tr("Laminat"))
        .y_axis_formatter(move |mark, _| {
            let row = -mark.value;
            if row >= 0.0 && (row - row.round()).abs() < ROW_TICK_TOLERANCE {
                laminate_numbers
                    .get(row.round() as usize)
                    .map_or(String::new(), |l| l.to_string())
            } else {
                String::new()
            }
        })
        .include_x(0.0)
        .include_x(max_thickness_mm * 1.05)
        .show(ui, |plot_ui| {
            for rect in &rects {
                plot_ui.line(
                    Line::new("", PlotPoints::new(rect.corners.to_vec()))
                        .allow_band(false)
                        .color(egui::Color32::TRANSPARENT)
                        .allow_hover(false),
                );
            }
            let mut seen: Vec<i32> = rects.iter().map(|r| r.material).collect();
            seen.sort();
            seen.dedup();
            for material in seen {
                let name = state
                    .material(material)
                    .map_or(String::new(), |x| x.name.clone());
                plot_ui.line(
                    Line::new(
                        format!("{material} {name}"),
                        PlotPoints::new(vec![[0.0, 0.0]]),
                    )
                    .allow_band(false)
                    .color(super::entity_fill(dark, material as i64))
                    .width(6.0)
                    .allow_hover(false),
                );
            }
        });
    let painter = canvas::plot_painter(ui, &response);
    for rect in &rects {
        let corners = &rect.corners;
        canvas::fill_strip(
            &painter,
            &response.transform,
            &[corners[0], corners[1]],
            &[corners[3], corners[2]],
            super::entity_fill(dark, rect.material as i64),
        );
        let mut ring = corners.to_vec();
        ring.push(corners[0]);
        let stroke = if rect.selected {
            egui::Stroke::new(2.5, super::select_color(ui))
        } else {
            egui::Stroke::new(0.5, text_color.gamma_multiply(0.5))
        };
        canvas::polyline(&painter, &response.transform, &ring, stroke);
    }
    let interaction = canvas::interact(&hits, &response, |_, _| {});
    if let Some((laminate, layer_index)) = interaction.clicked {
        app.view_state.laminate_selection = Some(laminate);
        if let Some(layer) = layer_stack(&state, laminate, y).get(layer_index) {
            app.view_state.material_selection = Some(layer.material as usize);
            app.view_state.scroll_to_selection = true;
        }
    }
    if let Some(line) = interaction.jump_line.or(jump) {
        app.jump_to_line(line);
    }
    let laminates = app
        .project
        .as_ref()
        .and_then(|p| p.built.input_project().laminates.as_ref());
    if let Some(laminates) = laminates {
        for ply in &laminates.ply_materials {
            ply_conditions(ui, ply);
        }
        for core in &laminates.core_materials {
            core_conditions(ui, core);
        }
    }
}

/// One column of the table of data sets.
struct DataSet {
    /// Condition with its moisture state.
    heading: String,
    source: String,
    /// Test temperature [deg C]; None for the base values.
    temperature_c: Option<f64>,
    /// Values in the order of the table rows.
    values: Vec<Option<f64>>,
}

/// A read-only table of material data sets: one column per condition.
fn condition_table(ui: &mut egui::Ui, name: &str, rows: &[&str], sets: &[DataSet]) {
    ui.separator();
    ui.strong(trf!(
        "Datensätze je Bedingung: {}",
        "Data sets per condition: {}",
        name
    ));
    egui::Grid::new(("conditions", name))
        .striped(true)
        .show(ui, |ui| {
            ui.strong(tr("Bedingung"));
            for set in sets {
                ui.strong(&set.heading).on_hover_text(&set.source);
            }
            ui.end_row();
            ui.label("T [°C]");
            for set in sets {
                ui.label(set.temperature_c.map_or("–".into(), |t| format!("{t}")));
            }
            ui.end_row();
            for (i, row) in rows.iter().enumerate() {
                ui.label(*row);
                for set in sets {
                    ui.label(set.values[i].map_or("–".into(), |v| format!("{v}")));
                }
                ui.end_row();
            }
        });
}

/// Heading of a data set: condition and moisture.
fn condition_heading(condition: &str, moisture: MoistureState) -> String {
    format!("{condition} ({})", tr(moisture.label()))
}

/// The data sets of a ply material (read-only); nothing with the base
/// values alone.
pub fn ply_conditions(ui: &mut egui::Ui, ply: &PlyMaterial) {
    if ply.conditions.is_empty() {
        return;
    }
    let values = |e1, e2, g12, nu12, s: &PlyStrengths| {
        [
            e1,
            e2,
            g12,
            nu12,
            s.tension_1_mpa,
            s.compression_1_mpa,
            s.tension_2_mpa,
            s.compression_2_mpa,
            s.shear_12_mpa,
        ]
        .map(Some)
        .to_vec()
    };
    let mut sets = vec![DataSet {
        heading: BASE_CONDITION.to_string(),
        source: ply.source.clone().unwrap_or_default(),
        temperature_c: None,
        values: values(ply.e1_mpa, ply.e2_mpa, ply.g12_mpa, ply.nu12, &ply.strength),
    }];
    sets.extend(ply.conditions.iter().map(|c| DataSet {
        heading: condition_heading(&c.condition, c.moisture),
        source: c.source.clone(),
        temperature_c: Some(c.temperature_c),
        values: values(c.e1_mpa, c.e2_mpa, c.g12_mpa, c.nu12, &c.strength),
    }));
    let rows = [
        "E1 [MPa]",
        "E2 [MPa]",
        "G12 [MPa]",
        "ν12",
        "X_t [MPa]",
        "X_c [MPa]",
        "Y_t [MPa]",
        "Y_c [MPa]",
        "S [MPa]",
    ];
    condition_table(ui, &ply.name, &rows, &sets);
}

/// The data sets of a core material (read-only); nothing with the base
/// values alone.
pub fn core_conditions(ui: &mut egui::Ui, core: &CoreMaterial) {
    if core.conditions.is_empty() {
        return;
    }
    let mut sets = vec![DataSet {
        heading: BASE_CONDITION.to_string(),
        source: core.source.clone().unwrap_or_default(),
        temperature_c: None,
        values: vec![
            Some(core.shear_modulus_xz_mpa),
            Some(core.shear_modulus_yz_mpa),
            Some(core.e_in_plane_mpa),
            Some(core.g_in_plane_mpa),
            core.shear_strength_xz_mpa.or(core.shear_strength_yz_mpa),
            core.shear_strength_yz_mpa,
            core.compressive_strength_mpa,
            core.e_through_thickness_mpa,
        ],
    }];
    sets.extend(core.conditions.iter().map(|c| DataSet {
        heading: condition_heading(&c.condition, c.moisture),
        source: c.source.clone(),
        temperature_c: Some(c.temperature_c),
        values: vec![
            Some(c.shear_modulus_xz_mpa),
            Some(c.shear_modulus_yz_mpa),
            Some(c.e_in_plane_mpa),
            Some(c.g_in_plane_mpa),
            c.shear_strength_xz_mpa.or(c.shear_strength_yz_mpa),
            c.shear_strength_yz_mpa,
            c.compressive_strength_mpa,
            c.e_through_thickness_mpa,
        ],
    }));
    let rows = [
        "G_xz [MPa]",
        "G_yz [MPa]",
        tr("E in der Ebene [MPa]"),
        tr("G in der Ebene [MPa]"),
        tr("Schubfestigkeit L, τ_xz [MPa]"),
        tr("Schubfestigkeit W, τ_yz [MPa]"),
        tr("Druckfestigkeit [MPa]"),
        "E_z [MPa]",
    ];
    condition_table(ui, &core.name, &rows, &sets);
}

#[cfg(test)]
mod tests {
    use super::*;
    use mulabit_core::input::structure::*;

    #[test]
    fn stack_and_units() {
        let mut state = SectionState::default();
        state.livt_tables.push(LivtTable {
            number: 1,
            points: mulabit_core::input::span_points(&[0.0, 4.0, 1.0, 2.0]),
            line: 0,
            comment: String::new(),
        });
        state.laminates.insert(
            3,
            Laminate {
                number: 3,
                layers: vec![
                    Layer {
                        material: 1,
                        thickness: LayerThickness::Mm(0.5),
                    },
                    Layer {
                        material: 0,
                        thickness: LayerThickness::Mm(0.0),
                    },
                    Layer {
                        material: 2,
                        thickness: LayerThickness::Livt(1),
                    },
                ],
                line: 0,
                comment: String::new(),
            },
        );
        let stack = layer_stack(&state, 3, 0.5);
        assert_eq!(
            stack,
            vec![
                StackLayer {
                    material: 1,
                    z_start_mm: 0.0,
                    z_end_mm: 0.5
                },
                StackLayer {
                    material: 2,
                    z_start_mm: 0.5,
                    z_end_mm: 3.5
                }
            ]
        );
        let material = Material {
            number: 1,
            card_number: "01".into(),
            name: "x".into(),
            modulus_x: 1000.0,
            modulus_y: 0.0,
            shear_modulus: 0.0,
            density_g_per_cm3: 1.5,
            sigma_allowable: 0.0,
            tau_allowable: 0.0,
            values_in_n_per_cm2: false,
            line: 0,
        };
        assert_eq!(
            material_display_value(
                &material,
                Some(Quantity::Modulus),
                1000.0,
                UnitSystem::Original
            ),
            1000.0
        );
        assert!(
            (material_display_value(&material, Some(Quantity::Modulus), 1000.0, UnitSystem::Si)
                - 98.0665)
                .abs()
                < 1e-9
        );
        assert_eq!(
            material_display_value(&material, None, 1.5, UnitSystem::Si),
            1.5
        );
        let material_newton = Material {
            values_in_n_per_cm2: true,
            ..material
        };
        // 1000 N/cm² = 10 N/mm²
        assert!(
            (material_display_value(
                &material_newton,
                Some(Quantity::Modulus),
                1000.0,
                UnitSystem::Si
            ) - 10.0)
                .abs()
                < 1e-9
        );
    }
}
