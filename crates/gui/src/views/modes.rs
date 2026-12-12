//! Normal modes of the project's stick model (ROADMAP step 7,
//! docs/MODES.md "GUI"): frequency table; the model (beams coloured by a
//! section quantity, point masses, rigid links, mass-centre line) or the
//! deflected shape of the selected mode, animated or static, in three
//! orthographic views or a rotatable 3D view, with picking; distributions
//! of the section quantities per component.

use super::stick_view::{self, Camera, Display, Quantity, Scene};
use crate::app::MulabitApp;
use crate::i18n::tr;
use crate::trf;
use egui::RichText;
use mulabit_core::project::modes::{
    Deformation, ModeClass, ModeOut, ModesReport, StaticBalance, StickComponent, Symmetry,
    WingModePair,
};
use mulabit_core::project::HorizontalSurfaceRole;

/// What the page shows.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Page {
    /// The model (section quantity, masses, links).
    Model,
    /// The deflected shape of the selected mode.
    Shape,
    /// Distributions of the section quantities per component.
    Distributions,
}

/// Default amplitude of the drawn shape relative to the model span [-]
/// (the shapes are scaled to a largest translation of 1 m).
pub const DEFAULT_AMPLITUDE_OF_SPAN: f64 = 0.08;
/// Period of the animation [s].
const ANIMATION_PERIOD_S: f64 = 1.5;

/// Label of a classified mode in the GUI language; `role`: role of the
/// horizontal surface.
pub fn mode_label(class: &ModeClass, role: HorizontalSurfaceRole) -> String {
    let component = stick_view::component_name(class.component, role);
    let deformation = match (class.component, class.deformation) {
        (StickComponent::Fuselage, Deformation::VerticalBending) => tr("Vertikalbiegung"),
        (StickComponent::Fuselage, Deformation::InPlaneBending) => tr("Seitenbiegung"),
        (StickComponent::VerticalTail, Deformation::VerticalBending) => tr("Seitenbiegung"),
        (StickComponent::VerticalTail, Deformation::InPlaneBending) => tr("Längsbiegung"),
        (StickComponent::HorizontalTail, Deformation::VerticalBending) if role.is_v_tail() => {
            tr("Flächenbiegung")
        }
        (_, Deformation::VerticalBending) => tr("Biegung"),
        (_, Deformation::InPlaneBending) => tr("Schwenkbiegung"),
        (_, Deformation::Torsion) => tr("Torsion"),
        (_, Deformation::Axial) => tr("längs"),
        (_, Deformation::Rotation) => tr("Drehschwingung"),
    };
    let symmetry = match class.symmetry {
        Symmetry::Symmetric => tr("symmetrisch"),
        Symmetry::Antisymmetric => tr("antisymmetrisch"),
    };
    format!("{}. {component} {deformation} {symmetry}", class.order)
}

fn label_of(mode: &ModeOut, role: HorizontalSurfaceRole) -> String {
    match &mode.classification {
        Some(class) => mode_label(class, role),
        None if mode.rigid_body => tr("Starrkörperform").to_string(),
        None => "–".to_string(),
    }
}

/// Span of the model (largest extent of the node cloud) [m].
fn model_size(report: &ModesReport) -> f64 {
    let mut size = 0.0_f64;
    for k in 0..3 {
        let (min, max) = report
            .nodes
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), n| {
                (lo.min(n.position_m[k]), hi.max(n.position_m[k]))
            });
        if max > min {
            size = size.max(max - min);
        }
    }
    size.max(1.0)
}

/// Ratio with its mode pair as text ("–" without a pair).
fn ratio_text(ratio: Option<f64>, pair: &Option<WingModePair>) -> String {
    match (ratio, pair) {
        (Some(r), Some(p)) => trf!(
            "{:.2} (Formen {}/{})",
            "{:.2} (modes {}/{})",
            r,
            p.torsion_mode,
            p.bending_mode
        ),
        _ => super::NOT_EVALUATED_TEXT.to_string(),
    }
}

/// The control surfaces of the model (right side): static moment about
/// the hinge line, hinge inertia, actuator stiffness and the uncoupled
/// rotation frequency.
fn control_surface_table(ui: &mut egui::Ui, report: &ModesReport) {
    let surfaces: Vec<_> = report
        .control_surfaces
        .iter()
        .filter(|s| s.side > 0.0)
        .collect();
    if surfaces.is_empty() {
        return;
    }
    ui.add_space(6.0);
    ui.strong(tr("Ruder (Scharnierlinie)"))
        .on_hover_text(tr(
            "Statisches Moment von Ruder und Massenausgleich um die Scharnierlinie (positiv: Schwerpunkt hinter der Scharnierlinie, unterausgeglichen), Massenträgheitsmoment um die Scharnierlinie, Stellsystemsteifigkeit und Drehfrequenz des starren Ruders auf der Stellsystemfeder bei festgehaltenem Mutterbauteil.",
        ));
    egui::Grid::new("modes_surfaces")
        .striped(true)
        .num_columns(5)
        .show(ui, |ui| {
            ui.label(RichText::new(tr("Ruder")).small().strong());
            ui.label(RichText::new(tr("S [kg·m]")).small().strong());
            ui.label(RichText::new(tr("I [kg·m²]")).small().strong());
            ui.label(RichText::new(tr("k [N·m/rad]")).small().strong());
            ui.label(RichText::new(tr("f₀ [Hz]")).small().strong());
            ui.end_row();
            for s in surfaces {
                let balance = match s.static_balance {
                    StaticBalance::Underbalanced => tr("unterausgeglichen"),
                    StaticBalance::Balanced => tr("ausgeglichen"),
                    StaticBalance::Overbalanced => tr("überausgeglichen"),
                };
                ui.label(RichText::new(&s.label).small());
                ui.label(RichText::new(format!("{:+.4}", s.static_moment_kg_m)).small())
                    .on_hover_text(balance);
                ui.label(RichText::new(format!("{:.4}", s.hinge_inertia_kg_m2)).small());
                ui.label(
                    RichText::new(match (s.hinged, s.actuator_stiffness_n_m_per_rad) {
                        (false, _) => tr("starre Masse").to_string(),
                        (true, Some(k)) => format!("{k:.0}"),
                        (true, None) => tr("starr").to_string(),
                    })
                    .small(),
                );
                ui.label(
                    RichText::new(
                        s.uncoupled_rotation_frequency_hz
                            .map_or_else(|| "–".to_string(), |f| format!("{f:.2}")),
                    )
                    .small(),
                );
                ui.end_row();
            }
        });
}

/// The page.
pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let Some(state) = app.project.as_ref() else {
        ui.heading(tr("Eigenformen"));
        ui.label(tr("Kein Projekt geöffnet."));
        return;
    };
    let Some(report) = state.run.modes.as_ref() else {
        ui.heading(tr("Eigenformen"));
        ui.label(tr("Keine Eigenformen gerechnet."));
        return;
    };
    ui.horizontal_wrapped(|ui| {
        ui.heading(tr("Eigenformen"));
        ui.label(trf!(
            "Stabmodell, Massenfall {}, {:.1} kg, {} Knoten, {} Balken, {} Punktmassen, {} Freiheitsgrade",
            "Stick model, mass case {}, {:.1} kg, {} nodes, {} beams, {} point masses, {} DOFs",
            report.mass_case,
            report.model_mass_kg,
            report.nodes.len(),
            report.beams.len(),
            report.point_masses.len(),
            report.dof_count
        ));
    });
    if report.modes.is_empty() {
        for note in &report.notes {
            ui.colored_label(super::status_warning(ui.visuals().dark_mode), note);
        }
        return;
    }
    let vs = &mut app.view_state;
    let mut selected = vs.modes_selection.min(report.modes.len() - 1);
    egui::Panel::left("modes_table")
        .resizable(true)
        .default_size(360.0)
        .show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                egui::Grid::new("modes_grid")
                    .striped(true)
                    .num_columns(4)
                    .show(ui, |ui| {
                        ui.strong(tr("Nr."));
                        ui.strong(tr("f [Hz]"));
                        ui.strong(tr("gen. Masse [kg]"));
                        ui.strong(tr("Form"));
                        ui.end_row();
                        for (i, mode) in report.modes.iter().enumerate() {
                            if ui
                                .selectable_label(i == selected, mode.number.to_string())
                                .clicked()
                            {
                                selected = i;
                                if vs.modes_page == Page::Model {
                                    vs.modes_page = Page::Shape;
                                }
                            }
                            ui.label(format!("{:.3}", mode.frequency_hz));
                            ui.label(format!("{:.3}", mode.generalized_mass_kg));
                            ui.label(label_of(mode, report.horizontal_surface_role));
                            ui.end_row();
                        }
                    });
                ui.add_space(6.0);
                ui.label(trf!(
                    "f Torsion / f Biegung Flügel: symmetrisch {}, antisymmetrisch {}",
                    "f torsion / f bending wing: symmetric {}, antisymmetric {}",
                    ratio_text(
                        report.wing_torsion_bending_ratio_symmetric,
                        &report.wing_mode_pair_symmetric
                    ),
                    ratio_text(
                        report.wing_torsion_bending_ratio_antisymmetric,
                        &report.wing_mode_pair_antisymmetric
                    )
                ))
                .on_hover_text(tr(
                    "Einfacher Flatterindikator: ein Verhältnis nahe 1 (unter etwa 1,5 … 2) verlangt eine Flatteruntersuchung; keine Flatterrechnung. Gesucht unter den ersten 40 elastischen Formen, auch jenseits der Tabelle.",
                ));
                control_surface_table(ui, report);
                if let Some(picked) = vs.modes_picked {
                    ui.add_space(6.0);
                    ui.separator();
                    ui.strong(tr("Auswahl"));
                    ui.label(RichText::new(stick_view::pick_text(report, picked)).small());
                }
                ui.add_space(6.0);
                for note in &report.notes {
                    ui.label(RichText::new(note).small());
                }
            });
        });
    let mode = report.modes.get(selected);
    ui.horizontal_wrapped(|ui| {
        ui.selectable_value(&mut vs.modes_page, Page::Model, tr("Modell"));
        ui.selectable_value(&mut vs.modes_page, Page::Shape, tr("Eigenform"));
        ui.selectable_value(&mut vs.modes_page, Page::Distributions, tr("Verteilungen"));
        ui.separator();
        if vs.modes_page == Page::Distributions {
            let components = super::stick_plots::components(report);
            // the selection of another project (e.g. its fin)
            if !components.contains(&vs.modes_plot_component) {
                vs.modes_plot_component =
                    components.first().copied().unwrap_or(StickComponent::Wing);
            }
            for component in components {
                ui.selectable_value(
                    &mut vs.modes_plot_component,
                    component,
                    stick_view::component_name(component, report.horizontal_surface_role),
                );
            }
            return;
        }
        ui.selectable_value(&mut vs.modes_3d, false, tr("3 Risse"));
        ui.selectable_value(&mut vs.modes_3d, true, tr("3D"))
            .on_hover_text(tr(
                "Ziehen: drehen · Mausrad: zoomen · Doppelklick: Ausgangsansicht",
            ));
        ui.separator();
        match vs.modes_page {
            Page::Model => {
                egui::ComboBox::from_id_salt("modes_quantity")
                    .selected_text(vs.modes_quantity.label())
                    .show_ui(ui, |ui| {
                        for q in Quantity::ALL {
                            ui.selectable_value(&mut vs.modes_quantity, q, q.label());
                        }
                    });
                ui.checkbox(&mut vs.modes_labels, tr("Beschriftung"));
            }
            _ => {
                ui.label(tr("Amplitude:"));
                ui.add(egui::Slider::new(&mut vs.modes_amplitude, 0.0..=0.3).fixed_decimals(2))
                    .on_hover_text(tr("Größte Verschiebung relativ zur Modellgröße"));
                ui.checkbox(&mut vs.modes_animate, tr("animieren"));
                if let Some(mode) = mode {
                    ui.strong(format!(
                        "{} {}: {:.3} Hz",
                        tr("Form"),
                        mode.number,
                        mode.frequency_hz
                    ));
                    ui.label(label_of(mode, report.horizontal_surface_role));
                }
            }
        }
    });
    if vs.modes_page == Page::Distributions {
        egui::ScrollArea::vertical().show(ui, |ui| {
            super::stick_plots::show(ui, report, vs.modes_plot_component);
        });
        vs.modes_selection = selected;
        return;
    }
    if vs.modes_page == Page::Model {
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new(vs.modes_quantity.symbol()).small().strong());
            stick_view::color_bar(ui, report, vs.modes_quantity);
            ui.separator();
            stick_view::legend(ui);
        });
    }
    let phase = if vs.modes_animate && vs.modes_page == Page::Shape {
        ui.ctx().request_repaint();
        let t = ui.input(|i| i.time);
        (2.0 * std::f64::consts::PI * t / ANIMATION_PERIOD_S).sin()
    } else {
        1.0
    };
    let scene = Scene {
        report,
        mode,
        // the largest drawn motion (trailing edges included) = amplitude
        factor: vs.modes_amplitude * model_size(report) * phase
            / mode.map_or(1.0, |m| stick_view::largest_drawn_motion(report, m)),
        display: if vs.modes_page == Page::Model {
            Display::Model
        } else {
            Display::Shape
        },
        quantity: vs.modes_quantity,
        labels: vs.modes_labels,
        picked: vs.modes_picked,
    };
    let width = ui.available_width();
    let mut results = Vec::new();
    if vs.modes_3d {
        let camera = Camera::orbit(vs.modes_azimuth_deg, vs.modes_elevation_deg);
        let size = egui::vec2(width, ui.available_height().max(200.0));
        let title = trf!(
            "3D (Azimut {:.0}°, Elevation {:.0}°)",
            "3D (azimuth {:.0}°, elevation {:.0}°)",
            vs.modes_azimuth_deg,
            vs.modes_elevation_deg
        );
        let result = stick_view::view(ui, &scene, &camera, size, vs.modes_zoom, &title, true);
        vs.modes_azimuth_deg =
            (vs.modes_azimuth_deg - stick_view::rotate_deg(result.drag.x)).rem_euclid(360.0);
        vs.modes_elevation_deg =
            (vs.modes_elevation_deg + stick_view::rotate_deg(result.drag.y)).clamp(-89.0, 89.0);
        vs.modes_zoom = stick_view::zoomed(vs.modes_zoom, result.scroll);
        if result.double_clicked {
            vs.modes_azimuth_deg = stick_view::DEFAULT_AZIMUTH_DEG;
            vs.modes_elevation_deg = stick_view::DEFAULT_ELEVATION_DEG;
            vs.modes_zoom = 1.0;
        }
        results.push(result);
    } else {
        let gap = ui.spacing().item_spacing.y;
        let height = ((ui.available_height() - 2.0 * gap) / 3.0).max(120.0);
        for (camera, title) in [
            (Camera::TOP, tr("Draufsicht (x nach rechts, y nach oben)")),
            (
                Camera::SIDE,
                tr("Seitenansicht (x nach rechts, z nach oben)"),
            ),
            (
                Camera::FRONT,
                tr("Vorderansicht (y nach links, z nach oben)"),
            ),
        ] {
            let result = stick_view::view(
                ui,
                &scene,
                &camera,
                egui::vec2(width, height),
                vs.modes_zoom_views,
                title,
                false,
            );
            vs.modes_zoom_views = stick_view::zoomed(vs.modes_zoom_views, result.scroll);
            if result.double_clicked {
                vs.modes_zoom_views = 1.0;
            }
            results.push(result);
        }
    }
    for result in results {
        if let Some(picked) = result.clicked {
            vs.modes_picked = if vs.modes_picked == Some(picked) {
                None
            } else {
                Some(picked)
            };
        }
    }
    vs.modes_selection = selected;
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The surface is named by its role (German is the default language).
    #[test]
    fn names_by_the_role_of_the_horizontal_surface() {
        let class = |component| ModeClass {
            component,
            deformation: Deformation::VerticalBending,
            symmetry: Symmetry::Antisymmetric,
            order: 1,
            component_energy_share: 1.0,
            deformation_energy_share: 1.0,
        };
        use HorizontalSurfaceRole::{Canard, Tail, VTail};
        for (component, role, hand) in [
            (
                StickComponent::HorizontalTail,
                VTail,
                "V-Leitwerk Flächenbiegung",
            ),
            (StickComponent::HorizontalTail, Canard, "Canard Biegung"),
            (
                StickComponent::HorizontalTail,
                Tail,
                "Höhenleitwerk Biegung",
            ),
            (StickComponent::Elevator, VTail, "V-Leitwerksruder Biegung"),
            (
                StickComponent::Elevator,
                Canard,
                "Höhenruder am Canard Biegung",
            ),
        ] {
            assert_eq!(
                mode_label(&class(component), role),
                format!("1. {hand} antisymmetrisch")
            );
        }
    }
}
