//! Lift coefficient of the strips along the span at the first stall, against
//! the largest one of the sections ([`mulabit_core::project::maximum_lift`]):
//! lower part of the page of the lattice panels. Computed on request in the
//! background (lift curves of the sections up to the stall).

use crate::background;
use crate::i18n::tr;
use crate::trf;
use egui_plot::{Legend, Line, LineStyle, MarkerShape, Plot, PlotPoints, Points};
use mulabit_core::project::maximum_lift::{self, MaximumLift, MaximumLifts};
use mulabit_core::project::{ParentComponent, Project};
use std::sync::mpsc::{Receiver, TryRecvError};

/// Width kept free for the legend beside the curves [px].
const LEGEND_WIDTH_PX: f32 = 210.0;
/// Largest share of the plot the legend may take [-].
const LEGEND_SHARE: f32 = 0.45;

/// Hint at a lift curve the solver ended before its maximum.
fn maximum_not_seen() -> &'static str {
    tr("Höchstwert eines Profils nicht erreicht: Wert unsicher")
}

type Answer = Result<MaximumLifts, String>;

/// State of the plot.
#[derive(Default)]
pub struct State {
    /// This plot instead of the load per degree.
    pub active: bool,
    /// Project of the shown result, and the result.
    shown: Option<(Project, Answer)>,
    running: Option<(Project, Receiver<Answer>)>,
}

/// Is the result of `used` also that of `project`?
fn same_input(used: &Project, project: &Project) -> bool {
    used.components == project.components
        && used.aerodynamics == project.aerodynamics
        && used.mass_cases == project.mass_cases
        && used.load_cases == project.load_cases
        && used.airfoils == project.airfoils
}

impl State {
    fn update(&mut self) {
        let Some((project, receiver)) = self.running.take() else {
            return;
        };
        match receiver.try_recv() {
            Ok(answer) => self.shown = Some((project, answer)),
            Err(TryRecvError::Empty) => self.running = Some((project, receiver)),
            Err(TryRecvError::Disconnected) => {
                self.shown = Some((project, Err(tr("Rechnung abgebrochen").into())));
            }
        }
    }

    /// Starts the computation (the button); without a window it runs at once.
    pub fn start(&mut self, project: Project, window: Option<&egui::Context>) {
        let asked = project.clone();
        match background::run(window, move || maximum_lift::compute(&asked)) {
            Ok(receiver) => self.running = Some((project, receiver)),
            Err(answer) => self.shown = Some((project, answer)),
        }
    }

    /// Shows a result computed elsewhere.
    pub fn set_result(&mut self, project: Project, answer: Result<MaximumLifts, String>) {
        self.shown = Some((project, answer));
    }

    /// The result of the aircraft `project`, also of an earlier state of it.
    fn result(&self, project: &Project) -> Option<(&Project, &Answer)> {
        let (used, answer) = self.shown.as_ref()?;
        (used.name == project.name).then_some((used, answer))
    }
}

fn component_label(project: &Project, component: ParentComponent) -> &'static str {
    match component {
        ParentComponent::HorizontalTail => tr(project.horizontal_surface_role().label()),
        _ => tr(component.label()),
    }
}

/// Selection of the plot, the button and what is missing in the result.
pub fn controls(
    state: &mut State,
    ui: &mut egui::Ui,
    project: &Project,
    window: Option<&egui::Context>,
) {
    state.update();
    let dark = ui.visuals().dark_mode;
    ui.horizontal_wrapped(|ui| {
        ui.selectable_value(&mut state.active, false, tr("Last je Grad"));
        ui.selectable_value(&mut state.active, true, tr("cl beim Strömungsabriss"))
            .on_hover_text(tr(
                "Auftriebsbeiwert der Streifen, wenn der erste seinen Höchstwert erreicht, gegen den Höchstwert der Profile; Klappen und Ruder auf null, jede Fläche für sich",
            ));
        if !state.active {
            return;
        }
        ui.separator();
        if state.running.is_some() {
            ui.spinner();
            ui.label(tr("Auftriebskurven werden gerechnet …"));
            return;
        }
        if ui.button(tr("Rechnen")).clicked() {
            state.start(project.clone(), window);
        }
        let Some((used, answer)) = state.result(project) else {
            return;
        };
        if let Ok(lifts) = answer {
            ui.weak(tr("gestrichelt: Höchstwert der Profile"));
            if lifts.found.iter().any(|f| !f.maxima_seen) {
                ui.colored_label(super::status_warning(dark), maximum_not_seen());
            }
            if !lifts.missing.is_empty() {
                ui.colored_label(
                    super::status_warning(dark),
                    tr("nicht jede Kurve gefunden"),
                )
                .on_hover_text(lifts.missing.join("\n"));
            }
        }
        if !same_input(used, project) {
            ui.colored_label(
                super::status_warning(dark),
                tr("Ergebnis gehört zu einem anderen Stand – neu rechnen."),
            );
        }
    });
}

/// "CL_max" or "CL_min" with the sign of the value.
fn coefficient_name(found: &MaximumLift) -> &'static str {
    if found.lift_coefficient > 0.0 {
        "CL_max"
    } else {
        "CL_min"
    }
}

/// The values of the surfaces beside the entered ones, collapsed.
pub fn values(state: &State, ui: &mut egui::Ui, project: &Project) {
    let Some((_, Ok(lifts))) = state.result(project).filter(|_| state.active) else {
        return;
    };
    ui.collapsing(tr("Maximalauftrieb ohne Klappen"), |ui| {
        for found in &lifts.found {
            ui.strong(format!(
                "{} {}",
                component_label(project, found.component),
                coefficient_name(found)
            ));
            ui.label(match found.entered {
                Some(entered) => trf!(
                    "{:.2}, eingetragen {:.2}",
                    "{:.2}, entered {:.2}",
                    found.lift_coefficient,
                    entered
                ),
                None => format!("{:.2}", found.lift_coefficient),
            });
            ui.label(trf!(
                "Abriss zuerst bei y = {:.2} m ({:.0} % der Halbspannweite)",
                "First stall at y = {:.2} m ({:.0} % of the half span)",
                found.stall_y_m,
                100.0 * found.stall_y_m / found.half_span_m
            ));
            if !found.maxima_seen {
                ui.colored_label(
                    super::status_warning(ui.visuals().dark_mode),
                    maximum_not_seen(),
                );
            }
        }
        for missing in &lifts.missing {
            ui.weak(missing);
        }
        ui.weak(tr(
            "Schätzung, zu hoch oder zu niedrig möglich; die Lasten benutzen die eingetragenen Werte",
        ));
    });
    ui.add_space(8.0);
}

/// Station of the strip that stalls first.
fn first_stall(found: &MaximumLift) -> Option<[f64; 2]> {
    let distance = |y: f64| (y - found.stall_y_m).abs();
    let nearest = found
        .stations
        .iter()
        .min_by(|a, b| distance(a.y_m).total_cmp(&distance(b.y_m)))?;
    Some([nearest.y_m, nearest.lift_coefficient])
}

/// The curves of the right half.
pub fn plot(state: &State, ui: &mut egui::Ui, project: &Project) {
    let dark = ui.visuals().dark_mode;
    let Some((_, answer)) = state.result(project) else {
        if state.running.is_none() {
            ui.weak(tr(
                "Noch nicht gerechnet. Die Auftriebskurven der Profile bis zum Abriss können einige Minuten dauern; das Fenster bleibt bedienbar.",
            ));
        }
        return;
    };
    let lifts = match answer {
        Ok(lifts) => lifts,
        Err(message) => {
            ui.colored_label(super::status_critical(dark), message);
            return;
        }
    };
    if lifts.found.is_empty() {
        for missing in &lifts.missing {
            ui.weak(missing);
        }
        if lifts.missing.is_empty() {
            ui.weak(tr("Keine Fläche mit Profilen."));
        }
        return;
    }
    let half_span_m = lifts
        .found
        .iter()
        .map(|f| f.half_span_m)
        .fold(0.0, f64::max);
    let share = (LEGEND_WIDTH_PX / ui.available_width().max(1.0)).min(LEGEND_SHARE);
    let marked = super::select_color(ui);
    Plot::new("aero_panels_stall")
        .legend(Legend::default())
        .x_axis_label(tr("y [m] (eine Hälfte)"))
        .y_axis_label("cl [–]")
        .include_x(0.0)
        .include_x(half_span_m / f64::from(1.0 - share))
        .include_y(0.0)
        .show(ui, |plot_ui| {
            for found in &lifts.found {
                let wing = found.component == ParentComponent::Wing;
                // colours of the load per degree above
                let color = super::case_color(dark, if wing { 0 } else { 2 });
                let label = component_label(project, found.component);
                let line = |value: fn(&maximum_lift::StallStation) -> f64| -> PlotPoints<'_> {
                    let stations = found.stations.iter();
                    stations.map(|s| [s.y_m, value(s)]).collect()
                };
                plot_ui.line(
                    Line::new(
                        trf!("{label}: cl beim Abriss", "{label}: cl at the stall"),
                        line(|s| s.lift_coefficient),
                    )
                    .color(color)
                    .width(2.0),
                );
                plot_ui.line(
                    Line::new(
                        trf!("{label}: Höchstwert", "{label}: maximum"),
                        line(|s| s.section_maximum),
                    )
                    .color(color)
                    .width(1.5)
                    .style(LineStyle::dashed_loose()),
                );
            }
            // one entry of the legend for all of them, above the lines
            let first: Vec<[f64; 2]> = lifts.found.iter().filter_map(first_stall).collect();
            plot_ui.points(
                Points::new(tr("erster Abriss"), PlotPoints::new(first))
                    .shape(MarkerShape::Diamond)
                    .radius(5.0)
                    .color(marked),
            );
        });
}

#[cfg(test)]
mod tests {
    use super::*;
    use mulabit_core::project::maximum_lift::StallStation;

    /// The marker stands on the curve at the strip that stalls first.
    #[test]
    fn marker_of_the_first_stall() {
        let station = |y_m: f64, lift_coefficient: f64| StallStation {
            y_m,
            lift_coefficient,
            section_maximum: 1.6,
        };
        let mut found = MaximumLift {
            component: ParentComponent::Wing,
            lift_coefficient: 1.4,
            entered: Some(1.5),
            stall_y_m: 1.0,
            half_span_m: 3.0,
            reynolds: 2e6,
            maxima_seen: true,
            stations: vec![station(0.5, 1.5), station(1.0, 1.6), station(2.0, 1.1)],
        };
        assert_eq!(first_stall(&found), Some([1.0, 1.6]));
        assert_eq!(coefficient_name(&found), "CL_max");
        found.lift_coefficient = -1.0;
        assert_eq!(coefficient_name(&found), "CL_min");
        found.stations.clear();
        assert_eq!(first_stall(&found), None);
    }

    /// A result that arrives from the background is taken over for the project
    /// it was asked for; a computation that died gives a message.
    #[test]
    fn answer_from_the_background() {
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../examples/legacy/LEGACY_PROJECT.json"
        );
        let text = std::fs::read_to_string(path).unwrap();
        let project = mulabit_core::project::from_json(&text).unwrap();
        let mut state = State::default();
        let (sender, receiver) = std::sync::mpsc::channel();
        state.running = Some((project.clone(), receiver));
        state.update();
        assert!(state.running.is_some() && state.result(&project).is_none());
        sender.send(Ok(MaximumLifts::default())).unwrap();
        state.update();
        assert!(state.running.is_none());
        assert!(matches!(state.result(&project), Some((_, Ok(_)))));

        let (sender, receiver) = std::sync::mpsc::channel::<Answer>();
        state.running = Some((project.clone(), receiver));
        drop(sender);
        state.update();
        assert!(state.running.is_none());
        assert!(matches!(state.result(&project), Some((_, Err(_)))));
    }
}
