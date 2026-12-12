//! Comparison with a reference listing (.L/.ERG): computed (this program)
//! against reference (listing) per load case, difference plot, marking of
//! |d| > [`mulabit_core::listing::tolerance`] (print rounding plus the
//! effect of the original's single-precision Multhopp pi, 0.052 +
//! 5e-7*|value|, DEFECTS.md N1; the same function as the listing tests).
//! Cases are matched by order, stations by y (half a print unit of the
//! 2-decimal y); load factor (4 decimals) and chord T (3 decimals) to
//! half a print unit ([`mulabit_core::listing::half_print_unit`]).

use crate::app::MulabitApp;
use crate::compute::{CaseView, Station};
use crate::i18n::tr;
use crate::listing::{half_print_unit, tolerance, ListingLoadCase, ListingStationRow};
use crate::trf;
use crate::units::{axis, to_display, Quantity};
use egui_plot::{HLine, Legend, Line, MarkerShape, Plot, PlotPoints, Points};

/// Compared station quantity.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ComparedQuantity {
    /// shear force Q
    ShearForce,
    /// bending moment MB
    BendingMoment,
    /// torsion moment MD
    TorsionMoment,
    /// chord T
    Chord,
}

impl ComparedQuantity {
    /// All compared quantities in display order.
    pub const ALL: [ComparedQuantity; 4] = [
        ComparedQuantity::ShearForce,
        ComparedQuantity::BendingMoment,
        ComparedQuantity::TorsionMoment,
        ComparedQuantity::Chord,
    ];
    /// Listing column name.
    pub fn name(self) -> &'static str {
        match self {
            ComparedQuantity::ShearForce => "Q",
            ComparedQuantity::BendingMoment => "MB",
            ComparedQuantity::TorsionMoment => "MD",
            ComparedQuantity::Chord => "T",
        }
    }
    fn unit(self) -> Quantity {
        match self {
            ComparedQuantity::ShearForce => Quantity::Force,
            ComparedQuantity::BendingMoment | ComparedQuantity::TorsionMoment => Quantity::Moment,
            ComparedQuantity::Chord => Quantity::Length,
        }
    }
    /// Computed value at a station.
    fn computed(self, station: &Station) -> f64 {
        match self {
            ComparedQuantity::ShearForce => station.shear_force_n,
            ComparedQuantity::BendingMoment => station.bending_moment_n_m,
            ComparedQuantity::TorsionMoment => station.torsion_moment_n_m,
            ComparedQuantity::Chord => station.chord_m,
        }
    }
    /// Reference value of a listing row.
    fn reference(self, row: &ListingStationRow) -> f64 {
        match self {
            ComparedQuantity::ShearForce => row.shear_force_n,
            ComparedQuantity::BendingMoment => row.bending_moment_n_m,
            ComparedQuantity::TorsionMoment => row.torsion_moment_n_m,
            ComparedQuantity::Chord => row.chord_m,
        }
    }
    /// Print rounding: T is printed with 3 decimals.
    fn tolerance(self, value: f64) -> f64 {
        match self {
            ComparedQuantity::Chord => half_print_unit(3),
            _ => tolerance(value),
        }
    }
}

/// One compared station.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ComparisonRow {
    pub y_m: f64,
    pub computed: f64,
    pub reference: f64,
    /// computed - reference
    pub difference: f64,
    /// within the print rounding
    pub ok: bool,
}

/// Station-wise comparison; returns the rows and the number of listing
/// stations without a counterpart.
pub fn compare(
    case: &CaseView,
    listing_case: &ListingLoadCase,
    quantity: ComparedQuantity,
) -> (Vec<ComparisonRow>, usize) {
    let mut rows = Vec::new();
    let mut missing = 0;
    for row in &listing_case.rows {
        match case
            .stations
            .iter()
            .find(|s| (s.y_m - row.y_m).abs() < half_print_unit(2))
        {
            Some(station) => {
                let (computed, reference) = (quantity.computed(station), quantity.reference(row));
                let difference = computed - reference;
                rows.push(ComparisonRow {
                    y_m: row.y_m,
                    computed,
                    reference,
                    difference,
                    ok: difference.abs() <= quantity.tolerance(reference),
                });
            }
            None => missing += 1,
        }
    }
    (rows, missing)
}

/// Summary of one compared load case.
#[derive(Clone, Debug, PartialEq)]
pub struct CaseComparison {
    /// load case number
    pub number: usize,
    /// listing title
    pub name: String,
    /// |Δn|
    pub load_factor_difference: f64,
    /// max |d| for Q, MB, MD
    pub max_difference: [f64; 3],
    /// listing stations without a computed counterpart
    pub missing: usize,
    pub ok: bool,
}

/// Compares the cases pairwise in order.
pub fn summarize(cases: &[CaseView], reference_cases: &[ListingLoadCase]) -> Vec<CaseComparison> {
    cases
        .iter()
        .zip(reference_cases)
        .map(|(case, listing_case)| {
            let load_factor_difference = (case.load_factor - listing_case.load_factor).abs();
            let mut max_difference = [0.0f64; 3];
            let mut ok =
                load_factor_difference <= half_print_unit(4) && !listing_case.rows.is_empty();
            let mut missing = 0;
            for (k, quantity) in [
                ComparedQuantity::ShearForce,
                ComparedQuantity::BendingMoment,
                ComparedQuantity::TorsionMoment,
            ]
            .into_iter()
            .enumerate()
            {
                let (rows, missing_rows) = compare(case, listing_case, quantity);
                missing = missing_rows;
                for row in rows {
                    max_difference[k] = max_difference[k].max(row.difference.abs());
                    ok &= row.ok;
                }
            }
            ok &= missing == 0;
            CaseComparison {
                number: case.number,
                name: listing_case.name.clone(),
                load_factor_difference,
                max_difference,
                missing,
                ok,
            }
        })
        .collect()
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let dark = ui.visuals().dark_mode;
    let critical = super::status_critical(dark);
    ui.horizontal(|ui| {
        if ui.button(tr("Referenz-Listing laden…")).clicked() {
            app.reference_dialog();
        }
        match &app.reference {
            Some(r) => ui.label(trf!(
                "{} – {} Lastfälle",
                "{} – {} load cases",
                r.path.display(),
                r.cases.len()
            )),
            None => ui.weak(tr("kein Listing geladen (.L/.ERG des Originalprogramms)")),
        };
    });
    let Some(reference) = &app.reference else {
        return;
    };
    if app.cases.is_empty() {
        ui.label(tr("Keine Rechenergebnisse."));
        return;
    }
    let summary = summarize(&app.cases, &reference.cases);
    if app.comparison_case >= summary.len() {
        app.comparison_case = 0;
    }
    ui.label(trf!(
        "{} Fälle verglichen (Zuordnung nach Reihenfolge), {} außerhalb der Druckrundung",
        "{} cases compared (matched by order), {} outside the print rounding",
        summary.len(),
        summary.iter().filter(|s| !s.ok).count()
    ));
    egui::ScrollArea::vertical()
        .id_salt("cmp_sum")
        .max_height(ui.available_height() * 0.3)
        .show(ui, |ui| {
            egui::Grid::new("cmp_grid").striped(true).show(ui, |ui| {
                for header in [
                    tr("Nr"),
                    tr("Listing-Titel"),
                    "|ΔN|",
                    "max|ΔQ|",
                    "max|ΔMB|",
                    "max|ΔMD|",
                    "",
                ] {
                    ui.strong(header);
                }
                ui.end_row();
                for (i, case) in summary.iter().enumerate() {
                    if ui
                        .selectable_label(app.comparison_case == i, case.number.to_string())
                        .clicked()
                    {
                        app.comparison_case = i;
                    }
                    ui.label(&case.name);
                    ui.monospace(format!("{:.1e}", case.load_factor_difference));
                    for difference in case.max_difference {
                        ui.monospace(format!("{difference:9.3}"));
                    }
                    if case.ok {
                        ui.label("✔ ok");
                    } else {
                        let extra = if case.missing > 0 {
                            trf!(
                                " ({} Stationen fehlen)",
                                " ({} stations missing)",
                                case.missing
                            )
                        } else {
                            String::new()
                        };
                        ui.colored_label(
                            critical,
                            trf!("✖ Abweichung{extra}", "✖ deviation{extra}"),
                        );
                    }
                    ui.end_row();
                }
            });
        });
    ui.separator();
    ui.horizontal(|ui| {
        ui.label(tr("Größe:"));
        for quantity in ComparedQuantity::ALL {
            ui.selectable_value(&mut app.comparison_quantity, quantity, quantity.name());
        }
    });
    let case_index = app.comparison_case;
    let (case, listing_case) = (&app.cases[case_index], &reference.cases[case_index]);
    let quantity = app.comparison_quantity;
    let units = app.persistent.units;
    let (rows, _) = compare(case, listing_case, quantity);
    let color = super::case_color(dark, case_index);
    let to_value_display = |v: f64| to_display(units, quantity.unit(), v);
    let to_y_display = |v: f64| to_display(units, Quantity::Length, v);
    let link = egui::Id::unique("cmp_link");
    let plot_height = ((ui.available_height() - ui.spacing().item_spacing.y) / 2.0).max(80.0);
    Plot::new("cmp_values")
        .height(plot_height)
        .legend(Legend::default())
        .link_axis(link, [true, false])
        .link_cursor(link, [true, false])
        .x_axis_label(axis(units, "y", Quantity::Length))
        .y_axis_label(axis(units, quantity.name(), quantity.unit()))
        .show(ui, |plot_ui| {
            let computed: Vec<[f64; 2]> = case
                .stations
                .iter()
                .map(|s| [to_y_display(s.y_m), to_value_display(quantity.computed(s))])
                .collect();
            let reference: Vec<[f64; 2]> = listing_case
                .rows
                .iter()
                .map(|r| [to_y_display(r.y_m), to_value_display(quantity.reference(r))])
                .collect();
            plot_ui.line(
                Line::new(tr("Ist (Rechnung)"), PlotPoints::new(computed))
                    .color(color)
                    .width(2.0),
            );
            plot_ui.points(
                Points::new(tr("Soll (Listing)"), PlotPoints::new(reference))
                    .shape(MarkerShape::Circle)
                    .filled(false)
                    .radius(4.0)
                    .color(text_color(dark)),
            );
        });
    Plot::new("cmp_diff")
        .height(plot_height)
        .legend(Legend::default())
        .link_axis(link, [true, false])
        .link_cursor(link, [true, false])
        .x_axis_label(axis(units, "y", Quantity::Length))
        .y_axis_label(axis(
            units,
            &trf!(
                "Δ{} = Ist − Soll",
                "Δ{} = computed − reference",
                quantity.name()
            ),
            quantity.unit(),
        ))
        .show(ui, |plot_ui| {
            let within: Vec<[f64; 2]> = rows
                .iter()
                .filter(|r| r.ok)
                .map(|r| [to_y_display(r.y_m), to_value_display(r.difference)])
                .collect();
            let outside: Vec<[f64; 2]> = rows
                .iter()
                .filter(|r| !r.ok)
                .map(|r| [to_y_display(r.y_m), to_value_display(r.difference)])
                .collect();
            let all: Vec<[f64; 2]> = rows
                .iter()
                .map(|r| [to_y_display(r.y_m), to_value_display(r.difference)])
                .collect();
            plot_ui.line(Line::new("Δ", PlotPoints::new(all)).color(color).width(1.5));
            plot_ui.points(
                Points::new(tr("innerhalb Druckrundung"), PlotPoints::new(within))
                    .color(color)
                    .radius(3.0),
            );
            if !outside.is_empty() {
                plot_ui.points(
                    Points::new(tr("außerhalb Druckrundung"), PlotPoints::new(outside))
                        .color(critical)
                        .shape(MarkerShape::Diamond)
                        .radius(5.0),
                );
            }
            let band = to_value_display(quantity.tolerance(0.0));
            plot_ui.hline(HLine::new(tr("± Toleranz"), band).color(egui::Color32::GRAY));
            plot_ui.hline(HLine::new(tr("± Toleranz"), -band).color(egui::Color32::GRAY));
        });
}

/// Neutral text color for the reference markers.
fn text_color(dark: bool) -> egui::Color32 {
    if dark {
        egui::Color32::from_gray(230)
    } else {
        egui::Color32::from_gray(30)
    }
}

#[cfg(all(test, proprietary_tests))]
#[path = "../proprietary_tests/comparison.rs"]
mod proprietary_tests;
