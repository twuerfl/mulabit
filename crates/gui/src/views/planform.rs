//! Planform (top view of the half wing): leading/trailing edge (UMR, the
//! same chord(y)/x_LE(y) function as the cross-section part of the core),
//! webs (STEG) and shell boundaries (EINT) over y from the card state of
//! every STRT station ([`structural_lines`]), shell trailing edge (LIVT
//! according to the card comment, e.g. a LIVT card commented "Fluegelschale-Hinterkante"), shear-centre and
//! neutral-point line, flaps (ALS) and ailerons (ALA) from the jumps of the
//! alpha polygons -- from the shell trailing edge to the trailing edge,
//! otherwise marked as a schematic band --, ballast region (BALL), STRT
//! stations (click -> cross-section), optionally the output stations (LADA).
//! Drawing plane: span y to the right, flight direction upwards (axis -x).

use super::canvas::{self, Hit};
use crate::app::{MulabitApp, Nav};
use crate::i18n::tr;
use crate::model::{shell_trailing_edge_livt, web_checks, Planform};
use crate::trf;
use egui::RichText;
use egui_plot::{Legend, Line, LineStyle, Plot, PlotPoint, PlotPoints, Text};
use mulabit_core::consts::CM_PER_M;
use mulabit_core::input::aero_input::ControlSurface;
use mulabit_core::input::structure::{LivtRole, LivtTable, Side, StrtStation, Structure};
use mulabit_core::project::build::ComponentKind;
use mulabit_core::project::HorizontalSurfaceRole;
use mulabit_core::section::contour_walk::MODE_OFFSET as EINT_MODE_OFFSET;
use mulabit_core::tolerance::SAME_POSITION_M;

/// Selection in the planform.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PlanformKey {
    Outline,
    /// web (STEG) number
    Web(usize),
    /// shell boundary: first EINT segment of the line
    Boundary(usize),
    ShearCenterLine,
    NeutralPoint,
    /// index into `MulabitApp::input.control_surfaces`
    ControlSurface(usize),
    Ballast,
    /// index into `Structure::stations()`
    StrtStation(usize),
    /// output station (LADA) index
    OutputStation(usize),
    /// shell trailing edge (LIVT number)
    ShellTrailingEdge(usize),
}

/// Minimum spacing of the STRT labels [px]
const STRT_LABEL_MIN_PX: f32 = 30.0;

/// Schematic chordwise position of the control surfaces without a shell
/// trailing edge (fraction of the chord from the leading edge).
const SCHEMATIC_FLAP_FRACTION: f64 = 0.75;

/// Overhang of the STRT station lines beyond leading/trailing edge [m].
const STRT_LINE_OVERHANG_M: f64 = 0.04;

/// Distance of the control-surface labels behind the trailing edge [m].
const CONTROL_LABEL_OFFSET_M: f64 = 0.06;

/// Widening of the ballast region to include the ramps of the mass
/// distribution, at most [m] (drawing only: the ramp of a BALL table is
/// normally a jump over a few mm; a larger value would paint ballast over a
/// long linear ramp).
const BALLAST_RAMP_MAX_M: f64 = 1e-3;

/// Piece of a control-surface band.
#[derive(Clone, Debug, PartialEq)]
pub struct ControlBand {
    /// front edge (shell trailing edge or schematic fraction), points [y, -x]
    pub front: Vec<[f64; 2]>,
    /// trailing edge, points [y, -x]
    pub rear: Vec<[f64; 2]>,
    /// true: chordwise position schematic (not from the cards)
    pub schematic: bool,
}

/// Control-surface band over [y_start, y_end]. With a shell trailing edge
/// (LIVT): in the overlap with its y range from there to the trailing edge,
/// outside schematically from 75 % chord.
pub fn control_bands(
    planform: &Planform,
    shell_te: Option<&LivtTable>,
    y_start: f64,
    y_end: f64,
) -> Vec<ControlBand> {
    let schematic_band = |from: f64, to: f64| {
        let (front, rear) = chord_band(planform, from, to, SCHEMATIC_FLAP_FRACTION, 1.0);
        ControlBand {
            front,
            rear,
            schematic: true,
        }
    };
    let Some((table_y_min, table_y_max)) = shell_te.and_then(|t| t.y_range()) else {
        return vec![schematic_band(y_start, y_end)];
    };
    let (overlap_start, overlap_end) = (y_start.max(table_y_min), y_end.min(table_y_max));
    if overlap_start >= overlap_end {
        return vec![schematic_band(y_start, y_end)];
    }
    let table = shell_te.unwrap();
    let mut out = Vec::new();
    if y_start < overlap_start {
        out.push(schematic_band(y_start, overlap_start));
    }
    let mut ys = planform.knots_in(overlap_start, overlap_end);
    ys.extend(
        table
            .points
            .iter()
            .map(|q| q.y_m)
            .filter(|&y| y > overlap_start && y < overlap_end),
    );
    ys.sort_by(f64::total_cmp);
    ys.dedup();
    let front: Vec<[f64; 2]> = ys
        .iter()
        .map(|&y| [y, -planform.planform_x_m(y, table.value_at(y))])
        .collect();
    let rear: Vec<[f64; 2]> = ys
        .iter()
        .map(|&y| [y, -planform.trailing_edge_x_m(y)])
        .collect();
    out.push(ControlBand {
        front,
        rear,
        schematic: false,
    });
    if overlap_end < y_end {
        out.push(schematic_band(overlap_end, y_end));
    }
    out
}

/// Outline as a closed polyline (leading edge outwards, trailing edge back),
/// axis -x.
pub fn outline(planform: &Planform) -> Vec<[f64; 2]> {
    let ys = planform.knots();
    let mut points: Vec<[f64; 2]> = ys
        .iter()
        .map(|&y| [y, -planform.leading_edge_x_m(y)])
        .collect();
    points.extend(
        ys.iter()
            .rev()
            .map(|&y| [y, -planform.trailing_edge_x_m(y)]),
    );
    if let Some(&first) = points.first() {
        points.push(first);
    }
    points
}

/// LIVT position as a line in the planform: x = x_LE(y) + LIVT(y)/100 over
/// the y range of the table (knots of LIVT and outline).
pub fn livt_line(planform: &Planform, table: &LivtTable) -> Vec<[f64; 2]> {
    let Some((y_min, y_max)) = table.y_range() else {
        return Vec::new();
    };
    let mut ys = planform.knots_in(y_min, y_max);
    ys.extend(table.points.iter().map(|q| q.y_m));
    ys.sort_by(f64::total_cmp);
    ys.dedup();
    ys.iter()
        .map(|&y| [y, -planform.planform_x_m(y, table.value_at(y))])
        .collect()
}

/// End of a web drawn as a planform line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WebEnd {
    Upper,
    Lower,
    /// upper and lower end at the same x at every station
    Both,
}

/// What a structural line of the planform shows.
#[derive(Clone, Debug, PartialEq)]
pub enum StructuralKind {
    /// Web (STEG) `number` with its laminate, one end or both.
    Web {
        number: usize,
        laminate: i32,
        end: WebEnd,
    },
    /// Shell boundary (EINT) at the end of the listed segments (segment
    /// number, side; mirrored boundaries of upper and lower side share one
    /// line) between the laminates `laminates.0` (ending) and `laminates.1`
    /// (following).
    Boundary {
        segments: Vec<(usize, Side)>,
        laminates: (i32, i32),
    },
}

/// Web or shell boundary over the span: its x position from the frozen
/// card state of every STRT station (x = % chord * c + offset, offset in cm
/// or from a LIVT table, as in the contour walk), connected from station
/// to station.
#[derive(Clone, Debug, PartialEq)]
pub struct StructuralLine {
    pub kind: StructuralKind,
    /// polyline pieces [y, -x]; a piece ends where a STRT card drops the
    /// web or boundary
    pub pieces: Vec<Vec<[f64; 2]>>,
    /// x range over the stations [cm from the leading edge] (card value,
    /// before limiting to the outline)
    pub x_range_cm: (f64, f64),
    /// y range of the stations [m]
    pub y_range_m: (f64, f64),
    /// some station lies outside leading edge .. trailing edge; drawn on
    /// the outline there
    pub limited: bool,
    /// 0-based line of the defining STEG / EINT card (first station)
    pub line: usize,
}

impl StructuralLine {
    /// Selection key (web number or first boundary segment).
    pub fn key(&self) -> PlanformKey {
        match &self.kind {
            StructuralKind::Web { number, .. } => PlanformKey::Web(*number),
            StructuralKind::Boundary { segments, .. } => {
                PlanformKey::Boundary(segments.first().map_or(0, |s| s.0))
            }
        }
    }

    /// All points of all pieces.
    fn points(&self) -> impl Iterator<Item = &[f64; 2]> {
        self.pieces.iter().flatten()
    }

    /// Same polyline as `other` (same pieces, points within
    /// [`SAME_POSITION_M`]).
    fn same_course(&self, other: &StructuralLine) -> bool {
        self.pieces.len() == other.pieces.len()
            && self.pieces.iter().zip(&other.pieces).all(|(a, b)| {
                a.len() == b.len()
                    && a.iter().zip(b).all(|(p, q)| {
                        (p[0] - q[0]).abs() < SAME_POSITION_M
                            && (p[1] - q[1]).abs() < SAME_POSITION_M
                    })
            })
    }
}

/// One station sample of a structural line (identity, station index, y,
/// x [cm], card line).
struct StationSample {
    kind: StructuralKind,
    station: usize,
    y_m: f64,
    x_cm: f64,
    line: usize,
}

/// Webs (STEG) and shell boundaries (EINT) of all STRT stations as planform
/// lines. Every station uses the card state frozen by its STRT card, so
/// webs given as % chord + cm (e.g. the Legacy decks) appear as well as
/// webs at LIVT positions. Boundaries at the leading edge (EINT search in
/// y, the nose) and at the trailing edge (last segment) are no lines.
/// Points are limited to the outline (leading edge .. trailing edge); webs
/// outside the shell are listed by [`web_checks`].
pub fn structural_lines(planform: &Planform, structure: &Structure) -> Vec<StructuralLine> {
    let mut samples: Vec<StationSample> = Vec::new();
    for (station, &StrtStation { card, y_m, .. }) in structure.stations().iter().enumerate() {
        let state = &structure.strt_cards[card].state;
        let chord_m = planform.chord_m(y_m);
        for web in state.active_webs() {
            for (end, position) in [(WebEnd::Upper, &web.upper), (WebEnd::Lower, &web.lower)] {
                samples.push(StationSample {
                    kind: StructuralKind::Web {
                        number: web.number,
                        laminate: web.laminate,
                        end,
                    },
                    station,
                    y_m,
                    x_cm: state.x_cm(position, y_m, chord_m),
                    line: web.line,
                });
            }
        }
        // segments 1, 2, ... up to the first gap; segment k ends at its
        // boundary where segment k + 1 starts
        for k in 1.. {
            let (Some(boundary), Some(next)) = (
                state.eint_segments.get(&k),
                state.eint_segments.get(&(k + 1)),
            ) else {
                break;
            };
            if boundary.mode.abs() > EINT_MODE_OFFSET {
                // search in y: the boundary at the nose
                continue;
            }
            let x_cm = state.x_cm(&boundary.position, y_m, chord_m);
            if x_cm <= 0.0 || x_cm >= CM_PER_M * chord_m {
                continue;
            }
            samples.push(StationSample {
                kind: StructuralKind::Boundary {
                    segments: vec![(k, boundary.side)],
                    laminates: (boundary.laminate, next.laminate),
                },
                station,
                y_m,
                x_cm,
                line: boundary.line,
            });
        }
    }
    // identity of a line: web number and end, boundary segment
    let same_identity = |a: &StructuralKind, b: &StructuralKind| match (a, b) {
        (
            StructuralKind::Web {
                number: na,
                end: ea,
                ..
            },
            StructuralKind::Web {
                number: nb,
                end: eb,
                ..
            },
        ) => na == nb && ea == eb,
        (
            StructuralKind::Boundary { segments: sa, .. },
            StructuralKind::Boundary { segments: sb, .. },
        ) => sa.first().map(|s| s.0) == sb.first().map(|s| s.0),
        _ => false,
    };
    let mut lines: Vec<(StructuralLine, usize)> = Vec::new();
    for sample in samples {
        // while the text is edited the planform is the last computed one: a
        // station beyond its tip has no chord
        let chord_cm = (CM_PER_M * planform.chord_m(sample.y_m)).max(0.0);
        let x_drawn_cm = sample.x_cm.clamp(0.0, chord_cm);
        let point = [sample.y_m, -planform.planform_x_m(sample.y_m, x_drawn_cm)];
        let limited = x_drawn_cm != sample.x_cm;
        match lines
            .iter_mut()
            .find(|(line, _)| same_identity(&line.kind, &sample.kind))
        {
            Some((line, last_station)) => {
                if sample.station == *last_station + 1 {
                    line.pieces.last_mut().unwrap().push(point);
                } else {
                    line.pieces.push(vec![point]);
                }
                *last_station = sample.station;
                line.x_range_cm = (
                    line.x_range_cm.0.min(sample.x_cm),
                    line.x_range_cm.1.max(sample.x_cm),
                );
                line.y_range_m.1 = sample.y_m;
                line.limited |= limited;
            }
            None => lines.push((
                StructuralLine {
                    kind: sample.kind,
                    pieces: vec![vec![point]],
                    x_range_cm: (sample.x_cm, sample.x_cm),
                    y_range_m: (sample.y_m, sample.y_m),
                    limited,
                    line: sample.line,
                },
                sample.station,
            )),
        }
    }
    // merge: web ends at the same x, mirrored boundaries
    let mut out: Vec<StructuralLine> = Vec::new();
    for (line, _) in lines {
        let merged = out.iter_mut().find(|o| o.same_course(&line)).and_then(|o| {
            match (&mut o.kind, &line.kind) {
                (
                    StructuralKind::Web {
                        number: na,
                        end: ea,
                        ..
                    },
                    StructuralKind::Web { number: nb, .. },
                ) if na == nb => {
                    *ea = WebEnd::Both;
                    Some(())
                }
                (
                    StructuralKind::Boundary { segments: sa, .. },
                    StructuralKind::Boundary { segments: sb, .. },
                ) => {
                    sa.extend(sb.iter().copied());
                    Some(())
                }
                _ => None,
            }
        });
        if merged.is_none() {
            out.push(line);
        }
    }
    out
}

/// Label of a structural line (table row, tooltip head).
fn structural_label(line: &StructuralLine) -> String {
    match &line.kind {
        StructuralKind::Web {
            number,
            laminate,
            end,
        } => {
            let end = match end {
                WebEnd::Both => "",
                WebEnd::Upper => tr(" oben"),
                WebEnd::Lower => tr(" unten"),
            };
            trf!(
                "STEG {number}{end} (Schale {})",
                "STEG {number}{end} (shell {})",
                laminate.unsigned_abs()
            )
        }
        StructuralKind::Boundary {
            segments,
            laminates,
        } => {
            let segments: Vec<String> = segments
                .iter()
                .map(|(k, side)| format!("{k} {}", side_label(*side)))
                .collect();
            trf!(
                "EINT {}: Schale {} | {}",
                "EINT {}: shell {} | {}",
                segments.join(", "),
                laminates.0.unsigned_abs(),
                laminates.1.unsigned_abs()
            )
        }
    }
}

/// Side of an EINT boundary (display language).
fn side_label(side: Side) -> &'static str {
    match side {
        Side::Upper => tr("oben"),
        Side::Lower => tr("unten"),
    }
}

/// Band between two chord fractions (0 = leading edge, 1 = trailing edge)
/// over [y_start, y_end].
pub fn chord_band(
    planform: &Planform,
    y_start: f64,
    y_end: f64,
    fraction_front: f64,
    fraction_rear: f64,
) -> (Vec<[f64; 2]>, Vec<[f64; 2]>) {
    let ys = planform.knots_in(y_start, y_end);
    let at = |y: f64, fraction: f64| {
        [
            y,
            -(planform.leading_edge_x_m(y) + fraction * planform.chord_m(y)),
        ]
    };
    (
        ys.iter().map(|&y| at(y, fraction_front)).collect(),
        ys.iter().map(|&y| at(y, fraction_rear)).collect(),
    )
}

/// Filled band: edge 1, edge 2, color.
struct FilledBand {
    edge_a: Vec<[f64; 2]>,
    edge_b: Vec<[f64; 2]>,
    color: egui::Color32,
}

/// Closed ring: `a` forward, `b` backwards.
fn ring(a: &[[f64; 2]], b: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut ring = a.to_vec();
    ring.extend(b.iter().rev());
    ring
}

pub fn show(app: &mut MulabitApp, ui: &mut egui::Ui) {
    let planform = app.planform();
    let Some(planform) = planform else {
        ui.label(tr("Kein Grundriss: UMR-Karte fehlt."));
        if app.has_fuselage_cards() && ui.button(tr("Rumpf (RULA/RUMP) zeigen")).clicked() {
            app.persistent.nav = Nav::Fuselage;
        }
        return;
    };
    let dark = ui.visuals().dark_mode;
    let structure = &app.input.structure;
    let strt = structure.stations();
    let structural = structural_lines(&planform, structure);
    let ballast = app.input.ball_cards.last().cloned();
    let geometry = app.geometry.clone();
    let shell_te_table = shell_trailing_edge_livt(structure).cloned();
    let checks = web_checks(&app.input);

    // ---- header ----
    ui.horizontal_wrapped(|ui| {
        if let Some(g) = &geometry {
            ui.label(RichText::new(&g.title).strong());
            ui.label(format!(
                "b/2 = {:.3} m   S = {:.3} m²   Λ = {:.2}",
                g.half_span_m, g.area_m2, g.aspect_ratio
            ));
            if let Some(x) = g.neutral_point_x_m {
                ui.label(format!("x_NP = {x:.3} m"));
            }
        } else {
            ui.label(trf!(
                "b/2 = {:.3} m (aus UMR, Rechnung ausstehend)",
                "b/2 = {:.3} m (from UMR, computation pending)",
                planform.half_span_m
            ));
        }
        ui.separator();
        ui.checkbox(
            &mut app.view_state.planform_show_output_stations,
            tr("Ausgabestationen (LADA)"),
        );
        ui.weak(tr("Klick: auswählen · Klick auf STRT-Station: Querschnitt"));
    });

    // ---- table on the right ----
    let mut table_click: Option<PlanformKey> = None;
    let mut jump: Option<usize> = None;
    egui::Panel::right("grundriss_tab")
        .resizable(true)
        .default_size(300.0)
        .show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                let selection = app.view_state.planform_selection;
                let mut row = |ui: &mut egui::Ui,
                               key: PlanformKey,
                               text: String,
                               line: Option<usize>| {
                    let response = ui.selectable_label(selection == Some(key), text);
                    if app.view_state.scroll_to_selection && selection == Some(key) {
                        response.scroll_to_me(Some(egui::Align::Center));
                    }
                    if response.clicked() {
                        table_click = Some(key);
                    }
                    if response.double_clicked() {
                        jump = line;
                    }
                };
                ui.strong(tr("Umriss / Achsen"));
                row(
                    ui,
                    PlanformKey::Outline,
                    trf!("Umriss  b/2 = {:.3} m", "Outline  b/2 = {:.3} m", planform.half_span_m),
                    None,
                );
                if let Some(g) = &geometry {
                    if g.shear_center_line.len() >= 2 {
                        row(
                            ui,
                            PlanformKey::ShearCenterLine,
                            tr("Schubmittelpunktlinie (LADA)").into(),
                            app.input.lada_cards.first().map(|l| l.line),
                        );
                    }
                    if let Some(x) = g.neutral_point_x_m {
                        row(
                            ui,
                            PlanformKey::NeutralPoint,
                            trf!("Neutralpunkt x = {x:.3} m", "Neutral point x = {x:.3} m"),
                            None,
                        );
                    }
                }
                if !structural.is_empty() {
                    ui.add_space(4.0);
                    ui.strong(tr("Stege / Schalengrenzen (x in cm ab VK)"));
                    for line in &structural {
                        row(
                            ui,
                            line.key(),
                            format!(
                                "{}: {:.1} … {:.1}",
                                structural_label(line),
                                line.x_range_cm.0,
                                line.x_range_cm.1
                            ),
                            Some(line.line),
                        );
                    }
                }
                if !app.input.control_surfaces.is_empty() {
                    ui.add_space(4.0);
                    ui.strong(if wing_controls(app) {
                        tr("Landeklappen / Querruder (α-Sprünge)")
                    } else {
                        tr("Ruder (α-Sprünge)")
                    });
                    let controls = &app.input.control_surfaces;
                    for (i, control) in controls.iter().enumerate() {
                        if controls[..i].iter().any(|o| same_region(o, control)) {
                            continue;
                        }
                        let line = app
                            .input
                            .alpha_distributions
                            .iter()
                            .find(|a| a.number == control.distribution)
                            .and_then(|a| a.line);
                        let distribution_numbers: Vec<String> = controls
                            .iter()
                            .filter(|o| same_region(o, control))
                            .map(|o| format!("{} ({:+.2}°)", o.distribution, o.alpha_deg))
                            .collect();
                        row(
                            ui,
                            PlanformKey::ControlSurface(i),
                            trf!(
                                "{} {:.3}–{:.3} m: Vert. {}",
                                "{} {:.3}–{:.3} m: distr. {}",
                                control_name(app, control.symmetry),
                                control.y_start_m,
                                control.y_end_m,
                                distribution_numbers.join(", ")
                            ),
                            line,
                        );
                    }
                }
                if let Some(table) = &shell_te_table {
                    ui.add_space(4.0);
                    ui.strong(tr("Schalen-Hinterkante"));
                    row(
                        ui,
                        PlanformKey::ShellTrailingEdge(table.number),
                        trf!(
                            "LIVT {} (lt. Kartenkommentar): {}",
                            "LIVT {} (per card comment): {}",
                            table.number, table.comment
                        ),
                        Some(table.line),
                    );
                } else if !app.input.control_surfaces.is_empty() {
                    ui.add_space(2.0);
                    ui.weak(tr("Keine Schalen-Hinterkante (LIVT mit Kommentar „…schale…Hinterkante“): Ruderbänder schematisch ab 75 % Tiefe."));
                }
                let webs_outside: Vec<_> = checks.iter().filter(|w| !w.is_inside()).collect();
                if !webs_outside.is_empty() {
                    ui.add_space(4.0);
                    ui.colored_label(
                        super::status_warning(dark),
                        RichText::new(tr("Stege außerhalb VK … Schalen-HK")).strong(),
                    );
                    for check in webs_outside {
                        ui.colored_label(
                            super::status_warning(dark),
                            trf!(
                                "STEG {} {} ({}) y = {:.3} m: x = {:.1} cm, HK {:.1} cm",
                                "STEG {} {} ({}) y = {:.3} m: x = {:.1} cm, TE {:.1} cm",
                                check.web_number,
                                tr(check.side),
                                check
                                    .livt_table
                                    .map_or("cm".into(), |n| format!("LIVT {n}")),
                                check.y_m,
                                check.x_cm,
                                check.trailing_edge_cm
                            ),
                        );
                    }
                }
                if let Some(ball) = &ballast {
                    ui.add_space(4.0);
                    ui.strong(tr("Ballast (letzte BALL-Karte)"));
                    row(
                        ui,
                        PlanformKey::Ballast,
                        format!("{:.1} kg  {}", ball.total_mass_kg(), ball.comment),
                        Some(ball.line),
                    );
                }
                if !strt.is_empty() {
                    ui.add_space(4.0);
                    ui.strong(tr("STRT-Stationen (Querschnitte)"));
                    for (i, &StrtStation { card, y_m: y, .. }) in strt.iter().enumerate() {
                        row(
                            ui,
                            PlanformKey::StrtStation(i),
                            trf!(
                                "y = {y:.3} m  (STRT Zeile {})",
                                "y = {y:.3} m  (STRT line {})",
                                structure.strt_cards[card].line + 1
                            ),
                            Some(structure.strt_cards[card].line),
                        );
                    }
                }
            });
        });
    app.view_state.scroll_to_selection = false;

    // ---- drawing ----
    let mut hits: Vec<Hit<PlanformKey>> = Vec::new();
    let outline_points = outline(&planform);
    hits.push(Hit::line(
        PlanformKey::Outline,
        outline_points.clone(),
        trf!(
            "Umriss (UMR)\nb/2 = {:.3} m, c_Wurzel = {:.3} m, c_Spitze = {:.3} m",
            "Outline (UMR)\nb/2 = {:.3} m, c_root = {:.3} m, c_tip = {:.3} m",
            planform.half_span_m,
            planform.chord_m(0.0),
            planform.chord_m(planform.half_span_m)
        ),
        None,
    ));
    let selection = app.view_state.planform_selection;
    let color_web = super::case_color(dark, 0);
    let color_boundary = super::case_color(dark, 6);
    let color_shear_center = super::case_color(dark, 1);
    let color_ballast = super::case_color(dark, 3);
    let color_shell_te = super::case_color(dark, 7);
    let color_strt = super::case_color(dark, 5);
    let gray = ui.visuals().weak_text_color();
    let text_color = ui.visuals().text_color();
    // neutral point in the neutral text color (teal is the aileron)
    let color_neutral_point = text_color;
    // bands (filled via the painter, outline for bounds/hits)
    let mut bands: Vec<FilledBand> = Vec::new();
    let controls = &app.input.control_surfaces;
    let mut control_labels: Vec<([f64; 2], String, egui::Color32)> = Vec::new();
    for (i, control) in controls.iter().enumerate() {
        // draw identical regions (several deflections) only once
        if controls[..i].iter().any(|o| same_region(o, control)) {
            continue;
        }
        let group: Vec<_> = controls
            .iter()
            .filter(|o| same_region(o, control))
            .collect();
        let deflections: Vec<String> = group
            .iter()
            .map(|o| {
                trf!(
                    "Vert. {}: {:+.2}°",
                    "Distr. {}: {:+.2}°",
                    o.distribution,
                    o.alpha_deg
                )
            })
            .collect();
        let distribution_numbers: Vec<String> =
            group.iter().map(|o| o.distribution.to_string()).collect();
        let color = control_color(dark, control.symmetry);
        let pieces = control_bands(
            &planform,
            shell_te_table.as_ref(),
            control.y_start_m,
            control.y_end_m,
        );
        let schematic = pieces.iter().any(|piece| piece.schematic);
        let chordwise_note = match (&shell_te_table, schematic) {
            (Some(t), false) => trf!(
                "Tiefenlage: Schalen-Hinterkante LIVT {} bis Hinterkante",
                "Chordwise: shell trailing edge LIVT {} to trailing edge",
                t.number
            ),
            (Some(t), true) => trf!(
                "Tiefenlage: ab Schalen-Hinterkante LIVT {}; außerhalb ihres y-Bereichs schematisch (75–100 %)",
                "Chordwise: from shell trailing edge LIVT {}; outside its y range schematic (75–100 %)",
                t.number
            ),
            (None, _) => tr("Tiefenlage schematisch (75–100 %), nicht in den Karten").into(),
        };
        for piece in pieces {
            hits.push(Hit::area(
                PlanformKey::ControlSurface(i),
                ring(&piece.front, &piece.rear),
                format!(
                    "{}\ny = {:.3} … {:.3} m\n{}\n{chordwise_note}",
                    control_name(app, control.symmetry),
                    control.y_start_m,
                    control.y_end_m,
                    deflections.join("\n")
                ),
                app.input
                    .alpha_distributions
                    .iter()
                    .find(|x| x.number == control.distribution)
                    .and_then(|x| x.line),
            ));
            let opacity = if selection == Some(PlanformKey::ControlSurface(i)) {
                0.6
            } else if piece.schematic {
                0.15
            } else {
                0.32
            };
            bands.push(FilledBand {
                edge_a: piece.front,
                edge_b: piece.rear,
                color: color.gamma_multiply(opacity),
            });
        }
        let y_mid = 0.5 * (control.y_start_m + control.y_end_m);
        control_labels.push((
            [
                y_mid,
                -(planform.trailing_edge_x_m(y_mid) + CONTROL_LABEL_OFFSET_M),
            ],
            format!(
                "{} {}{}",
                control_name(app, control.symmetry),
                distribution_numbers.join(", "),
                if schematic { tr(" (schem.)") } else { "" }
            ),
            color,
        ));
    }
    let shell_te_line: Vec<[f64; 2]> = shell_te_table
        .as_ref()
        .map(|t| livt_line(&planform, t))
        .unwrap_or_default();
    if let Some(table) = &shell_te_table {
        let (y_min, y_max) = table.y_range().unwrap_or((0.0, 0.0));
        hits.push(Hit::line(
            PlanformKey::ShellTrailingEdge(table.number),
            shell_te_line.clone(),
            trf!(
                "Schalen-Hinterkante LIVT {} (lt. Kartenkommentar)\n{}\ny = {y_min:.3} … {y_max:.3} m, x = {:.2} … {:.2} cm ab VK\n{}",
                "Shell trailing edge LIVT {} (per card comment)\n{}\ny = {y_min:.3} … {y_max:.3} m, x = {:.2} … {:.2} cm from LE\n{}",
                table.number,
                table.comment,
                table.value_at(y_min),
                table.value_at(y_max),
                if matches!(structure.livt_role(table.number), LivtRole::Unused) {
                    tr("vom Querschnittsteil nicht verwendet (nur Darstellung)")
                } else {
                    tr("vom Querschnittsteil auch als EINT-/Steg-Lage verwendet")
                }
            ),
            Some(table.line),
        ));
    }
    let mut ballast_line: Vec<[f64; 2]> = Vec::new();
    if let Some(ball) = &ballast {
        let loaded_ys: Vec<f64> = ball
            .mass_per_length_kg_per_m
            .iter()
            .filter(|q| q.value > 0.0)
            .map(|q| q.y_m)
            .collect();
        if let (Some(&first_loaded), Some(&last_loaded)) = (loaded_ys.first(), loaded_ys.last()) {
            // region with m' > 0 including the ramps
            let y_start = ball
                .mass_per_length_kg_per_m
                .iter()
                .rev()
                .find(|q| q.y_m < first_loaded)
                .map_or(first_loaded, |q| {
                    q.y_m.max(first_loaded - BALLAST_RAMP_MAX_M)
                });
            let y_end = ball
                .mass_per_length_kg_per_m
                .iter()
                .find(|q| q.y_m > last_loaded)
                .map_or(last_loaded, |q| q.y_m.min(last_loaded + BALLAST_RAMP_MAX_M));
            let (leading, trailing) = chord_band(&planform, y_start, y_end, 0.0, 1.0);
            let mut tooltip = trf!(
                "Ballast {:.1} kg (beide Hälften), y = {y_start:.3} … {y_end:.3} m",
                "Ballast {:.1} kg (both halves), y = {y_start:.3} … {y_end:.3} m",
                ball.total_mass_kg()
            );
            if let Some(g) = &geometry {
                if let Some(cg) = g.ballast_cg_x_m {
                    tooltip.push_str(&trf!("\nSchwerpunkt x = {cg:.3} m", "\nCG x = {cg:.3} m"));
                }
            }
            if !ball.x_m.is_empty() {
                let ballast_x = mulabit_core::aero::wing_loads::Polyline::from_pairs(
                    &ball
                        .x_m
                        .iter()
                        .flat_map(|q| [q.y_m, q.value])
                        .collect::<Vec<_>>(),
                );
                let mut ys: Vec<f64> = ball
                    .mass_per_length_kg_per_m
                    .iter()
                    .map(|q| q.y_m)
                    .filter(|&y| y >= y_start && y <= y_end)
                    .collect();
                ys.dedup();
                ballast_line = ys.iter().map(|&y| [y, -ballast_x.at(y)]).collect();
                tooltip.push_str(tr("\nLinie: Ballastlage x(y) (BALL-Satz 2)"));
            }
            hits.push(Hit::area(
                PlanformKey::Ballast,
                ring(&leading, &trailing),
                tooltip,
                Some(ball.line),
            ));
            bands.push(FilledBand {
                edge_a: leading,
                edge_b: trailing,
                color: color_ballast.gamma_multiply(if selection == Some(PlanformKey::Ballast) {
                    0.4
                } else {
                    0.18
                }),
            });
        }
    }
    for line in &structural {
        let (y_min, y_max) = line.y_range_m;
        let (x_min, x_max) = line.x_range_cm;
        let mut tooltip = trf!(
            "{} ({})\ny = {y_min:.3} … {y_max:.3} m (STRT-Stationen), x = {x_min:.2} … {x_max:.2} cm ab VK",
            "{} ({})\ny = {y_min:.3} … {y_max:.3} m (STRT stations), x = {x_min:.2} … {x_max:.2} cm from LE",
            structural_label(line),
            match line.kind {
                StructuralKind::Web { .. } => tr("Steg"),
                StructuralKind::Boundary { .. } => tr("Schalengrenze"),
            }
        );
        if line.limited {
            tooltip.push_str(tr(
                "\nteilweise außerhalb VK … HK: dort auf dem Umriss gezeichnet",
            ));
        }
        for piece in &line.pieces {
            hits.push(Hit::line(
                line.key(),
                piece.clone(),
                tooltip.clone(),
                Some(line.line),
            ));
        }
    }
    if let Some(g) = &geometry {
        if g.shear_center_line.len() >= 2 {
            let points: Vec<[f64; 2]> = g
                .shear_center_line
                .x
                .iter()
                .zip(&g.shear_center_line.f)
                .map(|(&y, &x)| [y, -x])
                .collect();
            hits.push(Hit::line(
                PlanformKey::ShearCenterLine,
                points,
                tr("Schubmittelpunktlinie (LADA-Satz 2, nach dem Loader)").into(),
                app.input.lada_cards.first().map(|l| l.line),
            ));
        }
        if let Some(x) = g.neutral_point_x_m {
            hits.push(Hit::line(
                PlanformKey::NeutralPoint,
                vec![[0.0, -x], [g.half_span_m, -x]],
                trf!(
                    "Neutralpunkt x_NP = {x:.4} m (NP-Fall)",
                    "Neutral point x_NP = {x:.4} m (NP case)"
                ),
                None,
            ));
        }
        if app.view_state.planform_show_output_stations {
            for (i, &y) in g.stations_m.iter().enumerate() {
                hits.push(Hit::line(
                    PlanformKey::OutputStation(i),
                    vec![
                        [y, -planform.leading_edge_x_m(y)],
                        [y, -planform.trailing_edge_x_m(y)],
                    ],
                    trf!(
                        "Ausgabestation {} y = {y:.3} m, c = {:.3} m",
                        "Output station {} y = {y:.3} m, c = {:.3} m",
                        i + 1,
                        planform.chord_m(y)
                    ),
                    None,
                ));
            }
        }
    }
    for (i, &StrtStation { card, y_m: y, .. }) in strt.iter().enumerate() {
        hits.push(Hit::line(
            PlanformKey::StrtStation(i),
            vec![
                [y, -planform.leading_edge_x_m(y) + STRT_LINE_OVERHANG_M],
                [y, -planform.trailing_edge_x_m(y) - STRT_LINE_OVERHANG_M],
            ],
            trf!(
                "STRT-Station y = {y:.3} m, c = {:.3} m\nKlick: Querschnitt anzeigen",
                "STRT station y = {y:.3} m, c = {:.3} m\nClick: show cross section",
                planform.chord_m(y)
            ),
            Some(structure.strt_cards[card].line),
        ));
    }

    // ribs of the project (active wing or tail deck): chord lines
    let rib_lines: Vec<Vec<[f64; 2]>> = app
        .project
        .as_ref()
        .map(|p| {
            p.active_ribs()
                .iter()
                .map(|r| {
                    let x_le = planform.leading_edge_x_m(r.y_m);
                    vec![[r.y_m, -x_le], [r.y_m, -(x_le + planform.chord_m(r.y_m))]]
                })
                .collect()
        })
        .unwrap_or_default();
    let rib_color = super::aircraft::frame_color(dark);

    let response = Plot::new("grundriss")
        .data_aspect(1.0)
        .legend(Legend::default().position(egui_plot::Corner::LeftBottom))
        .show_x(false)
        .show_y(false)
        .x_axis_label("y [m]")
        .y_axis_label(tr("−x [m] (Flugrichtung nach oben)"))
        .show(ui, |plot_ui| {
            plot_ui.line(
                Line::new(tr("Umriss"), PlotPoints::new(outline_points.clone()))
                    .allow_band(false)
                    .color(text_color)
                    .width(2.0),
            );
            for line in &rib_lines {
                plot_ui.line(
                    Line::new(tr("Rippen"), PlotPoints::new(line.clone()))
                        .color(rib_color)
                        .style(LineStyle::dashed_dense())
                        .width(1.5),
                );
            }
            for band in &bands {
                // only for the bounds
                plot_ui.line(
                    Line::new("", PlotPoints::new(ring(&band.edge_a, &band.edge_b)))
                        .allow_band(false)
                        .color(egui::Color32::TRANSPARENT)
                        .allow_hover(false),
                );
            }
            for line in &structural {
                let (name, color, style, width, label) = match &line.kind {
                    StructuralKind::Web { number, .. } => (
                        tr("Steg (STEG)"),
                        color_web,
                        LineStyle::Solid,
                        2.0,
                        format!("S{number}"),
                    ),
                    StructuralKind::Boundary { segments, .. } => (
                        tr("Schalengrenze (EINT)"),
                        color_boundary,
                        LineStyle::dashed_dense(),
                        1.2,
                        format!("E{}", segments.first().map_or(0, |s| s.0)),
                    ),
                };
                for piece in &line.pieces {
                    plot_ui.line(
                        Line::new(name, PlotPoints::new(piece.clone()))
                            .allow_band(false)
                            .color(color)
                            .style(style)
                            .width(width)
                            .allow_hover(false),
                    );
                }
                if let Some(last) = line.points().last() {
                    plot_ui.text(
                        Text::new(
                            "",
                            PlotPoint::new(last[0], last[1]),
                            RichText::new(format!(" {label}")).small(),
                        )
                        .color(gray)
                        .anchor(egui::Align2::LEFT_CENTER),
                    );
                }
            }
            if let Some(g) = &geometry {
                if g.shear_center_line.len() >= 2 {
                    let points: Vec<[f64; 2]> = g
                        .shear_center_line
                        .x
                        .iter()
                        .zip(&g.shear_center_line.f)
                        .map(|(&y, &x)| [y, -x])
                        .collect();
                    plot_ui.line(
                        Line::new(tr("Schubmittelpunkt"), PlotPoints::new(points))
                            .allow_band(false)
                            .color(color_shear_center)
                            .style(LineStyle::dashed_loose())
                            .width(2.0)
                            .allow_hover(false),
                    );
                }
                if let Some(x) = g.neutral_point_x_m {
                    plot_ui.line(
                        Line::new(
                            tr("Neutralpunkt"),
                            PlotPoints::new(vec![[0.0, -x], [g.half_span_m, -x]]),
                        )
                        .allow_band(false)
                        .color(color_neutral_point)
                        .style(LineStyle::dotted_dense())
                        .width(2.0)
                        .allow_hover(false),
                    );
                }
                if app.view_state.planform_show_output_stations {
                    for &y in &g.stations_m {
                        plot_ui.line(
                            Line::new(
                                tr("Ausgabestationen"),
                                PlotPoints::new(vec![
                                    [y, -planform.leading_edge_x_m(y)],
                                    [y, -planform.trailing_edge_x_m(y)],
                                ]),
                            )
                            .allow_band(false)
                            .color(gray)
                            .width(0.5)
                            .allow_hover(false),
                        );
                    }
                }
            }
            if !ballast_line.is_empty() {
                plot_ui.points(
                    egui_plot::Points::new(
                        tr("Ballast x(y)"),
                        PlotPoints::new(ballast_line.clone()),
                    )
                    .color(color_ballast)
                    .radius(3.0)
                    .allow_hover(false),
                );
            }
            for &StrtStation { y_m: y, .. } in &strt {
                plot_ui.line(
                    Line::new(
                        tr("STRT-Station (Querschnitt)"),
                        PlotPoints::new(vec![
                            [y, -planform.leading_edge_x_m(y) + STRT_LINE_OVERHANG_M],
                            [y, -planform.trailing_edge_x_m(y) - STRT_LINE_OVERHANG_M],
                        ]),
                    )
                    .allow_band(false)
                    .color(color_strt)
                    .width(2.0)
                    .allow_hover(false),
                );
            }
            if !shell_te_line.is_empty() {
                let number = shell_te_table.as_ref().map_or(0, |t| t.number);
                plot_ui.line(
                    Line::new(
                        trf!(
                            "Schalen-Hinterkante LIVT {number} (lt. Kartenkommentar)",
                            "Shell trailing edge LIVT {number} (per card comment)"
                        ),
                        PlotPoints::new(shell_te_line.clone()),
                    )
                    .allow_band(false)
                    .color(color_shell_te)
                    .width(2.0)
                    .allow_hover(false),
                );
            }
            // legend entries: +1 = flap (symmetric), -1 = aileron (antisymmetric)
            for kind in [1, -1] {
                if app
                    .input
                    .control_surfaces
                    .iter()
                    .any(|c| c.symmetry.signum() == kind)
                {
                    plot_ui.line(
                        Line::new(control_name(app, kind), PlotPoints::new(vec![[0.0, 0.0]]))
                            .allow_band(false)
                            .color(control_color(dark, kind).gamma_multiply(0.6))
                            .width(6.0)
                            .allow_hover(false),
                    );
                }
            }
            if ballast.is_some() {
                plot_ui.line(
                    Line::new(tr("Ballastbereich"), PlotPoints::new(vec![[0.0, 0.0]]))
                        .allow_band(false)
                        .color(color_ballast.gamma_multiply(0.5))
                        .width(6.0)
                        .allow_hover(false),
                );
            }
        });
    let painter = canvas::plot_painter(ui, &response);
    for band in &bands {
        canvas::fill_strip(
            &painter,
            &response.transform,
            &band.edge_a,
            &band.edge_b,
            band.color,
        );
    }
    for (point, text, color) in &control_labels {
        let screen_pos = response
            .transform
            .position_from_point(&PlotPoint::new(point[0], point[1]));
        painter.text(
            screen_pos,
            egui::Align2::CENTER_TOP,
            text,
            egui::FontId::proportional(12.0),
            *color,
        );
    }
    // STRT labels above the leading edge, without overlap
    let mut last_label_x_px = f32::NEG_INFINITY;
    for &StrtStation { y_m: y, .. } in &strt {
        let screen_pos = response.transform.position_from_point(&PlotPoint::new(
            y,
            -planform.leading_edge_x_m(y) + STRT_LINE_OVERHANG_M,
        ));
        if screen_pos.x - last_label_x_px < STRT_LABEL_MIN_PX {
            continue;
        }
        last_label_x_px = screen_pos.x;
        painter.text(
            screen_pos + egui::vec2(0.0, -2.0),
            egui::Align2::CENTER_BOTTOM,
            format!("{y:.3}"),
            egui::FontId::proportional(10.0),
            color_strt,
        );
    }
    if let Some(key) = selection {
        if let Some(hit) = hits.iter().find(|h| h.key == key) {
            let mut points = hit.points.clone();
            if hit.area {
                if let Some(&first) = points.first() {
                    points.push(first);
                }
            }
            canvas::polyline(
                &painter,
                &response.transform,
                &points,
                egui::Stroke::new(3.5, super::select_color(ui)),
            );
        }
    }
    let interaction = canvas::interact(&hits, &response, |_, _| {});
    if let Some(key) = interaction.clicked.or(table_click) {
        app.view_state.planform_selection = Some(key);
        app.view_state.scroll_to_selection = interaction.clicked.is_some();
        if let PlanformKey::StrtStation(i) = key {
            if let Some(&StrtStation { y_m: y, .. }) = strt.get(i) {
                app.view_state.section_y_m = y;
                app.view_state.section_fuselage = false;
                if interaction.clicked.is_some() {
                    app.persistent.nav = Nav::CrossSection;
                }
            }
        }
    }
    if let Some(line) = interaction.jump_line.or(jump) {
        app.jump_to_line(line);
    }
}

/// Same control-surface region (kind and y range)?
fn same_region(a: &ControlSurface, b: &ControlSurface) -> bool {
    a.symmetry.signum() == b.symmetry.signum()
        && (a.y_start_m - b.y_start_m).abs() < SAME_POSITION_M
        && (a.y_end_m - b.y_end_m).abs() < SAME_POSITION_M
}

/// Component of the shown deck, if it is one of the open project.
fn deck_kind(app: &MulabitApp) -> Option<(ComponentKind, HorizontalSurfaceRole)> {
    let state = app.project.as_ref()?;
    let deck = &state.built.decks[state.active_deck?];
    Some((deck.kind, state.built.project.horizontal_surface_role()))
}

/// The control surfaces are flaps and ailerons (wing deck, or a deck
/// without project).
fn wing_controls(app: &MulabitApp) -> bool {
    !matches!(
        deck_kind(app),
        Some((
            ComponentKind::HorizontalTail | ComponentKind::VerticalTail,
            _
        ))
    )
}

/// Flap (symmetric, ALS) or aileron (antisymmetric, ALA); the tail decks
/// of a project: elevator, canard elevator, ruddervator or rudder.
pub fn control_name(app: &MulabitApp, kind: i32) -> String {
    let surface = match deck_kind(app) {
        Some((ComponentKind::HorizontalTail, role)) => tr(role.control_surface_label()),
        Some((ComponentKind::VerticalTail, _)) => tr("Seitenruder"),
        _ => {
            return if kind > 0 {
                tr("Landeklappe (ALS)")
            } else {
                tr("Querruder (ALA)")
            }
            .into();
        }
    };
    format!("{surface} ({})", if kind > 0 { "ALS" } else { "ALA" })
}

fn control_color(dark: bool, kind: i32) -> egui::Color32 {
    super::case_color(dark, if kind > 0 { 4 } else { 2 })
}

#[cfg(test)]
mod tests {
    use super::*;
    use mulabit_core::tolerance::FLOAT_EXACT;

    fn test_planform() -> Planform {
        Planform::from_core(crate::model::CorePlanform::from_umr(
            &[0.0, 2.0, 5.0, 1.0],
            &[0.0, 0.0, 5.0, 0.5],
        ))
    }

    #[test]
    fn outline_closed() {
        let points = outline(&test_planform());
        assert_eq!(points.first(), points.last());
        assert_eq!(points[1], [5.0, -0.5]);
        assert_eq!(points[2], [5.0, -1.5]);
    }

    #[test]
    fn livt_in_planform() {
        let table = LivtTable {
            number: 7,
            points: mulabit_core::input::span_points(&[0.0, 50.0, 2.5, 40.0]),
            line: 0,
            comment: String::new(),
        };
        let line = livt_line(&test_planform(), &table);
        assert_eq!(line.len(), 2);
        assert!((line[0][1] + 0.5).abs() < FLOAT_EXACT);
        // y = 2.5: leading edge 0.25 m + 0.40 m
        assert!((line[1][1] + 0.65).abs() < FLOAT_EXACT);
    }

    #[test]
    fn control_band_from_shell_te() {
        let table = LivtTable {
            number: 15,
            points: mulabit_core::input::span_points(&[1.0, 120.0, 4.0, 80.0]),
            line: 0,
            comment: String::new(),
        };
        // range entirely within the table: one band, not schematic, front = LIVT
        let bands = control_bands(&test_planform(), Some(&table), 2.0, 3.0);
        assert_eq!(bands.len(), 1);
        assert!(!bands[0].schematic);
        let shell_te_x = test_planform().planform_x_m(2.0, table.value_at(2.0));
        assert!((bands[0].front[0][1] + shell_te_x).abs() < FLOAT_EXACT);
        assert!((bands[0].rear[0][1] + test_planform().trailing_edge_x_m(2.0)).abs() < FLOAT_EXACT);
        // partly outside: schematic + LIVT + schematic
        let bands = control_bands(&test_planform(), Some(&table), 0.5, 4.5);
        assert_eq!(
            bands.iter().map(|b| b.schematic).collect::<Vec<_>>(),
            vec![true, false, true]
        );
        // without a table: schematic
        assert!(control_bands(&test_planform(), None, 2.0, 3.0)[0].schematic);
    }

    /// Legacy wing: webs at 30 % and 72 % chord given in % + cm (no LIVT),
    /// cap boundaries at 30 % ± 4 cm and the skin boundary at 73 %; all of
    /// them must be planform lines over the STRT stations.
    #[test]
    fn structural_lines_of_the_legacy_wing() {
        let path = concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../../examples/legacy/LEGACY.DAT"
        );
        let bytes = std::fs::read(path).unwrap();
        let text: String = bytes.iter().map(|&b| b as char).collect();
        let deck = crate::deck::Deck::parse(&text);
        let planform = Planform::from_deck(&deck).unwrap();
        let (structure, _) = mulabit_core::input::structure::read(&deck);
        let lines = structural_lines(&planform, &structure);
        let webs: Vec<_> = lines
            .iter()
            .filter_map(|l| match l.kind {
                StructuralKind::Web { number, end, .. } => Some((number, end)),
                _ => None,
            })
            .collect();
        assert_eq!(webs, vec![(1, WebEnd::Both), (2, WebEnd::Both)]);
        let stations = structure.stations();
        let root_y = stations[0].y_m;
        let root_chord_cm = CM_PER_M * planform.chord_m(root_y);
        // web 1 at the root: 30 % chord, one continuous piece over all stations
        let web1 = &lines[0];
        assert_eq!(web1.pieces.len(), 1);
        assert_eq!(web1.pieces[0].len(), stations.len());
        let expected_x = planform.planform_x_m(root_y, 0.30 * root_chord_cm);
        assert!((web1.pieces[0][0][1] + expected_x).abs() < FLOAT_EXACT);
        // boundaries: 73 %, 30 % + 4 cm, 30 % - 4 cm, each upper and lower merged
        let boundaries: Vec<_> = lines
            .iter()
            .filter_map(|l| match &l.kind {
                StructuralKind::Boundary { segments, .. } => Some(segments.len()),
                _ => None,
            })
            .collect();
        assert_eq!(boundaries, vec![2, 2, 2]);
        assert!(lines.iter().all(|l| !l.limited));
    }

    #[test]
    fn band_between_fractions() {
        let (front, rear) = chord_band(&test_planform(), 0.0, 5.0, 0.75, 1.0);
        assert_eq!(front.len(), 2);
        assert!((front[0][1] + 1.5).abs() < FLOAT_EXACT);
        assert!((rear[1][1] + 1.5).abs() < FLOAT_EXACT);
    }
}
