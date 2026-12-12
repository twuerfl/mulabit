//! Steps -> `.dat` card deck.
//!
//! Every typed step is written as one card. Numbers are written in the
//! shortest form that reads back to the same f64 value; long sets are
//! continued on the next line with an `F` word (DLFF continuation). The
//! writer checks every card it writes by reading it back with the card
//! reader of the converter ([`super::dat_reader`]) in the run state of its
//! position: the deck written from a document always means exactly the
//! typed values of the document.

use super::dat_reader::{
    is_skipped, load_case_title_cols, material_name_cols, parse_lines, planform_title_cols,
    read_card, Codec, ParseState,
};
use super::model::*;
use super::InputError;
use crate::aero::cards::{first_data_column, ENDE_OPTION_COL, MLTH_SWEEP_COL};
use crate::input::dlff::CARD_COLUMNS;
use crate::section::cards::{
    read_fortran_fixed, DATA_COL, PROF2_DECIMALS, PROF2_FIELD_WIDTH, PROF3_ANGLE_DECIMALS,
    PROF3_FIELD_WIDTH, PROF3_XY_DECIMALS, PROF_FIRST_COL, PROF_FMT3_TAG, PROF_FMT3_TAG_COLS,
    PROF_NUMBER_COLS, PROF_POINTS_PER_LINE, SCHI_COL, SCHI_RESTART_INDEX,
};
use crate::section::fuselage::{RULA_COL, RULA_TITLE_COLS, RUMP_COL, RUPL_COL};

/// Last column used by card content: a continuation `F` after it still
/// lies within the 80 columns DLFF reads.
const LAST_CONTENT_COL: usize = CARD_COLUMNS - 1;

/// Value of the PROF format-3 tag field (x = 100 % without decimal point).
const PROF_FMT3_X_FIRST_PCT: f64 = 100.0;

/// Error of a field while writing a card.
#[derive(Debug)]
pub(super) struct FieldError {
    /// field path relative to the step (e.g. "title", "points[3].x_pct")
    pub field: String,
    pub message: String,
}

fn field_error(field: impl Into<String>, message: impl Into<String>) -> FieldError {
    FieldError {
        field: field.into(),
        message: message.into(),
    }
}

/// Number in the shortest decimal form that reads back exactly (DLFF word).
fn num(value: f64) -> String {
    format!("{value}")
}

/// Blanks between the continuation `F` of a RUMP card and its options.
const OPTION_GAP: usize = 2;

/// Text of a card under construction.
struct CardText {
    lines: Vec<Vec<u8>>,
    current: Vec<u8>,
    /// columns kept free at the end of the first line (options appended
    /// after the sets)
    first_line_reserve: usize,
}

impl CardText {
    fn new(name: &str) -> Self {
        let mut current = name.as_bytes().to_vec();
        current.resize(4, b' ');
        CardText {
            lines: Vec::new(),
            current,
            first_line_reserve: 0,
        }
    }

    /// Blanks up to 1-based column `col` (exclusive): the next character
    /// lands in column `col`.
    fn pad_to(&mut self, col: usize) -> Result<(), String> {
        if self.current.len() >= col {
            return Err(format!("text reaches column {col}"));
        }
        self.current.resize(col - 1, b' ');
        Ok(())
    }

    /// Text from 1-based column `col`, at most `width` bytes.
    fn text(&mut self, col: usize, text: &[u8], width: usize) -> Result<(), String> {
        if text.len() > width {
            return Err(format!("longer than {width} characters"));
        }
        self.pad_to(col)?;
        self.current.extend_from_slice(text);
        Ok(())
    }

    fn limit(&self) -> usize {
        if self.lines.is_empty() {
            LAST_CONTENT_COL - self.first_line_reserve
        } else {
            LAST_CONTENT_COL
        }
    }

    /// Append a token; continue on a new line (`F`) if it does not fit.
    fn token(&mut self, token: &str) -> Result<(), String> {
        if self.current.len() + token.len() > self.limit() {
            if token.len() > LAST_CONTENT_COL {
                return Err(format!("number '{}' too long", token.trim()));
            }
            self.current.push(b'F');
            self.lines.push(std::mem::take(&mut self.current));
        }
        self.current.extend_from_slice(token.as_bytes());
        Ok(())
    }

    /// DLFF sets: words separated by a blank, a set ended by a second
    /// blank, an empty set as a single blank.
    fn sets(&mut self, sets: &[Vec<String>]) -> Result<(), String> {
        for set in sets {
            if set.is_empty() {
                self.token(" ")?;
            }
            for (i, word) in set.iter().enumerate() {
                let end = if i + 1 == set.len() { "  " } else { " " };
                self.token(&format!("{word}{end}"))?;
            }
        }
        Ok(())
    }

    /// Text appended to the current line (options behind the sets).
    fn append(&mut self, text: &str) -> Result<(), String> {
        if self.current.len() + text.len() > CARD_COLUMNS {
            return Err(format!("option {text} does not fit into column 80"));
        }
        self.current.extend_from_slice(text.as_bytes());
        Ok(())
    }

    fn finish(mut self) -> Vec<Vec<u8>> {
        self.lines.push(self.current);
        for line in &mut self.lines {
            let len = line.iter().rposition(|&c| c != b' ').map_or(0, |i| i + 1);
            line.truncate(len);
        }
        self.lines
    }
}

/// Error mapper of a layout error to a field.
fn layout(field: &'static str) -> impl Fn(String) -> FieldError {
    move |message| field_error(field, message)
}

fn words(values: impl IntoIterator<Item = f64>) -> Vec<String> {
    values.into_iter().map(num).collect()
}

fn span_words(points: &[SpanValue]) -> Vec<String> {
    words(points.iter().flat_map(|p| [p.y_m, p.value]))
}

fn position_words(points: &[PositionPoint]) -> Vec<String> {
    words(points.iter().flat_map(|p| [p.y_m, p.x_m]))
}

fn option_text(letter: char, on: bool) -> String {
    if on {
        format!("*{letter}")
    } else {
        format!("*{letter}N")
    }
}

/// Canonical card lines of a typed step (raw steps: their lines).
pub(super) fn card_lines(step: &Step, codec: Codec) -> Result<Vec<Vec<u8>>, FieldError> {
    let encode = |field: &str, text: &str| {
        codec.encode(text).map_err(|c| {
            field_error(
                field,
                format!("character '{c}' cannot be written in the deck encoding"),
            )
        })
    };
    let name = step.card_name().unwrap_or("");
    let mut card = CardText::new(name);
    match step {
        Step::Raw(raw) => {
            return raw
                .lines
                .iter()
                .enumerate()
                .map(|(i, line)| encode(&format!("lines[{i}]"), line))
                .collect();
        }
        Step::Planform(s) | Step::PlanformChange(s) => {
            let cols = planform_title_cols();
            card.text(cols.start + 1, &encode("title", &s.title)?, cols.len())
                .map_err(layout("title"))?;
            if let Some(g) = &s.geometry {
                let mut chord = words(g.chord.iter().flat_map(|p| [p.y_m, p.chord_m]));
                chord.extend(g.tip_ellipse_length_m.map(num));
                let mut leading_edge = words(g.leading_edge.iter().flat_map(|p| [p.y_m, p.x_m]));
                leading_edge.extend(g.tip_ellipse_leading_edge_offset_m.map(num));
                let cm = match &g.profile_cm_half {
                    None => Vec::new(),
                    Some(CmHalf::Constant(value)) => vec![num(*value)],
                    Some(CmHalf::Table(table)) => span_words(table),
                };
                card.pad_to(first_data_column(name))
                    .map_err(layout("title"))?;
                card.sets(&[chord, leading_edge, cm])
                    .map_err(layout("geometry"))?;
            }
        }
        Step::AlphaDistribution(s) => {
            let mut set = words(s.points.iter().flat_map(|p| [p.y_m, p.alpha_deg]));
            set.extend(s.flap_cm_slope_per_deg.map(num));
            card.pad_to(first_data_column(name)).map_err(layout(""))?;
            card.sets(&[set]).map_err(layout("points"))?;
        }
        Step::Multhopp(s) => {
            let set = match (s.half_lift_slope_per_rad, s.neutral_point_chord_fraction) {
                (c, Some(xi)) => vec![num(c.unwrap_or(0.0)), num(xi)],
                (Some(c), None) => vec![num(c)],
                (None, None) => Vec::new(),
            };
            card.pad_to(first_data_column(name)).map_err(layout(""))?;
            card.sets(&[set])
                .map_err(layout("half_lift_slope_per_rad"))?;
            if let Some(sweep) = s.sweep_deg {
                card.pad_to(MLTH_SWEEP_COL).map_err(|_| {
                    field_error(
                        "neutral_point_chord_fraction",
                        format!(
                            "lift slope and neutral point must fit before column {MLTH_SWEEP_COL} (sweep angle)"
                        ),
                    )
                })?;
                card.sets(&[vec![num(sweep)]])
                    .map_err(layout("sweep_deg"))?;
            }
        }
        Step::AlphaDeviation(s) => {
            card.pad_to(first_data_column(name)).map_err(layout(""))?;
            card.sets(&[
                span_words(&s.base_distribution_factor),
                span_words(&s.distribution_2_deg),
            ])
            .map_err(layout("base_distribution_factor"))?;
        }
        Step::MassCase(s) => {
            let mut masses = words([s.total_mass_kg, s.non_lifting_mass_kg]);
            masses.extend(words(s.stations.iter().flat_map(|p| [p.y_m, p.step_m])));
            let tail = match &s.tail {
                None => Vec::new(),
                Some(t) => {
                    let mut tail = words([
                        t.cg_offset_m,
                        t.tail_arm_m,
                        t.tail_cm0,
                        t.tail_chord_m,
                        t.tail_area_m2,
                        t.fuselage_neutral_point_shift_m,
                    ]);
                    tail.extend(t.delta_alpha_h_deg.map(num));
                    tail
                }
            };
            card.pad_to(first_data_column(name)).map_err(layout(""))?;
            card.sets(&[masses, position_words(&s.shear_center), tail])
                .map_err(layout("stations"))?;
            if let Some(on) = s.summary {
                card.append(&option_text('S', on))
                    .map_err(layout("summary"))?;
            }
        }
        Step::Ballast(s) => {
            card.pad_to(first_data_column(name)).map_err(layout(""))?;
            card.sets(&[
                span_words(&s.mass_per_length_kg_per_m),
                position_words(&s.center_of_gravity),
            ])
            .map_err(layout("mass_per_length_kg_per_m"))?;
        }
        Step::LoadCase(s) => {
            let cols = load_case_title_cols();
            card.text(cols.start + 1, &encode("title", &s.title)?, cols.len())
                .map_err(layout("title"))?;
            let mut set = words([s.load_factor, s.speed_kmh]);
            if !s.distributions.is_empty() || s.ballast_marker != 0 {
                set.extend(s.distributions.iter().map(|d| d.to_string()));
                set.push(s.ballast_marker.to_string());
            }
            let tail = if s.tail_correction {
                vec!["1".to_string()]
            } else {
                Vec::new()
            };
            card.pad_to(first_data_column(name))
                .map_err(layout("title"))?;
            card.sets(&[set, tail]).map_err(layout("distributions"))?;
        }
        Step::PointLoad(s) => {
            let optional = [
                ("x_m", s.x_m),
                ("torsion_moment_n_m", s.torsion_moment_n_m),
                ("bending_moment_n_m", s.bending_moment_n_m),
            ];
            let mut set = words([s.y_m, s.force_n]);
            if let Some(last) = optional.iter().rposition(|(_, v)| v.is_some()) {
                for (field, value) in &optional[..=last] {
                    let Some(value) = value else {
                        return Err(field_error(
                            *field,
                            format!(
                                "required because '{}' is given (values are positional)",
                                optional[last].0
                            ),
                        ));
                    };
                    set.push(num(*value));
                }
            }
            card.pad_to(first_data_column(name)).map_err(layout(""))?;
            card.sets(&[set]).map_err(layout("y_m"))?;
        }
        Step::LoadCaseCollective(s) => {
            let codes: Vec<String> = s.codes.iter().map(|c| c.to_string()).collect();
            let mut sets = if s.end_mark == crate::aero::lfs::LAKO_END_MARK_OWN_TABLES {
                // the list must end in a set of its own before the tables
                vec![codes, vec![s.end_mark.to_string()]]
            } else {
                let mut list = codes;
                list.push(s.end_mark.to_string());
                vec![list]
            };
            if let Some(tables) = &s.tables {
                sets.push(words(tables.utility.iter().copied()));
                if let Some(acrobatic) = &tables.acrobatic {
                    sets.push(words(acrobatic.iter().copied()));
                }
            }
            card.pad_to(first_data_column(name)).map_err(layout(""))?;
            card.sets(&sets).map_err(layout("codes"))?;
            let mut lines = card.finish();
            let text = encode("text", &s.text)?;
            if text.len() > CARD_COLUMNS {
                return Err(field_error("text", "longer than 80 characters"));
            }
            lines.push(text);
            return Ok(lines);
        }
        Step::RegulationEnvelope(s) => {
            let mut set = words([s.ca_max, s.cw_min, s.v1_kmh, s.v2_kmh, s.v3_kmh]);
            set.push(i64::from(s.acrobatic).to_string());
            set.push(s.ballast_marker.to_string());
            set.extend(s.flap_ca_max.map(num));
            card.pad_to(first_data_column(name)).map_err(layout(""))?;
            card.sets(&[set]).map_err(layout("ca_max"))?;
        }
        Step::LongitudinalStability(s) => {
            let values = [
                ("tail_area_m2", s.tail_area_m2.or(Some(0.0))),
                ("elevator_chord_pct", s.elevator_chord_pct),
                ("tail_aspect_ratio", s.tail_aspect_ratio),
                ("delta_alpha_h_deg", s.delta_alpha_h_deg),
                ("downwash_factor", s.downwash_factor),
                ("tail_height_m", s.tail_height_m),
            ];
            let given = values.iter().rposition(|(_, v)| v.is_some()).unwrap_or(0);
            let given = if s.tail_area_m2.is_none() && given == 0 {
                None
            } else {
                Some(given)
            };
            let mut set = Vec::new();
            if let Some(last) = given {
                for (field, value) in &values[..=last] {
                    let Some(value) = value else {
                        return Err(field_error(
                            *field,
                            format!(
                                "required because '{}' is given (values are positional)",
                                values[last].0
                            ),
                        ));
                    };
                    set.push(num(*value));
                }
            }
            card.pad_to(first_data_column(name)).map_err(layout(""))?;
            card.sets(&[set]).map_err(layout("tail_area_m2"))?;
        }
        Step::Profile(s) => return profile_lines(s, codec),
        Step::Material(s) => {
            card.current
                .push(if s.restart_numbering { b'1' } else { b' ' });
            debug_assert_eq!(card.current.len(), SCHI_RESTART_INDEX + 1);
            let cols = material_name_cols();
            card.text(cols.start + 1, &encode("name", &s.name)?, cols.len())
                .map_err(layout("name"))?;
            let mut set = words([
                s.e_spanwise_per_cm2,
                s.e_chordwise_per_cm2,
                s.shear_modulus_per_cm2,
                s.density_g_per_cm3,
            ]);
            match (s.sigma_allowable_per_cm2, s.tau_allowable_per_cm2) {
                (Some(sigma), Some(tau)) => set.extend(words([sigma, tau])),
                (None, None) => {}
                (Some(_), None) => {
                    return Err(field_error(
                        "tau_allowable_per_cm2",
                        "required together with sigma_allowable_per_cm2",
                    ))
                }
                (None, Some(_)) => {
                    return Err(field_error(
                        "sigma_allowable_per_cm2",
                        "required together with tau_allowable_per_cm2",
                    ))
                }
            }
            card.pad_to(SCHI_COL).map_err(layout("name"))?;
            card.sets(&[set]).map_err(layout("e_spanwise_per_cm2"))?;
            if s.forces_in_newton {
                if card.current.len() < SCHI_COL - 1 {
                    card.pad_to(SCHI_COL).map_err(layout("forces_in_newton"))?;
                }
                card.append("N").map_err(layout("forces_in_newton"))?;
            }
        }
        Step::LinearDistributions(s) => {
            let sets: Vec<Vec<String>> = s.distributions.iter().map(|d| span_words(d)).collect();
            card.pad_to(DATA_COL).map_err(layout(""))?;
            card.sets(&sets).map_err(layout("distributions"))?;
        }
        Step::Shell(s) => {
            let mut set = vec![s.number.to_string()];
            for (i, layer) in s.layers.iter().enumerate() {
                set.push(layer.material.to_string());
                set.push(match (layer.thickness_mm, layer.thickness_distribution) {
                    (Some(t), None) => num(t),
                    (None, Some(d)) => (-d).to_string(),
                    _ => {
                        return Err(field_error(
                            format!("layers[{i}]"),
                            "give exactly one of thickness_mm and thickness_distribution",
                        ))
                    }
                });
            }
            card.pad_to(DATA_COL).map_err(layout(""))?;
            card.sets(&[set]).map_err(layout("layers"))?;
        }
        Step::Webs(s) => {
            let mut sets: Vec<Vec<String>> = s
                .webs
                .iter()
                .map(|w| {
                    let mut set = vec![if w.last { -w.number } else { w.number }.to_string()];
                    set.push(w.shell.to_string());
                    set.extend(words([
                        w.upper_chord_pct,
                        w.upper_offset_cm,
                        w.lower_chord_pct,
                        w.lower_offset_cm,
                    ]));
                    set
                })
                .collect();
            if s.zero_web_count {
                sets.push(vec!["0".to_string()]);
            }
            card.pad_to(DATA_COL).map_err(layout(""))?;
            card.sets(&sets).map_err(layout("webs"))?;
        }
        Step::Partition(s) => {
            let sets: Vec<Vec<String>> = s
                .sections
                .iter()
                .map(|c| {
                    let mut set = vec![
                        c.number.to_string(),
                        c.shell.to_string(),
                        c.search_mode.to_string(),
                    ];
                    set.extend(words([c.chord_pct, c.offset_cm]));
                    set
                })
                .collect();
            card.pad_to(DATA_COL).map_err(layout(""))?;
            card.sets(&sets).map_err(layout("sections"))?;
        }
        Step::WingSections(s) => {
            let mut options = Vec::new();
            if s.straight_contour {
                options.push(option_text('Q', true));
            }
            if let Some(on) = s.torsion_detail {
                options.push(option_text('T', on));
            }
            let options = options.join("  ");
            card.first_line_reserve = if options.is_empty() {
                0
            } else {
                options.len() + 2
            };
            let mut stations = s.stations_m.clone();
            if s.summary {
                match stations.last_mut() {
                    Some(last) if *last > 0.0 => *last = -*last,
                    _ => {
                        return Err(field_error(
                            "summary",
                            "needs a last station > 0 (written negative)",
                        ))
                    }
                }
            }
            card.pad_to(DATA_COL).map_err(layout(""))?;
            card.sets(&[words(stations)])
                .map_err(layout("stations_m"))?;
            let mut lines = card.finish();
            if !options.is_empty() {
                // the options are scanned on the card line only
                let first = &mut lines[0];
                first.extend_from_slice(b"  ");
                first.extend_from_slice(options.as_bytes());
            }
            return Ok(lines);
        }
        Step::Deflection(s) => {
            card.pad_to(first_data_column(name)).map_err(layout(""))?;
            card.sets(&[s.load_cases.iter().map(|c| c.to_string()).collect()])
                .map_err(layout("load_cases"))?;
        }
        Step::FuselageLoadCase(s) => {
            card.text(
                RULA_TITLE_COLS.start + 1,
                &encode("title", &s.title)?,
                RULA_TITLE_COLS.len(),
            )
            .map_err(layout("title"))?;
            let mut loads = words([
                s.vertical_force,
                s.horizontal_force,
                s.torsion_moment,
                s.vertical_force_x_m,
            ]);
            loads.extend(s.horizontal_force_x_m.map(num));
            let mut sets = vec![loads];
            if let Some(g) = &s.geometry {
                sets.push(words(
                    g.half_width.iter().flat_map(|p| [p.x_m, p.half_width_m]),
                ));
                sets.push(words(g.cut_positions_m.iter().flatten().copied()));
            }
            card.pad_to(RULA_COL).map_err(layout("title"))?;
            card.sets(&sets).map_err(layout("geometry"))?;
            if s.geometry.as_ref().is_some_and(|g| g.forces_in_newton) {
                card.append("N")
                    .map_err(layout("geometry.forces_in_newton"))?;
            }
        }
        Step::FuselagePointLoad(s) => {
            let set = words([
                s.x_m,
                s.vertical_force_n,
                s.horizontal_force_n,
                s.torsion_moment_n_m,
                s.clamp_x_m,
            ]);
            card.pad_to(RUPL_COL).map_err(layout(""))?;
            card.sets(&[set]).map_err(layout("x_m"))?;
        }
        Step::FuselageSection(s) => {
            if s.summary && s.lower_shape_m <= 0.0 {
                return Err(field_error(
                    "summary",
                    "needs lower_shape_m > 0 (written negative)",
                ));
            }
            let shape = if s.summary {
                -s.lower_shape_m
            } else {
                s.lower_shape_m
            };
            let mut values = vec![
                s.x_m,
                s.half_width_m,
                s.upper_height_m,
                s.upper_shape_m,
                s.lower_height_m,
                shape,
            ];
            match (s.cutout_bay_arm_m, s.cutout_bay_length_m) {
                (Some(arm), Some(length)) => {
                    // the 7th word is then the floor depth or 0 (none)
                    values.extend([s.floor_depth_m.unwrap_or(0.0), arm, length]);
                    if let Some(window) = &s.window_bay {
                        values.extend(window.words());
                    }
                }
                _ => values.extend(s.floor_depth_m),
            }
            let set = words(values);
            let mut options = Vec::new();
            if s.straight_contour {
                options.push(option_text('Q', true));
            }
            if let Some(on) = s.torsion_detail {
                options.push(option_text('T', on));
            }
            if let Some(points) = s.contour_points {
                // width and height of the plot are not used
                options.push(format!("*P 0 0 {points}"));
            }
            let options = options.join("  ");
            // the options are read from the first line: with a window row
            // the words continue on the next one (`F`), the options follow
            // the `F`
            if s.window_bay.is_some() && !options.is_empty() {
                card.first_line_reserve = options.len() + OPTION_GAP;
            }
            card.pad_to(RUMP_COL).map_err(layout(""))?;
            card.sets(&[set]).map_err(layout("x_m"))?;
            match card.lines.first_mut() {
                Some(_) if options.is_empty() => {}
                Some(first) if s.window_bay.is_some() && s.contour_points.is_none() => {
                    first.extend(std::iter::repeat_n(b' ', OPTION_GAP));
                    first.extend_from_slice(options.as_bytes());
                }
                Some(_) => return Err(field_error("", "values too long for one card line")),
                None => card.append(&options).map_err(layout(""))?,
            }
        }
        Step::End(s) => {
            if let Some(on) = s.echo_input {
                card.pad_to(ENDE_OPTION_COL + 1).map_err(layout(""))?;
                card.append(&option_text('P', on))
                    .map_err(layout("echo_input"))?;
            }
        }
    }
    Ok(card.finish())
}

/// Fixed-format field (Fortran Fw.d read): explicit decimal point if it
/// fits, otherwise implied decimals; `None` if the value cannot be written
/// exactly into `width` columns.
fn fixed_field(value: f64, width: usize, decimals: usize) -> Option<Vec<u8>> {
    let mut text = num(value);
    if !text.contains('.') {
        text.push('.');
    }
    let mut candidates = vec![text.clone()];
    // implied decimals: shift the decimal point by `decimals` places
    let (sign, digits) = match text.strip_prefix('-') {
        Some(rest) => ("-", rest),
        None => ("", text.as_str()),
    };
    if let Some((int, frac)) = digits.split_once('.') {
        if frac.len() <= decimals {
            let mut shifted = format!("{int}{frac}{}", "0".repeat(decimals - frac.len()));
            let trimmed = shifted.trim_start_matches('0');
            shifted = if trimmed.is_empty() {
                "0".into()
            } else {
                trimmed.into()
            };
            candidates.push(format!("{sign}{shifted}"));
        }
    }
    candidates
        .into_iter()
        .filter(|c| c.len() <= width)
        .map(|c| format!("{c:>width$}").into_bytes())
        .find(|field| read_fortran_fixed(field, decimals).to_bits() == value.to_bits())
}

/// PROF card line and point lines.
fn profile_lines(s: &Profile, codec: Codec) -> Result<Vec<Vec<u8>>, FieldError> {
    let given = s.normal_angles == NormalAngles::Given;
    let mut card = b"PROF ".to_vec();
    card.extend(codec.encode(&s.name).map_err(|c| {
        field_error(
            "name",
            format!("character '{c}' cannot be written in the deck encoding"),
        )
    })?);
    if card.len() > CARD_COLUMNS {
        return Err(field_error("name", "longer than 75 characters"));
    }
    let label = codec.encode(&s.line_label).map_err(|c| {
        field_error(
            "line_label",
            format!("character '{c}' cannot be written in the deck encoding"),
        )
    })?;
    if label.len() > PROF_NUMBER_COLS.start {
        return Err(field_error(
            "line_label",
            format!("longer than {} characters", PROF_NUMBER_COLS.start),
        ));
    }
    let number_width = PROF_NUMBER_COLS.len();
    let number = format!("{:>number_width$}", s.number);
    if number.len() > number_width {
        return Err(field_error("number", "must lie in -9..99"));
    }
    if s.points.is_empty() {
        return Err(field_error("points", "no points"));
    }
    // the first line ends at its first (0, 0) point; that count applies to
    // all lines
    let head = &s.points[..s.points.len().min(PROF_POINTS_PER_LINE)];
    let points_per_line = head
        .iter()
        .position(|p| p.x_pct == 0.0 && p.y_pct == 0.0)
        .unwrap_or(PROF_POINTS_PER_LINE);
    if points_per_line == 0 {
        return Err(field_error(
            "points[0]",
            "the first point must not be (0, 0)",
        ));
    }
    let mut lines = vec![card];
    for (k, chunk) in s.points.chunks(points_per_line).enumerate() {
        let mut line = label.clone();
        line.resize(PROF_NUMBER_COLS.start, b' ');
        if k == 0 {
            line.extend_from_slice(number.as_bytes());
        } else {
            line.extend_from_slice(format!("{:>number_width$}", (k + 1) % 100).as_bytes());
        }
        debug_assert_eq!(line.len(), PROF_FIRST_COL);
        for (j, point) in chunk.iter().enumerate() {
            let index = k * points_per_line + j;
            let field = |name: &str, value: f64, width: usize, decimals: usize| {
                fixed_field(value, width, decimals).ok_or_else(|| {
                    field_error(
                        format!("points[{index}].{name}"),
                        format!(
                            "{value} cannot be written exactly into {width} columns with {decimals} implied decimals"
                        ),
                    )
                })
            };
            if given {
                let x = if index == 0 {
                    if point.x_pct != PROF_FMT3_X_FIRST_PCT {
                        return Err(field_error(
                            "points[0].x_pct",
                            "must be 100 with normal_angles = \"given\"",
                        ));
                    }
                    PROF_FMT3_TAG[..PROF3_FIELD_WIDTH].to_vec()
                } else {
                    field("x_pct", point.x_pct, PROF3_FIELD_WIDTH, PROF3_XY_DECIMALS)?
                };
                let y = field("y_pct", point.y_pct, PROF3_FIELD_WIDTH, PROF3_XY_DECIMALS)?;
                let Some(angle) = point.normal_angle_rad else {
                    return Err(field_error(
                        format!("points[{index}].normal_angle_rad"),
                        "required with normal_angles = \"given\"",
                    ));
                };
                let angle = field(
                    "normal_angle_rad",
                    angle,
                    PROF3_FIELD_WIDTH,
                    PROF3_ANGLE_DECIMALS,
                )?;
                line.extend(x);
                line.extend(y);
                line.extend(angle);
            } else {
                if point.normal_angle_rad.is_some() {
                    return Err(field_error(
                        format!("points[{index}].normal_angle_rad"),
                        "only allowed with normal_angles = \"given\"",
                    ));
                }
                line.extend(field(
                    "x_pct",
                    point.x_pct,
                    PROF2_FIELD_WIDTH,
                    PROF2_DECIMALS,
                )?);
                line.extend(field(
                    "y_pct",
                    point.y_pct,
                    PROF2_FIELD_WIDTH,
                    PROF2_DECIMALS,
                )?);
            }
        }
        if k == 0 && given && line[PROF_FMT3_TAG_COLS] != *PROF_FMT3_TAG {
            return Err(field_error(
                "points[0].y_pct",
                "with normal_angles = \"given\" the first y must fit into 5 columns",
            ));
        }
        let len = line.iter().rposition(|&c| c != b' ').map_or(0, |i| i + 1);
        line.truncate(len);
        lines.push(line);
    }
    Ok(lines)
}

/// Comment line of a `comment` entry.
fn comment_line(text: &str) -> String {
    if text.trim().is_empty() || text.starts_with('C') {
        text.to_string()
    } else {
        format!("C {text}")
    }
}

/// Read a card in isolation (in `state`): the typed content, or why it
/// does not read back as one typed card.
fn read_back(lines: &[Vec<u8>], state: &mut ParseState, codec: Codec) -> Result<Step, String> {
    if lines.is_empty() || is_skipped(&lines[0]) {
        return Err("the card text starts with a blank or comment line".into());
    }
    let read = read_card(lines, 0, state, codec);
    if read.consumed != lines.len() {
        return Err(format!(
            "the card reads {} of its {} lines",
            read.consumed,
            lines.len()
        ));
    }
    read.step.map(|step| step.content())
}

/// First differing field of two JSON values ("" = the whole value).
fn first_difference(
    a: &serde_json::Value,
    b: &serde_json::Value,
    path: &str,
) -> Option<(String, String, String)> {
    use serde_json::Value;
    match (a, b) {
        (Value::Object(x), Value::Object(y)) => {
            for key in x.keys().chain(y.keys()) {
                let (p, q) = (
                    x.get(key).unwrap_or(&Value::Null),
                    y.get(key).unwrap_or(&Value::Null),
                );
                let sub = if path.is_empty() {
                    key.clone()
                } else {
                    format!("{path}.{key}")
                };
                if let Some(found) = first_difference(p, q, &sub) {
                    return Some(found);
                }
            }
            None
        }
        (Value::Array(x), Value::Array(y)) if x.len() == y.len() => x
            .iter()
            .zip(y)
            .enumerate()
            .find_map(|(i, (p, q))| first_difference(p, q, &format!("{path}[{i}]"))),
        _ if a == b => None,
        _ => Some((path.to_string(), a.to_string(), b.to_string())),
    }
}

/// Write the deck of a document: lines without line ends.
pub(super) fn write_lines(doc: &InputDocument) -> Result<Vec<Vec<u8>>, Vec<InputError>> {
    let codec = Codec(doc.encoding);
    let mut state = ParseState::new();
    let mut out: Vec<Vec<u8>> = Vec::new();
    let mut errors = Vec::new();
    let encode_line = |path: String, text: &str, errors: &mut Vec<InputError>| {
        if text.contains(['\n', '\r']) {
            errors.push(InputError::new(path, "line break inside a line"));
            return None;
        }
        match codec.encode(text) {
            Ok(bytes) => Some(bytes),
            Err(c) => {
                errors.push(InputError::new(
                    path,
                    format!("character '{c}' cannot be written in the deck encoding"),
                ));
                None
            }
        }
    };
    for (i, step) in doc.steps.iter().enumerate() {
        let path = format!("steps[{i}]");
        for (j, comment) in step.comment().iter().enumerate() {
            if let Some(line) = encode_line(
                format!("{path}.comment[{j}]"),
                &comment_line(comment),
                &mut errors,
            ) {
                out.push(line);
            }
        }
        if let Step::Raw(raw) = step {
            let lines: Vec<Vec<u8>> = raw
                .lines
                .iter()
                .enumerate()
                .filter_map(|(j, l)| encode_line(format!("{path}.lines[{j}]"), l, &mut errors))
                .collect();
            parse_lines(&lines, &mut state, codec);
            out.extend(lines);
            continue;
        }
        let content = step.content();
        let hint = step.dat_lines().and_then(|hint| {
            let lines: Option<Vec<Vec<u8>>> = hint.iter().map(|l| codec.encode(l).ok()).collect();
            let lines = lines?;
            let mut hint_state = state.clone();
            (read_back(&lines, &mut hint_state, codec).ok()? == content)
                .then_some((lines, hint_state))
        });
        if let Some((lines, hint_state)) = hint {
            state = hint_state;
            out.extend(lines);
            continue;
        }
        let lines = match card_lines(step, codec) {
            Ok(lines) => lines,
            Err(e) => {
                let field = if e.field.is_empty() {
                    path.clone()
                } else {
                    format!("{path}.{}", e.field)
                };
                errors.push(InputError::new(field, e.message));
                continue;
            }
        };
        match read_back(&lines, &mut state, codec) {
            Ok(read) if read == content => out.extend(lines),
            Ok(read) => {
                let written = serde_json::to_value(&content).unwrap_or_default();
                let back = serde_json::to_value(&read).unwrap_or_default();
                let (field, a, b) = first_difference(&written, &back, "")
                    .unwrap_or_else(|| (String::new(), String::new(), String::new()));
                let field = if field.is_empty() {
                    path.clone()
                } else {
                    format!("{path}.{field}")
                };
                errors.push(InputError::new(
                    field,
                    format!("cannot be written to the card exactly (value {a} reads back as {b})"),
                ));
            }
            Err(why) => errors.push(InputError::new(
                path,
                format!("cannot be written as a card: {why}"),
            )),
        }
    }
    for (j, line) in doc.trailing_lines.iter().enumerate() {
        if let Some(line) = encode_line(format!("trailing_lines[{j}]"), line, &mut errors) {
            out.push(line);
        }
    }
    if errors.is_empty() {
        Ok(out)
    } else {
        Err(errors)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fixed_fields_read_back_exactly() {
        assert_eq!(fixed_field(100.0, 9, 6).unwrap(), b"     100.");
        assert_eq!(fixed_field(-0.006, 9, 6).unwrap(), b"   -0.006");
        // implied decimals when the decimal point does not fit
        assert_eq!(fixed_field(-1.7703, 6, 4).unwrap(), b"-17703");
        assert_eq!(fixed_field(0.1, 6, 3).unwrap(), b"   0.1");
        assert!(fixed_field(1.0 / 3.0, 6, 3).is_none());
    }

    #[test]
    fn long_sets_continue_with_f() {
        let mut card = CardText::new("LIVT");
        card.pad_to(DATA_COL).unwrap();
        let long: Vec<String> = (0..40).map(|i| format!("{}.125", i)).collect();
        card.sets(&[long.clone(), vec!["7".into()]]).unwrap();
        let lines = card.finish();
        assert!(lines.len() > 1);
        assert!(lines.iter().all(|l| l.len() <= CARD_COLUMNS));
        assert!(lines[..lines.len() - 1].iter().all(|l| l.ends_with(b" F")));
        let mut data = lines.join(&b'\n');
        data.push(b'\n');
        let mut reader = crate::input::dlff::DlffReader::from_bytes(data);
        reader.next_card();
        let mut words = vec![0.0; 300];
        let count = reader.read_set(DATA_COL, &mut words, 300);
        let expected: Vec<f64> = long.iter().map(|w| w.parse().unwrap()).collect();
        assert_eq!(&words[..count], &expected[..]);
        assert_eq!(reader.read_set(1, &mut words, 300), 1);
        assert_eq!(words[0], 7.0);
    }
}
