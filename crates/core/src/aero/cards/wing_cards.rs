//! Wing cards: UMR/UMRA (planform), ALS/ALA (alpha distributions), MLTH
//! (Multhopp), ABW (alpha deviations), BALL (ballast) and ENDE.

use super::listing::input_echo;
use super::results::{Distribution, DistributionSummary};
use super::{
    first_data_column, Session, MAX_DISTRIBUTIONS, MAX_POLYGON_POINTS, ORIGINAL_MAX_DISTRIBUTIONS,
};
use crate::aero::cores::MAX_TABLE_POINTS;
use crate::aero::wing_loads::{self, Polyline};
use crate::consts::{DEG_TO_RAD, MULTHOPP_M, MULTHOPP_THETA_DIVISOR, PI, RAD_TO_DEG};
use crate::input::dlff::{DiagKind, Severity, CARD_COLUMNS};
use crate::section::station_input::Planform;
use std::io::{self, Write};

/// Start column of the ENDE option scanner [column] (the scanner starts
/// behind it, i.e. the option is recognised from column 7 on). Card format
/// of the original program; a different value
/// would misread the options of existing decks.
pub(crate) const ENDE_OPTION_COL: usize = 6;
/// Start column of the MLTH sweep-angle set [column]: card format of the
/// original (DEFECTS F10); a different value would misread existing decks.
pub(crate) const MLTH_SWEEP_COL: usize = 21;
/// Word capacity of each BALL set (ballast m'(y) and x_B(y)) [-]: read
/// limit of the card reader (60 (y, value) pairs, as for the LADA sets; not a
/// limit of the original). Further words are not read; raising it only allows
/// longer ballast tables.
pub(crate) const BALL_SET_WORDS: usize = 120;
/// Word capacity of ABW set 1 / set 2 in the original [-]; more words
/// overwrite the following data there (not reproduced, only reported).
/// Only controls when the overflow diagnostic is issued.
const ABW_SET_CAPACITY: [i64; 2] = [20, 21];

impl<W: Write> Session<W> {
    /// ENDE: option `*P`/`*PN` from column 6 (default 1). With 1: rewind the
    /// input file, header `1 DATA OF THIS RUN`, then each line `READ
    /// '(A80)'`, printed up to its last non-blank column (at least 1) -- up
    /// to and including the first line with `ENDE` in columns 1-4. Then end
    /// of program.
    ///
    /// The scanner starts behind column 6: `ENDE *PN` with `*` in column 6
    /// has no effect (checked with the original program), only from column 7 on.
    /// Kept that way (same rule as STRT/RUMP), with a warning.
    ///
    /// Option `*H` (`*HN` off; `B`/`A` behind it select absolute values / all
    /// load cases) makes the original write Q/MB/MD plots to a separate plot
    /// file for an external viewer; nothing goes to the listing. Not
    /// reproduced: the values are in the listing and the JSON output; a
    /// warning says so.
    pub(super) fn handle_ende(&mut self) -> io::Result<()> {
        let line = self.reader.line[..CARD_COLUMNS].to_vec();
        let line = line.as_slice();
        if let Some((value, _)) = crate::section::cards::scan_option_at(line, ENDE_OPTION_COL, b'P')
        {
            self.echo_input = value;
        } else if line[ENDE_OPTION_COL - 1] == b'*' && line[ENDE_OPTION_COL] == b'P' {
            let message = "ENDE: Option in Spalte 6 wird nicht erkannt (Scanner ab Spalte 7) -- Eingabe-Echo bleibt"
                .to_string();
            self.diag(Severity::Warning, DiagKind::Message, message);
        }
        if let Some((true, _)) = crate::section::cards::scan_option_at(line, ENDE_OPTION_COL, b'H')
        {
            let message = "ENDE *H: Diagramm-Datei PLOTPP.D (Q/MB/MD ueber der Spannweite fuer ein externes Anzeigeprogramm) wird nicht erzeugt -- Werte stehen im Listing bzw. JSON"
                .to_string();
            self.diag(Severity::Warning, DiagKind::Message, message);
        }
        if self.echo_input {
            let echo = input_echo(&mut self.reader.rewound());
            self.out.write_all(&echo)?;
        }
        Ok(())
    }

    /// UMR -- chord polygon (set 1) + leading edge (2) + cm (3). Sets the
    /// planform (incl. tip ellipse), b/2 (last y value), S and Lambda. [R]
    ///
    /// Behaviour of the original:
    ///  * UMR first "clears": strength fields, ballast weight, load-case
    ///    counter, LFS set-2 list -- and then falls into the UMRA part.
    ///    UMRA = the same code WITHOUT clearing (manual: "only the clearing
    ///    is omitted, the load-case and layer numbers continue").
    ///  * common part: title = columns 5-20, counter := -counter (the next
    ///    LADA generates stations + neutral-point case), page header. If
    ///    column 21 is BLANK the handler ends here: no geometry, the
    ///    continuation lines then pass the dispatcher as `WRONG LINE`
    ///    (e.g. `UMRA` + a title ending in a digit in column 20: the data
    ///    then start in column 20).
    ///  * otherwise 3 DLFF sets (column 21, continued, continued),
    ///    distributions reset: only distribution 1, no ALA, b/2 and area
    ///    recomputed.
    ///  Not reproduced: clearing the ballast weight (Rust computes the
    ///  ballast weight per case from the BALL polygons) and the strength
    ///  fields.
    pub(super) fn handle_umr(&mut self, umra: bool) -> io::Result<()> {
        if !umra {
            self.load_case_counter = 0;
            // clear the envelope and the cross-section tables (SCHI counter,
            // SCHA lists, LIVT counter)
            self.section_loads.reset();
            self.section_reader.umr_reset();
            self.fuselage.reset(); // F13: the original clears the fuselage mode only in STRT
            self.station_store.reset(); // K13
            self.design_load_cases.clear();
        }
        self.wing_title = self.reader.line[4..20].to_vec();
        self.load_case_counter = -self.load_case_counter;
        let card = if umra { "UMRA" } else { "UMR" };
        let data_index = first_data_column(card) - 1;
        if self.reader.line[data_index] == b' ' {
            let message = format!(
                "{card}: Spalte 21 leer -> nur Titel/Zaehler, keine Geometrie gelesen; Folgezeilen werden WRONG LINE"
            );
            self.diag(Severity::Warning, DiagKind::Message, message);
            if shifted_planform_data(&self.reader.line, data_index) {
                let message = format!(
                    "{card}: Spalte 21 leer, Zahl in Spalte 20 -- Spaltenverschiebung? Karte gilt als reine Titelkarte (keine Geometrie)"
                );
                self.diag(Severity::Warning, DiagKind::Message, message);
            }
            self.title_only_planform_card = Some((card, self.reader.line_number));
            return Ok(());
        }
        self.title_only_planform_card = None;
        // reset the distributions
        self.distribution_count = 1;
        self.state.lstb_cases.clear();
        self.distribution_symmetry = [1; MAX_DISTRIBUTIONS];
        self.polygon_point_count = [0; MAX_DISTRIBUTIONS];
        self.state.flap_coefficient = [0.0; MAX_DISTRIBUTIONS];
        self.state.alpha_card_words = Default::default();
        let mut words = [0.0f64; 2 * MAX_TABLE_POINTS];
        // set 1: (y, c) pairs from column 21, odd trailing word = ellipse length
        let word_count = self.reader.read_set(21, &mut words, 2 * MAX_TABLE_POINTS);
        let set1 = words[..word_count].to_vec();
        // set 2: leading edge x_LE(y), odd trailing word = leading-edge
        // offset at the end of the ellipse
        let word_count = self.reader.read_set(1, &mut words, 2 * MAX_TABLE_POINTS);
        let plan = Planform::from_umr(&set1, &words[..word_count]);
        // half span = last y value of set 1
        self.wing.half_span_m = plan.half_span_m;
        // wing area S = 2*INT c(y) dy over the pairs, minus the tip ellipse
        // 2*(1 - pi/4)*c_tip*L_ell (factor confirmed by an reference listing of a regression deck).
        // Aspect ratio LAMBDA = B^2/S.
        let pairs = &plan.chord_pairs;
        let half_area: f64 = (2..pairs.len())
            .step_by(2)
            .map(|i| 0.5 * (pairs[i - 1] + pairs[i + 1]) * (pairs[i] - pairs[i - 2]))
            .sum();
        self.wing_area_m2 =
            2.0 * half_area - 2.0 * (1.0 - PI / 4.0) * plan.tip_chord_m * plan.ellipse_length_m;
        if self.wing_area_m2 > 0.0 {
            let span = 2.0 * plan.half_span_m;
            self.aspect_ratio = span * span / self.wing_area_m2;
        }
        self.wing.planform = plan;
        // set 3: profile pitching moment. Word = 1/2*Cm (the same "half"
        // convention as MLTH c = 1/2*dca/dalpha); Cm = 2*word. Verified:
        // -0.050 -> Cm = -0.10 (o47da).
        let word_count = self.reader.read_set(1, &mut words, 2 * MAX_TABLE_POINTS);
        self.state.profile_cm_words = words[..word_count].to_vec();
        self.has_planform = true;
        Ok(())
    }

    /// Prepare distribution k (0-based) as [`Distribution`] (evaluation only).
    fn make_distribution(&self, k: usize, alpha: &[f64; MULTHOPP_M]) -> Distribution {
        let gamma = self.gamma[k];
        let half_span = self.wing.half_span_m;
        let mut y = [0.0f64; MULTHOPP_M];
        let mut chord = [0.0f64; MULTHOPP_M];
        let mut local_cl = [0.0f64; MULTHOPP_M];
        let mut induced_alpha = [0.0f64; MULTHOPP_M];
        for i in 0..MULTHOPP_M {
            let theta = ((i + 1) as f64) * PI / MULTHOPP_THETA_DIVISOR;
            y[i] = half_span * theta.cos();
            chord[i] = self.wing.chord_at(y[i].abs());
            local_cl[i] = if chord[i] != 0.0 {
                4.0 * half_span * gamma[i] / chord[i]
            } else {
                0.0
            };
            // ALFAIN = alpha - alpha_eff, alpha_eff = gamma/kappa (as in the
            // listing, also for SPRUK distributions: nominal alpha);
            // kappa with sweep correction as in the Multhopp matrix (the
            // original prints this with the unswept c; DEFECTS F10)
            let kappa = self.wing.kappa_at(y[i]);
            induced_alpha[i] = if kappa != 0.0 {
                alpha[i] - gamma[i] / kappa
            } else {
                0.0
            };
        }
        Distribution {
            number: k + 1,
            symmetry: if self.distribution_symmetry[k] < 0 {
                -1
            } else {
                1
            },
            lift_coefficient: self.distribution_lift_coefficient(&gamma[..16]),
            y_m: y,
            chord_m: chord,
            alpha_rad: *alpha,
            gamma,
            induced_alpha_rad: induced_alpha,
            local_lift_coefficient: local_cl,
        }
    }

    /// CADIST -- lift coefficient of a distribution: CA = pi*LAMBDA*a1/2 with
    /// a1 = first Fourier sine coefficient of the symmetric gamma
    /// (`gamma_half` = stations 1..16, mirrored). Verified against the
    /// VERTEILUNG blocks of reference listings to print rounding.
    pub fn distribution_lift_coefficient(&self, gamma_half: &[f64]) -> f64 {
        let mut gamma = [0.0f64; MULTHOPP_M];
        for n in 1..=16 {
            gamma[n - 1] = gamma_half[n - 1];
        }
        for n in 17..=31 {
            gamma[n - 1] = gamma_half[32 - n - 1];
        }
        let mut a1 = 0.0f64;
        for k in 1..=31usize {
            a1 = a1 + gamma[k - 1] * (PI * (k as f64) / MULTHOPP_THETA_DIVISOR).sin();
        }
        a1 = a1 * 2.0 / MULTHOPP_THETA_DIVISOR; // M + 1 Multhopp intervals
        PI * self.aspect_ratio * a1 / 2.0
    }

    /// ALS/ALA -- alpha distribution (corner points y_k, alpha_k in degrees)
    /// from column 5, optional extra word -dcmN/dalpha (with an odd word
    /// count). `symmetry`: +1 = symmetric (ALS), -1 = antisymmetric (ALA).
    pub(super) fn handle_als_ala(&mut self, symmetry: i32) {
        // Original ALS handler: after an ALA card -> WRONG LINE, the card is
        // not read (manual: no ALS after ALA).
        if symmetry > 0
            && self.distribution_symmetry[..self.distribution_count]
                .iter()
                .any(|&t| t < 0)
        {
            let hint = self
                .title_only_planform_card
                .map(|(card, line)| {
                    format!(
                        "; letzte {card} ohne Geometrie (Zeile {line}) -- Verteilungen nicht zurueckgesetzt"
                    )
                })
                .unwrap_or_default();
            self.wrong_line(&format!("ALS nach ALA abgewiesen{hint}"));
            return;
        }
        let mut words = [0.0f64; 2 * MAX_POLYGON_POINTS + 2];
        let word_count = self
            .reader
            .read_set(5, &mut words, 2 * MAX_POLYGON_POINTS + 2);
        let point_count = word_count / 2; // if odd: last word = extra word
        if self.distribution_count >= MAX_DISTRIBUTIONS {
            self.diag(
                Severity::Error,
                DiagKind::CardRejected,
                format!("more than {MAX_DISTRIBUTIONS} alpha distributions: card ignored"),
            );
            return;
        }
        // The first ALA card also creates the roll distribution (see below).
        let roll_distribution = usize::from(
            symmetry < 0
                && !self.distribution_symmetry[..self.distribution_count]
                    .iter()
                    .any(|&t| t < 0),
        );
        let distribution_number = self.distribution_count + 1 + roll_distribution;
        if distribution_number > ORIGINAL_MAX_DISTRIBUTIONS {
            // F3: the original stops at the 16th distribution of a planform
            // with `BEREICHSUEBERSCHREITUNG BEI ZEILE ALS` / WRONG LINE.
            self.diag(
                Severity::Warning,
                DiagKind::Message,
                format!(
                    "alpha distribution {distribution_number} > {ORIGINAL_MAX_DISTRIBUTIONS}: the original stops here (BEREICHSUEBERSCHREITUNG); the port continues"
                ),
            );
        }
        // Original ALA handler: before the FIRST ALA card the stationary roll
        // distribution is created as the 4-word set (0, 0, b2, 57.29578) ->
        // antisymmetric distribution m_s+1 with alpha = y/b2 rad; the ALA
        // cards follow as m_s+2... The numbers on the LAST card count it.
        if symmetry < 0
            && !self.distribution_symmetry[..self.distribution_count]
                .iter()
                .any(|&t| t < 0)
        {
            if self.distribution_count + 1 >= MAX_DISTRIBUTIONS {
                return;
            }
            let k = self.distribution_count;
            self.distribution_count += 1;
            self.distribution_symmetry[k] = -1;
            self.polygon_point_count[k] = 2;
            self.polygon_y_m[k][0] = 0.0;
            self.polygon_alpha_deg[k][0] = 0.0;
            self.polygon_y_m[k][1] = self.wing.half_span_m;
            self.polygon_alpha_deg[k][1] = RAD_TO_DEG; // 1 rad in degrees
            self.state.flap_coefficient[k] = 0.0;
            self.state.alpha_card_words[k] = vec![0.0, 0.0, self.wing.half_span_m, RAD_TO_DEG];
        }
        self.distribution_count += 1;
        let k = self.distribution_count - 1;
        self.distribution_symmetry[k] = symmetry;
        self.polygon_point_count[k] = point_count.min(MAX_POLYGON_POINTS);
        for i in 0..self.polygon_point_count[k] {
            self.polygon_y_m[k][i] = words[2 * i];
            self.polygon_alpha_deg[k][i] = words[2 * i + 1];
        }
        // extra word -dcm/dalpha (odd word count)
        self.state.flap_coefficient[k] = if word_count % 2 == 1 {
            words[word_count - 1]
        } else {
            0.0
        };
        self.state.alpha_card_words[k] = words[..word_count].to_vec();
    }

    /// MLTH -- start Multhopp.
    ///
    /// * Set 1 from column 6: word 1 = c = 1/2 dca/dalpha -> a0 = 2c
    ///   (default pi, a word != 0 replaces it); word 2 = profile neutral
    ///   point xi_NP (default 0.26, here `ModelParams::neutral_point_chord_fraction`). The card
    ///   takes precedence over the parameter.
    /// * Set 2 from column 21: sweep angle [deg] (0 without word) -> sweep
    ///   correction of the lift slope per station ([`crate::aero::cores::sweep_slope`]).
    ///
    /// Computes gamma for the base distribution (1) and every ALS/ALA
    /// distribution.
    pub(super) fn handle_mlth(&mut self) {
        let mut words = [0.0f64; 2];
        let word_count = self.reader.read_set(6, &mut words, 2); // from column 6, max 2 words
                                                                 // c = a0/2 := pi, a non-empty word != 0 replaces it
        let half_lift_slope = if word_count >= 1 && words[0] != 0.0 {
            words[0]
        } else {
            PI
        };
        self.wing.lift_slope_per_rad = 2.0 * half_lift_slope;
        // xi_NP := default resp. word 2 (also 0)
        self.wing.neutral_point_chord_frac = if word_count >= 2 {
            words[1]
        } else {
            self.params.model.neutral_point_chord_fraction
        };
        // DLFF from column 21; the original takes the angle only with EXACTLY
        // one word (otherwise silently 0) -- here the first word, further
        // words are reported.
        let mut sweep_words = [0.0f64; 4];
        let sweep_word_count = self.reader.read_set(MLTH_SWEEP_COL, &mut sweep_words, 4);
        self.wing.sweep_deg = if sweep_word_count >= 1 {
            sweep_words[0]
        } else {
            0.0
        };
        if sweep_word_count > 1 {
            self.diag(
                Severity::Warning,
                DiagKind::Message,
                format!(
                    "MLTH: {sweep_word_count} Worte ab Spalte 21, Pfeilwinkel = {} Grad (Original: nur bei genau einem Wort, sonst 0)",
                    sweep_words[0]
                ),
            );
        }
        // distribution 1 = base distribution (alpha = 1 rad everywhere).
        let mut alpha = [1.0f64; MULTHOPP_M];
        // ABW (only if set 1 has words): distribution 1 alpha -= alpha*LIPOL(set 1, y),
        // distribution 2 alpha -= LIPOL(set 2, y) [deg]; y = station, LIPOL
        // extrapolating.
        let abw = self.state.abw_word_counts[0] >= 1;
        if abw {
            for i in 1..=31usize {
                let y_abs = (self.wing.half_span_m
                    * ((i as f64) * PI / MULTHOPP_THETA_DIVISOR).cos())
                .abs();
                let alpha_before = alpha[i - 1];
                alpha[i - 1] = alpha_before - alpha_before * self.state.abw_sets[0].at(y_abs);
            }
        }
        // nominal alpha per distribution (before the SPRUK correction, as in
        // the listing `ALFAN`)
        let mut alphas = [[0.0f64; MULTHOPP_M]; MAX_DISTRIBUTIONS];
        alphas[0] = alpha;
        let base_gamma = self.wing.solve_lifting_line(&alpha);
        self.gamma[0] = base_gamma;
        // distributions 2..n from the ALS/ALA polygons (deg -> rad).
        for k in 1..self.distribution_count {
            for i in 1..=31usize {
                let theta = (i as f64) * PI / MULTHOPP_THETA_DIVISOR;
                let y = self.wing.half_span_m * theta.cos(); // signed
                let mut alpha_deg = interpolate_polygon(
                    &self.polygon_y_m[k],
                    &self.polygon_alpha_deg[k],
                    self.polygon_point_count[k],
                    y.abs(),
                );
                if abw && k == 1 {
                    alpha_deg = alpha_deg - self.state.abw_sets[1].at(y.abs());
                }
                if self.distribution_symmetry[k] < 0 && y < 0.0 {
                    alpha_deg = -alpha_deg; // antisymmetric
                }
                alpha[i - 1] = alpha_deg * DEG_TO_RAD;
            }
            alphas[k] = alpha;
            let antisymmetric = self.distribution_symmetry[k] < 0;
            // SPRUK: not for the first distribution of a group (base
            // distribution resp. roll distribution).
            let first_of_group = antisymmetric && self.distribution_symmetry[k - 1] > 0;
            if !first_of_group {
                let mut chord = [0.0f64; 16];
                let mut half_slope = [0.0f64; 16];
                for n in 1..=16usize {
                    let theta = (n as f64) * PI / MULTHOPP_THETA_DIVISOR;
                    chord[n - 1] = self
                        .wing
                        .chord_at(theta.cos().abs() * self.wing.half_span_m);
                    // kappa as in the matrix (with sweep; the original uses
                    // the unswept c here -- DEFECTS F10)
                    half_slope[n - 1] = self.wing.lift_slope_at(theta.cos().abs()) / 2.0;
                }
                let sign = if antisymmetric { -1.0 } else { 1.0 };
                let jump = wing_loads::alpha_jump_correction(
                    &self.state.alpha_card_words[k],
                    self.wing.half_span_m,
                    antisymmetric,
                    &chord,
                    &half_slope,
                    self.params.num.alpha_jump_eps,
                );
                for n in 1..=16usize {
                    alpha[n - 1] = alpha[n - 1] + jump.rhs_rad[n - 1];
                    if n < 16 {
                        alpha[32 - n - 1] = alpha[32 - n - 1] + sign * jump.rhs_rad[n - 1];
                    }
                }
                let mut gamma = self.wing.solve_lifting_line(&alpha);
                for n in 1..=16usize {
                    gamma[n - 1] = gamma[n - 1] + jump.gamma[n - 1];
                    if n < 16 {
                        gamma[32 - n - 1] = gamma[32 - n - 1] + sign * jump.gamma[n - 1];
                    }
                }
                self.gamma[k] = gamma;
            } else {
                self.gamma[k] = self.wing.solve_lifting_line(&alpha);
            }
        }
        let distributions = (0..self.distribution_count)
            .map(|k| self.make_distribution(k, &alphas[k]))
            .collect();
        self.distribution_log.push(distributions);
        let summary = (0..self.distribution_count)
            .map(|k| DistributionSummary {
                lift_coefficient: self.distribution_lift_coefficient(&self.gamma[k][..16]),
                gamma: self.gamma[k],
            })
            .collect();
        self.mlth_summaries.push(summary);
        self.has_multhopp = true;
    }

    /// BALL -- ballast distribution (y, kg/m) pairs. [R]
    pub(super) fn handle_ball(&mut self) {
        let mut words = [0.0f64; BALL_SET_WORDS];
        let word_count = self.reader.read_set(6, &mut words, BALL_SET_WORDS);
        self.state.ballast_kg_per_m = Polyline::from_pairs(&words[..word_count]);
        // set 2: ballast x (manual 3.2.8). Read only if the card continues
        // (original DLFF semantics).
        let mut x_word_count = 0;
        if !self.reader.at_card_end() {
            x_word_count = self.reader.read_set(1, &mut words, BALL_SET_WORDS);
        }
        self.state.ballast_x_m = Polyline::from_pairs(&words[..x_word_count]);
        self.state.ballast_x_word_count = x_word_count;
    }

    /// ABW -- alpha deviations: set 1 from column 6 (capacity 20 words),
    /// set 2 continued (21 words). Each set as (y, value) pairs. Effective
    /// only in MLTH (see [`handle_mlth`](Self::handle_mlth)).
    pub(super) fn handle_abw(&mut self) {
        let mut words = vec![0.0f64; crate::input::dlff::MAX_WORDS_PER_SET];
        for k in 0..2 {
            let col = if k == 0 { 6 } else { 0 };
            let word_count =
                self.reader
                    .read_set_signed(col, &mut words, crate::input::dlff::MAX_WORDS_PER_SET);
            let capacity = ABW_SET_CAPACITY[k];
            if word_count > capacity {
                let message = format!(
                    "ABW-Satz {}: {word_count} Worte > {capacity} -- Originalprogramm ueberschreibt den folgenden COMMON-Bereich (nicht nachgebildet)",
                    k + 1
                );
                self.diag(Severity::Warning, DiagKind::Message, message);
            }
            // original: word count + 1 <= 1 (also with a negative count after
            // a DLFF error) -> set inactive
            let used = if word_count > 0 {
                word_count as usize
            } else {
                0
            };
            self.state.abw_sets[k] = Polyline::from_pairs(&words[..used]);
            self.state.abw_word_counts[k] = used;
        }
    }
}

/// Piecewise-linear interpolation of an (x_k, y_k) polygon with
/// `point_count` points; constant beyond the end points.
pub fn interpolate_polygon(xk: &[f64], yk: &[f64], point_count: usize, x: f64) -> f64 {
    if point_count == 0 {
        return 0.0;
    }
    if x <= xk[0] {
        return yk[0];
    }
    if x >= xk[point_count - 1] {
        return yk[point_count - 1];
    }
    for i in 0..point_count - 1 {
        if x >= xk[i] && x <= xk[i + 1] {
            return yk[i] + (yk[i + 1] - yk[i]) * (x - xk[i]) / (xk[i + 1] - xk[i]);
        }
    }
    yk[point_count - 1]
}

/// Does a UMR/UMRA card with a blank data column look column-shifted: the
/// title field ends with a number directly before the data column
/// (`data_index`, 0-based) and data follows? (Seen in a
/// regression deck: a title ending in a digit in column 20.)
fn shifted_planform_data(line: &[u8], data_index: usize) -> bool {
    let number_byte = |b: u8| b.is_ascii_digit() || b == b'.';
    data_index > 0
        && line.get(data_index - 1).copied().is_some_and(number_byte)
        && line
            .get(data_index + 1..)
            .is_some_and(|rest| rest.iter().any(|b| !b.is_ascii_whitespace()))
}
