//! Load-case cards: LADA (load-case data, stations, neutral-point case),
//! LAST (load case), LSTB (longitudinal stability) and the load-case
//! calculation itself.

use super::listing::{summary_header, summary_row};
use super::results::{LastCardInput, LoadCaseRecord, LoadCaseResult};
use super::Session;
use crate::aero::cores::MAX_TABLE_POINTS;
use crate::aero::lstb;
use crate::aero::wing_loads::{
    self, Ballast, Flap, LoadPass, Polyline, ProfileCm, TailCorrectionInput, TailData, WingGeometry,
};
use crate::consts::{KMH_PER_MS, K_Q, MULTHOPP_M, MULTHOPP_THETA_DIVISOR, PERCENT_PER_UNIT, PI};
use crate::fmt::fortran_f;
use crate::input::dlff::{DiagKind, Severity};
use crate::section::station_input::{CutLoads, SectionLoads, StationCut};
use std::io::{self, Write};

/// LADA options (`*S`) from column 2 of the set-3 line [column] (the
/// scanner starts behind this column). Card format of the original
/// program; a different value would misread
/// existing decks.
pub(crate) const LADA_OPTION_COL: usize = 1;
/// Marker after a load-case row whose station carries a PKTL point load
/// (listing of the card-format extension; original decks never print it).
const POINT_LOAD_STATION_MARKER: &str = "  *PKTL";
/// Header of the point-load block after the load-case table (PKTL).
const POINT_LOAD_HEADER: &str =
    " PUNKTLASTEN (PKTL)\n   Y(M)     FZ(N)       X(M)     MY(M*N)     MX(M*N)\n";

/// Largest number of words of a PKTL card [-]: y, F_z, x, M_y, M_x (card
/// format of the extension, docs/CARDS.md); further words are an error.
pub(crate) const PKTL_MAX_WORDS: usize = 5;
/// Smallest number of words of a PKTL card [-]: y and F_z.
pub(crate) const PKTL_MIN_WORDS: usize = 2;

/// Number of words of LADA set 3 [-] (DXSP DLH CMNL TLTW FLTW DXNR, Delta
/// alpha_H, spare): card format of the manual (p. 8) and the original;
/// further words are not read.
pub(crate) const LADA_SET3_WORDS: usize = 8;

impl<W: Write> Session<W> {
    /// LADA -- G_ges, G_ntr + stations (y_i, dy_i), set 2 centre-of-gravity
    /// line, set 3 (DXSP DLH CMNL TLTW FLTW DXNR). [R]
    ///
    /// Rules of the original:
    ///  * Set 1 to G_ges/G_ntr -- always.
    ///  * Load-case counter > 0 (a load case has already been computed):
    ///    NO stations, the centre-of-gravity set is read and discarded, set
    ///    3 is taken over, no neutral-point case. This also holds for a
    ///    short card `LADA 1148 950` (only 2 words): there is NO default
    ///    for y_0 -- the card only changes G_ges/G_ntr (and the DLFF sets
    ///    2/3 are empty because the card has ended).
    ///  * Counter <= 0 and < 4 words: error "WRONG SPECIFICATION OF
    ///    SECTIONS" / "LADA-LINE,", error flag set, rest of the card ignored.
    pub(super) fn handle_lada(&mut self) -> io::Result<()> {
        let mut words = [0.0f64; 2 * MAX_TABLE_POINTS];
        // DLFF into the shared buffer; G_ges/G_ntr = X1/X2 always
        let word_count = self.read_set_into_buffer(super::first_data_column("LADA"));
        words.copy_from_slice(&self.state.dlff_buffer[..2 * MAX_TABLE_POINTS]);
        let word_count = word_count.max(0) as usize;
        self.total_mass_kg = words[0];
        self.non_lifting_mass_kg = words[1];
        if self.load_case_counter > 0 {
            // read and discard set 2, take over set 3
            self.read_set_into_buffer(0);
            self.read_lada_set3(false);
            return Ok(());
        }
        if word_count < 4 {
            self.out
                .write_all(b" WRONG SPECIFICATION OF SECTIONS LADA-LINE,\n")?;
            let message = "WRONG SPECIFICATION OF SECTIONS / LADA-LINE, (< 4 Worte)".to_string();
            self.diag(Severity::Error, DiagKind::Message, message);
            self.card_error("LADA");
            return Ok(());
        }
        // 1-based access word(i) as in Fortran
        let word = |w: &[f64; 2 * MAX_TABLE_POINTS], i: isize| -> f64 { w[(i - 1) as usize] };
        // station generation from (y_i, dy_i) pairs from word 3 on.
        let eps = self.params.num.station_eps_m;
        let pair_count: isize = (word_count as isize - 2) / 2; // Fortran: truncation
        self.station_count = 0;
        self.stations_dropped = 0;
        self.add_station(word(&words, 3)); // insert y_0
        for i in 1..=(pair_count - 1) {
            let mut y = word(&words, 2 + 2 * i - 1) + word(&words, 2 + 2 * i); // y_i + dy_i
            let y_next = word(&words, 2 + 2 * i + 1); // y_{i+1}
            while y < y_next - eps {
                self.add_station(y);
                y = y + word(&words, 2 + 2 * i);
            }
            self.add_station(y_next);
        }
        // last pair: from y_last in dy_last steps up to the tip b/2
        let mut y = word(&words, 2 + 2 * pair_count - 1) + word(&words, 2 + 2 * pair_count);
        while y <= self.wing.half_span_m + eps {
            self.add_station(y);
            y = y + word(&words, 2 + 2 * pair_count);
        }
        // record 2 of the LADA block: centre-of-gravity line (y, x_cg).
        // Read at every LADA with counter <= 0 (as in the original).
        let word_count = self.read_set_into_buffer(0);
        words.copy_from_slice(&self.state.dlff_buffer[..2 * MAX_TABLE_POINTS]);
        let word_count = word_count.max(0) as usize;
        // word count + 1 < 5 -> "FEHLER BEI DER SCHUBMITTELPUNKT-
        // VERTEILUNG", WRONG LINE, no neutral-point case.
        if word_count < 4 {
            let message =
                "FEHLER BEI DER SCHUBMITTELPUNKTVERTEILUNG (LADA-Satz 2 < 4 Worte)".to_string();
            self.diag(Severity::Error, DiagKind::Message, message);
            self.wrong_line("LADA abgebrochen");
            return Ok(());
        }
        self.state.cg_line_raw = Polyline::from_pairs(&words[..word_count]);
        self.read_lada_set3(true);
        // neutral-point load case (n = 1): M_total = G_ges, dead-weight
        // factor G_ntr/G_ges -> Q(0) = N*G_ntr*g/2. Reproduces the first
        // table of the .L listing.
        self.case_title = b"NEUTRALPUNKT".to_vec();
        self.run_load_case(None)
    }

    /// Read LADA set 3: 8 values, previously 0; word 7 defaults to -20 =
    /// "not given" (LSTB). An empty line after 'F' = empty set.
    fn read_lada_set3(&mut self, zero_if_empty: bool) {
        let mut words = [0.0f64; LADA_SET3_WORDS];
        // X1..X7 := 0, then DLFF (continued) into the shared buffer
        for x in &mut self.state.dlff_buffer[..7] {
            *x = 0.0;
        }
        let word_count = self.read_set_into_buffer(0).unsigned_abs() as usize;
        words.copy_from_slice(&self.state.dlff_buffer[..LADA_SET3_WORDS]);
        if word_count == 0 && !zero_if_empty {
            return; // empty set with counter > 0 -> unchanged
        }
        // option `*S`/`*SN` in the set-3 line from column 2; without option
        // the switch keeps its state. Not reached for an empty set 3 after
        // load cases, hence also not after a DLFF error at the start of the set
        if let Some(on) =
            crate::section::cards::scan_option_at(&self.reader.line, LADA_OPTION_COL, b'S')
                .map(|x| x.0)
        {
            self.state.summary_header_pending = on && !self.state.summary_mode;
            self.state.summary_mode = on;
        }
        self.state.tail_data = TailData {
            cg_shift_m: words[0],
            tail_arm_m: words[1],
            tail_cm0: words[2],
            tail_chord_m: words[3],
            tail_area_m2: words[4],
            fuselage_np_shift_m: words[5],
        };
        // Delta alpha_H := -20 ("not given"), or word 7
        self.state.lstb_data.dalpha_h_deg = if word_count >= 7 {
            words[6]
        } else {
            lstb::DALPHA_H_UNSET_DEG
        };
    }

    /// PKTL -- point load of the next LAST card (extension of the card
    /// format; the original program has no point loads). One DLFF set from
    /// column 6: y [m], F_z [N], optional x [m] (absent: on the reference
    /// axis), M_y [N m] (sign of MD), M_x [N m] (sign of MB). Several PKTL
    /// cards add up; the next LAST card takes them all, UMR/UMRA/LADA/LFS/
    /// ENDE discard pending ones (warning).
    pub(super) fn handle_pktl(&mut self) {
        let mut words = [0.0f64; PKTL_MAX_WORDS + 1];
        let count = self.reader.read_set_signed(
            super::first_data_column("PKTL"),
            &mut words,
            PKTL_MAX_WORDS + 1,
        );
        let reject = |session: &mut Self, why: String| {
            let message = format!("PKTL verworfen: {why}: {}", session.reader.line_text());
            session.diag(Severity::Error, DiagKind::CardRejected, message);
        };
        if count < 0 {
            return reject(self, "ungueltiges Zeichen in den Daten".into());
        }
        let count = count as usize;
        if !(PKTL_MIN_WORDS..=PKTL_MAX_WORDS).contains(&count) {
            return reject(
                self,
                format!("{count} Worte (erwartet {PKTL_MIN_WORDS} bis {PKTL_MAX_WORDS}: y F_z [x [M_y [M_x]]])"),
            );
        }
        if !self.has_planform {
            return reject(self, "kein Grundriss (UMR) davor".into());
        }
        let y = words[0];
        let eps = self.params.num.station_eps_m;
        if !(y >= -eps && y <= self.wing.half_span_m + eps) {
            return reject(
                self,
                format!(
                    "y = {y} m ausserhalb der Halbspannweite 0 .. {} m",
                    self.wing.half_span_m
                ),
            );
        }
        let word = |i: usize| (count > i).then_some(words[i]);
        self.state.pending_point_loads.push(wing_loads::PointLoad {
            y_m: y.clamp(0.0, self.wing.half_span_m),
            force_n: words[1],
            x_m: word(2),
            torsion_moment_n_m: word(3).unwrap_or(0.0),
            bending_moment_n_m: word(4).unwrap_or(0.0),
            line: self.card_line,
        });
    }

    /// Discard PKTL loads that no LAST card took (before `kind`).
    pub(super) fn discard_pending_point_loads(&mut self, kind: super::CardKind) {
        let count = self.state.pending_point_loads.len();
        if count > 0 {
            self.state.pending_point_loads.clear();
            let message = format!(
                "{count} PKTL-Punktlast(en) ohne folgende LAST-Karte verworfen (vor {kind:?})"
            );
            self.diag(Severity::Warning, DiagKind::Message, message);
        }
    }

    /// LAST -- load case. Text columns 5-30, from column 31: n, v, alpha
    /// numbers, ballast marker. Superposes the listed alpha distributions:
    /// gamma_case = gamma_1 + SUM gamma_{n_ai}.
    pub(super) fn handle_last(&mut self) -> io::Result<()> {
        self.case_title = self.reader.line[4..30].to_vec();
        // title buffer = columns 1-30 + 5 blanks
        self.state.title_buffer[..30].copy_from_slice(&self.reader.line[..30]);
        self.state.title_buffer[30..].copy_from_slice(b"     ");
        self.read_last_values()
    }

    /// LAST values (original semantics), from the shared DLFF buffer (shared by
    /// LADA/LAST/LFS/LAKO):
    ///  * set 1 from column 31: n = X1, V = X2 -- ALWAYS, even if the set
    ///    has fewer words (then values left over, e.g. with data only from
    ///    column 32: the original DLFF yields 0 words).
    ///  * ballast marker = 0; N == 3: marker = IFIX(X3); N > 3:
    ///    distributions IFIX(X3..X(N-1)), marker = IFIX(X(N)).
    ///    IFIX = truncation.
    ///  * set 2 (continued): word count != 0 -> tail correction.
    ///  * the load case is always computed.
    fn read_last_values(&mut self) -> io::Result<()> {
        let word_count = self.read_set_into_buffer(31);
        if word_count < 1 {
            let message = format!(
                "LAST: Satz 1 ab Spalte 31 hat {word_count} Worte -- Originalprogramm rechnet mit stehengebliebenen Werten n={} V={}",
                self.state.dlff_buffer[0], self.state.dlff_buffer[1]
            );
            self.diag(Severity::Warning, DiagKind::Message, message);
        }
        let words = &self.state.dlff_buffer;
        let mut ballast_marker: i64 = 0;
        let mut distribution_numbers = Vec::new();
        if word_count == 3 {
            ballast_marker = words[2].trunc() as i64;
        } else if word_count > 3 {
            for i in 3..word_count as usize {
                distribution_numbers.push(words[i - 1].trunc() as i64);
            }
            ballast_marker = words[word_count as usize - 1].trunc() as i64;
        }
        let (card_load_factor, speed_kmh) = (words[0], words[1]);
        let set2_word_count = self.read_set_into_buffer(0);
        let input = LastCardInput {
            card_load_factor,
            speed_kmh,
            distribution_numbers,
            ballast_marker,
            tail_correction: set2_word_count != 0,
            point_loads: std::mem::take(&mut self.state.pending_point_loads),
        };
        self.run_load_case(Some(input))
    }

    /// Load case as in the original: scaling, lift table, kernel [`wing_loads::strip`],
    /// tail correction [`wing_loads::tail_correction`] + second pass.
    /// `None` = neutral-point case (N = 1, CA = 1, ballast marker < 0 ->
    /// cm = -0.1).
    pub(super) fn run_load_case(&mut self, input: Option<LastCardInput>) -> io::Result<()> {
        // counter <= 0 (after UMR/UMRA) -> negate (neutral-point case), then
        // +1. E.g. 11 cases, UMRA -> -11 -> neutral-point case no. 12.
        if self.load_case_counter <= 0 {
            self.load_case_counter = -self.load_case_counter;
        }
        self.load_case_counter += 1;
        if !self.has_multhopp || self.station_count == 0 {
            let message =
                "Lastfall uebersprungen: keine MLTH-Karte bzw. keine Stationen".to_string();
            self.diag(Severity::Warning, DiagKind::Message, message);
            return Ok(());
        }
        let result = self.compute_load_case(input.as_ref());
        // store for LSTB (card N = 1, not the neutral-point case)
        if input.is_some() && (result.card_load_factor - 1.0).abs() <= lstb::LOAD_FACTOR_ONE_TOL {
            if self.state.lstb_cases.len() < lstb::MAX_CASES {
                self.state.lstb_cases.push(lstb::LstbCase {
                    load_case: self.load_case_counter.max(0) as usize,
                    line: self.card_line,
                    ca_wing: result.lift_coefficient_wing,
                    ca_total: result.lift_coefficient_total,
                    alpha_flap_rad: result.flap_alpha_rad,
                    dalpha_h_deg: self.state.lstb_data.dalpha_h_deg,
                    cg_pct_ref_chord: result.cg_pct_ref_chord,
                });
            } else {
                let message = format!(
                    "LSTB: mehr als {} Lastfaelle mit N = 1 -- Fall nicht abgelegt (wie Original)",
                    lstb::MAX_CASES
                );
                self.diag(Severity::Info, DiagKind::Message, message);
            }
        }
        if self.state.summary_mode {
            // one summary row instead of the load-case block
            let mut text = String::new();
            if self.state.summary_header_pending || self.load_case_counter == 1 {
                text += &summary_header(&self.wing_title);
                self.state.summary_header_pending = false;
            }
            let title: Vec<u8> = if input.is_none() {
                format!("{:<22}", " NEUTRALPUNKT").into_bytes()
            } else {
                self.case_title
                    .iter()
                    .skip(4)
                    .copied()
                    .chain(std::iter::repeat(b' '))
                    .take(22)
                    .collect()
            };
            text += &summary_row(self.load_case_counter, &title, &result);
            self.load_cases.push(LoadCaseRecord {
                number: self.load_case_counter.max(0) as usize,
                title: self.case_title.clone(),
                stations_m: self.stations_m[..self.station_count].to_vec(),
                result,
            });
            self.out.write_all(text.as_bytes())?;
            return Ok(());
        }
        self.load_cases.push(LoadCaseRecord {
            number: self.load_case_counter.max(0) as usize,
            title: self.case_title.clone(),
            stations_m: self.stations_m[..self.station_count].to_vec(),
            result: result.clone(),
        });
        let mut line = Vec::with_capacity(80);
        line.extend_from_slice(b" LASTFALL ");
        let mut title: &[u8] = &self.case_title;
        while let Some((&b' ', rest)) = title.split_last() {
            title = rest;
        }
        line.extend_from_slice(title);
        line.extend_from_slice(b"  N=");
        line.extend_from_slice(fortran_f(result.load_factor, 7, 4).as_bytes());
        line.extend_from_slice(b"  M=");
        line.extend_from_slice(fortran_f(result.mass_kg, 8, 1).as_bytes());
        line.extend_from_slice(b" kg\n");
        self.out.write_all(&line)?;
        self.out
            .write_all(b"   Y(M)      Q(N)      MB(M*N)      MD(M*N)\n")?;
        let eps = self.params.num.station_eps_m;
        for i in 0..self.station_count {
            let station = &result.stations[i];
            let y = self.stations_m[i];
            // PKTL extension: mark the stations that carry a point load
            let marker = if result.point_loads.iter().any(|p| (p.y_m - y).abs() <= eps) {
                POINT_LOAD_STATION_MARKER
            } else {
                ""
            };
            let row = format!(
                "{}{}{}{}{marker}\n",
                fortran_f(y, 7, 3),
                fortran_f(station.shear_force_n, 12, 3),
                fortran_f(station.bending_moment_n_m, 12, 3),
                fortran_f(station.torsion_moment_n_m, 12, 3)
            );
            self.out.write_all(row.as_bytes())?;
        }
        if !result.point_loads.is_empty() {
            self.out.write_all(POINT_LOAD_HEADER.as_bytes())?;
            for p in &result.point_loads {
                let x = p
                    .x_m
                    .map_or_else(|| format!("{:>10}", "ACHSE"), |x| fortran_f(x, 10, 3));
                let row = format!(
                    "{}{}{x}{}{}\n",
                    fortran_f(p.y_m, 7, 3),
                    fortran_f(p.force_n, 12, 3),
                    fortran_f(p.torsion_moment_n_m, 12, 3),
                    fortran_f(p.bending_moment_n_m, 12, 3)
                );
                self.out.write_all(row.as_bytes())?;
            }
        }
        self.out.write_all(b"\n")?;
        Ok(())
    }

    /// Calculation part of [`run_load_case`](Self::run_load_case) (no output).
    pub fn compute_load_case(&mut self, input: Option<&LastCardInput>) -> LoadCaseResult {
        let half_span = self.wing.half_span_m;
        let cg_line = wing_loads::prepare_cg_line(
            &self.state.cg_line_raw,
            half_span,
            self.params.num.shear_center_y_min_m,
        );
        let gravity = self.params.model.gravity_m_per_s2;
        let rho = self.params.model.air_density_kg_per_m3();
        let wing_area = self.wing_area_m2;
        // dCA/dalpha = CA of the base distribution (alpha = 1 rad)
        let lift_slope = self.distribution_lift_coefficient(&self.gamma[0][..16]);
        let neutral_point_case = input.is_none();
        let ballast_marker: i64 = input.map_or(-1, |l| l.ballast_marker);
        let ballast_summary = wing_loads::ballast_mass_and_cg(
            &self.state.ballast_kg_per_m,
            &self.state.ballast_x_m,
            self.state.ballast_x_word_count,
        );
        let (ballast_kg, ballast_cg_x_m) = (ballast_summary.mass_kg, ballast_summary.cg_x_m);
        let ballast_weight = ballast_kg * gravity;
        let mut weight = self.total_mass_kg * gravity;
        let mut non_lifting_weight = self.non_lifting_mass_kg * gravity;
        let mut mass = self.total_mass_kg;
        if !neutral_point_case && ballast_marker > 0 {
            // ballast only with marker > 0
            weight = weight + ballast_weight;
            non_lifting_weight = non_lifting_weight + ballast_weight;
            mass = mass + ballast_kg;
        }
        let (card_load_factor, speed_kmh) = match input {
            None => (1.0, (2.0 * weight / (rho * wing_area)).sqrt() * KMH_PER_MS), // [U]
            Some(l) => (l.card_load_factor, l.speed_kmh),
        };
        let dynamic_pressure = rho * speed_kmh * speed_kmh / K_Q;
        let ca_card = card_load_factor * weight / (wing_area * dynamic_pressure);
        // listed distributions: CA sum (symmetric), roll-moment sum (antisymmetric)
        let mut symmetric_count = 0usize;
        while symmetric_count < self.distribution_count
            && self.distribution_symmetry[symmetric_count] > 0
        {
            symmetric_count += 1;
        }
        let listed: Vec<usize> = input.map_or(Vec::new(), |l| {
            l.distribution_numbers
                .iter()
                .map(|&k| k.unsigned_abs() as usize)
                .filter(|&k| k >= 1 && k <= self.distribution_count)
                .collect()
        });
        let mut listed_ca_sum = 0.0f64;
        let mut listed_roll_sum = 0.0f64;
        for &k in &listed {
            if k <= symmetric_count {
                listed_ca_sum =
                    listed_ca_sum + self.distribution_lift_coefficient(&self.gamma[k - 1][..16]);
            } else {
                listed_roll_sum = listed_roll_sum + roll_moment_functional(&self.gamma[k - 1]);
            }
        }
        let mut roll_factor = 0.0f64;
        if listed_roll_sum != 0.0 && symmetric_count < self.distribution_count {
            roll_factor = -(listed_roll_sum / roll_moment_functional(&self.gamma[symmetric_count]));
        }
        let alpha_polygons: Vec<Polyline> = (0..self.distribution_count)
            .map(|k| Polyline {
                x: self.polygon_y_m[k][..self.polygon_point_count[k]].to_vec(),
                f: self.polygon_alpha_deg[k][..self.polygon_point_count[k]].to_vec(),
            })
            .collect();
        let flaps: Vec<Flap> = listed
            .iter()
            .map(|&k| Flap {
                coefficient: self.state.flap_coefficient[k - 1],
                alpha_deg: &alpha_polygons[k - 1],
            })
            .collect();
        let profile_cm = if ballast_marker < 0 {
            ProfileCm::Constant(self.params.model.neutral_point_case_cm)
        } else {
            ProfileCm::Table(&self.state.profile_cm_words)
        };
        let ballast = if !neutral_point_case && ballast_marker > 0 {
            Some(Ballast {
                mass_per_length: &self.state.ballast_kg_per_m,
                x_position: &self.state.ballast_x_m,
                x_word_count: self.state.ballast_x_word_count,
                card_load_factor,
            })
        } else {
            None
        };
        let geometry = WingGeometry {
            params: &self.params,
            neutral_point_chord_frac: self.wing.neutral_point_chord_frac,
            half_span_m: half_span,
            planform: &self.wing.planform,
            cg_line: &cg_line,
        };
        let gamma = &self.gamma;
        // aerodynamic = true: without mass relief (ratio 1) -> gamma of the
        // air force (for CA LOK); otherwise net load as in the original.
        let lift_table_for = |ca: f64, aerodynamic: bool| -> [f64; 16] {
            let mass_ratio = if aerodynamic {
                1.0
            } else {
                non_lifting_weight / weight
            };
            let base_factor = (ca - (1.0 - mass_ratio) * ca_card - listed_ca_sum) / lift_slope;
            let mut table = [0.0f64; 16];
            for i in 0..16 {
                let mut symmetric = gamma[0][i] * base_factor;
                let mut antisymmetric = 0.0f64;
                if roll_factor != 0.0 {
                    antisymmetric = gamma[symmetric_count][i] * roll_factor;
                }
                for &k in &listed {
                    if k <= symmetric_count {
                        symmetric = symmetric + gamma[k - 1][i];
                    } else {
                        antisymmetric = antisymmetric + gamma[k - 1][i];
                    }
                }
                table[i] = symmetric + antisymmetric;
            }
            table
        };
        let lift_table = |ca: f64| lift_table_for(ca, false);
        let stations = &self.stations_m[..self.station_count];
        let mut pass = LoadPass {
            lift_table: lift_table(ca_card),
            dynamic_pressure_pa: dynamic_pressure,
            profile_cm,
            flaps,
            ballast,
        };
        let load_case = self.load_case_counter.max(0) as usize;
        // PKTL point loads: exact cut loads superposed on every pass (the
        // strip integration itself is unchanged)
        let point_loads: &[wing_loads::PointLoad] = input.map_or(&[], |l| &l.point_loads);
        let point_cuts = wing_loads::point_load_cuts(
            &cg_line,
            point_loads,
            stations,
            self.params.num.station_eps_m,
        );
        let mut first_pass = wing_loads::strip(&geometry, &pass, stations);
        // the tail correction balances the aerodynamic and mass moments:
        // the root torsion without the point loads (external loads)
        let root_torsion_first_pass = first_pass
            .stations
            .first()
            .map_or(0.0, |o| o.torsion_moment_n_m);
        add_point_cuts(&mut first_pass, &point_cuts, !point_loads.is_empty());
        record_pass_loads(&mut self.section_loads, load_case, stations, &first_pass);
        if neutral_point_case {
            self.state.neutral_point_x_m = first_pass.neutral_point_x_m;
            self.state.neutral_point_known = true;
            self.state.ref_chord_m = first_pass.chord_squared_sum_m3 / wing_area;
        }
        // d = x_NP - x_cg_line(0), centre of gravity in % T(ERS)
        let np_to_cg_line = self.state.neutral_point_x_m - cg_line.at(0.0);
        let cg_pct = if self.state.ref_chord_m != 0.0 {
            (self.wing.neutral_point_chord_frac
                - (self.state.tail_data.cg_shift_m + np_to_cg_line) / self.state.ref_chord_m)
                * PERCENT_PER_UNIT
        } else {
            0.0
        };
        let mut load_factor = card_load_factor;
        let mut final_pass = first_pass;
        let mut ca_final = ca_card;
        let tail_correction = input.is_some_and(|l| l.tail_correction);
        if !neutral_point_case && tail_correction && self.state.tail_data.tail_arm_m != 0.0 {
            let tail_input = TailCorrectionInput {
                tail: self.state.tail_data,
                neutral_point_x_m: self.state.neutral_point_x_m,
                cg_line_root_x_m: cg_line.at(0.0),
                weight_n: weight,
                non_lifting_weight_n: non_lifting_weight,
                ballast_weight_n: ballast_weight,
                ballast_on: ballast_marker >= 1,
                ballast_cg_x_m,
                wing_area_m2: wing_area,
            };
            let correction = wing_loads::tail_correction(
                &tail_input,
                card_load_factor,
                card_load_factor,
                ca_card,
                ca_card,
                root_torsion_first_pass,
            );
            let (mut n1, mut ca1) = (correction.load_factor, correction.wing_ca);
            let case_number = self.load_case_counter as usize;
            if let Some(&(_, n1_prescribed)) = self.n1_override.iter().find(|o| o.0 == case_number)
            {
                // prototype formula CA = CA0*(1-(1-N1/N0)*X/W) with prescribed N1
                let relieving_weight = if ballast_marker >= 1 {
                    non_lifting_weight - ballast_weight
                } else {
                    non_lifting_weight
                };
                n1 = n1_prescribed;
                ca1 = (1.0 - (1.0 - n1 / card_load_factor) * relieving_weight / weight) * ca_card;
            }
            load_factor = n1;
            ca_final = ca1;
            pass.lift_table = lift_table(ca1);
            final_pass = wing_loads::strip(&geometry, &pass, stations);
            add_point_cuts(&mut final_pass, &point_cuts, !point_loads.is_empty());
            record_pass_loads(&mut self.section_loads, load_case, stations, &final_pass);
        }
        let aerodynamic_lift_table = lift_table_for(ca_final, true);
        for (station, &y) in final_pass.stations.iter_mut().zip(stations) {
            station.ca_local =
                wing_loads::local_lift_coefficient(&geometry, &aerodynamic_lift_table, y);
        }
        LoadCaseResult {
            load_factor,
            mass_kg: mass,
            dynamic_pressure_pa: dynamic_pressure,
            card_load_factor,
            root_torsion_first_pass_n_m: root_torsion_first_pass,
            stations: final_pass.stations,
            speed_kmh,
            lift_coefficient_wing: ca_final,
            lift_coefficient_total: ca_card,
            non_lifting_mass_kg: self.non_lifting_mass_kg,
            ballast_kg: if !neutral_point_case && ballast_marker > 0 {
                ballast_kg
            } else {
                0.0
            },
            distribution_numbers: input.map_or(Vec::new(), |l| l.distribution_numbers.clone()),
            line: self.card_line,
            flap_alpha_rad: if lift_slope != 0.0 {
                listed_ca_sum / lift_slope
            } else {
                0.0
            },
            cg_pct_ref_chord: cg_pct,
            point_loads: point_loads.to_vec(),
        }
    }

    /// LSTB: DLFF from column 6; word 1 = F_H (only != 0, also affects later
    /// tail corrections), 2 = R%, 3 = Lambda_H, 4 = Delta alpha_H, 5 =
    /// beta_L, 6 = z_L (z_L := 0 on every non-empty card); empty set -> data
    /// of the previous card. Then neutral point and elevator deflections of
    /// the stored N = 1 cases ([`lstb::compute`]).
    pub(super) fn handle_lstb(&mut self) -> io::Result<()> {
        let word_count = self.read_set_into_buffer(super::first_data_column("LSTB"));
        let words = &self.state.dlff_buffer;
        if word_count != 0 {
            if words[0] != 0.0 {
                self.state.tail_data.tail_area_m2 = words[0];
            }
            let data = &mut self.state.lstb_data;
            if word_count >= 2 {
                data.elevator_chord_pct = words[1];
            }
            if word_count >= 3 {
                data.tail_aspect_ratio = words[2];
            }
            if word_count >= 4 {
                data.dalpha_h_deg = words[3];
            }
            if word_count >= 5 {
                data.beta_l = words[4];
            }
            data.z_l_m = if word_count >= 6 { words[5] } else { 0.0 };
        }
        let wing = lstb::LstbWing {
            half_span_m: self.wing.half_span_m,
            aspect_ratio: self.aspect_ratio,
            wing_area_m2: self.wing_area_m2,
            lift_slope_per_rad: if self.has_multhopp {
                self.distribution_lift_coefficient(&self.gamma[0][..16])
            } else {
                0.0
            },
            neutral_point_chord_frac: self.wing.neutral_point_chord_frac,
            tail_arm_m: self.state.tail_data.tail_arm_m,
            tail_area_m2: self.state.tail_data.tail_area_m2,
            fuselage_np_shift_m: self.state.tail_data.fuselage_np_shift_m,
            tail_lever_m: self.lstb_tail_lever(),
            ref_chord_m: self.state.ref_chord_m,
        };
        let data = &self.state.lstb_data;
        // original: division by 0 (DEFECTS F23)
        let missing = [
            (
                wing.ref_chord_m == 0.0,
                "kein Neutralpunkt-Fall (T(ERS) = 0)",
            ),
            (wing.tail_area_m2 == 0.0, "Leitwerksflaeche F_H = 0"),
            (
                data.tail_aspect_ratio == 0.0,
                "Leitwerksstreckung Lambda_H = 0",
            ),
            (wing.tail_arm_m == 0.0, "L_H = 0 (LADA-Satz 3)"),
            (
                wing.wing_area_m2 == 0.0 || wing.half_span_m == 0.0,
                "kein Grundriss",
            ),
        ];
        if let Some((_, why)) = missing.iter().find(|m| m.0) {
            let message = format!(
                "LSTB nicht berechenbar: {why} (Original: Division durch 0) -- Karte uebergangen"
            );
            self.diag(Severity::Error, DiagKind::CardRejected, message);
            return Ok(());
        }
        let result = lstb::compute(data, &wing, &self.state.lstb_cases, self.card_line);
        self.out.write_all(lstb::block(&result).as_bytes())?;
        self.lstb_results.push(result);
        Ok(())
    }

    /// Tail lever L_H - (x_NP - x_cg_line(0)). The original sets it only in
    /// load cases with tail correction: an LSTB before that computes with 0
    /// (ABSTAND .000, CV .000, NP without tail). Here: from the current
    /// LADA data and x_NP (F25).
    fn lstb_tail_lever(&self) -> f64 {
        if !self.state.neutral_point_known {
            return 0.0;
        }
        let cg_line = wing_loads::prepare_cg_line(
            &self.state.cg_line_raw,
            self.wing.half_span_m,
            self.params.num.shear_center_y_min_m,
        );
        self.state.tail_data.tail_arm_m - (self.state.neutral_point_x_m - cg_line.at(0.0))
    }
}

/// Superpose the PKTL cut loads (Q, MB, MD per station) on a strip pass;
/// `any` false leaves the pass untouched (bit-identical original decks).
fn add_point_cuts(pass: &mut wing_loads::PassResult, cuts: &[(f64, f64, f64)], any: bool) {
    if !any {
        return;
    }
    for (station, &(shear, bending, torsion)) in pass.stations.iter_mut().zip(cuts) {
        station.shear_force_n += shear;
        station.bending_moment_n_m += bending;
        station.torsion_moment_n_m += torsion;
    }
}

/// Book a strip pass into the cross-section loads (store + envelope, after
/// EVERY pass).
fn record_pass_loads(
    loads: &mut SectionLoads,
    load_case: usize,
    stations: &[f64],
    pass: &wing_loads::PassResult,
) {
    let cuts: Vec<StationCut> = stations
        .iter()
        .zip(&pass.stations)
        .map(|(&y, station)| StationCut {
            y_m: y,
            x_factor: station.x_factor,
            loads: CutLoads {
                shear_force_n: station.shear_force_n,
                bending_moment_n_m: station.bending_moment_n_m,
                torsion_moment_n_m: station.torsion_moment_n_m,
            },
        })
        .collect();
    loads.record(load_case, &cuts);
}

/// Roll-moment functional of an (antisymmetric) distribution, only used as
/// the ratio CMQ_k/CMQ_stat: SUM gamma_n sin(theta_n) cos(theta_n).
/// Original (MULTH output): CMQ = Lambda*pi/32 * SUM_{n=1..16} w_n gamma_n
/// sin(2 theta_n)/4 (w = 2, centre 1) -- for antisymmetric gamma half of
/// this 31-term sum times Lambda*pi/32; both cancel in the ratio. [R]+[V]
/// (listing CMQ).
fn roll_moment_functional(gamma: &[f64; MULTHOPP_M]) -> f64 {
    let mut sum = 0.0f64;
    for n in 1..=31usize {
        let theta = (n as f64) * PI / MULTHOPP_THETA_DIVISOR;
        sum = sum + gamma[n - 1] * theta.sin() * theta.cos();
    }
    sum
}
