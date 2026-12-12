//! Summaries after a STRT card with a negative last value (manual p. 20
//! "drei Uebersichten"): `OLD SUMMARY` (envelopes + extreme-fibre
//! stresses, twist, mass), `CROSS SECTION SUMMARY WITH RESPECT TO STRESSES`
//! (centroid, bending stiffnesses, neutral axis, shear centre) and `...
//! MASSES` (mass centre, mass per length, radius of gyration, total mass).
//!
//! The original stores the values per LADA station k at every section run
//! and prints all stations 1..n. Port: [`StationStore`] with one entry per
//! station (the last run wins), cleared by UMR.
//!
//! Fuselage variant (RUMP with s' < 0): 2n rows OLD SUMMARY (row i:
//! envelopes of station (i+1)/2, columns SIGMA/TORSION/MASSE from the
//! vertical or horizontal run), the two cross-section summaries with n rows,
//! TOTAL MASS up to the load point of the last RULA card. The fuselage store
//! is separate in the port ([`crate::section::fuselage::Fuselage::store`]).

use super::listing::{f_ms, f_ms_or_marker};
use super::station_input::SectionLoads;
use super::SectionStation;
use crate::consts::RAD_TO_DEG;

/// Stored values of a computed cross-section station (wing run).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct StationRecord {
    /// Chord T [m]
    pub chord_m: f64,
    /// E-weighted centroid [cm]
    pub centroid_x_cm: f64,
    pub centroid_y_cm: f64,
    /// E*JX = SUM EA (y-ys)^2, E*JY, E*JXY [N cm^2]
    pub bending_stiffness_x_n_cm2: f64,
    pub bending_stiffness_y_n_cm2: f64,
    pub bending_stiffness_xy_n_cm2: f64,
    /// Neutral-axis angle [deg]
    pub neutral_axis_angle_deg: f64,
    /// Shear centre [cm]; None = not evaluable (reference shear force 0)
    pub shear_centre_x_cm: Option<f64>,
    pub shear_centre_y_cm: Option<f64>,
    /// Mass centre [cm], mass per length [kg/m], radius of gyration [cm];
    /// mass centre and radius None = not evaluable (massless section)
    pub mass_centre_x_cm: Option<f64>,
    pub mass_centre_y_cm: Option<f64>,
    pub mass_kg_per_m: f64,
    pub radius_of_gyration_cm: Option<f64>,
    /// BIEG: bending compliance [1/(N cm^2)] and twist per torsion moment
    /// [deg/m per N m]
    pub bending_compliance_per_n_cm2: f64,
    pub twist_per_torsion_moment: f64,
}

impl StationRecord {
    /// Row of a station without a computed cross-section: chord only, every
    /// other column printed as 0 like in the original (K14). The shear
    /// centre is 0 here, not "not evaluable": there is no section at all.
    pub fn not_computed(chord_m: f64) -> Self {
        StationRecord {
            chord_m,
            shear_centre_x_cm: Some(0.0),
            shear_centre_y_cm: Some(0.0),
            mass_centre_x_cm: Some(0.0),
            mass_centre_y_cm: Some(0.0),
            radius_of_gyration_cm: Some(0.0),
            ..Default::default()
        }
    }

    /// From a computed station. If the contour walk failed, the original
    /// only writes the chord; all other values 0 (BIEG: compliance 0 =
    /// station missing).
    pub fn from_station(st: &SectionStation) -> Self {
        let Ok(sol) = st.result.as_ref() else {
            return StationRecord::not_computed(st.input.chord_m);
        };
        let (props, stress) = (&sol.props, &sol.stress);
        // TorsionDetail: twist = MT 50 / SUM A x 50 RAD, GJ = 4 SUM A x
        // -> twist/MT = 4 * 50^2 RAD / GJ. GJ > 0 for every computed
        // station: the stress part rejects GJ <= 0 as a station error
        // (`WalkError::NotEvaluable`), so no guard is needed here.
        let bredt = super::stress::BREDT_TORSION_FACTOR;
        let gj = stress.torsion.torsional_stiffness_n_cm2;
        debug_assert!(gj > 0.0, "GJ = {gj} of a computed station");
        let twist_per_torsion_moment = 4.0 * bredt * bredt * RAD_TO_DEG / gj;
        StationRecord {
            chord_m: st.input.chord_m,
            centroid_x_cm: props.centroid_x_cm,
            centroid_y_cm: props.centroid_y_cm,
            bending_stiffness_x_n_cm2: props.bending_stiffness_yy_n_cm2,
            bending_stiffness_y_n_cm2: props.bending_stiffness_xx_n_cm2,
            bending_stiffness_xy_n_cm2: props.bending_stiffness_xy_n_cm2,
            neutral_axis_angle_deg: stress.neutral_axis_angle_rad * RAD_TO_DEG,
            shear_centre_x_cm: stress.shear_centre_x_cm,
            shear_centre_y_cm: stress.shear_centre_y_cm,
            mass_centre_x_cm: props.mass_centre_x_cm,
            mass_centre_y_cm: props.mass_centre_y_cm,
            mass_kg_per_m: props.mass_kg_per_m,
            radius_of_gyration_cm: props.radius_of_gyration_cm,
            bending_compliance_per_n_cm2: stress.bending_compliance_per_n_cm2,
            twist_per_torsion_moment,
        }
    }
}

/// Columns SIGMA1/SIGMA2/TORSION/MASSE of the `OLD SUMMARY` (copied after
/// every station: wing at [k], fuselage at [2k-1] (vertical) and [2k]
/// (horizontal)).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct OldSummaryRecord {
    /// Extreme-fibre stresses [N/cm^2]
    pub extreme_fibre_sigma_n_per_cm2: [f64; 2],
    /// Twist [deg/m] and mass per length of the Bredt part [kg/m]
    /// (fuselage vertical run: 0)
    pub twist_deg_per_m: f64,
    pub bredt_mass_kg_per_m: f64,
}

impl OldSummaryRecord {
    /// From a computed station; failed station (contour walk failed): 0
    /// instead of the stale scalars (K14).
    pub fn from_station(st: &SectionStation, with_torsion: bool) -> Self {
        let Ok(sol) = st.result.as_ref() else {
            return OldSummaryRecord::default();
        };
        let stress = &sol.stress;
        let (twist, mass) = if with_torsion {
            (stress.torsion.twist_deg_per_m, stress.torsion.mass_kg_per_m)
        } else {
            (0.0, 0.0)
        };
        OldSummaryRecord {
            extreme_fibre_sigma_n_per_cm2: stress.extreme_fibre_sigma_n_per_cm2,
            twist_deg_per_m: twist,
            bredt_mass_kg_per_m: mass,
        }
    }
}

/// Store per LADA or fuselage station (index 1..n; index 0 unused):
/// `records[k]`, `old_records[k]` (wing) or [2k-1]/[2k] (fuselage).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct StationStore {
    pub records: Vec<Option<StationRecord>>,
    pub old_records: Vec<Option<OldSummaryRecord>>,
}

fn put<T>(list: &mut Vec<Option<T>>, i: usize, value: T) {
    if list.len() <= i {
        list.resize_with(i + 1, || None);
    }
    list[i] = Some(value);
}

impl StationStore {
    /// UMR (the original clears only the bending compliance; the port clears
    /// everything, DEFECTS K13).
    pub fn reset(&mut self) {
        self.records.clear();
        self.old_records.clear();
    }

    /// Book station k (wing run); the last run wins.
    pub fn record(&mut self, st: &SectionStation) {
        let station = st.input.station;
        put(&mut self.records, station, StationRecord::from_station(st));
        put(
            &mut self.old_records,
            station,
            OldSummaryRecord::from_station(st, true),
        );
    }

    /// Fuselage station k: the original writes the record with the vertical,
    /// then the horizontal run; BETA (only flag < 2) and XSC (flag != 2) stay
    /// from the vertical run, YSC = -(shear centre x) of the horizontal run.
    /// OLD SUMMARY: [2k-1] vertical without twist/mass, [2k] horizontal.
    pub fn record_fuselage(&mut self, vertical: &SectionStation, horizontal: &SectionStation) {
        let station = horizontal.input.station;
        let vertical_record = StationRecord::from_station(vertical);
        let mut record = StationRecord::from_station(horizontal);
        if horizontal.result.is_ok() {
            record.shear_centre_y_cm = record.shear_centre_x_cm.map(|x| -x);
        }
        record.neutral_axis_angle_deg = vertical_record.neutral_axis_angle_deg;
        record.shear_centre_x_cm = vertical_record.shear_centre_x_cm;
        put(&mut self.records, station, record);
        put(
            &mut self.old_records,
            2 * station - 1,
            OldSummaryRecord::from_station(vertical, false),
        );
        put(
            &mut self.old_records,
            2 * station,
            OldSummaryRecord::from_station(horizontal, true),
        );
    }

    pub fn get(&self, k: usize) -> Option<&StationRecord> {
        self.records.get(k).and_then(|r| r.as_ref())
    }

    pub fn get_old(&self, i: usize) -> Option<&OldSummaryRecord> {
        self.old_records.get(i).and_then(|r| r.as_ref())
    }
}

/// Row of the `OLD SUMMARY`: envelopes of the station and the stored
/// columns [i].
#[derive(Clone, Debug, PartialEq)]
pub struct OldSummaryRow {
    /// Station index k (fuselage: (i+1)/2)
    pub station: usize,
    pub y_m: f64,
    /// Envelopes Q [N], MB [N m], MD [N m] with their load case
    pub shear_force_n: f64,
    pub shear_force_lc: usize,
    pub bending_moment_n_m: f64,
    pub bending_moment_lc: usize,
    pub torsion_moment_n_m: f64,
    pub torsion_moment_lc: usize,
    /// None: no computed cross-section (printed as 0)
    pub record: Option<OldSummaryRecord>,
}

/// Row of the stress/mass summary (station k).
#[derive(Clone, Debug, PartialEq)]
pub struct SummaryRow {
    pub station: usize,
    pub y_m: f64,
    /// None: no computed cross-section at this station (printed as 0)
    pub record: Option<StationRecord>,
}

/// The three summaries.
#[derive(Clone, Debug, PartialEq)]
pub struct Summary {
    /// Line of the STRT or RUMP card
    pub line: usize,
    /// OLD SUMMARY: n rows (wing) or 2n (fuselage: per station vertical and
    /// horizontal)
    pub old_rows: Vec<OldSummaryRow>,
    pub rows: Vec<SummaryRow>,
    /// Total mass [kg]: trapezoid over the mass per length plus the piece
    /// last station -> end coordinate
    pub total_mass_kg: f64,
    /// End coordinate [m]: half span b/2, or for the fuselage the load point
    /// max(x_FV, x_FH) of the last RULA card
    pub end_m: f64,
}

/// Variant of the summary: wing (STRT) or fuselage (RUMP, 2n OLD rows).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SummaryKind {
    Wing,
    Fuselage,
}

/// Summary from loads and store. `end` = end coordinate of the TOTAL MASS
/// trapezoid (see [`Summary::end_m`]).
pub fn build(
    loads: &SectionLoads,
    store: &StationStore,
    end: f64,
    line: usize,
    kind: SummaryKind,
) -> Summary {
    let station_count = loads.station_count();
    // OLD SUMMARY row i -> station i or (i+1)/2
    let old_row_count = if kind == SummaryKind::Fuselage {
        2 * station_count
    } else {
        station_count
    };
    let old_rows = (1..=old_row_count)
        .map(|i| {
            let station = if kind == SummaryKind::Fuselage {
                i.div_ceil(2)
            } else {
                i
            };
            OldSummaryRow {
                station,
                y_m: loads.y_m[station],
                shear_force_n: loads.env_shear_force_n[station],
                shear_force_lc: loads.env_shear_force_lc[station],
                bending_moment_n_m: loads.env_bending_moment_n_m[station],
                bending_moment_lc: loads.env_bending_moment_lc[station],
                torsion_moment_n_m: loads.env_torsion_moment_n_m[station],
                torsion_moment_lc: loads.env_torsion_moment_lc[station],
                record: store.get_old(i).cloned(),
            }
        })
        .collect();
    let rows: Vec<SummaryRow> = (1..=station_count)
        .map(|station| SummaryRow {
            station,
            y_m: loads.y_m[station],
            record: store.get(station).cloned(),
        })
        .collect();
    let mass = |r: &SummaryRow| r.record.as_ref().map_or(0.0, |x| x.mass_kg_per_m);
    let mut total = 0.0;
    for i in 1..rows.len() {
        total += (rows[i].y_m - rows[i - 1].y_m) * (mass(&rows[i - 1]) + mass(&rows[i])) / 2.0;
    }
    if let Some(last) = rows.last() {
        total += (end - last.y_m) * mass(last);
    }
    Summary {
        line,
        old_rows,
        rows,
        total_mass_kg: total,
        end_m: end,
    }
}

/// Integer right-aligned in a field of width w (Fortran Iw).
fn int_field(v: usize, w: usize) -> String {
    format!("{v:>w$}")
}

/// MS-Fortran Ew.d (`.dddddE+xx`, without a leading 0).
pub fn e_ms(x: f64, w: usize, d: usize) -> String {
    if !x.is_finite() {
        // not evaluable (never for a computed station; no silent 0)
        return format!("{:>w$}", crate::strength::NOT_EVALUATED);
    }
    let body = if x == 0.0 {
        format!(".{}E+00", "0".repeat(d))
    } else {
        let mut exponent = x.abs().log10().floor() as i32 + 1;
        let mut mantissa = x.abs() / 10f64.powi(exponent);
        let scale = 10f64.powi(d as i32);
        let mut mantissa_digits = (mantissa * scale).round();
        if mantissa_digits >= scale {
            exponent += 1;
            mantissa = x.abs() / 10f64.powi(exponent);
            mantissa_digits = (mantissa * scale).round();
        }
        let sign = if exponent < 0 { '-' } else { '+' };
        format!(
            ".{:0d$}E{sign}{:02}",
            mantissa_digits as u64,
            exponent.abs()
        )
    };
    let text = if x < 0.0 { format!("-{body}") } else { body };
    format!("{text:>w$}")
}

/// Listing of the three summaries.
pub fn summary_block(summary: &Summary) -> String {
    let mut out = String::new();
    out.push_str("0OLD SUMMARY \n");
    out.push_str("    Y    QMAX  D.L.  MBMAX  D.L. SIGMA1  SIGMA2 MTMAX  D.L. TORSION MASSE \n");
    out.push_str("  (M)    (N)        (M*N)          (N/QCM)       (M*N)     (GRAD/M) (KG/M)\n");
    let zero_old = OldSummaryRecord::default();
    for r in &summary.old_rows {
        let record = r.record.as_ref().unwrap_or(&zero_old);
        out.push(' ');
        out += &f_ms(r.y_m, 5, 2);
        out += &f_ms(r.shear_force_n, 8, 0);
        out += &int_field(r.shear_force_lc, 4);
        out += &f_ms(r.bending_moment_n_m, 9, 0);
        out += &int_field(r.bending_moment_lc, 4);
        out += &f_ms(record.extreme_fibre_sigma_n_per_cm2[0], 8, 0);
        out += &f_ms(record.extreme_fibre_sigma_n_per_cm2[1], 8, 0);
        out += &f_ms(r.torsion_moment_n_m, 8, 0);
        out += &int_field(r.torsion_moment_lc, 4);
        out += &f_ms(record.twist_deg_per_m, 7, 3);
        out += &f_ms(record.bredt_mass_kg_per_m, 7, 3);
        out.push('\n');
    }
    let zero = StationRecord::not_computed(0.0);
    out.push_str("0CROSS SECTION SUMMARY WITH RESPECT TO STRESSES\n");
    out.push_str(
        "    Y(M) CHORD(M) XS    YS(CM)    E*JX        E*JY  (N*CM*CM)  E*JXY BETA(DEG.) XSC(CM) YSC(CM)\n",
    );
    for r in &summary.rows {
        let record = r.record.as_ref().unwrap_or(&zero);
        out.push(' ');
        out += &f_ms(r.y_m, 7, 2);
        out += &f_ms(record.chord_m, 7, 2);
        out += &f_ms(record.centroid_x_cm, 7, 2);
        out += &f_ms(record.centroid_y_cm, 7, 2);
        out += &e_ms(record.bending_stiffness_x_n_cm2, 13, 5);
        out += &e_ms(record.bending_stiffness_y_n_cm2, 13, 5);
        out += &e_ms(record.bending_stiffness_xy_n_cm2, 13, 5);
        out += &f_ms(record.neutral_axis_angle_deg, 8, 2);
        out += &f_ms_or_marker(record.shear_centre_x_cm, 8, 2);
        out += &f_ms_or_marker(record.shear_centre_y_cm, 8, 2);
        out.push('\n');
    }
    out.push_str("1CROSS SECTION SUMMARY WITH RESPECT TO MASSES\n");
    out.push_str("      Y(M)  CHORD(CM)   XM      YM(CM) MASS(KG/M) ARM(CM)\n");
    for r in &summary.rows {
        let record = r.record.as_ref().unwrap_or(&zero);
        out.push(' ');
        for v in [
            Some(r.y_m),
            Some(record.chord_m),
            record.mass_centre_x_cm,
            record.mass_centre_y_cm,
            Some(record.mass_kg_per_m),
            record.radius_of_gyration_cm,
        ] {
            out += &f_ms_or_marker(v, 9, 2);
        }
        out.push('\n');
    }
    out += &format!(" TOTAL MASS{} KG\n", f_ms(summary.total_mass_kg, 9, 2));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn e_format() {
        assert_eq!(e_ms(0.26525e10, 13, 5), "   .26525E+10");
        assert_eq!(e_ms(-0.54237e4, 13, 5), "  -.54237E+04");
        assert_eq!(e_ms(0.0, 13, 5), "   .00000E+00");
        assert_eq!(e_ms(0.999999e3, 13, 5), "   .10000E+04");
        assert_eq!(e_ms(1.5e-3, 13, 5), "   .15000E-02");
    }
}
