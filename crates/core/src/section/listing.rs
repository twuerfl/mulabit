//! Printout of the cross-section part in the style of the reference listing
//! (texts and column formats from the compiled formats, NOTES.md §11;
//! numbers like MS Fortran without a leading zero before the decimal
//! point). Column 1 is the Fortran carriage-control character (' ', '0',
//! '1') as in the original.

use super::contour_walk::WalkError;
use super::fuselage::{FuselagePointLoad, RulaCard, RumpResult};
use super::station_input::SectionMode;
use super::{SectionStation, ShellPrint};
use crate::fmt::fortran_f;

/// Fw.d like MS Fortran: the leading "0" before the point is dropped; a
/// negative value rounded to 0 is printed without the minus (reference
/// listings: `.00`, `0.`).
pub fn f_ms(x: f64, w: usize, d: usize) -> String {
    let text = fortran_f(x, w, d);
    let text = if text.contains('-') && text.bytes().all(|b| !b.is_ascii_digit() || b == b'0') {
        text.replace('-', " ")
    } else {
        text
    };
    if d == 0 {
        return text;
    }
    let trimmed = text.trim_start();
    let lead = text.len() - trimmed.len();
    let result = if let Some(rest) = trimmed.strip_prefix("0.") {
        format!("{}.{rest}", " ".repeat(lead + 1))
    } else if let Some(rest) = trimmed.strip_prefix("-0.") {
        format!("{}-.{rest}", " ".repeat(lead + 1))
    } else {
        text
    };
    result
}

/// [`f_ms`] for a value that may be not evaluable: None prints the marker
/// [`crate::strength::NOT_EVALUATED`] right-aligned in the field (degenerate
/// cases only; the original has no such value -- it divides by zero).
pub fn f_ms_or_marker(x: Option<f64>, w: usize, d: usize) -> String {
    match x {
        Some(x) => f_ms(x, w, d),
        None => format!("{:>w$}", crate::strength::NOT_EVALUATED),
    }
}

/// Fortran Iw: integer right-aligned in width w, `*` fill on overflow.
fn int_field(v: i64, w: usize) -> String {
    let digits = v.to_string();
    if digits.len() > w {
        "*".repeat(w)
    } else {
        format!("{digits:>w$}")
    }
}

/// SCHALE block of a homogenized shell.
pub fn shell_block(out: &mut String, sp: &ShellPrint, cc: char) {
    out.push_str(&format!(
        "{cc}SCHALE{} VON AUSSEN\n",
        int_field(sp.shell as i64, 3)
    ));
    out.push_str(" SCHICHT DICKE(MM) E(NORMAL)  G(N/QCM)    SIGMA   TAU (ADM)\n");
    for layer in &sp.layers {
        out.push_str(&format!(
            "{}{}{}{}{}{}\n",
            int_field(layer.material as i64, 3),
            f_ms(layer.thickness_mm, 11, 3),
            f_ms(layer.e_span_n_per_cm2, 11, 0),
            f_ms(layer.shear_modulus_n_per_cm2, 11, 0),
            f_ms(layer.sigma_allow_n_per_cm2, 11, 0),
            f_ms(layer.tau_allow_n_per_cm2, 11, 0)
        ));
    }
    out.push_str(
        "    D    DS   DN   DSS(MM) GAMMA    EYB      EXB    EBEUL  G(N/QCM)   SIGMA  TAU(ADM)\n",
    );
    let homog = &sp.homogenization;
    out.push_str(&format!(
        "{}{}{}{}{}{}{}{}{}{}{}\n",
        f_ms(sp.thickness_mm, 7, 2),
        f_ms_or_marker(sp.shear_centroid_depth_mm, 6, 2),
        f_ms_or_marker(sp.reference_depth_mm, 6, 2),
        f_ms_or_marker(sp.mass_line_depth_mm, 6, 2),
        f_ms(sp.density_g_per_cm3, 6, 3),
        f_ms_or_marker(homog.bending_modulus_span_n_per_cm2, 9, 0),
        f_ms_or_marker(homog.bending_modulus_chord_n_per_cm2, 9, 0),
        f_ms_or_marker(homog.buckling_modulus_n_per_cm2, 9, 0),
        f_ms(sp.shear_modulus_n_per_cm2, 9, 0),
        f_ms(sp.sigma_allow_n_per_cm2, 9, 0),
        f_ms(sp.tau_allow_n_per_cm2, 9, 0)
    ));
}

/// Block of a station: SCHALE blocks of the LIVT shells, CHECK Q, header,
/// segment table, DESIGN LOADCASE, MAXIMUM SAFETY FACTOR.
pub fn station_block(st: &SectionStation) -> String {
    let mut out = String::new();
    for sp in &st.shells {
        shell_block(&mut out, sp, '0');
    }
    let input = &st.input;
    let sol = match &st.result {
        Ok(sol) => sol,
        Err(WalkError::Boundary { section, .. }) => {
            // error path "section boundary out of order", then the DESIGN
            // table and MAX SF. The original prints the table of the
            // PREVIOUS station there (reset only later); here empty
            // (DEFECTS K11).
            out.push_str(&format!(
                "0NEN={}  FEHLER BEI EINTEILUNG, SABA-RETURN!!\n",
                int_field(*section as i64, 3)
            ));
            out.push_str("0DESIGN LOADCASE    J      JN      JT\n");
            out.push_str(&format!(
                "   MAXIMUM SAFETY FACTOR{} FROM LOADCASE{}\n",
                f_ms(0.0, 6, 3),
                int_field(0, 4)
            ));
            return out;
        }
        Err(e) => {
            out.push_str(&format!(
                "0QUERSCHNITT BEI Y={} M NICHT BERECHENBAR: {e}\n",
                f_ms(input.y_m, 5, 2)
            ));
            return out;
        }
    };
    let stress = &sol.stress;
    out.push_str(&format!(
        "0CHECK Q={} N QH={} N  Q(INT)={} N QH(INT)={} N\n",
        f_ms(input.shear_force_n, 13, 5),
        f_ms(input.horizontal_shear_force_n, 13, 5),
        f_ms(stress.shear_force_check_n, 13, 5),
        f_ms(stress.horizontal_shear_force_check_n, 13, 5)
    ));
    if st.print_torsion_detail {
        torsion_block(&mut out, st);
    }
    out.push_str(&format!(
        "1QUERSCHNITT-BELASTUNG BEI Y={} M DURCH BIEGEMOMENTE MX={} N*M, MZ={} N*M\n",
        f_ms(input.y_m, 4, 2),
        int_field(input.moment_x_n_m.round() as i64, 7),
        int_field(input.moment_z_n_m.round() as i64, 7)
    ));
    out.push_str(&format!(
        " QUERKRAFT Q={} N, TORSIONSMOMENT MT={} N*M\n",
        f_ms(input.shear_force_ref_n, 8, 1),
        f_ms(input.torsion_moment_n_m, 8, 1)
    ));
    out.push_str(" DIESE WERTE KOMMEN VON DEN EINHUELLENDEN DER BELASTUNG. SIE LIEGEN AUF DER SICHEREN SEITE, DA SIE\n");
    out.push_str("  NICHT BEIM GLEICHEN LASTFALL AUFTRETEN.\n");
    out.push_str(
        " INDEX 1 FUER ANFANG EINES SCHALENABSCHNITTS INNERHALB EINER ZONE, INDEX2 FUER ENDE\n",
    );
    out.push_str("0ZONE      ABSCHNITT           SCHALE             BIEGUNG     QUERKRAFT  TORSION JMAX FROM LOADCASE LD\n");
    out.push_str("  J  X1    Y1    X2    Y2   NR. A(CM) H(CM)   SIGMA1 SIGMA2  TAU1  TAU2 TAU(N/QCM) JM1  LD1   JM2  LD2\n");
    let mut cell = 0;
    for g in &stress.segments {
        if g.cell != cell {
            cell = g.cell;
            if let Some(c) = stress.cells.get(cell - 1) {
                out.push_str(&format!(
                    "      ZELLE{}{} QCM\n",
                    int_field(c.number as i64, 2),
                    f_ms(c.area_cm2, 8, 1)
                ));
            }
        }
        if g.connector {
            continue;
        }
        out.push_str(&format!(
            "{}{}{}{}{}{}{}{}{}{}{}{}{}{}{}{}{}\n",
            int_field(g.zone as i64, 3),
            f_ms(g.x1_cm, 6, 1),
            f_ms(g.y1_cm, 6, 1),
            f_ms(g.x2_cm, 6, 1),
            f_ms(g.y2_cm, 6, 1),
            int_field(g.laminate as i64, 4),
            f_ms(g.arc_length_cm, 6, 2),
            f_ms(g.thickness_cm, 6, 2),
            f_ms(g.sigma_start_n_per_cm2, 8, 0),
            f_ms(g.sigma_end_n_per_cm2, 8, 0),
            f_ms(g.tau_shear_start_n_per_cm2, 7, 0),
            f_ms(g.tau_shear_end_n_per_cm2, 7, 0),
            f_ms(g.tau_torsion_n_per_cm2, 7, 0),
            f_ms_or_marker(g.utilization_start, 7, 3),
            int_field(g.load_case_start as i64, 4),
            f_ms_or_marker(g.utilization_end, 7, 3),
            int_field(g.load_case_end as i64, 4)
        ));
    }
    if input.mode == SectionMode::Vertical {
        // vertical fuselage run: no load-case loop, no DESIGN table
        return out;
    }
    out.push_str("0DESIGN LOADCASE    J      JN      JT\n");
    for d in &stress.design_load_cases {
        out.push_str(&format!(
            "{}{}{}{}\n",
            int_field(d.load_case as i64, 15),
            f_ms(d.utilization, 8, 3),
            f_ms(d.utilization_normal, 8, 3),
            f_ms(d.utilization_shear, 8, 3)
        ));
    }
    out.push_str(&format!(
        "   MAXIMUM SAFETY FACTOR{} FROM LOADCASE{}\n",
        f_ms_or_marker(stress.end_max_utilization, 6, 3),
        int_field(stress.end_max_utilization_load_case as i64, 4)
    ));
    out
}

/// Additional printout of option `*T` (between CHECK Q and the station
/// header): TORSION, per cell a header and the segments with torsion flow
/// ST, zone flow SS, TAU = ST/H; then QUERKRAFT-BELASTUNG with the shear
/// flows from Q per segment. Connectors (laminate 21) are printed here.
/// Column J: in the 1st part the zone within the cell, in the 2nd part the
/// running zone.
pub fn torsion_block(out: &mut String, st: &SectionStation) {
    let Ok(sol) = &st.result else { return };
    let (input, stress) = (&st.input, &sol.stress);
    let torsion = &stress.torsion;
    let cell_rhs = |c: usize| stress.cell_shear_rhs.get(c).copied().unwrap_or(0.0);
    out.push_str(&format!(
        "0TORSION{} DEG./M, TM={} M*N, MASS{} KG/M, Y={} M\n",
        f_ms(torsion.twist_deg_per_m, 9, 5),
        f_ms(input.torsion_moment_n_m, 8, 1),
        f_ms(torsion.mass_kg_per_m, 8, 3),
        f_ms(input.y_m, 5, 2)
    ));
    out.push_str("0 I J ST(N/CM) SS(N/CM) F(QCM) TAU(N/QCM) H(CM) A(CM) G(N/QCM) GAMMA(G/CCM)\n");
    let (mut cell, mut first) = (0usize, 0usize);
    for g in &stress.segments {
        if g.cell != cell {
            cell = g.cell;
            first = g.zone;
            let area = stress.cells.get(cell - 1).map_or(0.0, |c| c.area_cm2);
            out.push_str(&format!(
                "{}{}  RESEI={}\n",
                int_field(cell as i64, 3),
                f_ms(-area, 27, 2),
                f_ms(cell_rhs(cell), 12, 8)
            ));
        }
        let closing = stress
            .zone_closing_flow_n_per_cm
            .get(g.zone)
            .copied()
            .unwrap_or(0.0);
        out.push_str(&format!(
            "{}{}{}{}{}{}{}{}{}{}{}{}\n",
            int_field((g.zone + 1 - first) as i64, 5),
            f_ms(g.torsion_flow_n_per_cm, 9, 2),
            f_ms(closing, 12, 6),
            f_ms(g.tau_torsion_n_per_cm2, 13, 2),
            f_ms(g.thickness_cm, 7, 3),
            f_ms(g.arc_length_cm, 7, 2),
            f_ms(g.shear_modulus_n_per_cm2, 11, 0),
            f_ms(g.density_g_per_cm3, 7, 2),
            f_ms(g.x1_cm, 7, 2),
            f_ms(g.y1_cm, 7, 2),
            f_ms(g.x2_cm, 7, 2),
            f_ms(g.y2_cm, 7, 2)
        ));
    }
    out.push_str(&format!(
        "0QUERKRAFT-BELASTUNG, Q={} N\n",
        f_ms(input.shear_force_n, 6, 0)
    ));
    out.push_str("  I F(QCM) J  S1(N/CM) S2(N/CM) TAU1(N/QCM) TAU2(N/QCM) H(CM)  A(CM)\n");
    cell = 0;
    for g in &stress.segments {
        if g.cell != cell {
            cell = g.cell;
            let area = stress.cells.get(cell - 1).map_or(0.0, |c| c.area_cm2);
            out.push_str(&format!(
                "{}{}        RESEI={}\n",
                int_field(cell as i64, 3),
                f_ms(-area, 8, 1),
                f_ms(cell_rhs(cell), 12, 8)
            ));
        }
        out.push_str(&format!(
            "{}{}{}{}{}{}{}\n",
            int_field(g.zone as i64, 12),
            f_ms(g.shear_flow_start_n_per_cm, 10, 4),
            f_ms(g.shear_flow_end_n_per_cm, 10, 4),
            f_ms(g.tau_shear_start_n_per_cm2, 11, 4),
            f_ms(g.tau_shear_end_n_per_cm2, 11, 4),
            f_ms(g.thickness_cm, 7, 3),
            f_ms(g.arc_length_cm, 7, 2)
        ));
    }
}

/// RULA header (first RULA card; `X(N)` sic).
pub fn rula_header() -> String {
    "0FUSELAGE LOADCASE SUMMARY. EACH LINE MAKES TWO LOADCASES WHICH ARE SUPERPOSED\n \
     NO.   LOADCASE                              FV(N) AT X(M)   FH(N) AT X(N)  MD(M*N)\n"
        .to_string()
}

/// RULA line (format I5,1X,A35,F9.1,F7.3,F9.1,F7.3,F9.1) with the number of
/// the second (horizontal) load case.
pub fn rula_line(card: &RulaCard) -> String {
    format!(
        "{} {}{}{}{}{}{}\n",
        int_field(card.load_case_horizontal as i64, 5),
        card.title,
        f_ms(card.force_vertical_n, 9, 1),
        f_ms(card.force_vertical_x_m, 7, 3),
        f_ms(card.force_horizontal_n, 9, 1),
        f_ms(card.force_horizontal_x_m, 7, 3),
        f_ms(card.torsion_moment_n_m, 9, 1)
    )
}

/// Header of the RUPL block after a RULA line (extension of the card
/// format).
const RUPL_HEADER: &str =
    "       PUNKTLASTEN (RUPL)    X(M)      FV(N)      FH(N)    MD(M*N)  XE(M)\n";

/// RUPL point loads of a RULA card (empty without RUPL cards): one row per
/// load after the RULA line.
pub fn rupl_block(loads: &[FuselagePointLoad]) -> String {
    if loads.is_empty() {
        return String::new();
    }
    let mut out = RUPL_HEADER.to_string();
    for load in loads {
        out.push_str(&format!(
            "                          {}{}{}{}{}\n",
            f_ms(load.x_m, 7, 3),
            f_ms(load.vertical_force_n, 11, 1),
            f_ms(load.horizontal_force_n, 11, 1),
            f_ms(load.torsion_moment_n_m, 11, 1),
            f_ms(load.clamp_x_m, 7, 3)
        ));
    }
    out
}

/// Printout of a RUMP card: header and the two station blocks (vertical
/// without DESIGN table, horizontal).
pub fn rump_block(rump: &RumpResult) -> String {
    let card = &rump.card;
    let mut out = format!(
        "0FUSELAGE SECTION A={}M H0={}M S0={}M HU={}M SU={}M{} PTS\n",
        f_ms(rump.half_width_m, 6, 3),
        f_ms(card.height_upper_m, 6, 3),
        f_ms(card.shape_upper_m, 6, 3),
        f_ms(card.height_lower_m, 6, 3),
        f_ms(card.shape_lower_m, 6, 3),
        int_field(card.point_count as i64, 5)
    );
    out.push_str(&station_block(&rump.vertical));
    out.push_str(&station_block(&rump.horizontal));
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ms_format() {
        assert_eq!(f_ms(0.292, 7, 3), "   .292");
        assert_eq!(f_ms(-0.004, 8, 3), "   -.004");
        assert_eq!(f_ms(25.04, 6, 1), "  25.0");
        assert_eq!(f_ms(-495.2, 8, 0), "   -495.");
        assert_eq!(f_ms(0.0, 5, 2), "  .00");
        assert_eq!(f_ms(-0.001, 7, 2), "    .00");
        assert_eq!(f_ms(-0.2, 8, 0), "      0.");
    }
}
