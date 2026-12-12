//! BIEG card (manual p. 21): bending and torsion deflection of the wing per
//! load case.
//!
//! Flow in the original program:
//! * after RULA (STRT resets it): `FOR FUSELAGE BIEG-LINE NOT ADMITTED` --
//!   and it computes anyway (DEFECTS F20; the port rejects the card).
//! * every LADA station 1..n needs a computed cross-section station
//!   (bending compliance != 0), otherwise `STUETZSTELLE FEHLT /
//!   BIEGUNGSRECHNUNG UNMOEGLICH, DURCH ...` and the card ends.
//! * table of the design load cases (merged from the DESIGN LOADCASE tables
//!   of all stations).
//! * DLFF from column 6: load-case numbers; empty -> the list (max. 20).
//! * per load case from the root (station 1, clamped) outwards, y in cm,
//!   trapezoidal rule:
//!   kappa = c_B MB 100 [1/cm], phi' = c_T MD / 100 [deg/cm],
//!   w' += (kappa + kappa_old) dy/2, w += (w'_new + w'_old) dy/2 [cm],
//!   phi += (phi' + phi'_old) dy/2 [deg].
//!   c_B = 1/EI (F19), c_T = twist per torsion moment.

use super::listing::f_ms;
use super::station_input::{CutLoads, SectionLoads};
use super::summary::StationStore;
use crate::consts::CM_PER_M;

/// Entry of the list of design load cases.
#[derive(Clone, Debug, PartialEq)]
pub struct DesignEntry {
    pub load_case: usize,
    /// Station y [m] at which J was largest
    pub y_m: f64,
    /// Utilization J
    pub utilization: f64,
}

/// Capacity of the list of design load cases over all stations [entries]:
/// table size of the original (> 20 -> `MORE THAN 20 DESIGN LOADCASES
/// TOTAL`, STOP); the port drops further entries instead of stopping
/// ([`merge_design`] returns false). Larger -> longer BIEG default list
/// than the reference listing.
pub const MAX_DESIGN_TOTAL: usize = 20;

/// Merge the DESIGN entries (load case, J) of one station into the list:
/// same load case -> the larger J (with its y) wins, new load case ->
/// append. Returns false if the capacity is exceeded (original: STOP; port:
/// entry dropped).
pub fn merge_design(list: &mut Vec<DesignEntry>, y: f64, station: &[(usize, f64)]) -> bool {
    let mut ok = true;
    for &(lc, j) in station {
        if let Some(e) = list.iter_mut().find(|e| e.load_case == lc) {
            if e.utilization < j {
                e.utilization = j;
                e.y_m = y;
            }
        } else if list.len() < MAX_DESIGN_TOTAL {
            list.push(DesignEntry {
                load_case: lc,
                y_m: y,
                utilization: j,
            });
        } else {
            ok = false;
        }
    }
    ok
}

/// Row of the deflection table.
#[derive(Clone, Debug, PartialEq)]
pub struct DeflectionRow {
    /// Station y [m]
    pub y_m: f64,
    /// Bending moment MB [N m] and torsion moment MD [N m] of the load case
    pub bending_moment_n_m: f64,
    pub torsion_moment_n_m: f64,
    /// Slope w' [-], deflection w [cm], twist phi [deg]
    pub slope: f64,
    pub deflection_cm: f64,
    pub twist_deg: f64,
}

/// Deflection of one load case.
#[derive(Clone, Debug, PartialEq)]
pub struct DeflectionCase {
    pub load_case: usize,
    pub rows: Vec<DeflectionRow>,
}

/// Result of a BIEG card.
#[derive(Clone, Debug, PartialEq)]
pub struct Deflection {
    /// Line of the card
    pub line: usize,
    /// Printed list of design load cases
    pub design: Vec<DesignEntry>,
    /// Station without cross-section (k, y): card not computed
    pub missing: Option<(usize, f64)>,
    pub cases: Vec<DeflectionCase>,
}

/// Deflection for load case `lc` (loads from [`SectionLoads::per_load_case`]).
pub fn deflection_for_load_case(
    loads: &SectionLoads,
    store: &StationStore,
    lc: usize,
) -> DeflectionCase {
    let station_count = loads.station_count();
    let mut rows = Vec::with_capacity(station_count);
    let zero = CutLoads::default();
    let (mut kappa_prev, mut rate_prev, mut y_prev) = (0.0, 0.0, 0.0);
    let (mut slope, mut deflection_cm, mut twist) = (0.0, 0.0, 0.0);
    for k in 1..=station_count {
        let cut = loads
            .per_load_case
            .get(lc)
            .and_then(|r| r.get(k))
            .unwrap_or(&zero);
        let (mb, md) = (cut.bending_moment_n_m, cut.torsion_moment_n_m);
        let rec = store.get(k);
        let c_bend = rec.map_or(0.0, |r| r.bending_compliance_per_n_cm2);
        let c_twist = rec.map_or(0.0, |r| r.twist_per_torsion_moment);
        let y_cm = loads.y_m[k] * CM_PER_M;
        let kappa = c_bend * mb * CM_PER_M;
        let rate = c_twist * md / CM_PER_M;
        if k > 1 {
            let dy = y_cm - y_prev;
            let s_new = (kappa + kappa_prev) * dy / 2.0 + slope;
            deflection_cm += (s_new + slope) * dy / 2.0;
            slope = s_new;
            twist += (rate + rate_prev) * dy / 2.0;
        }
        rows.push(DeflectionRow {
            y_m: loads.y_m[k],
            bending_moment_n_m: mb,
            torsion_moment_n_m: md,
            slope,
            deflection_cm,
            twist_deg: twist,
        });
        (kappa_prev, rate_prev, y_prev) = (kappa, rate, y_cm);
    }
    DeflectionCase {
        load_case: lc,
        rows,
    }
}

/// Compute BIEG: check the stations, load-case list (`lcs` empty -> the
/// first [`MAX_DESIGN_TOTAL`] design load cases).
pub fn run(
    loads: &SectionLoads,
    store: &StationStore,
    design: &[DesignEntry],
    lcs: &[usize],
    line: usize,
) -> Deflection {
    let station_count = loads.station_count();
    let missing = (1..=station_count)
        .find(|&k| {
            store
                .get(k)
                .is_none_or(|r| r.bending_compliance_per_n_cm2 == 0.0)
        })
        .map(|k| (k, loads.y_m[k]));
    let mut result = Deflection {
        line,
        design: design.to_vec(),
        missing,
        cases: Vec::new(),
    };
    if missing.is_some() || station_count == 0 {
        return result;
    }
    let list: Vec<usize> = if lcs.is_empty() {
        design.iter().map(|e| e.load_case).collect()
    } else {
        lcs.to_vec()
    };
    result.cases = list
        .into_iter()
        .map(|lc| deflection_for_load_case(loads, store, lc))
        .collect();
    result
}

/// BIEG printout as in the original: missing-station error, list of design
/// load cases (I20, F7.2, F7.4), per load case a header and rows (F6.2,
/// F10.0, F10.2, F10.0, F10.2). Bending: F19 (sign independent of the MX
/// envelope). Carriage-control character always `0`.
pub fn deflection_block(deflection: &Deflection) -> String {
    let mut out = String::new();
    if let Some((k, _)) = deflection.missing {
        out += &format!("0DURCHBIEGUNGSRECHNUNG UNMOEGLICH,{k:>3}. STUETZSTELLE FEHLT\n");
        return out;
    }
    out.push_str("0WING DESIGN LOADCASES AT Y     J\n");
    for d in &deflection.design {
        out += &format!(
            " {:>20}{}{}\n",
            d.load_case,
            f_ms(d.y_m, 7, 2),
            f_ms(d.utilization, 7, 4)
        );
    }
    for c in &deflection.cases {
        out += &format!("0DURCHBIEGUNG LASTFALL{:>4}\n", c.load_case);
        out.push_str("   Y(M)   MB(M*N) BIEGUNG(CM) MT(M*N) TORSION(DEG)\n");
        for r in &c.rows {
            out += &format!(
                " {}{}{}{}{}\n",
                f_ms(r.y_m, 6, 2),
                f_ms(r.bending_moment_n_m, 10, 0),
                f_ms(r.deflection_cm, 10, 2),
                f_ms(r.torsion_moment_n_m, 10, 0),
                f_ms(r.twist_deg, 10, 2)
            );
        }
    }
    out
}
