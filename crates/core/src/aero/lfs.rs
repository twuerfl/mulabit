//! lfs -- LFS (V-n envelope) and LAKO (load-case collective) as in the original MULABIT program.
//!
//! Follows the original program (LAKO and LFS card handlers, envelope,
//! collective loop; every case runs through the same load-case routine as a
//! LAST card). Corrected against an earlier Python prototype: single-precision
//! constants, initial DATA tables in single precision, overflow of the LAKO
//! tables (T2 -> T -> LFS word 8), reading the tables from column 6 for a
//! single-set LAKO, title line (READ after LAKO), text groups, tail
//! correction flag = 0 for an antisymmetric distribution, values left over
//! under LFS rules ([`EnvelopeCarryOver`]).
//!
//! The load assumptions (tables, gusts, speed rules) come from the chosen
//! profile [`crate::aero::regulation`] (LFS 1966 / LFSM 1973, Doku Wilser
//! p. 11-15); the original's test |T(6) - 3.5| < 1e-5 is replaced by the
//! explicit choice.
//!
//! No reference listing: everything UNVERIFIED by a run.

use crate::aero::regulation::{self as reg, Regulation, Rules};
use crate::consts::KMH_PER_MS;
use crate::params::Params;
pub use crate::params::LFS_LOAD_FACTOR_COUNT;

/// Maximum number of entries of the LAKO list [-]. Array size of the
/// original (a longer list is rejected with `WRONG LINE`, as in the
/// original's LAKO handler). Raising it only allows longer collectives.
pub const MAX_LAKO_ENTRIES: usize = 150;

/// Smallest LAKO end mark [-]: a list entry >= 997 ends the LAKO list
/// (manual Wilser p. 14: 997 FAR, 998 LFSM, 999 own tables). Card-format
/// rule of the original, not a tuning value.
pub const LAKO_END_MARK_MIN: i64 = 997;
/// LAKO end mark "own tables" [-]: two load-factor tables T (utility) and
/// T2 (acrobatic) follow on the card (manual p. 14). Also the value a
/// missing list entry is read as, so that an unterminated list ends.
pub const LAKO_END_MARK_OWN_TABLES: i64 = 999;

/// Number of gust load-factor slots d = c - 12 = 1..8 (case codes
/// c = 13..20) [-]. Layout of the original's gust table; codes > 20 are
/// reported and get n = 0.
pub const GUST_SLOT_COUNT: usize = 8;
/// Largest LAKO V index j of the speed table (1 V_D .. 8 2V_S) [-]. Layout
/// of the original's speed table; larger indices are reported and get
/// V = 0.
pub const MAX_SPEED_INDEX: usize = 8;

/// Load factor table area as one array, so that an overflow acts as in the
/// original: `[0..12]` = T2 (acrobatic), `[12..24]` = T (utility), `[24]` =
/// LFS word 8 (c_amax with flaps). Behind it the original has BALL set 2 --
/// that is NOT written (diagnostic only).
pub type LoadFactorTables = [f64; 2 * LFS_LOAD_FACTOR_COUNT + 1];
/// Start index of table T2 (acrobatic) in [`LoadFactorTables`].
pub const ACROBATIC_OFFSET: usize = 0;
/// Start index of table T (utility) in [`LoadFactorTables`] (T2 has
/// [`LFS_LOAD_FACTOR_COUNT`] entries).
pub const UTILITY_OFFSET: usize = LFS_LOAD_FACTOR_COUNT;
/// Index of LFS word 8 = c_amax with flaps (for V_S0) in
/// [`LoadFactorTables`], directly behind table T.
pub const FLAP_CA_MAX_INDEX: usize = 2 * LFS_LOAD_FACTOR_COUNT;

/// Load the tables of a profile into the table area (U -> T, A -> T2; the
/// flap c_amax stays).
pub fn load_tables(tables: &mut LoadFactorTables, regulation: &Regulation) {
    tables[UTILITY_OFFSET..UTILITY_OFFSET + LFS_LOAD_FACTOR_COUNT]
        .copy_from_slice(&regulation.table(reg::Category::Utility));
    tables[ACROBATIC_OFFSET..ACROBATIC_OFFSET + LFS_LOAD_FACTOR_COUNT]
        .copy_from_slice(&regulation.table(reg::Category::Acrobatic));
}

/// Initial table area of a profile (at the start of a run: the LFS tables).
pub fn default_tables(regulation: &Regulation) -> LoadFactorTables {
    let mut tables = [0.0; 2 * LFS_LOAD_FACTOR_COUNT + 1];
    load_tables(&mut tables, regulation);
    tables
}

/// Input of the envelope. Weights in N.
#[derive(Clone, Copy, Debug, Default)]
pub struct EnvelopeInput {
    /// LFS word 1: maximum lift coefficient c_amax
    pub ca_max: f64,
    /// LFS word 2: minimum drag coefficient c_wmin (for V_D)
    pub cw_min: f64,
    /// LFS words 3-5: speeds V1, V2, V3 [km/h] (meaning per regulation, see
    /// [`crate::aero::regulation`])
    pub v1_kmh: f64,
    pub v2_kmh: f64,
    pub v3_kmh: f64,
    /// LFS word 6 MUK (IFIX): acrobatic (table T2) instead of utility (T)
    pub acrobatic: bool,
    /// LFS word 7 MABAL (IFIX): ballast marker (> 0: ballast on)
    pub ballast_marker: i64,
    /// flight weight W [N] (without ballast)
    pub weight_n: f64,
    /// non-lifting weight W_ntr [N] (without ballast)
    pub non_lifting_weight_n: f64,
    /// ballast weight [N]
    pub ballast_weight_n: f64,
    /// wing area S [m^2]
    pub wing_area_m2: f64,
    /// half span b/2 [m]
    pub half_span_m: f64,
    /// lift slope dCA/dalpha [1/rad]
    pub lift_slope_per_rad: f64,
}

/// Values that the original does NOT set under LFS rules (V_E and the gust
/// load factor of code 20) and that therefore stay from an earlier LFSM run.
#[derive(Clone, Copy, Debug, Default)]
pub struct EnvelopeCarryOver {
    /// V_E [km/h]
    pub v_e_kmh: f64,
    /// gust load factor of code 20
    pub n_code20: f64,
}

/// Result of the envelope.
#[derive(Clone, Copy, Debug, Default)]
pub struct Envelope {
    /// applied calculation rules
    pub rules: Rules,
    /// identifier of the profile ([`Regulation::id`])
    pub regulation: &'static str,
    /// tables from the LAKO card (end mark 999) instead of profile tables
    pub custom_tables: bool,
    /// stall speed V_S [km/h]
    pub v_s_kmh: f64,
    /// V_S0: stall speed with c_amax(flap) (LFS word 8) [km/h]
    pub v_s0_kmh: f64,
    /// flap speed V_F [km/h]
    pub v_f_kmh: f64,
    /// manoeuvre speed V_A [km/h] (LFS: max(V_A, V3))
    pub v_a_kmh: f64,
    /// dive speed V_D [km/h]
    pub v_d_kmh: f64,
    /// mass ratio mu = 2 (W/S) / (rho g l a) with l = S/(2 b2)
    pub mass_ratio: f64,
    /// Pratt gust alleviation factor k_g
    pub gust_alleviation: f64,
    /// gust slope k = dn per km/h at U = 10 m/s [1/(km/h)]
    pub gust_slope_per_kmh: f64,
    /// speed table by LAKO V index j = 0..8 [km/h] (j=1 V_D, 2 V_A resp.
    /// V_M, 3 V_T|V_M, 4 V_W|V_B, 5 V_F, 6 -|V_E, 7 V_S, 8 2V_S; names per
    /// profile: [`Regulation::speed`]). Index 0 holds dCA/dalpha [1/rad] as
    /// in the original's table (a LAKO V index 0 reads it as a speed).
    pub speeds_by_index: [f64; MAX_SPEED_INDEX + 1],
    /// gust load factors by slot d = c-12 = 1..8 (case codes c = 13..20);
    /// slot 0 holds V_S [km/h] as in the original (names: [`Regulation::gust`])
    pub gust_load_factors: [f64; GUST_SLOT_COUNT + 1],
}

/// Envelope, operation by operation as in the original (its 80-bit
/// floating-point intermediates are not reproduced). The regulation is given explicitly
/// (instead of the original's test |T(6) - 3.5| < 1e-5). Under LFSM it changes
/// T(9), T(10), T2(9), T2(10).
///
/// ```text
/// V_S = sqrt(2 W / (rho S c_amax)) * 3.6,   V_S0 = sqrt(c_amax / c_amax,flap) V_S
/// V_F = max(f1 V_S, f2 V_S0),               V_A = sqrt(n(2)) V_S
/// mu  = 4 W b2 / (rho S^2 a g),             k   = rho S a k_g (25/18) / W
/// n   = base +- (tow term + k V |U|/10)     per gust case
/// ```
pub fn envelope(
    input: &EnvelopeInput,
    params: &Params,
    regulation: &Regulation,
    tables: &mut LoadFactorTables,
    carry_over: &mut EnvelopeCarryOver,
) -> Envelope {
    let (rho, gravity) = (
        params.model.air_density_kg_per_m3(),
        params.model.gravity_m_per_s2,
    );
    let utility = |tables: &LoadFactorTables, i: usize| tables[UTILITY_OFFSET + i];
    let acrobatic = |tables: &LoadFactorTables, i: usize| tables[ACROBATIC_OFFSET + i];
    let lfsm = regulation.rules == Rules::Lfsm;
    let (mut weight, mut non_lifting_weight) = (input.weight_n, input.non_lifting_weight_n);
    if input.ballast_marker > 0 {
        weight = input.ballast_weight_n + weight; // only marker > 0 (as LAST)
        non_lifting_weight = input.ballast_weight_n + non_lifting_weight;
    }
    let (ca_max, cw_min) = (input.ca_max, input.cw_min);
    let (v1, v2, v3) = (input.v1_kmh, input.v2_kmh, input.v3_kmh);
    let mass_kg = weight / gravity;
    let v_s = (weight * 2.0 / (rho * input.wing_area_m2 * ca_max)).sqrt() * KMH_PER_MS;
    let mut v_s0 = 0.0;
    if tables[FLAP_CA_MAX_INDEX] != 0.0 {
        v_s0 = (ca_max / tables[FLAP_CA_MAX_INDEX]).sqrt() * v_s;
    }
    let [stall_factor, flap_stall_factor] = regulation.vf_factors;
    let v_f = (v_s * stall_factor).max(v_s0 * flap_stall_factor);
    // n(2) "pull-up at V_M" of the category
    let n_pull_up = if input.acrobatic {
        acrobatic(tables, 1)
    } else {
        utility(tables, 1)
    };
    let mut v_a = n_pull_up.sqrt() * v_s;
    let (v_index3, v_index4);
    if lfsm {
        v_index3 = v_a.max(v3); // V_M
        v_index4 = v1.max(v_index3); // V_B
        let [manoeuvre_factor, stall_factor_e] = regulation.ve_factors;
        carry_over.v_e_kmh = (v_a * manoeuvre_factor).max(v_s * stall_factor_e);
    // V_E
    } else {
        if v3 > v_a {
            v_a = v3; // V_M = max(V_A, V3)
        }
        v_index3 = if v2 > v_a { v_a } else { v2 }; // V_T = min(V2, V_M)
        v_index4 = v1; // V_W
    }
    let mass_ratio = weight * input.half_span_m * 4.0
        / (rho * input.wing_area_m2 * input.wing_area_m2 * input.lift_slope_per_rad * gravity);
    let gust_alleviation = reg::gust_alleviation(mass_ratio);
    let v_d = if input.acrobatic {
        reg::vd_acrobatic(mass_kg, input.wing_area_m2)
    } else {
        reg::vd_utility(mass_kg, input.wing_area_m2, cw_min)
    };
    let gust_slope = rho
        * input.wing_area_m2
        * input.lift_slope_per_rad
        * gust_alleviation
        * reg::GUST_SLOPE_REF
        / weight;
    let speeds = [
        input.lift_slope_per_rad,
        v_d,
        v_a,
        v_index3,
        v_index4,
        v_f,
        carry_over.v_e_kmh,
        v_s,
        v_s + v_s,
    ];
    let mut gust_n = [0.0f64; GUST_SLOT_COUNT + 1];
    gust_n[0] = v_s;
    gust_n[GUST_SLOT_COUNT] = carry_over.n_code20; // LFS: undefined, the original leaves the old value
    for gust in regulation.gusts {
        let slot = gust.code - LFS_LOAD_FACTOR_COUNT;
        let tow_term = if gust.tow_term {
            weight * reg::TOW_TERM_WEIGHT_FACTOR / non_lifting_weight
        } else {
            0.0
        };
        let increment = tow_term
            + gust_slope * speeds[gust.v_index] * (gust.u_m_per_s.abs() / reg::GUST_U_REF_M_PER_S);
        gust_n[slot] = if gust.u_m_per_s < 0.0 {
            gust.base - increment
        } else {
            gust.base + increment
        };
    }
    if lfsm {
        carry_over.n_code20 = gust_n[GUST_SLOT_COUNT];
        // T(9)/T(10) "camber flap at V_E": linear between V_M and V_D
        let fraction = (carry_over.v_e_kmh - v_index3) / (v_d - v_index3);
        tables[UTILITY_OFFSET + 8] =
            (utility(tables, 2) - utility(tables, 1)) * fraction + utility(tables, 1);
        tables[UTILITY_OFFSET + 9] =
            (utility(tables, 3) - utility(tables, 4)) * fraction + utility(tables, 4);
        tables[ACROBATIC_OFFSET + 8] =
            (acrobatic(tables, 2) - acrobatic(tables, 1)) * fraction + acrobatic(tables, 1);
        tables[ACROBATIC_OFFSET + 9] =
            (acrobatic(tables, 3) - acrobatic(tables, 4)) * fraction + acrobatic(tables, 4);
    }
    Envelope {
        rules: regulation.rules,
        regulation: regulation.id,
        custom_tables: false,
        v_s_kmh: v_s,
        v_s0_kmh: v_s0,
        v_f_kmh: v_f,
        v_a_kmh: v_a,
        v_d_kmh: v_d,
        mass_ratio,
        gust_alleviation,
        gust_slope_per_kmh: gust_slope,
        speeds_by_index: speeds,
        gust_load_factors: gust_n,
    }
}

/// One load case of the collective (input of the LAST load-case routine).
#[derive(Clone, Debug, PartialEq)]
pub struct CollectiveCase {
    /// load case code c (1..12 manoeuvres, 13..20 gusts)
    pub code: i64,
    /// load factor n
    pub load_factor: f64,
    /// flight speed [km/h]
    pub speed_kmh: f64,
    /// distributions A(1..) (A(1) = 2 fixed)
    pub distributions: Vec<i64>,
    /// apply the tail correction: true for c <= 12, false for gusts and as
    /// soon as a listed distribution is antisymmetric (> m_s)
    pub tail_correction: bool,
    /// title buffer (35 characters) at the time of the case
    pub title: Vec<u8>,
    /// notes (index outside the tables etc.)
    pub notes: Vec<String>,
}

/// Collective loop over the LAKO list. `title` is the title buffer (changed
/// by text groups, the change persists), `text` the line read after LAKO
/// (80 characters), `symmetric_count` the number of symmetric distributions
/// m_s.
///
/// List format: a text group `(-c, a, b)` (c <= 0) copies TEXT(j) to
/// TITLE(j+b-c) for j = c..a and blanks the title up to column 35; a case
/// group `c, j, d1, d2, ..., -dk` gives the case code c, the V index j and
/// the extra distributions (the negative entry ends the group).
pub fn collective(
    lako_list: &[i64],
    envelope: &Envelope,
    tables: &LoadFactorTables,
    acrobatic: bool,
    symmetric_count: usize,
    title: &mut [u8],
    text: &[u8],
) -> Vec<CollectiveCase> {
    let mut out = Vec::new();
    let entry = |i: usize| -> i64 {
        lako_list
            .get(i)
            .copied()
            .unwrap_or(LAKO_END_MARK_OWN_TABLES)
    };
    let mut i = 0usize;
    loop {
        let code = entry(i);
        if code >= LAKO_END_MARK_MIN {
            break;
        }
        if code <= 0 {
            // text group (-c, a, b): TITLE(j+b-c) = TEXT(j), j = c..a,
            // then blanks up to column 35
            let (first, last, dest) = (-code, entry(i + 1), entry(i + 2));
            let mut j = first;
            while j <= last {
                let title_col = j + dest - first;
                let ch = if j >= 1 {
                    text.get((j - 1) as usize).copied().unwrap_or(b' ')
                } else {
                    b' '
                };
                if title_col >= 1 && (title_col as usize) <= title.len() {
                    title[(title_col - 1) as usize] = ch;
                }
                j += 1;
            }
            let mut col = last + dest - first + 1;
            while col <= title.len() as i64 {
                if col >= 1 {
                    title[(col - 1) as usize] = b' ';
                }
                col += 1;
            }
            i += 3;
            continue;
        }
        let mut notes = Vec::new();
        let gust_slot = code - LFS_LOAD_FACTOR_COUNT as i64;
        let (load_factor, mut tail_correction) = if gust_slot <= 0 {
            let offset = if acrobatic {
                ACROBATIC_OFFSET
            } else {
                UTILITY_OFFSET
            };
            (tables[offset + (code - 1) as usize], true)
        } else if gust_slot <= GUST_SLOT_COUNT as i64 {
            (envelope.gust_load_factors[gust_slot as usize], false)
        } else {
            notes.push(format!(
                "LAKO: Code {code} > 20 -- Originalprogramm liest hinter der Boentabelle (nicht nachgebildet, n=0)"
            ));
            (0.0, false)
        };
        i += 1;
        let mut distributions = vec![2i64];
        let mut speed = 0.0;
        let mut position = 1usize;
        loop {
            let value = entry(i);
            let index = value.abs();
            if position == 1 {
                if index <= MAX_SPEED_INDEX as i64 {
                    speed = envelope.speeds_by_index[index as usize];
                } else {
                    notes.push(format!(
                        "LAKO: V-Index {index} > 8 (nicht nachgebildet, V=0)"
                    ));
                }
            } else {
                distributions.push(index);
                if index as usize > symmetric_count {
                    tail_correction = false;
                }
            }
            i += 1;
            if value < 0 || i > lako_list.len() {
                break; // end of group (or end of list without a negative entry)
            }
            position += 1;
        }
        out.push(CollectiveCase {
            code,
            load_factor,
            speed_kmh: speed,
            distributions,
            tail_correction,
            title: title.to_vec(),
            notes,
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::ORIGINAL_AIR_DENSITY_KG_PER_M3;

    /// Reference: the envelope before the switch to profiles (constants as
    /// literals on purpose: this frozen copy is the independent reference,
    /// special-case flag = LFSM). The profile version must be bit-identical
    /// (LFS/LFSM, utility/acrobatic).
    fn envelope_old(
        input: &EnvelopeInput,
        prm: &Params,
        flag: bool,
        tables: &mut LoadFactorTables,
        carry_over: &mut EnvelopeCarryOver,
    ) -> (Envelope, [f64; 9]) {
        let (rho, gacc) = (
            prm.model.air_density_kg_per_m3(),
            prm.model.gravity_m_per_s2,
        );
        let utility = |tables: &LoadFactorTables, i: usize| tables[UTILITY_OFFSET + i];
        let acrobatic = |tables: &LoadFactorTables, i: usize| tables[ACROBATIC_OFFSET + i];
        let (mut weight, mut non_lifting) = (input.weight_n, input.non_lifting_weight_n);
        if input.ballast_marker > 0 {
            weight = input.ballast_weight_n + weight;
            non_lifting = input.ballast_weight_n + non_lifting;
        }
        let (ca, cw, x3, x4, x5) = (
            input.ca_max,
            input.cw_min,
            input.v1_kmh,
            input.v2_kmh,
            input.v3_kmh,
        );
        let (area, lift_slope) = (input.wing_area_m2, input.lift_slope_per_rad);
        let mass = weight / gacc;
        let vs = (weight * 2.0 / (rho * area * ca)).sqrt() * KMH_PER_MS;
        let mut vsn = 0.0;
        if tables[FLAP_CA_MAX_INDEX] != 0.0 {
            vsn = (ca / tables[FLAP_CA_MAX_INDEX]).sqrt() * vs;
        }
        let [f1, f2] = if flag { [1.4, 2.0] } else { [1.7, 2.2] };
        let vf = (vs * f1).max(vsn * f2);
        let n1 = if input.acrobatic {
            acrobatic(tables, 1)
        } else {
            utility(tables, 1)
        };
        let mut va = n1.sqrt() * vs;
        let (v_index3, v_index4, v_t);
        if flag {
            v_index3 = va.max(x5);
            v_index4 = x3.max(v_index3);
            carry_over.v_e_kmh = (va * 1.05).max(vs * 2.75);
            v_t = 0.0;
        } else {
            if x5 > va {
                va = x5;
            }
            v_t = if x4 > va { va } else { x4 };
            v_index3 = v_t;
            v_index4 = x3;
        }
        let mu = weight * input.half_span_m * 4.0 / (rho * area * area * lift_slope * gacc);
        let kg = mu * 0.88 / (mu + 5.3);
        let mut vd = (mass / (area * cw)).powf(1.0 / 3.0) * 18.0;
        if input.acrobatic {
            vd = mass * 3.5 / area + 200.0;
        }
        let slope = rho * area * lift_slope * kg * (25.0 / 18.0) / weight;
        let mut gust_n = [0.0f64; 9];
        gust_n[0] = vs;
        let inc = slope * vd;
        gust_n[1] = inc + 1.0;
        gust_n[2] = 1.0 - inc;
        let inc = weight * 0.5 / non_lifting + slope * v_t;
        gust_n[3] = inc + 1.0;
        gust_n[4] = 1.0 - inc;
        gust_n[5] = x3 * slope + 2.0;
        let inc = slope * vf;
        gust_n[6] = inc + 1.0;
        gust_n[7] = 1.0 - inc;
        gust_n[8] = carry_over.n_code20;
        if flag {
            let gs = [0.75, 1.5, 0.75, 0.75];
            let inc = slope * vd * gs[0];
            gust_n[1] = inc + 1.0;
            gust_n[2] = 1.0 - inc;
            let inc = v_index4 * slope * gs[1];
            gust_n[3] = inc + 1.0;
            gust_n[4] = 1.0 - inc;
            let inc = slope * vf * gs[2];
            gust_n[5] = inc + 1.0;
            gust_n[6] = 1.0 - inc;
            let inc = carry_over.v_e_kmh * slope * gs[3];
            gust_n[7] = inc + 1.0;
            gust_n[8] = 1.0 - inc;
            carry_over.n_code20 = gust_n[8];
            let fraction = (carry_over.v_e_kmh - v_index3) / (vd - v_index3);
            tables[UTILITY_OFFSET + 8] =
                (utility(tables, 2) - utility(tables, 1)) * fraction + utility(tables, 1);
            tables[UTILITY_OFFSET + 9] =
                (utility(tables, 3) - utility(tables, 4)) * fraction + utility(tables, 4);
            tables[ACROBATIC_OFFSET + 8] =
                (acrobatic(tables, 2) - acrobatic(tables, 1)) * fraction + acrobatic(tables, 1);
            tables[ACROBATIC_OFFSET + 9] =
                (acrobatic(tables, 3) - acrobatic(tables, 4)) * fraction + acrobatic(tables, 4);
        }
        let speeds = [
            lift_slope,
            vd,
            va,
            v_index3,
            v_index4,
            vf,
            carry_over.v_e_kmh,
            vs,
            vs + vs,
        ];
        (
            Envelope {
                v_s_kmh: vs,
                v_s0_kmh: vsn,
                v_f_kmh: vf,
                v_a_kmh: va,
                v_d_kmh: vd,
                mass_ratio: mu,
                gust_alleviation: kg,
                gust_slope_per_kmh: slope,
                speeds_by_index: speeds,
                gust_load_factors: gust_n,
                ..Default::default()
            },
            speeds,
        )
    }

    #[test]
    fn envelope_profiles_bitwise_as_before() {
        let mut prm = Params::default();
        prm.model.air_density_override_kg_per_m3 = Some(ORIGINAL_AIR_DENSITY_KG_PER_M3);
        let gravity = prm.model.gravity_m_per_s2;
        for r in [&reg::LFS, &reg::LFSM] {
            for acrobatic in [false, true] {
                for ballast_marker in [0, 1] {
                    let input = EnvelopeInput {
                        ca_max: 1.6,
                        cw_min: 0.00398,
                        v1_kmh: 444.5,
                        v2_kmh: 283.4,
                        v3_kmh: 250.0,
                        acrobatic,
                        ballast_marker,
                        weight_n: 2385.0 * gravity,
                        non_lifting_weight_n: 2085.0 * gravity,
                        ballast_weight_n: 300.0 * gravity,
                        wing_area_m2: 20.4,
                        half_span_m: 6.5,
                        lift_slope_per_rad: 4.8,
                    };
                    let mut tables = default_tables(r);
                    tables[FLAP_CA_MAX_INDEX] = 2.1;
                    let mut tables_old = tables;
                    // values left over from an earlier run
                    let mut carry_over = EnvelopeCarryOver {
                        v_e_kmh: 301.0,
                        n_code20: -0.7,
                    };
                    let mut carry_over_old = carry_over;
                    let new = envelope(&input, &prm, r, &mut tables, &mut carry_over);
                    let (old, _) = envelope_old(
                        &input,
                        &prm,
                        r.rules == Rules::Lfsm,
                        &mut tables_old,
                        &mut carry_over_old,
                    );
                    let what = format!("{} acro={acrobatic} mb={ballast_marker}", r.id);
                    let bits = |a: &[f64], b: &[f64]| {
                        a.iter().zip(b).all(|(x, y)| x.to_bits() == y.to_bits())
                    };
                    assert!(
                        bits(&new.speeds_by_index, &old.speeds_by_index),
                        "{what}: V {:?} {:?}",
                        new.speeds_by_index,
                        old.speeds_by_index
                    );
                    assert!(
                        bits(&new.gust_load_factors, &old.gust_load_factors),
                        "{what}: n {:?} {:?}",
                        new.gust_load_factors,
                        old.gust_load_factors
                    );
                    let scalars = |e: &Envelope| {
                        [
                            e.v_s_kmh,
                            e.v_s0_kmh,
                            e.v_f_kmh,
                            e.v_a_kmh,
                            e.v_d_kmh,
                            e.mass_ratio,
                            e.gust_alleviation,
                            e.gust_slope_per_kmh,
                        ]
                    };
                    assert!(bits(&scalars(&new), &scalars(&old)), "{what}");
                    assert!(bits(&tables, &tables_old), "{what}: tables");
                    assert_eq!(
                        (carry_over.v_e_kmh.to_bits(), carry_over.n_code20.to_bits()),
                        (
                            carry_over_old.v_e_kmh.to_bits(),
                            carry_over_old.n_code20.to_bits()
                        )
                    );
                }
            }
        }
    }

    #[test]
    fn collective_groups_and_text() {
        let env = Envelope {
            speeds_by_index: [0.0, 556.0, 283.4, 3.0, 444.5, 5.0, 6.0, 7.0, 8.0],
            gust_load_factors: [0.0, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7, 1.8],
            ..Default::default()
        };
        let tables = default_tables(&reg::LFS);
        let mut title = [b'x'; 35];
        let text = b"ABCDEFGHIJ";
        // text group: columns 2..4 of the text to title column 6, then case
        // c=1 with V index 2 and extra distribution 7 (> m_s=5 -> no tail
        // correction), gust c=14 with V index 1.
        let lako_list = [-2, 4, 6, 1, 2, -7, 14, -1, 999];
        let cases = collective(&lako_list, &env, &tables, false, 5, &mut title, text);
        assert_eq!(cases.len(), 2);
        assert_eq!(&cases[0].title[..8], b"xxxxxBCD");
        assert!(cases[0].title[8..].iter().all(|&c| c == b' '));
        assert_eq!(cases[0].load_factor, reg::LFS.manoeuvres[0].n_utility);
        assert_eq!(cases[0].speed_kmh, 283.4);
        assert_eq!(cases[0].distributions, vec![2, 7]);
        assert!(!cases[0].tail_correction);
        assert_eq!(cases[1].load_factor, 1.2);
        assert_eq!(cases[1].speed_kmh, 556.0);
        assert!(!cases[1].tail_correction);
        assert!(cases[1].title[8..].iter().all(|&c| c == b' '));
    }
}

#[cfg(all(test, proprietary_tests))]
#[path = "../proprietary_tests/lfs.rs"]
mod proprietary_tests;
