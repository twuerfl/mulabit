//! LSTB -- longitudinal stability: aircraft neutral point, lift
//! coefficients of the horizontal tail and elevator deflections (manual
//! Wilser p. 16, 8, 10).
//!
//! * Every load case with card load factor N = 1 (|N - 1| <= 1e-3), except
//!   the neutral-point case, stores at the end of the load-case routine: CA
//!   of the wing after the tail correction, CA from the card N = aircraft
//!   CA, flap alpha = SUM CA_k / (dCA/dalpha), the current Delta alpha_H and
//!   the centre-of-gravity position in % of the reference chord T(ERS). At
//!   most 25 cases; UMR with geometry and STRT clear the list.
//! * The LSTB card sets F_H (only != 0, also for later tail corrections),
//!   R%, Lambda_H, Delta alpha_H, beta_L, z_L (z_L := 0 for every non-empty
//!   card) and prints the block `LAENGSSTABILITAET, HOEHENRUDERAUSSCHLAEGE.`
//!   with one row per stored case.

use crate::consts::{PERCENT_PER_UNIT, PI, RAD_TO_DEG};
use crate::section::listing::f_ms;

/// Downwash parameter beta_L used when the LSTB card gives none [-].
/// Origin: manual Wilser p. 16 ("Ohne Eingabe ist beta_L = 1.9"), same
/// preset value in the original program. Effect:
/// scales the wing contribution to the downwash factor eps'; a larger
/// value lowers eps' and with it the tail lift slope, the aircraft neutral
/// point and the elevator angles.
pub const BETA_L_DEFAULT: f64 = 1.9;
/// Marker "Delta alpha_H not given" [deg]: value of LADA set 3 word 7 when
/// the set has fewer than 7 words (original program; deviates from the
/// manual Wilser p. 8). Any value below [`DALPHA_H_VALID_MIN_DEG`] works;
/// it must never be a realistic incidence difference.
pub const DALPHA_H_UNSET_DEG: f64 = -20.0;
/// Stored Delta alpha_H below this limit count as "not given" and are
/// replaced by the LSTB card value [deg]. Threshold of the original
/// program; it separates the marker
/// [`DALPHA_H_UNSET_DEG`] from real incidence differences, so it must lie
/// between the marker and any realistic tail setting.
pub const DALPHA_H_VALID_MIN_DEG: f64 = -10.0;
/// A load case is stored for LSTB only if its card load factor satisfies
/// |N - 1| <= this tolerance [-]. Constant of the original program
/// (storage); card values are decimal input with at most a few
/// digits, so it only separates N = 1 from other load factors. Larger
/// values would store manoeuvre cases as trim cases.
pub const LOAD_FACTOR_ONE_TOL: f64 = 1e-3;
/// Maximum number of stored N = 1 cases [-]: storage size of the original
/// program. Further cases are not stored and
/// therefore not listed in the LSTB block.
pub const MAX_CASES: usize = 25;
/// Downwash: divisor 16 of the normalisation pi^2/16 of the tail term
/// [-]. Constant of the downwash formula of the original
/// program (exact in single precision). Part of the empirical downwash model; changing
/// it changes eps' and every LSTB result.
const DOWNWASH_PI2_DIVISOR: f64 = 16.0;
/// Downwash: divisor 24 of the tail-area term k2 [-]. Constant of the original program;
/// empirical, scales the tail influence
/// on eps'.
const DOWNWASH_TAIL_DIVISOR: f64 = 24.0;
/// Downwash: centre 1/2 of the lever-ratio switch (r - 1/2)/(|r - 1/2| +
/// 0.2), r = L_H/(b/2) [-]. Constant of the original program;
/// shifts the lever ratio at which the tail term changes sign.
const DOWNWASH_LEVER_MID: f64 = 0.5;
/// Downwash: softening 0.2 of the lever-ratio switch [-]. Constant of the original program;
/// smaller values make the switch
/// sharper (towards a sign function).
const DOWNWASH_LEVER_SOFTENING: f64 = 0.2;
/// Downwash: reference height 0.9 of the tail height ratio z_L/(b/2)/0.9
/// [-]. Constant of the original program; larger values
/// reduce the decay of the downwash with the tail height.
const DOWNWASH_HEIGHT_DIVISOR: f64 = 0.9;
/// Elevator chord ratio r above which the tail counts as all-moving
/// (effectiveness tau = 1) [-]. Constant of the original program;
/// also guards sqrt(1 - r) at r -> 1. Only decks with R% between
/// this value and 100 % are affected by a change.
const ALL_MOVING_RATIO: f64 = 0.999;
/// Elevator effectiveness tau = (sqrt(r(1-r)) + asin(sqrt r)) * 0.573 [-]:
/// 0.573 = 0.9 * 2/pi, i.e. 90 % of thin-aerofoil theory. Constant of the original program
/// (exact in single precision); the elevator angles scale with 1/tau.
const ELEVATOR_EFFECTIVENESS_FACTOR: f64 = 0.573;

/// One stored load case.
#[derive(Clone, Debug, PartialEq)]
pub struct LstbCase {
    /// load case number (rebuild only)
    pub load_case: usize,
    /// line of the LAST card (rebuild only)
    pub line: usize,
    /// CA of the wing after the tail correction
    pub ca_wing: f64,
    /// CA from the card N (aircraft CA)
    pub ca_total: f64,
    /// flap contribution SUM CA_k / (dCA/dalpha) [rad]
    pub alpha_flap_rad: f64,
    /// Delta alpha_H at calculation time [deg] ([`DALPHA_H_UNSET_DEG`] =
    /// not given)
    pub dalpha_h_deg: f64,
    /// centre of gravity in % T(ERS): (xi_NP - (DXSP + x_NP - x_cg(0))/T(ERS)) * 100
    pub cg_pct_ref_chord: f64,
}

/// Tail data of the LSTB cards (persist between cards).
#[derive(Clone, Debug, PartialEq)]
pub struct LstbData {
    /// elevator chord ratio R [%]
    pub elevator_chord_pct: f64,
    /// tail aspect ratio Lambda_H
    pub tail_aspect_ratio: f64,
    /// current Delta alpha_H [deg] (LADA word 7, LSTB word 4)
    pub dalpha_h_deg: f64,
    /// downwash factor beta_L
    pub beta_l: f64,
    /// height of the tail z_L [m]
    pub z_l_m: f64,
}

impl Default for LstbData {
    fn default() -> Self {
        LstbData {
            elevator_chord_pct: 0.0,
            tail_aspect_ratio: 0.0,
            dalpha_h_deg: DALPHA_H_UNSET_DEG,
            beta_l: BETA_L_DEFAULT,
            z_l_m: 0.0,
        }
    }
}

/// Values from planform, neutral-point case and LADA that LSTB reads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LstbWing {
    /// half span b/2 [m]
    pub half_span_m: f64,
    /// wing aspect ratio Lambda
    pub aspect_ratio: f64,
    /// wing area S [m^2]
    pub wing_area_m2: f64,
    /// lift slope dCA/dalpha [1/rad]
    pub lift_slope_per_rad: f64,
    /// profile neutral point xi_NP [fraction of chord]
    pub neutral_point_chord_frac: f64,
    /// tail arm L_H [m]
    pub tail_arm_m: f64,
    /// tail area F_H [m^2]
    pub tail_area_m2: f64,
    /// neutral-point shift due to the fuselage DXNR [m]
    pub fuselage_np_shift_m: f64,
    /// distance wing neutral point -> tail L_H - (x_NP - x_cg(0)) [m] (in the
    /// original only set after a load case with tail correction; rebuilt
    /// from the current data, DEFECTS F25)
    pub tail_lever_m: f64,
    /// equivalent wing chord T(ERS) [m] (neutral-point case)
    pub ref_chord_m: f64,
}

/// One row of the elevator deflection table.
#[derive(Clone, Debug, PartialEq)]
pub struct LstbRow {
    pub case: LstbCase,
    /// CA of the horizontal tail
    pub ca_tail: f64,
    /// elevator deflection eta [deg]
    pub elevator_deg: f64,
    /// Delta alpha_H used [deg]
    pub dalpha_h_deg: f64,
}

/// Result of one LSTB card.
#[derive(Clone, Debug, PartialEq)]
pub struct LstbResult {
    pub line: usize,
    pub data: LstbData,
    pub wing: LstbWing,
    /// downwash factor 1 - d eps/d alpha
    pub downwash_factor: f64,
    /// elevator effectiveness d alpha/d eta
    pub elevator_effectiveness: f64,
    /// lift slope of the tail a_H [1/rad]
    pub tail_lift_slope_per_rad: f64,
    /// lift slope of the aircraft per wing area [1/rad]
    pub aircraft_lift_slope_per_rad: f64,
    /// tail volume coefficient CV
    pub tail_volume: f64,
    /// profile neutral point in % T(ERS)
    pub profile_np_pct_ref_chord: f64,
    /// aircraft neutral point in % T(ERS)
    pub aircraft_np_pct_ref_chord: f64,
    pub rows: Vec<LstbRow>,
}

/// LSTB calculation:
///
/// ```text
/// r    = L_H / b2,                 k1 = (sqrt(1/r^2 + 1) + 1) / 2
/// k2   = ((r - 1/2)/(|r - 1/2| + 0.2) + 1) F_H Lambda_H / 24 / b2^2 / (pi^2/16)
/// dw   = ((1 - (k1 + k2) beta_L) 2 + sqrt(Lambda^2 + 4)) / (sqrt(Lambda^2 + 4) + 2)
/// dw   = 1 - (1 - dw) / ((z_L / b2 / 0.9)^2 + 1)
/// a_H  = 2 pi Lambda_H / (sqrt(Lambda_H^2 + 4) + 2)
/// a    = F_H dw a_H / S + dCA/dalpha
/// tau  = (sqrt(r_e (1 - r_e)) + atan2(sqrt r_e, sqrt(1 - r_e))) 0.573   (1 if all-moving)
/// CV   = l_t F_H / T(ERS) / S
/// NP%  = (CV dw a_H / a - DXNR / T(ERS)) 100 + xi_NP 100
/// per case:  CA_H = (CA_total - CA_wing) S / F_H
///            eta  = ((dw CA_total / a - alpha_flap - CA_H / a_H) 180/pi - Delta alpha_H) / tau
/// ```
pub fn compute(data: &LstbData, wing: &LstbWing, cases: &[LstbCase], line: usize) -> LstbResult {
    let half_span = wing.half_span_m;
    let pi2 = PI * PI / DOWNWASH_PI2_DIVISOR;
    let lever_ratio = wing.tail_arm_m / half_span;
    let k1 = ((1.0 / (lever_ratio * lever_ratio) + 1.0).sqrt() + 1.0) / 2.0;
    let aspect_root = (wing.aspect_ratio * wing.aspect_ratio + 4.0).sqrt();
    let k2 = ((lever_ratio - DOWNWASH_LEVER_MID)
        / ((lever_ratio - DOWNWASH_LEVER_MID).abs() + DOWNWASH_LEVER_SOFTENING)
        + 1.0)
        * wing.tail_area_m2
        * data.tail_aspect_ratio
        / DOWNWASH_TAIL_DIVISOR
        / half_span
        / half_span
        / pi2;
    let mut downwash = ((1.0 - (k1 + k2) * data.beta_l) * 2.0 + aspect_root) / (aspect_root + 2.0);
    let height_ratio = data.z_l_m / half_span / DOWNWASH_HEIGHT_DIVISOR;
    downwash = 1.0 - (1.0 - downwash) / (height_ratio * height_ratio + 1.0);
    let a_h = PI * data.tail_aspect_ratio * 2.0
        / ((data.tail_aspect_ratio * data.tail_aspect_ratio + 4.0).sqrt() + 2.0);
    let a_total = wing.tail_area_m2 * downwash * a_h / wing.wing_area_m2 + wing.lift_slope_per_rad;
    let elevator_ratio = data.elevator_chord_pct / PERCENT_PER_UNIT;
    let tau = if elevator_ratio > ALL_MOVING_RATIO {
        1.0
    } else {
        let (sqrt_r, sqrt_rest) = (elevator_ratio.sqrt(), (1.0 - elevator_ratio).sqrt());
        (sqrt_rest * sqrt_r + sqrt_r.atan2(sqrt_rest)) * ELEVATOR_EFFECTIVENESS_FACTOR
    };
    let tail_volume = wing.tail_lever_m * wing.tail_area_m2 / wing.ref_chord_m / wing.wing_area_m2;
    let profile_np_pct = wing.neutral_point_chord_frac * PERCENT_PER_UNIT;
    let aircraft_np_pct = (tail_volume * downwash * a_h / a_total
        - wing.fuselage_np_shift_m / wing.ref_chord_m)
        * PERCENT_PER_UNIT
        + profile_np_pct;
    let rows = cases
        .iter()
        .map(|case| {
            let dalpha_h = if case.dalpha_h_deg < DALPHA_H_VALID_MIN_DEG {
                data.dalpha_h_deg
            } else {
                case.dalpha_h_deg
            };
            let ca_tail = (case.ca_total - case.ca_wing) * wing.wing_area_m2 / wing.tail_area_m2;
            let elevator =
                ((downwash * case.ca_total / a_total - case.alpha_flap_rad - ca_tail / a_h)
                    * RAD_TO_DEG
                    - dalpha_h)
                    / tau;
            LstbRow {
                case: case.clone(),
                ca_tail,
                elevator_deg: elevator,
                dalpha_h_deg: dalpha_h,
            }
        })
        .collect();
    LstbResult {
        line,
        data: data.clone(),
        wing: *wing,
        downwash_factor: downwash,
        elevator_effectiveness: tau,
        tail_lift_slope_per_rad: a_h,
        aircraft_lift_slope_per_rad: a_total,
        tail_volume,
        profile_np_pct_ref_chord: profile_np_pct,
        aircraft_np_pct_ref_chord: aircraft_np_pct,
        rows,
    }
}

/// Listing block of one LSTB card (texts and formats as in the original).
pub fn block(result: &LstbResult) -> String {
    let (data, wing) = (&result.data, &result.wing);
    let mut out = String::new();
    out += &format!(
        "0LAENGSSTABILITAET, HOEHENRUDERAUSSCHLAEGE.  DATEN: BTL={}, ZL={} M\n",
        f_ms(data.beta_l, 4, 2),
        f_ms(data.z_l_m, 4, 2)
    );
    out += &format!(
        " F={} QM, LAMBDA={}{}% RUDER, ABSTAND{} M, DA/DE={}\n",
        f_ms(wing.tail_area_m2, 6, 3),
        f_ms(data.tail_aspect_ratio, 6, 3),
        f_ms(data.elevator_chord_pct, 6, 1),
        f_ms(wing.tail_lever_m, 6, 3),
        f_ms(result.elevator_effectiveness, 5, 3)
    );
    out += &format!(
        " ABWINDFAKTOR={} NEUTRALPUNKTVERSCHIEBUNG D. RUMPF {} M, A(HLW)={}\n",
        f_ms(result.downwash_factor, 5, 3),
        f_ms(wing.fuselage_np_shift_m, 5, 3),
        f_ms(result.tail_lift_slope_per_rad, 5, 3)
    );
    out += &format!(
        " PROFILNEUTRALP. BEI {} %, FLUGZEUGNEUTRALP. BEI{} %, CV={}\n",
        f_ms(result.profile_np_pct_ref_chord, 5, 1),
        f_ms(result.aircraft_np_pct_ref_chord, 5, 1),
        f_ms(result.tail_volume, 5, 3)
    );
    out += "0  CAGES   CAFL   CA(HLW) ETA HLW  DALFS(GRAD)  C.G.%\n";
    for row in &result.rows {
        out += &format!(
            " {}{}{}{}{}{}\n",
            f_ms(row.case.ca_total, 8, 3),
            f_ms(row.case.ca_wing, 8, 3),
            f_ms(row.ca_tail, 8, 3),
            f_ms(row.elevator_deg, 8, 2),
            f_ms(row.dalpha_h_deg, 10, 2),
            f_ms(row.case.cg_pct_ref_chord, 10, 2)
        );
    }
    out
}
