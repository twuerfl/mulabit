//! regulation -- airworthiness requirements (load assumptions) of the V-n
//! envelope LFS/LAKO.
//!
//! The load factors, gust speeds and speed rules that the original MULABIT program uses for
//! the LFS card are not model parameters but values of two airworthiness
//! codes of the German Luftfahrt-Bundesamt. They are kept here as named
//! profiles ([`LFS`], [`LFSM`], placeholder [`FAR`]); formula constants
//! (Pratt gust alleviation, V_D formulas, U = 10 m/s reference) as named
//! constants/functions.
//!
//! # Sources
//!
//! **Doku** = program description in the diploma thesis of H. Wilser
//! (`doc/Diplomarbeit_Horst_Wilser.pdf`, PDF pages 7-9 = program pages
//! 11-15; bibliography at the end of the thesis):
//!
//! * p. 12: "Die Verzweigung, ob nach LFS oder LFSM gerechnet wird, erfolgt
//!   aufgrund des bei i_n = 6 fuer Akrobatik gespeicherten n-Wertes. Wenn er
//!   3.5 ist, wird nach LFSM gerechnet, sonst nach LFS." Below it the tables
//!   "LFS/LFSM Tabelle der Geschwindigkeiten und der Lastvielfachen
//!   (U = Utility, A = Acrobatics)".
//! * p. 14 (LAKO): end mark m = 999 -> two more sets, "Der erste Satz ist
//!   fuer die Utility-Werte, der zweite fuer die Akrobatik-Werte. ... Ohne
//!   Eingabe sind die Werte der LFS gespeichert. ... Seit Oktober 1992 kann
//!   die Umstellung auf LFSM einfach dadurch geschehen, dass die
//!   Abschlusszahl m = 998 eingegeben wird. Die alte Moeglichkeit ist nur
//!   deshalb erhalten worden, damit alte Datensaetze nicht geaendert werden
//!   muessen. Die Rechnung nach FAR ist noch nicht ueber ein
//!   Lastfallkollektiv moeglich ... Hierfuer ist die Abschlusszahl m = 997
//!   vorgesehen."
//! * p. 15 (LFS card): words c_amax, c_wmin, V1, V2, V3, MUK, MABAL,
//!   c_amax(flap); "Unabhaengig von der Bauvorschrift wird bei MUK = 0 fuer
//!   Utility, bei MUK != 0 fuer Akrobatik ... gerechnet." LFS: V1 = V_WM
//!   (winch launch), V2 = V_TM (aero tow, V_T = min(V_TM, V_M)), V3 = V_MM
//!   (manoeuvre, V_M = max(V_MM, V_MSOLL)); LFSM: V1 = V_BM
//!   (V_B = max(V_BM, V_M)), V3 = V_MM, V2 unused.
//! * Bibliography [9] "Lufttuechtigkeitsforderungen fuer Segelflugzeuge
//!   (LFS)", Luftfahrt-Bundesamt, February 1966; [10]
//!   "Lufttuechtigkeitsforderungen fuer Segelflugzeuge und Motorsegler
//!   (LFSM)", LBA, draft 1973.
//!
//! LFS word 6 (MUK) therefore selects the **category** (utility/acrobatic)
//! and NOT a regulation of its own; the regulation is selected by the LAKO
//! end mark (998 = LFSM), formerly by the value 3.5 in table row 6.
//!
//! **Original program** (envelope and collective loop):
//!
//! * The original decides LFSM by `|T(6) - 3.5| < 1e-5` on the FIRST LAKO set
//!   (= utility; the Doku says "acrobatic" -- irrelevant for the presets,
//!   both contain 3.5). Here this test is replaced by the explicit profile
//!   choice.
//! * Collective: c <= 12 -> n = T(c) resp. T2(c) (MUK), c = 13..20 -> the
//!   gust load factor of slot c-12; V index j = 1..8 -> speed table entry j
//!   (1 V_D, 2 V_A/V_M, 3 V_T/V_M, 4 V_W/V_B, 5 V_F, 6 V_E, 7 V_S, 8 2 V_S).
//! * Gust load factors (k = dn/dV at U = 10 m/s):
//!   LFS: codes 13/14 = 1 +- k V_D; 15/16 = 1 +- (W/(2 W_ntr) + k V_T);
//!   17 = 2 + k V_W; 18/19 = 1 +- k V_F. LFSM with the factors 0.75
//!   (U = 7.5 m/s) resp. 1.5 (U = 15 m/s): 13/14 V_D, 15/16 V_B, 17/18 V_F,
//!   19/20 V_E.
//! * LFSM computes T(9), T(10): f = (V_E - V_M)/(V_D - V_M),
//!   T(9) = T(2) + (T(3)-T(2)) f, T(10) = T(5) + (T(4)-T(5)) f (for both
//!   tables) -- "pull-up with camber flap at V_E" linear between the corners
//!   V_M and V_D.
//!
//! # Uncertain
//!
//! * LFS gust at V_T (codes 15/16): extra term W/(2 W_ntr) -- not explained
//!   in the Doku (origin unknown, possibly the tow-rope force).
//! * LFS code 17 = 2 + k V_W (base 2 instead of 1, positive only) -- Doku
//!   only "Boe + 10 m/sec bei V_W".
//! * LFS codes 18/19 (gust at V_F) are not in the Doku table (it ends at
//!   17) but are computed. LFS code 20 and V index 6 are undefined in LFS
//!   (original program: stale value of an earlier LFSM run,
//!   [`crate::aero::lfs::EnvelopeCarryOver`]).
//! * V index 5 in LFS (V_F) is missing in the Doku speed table; case 11
//!   "pull-up with camber flap at V_F" uses it.
//! * The exact paragraphs of LFS 1966 / LFSM 1973 are not available; the
//!   formulas match those of the later JAR-22 (V_D formulas 22.335, Pratt
//!   factor 22.341), numbers only from the original program + Doku.
//! * FAR (end mark 997): both preset tables are 0 in the original -- no load
//!   assumption set exists; here an empty placeholder.

use crate::params::LFS_LOAD_FACTOR_COUNT;
use serde::{Deserialize, Serialize};

// ---------------------------------------------------------------------------
// Formula constants (equal for all profiles, not configurable)
// ---------------------------------------------------------------------------

// All values below are envelope constants of the original program (stored
// in single precision there, exact decimal values here; original values in
// docs/PARAMETERS.md "LFS/LAKO"). They are regulation formulas, not tuning
// values: changing one changes the load assumptions of every LFS/LAKO case.

/// Pratt gust alleviation k_g = 0.88 mu / (5.3 + mu): numerator factor [-]
/// (Pratt/Walker NACA TN 2964, as JAR-22.341). Larger -> larger gust load
/// factors.
pub const PRATT_FACTOR: f64 = 0.88;
/// Pratt formula: constant added to the mass ratio mu in the denominator
/// [-] (NACA TN 2964, JAR-22.341). Larger -> smaller k_g, smaller gust load
/// factors (mostly for light wing loadings).
pub const PRATT_MU_OFFSET: f64 = 5.3;

/// Pratt gust alleviation factor k_g(mu) (operation order as in the original).
pub fn gust_alleviation(mu: f64) -> f64 {
    mu * PRATT_FACTOR / (mu + PRATT_MU_OFFSET)
}

/// Factor of the utility V_D formula V_D = 18 (m/(S c_wmin))^(1/3)
/// [km/h / (kg/m^2)^(1/3), m in kg, S in m^2] (LFS/LFSM, as the later
/// JAR-22.335). The original uses the exponent 0.33333299 (single
/// precision); the port the exact 1/3 (V_D 619.5424 -> 619.5447 km/h,
/// docs/PARAMETERS.md section 5).
pub const VD_UTILITY_FACTOR: f64 = 18.0;
/// Acrobatic V_D = 3.5 m/S + 200 [km/h]: factor of m/S [km/h per kg/m^2]
/// (LFS/LFSM, as JAR-22.335).
pub const VD_ACRO_FACTOR: f64 = 3.5;
/// Constant term of the acrobatic V_D formula [km/h] (LFS/LFSM, as
/// JAR-22.335).
pub const VD_ACRO_OFFSET_KMH: f64 = 200.0;

/// V_D [km/h], utility category: 18 (m/(S c_wmin))^(1/3).
pub fn vd_utility(mass_kg: f64, wing_area_m2: f64, cw_min: f64) -> f64 {
    (mass_kg / (wing_area_m2 * cw_min)).powf(1.0 / 3.0) * VD_UTILITY_FACTOR
}

/// V_D [km/h], acrobatic category: 3.5 m/S + 200.
pub fn vd_acrobatic(mass_kg: f64, wing_area_m2: f64) -> f64 {
    mass_kg * VD_ACRO_FACTOR / wing_area_m2 + VD_ACRO_OFFSET_KMH
}

/// Reference gust of the original [m/s]: all gust load factors are computed
/// with k = dn/dV at U = 10 m/s and scaled with U/10 (LFSM 0.75, 1.5). The
/// LFS gust speed itself; a pure normalisation for LFSM (the product
/// U_ref * U/U_ref is what counts, together with [`GUST_SLOPE_REF`]).
pub const GUST_U_REF_M_PER_S: f64 = 10.0;
/// dn/dV factor U_ref/(2*3.6) = 25/18 [(m/s)/(km/h)]:
/// n = 1 +- rho S a k_g * 25/18 * V / W (the 1/2 of q and the km/h
/// conversion of V at U_ref = 10 m/s). Must stay consistent with
/// [`GUST_U_REF_M_PER_S`].
pub const GUST_SLOPE_REF: f64 = 25.0 / 18.0;

/// Factor of the extra term W/(2 W_ntr) = W * 0.5 / W_ntr of the LFS gust
/// at the aero-tow speed V_T (codes 15/16) [-]. Constant of the original program whose
/// origin is not explained in the manual (see "Uncertain" above; possibly
/// the tow-rope force). Larger -> larger |n| of the tow gust cases.
pub const TOW_TERM_WEIGHT_FACTOR: f64 = 0.5;

// ---------------------------------------------------------------------------
// Profiles
// ---------------------------------------------------------------------------

/// Calculation rules of the envelope (which speeds, gusts, computed
/// cases). In the original a flag (0 = LFS, 1 = LFSM).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Rules {
    /// LFS 1966: V_T, V_W (tow), gusts 10 m/s.
    #[default]
    Lfs,
    /// LFSM 1973: V_M, V_B, V_E, gusts 7.5/15 m/s, T(9)/T(10) computed.
    Lfsm,
}

/// Category (LFS word 6 MUK): utility or acrobatic.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Category {
    #[default]
    Utility,
    Acrobatic,
}

/// Speed V(j) of the collective (V index j = 1..8).
#[derive(Clone, Copy, Debug)]
pub struct SpeedDef {
    /// V index j
    pub index: usize,
    /// short name (e.g. "V_D")
    pub key: &'static str,
    /// description (German, as shown to the user)
    pub text: &'static str,
}

/// Manoeuvre / pull-up case c = 1..12 (n from table T resp. T2).
#[derive(Clone, Copy, Debug)]
pub struct ManoeuvreCase {
    /// case code c
    pub code: usize,
    /// descriptive name
    pub key: &'static str,
    /// text of the Doku table (German)
    pub text: &'static str,
    /// V index according to the Doku (None: none/unused)
    pub v_index: Option<usize>,
    /// load factor n(U), utility table T
    pub n_utility: f64,
    /// load factor n(A), acrobatic table T2
    pub n_acrobatic: f64,
    /// n is computed by the envelope (LFSM 9/10)
    pub computed: bool,
}

/// Gust case c = 13..20: n = base +- (extra term + k V U/U_ref).
#[derive(Clone, Copy, Debug)]
pub struct GustCase {
    /// case code c
    pub code: usize,
    /// descriptive name
    pub key: &'static str,
    /// description (German)
    pub text: &'static str,
    /// gust speed U [m/s], sign = direction
    pub u_m_per_s: f64,
    /// V index of the associated speed
    pub v_index: usize,
    /// base load factor (1; LFS winch launch 2)
    pub base: f64,
    /// extra term W/(2 W_ntr) (LFS aero tow, origin unclear)
    pub tow_term: bool,
}

/// One airworthiness code (load assumption profile).
#[derive(Debug)]
pub struct Regulation {
    /// identifier for TOML/diagnostics ("lfs", "lfsm", "far")
    pub id: &'static str,
    pub title: &'static str,
    /// bibliographic source
    pub source: &'static str,
    /// LAKO end mark that selects the profile (None: initial profile)
    pub lako_mark: Option<i64>,
    pub rules: Rules,
    pub speeds: &'static [SpeedDef],
    pub manoeuvres: [ManoeuvreCase; LFS_LOAD_FACTOR_COUNT],
    pub gusts: &'static [GustCase],
    /// V_F = max(f1 V_S, f2 V_S0) [-], V_S0 = stall speed with c_amax(flap)
    /// (LFS 1.7/2.2, LFSM 1.4/2.0; constants of the original program = regulation values)
    pub vf_factors: [f64; 2],
    /// LFSM: V_E = max(f1 V_A, f2 V_S) [-] (1.05/2.75; constants of the original program);
    /// unused for LFS
    pub ve_factors: [f64; 2],
}

impl Regulation {
    /// Load factor table (12 values) of the category.
    pub fn table(&self, category: Category) -> [f64; LFS_LOAD_FACTOR_COUNT] {
        let mut table = [0.0; LFS_LOAD_FACTOR_COUNT];
        for (entry, case) in table.iter_mut().zip(self.manoeuvres.iter()) {
            *entry = match category {
                Category::Utility => case.n_utility,
                Category::Acrobatic => case.n_acrobatic,
            };
        }
        table
    }

    /// Manoeuvre case c (1..12).
    pub fn manoeuvre(&self, code: usize) -> Option<&ManoeuvreCase> {
        self.manoeuvres.iter().find(|m| m.code == code)
    }

    /// Gust case c (13..20).
    pub fn gust(&self, code: usize) -> Option<&GustCase> {
        self.gusts.iter().find(|g| g.code == code)
    }

    /// Name of the speed with V index j.
    pub fn speed(&self, j: usize) -> Option<&SpeedDef> {
        self.speeds.iter().find(|s| s.index == j)
    }

    /// Profile by identifier.
    pub fn by_id(id: &str) -> Option<&'static Regulation> {
        PROFILES
            .iter()
            .copied()
            .find(|r| r.id.eq_ignore_ascii_case(id))
    }

    /// Profile for a LAKO end mark 998/997 (999 = own tables, see the card
    /// handler; other marks: None).
    pub fn by_lako_mark(mark: i64) -> Option<&'static Regulation> {
        PROFILES.iter().copied().find(|r| r.lako_mark == Some(mark))
    }
}

/// Manoeuvre case with `computed = false`.
const fn manoeuvre_case(
    code: usize,
    key: &'static str,
    text: &'static str,
    v_index: Option<usize>,
    n_utility: f64,
    n_acrobatic: f64,
) -> ManoeuvreCase {
    ManoeuvreCase {
        code,
        key,
        text,
        v_index,
        n_utility,
        n_acrobatic,
        computed: false,
    }
}

/// Gust case with base 1 and no tow term.
const fn gust_case(
    code: usize,
    key: &'static str,
    text: &'static str,
    u_m_per_s: f64,
    v_index: usize,
) -> GustCase {
    GustCase {
        code,
        key,
        text,
        u_m_per_s,
        v_index,
        base: 1.0,
        tow_term: false,
    }
}

const LFS_SPEEDS: &[SpeedDef] = &[
    SpeedDef {
        index: 1,
        key: "V_D",
        text: "Sturzfluggeschwindigkeit",
    },
    SpeedDef {
        index: 2,
        key: "V_M",
        text: "Manoevergeschwindigkeit = max(sqrt(n2) V_S, V3 der LFS-Karte)",
    },
    SpeedDef {
        index: 3,
        key: "V_T",
        text: "Flugzeugschleppgeschwindigkeit = min(V2, V_M)",
    },
    SpeedDef {
        index: 4,
        key: "V_W",
        text: "Windenschleppgeschwindigkeit = V1",
    },
    SpeedDef {
        index: 5,
        key: "V_F",
        text: "Klappengeschwindigkeit = max(1.7 V_S, 2.2 V_S0) (nicht in der Doku-Tabelle)",
    },
    SpeedDef {
        index: 7,
        key: "V_S",
        text: "Stallgeschwindigkeit",
    },
    SpeedDef {
        index: 8,
        key: "2V_S",
        text: "2 V_S (Laengsstabilitaet/Hoehenruder)",
    },
];

const LFS_GUSTS: &[GustCase] = &[
    gust_case(13, "gust_vd_pos", "Boe + 10 m/s bei V_D", 10.0, 1),
    gust_case(14, "gust_vd_neg", "Boe - 10 m/s bei V_D", -10.0, 1),
    GustCase {
        tow_term: true,
        ..gust_case(
            15,
            "gust_vt_pos",
            "Boe + 10 m/s bei V_T (+ W/(2 W_ntr))",
            10.0,
            3,
        )
    },
    GustCase {
        tow_term: true,
        ..gust_case(
            16,
            "gust_vt_neg",
            "Boe - 10 m/s bei V_T (- W/(2 W_ntr))",
            -10.0,
            3,
        )
    },
    GustCase {
        base: 2.0,
        ..gust_case(
            17,
            "gust_vw_pos",
            "Boe + 10 m/s bei V_W (Basis n = 2)",
            10.0,
            4,
        )
    },
    gust_case(
        18,
        "gust_vf_pos",
        "Boe + 10 m/s bei V_F (nicht in der Doku-Tabelle)",
        10.0,
        5,
    ),
    gust_case(
        19,
        "gust_vf_neg",
        "Boe - 10 m/s bei V_F (nicht in der Doku-Tabelle)",
        -10.0,
        5,
    ),
];

/// LFS profile: Lufttuechtigkeitsforderungen fuer Segelflugzeuge (LBA 1966).
/// Tables = the original's initial DATA tables (U / A); Doku p. 12.
pub static LFS: Regulation = Regulation {
    id: "lfs",
    title: "LFS -- Lufttuechtigkeitsforderungen fuer Segelflugzeuge",
    source: "LBA, Februar 1966 (Wilser [9]); Doku S. 12",
    lako_mark: None,
    rules: Rules::Lfs,
    speeds: LFS_SPEEDS,
    manoeuvres: [
        manoeuvre_case(1, "steady", "Stationaerer Flug", None, 1.0, 1.0),
        manoeuvre_case(
            2,
            "pull_up_vm",
            "Abfangen bei V_M (n_max, bestimmt V_A = sqrt(n) V_S)",
            Some(2),
            5.3,
            7.0,
        ),
        manoeuvre_case(3, "pull_up_vd", "Abfangen bei V_D", Some(1), 4.0, 7.0),
        manoeuvre_case(
            4,
            "push_down_vd",
            "Abfangen bei V_D (negativ)",
            Some(1),
            -1.5,
            -5.0,
        ),
        manoeuvre_case(
            5,
            "push_down_vm",
            "Abfangen bei V_M (negativ)",
            Some(2),
            -2.65,
            -5.0,
        ),
        manoeuvre_case(6, "aileron", "Abfangen mit Querruder", None, 2.65, 4.69),
        manoeuvre_case(
            7,
            "airbrake_vd_pos",
            "Abfangen mit Bremsklappe bei V_D",
            Some(1),
            2.67,
            4.67,
        ),
        manoeuvre_case(
            8,
            "airbrake_vd_neg",
            "Abfangen mit Bremsklappe bei V_D (negativ)",
            Some(1),
            -1.0,
            -2.33,
        ),
        manoeuvre_case(
            9,
            "airbrake_vm_pos",
            "Abfangen mit Bremsklappe bei V_M",
            Some(2),
            3.53,
            4.67,
        ),
        manoeuvre_case(
            10,
            "airbrake_vm_neg",
            "Abfangen mit Bremsklappe bei V_M (negativ)",
            Some(2),
            -1.767,
            -2.33,
        ),
        manoeuvre_case(
            11,
            "camber_flap_vf",
            "Abfangen mit Woelbklappe bei V_F",
            Some(5),
            2.5,
            2.5,
        ),
        manoeuvre_case(12, "unused", "(unbelegt)", None, 0.0, 0.0),
    ],
    gusts: LFS_GUSTS,
    vf_factors: [1.7, 2.2],
    ve_factors: [0.0, 0.0],
};

/// LFSM profile: Lufttuechtigkeitsforderungen fuer Segelflugzeuge und
/// Motorsegler (LBA, draft 1973). Tables = the original's preset for LAKO end
/// mark 998 (U, A); Doku p. 13/14.
pub static LFSM: Regulation = Regulation {
    id: "lfsm",
    title: "LFSM -- Lufttuechtigkeitsforderungen fuer Segelflugzeuge und Motorsegler",
    source: "LBA, Entwurf 1973 (Wilser [10]); Doku S. 13",
    lako_mark: Some(998),
    rules: Rules::Lfsm,
    speeds: &[
        SpeedDef {
            index: 1,
            key: "V_D",
            text: "Sturzfluggeschwindigkeit",
        },
        SpeedDef {
            index: 2,
            key: "V_A",
            text: "Minimalwert fuer Manoevergeschwindigkeit = sqrt(n2) V_S",
        },
        SpeedDef {
            index: 3,
            key: "V_M",
            text: "evtl. gewaehlte hoehere Manoevergeschwindigkeit = max(V_A, V3)",
        },
        SpeedDef {
            index: 4,
            key: "V_B",
            text: "Geschwindigkeit fuer starke Boee 15 m/s = max(V1, V_M)",
        },
        SpeedDef {
            index: 5,
            key: "V_F",
            text: "Klappengeschwindigkeit = max(1.4 V_S, 2.0 V_S0)",
        },
        SpeedDef {
            index: 6,
            key: "V_E",
            text: "Enroute-Flap-Geschwindigkeit = max(1.05 V_A, 2.75 V_S)",
        },
        SpeedDef {
            index: 7,
            key: "V_S",
            text: "Stallgeschwindigkeit",
        },
        SpeedDef {
            index: 8,
            key: "2V_S",
            text: "2 V_S (Laengsstabilitaet/Hoehenruder)",
        },
    ],
    manoeuvres: [
        manoeuvre_case(1, "steady", "Stationaerer Flug", None, 1.0, 1.0),
        manoeuvre_case(
            2,
            "pull_up_vm",
            "Abfangen bei V_M (n_max, bestimmt V_A = sqrt(n) V_S)",
            Some(3),
            5.3,
            6.5,
        ),
        manoeuvre_case(3, "pull_up_vd", "Abfangen bei V_D", Some(1), 4.0, 5.3),
        manoeuvre_case(
            4,
            "push_down_vd",
            "Abfangen bei V_D (negativ)",
            Some(1),
            -1.5,
            -3.0,
        ),
        manoeuvre_case(
            5,
            "push_down_vm",
            "Abfangen bei V_M (negativ)",
            Some(3),
            -2.65,
            -4.0,
        ),
        manoeuvre_case(
            6,
            "airbrake_vd",
            "Abfangen mit Bremsklappe bei V_D",
            Some(1),
            3.5,
            3.5,
        ),
        manoeuvre_case(7, "aileron", "Abfangen mit Querruder", None, 3.533, 4.333),
        manoeuvre_case(
            8,
            "landing_flap_vf",
            "Abfangen mit Landeklappe bei V_F",
            Some(5),
            4.0,
            4.0,
        ),
        ManoeuvreCase {
            computed: true,
            ..manoeuvre_case(
                9,
                "camber_flap_ve_pos",
                "Abfangen mit Woelbklappe bei V_E (berechnet)",
                Some(6),
                0.0,
                0.0,
            )
        },
        ManoeuvreCase {
            computed: true,
            ..manoeuvre_case(
                10,
                "camber_flap_ve_neg",
                "negatives Abfangen mit Woelbklappe bei V_E (berechnet)",
                Some(6),
                0.0,
                0.0,
            )
        },
        manoeuvre_case(11, "unused_11", "(unbelegt)", None, 0.0, 0.0),
        manoeuvre_case(12, "unused_12", "(unbelegt)", None, 0.0, 0.0),
    ],
    gusts: &[
        gust_case(13, "gust_vd_pos", "Boe + 7.5 m/s bei V_D", 7.5, 1),
        gust_case(14, "gust_vd_neg", "Boe - 7.5 m/s bei V_D", -7.5, 1),
        gust_case(15, "gust_vb_pos", "Boe + 15 m/s bei V_B", 15.0, 4),
        gust_case(16, "gust_vb_neg", "Boe - 15 m/s bei V_B", -15.0, 4),
        gust_case(17, "gust_vf_pos", "Boe + 7.5 m/s bei V_F", 7.5, 5),
        gust_case(18, "gust_vf_neg", "Boe - 7.5 m/s bei V_F", -7.5, 5),
        gust_case(19, "gust_ve_pos", "Boe + 7.5 m/s bei V_E", 7.5, 6),
        gust_case(20, "gust_ve_neg", "Boe - 7.5 m/s bei V_E", -7.5, 6),
    ],
    vf_factors: [1.4, 2.0],
    ve_factors: [1.05, 2.75],
};

const FAR_NONE: ManoeuvreCase =
    manoeuvre_case(0, "none", "(kein Lastannahmen-Satz)", None, 0.0, 0.0);

/// Placeholder FAR (LAKO end mark 997): according to the Doku "noch nicht
/// ueber ein Lastfallkollektiv moeglich"; the original loads zero tables and
/// computes the envelope with the LFS rules.
pub static FAR: Regulation = Regulation {
    id: "far",
    title: "FAR -- nicht implementiert (Nulltabellen wie im Original)",
    source: "Doku S. 14 (Endmarke 997)",
    lako_mark: Some(997),
    rules: Rules::Lfs,
    speeds: LFS_SPEEDS,
    manoeuvres: [
        ManoeuvreCase {
            code: 1,
            ..FAR_NONE
        },
        ManoeuvreCase {
            code: 2,
            ..FAR_NONE
        },
        ManoeuvreCase {
            code: 3,
            ..FAR_NONE
        },
        ManoeuvreCase {
            code: 4,
            ..FAR_NONE
        },
        ManoeuvreCase {
            code: 5,
            ..FAR_NONE
        },
        ManoeuvreCase {
            code: 6,
            ..FAR_NONE
        },
        ManoeuvreCase {
            code: 7,
            ..FAR_NONE
        },
        ManoeuvreCase {
            code: 8,
            ..FAR_NONE
        },
        ManoeuvreCase {
            code: 9,
            ..FAR_NONE
        },
        ManoeuvreCase {
            code: 10,
            ..FAR_NONE
        },
        ManoeuvreCase {
            code: 11,
            ..FAR_NONE
        },
        ManoeuvreCase {
            code: 12,
            ..FAR_NONE
        },
    ],
    gusts: LFS_GUSTS,
    vf_factors: [1.7, 2.2],
    ve_factors: [0.0, 0.0],
};

/// All profiles.
pub static PROFILES: [&Regulation; 3] = [&LFS, &LFSM, &FAR];

// ---------------------------------------------------------------------------
// Configuration ([regulation] in the TOML file)
// ---------------------------------------------------------------------------

/// Profile choice.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ProfileChoice {
    /// as the original: start with LFS, LAKO end mark 998 -> LFSM, 997 -> FAR
    /// (zero tables), 999 -> own tables under the current regulation
    #[default]
    Auto,
    /// LFS fixed (end marks 998/997 are ignored)
    Lfs,
    /// LFSM fixed (end marks 998/997 are ignored)
    Lfsm,
}

/// TOML `[regulation]`.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct RegulationConfig {
    pub profile: ProfileChoice,
}

impl RegulationConfig {
    /// Initial profile of a run.
    pub fn initial(&self) -> &'static Regulation {
        match self.profile {
            ProfileChoice::Lfsm => &LFSM,
            _ => &LFS,
        }
    }

    /// Profile fixed (end marks 997/998 without effect)?
    pub fn forced(&self) -> bool {
        self.profile != ProfileChoice::Auto
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Tables = values of the original (initial DATA, LFSM presets) = Doku
    /// tables p. 12/13.
    #[test]
    fn tables_match_original() {
        assert_eq!(
            LFS.table(Category::Utility),
            [1.0, 5.3, 4.0, -1.5, -2.65, 2.65, 2.67, -1.0, 3.53, -1.767, 2.5, 0.0]
        );
        assert_eq!(
            LFS.table(Category::Acrobatic),
            [1.0, 7.0, 7.0, -5.0, -5.0, 4.69, 4.67, -2.33, 4.67, -2.33, 2.5, 0.0]
        );
        assert_eq!(
            LFSM.table(Category::Utility),
            [1.0, 5.3, 4.0, -1.5, -2.65, 3.5, 3.533, 4.0, 0.0, 0.0, 0.0, 0.0]
        );
        assert_eq!(
            LFSM.table(Category::Acrobatic),
            [1.0, 6.5, 5.3, -3.0, -4.0, 3.5, 4.333, 4.0, 0.0, 0.0, 0.0, 0.0]
        );
        assert_eq!(FAR.table(Category::Utility), [0.0; LFS_LOAD_FACTOR_COUNT]);
        for r in PROFILES {
            for (i, case) in r.manoeuvres.iter().enumerate() {
                assert_eq!(case.code, i + 1, "{}", r.id);
            }
        }
    }

    #[test]
    fn selection() {
        assert_eq!(Regulation::by_lako_mark(998).unwrap().id, "lfsm");
        assert_eq!(Regulation::by_lako_mark(997).unwrap().id, "far");
        assert!(Regulation::by_lako_mark(999).is_none());
        assert_eq!(Regulation::by_id("LFSM").unwrap().rules, Rules::Lfsm);
        assert_eq!(LFSM.gust(15).unwrap().u_m_per_s, 15.0);
        assert_eq!(LFS.speed(3).unwrap().key, "V_T");
        // constants of the original program: U/U_ref exactly 0.75 / 1.5, 25/18
        assert_eq!(7.5 / GUST_U_REF_M_PER_S, 0.75);
        assert_eq!(15.0 / GUST_U_REF_M_PER_S, 1.5);
        // 25/18 against the original's single-precision value; tolerance =
        // single-precision rounding of 1.39 (ulp/2 = 6e-8, rounded up)
        const SINGLE_PRECISION_TOL: f64 = 1e-7;
        assert!((GUST_SLOPE_REF - 1.388888955116272).abs() < SINGLE_PRECISION_TOL);
    }
}
