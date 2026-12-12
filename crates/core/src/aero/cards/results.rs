//! Result types of a run (field names as they should appear in JSON).

use crate::aero::lfs;
use crate::aero::wing_loads;
use crate::consts::MULTHOPP_M;
use crate::input::dlff::Diagnostic;
use crate::section::station_input::{Planform, SectionLoads};
use crate::section::SectionStation;

/// Result of a run ([`super::run_bytes`]).
#[derive(Clone, Debug, Default)]
pub struct Results {
    /// computed load cases (the single computation path), in listing order
    pub load_cases: Vec<LoadCaseRecord>,
    /// per MLTH card the distributions 1..n (CA, gamma)
    pub mlth_summaries: Vec<MlthSummary>,
    /// per MLTH card the distributions with all station data
    pub distributions: Vec<Vec<Distribution>>,
    /// diagnostics (reader + handlers) with line reference
    pub diagnostics: Vec<Diagnostic>,
    /// geometry at the end of the run (None without UMR)
    pub geometry: Option<crate::input::geometry::Geometry>,
    /// per LFS card the V-n envelope (for the V-n diagram of the GUI)
    pub envelopes: Vec<LfsEnvelope>,
    /// cross-section stations (STRT), in listing order
    pub sections: Vec<SectionStation>,
    /// Strength margins per computed station (RF or MoS per
    /// `[strength]`). All loads and stresses are LIMIT loads; the margin
    /// applies the safety factor j to them: RF = 1 / (j J).
    pub margins: Vec<crate::strength::StationMargin>,
    /// RULA cards of the current fuselage run (since the last first RULA
    /// card), in input order
    pub rula_cards: Vec<crate::section::fuselage::RulaCard>,
    /// computed RUMP cards (contour; the two section runs are also in
    /// `sections`)
    pub rump_results: Vec<crate::section::fuselage::RumpResult>,
    /// fuselage cut loads of the RULA cards at the end of the run (station
    /// coordinate = fuselage x [m])
    pub fuselage_loads: SectionLoads,
    /// summaries (STRT with negative last value)
    pub summaries: Vec<crate::section::summary::Summary>,
    /// LSTB cards (aircraft neutral point, elevator deflections)
    pub lstb: Vec<super::super::lstb::LstbResult>,
    /// BIEG cards (bending/torsion deflection per load case)
    pub deflections: Vec<crate::section::deflection::Deflection>,
    /// planform of the cross-section part (last UMR card; c(y), x_LE(y))
    pub planform: Planform,
    /// loads for the cross section at the end of the run (envelope, load cases)
    pub section_loads: SectionLoads,
    /// fuselage state at the end of the run: RULA cut loads at x_i and the
    /// half fuselage width a(x) as planform
    pub fuselage: crate::section::fuselage::Fuselage,
    /// text output (as stdout of the CLI)
    pub listing: Vec<u8>,
}

/// V-n envelope of one LFS card.
#[derive(Clone, Copy, Debug)]
pub struct LfsEnvelope {
    /// 1-based line of the LFS card
    pub line: usize,
    pub envelope: lfs::Envelope,
}

/// Lift coefficient and circulation of one distribution of an MLTH run.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DistributionSummary {
    /// lift coefficient CA (CADIST)
    pub lift_coefficient: f64,
    /// dimensionless circulation gamma at the Multhopp stations 1..31
    pub gamma: [f64; MULTHOPP_M],
}

/// Distributions of one MLTH run.
pub type MlthSummary = Vec<DistributionSummary>;

/// A lift distribution of an MLTH run at the 31 Multhopp stations
/// theta_n = n*pi/32 (index n-1; n = 16 is the root, n < 16 right wing).
#[derive(Clone, Debug, PartialEq)]
pub struct Distribution {
    /// number as in the listing (`VERTEILUNG k`)
    pub number: usize,
    /// +1 symmetric (ALS or base distribution), -1 antisymmetric (ALA)
    pub symmetry: i32,
    /// lift coefficient CA (CADIST)
    pub lift_coefficient: f64,
    /// span station y_n = b/2 cos(theta_n) [m]
    pub y_m: [f64; MULTHOPP_M],
    /// chord c(y_n) [m]
    pub chord_m: [f64; MULTHOPP_M],
    /// geometric angle of attack [rad] (incl. ABW, without SPRUK
    /// correction; listing `ALFAN`)
    pub alpha_rad: [f64; MULTHOPP_M],
    /// dimensionless circulation gamma = Gamma/(B V)
    pub gamma: [f64; MULTHOPP_M],
    /// induced angle of attack [rad] = alpha - gamma/kappa (`ALFAIN`)
    pub induced_alpha_rad: [f64; MULTHOPP_M],
    /// local lift coefficient 2 B gamma / c
    pub local_lift_coefficient: [f64; MULTHOPP_M],
}

/// A computed load case of the original path.
#[derive(Clone, Debug)]
pub struct LoadCaseRecord {
    /// load-case number as in the listing (`LASTFALL k`; the cross-section
    /// part refers to load cases by this number). Restarts at 1 after a
    /// UMR card.
    pub number: usize,
    /// load-case title (card columns 5-30, raw bytes)
    pub title: Vec<u8>,
    /// output stations y [m]
    pub stations_m: Vec<f64>,
    pub result: LoadCaseResult,
}

/// Input of a LAST load case for the original path.
#[derive(Clone, Debug)]
pub struct LastCardInput {
    /// load factor N of the card (n0)
    pub card_load_factor: f64,
    /// flight speed V [km/h]
    pub speed_kmh: f64,
    /// listed alpha distributions (raw, signed)
    pub distribution_numbers: Vec<i64>,
    /// ballast marker (> 0: ballast on, < 0: neutral-point cm)
    pub ballast_marker: i64,
    /// second DLFF set not empty: apply the tail correction
    pub tail_correction: bool,
    /// PKTL point loads of this case (card-format extension; empty for the
    /// original cards)
    pub point_loads: Vec<wing_loads::PointLoad>,
}

/// Result of a load case of the original path.
#[derive(Clone, Debug)]
pub struct LoadCaseResult {
    /// printed load factor N (= N1 after the tail correction)
    pub load_factor: f64,
    /// mass [kg] incl. ballast
    pub mass_kg: f64,
    /// dynamic pressure q = rho V^2 / 2 [Pa]
    pub dynamic_pressure_pa: f64,
    /// load factor N of the card
    pub card_load_factor: f64,
    /// root torsion moment MD of the first pass [N m] (enters N1)
    pub root_torsion_first_pass_n_m: f64,
    /// section loads per output station
    pub stations: Vec<wing_loads::StationLoads>,
    /// flight speed V [km/h] (card, or from n = 1 in the neutral-point case)
    pub speed_kmh: f64,
    /// printed lift coefficient CA of the wing (after the tail correction)
    pub lift_coefficient_wing: f64,
    /// lift coefficient CA from the card load factor (before the tail correction)
    pub lift_coefficient_total: f64,
    /// non-lifting mass MFUS [kg] (LADA, without ballast)
    pub non_lifting_mass_kg: f64,
    /// ballast switched on [kg] (0 = none)
    pub ballast_kg: f64,
    /// listed alpha distributions (raw, signed; empty in the neutral-point case)
    pub distribution_numbers: Vec<i64>,
    /// 1-based line of the triggering card (LAST/LADA/LFS/LAKO), 0 = unknown
    pub line: usize,
    /// flap contribution SUM CA_k / (dCA/dalpha) [rad]
    pub flap_alpha_rad: f64,
    /// centre of gravity in % of the reference chord T(ERS)
    pub cg_pct_ref_chord: f64,
    /// PKTL point loads applied to this case (empty without PKTL cards)
    pub point_loads: Vec<wing_loads::PointLoad>,
}
