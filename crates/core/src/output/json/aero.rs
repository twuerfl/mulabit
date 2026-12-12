//! Output types of the aerodynamic part: geometry, lift distributions,
//! load cases, V-n envelope, longitudinal stability.

use super::{DeckText, PolylinePoint};
use crate::aero::cards::{Distribution, LfsEnvelope, LoadCaseRecord};
use crate::aero::lstb::LstbResult;
use crate::aero::regulation::{Regulation, Rules};
use crate::aero::wing_loads::Polyline;
use crate::consts::RAD_TO_DEG;
use crate::input::geometry::Geometry;
use crate::section::station_input::Planform;
use schemars::JsonSchema;
use serde::Serialize;

/// Wing geometry (last UMR/UMRA card, LADA, BALL).
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct GeometryOut {
    /// Wing title (UMR columns 5-20).
    pub title: String,
    /// Half span b/2 [m].
    pub half_span_m: f64,
    /// Wing area S [m^2].
    pub area_m2: f64,
    /// Aspect ratio b^2/S.
    pub aspect_ratio: f64,
    pub planform: PlanformOut,
    /// Shear-centre line x_sc(y) (LADA set 2): value = x [m].
    pub shear_centre_line: Vec<PolylinePoint>,
    /// Neutral point x_NP [m] from the neutral-point case; null if none was
    /// computed.
    pub neutral_point_x_m: Option<f64>,
    /// Output stations y [m] of the load cases (LADA).
    pub stations_y_m: Vec<f64>,
    /// Ballast mass per length m'(y) (BALL set 1): value in [kg/m].
    pub ballast_mass_per_length: Vec<PolylinePoint>,
    /// Ballast position x(y) (BALL set 2): value = x [m].
    pub ballast_x: Vec<PolylinePoint>,
    /// Total ballast mass (both wing halves) [kg].
    pub ballast_mass_kg: f64,
    /// Ballast centre of gravity x [m]; null if undetermined.
    pub ballast_cg_x_m: Option<f64>,
}

/// Planform c(y), x_LE(y) of the UMR card (origin: root leading edge, x
/// aft, y along the right half span).
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct PlanformOut {
    /// Chord polygon (UMR set 1): value = chord c [m].
    pub chord: Vec<PolylinePoint>,
    /// Leading-edge polygon (UMR set 2): value = x_LE [m].
    pub leading_edge: Vec<PolylinePoint>,
    /// Half span b/2 [m].
    pub half_span_m: f64,
    /// Tip chord (last chord point) [m].
    pub tip_chord_m: f64,
    /// Length of the elliptic tip [m]; 0 = no elliptic tip.
    pub tip_ellipse_length_m: f64,
    /// x offset of the leading edge at the end of the elliptic tip [m].
    pub tip_ellipse_leading_edge_offset_m: f64,
}

/// Distributions of one MLTH card.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct MlthRun {
    /// 1-based number of the MLTH card in the deck.
    pub mlth_number: usize,
    pub distributions: Vec<DistributionOut>,
}

/// Lift distribution of one angle-of-attack distribution at the 31
/// Multhopp stations theta_n = n pi/32 (n = 1..15 right wing, 16 root,
/// 17..31 left wing).
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct DistributionOut {
    /// Distribution number as in the listing (`VERTEILUNG k`).
    pub number: usize,
    pub symmetry: Symmetry,
    /// Lift coefficient CA of the distribution.
    pub lift_coefficient: f64,
    pub stations: Vec<DistributionStation>,
}

/// Symmetry of a distribution.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum Symmetry {
    /// base distribution or ALS
    Symmetric,
    /// ALA (e.g. aileron)
    Antisymmetric,
}

/// Values of a distribution at one Multhopp station.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct DistributionStation {
    /// Multhopp station index n (1..31).
    pub multhopp_index: usize,
    /// Span station y = b/2 cos(n pi/32) [m].
    pub y_m: f64,
    /// Chord c(y) [m].
    pub chord_m: f64,
    /// Geometric angle of attack (listing ALFAN) [deg].
    pub alpha_deg: f64,
    /// Dimensionless circulation gamma = Gamma / (b V).
    pub gamma: f64,
    /// Induced angle of attack (listing ALFAIN) [deg].
    pub induced_alpha_deg: f64,
    /// Local lift coefficient 2 b gamma / c.
    pub local_lift_coefficient: f64,
}

/// One computed load case. All loads are LIMIT loads.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct LoadCaseOut {
    /// Load-case number as in the listing (`LASTFALL k`); the
    /// cross-section part refers to load cases by this number. Restarts at
    /// 1 after a UMR card.
    pub number: usize,
    /// 1-based deck line of the card that triggered the case.
    pub card_line: usize,
    pub kind: LoadCaseKind,
    /// Load-case title (LAST columns 5-30; empty for other kinds).
    pub title: String,
    /// Printed load factor n (after the tail correction).
    pub load_factor: f64,
    /// Load factor n of the card (before the tail correction).
    pub card_load_factor: f64,
    /// Flight speed V (equivalent air speed) [km/h].
    pub speed_kmh: f64,
    /// Dynamic pressure q = rho V^2 / 2 [Pa].
    pub dynamic_pressure_pa: f64,
    /// Aircraft mass incl. ballast [kg].
    pub mass_kg: f64,
    /// Non-lifting mass (LADA, without ballast) [kg].
    pub non_lifting_mass_kg: f64,
    /// Ballast switched on [kg] (0 = none).
    pub ballast_kg: f64,
    /// Printed wing lift coefficient CA (after the tail correction).
    pub lift_coefficient_wing: f64,
    /// Aircraft lift coefficient CA from the card load factor.
    pub lift_coefficient_total: f64,
    /// Flap contribution SUM CA_k / (dCA/dalpha) [deg].
    pub flap_alpha_deg: f64,
    /// Centre of gravity in % of the reference chord T(ERS).
    pub cg_pct_ref_chord: f64,
    /// Root torsion moment of the first strip pass (enters the tail
    /// correction) [N m].
    pub root_torsion_moment_first_pass_n_m: f64,
    /// Alpha distributions of the card (signed, as given; empty for the
    /// neutral-point case).
    pub distribution_numbers: Vec<i64>,
    /// Cut loads per output station (LIMIT loads), root to tip.
    pub stations: Vec<LoadStationOut>,
    /// Point loads of PKTL cards (extension of the card format) applied to
    /// this case; empty without PKTL cards.
    pub point_loads: Vec<PointLoadOut>,
}

/// A PKTL point load of a load case (LIMIT, deck axes).
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct PointLoadOut {
    /// 1-based deck line of the PKTL card.
    pub card_line: usize,
    /// Span station [m].
    pub y_m: f64,
    /// Force normal to the deck plane [N], positive like the lift.
    pub force_n: f64,
    /// Chordwise application point x [m]; null: on the reference axis.
    pub x_m: Option<f64>,
    /// Concentrated moment about the y axis [N m] (sign of MD).
    pub torsion_moment_n_m: f64,
    /// Concentrated moment about the x axis [N m] (sign of MB).
    pub bending_moment_n_m: f64,
}

/// Card that triggered a load case.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum LoadCaseKind {
    /// LAST card
    Last,
    /// neutral-point case of a LADA card (n = 1, CA = 1)
    NeutralPoint,
    /// case of the LFS envelope
    Lfs,
    /// case of a LAKO list
    Lako,
    /// card not identified
    Unknown,
}

/// Cut loads of a load case at one output station (LIMIT loads; right
/// wing, positive values as in the listing).
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
pub struct LoadStationOut {
    /// Span station y [m].
    pub y_m: f64,
    /// Shear force Q [N].
    pub shear_force_n: f64,
    /// Bending moment MB [N m].
    pub bending_moment_n_m: f64,
    /// Torsion moment MD about the shear-centre line [N m].
    pub torsion_moment_n_m: f64,
    /// Chord c [m].
    pub chord_m: f64,
    /// Local centre of gravity (x_cg - x_LE)/c [fraction of chord].
    pub cg_chord_fraction: f64,
    /// Profile pitching moment coefficient incl. flap contributions.
    pub pitching_moment_coefficient: f64,
    /// Local lift coefficient (listing `CA LOK.`).
    pub local_lift_coefficient: f64,
    /// x factor F = 1/sqrt(1+s^2) of the reference axis (slope s).
    pub x_factor: f64,
}

/// V-n envelope of one LFS card.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct RegulationEnvelope {
    /// 1-based deck line of the LFS card.
    pub card_line: usize,
    /// Regulation profile identifier ("lfs", "lfsm", "far").
    pub regulation: String,
    /// Title of the regulation profile.
    pub regulation_title: String,
    /// Calculation rules applied.
    pub rules: EnvelopeRules,
    /// Load-factor tables from a LAKO card (end mark 999) instead of the
    /// profile tables.
    pub custom_tables: bool,
    /// Stall speed V_S [km/h].
    pub stall_speed_kmh: f64,
    /// Stall speed with flaps V_S0 [km/h].
    pub stall_speed_flaps_kmh: f64,
    /// Flap speed V_F [km/h].
    pub flap_speed_kmh: f64,
    /// Manoeuvre speed V_A [km/h].
    pub manoeuvre_speed_kmh: f64,
    /// Dive speed V_D [km/h].
    pub dive_speed_kmh: f64,
    /// Mass ratio mu = 2 (W/S) / (rho g l a).
    pub mass_ratio: f64,
    /// Pratt gust alleviation factor k_g.
    pub gust_alleviation_factor: f64,
    /// Gust slope dn/dV at U = 10 m/s [1/(km/h)].
    pub gust_slope_per_kmh: f64,
    /// Lift slope dCA/dalpha used [1/rad].
    pub lift_slope_per_rad: f64,
    /// Speeds by LAKO V index 1..8.
    pub speeds: Vec<EnvelopeSpeed>,
    /// Gust load factors of the gust cases (codes 13..20).
    pub gust_load_factors: Vec<GustLoadFactor>,
}

/// Rules of the envelope.
#[derive(Clone, Copy, Debug, Serialize, JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum EnvelopeRules {
    /// LFS 1966
    Lfs,
    /// LFSM 1973
    Lfsm,
}

/// A speed of the envelope.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct EnvelopeSpeed {
    /// LAKO V index j (1..8).
    pub v_index: usize,
    /// Name of the speed under the regulation (e.g. "V_D"); null if the
    /// index is unused by the regulation.
    pub name: Option<String>,
    /// Speed [km/h].
    pub speed_kmh: f64,
}

/// Load factor of a gust case.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct GustLoadFactor {
    /// LAKO case code c (13..20).
    pub case_code: usize,
    /// Name of the gust case under the regulation; null if unused.
    pub name: Option<String>,
    /// Gust speed U (sign = direction) [m/s]; null if unused.
    pub gust_speed_m_per_s: Option<f64>,
    /// Load factor n.
    pub load_factor: f64,
}

/// Result of one LSTB card.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct LstbOut {
    /// 1-based deck line of the LSTB card.
    pub card_line: usize,
    /// Elevator chord ratio [% of tail chord].
    pub elevator_chord_pct: f64,
    /// Tail aspect ratio.
    pub tail_aspect_ratio: f64,
    /// Downwash parameter beta_L.
    pub downwash_parameter: f64,
    /// Height of the tail above the wing z_L [m].
    pub tail_height_m: f64,
    /// Half span b/2 [m].
    pub half_span_m: f64,
    /// Wing aspect ratio.
    pub aspect_ratio: f64,
    /// Wing area S [m^2].
    pub wing_area_m2: f64,
    /// Wing lift slope dCA/dalpha [1/rad].
    pub wing_lift_slope_per_rad: f64,
    /// Tail arm L_H [m].
    pub tail_arm_m: f64,
    /// Tail area [m^2].
    pub tail_area_m2: f64,
    /// Neutral-point shift due to the fuselage [m].
    pub fuselage_neutral_point_shift_m: f64,
    /// Distance wing neutral point to tail [m].
    pub tail_lever_m: f64,
    /// Equivalent wing chord T(ERS) [m].
    pub ref_chord_m: f64,
    /// Downwash factor 1 - d epsilon / d alpha.
    pub downwash_factor: f64,
    /// Elevator effectiveness d alpha / d eta.
    pub elevator_effectiveness: f64,
    /// Tail lift slope a_H [1/rad].
    pub tail_lift_slope_per_rad: f64,
    /// Aircraft lift slope per wing area [1/rad].
    pub aircraft_lift_slope_per_rad: f64,
    /// Tail volume coefficient.
    pub tail_volume_coefficient: f64,
    /// Profile neutral point [% T(ERS)].
    pub profile_neutral_point_pct_ref_chord: f64,
    /// Aircraft neutral point [% T(ERS)].
    pub aircraft_neutral_point_pct_ref_chord: f64,
    /// Elevator deflections of the stored load cases with n = 1.
    pub rows: Vec<LstbRowOut>,
}

/// Elevator deflection of one load case.
#[derive(Clone, Debug, Serialize, JsonSchema)]
pub struct LstbRowOut {
    /// Load-case number.
    pub load_case: usize,
    /// 1-based deck line of the LAST card.
    pub card_line: usize,
    /// Wing lift coefficient (after the tail correction).
    pub lift_coefficient_wing: f64,
    /// Aircraft lift coefficient.
    pub lift_coefficient_total: f64,
    /// Flap contribution [deg].
    pub flap_alpha_deg: f64,
    /// Centre of gravity [% T(ERS)].
    pub cg_pct_ref_chord: f64,
    /// Tail lift coefficient.
    pub tail_lift_coefficient: f64,
    /// Elevator deflection eta [deg].
    pub elevator_deflection_deg: f64,
    /// Zero-lift angle difference wing - tail Delta alpha_H used [deg].
    pub tail_incidence_difference_deg: f64,
}

fn points(polyline: &Polyline) -> Vec<PolylinePoint> {
    polyline
        .x
        .iter()
        .zip(&polyline.f)
        .map(|(&y_m, &value)| PolylinePoint { y_m, value })
        .collect()
}

fn pair_points(pairs: &[f64]) -> Vec<PolylinePoint> {
    pairs
        .chunks_exact(2)
        .map(|pair| PolylinePoint {
            y_m: pair[0],
            value: pair[1],
        })
        .collect()
}

pub(super) fn planform(planform: &Planform) -> PlanformOut {
    PlanformOut {
        chord: pair_points(&planform.chord_pairs),
        leading_edge: pair_points(&planform.leading_edge_pairs),
        half_span_m: planform.half_span_m,
        tip_chord_m: planform.tip_chord_m,
        tip_ellipse_length_m: planform.ellipse_length_m,
        tip_ellipse_leading_edge_offset_m: planform.ellipse_le_offset_m,
    }
}

pub(super) fn geometry(geometry: &Geometry) -> GeometryOut {
    GeometryOut {
        title: geometry.title.clone(),
        half_span_m: geometry.half_span_m,
        area_m2: geometry.area_m2,
        aspect_ratio: geometry.aspect_ratio,
        planform: planform(&geometry.planform),
        shear_centre_line: points(&geometry.shear_center_line),
        neutral_point_x_m: geometry.neutral_point_x_m,
        stations_y_m: geometry.stations_m.clone(),
        ballast_mass_per_length: points(&geometry.ballast_mass_per_length),
        ballast_x: points(&geometry.ballast_x),
        ballast_mass_kg: geometry.ballast_mass_kg,
        ballast_cg_x_m: geometry.ballast_cg_x_m,
    }
}

pub(super) fn distributions(runs: &[Vec<Distribution>]) -> Vec<MlthRun> {
    runs.iter()
        .enumerate()
        .map(|(index, run)| MlthRun {
            mlth_number: index + 1,
            distributions: run.iter().map(distribution).collect(),
        })
        .collect()
}

fn distribution(distribution: &Distribution) -> DistributionOut {
    DistributionOut {
        number: distribution.number,
        symmetry: if distribution.symmetry < 0 {
            Symmetry::Antisymmetric
        } else {
            Symmetry::Symmetric
        },
        lift_coefficient: distribution.lift_coefficient,
        stations: (0..distribution.y_m.len())
            .map(|n| DistributionStation {
                multhopp_index: n + 1,
                y_m: distribution.y_m[n],
                chord_m: distribution.chord_m[n],
                alpha_deg: distribution.alpha_rad[n] * RAD_TO_DEG,
                gamma: distribution.gamma[n],
                induced_alpha_deg: distribution.induced_alpha_rad[n] * RAD_TO_DEG,
                local_lift_coefficient: distribution.local_lift_coefficient[n],
            })
            .collect(),
    }
}

pub(super) fn load_case(record: &LoadCaseRecord, deck: &DeckText) -> LoadCaseOut {
    let result = &record.result;
    let kind = match deck.card_at(result.line).as_str() {
        "LAST" => LoadCaseKind::Last,
        "LADA" => LoadCaseKind::NeutralPoint,
        "LFS" => LoadCaseKind::Lfs,
        "LAKO" => LoadCaseKind::Lako,
        _ => LoadCaseKind::Unknown,
    };
    let title = match kind {
        LoadCaseKind::Last => deck.decode(&record.title),
        _ => String::new(),
    };
    LoadCaseOut {
        number: record.number,
        card_line: result.line,
        kind,
        title,
        load_factor: result.load_factor,
        card_load_factor: result.card_load_factor,
        speed_kmh: result.speed_kmh,
        dynamic_pressure_pa: result.dynamic_pressure_pa,
        mass_kg: result.mass_kg,
        non_lifting_mass_kg: result.non_lifting_mass_kg,
        ballast_kg: result.ballast_kg,
        lift_coefficient_wing: result.lift_coefficient_wing,
        lift_coefficient_total: result.lift_coefficient_total,
        flap_alpha_deg: result.flap_alpha_rad * RAD_TO_DEG,
        cg_pct_ref_chord: result.cg_pct_ref_chord,
        root_torsion_moment_first_pass_n_m: result.root_torsion_first_pass_n_m,
        distribution_numbers: result.distribution_numbers.clone(),
        stations: record
            .stations_m
            .iter()
            .zip(&result.stations)
            .map(|(&y_m, loads)| LoadStationOut {
                y_m,
                shear_force_n: loads.shear_force_n,
                bending_moment_n_m: loads.bending_moment_n_m,
                torsion_moment_n_m: loads.torsion_moment_n_m,
                chord_m: loads.chord_m,
                cg_chord_fraction: loads.cg_chord_frac,
                pitching_moment_coefficient: loads.cm,
                local_lift_coefficient: loads.ca_local,
                x_factor: loads.x_factor,
            })
            .collect(),
        point_loads: result
            .point_loads
            .iter()
            .map(|p| PointLoadOut {
                card_line: p.line,
                y_m: p.y_m,
                force_n: p.force_n,
                x_m: p.x_m,
                torsion_moment_n_m: p.torsion_moment_n_m,
                bending_moment_n_m: p.bending_moment_n_m,
            })
            .collect(),
    }
}

/// Highest LAKO V index of the speed table.
const MAX_V_INDEX: usize = 8;
/// LAKO case code of gust slot d: c = d + 12 (d = 1..8).
const GUST_CODE_OFFSET: usize = 12;

pub(super) fn regulation_envelope(entry: &LfsEnvelope) -> RegulationEnvelope {
    let envelope = &entry.envelope;
    let regulation = Regulation::by_id(envelope.regulation);
    RegulationEnvelope {
        card_line: entry.line,
        regulation: envelope.regulation.to_string(),
        regulation_title: regulation.map(|r| r.title.to_string()).unwrap_or_default(),
        rules: match envelope.rules {
            Rules::Lfs => EnvelopeRules::Lfs,
            Rules::Lfsm => EnvelopeRules::Lfsm,
        },
        custom_tables: envelope.custom_tables,
        stall_speed_kmh: envelope.v_s_kmh,
        stall_speed_flaps_kmh: envelope.v_s0_kmh,
        flap_speed_kmh: envelope.v_f_kmh,
        manoeuvre_speed_kmh: envelope.v_a_kmh,
        dive_speed_kmh: envelope.v_d_kmh,
        mass_ratio: envelope.mass_ratio,
        gust_alleviation_factor: envelope.gust_alleviation,
        gust_slope_per_kmh: envelope.gust_slope_per_kmh,
        // slot 0 of the original's speed table holds dCA/dalpha
        lift_slope_per_rad: envelope.speeds_by_index[0],
        speeds: (1..=MAX_V_INDEX)
            .map(|v_index| EnvelopeSpeed {
                v_index,
                name: regulation
                    .and_then(|r| r.speed(v_index))
                    .map(|speed| speed.key.to_string()),
                speed_kmh: envelope.speeds_by_index[v_index],
            })
            .collect(),
        gust_load_factors: (1..envelope.gust_load_factors.len())
            .map(|slot| {
                let case_code = slot + GUST_CODE_OFFSET;
                let gust = regulation.and_then(|r| r.gust(case_code));
                GustLoadFactor {
                    case_code,
                    name: gust.map(|g| g.key.to_string()),
                    gust_speed_m_per_s: gust.map(|g| g.u_m_per_s),
                    load_factor: envelope.gust_load_factors[slot],
                }
            })
            .collect(),
    }
}

pub(super) fn lstb(result: &LstbResult) -> LstbOut {
    let (data, wing) = (&result.data, &result.wing);
    LstbOut {
        card_line: result.line,
        elevator_chord_pct: data.elevator_chord_pct,
        tail_aspect_ratio: data.tail_aspect_ratio,
        downwash_parameter: data.beta_l,
        tail_height_m: data.z_l_m,
        half_span_m: wing.half_span_m,
        aspect_ratio: wing.aspect_ratio,
        wing_area_m2: wing.wing_area_m2,
        wing_lift_slope_per_rad: wing.lift_slope_per_rad,
        tail_arm_m: wing.tail_arm_m,
        tail_area_m2: wing.tail_area_m2,
        fuselage_neutral_point_shift_m: wing.fuselage_np_shift_m,
        tail_lever_m: wing.tail_lever_m,
        ref_chord_m: wing.ref_chord_m,
        downwash_factor: result.downwash_factor,
        elevator_effectiveness: result.elevator_effectiveness,
        tail_lift_slope_per_rad: result.tail_lift_slope_per_rad,
        aircraft_lift_slope_per_rad: result.aircraft_lift_slope_per_rad,
        tail_volume_coefficient: result.tail_volume,
        profile_neutral_point_pct_ref_chord: result.profile_np_pct_ref_chord,
        aircraft_neutral_point_pct_ref_chord: result.aircraft_np_pct_ref_chord,
        rows: result
            .rows
            .iter()
            .map(|row| LstbRowOut {
                load_case: row.case.load_case,
                card_line: row.case.line,
                lift_coefficient_wing: row.case.ca_wing,
                lift_coefficient_total: row.case.ca_total,
                flap_alpha_deg: row.case.alpha_flap_rad * RAD_TO_DEG,
                cg_pct_ref_chord: row.case.cg_pct_ref_chord,
                tail_lift_coefficient: row.ca_tail,
                elevator_deflection_deg: row.elevator_deg,
                tail_incidence_difference_deg: row.dalpha_h_deg,
            })
            .collect(),
    }
}
