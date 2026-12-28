//! The regulation load generator (`mulabit_core::project::regulation`)
//! against the former hand calculation of the Legacy example
//! (`loads.py`, `gen_rumpf.py`; examples/legacy/SOURCES.md):
//!
//! * formula level: `cs23` fed with the numbers of loads.py reproduces
//!   every one of its 68 tail loads, its elevator angles and its fuselage
//!   loads; the only differences are the documented corrections (SI gust
//!   formula instead of the rounded 1/498, symmetric tail inertia in
//!   23.427, wing lift n W - L_H in the elevator angle);
//! * project level: `examples/legacy/LEGACY_PROJECT.json` (source
//!   "regulation") generates the cases with the coefficients of the
//!   computed wing; the deviations from the explicit cases
//!   (`LEGACY_PROJECT_EXPLICIT.json`) are bounded and explained in
//!   docs/PROJECT.md, section "Load generation".

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::consts::{DEG_TO_RAD, G0};
use mulabit_core::consts::{KMH_PER_MS, M_PER_IN, M_PER_S_PER_KT};
use mulabit_core::project::regulation::cs23::*;
use mulabit_core::project::regulation::engine::Engine;
use mulabit_core::project::{self, summary, AirplaneCategory, Built};
use mulabit_core::tolerance::{FLOAT_EXACT, ROUNDING_NOISE};
use std::path::PathBuf;

/// Tail and fuselage loads against the numbers of loads.py and
/// gen_rumpf.py without a gust [N, N m]: the same formulas; the rest
/// (measured 0.008 N in loads of up to 5 kN, 2e-6) is of the size of
/// rounded unit conversions in the script.
const LOADS_PY_FORCE_N: f64 = 0.05;
/// Relative gust difference of the SI formula: rho0/2 (exact) instead
/// of 1/498 lb/(kt ft/s ft^2) (498.6 unrounded): 0.10 %; measured need
/// 1.07e-3, 1.2e-3 keeps a margin of 12 %. Larger values would hide a
/// wrong gust formula term.
const GUST_FORMULA_RELATIVE: f64 = 1.2e-3;
/// Elevator angle with the wing lift of loads.py [deg]: the same formula,
/// the same relative rest as above (measured need 2e-5).
const LOADS_PY_ELEVATOR_DEG: f64 = 1e-4;
/// Size of the correction n W - L_H of the wing lift in the elevator angle
/// [deg], not a numerical tolerance: the tail load of up to 5 kN changes
/// the wing lift and with it the downwash at the tail (largest 0.95 deg).
const WING_LIFT_CORRECTION_DEG: f64 = 1.1;
/// Gust alleviation factors against loads.py [-]: the same formula,
/// the same relative rest as above (measured need 4.1e-6).
const LOADS_PY_GUST_FACTOR: f64 = 1e-5;
/// Forces and moments of gen_rumpf.py [N, N m]: written here with three
/// decimals (5e-4), as much again for the rest above.
const GEN_RUMPF_PRINTED: f64 = 1e-3;
/// Position of gen_rumpf.py [m]: written here with six decimals.
const GEN_RUMPF_POSITION_M: f64 = 1e-6;
/// Slopes [1/rad], wash factor and zero-lift moments [-] of the vortex
/// lattice against the values recorded here: a regression, not a hand
/// value. The largest difference is 7.4e-4 of a slope of 4.5 (0.02 %); a
/// change of the method moved them by 1 % and more (see the comments
/// there).
const LATTICE_COEFFICIENT: f64 = 1e-3;
/// Wing-body aerodynamic centre against the recorded value [% MAC]:
/// written with two decimals (measured 0.0025).
const AERODYNAMIC_CENTER_MAC_PCT: f64 = 0.01;
/// Load factors of the generated against the explicit wing cases [-], a
/// known deviation: the gust cases use the wing slope 4.534 of the lattice
/// instead of Helmbold 4.888, i.e. 7 % of a gust increment of up to 3.2
/// (measured 0.23).
const EXPLICIT_LOAD_FACTOR: f64 = 0.25;
/// Nose-gear forces against the hand script [N]: 1 mm in the arm from the
/// main gear to the forward CG (0.427 m) is 0.23 % = 11 N, and the script
/// takes the CG from the handbook in tenths of an inch (measured 6 N).
const NOSE_GEAR_FORCE_N: f64 = 10.0;
/// Reserve factors against the recorded values [-]: a regression, written
/// with three decimals (5e-4), as much again for the platform.
const RESERVE_FACTOR: f64 = 1e-3;
/// Relief of the tail load by the raised flap against q S c dc_m / l_H
/// [-]: the same closed formula, so only noise of the difference of two
/// loads (measured 1.5e-8); any other term is far above it.
const FLAP_RELIEF_RELATIVE: f64 = 1e-6;
/// Lever of the fin load against the recorded value [m]: written with
/// three decimals (5e-4), as much again for the fin deck behind it.
const FIN_LEVER_M: f64 = 1e-3;
/// Tail load of the down gust at VD, generated against the hand script
/// [N], a known deviation: the tail slope of the lattice is 8 % below that
/// of the script, on a gust increment of about 1840 N (147 N). The rear
/// fuselage gets the same load and the same bound.
const TAIL_GUST_VD_N: f64 = 175.0;
/// Fin loads against the hand script [-], a known deviation: the sweep of
/// the fin lowers its slope by 0.5 % (gust: 0.6 % with K_gt), which the
/// script does not know.
const FIN_SWEEP_RELATIVE: f64 = 8e-3;
/// Stall speeds against VS = sqrt(2 m g/(rho0 S CL)) [-]: the wing area is
/// written here as 7.66 m^2; half of its last digit is 6.5e-4 in S and,
/// under the root, 3.3e-4 in VS (measured 2.9e-4).
const STALL_SPEED_RELATIVE: f64 = 5e-4;
/// Half of the last digit of the point loads in the generated cases:
/// forces are rounded to 0.1 N, moments to 0.01 N m.
const POINT_FORCE_ROUNDING_N: f64 = 0.05;
const POINT_MOMENT_ROUNDING_N_M: f64 = 0.005;
/// Tolerance of the root shear of a ground case [N]: the LADA masses are
/// rounded to 0.1 kg (n g 0.05 kg = 1.3 N at n = 2.67), the PKTL forces to
/// 0.1 N.
const GROUND_ROOT_SHEAR_TOLERANCE_N: f64 = 1.5;

/// loads.py: name, aerodynamic tail load L [N], net L - n m_H g [N],
/// effective elevator angle [deg].
const LOADS_PY: &[(&str, f64, f64, f64)] = &[
    (
        "421 VA n+4.4 862 10%",
        -1865.4430794767022,
        -2167.4878994767023,
        -9.98920592303627,
    ),
    (
        "421 VD n+4.4 862 10%",
        -4165.153369572022,
        -4467.198189572022,
        -1.7796671047225545,
    ),
    (
        "421 VC n-2.2 862 10%",
        -1135.5289560354104,
        -984.5065460354103,
        4.145692891474812,
    ),
    (
        "421 VD n+0.0 862 10%",
        -3147.773845440022,
        -3147.773845440022,
        1.2477623536684432,
    ),
    (
        "421 VA n+4.4 862 25%",
        -339.3737932787028,
        -641.4186132787029,
        -5.898493691008463,
    ),
    (
        "421 VD n+4.4 862 25%",
        -2639.084083374022,
        -2941.1289033740222,
        -0.6775599872080137,
    ),
    (
        "421 VC n-2.2 862 25%",
        -1898.5635991344102,
        -1747.5411891344102,
        3.0907286336200372,
    ),
    (
        "421 VD n+0.0 862 25%",
        -3147.773845440022,
        -3147.773845440022,
        1.2477623536684432,
    ),
    (
        "421 VA n+4.4 998 10%",
        -2159.942742066406,
        -2461.987562066406,
        -9.992838782423842,
    ),
    (
        "421 VD n+4.4 998 10%",
        -4325.9413612020735,
        -4627.986181202074,
        -2.258126018893888,
    ),
    (
        "421 VC n-2.2 998 10%",
        -1055.1349602203848,
        -904.1125502203847,
        4.603685626737318,
    ),
    (
        "421 VD n+0.0 998 10%",
        -3147.773845440022,
        -3147.773845440022,
        1.2477623536684432,
    ),
    (
        "421 VA n+4.4 998 25%",
        -392.69146842332907,
        -694.7362884233291,
        -5.900804042227638,
    ),
    (
        "421 VD n+4.4 998 25%",
        -2558.6900875589968,
        -2860.734907558997,
        -0.9818404499921559,
    ),
    (
        "421 VC n-2.2 998 25%",
        -1938.7605970419231,
        -1787.738187041923,
        3.381993436740723,
    ),
    (
        "421 VD n+0.0 998 25%",
        -3147.773845440022,
        -3147.773845440022,
        1.2477623536684432,
    ),
    (
        "421 VF n+2.0 Kl 862 10%",
        -1489.7422224440213,
        -1627.0353224440214,
        -10.107634245854296,
    ),
    (
        "421 VF n+2.0 Kl 862 25%",
        -796.0743650812943,
        -933.3674650812943,
        -6.884132346853595,
    ),
    (
        "421 VF n+2.0 Kl 998 10%",
        -1562.827673184954,
        -1700.120773184954,
        -11.50705649248973,
    ),
    (
        "421 VF n+2.0 Kl 998 25%",
        -759.5316397108281,
        -896.8247397108281,
        -7.774108134166801,
    ),
    (
        "423a VA hoch 862 10%",
        -4168.19905149185,
        -4236.84560149185,
        -9.586094072855357,
    ),
    (
        "423a VA tief 862 10%",
        2009.6267025606267,
        1940.9801525606267,
        6.973905927144645,
    ),
    (
        "423a VA hoch 862 25%",
        -3821.3651228104864,
        -3890.0116728104863,
        -8.656386747394492,
    ),
    (
        "423a VA tief 862 25%",
        2356.46063124199,
        2287.81408124199,
        7.90361325260551,
    ),
    (
        "423a VA hoch 998 10%",
        -4825.473199623574,
        -4894.1197496235745,
        -9.586919722716168,
    ),
    (
        "423a VA tief 998 10%",
        2326.3920580321146,
        2257.7455080321147,
        6.9730802772838345,
    ),
    (
        "423a VA hoch 998 25%",
        -4423.825182886511,
        -4492.471732886512,
        -8.656911827217028,
    ),
    (
        "423a VA tief 998 25%",
        2728.0400747691774,
        2659.3935247691775,
        7.903088172782973,
    ),
    (
        "423b VA auf n1 862 10%",
        -2317.644860685903,
        -2386.291410685903,
        -4.625582297390643,
    ),
    (
        "423b VA ab n4.4 862 10%",
        -627.084393256411,
        -929.129213256411,
        -6.669717698500983,
    ),
    (
        "423b VA auf n1 862 25%",
        -1970.8109320045392,
        -2039.457482004539,
        -3.695874971929778,
    ),
    (
        "423b VA ab n4.4 862 25%",
        898.9848929415884,
        596.9400729415884,
        -2.5790054664731756,
    ),
    (
        "423b VD auf n1 862 10%",
        -4021.7713411141704,
        -4090.4178911141703,
        0.09550666307055801,
    ),
    (
        "423b VD ab n4.4 862 10%",
        -3522.378493018782,
        -3824.423313018782,
        -1.3154635637589862,
    ),
    (
        "423b VD auf n1 862 25%",
        -3674.937412432807,
        -3743.583962432807,
        0.3459855534147717,
    ),
    (
        "423b VD ab n4.4 862 25%",
        -1996.3092068207827,
        -2298.3540268207826,
        -0.21335644624444544,
    ),
    (
        "423b VA auf n1 998 10%",
        -2582.3825777985858,
        -2651.0291277985857,
        -4.393088552916168,
    ),
    (
        "423b VA ab n4.4 998 10%",
        -827.10073506355,
        -1129.14555506355,
        -6.906669952223838,
    ),
    (
        "423b VA auf n1 998 25%",
        -2180.734561061523,
        -2249.381111061523,
        -3.463080657417031,
    ),
    (
        "423b VA ab n4.4 998 25%",
        940.1505385795269,
        638.1057185795269,
        -2.8146352120276346,
    ),
    (
        "423b VD auf n1 998 10%",
        -4159.899049295673,
        -4228.545599295673,
        -0.08659733444560812,
    ),
    (
        "423b VD ab n4.4 998 10%",
        -3581.5815018377975,
        -3883.6263218377976,
        -1.7205591427258196,
    ),
    (
        "423b VD auf n1 998 25%",
        -3758.2510325586104,
        -3826.8975825586103,
        0.2034675675775123,
    ),
    (
        "423b VD ab n4.4 998 25%",
        -1814.3302281947208,
        -2116.375048194721,
        -0.4442735738240889,
    ),
    (
        "425 VC +50fps 862 10%",
        736.1932269744402,
        667.5466769744403,
        -0.06947879987990555,
    ),
    (
        "425 VC -50fps 862 10%",
        -4487.075901419079,
        -4555.722451419079,
        -0.06947879987990635,
    ),
    (
        "425 VD +25fps 862 10%",
        -1572.2201887848096,
        -1640.8667387848095,
        0.5597102040341254,
    ),
    (
        "425 VD -25fps 862 10%",
        -5185.772740337053,
        -5254.419290337053,
        0.5597102040341254,
    ),
    (
        "425 VF +25fps 862 10%",
        -546.2556312694508,
        -614.9021812694507,
        -5.680240368650121,
    ),
    (
        "425 VF -25fps 862 10%",
        -1970.7835753767738,
        -2039.4301253767737,
        -5.680240368650122,
    ),
    (
        "425 VC +50fps 862 25%",
        1083.0271556558037,
        1014.3806056558037,
        0.41005040823590067,
    ),
    (
        "425 VC -50fps 862 25%",
        -4140.2419727377155,
        -4208.888522737716,
        0.41005040823590067,
    ),
    (
        "425 VD +25fps 862 25%",
        -1225.3862601034461,
        -1294.032810103446,
        0.8101890943783392,
    ),
    (
        "425 VD -25fps 862 25%",
        -4838.938811655689,
        -4907.58536165569,
        0.8101890943783392,
    ),
    (
        "425 VF +25fps 862 25%",
        -199.42170258808733,
        -268.0682525880873,
        -4.0684894191497705,
    ),
    (
        "425 VF -25fps 862 25%",
        -1623.9496466954104,
        -1692.5961966954103,
        -4.068489419149774,
    ),
    (
        "425 VC +50fps 998 10%",
        743.8941208209783,
        675.2475708209784,
        -0.27765731590831705,
    ),
    (
        "425 VC -50fps 998 10%",
        -4567.86224600655,
        -4636.50879600655,
        -0.27765731590831705,
    ),
    (
        "425 VD +25fps 998 10%",
        -1578.1543739515112,
        -1646.800923951511,
        0.45096954172245934,
    ),
    (
        "425 VD -25fps 998 10%",
        -5252.9240059112835,
        -5321.570555911284,
        0.45096954172245934,
    ),
    (
        "425 VF +25fps 998 10%",
        -570.7319150352793,
        -639.3784650352793,
        -6.379951491967837,
    ),
    (
        "425 VF -25fps 998 10%",
        -2019.392742351878,
        -2088.039292351878,
        -6.379951491967839,
    ),
    (
        "425 VC +50fps 998 25%",
        1145.5421375580413,
        1076.8955875580414,
        0.27765731590831705,
    ),
    (
        "425 VC -50fps 998 25%",
        -4166.214229269486,
        -4234.860779269487,
        0.2776573159083178,
    ),
    (
        "425 VD +25fps 998 25%",
        -1176.5063572144484,
        -1245.1529072144483,
        0.7410344437455801,
    ),
    (
        "425 VD -25fps 998 25%",
        -4851.275989174221,
        -4919.922539174221,
        0.7410344437455794,
    ),
    (
        "425 VF +25fps 998 25%",
        -169.08389829821635,
        -237.73044829821634,
        -4.513477312806374,
    ),
    (
        "425 VF -25fps 998 25%",
        -1617.744725614815,
        -1686.391275614815,
        -4.513477312806374,
    ),
];

/// The aircraft of loads.py in numbers.
fn loads_py_aircraft() -> Aircraft {
    let a_w = helmbold_lift_slope_per_rad(7.88);
    let fs_lemac = 83.78;
    let mac_in = 40.16;
    let cg = |h: f64| (fs_lemac + h * mac_in) * M_PER_IN;
    let s_v = 0.70;
    let h_v = 0.89;
    Aircraft {
        category: AirplaneCategory::Utility,
        rho0: 1.225,
        wing_area_m2: 7.66,
        wing_span_m: 7.77,
        wing_mac_m: mac_in * M_PER_IN,
        pitch_surface_role: Default::default(),
        tail_x_m: 238.6 * M_PER_IN,
        tail_area_m2: 1.206_120_126_535_898,
        tail_half_span_m: 50.34 * M_PER_IN,
        tail_mass_kg: 7.0,
        // loads.py: i_H from delta = 0 at VC, n = 1, 998 kg, 17.5 % MAC
        delta_alpha_h_deg: 3.521_043_121_954_253,
        elevator_full_effective_deg: 0.69 * 0.6 * 20.0,
        fin: Some(Fin {
            area_m2: s_v,
            mean_chord_m: 0.79,
            center_of_pressure_x_m: 249.0 * M_PER_IN,
            center_of_pressure_height_m: 0.60,
            // loads.py has no 23.441(a)(1) rudder case
            rudder_full_effective_deg: None,
        }),
        fuselage_length_m: 270.25 * M_PER_IN,
        pitch_gyration_ratio: 0.38,
        yaw_gyration_ratio: 0.39,
        n_positive: 4.4,
        n_negative: -2.2,
        n_flaps: Some(2.0),
        vc_kmh: 220.0 * (M_PER_S_PER_KT * KMH_PER_MS),
        vd_kmh: 304.4 * (M_PER_S_PER_KT * KMH_PER_MS),
        vf_kmh: Some(120.0 * (M_PER_S_PER_KT * KMH_PER_MS)),
        masses: vec![
            MassPoint {
                name: "862".into(),
                mass_kg: 861.8,
                va_kmh: 158.0 * (M_PER_S_PER_KT * KMH_PER_MS),
            },
            MassPoint {
                name: "998".into(),
                mass_kg: 998.0,
                va_kmh: 170.0 * (M_PER_S_PER_KT * KMH_PER_MS),
            },
        ],
        cgs: vec![
            CgPoint {
                label: "10%".into(),
                x_m: cg(0.10),
                x_by_mass_m: Vec::new(),
            },
            CgPoint {
                label: "25%".into(),
                x_m: cg(0.25),
                x_by_mass_m: Vec::new(),
            },
        ],
        aero: AeroCoefficients {
            wing_lift_slope_per_rad: a_w,
            tail_lift_slope_per_rad: helmbold_lift_slope_per_rad(
                (2.0 * 50.34 * M_PER_IN).powi(2) / 1.206_120_126_535_898,
            ),
            wash_factor: 1.0 - 2.0 * a_w / (std::f64::consts::PI * 7.88),
            // 25 % wing - 5 % fuselage/nacelle
            wing_body_aerodynamic_center_x_m: (fs_lemac + 0.20 * mac_in) * M_PER_IN,
            cm0_clean: -0.10,
            cm0_flaps: -0.21,
            high_speed_flap: None,
            fin_lift_slope_per_rad: helmbold_lift_slope_per_rad(1.55 * h_v * h_v / s_v),
        },
        lift_limits: Default::default(),
        yawing_loads: None,
        engine_failure: None,
        canard_wash: Default::default(),
        gust_altitude: None,
        landing_mass_kg: None,
    }
}

/// loads.py name of a generated value ("425 VC +15.2m/s" -> "+50fps").
fn loads_py_name(label: &str, value: &TailValue) -> String {
    let label = label
        .replace("+15.2m/s", "+50fps")
        .replace("-15.2m/s", "-50fps")
        .replace("+7.6m/s", "+25fps")
        .replace("-7.6m/s", "-25fps");
    let mass = ["862", "998"][value.mass];
    let cg = ["10%", "25%"][value.cg];
    format!("{label} {mass} {cg}")
}

#[test]
fn cs23_reproduces_the_tail_loads_of_loads_py() {
    let ac = loads_py_aircraft();
    let mut matched = 0;
    for condition in tail_conditions(&ac) {
        for value in &condition.values {
            let name = loads_py_name(&condition.label, value);
            let &(_, lift, net, elevator) = LOADS_PY
                .iter()
                .find(|row| row.0 == name)
                .unwrap_or_else(|| panic!("{name} not in loads.py"));
            matched += 1;
            // gust cases: the increment differs by the SI formula
            let tolerance = if name.starts_with("425") {
                LOADS_PY_FORCE_N
                    + GUST_FORMULA_RELATIVE
                        * (lift
                            - ac.balance(
                                1.0,
                                value.mass,
                                ac.cgs[value.cg].x_m,
                                value.speed_kmh,
                                if name.contains("VF") { -0.21 } else { -0.10 },
                            ))
                        .abs()
            } else {
                LOADS_PY_FORCE_N
            };
            // the script gives the tail mass n = 1 in a gust, the program the
            // load factor of the gust
            let gust_inertia = if name.starts_with("425") {
                let sign = if name.contains('+') { 1.0 } else { -1.0 };
                let gust = if name.contains("50fps") { 15.24 } else { 7.62 };
                // 23.341(c) with the wing slope at the wing loading
                let loading = ac.masses[value.mass].mass_kg * G0 / ac.wing_area_m2;
                let dn = ac.gust_factor(value.mass).1
                    * 1.225
                    * gust
                    * (value.speed_kmh / 3.6)
                    * ac.aero.wing_lift_slope_per_rad
                    / (2.0 * loading);
                assert!(
                    (value.load_factor - 1.0 - sign * dn).abs() < FLOAT_EXACT * dn,
                    "{name}: n {} vs 1 + {sign} * {dn}",
                    value.load_factor
                );
                sign * dn * ac.tail_mass_kg * G0
            } else {
                0.0
            };
            assert!(
                (value.lift_n - lift).abs() < tolerance,
                "{name}: L {} vs {lift}",
                value.lift_n
            );
            assert!(
                (value.net_n + gust_inertia - net).abs() < tolerance,
                "{name}: net {} vs {net}",
                value.net_n
            );
            // elevator: loads.py takes the wing lift n W (not n W - L_H);
            // with that, the formula is the same
            let loads_py_elevator = ac.elevator_effective_deg(
                value.lift_n,
                if name.starts_with("425") {
                    1.0
                } else {
                    value.load_factor
                } * ac.masses[value.mass].mass_kg
                    * G0,
                value.speed_kmh,
            ) - value.gust_alpha_rad / DEG_TO_RAD;
            assert!(
                (loads_py_elevator - elevator).abs() < LOADS_PY_ELEVATOR_DEG,
                "{name}: elevator {loads_py_elevator} vs {elevator}"
            );
            assert!(
                (value.elevator_effective_deg - elevator).abs() < WING_LIFT_CORRECTION_DEG,
                "{name}: elevator {} vs {elevator}",
                value.elevator_effective_deg
            );
        }
    }
    assert_eq!(matched, LOADS_PY.len());
    // wing gust alleviation (SOURCES.md: 0.773 / 0.786)
    assert!((ac.gust_factor(0).1 - 0.772_581_619_527_376_8).abs() < LOADS_PY_GUST_FACTOR);
    assert!((ac.gust_factor(1).1 - 0.785_669_900_505_515_7).abs() < LOADS_PY_GUST_FACTOR);
}

fn tail_values(ac: &Aircraft) -> Vec<(String, TailValue)> {
    tail_conditions(ac)
        .into_iter()
        .flat_map(|c| {
            c.values
                .iter()
                .map(|v| (loads_py_name(&c.label, v), v.clone()))
                .collect::<Vec<_>>()
        })
        .collect()
}

#[test]
fn cs23_reproduces_the_fuselage_loads_of_gen_rumpf_py() {
    let ac = loads_py_aircraft();
    // fin, rudder, tail cone 10 kg at the HT load point (gen_rumpf.py)
    let aft = [PointMass {
        mass_kg: 10.0,
        x_m: ac.tail_x_m,
    }];
    // no landing gear among them: flight and ground masses are the same
    let rear = rear_fuselage_loads(
        &ac,
        &tail_values(&ac),
        &aft,
        &aft,
        None,
        LANDING_INERTIA_LOAD_FACTOR,
    );
    // 23.473(g) with a larger landing inertia load factor: the tail
    // inertia scales with it
    let heavy = rear_fuselage_loads(&ac, &tail_values(&ac), &aft, &aft, None, 3.2);
    let landing = heavy.last().unwrap();
    assert_eq!(landing.title, "473 Landung n=3.20 Massen");
    assert!(
        (landing.vertical_force_n
            - 3.2 / LANDING_INERTIA_LOAD_FACTOR * rear.last().unwrap().vertical_force_n)
            .abs()
            < ROUNDING_NOISE,
        "{}",
        landing.vertical_force_n
    );
    let gust = GUST_FORMULA_RELATIVE * 1840.0; // HT gust increment at VD
                                               // (title, F_V, F_H, M_D, tolerance of F_V) of gen_rumpf.py
                                               // tail cases: with the tail loads of loads.py, for every weight of the
                                               // fuselage masses that are added later the smallest and the largest
                                               // load are among the chosen cases
    let (tail, others): (Vec<_>, Vec<_>) = rear.iter().partition(|l| l.title.starts_with("HLW"));
    // the unsymmetrical load of every tail case is a candidate; the hand
    // calculation is that of the largest tail load
    let others: Vec<_> = others
        .into_iter()
        .filter(|l| l.paragraph != "23.427(b)" || l.title.ends_with("425 VD -25fps 998 10%"))
        .collect();
    let mass_kg = 17.0; // tail and tail cone
    let factors: std::collections::HashMap<String, f64> = tail_values(&ac)
        .into_iter()
        .map(|(name, v)| (name, v.load_factor))
        .collect();
    let hand = |name: &str| {
        let row = LOADS_PY.iter().find(|row| row.0 == name).unwrap();
        (row.1 - factors[name] * mass_kg * G0, factors[name])
    };
    // the gust at VC is about twice that at VD, with the load factor of the
    // same formula on 17 kg
    let vc_gust = 2.2 * gust;
    for load in &tail {
        let (force, n) = hand(load.title.trim_start_matches("HLW "));
        assert!(
            (load.vertical_force_n - force).abs() < vc_gust,
            "{}",
            load.title
        );
        assert_eq!(load.inertia_load_factor, n);
    }
    for added_kg in (0..=200).step_by(5).map(f64::from) {
        let with = |(force, n): (f64, f64)| force - n * added_kg * G0;
        let all: Vec<f64> = LOADS_PY.iter().map(|row| with(hand(row.0))).collect();
        let chosen: Vec<f64> = tail
            .iter()
            .map(|l| with((l.vertical_force_n, l.inertia_load_factor)))
            .collect();
        let low = |v: &[f64]| v.iter().copied().fold(f64::INFINITY, f64::min);
        let high = |v: &[f64]| v.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        assert!((low(&all) - low(&chosen)).abs() < vc_gust, "{added_kg} kg");
        assert!(
            (high(&all) - high(&chosen)).abs() < vc_gust,
            "{added_kg} kg"
        );
    }
    let expected = [
        // corrected: the tail inertia is symmetric, only the
        // aerodynamic load is unsymmetric (gen_rumpf.py: -4515.0, 490.9)
        (
            "427(b) 425 VD -25fps 998 10%",
            0.83 * -5252.924 - factors["425 VD -25fps 998 10%"] * mass_kg * G0,
            0.0,
            0.17 * 5252.924 * 4.0 / (3.0 * std::f64::consts::PI) * 50.34 * M_PER_IN,
            gust,
        ),
        (
            "443 SLW-Boe VC 15.2 m/s",
            -1677.049,
            1492.183,
            895.310,
            LOADS_PY_FORCE_N,
        ),
        (
            "441 SLW 15 Grad Schieben VA",
            -1416.254,
            2030.216,
            1218.130,
            LOADS_PY_FORCE_N,
        ),
        (
            "473 Landung n=2.67 Massen",
            -445.124,
            0.0,
            0.0,
            LOADS_PY_FORCE_N,
        ),
    ];
    assert_eq!(others.len(), expected.len());
    for (load, (title, f_v, f_h, m_d, tol)) in others.iter().zip(expected) {
        assert_eq!(load.title, title);
        assert!(
            (load.vertical_force_n - f_v).abs() < tol,
            "{title}: F_V {} vs {f_v}",
            load.vertical_force_n
        );
        // the fin gust: SI formula
        let from_gust = |value: f64| LOADS_PY_FORCE_N + GUST_FORMULA_RELATIVE * value;
        assert!(
            (load.horizontal_force_n - f_h).abs() < from_gust(f_h),
            "{title}: F_H {} vs {f_h}",
            load.horizontal_force_n
        );
        assert!(
            (load.torsion_moment_n_m - m_d).abs() < from_gust(m_d),
            "{title}: M_D {} vs {m_d}",
            load.torsion_moment_n_m
        );
        assert!((load.vertical_force_x_m - ac.tail_x_m).abs() < ROUNDING_NOISE);
    }
    let fwd = forward_fuselage_loads(
        &loads_py_aircraft(),
        &[PointMass {
            mass_kg: 255.0,
            x_m: 1.016,
        }],
        &[PointMass {
            mass_kg: 255.0,
            x_m: 1.016,
        }],
        Some(installed(Engine {
            power_kw: 310.0 * 0.7457,
            rpm: 2700.0,
            takeoff_power_kw: 310.0 * 0.7457,
            takeoff_rpm: 2700.0,
            torque_factor: engine_torque_factor(6).unwrap(),
            ..Default::default()
        })),
        Some(NoseGear {
            wheel_x_m: 1.27,
            ground_below_axis_m: 1.07,
            main_gear_x_m: 104.625 * M_PER_IN,
            cg_above_ground_m: vec![1.0; 2],
        }),
        LANDING_INERTIA_LOAD_FACTOR,
    );
    let mut ac = loads_py_aircraft();
    ac.cgs[0].x_m = 87.8 * M_PER_IN; // gen_rumpf.py: POH FS 87.8
    let fwd_ref = forward_fuselage_loads(
        &ac,
        &[PointMass {
            mass_kg: 255.0,
            x_m: 1.016,
        }],
        &[PointMass {
            mass_kg: 255.0,
            x_m: 1.016,
        }],
        None,
        Some(NoseGear {
            wheel_x_m: 1.27,
            ground_below_axis_m: 1.07,
            main_gear_x_m: 104.625 * M_PER_IN,
            cg_above_ground_m: vec![1.0; 2],
        }),
        LANDING_INERTIA_LOAD_FACTOR,
    );
    let expected = [
        (
            "333/361 n=+4.4 + Motormoment",
            -11003.061,
            0.0,
            1087.389,
            1.016,
        ),
        (
            "333/361 n=-2.2 + Motormoment",
            5501.531,
            0.0,
            1087.389,
            1.016,
        ),
        (
            // 23.363(a)(2): n+/3, the hand calculation had 1.33 only
            "363 Seitenlast 1.47 g + 1 g",
            -2500.696,
            2500.696 * 4.4 / 3.0,
            0.0,
            1.016,
        ),
    ];
    for (load, (title, f_v, f_h, m_d, x)) in fwd.iter().zip(expected) {
        assert_eq!(load.title, title);
        assert!(
            (load.vertical_force_n - f_v).abs() < GEN_RUMPF_PRINTED,
            "{title}"
        );
        assert!(
            (load.horizontal_force_n - f_h).abs() < GEN_RUMPF_PRINTED,
            "{title}"
        );
        assert!(
            (load.torsion_moment_n_m - m_d).abs() < GEN_RUMPF_PRINTED,
            "{title}: {}",
            load.torsion_moment_n_m
        );
        assert!((load.vertical_force_x_m - x).abs() < ROUNDING_NOISE);
    }
    let gear = fwd_ref.iter().find(|l| l.paragraph == "23.499(c)").unwrap();
    assert_eq!(gear.title, "499 Bugrad 2.25-fach + seitl.");
    assert!(
        (gear.vertical_force_n - 1156.053).abs() < GEN_RUMPF_PRINTED,
        "{}",
        gear.vertical_force_n
    );
    assert!((gear.horizontal_force_n - 4747.833).abs() < GEN_RUMPF_PRINTED);
    assert!((gear.torsion_moment_n_m - 5080.181).abs() < GEN_RUMPF_PRINTED);
    assert!((gear.vertical_force_x_m - 2.506_231).abs() < GEN_RUMPF_POSITION_M);
}

/// The engine at x = 1 m on the fuselage axis.
fn installed(engine: Engine) -> InstalledEngine {
    InstalledEngine {
        engine,
        x_m: 1.0,
        inside_mass_kg: 0.0,
        axis_z_m: 0.0,
    }
}

/// 14 CFR 23.361(a)(1): a take-off power above the maximum continuous
/// power adds the take-off torque with 75 % of the manoeuvre load
/// factors; equal powers add nothing ((a)(2) covers it).
#[test]
fn takeoff_torque_case_23_361_a_1() {
    let engine = Engine {
        power_kw: 200.0,
        rpm: 2500.0,
        takeoff_power_kw: 240.0,
        takeoff_rpm: 2700.0,
        torque_factor: engine_torque_factor(6).unwrap(),
        ..Default::default()
    };
    let masses = [PointMass {
        mass_kg: 200.0,
        x_m: 1.0,
    }];
    let ac = loads_py_aircraft();
    let loads = forward_fuselage_loads(
        &ac,
        &masses,
        &masses,
        Some(installed(engine.clone())),
        None,
        2.67,
    );
    let takeoff: Vec<_> = loads
        .iter()
        .filter(|l| l.paragraph == "23.333, 23.361(a)(1)")
        .collect();
    assert_eq!(takeoff.len(), 2);
    let torque = 1.33 * 240e3 / (2700.0 * 2.0 * std::f64::consts::PI / 60.0);
    for (load, n) in takeoff.iter().zip([ac.n_positive, ac.n_negative]) {
        assert!((load.torsion_moment_n_m - torque).abs() < ROUNDING_NOISE);
        assert!((load.vertical_force_n + 0.75 * n * 200.0 * G0).abs() < ROUNDING_NOISE);
    }
    let same = Engine {
        takeoff_power_kw: 200.0,
        takeoff_rpm: 2500.0,
        ..engine
    };
    let loads = forward_fuselage_loads(&ac, &masses, &masses, Some(installed(same)), None, 2.67);
    assert!(loads.iter().all(|l| !l.paragraph.contains("23.361(a)(1)")));
}

fn workspace() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn built(file: &str) -> Built {
    project::load(&workspace().join("examples/legacy").join(file)).unwrap()
}

/// The Legacy before its sizing with tested materials (README.md there):
/// loads and margins of the method tests do not move with the example.
fn base_project() -> PathBuf {
    workspace().join("crates/core/tests/base_projects/legacy/LEGACY_PROJECT.json")
}

fn built_base() -> Built {
    project::load(&base_project()).unwrap()
}

/// The base project without the operating altitude.
fn built_at_sea_level() -> project::Built {
    let path = base_project();
    let mut project = project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap();
    let regulation = project.load_cases.regulation.as_mut().unwrap();
    regulation.max_operating_altitude_m = None;
    project::build(&project, "t").unwrap()
}

#[test]
fn legacy_project_generates_the_regulation_cases() {
    // the hand script used the gusts at sea level
    let generated = built_at_sea_level();
    let explicit = built("LEGACY_PROJECT_EXPLICIT.json");
    let report = generated.loads.report.as_ref().unwrap();
    assert!(explicit.loads.report.is_none());
    // coefficients of the vortex lattice (2026-12-19; lifting line before:
    // 4.8403, 4.3788, 0.5294)
    let aero = report.aero;
    // (without the fuselage 4.5953, 4.0161, 0.6283)
    assert!(
        (aero.wing_lift_slope_per_rad - 4.5344).abs() < LATTICE_COEFFICIENT,
        "{aero:?}"
    );
    assert!(
        (aero.tail_lift_slope_per_rad - 4.2594).abs() < LATTICE_COEFFICIENT,
        "{aero:?}"
    );
    assert!(
        (aero.wash_factor - 0.7560).abs() < LATTICE_COEFFICIENT,
        "{aero:?}"
    );
    // the profile -0.10 and the washout on the swept line (before the sweep:
    // -0.10 exactly)
    assert!(
        (aero.cm0_clean + 0.10).abs() < LATTICE_COEFFICIENT,
        "{}",
        aero.cm0_clean
    );
    assert!((aero.cm0_flaps + 0.2341).abs() < LATTICE_COEFFICIENT);
    // wing-body a.c. = 24.3 % MAC of the lattice - 5 % fuselage; loads.py: 20 %
    let ac_pct = generated
        .derived
        .mac_pct(aero.wing_body_aerodynamic_center_x_m);
    assert!(
        (ac_pct - 19.34).abs() < AERODYNAMIC_CENTER_MAC_PCT,
        "{ac_pct}"
    );

    // wing: the explicit cases are a subset (by title)
    let wing = &generated.loads.wing;
    // 26 flight cases + 2 x 7 ground cases (gear on the wing)
    assert_eq!(wing.len(), 40);
    for case in &explicit.loads.wing {
        let title = case
            .title
            .replace("  ", " ")
            .replace("+15 m/s", "+15.2 m/s")
            .replace("-15 m/s", "-15.2 m/s");
        let g = wing
            .iter()
            .find(|c| c.title == title)
            .unwrap_or_else(|| panic!("{title}"));
        assert_eq!(g.mass_case, case.mass_case, "{title}");
        assert_eq!(g.speed_kmh, case.speed_kmh, "{title}");
        assert_eq!(g.distributions, case.distributions, "{title}");
        assert_eq!(g.tail_correction, case.tail_correction, "{title}");
        assert!(
            (g.load_factor - case.load_factor).abs() <= EXPLICIT_LOAD_FACTOR,
            "{title}: n {} vs {}",
            g.load_factor,
            case.load_factor
        );
    }

    // horizontal tail: per explicit case the generated case of the same
    // condition, mass case and CG (titles "<condition> <mass> <cg>")
    let tail = &generated.loads.horizontal_tail;
    let pairs = [
        // (explicit title, generated title, |difference| bound [N], cause)
        // lattice (2026-12-19): centre of the wing at 24.3 % instead of 25 %
        // MAC, tail slope 4.016 instead of 4.379, downwash factor 0.628
        // instead of 0.605; with the fuselage in it 4.259 and 0.756: gust
        // loads of the tail a quarter higher; pitching manoeuvres 423a follow the tail slope
        ("421 VA +4.4 vorn", "421 VA n+4.4 B vorn", 90.0),
        ("421 VD +4.4 vorn", "421 VD n+4.4 B vorn", 90.0),
        ("421 VC -2.2 hinten", "421 VC n-2.2 B hinten", 40.0),
        ("421 VD 0.0", "421 VD n+0.0 A vorn", 6.0),
        // computed flap moment -0.234 instead of the estimate -0.21
        ("421 VF +2.0 Kl vorn", "421 VF n+2.0 Kl B vorn", 120.0),
        ("423a VA hoch vorn", "423a VA hoch B vorn", 330.0),
        ("423a VA tief hinten", "423a VA tief B hinten", 290.0),
        ("423b VA auf 1.0 vorn", "423b VA auf n1 B vorn", 30.0),
        ("423b VA ab 4.4 hinten", "423b VA ab n4.4 B hinten", 70.0),
        ("423b VD auf 1.0 vorn", "423b VD auf n1 B vorn", 30.0),
        ("423b VD ab 4.4 vorn", "423b VD ab n4.4 B vorn", 85.0),
        ("425 VC -15m/s vorn", "425 VC -15.2m/s B vorn", 620.0),
        ("425 VD -7.6m/s vorn", "425 VD -7.6m/s B vorn", 450.0),
        ("425 VF -7.6 Kl vorn", "425 VF -7.6m/s B vorn", 270.0),
    ];
    for (old, new, bound) in pairs {
        let e = explicit
            .loads
            .horizontal_tail
            .iter()
            .find(|c| c.title == old)
            .unwrap();
        let g = tail
            .iter()
            .find(|c| c.title == new)
            .unwrap_or_else(|| panic!("{new}"));
        assert_eq!(g.speed_kmh, e.speed_kmh, "{new}");
        assert!(
            (g.tail_load_n - e.tail_load_n).abs() <= bound,
            "{new}: {} vs {}",
            g.tail_load_n,
            e.tail_load_n
        );
    }

    // fuselage: RULA cases with the documented deviations
    let rula = |segment: usize, title: &str| {
        generated
            .loads
            .fuselage
            .iter()
            .find(|c| c.segment == segment && c.title == title)
            .unwrap_or_else(|| panic!("{title}"))
            .clone()
    };
    // with the elevator balances (2 * 0.5 kg) in the tail load 421 VD n+4.4
    // is the extreme one at every section (before: 425 VD -7.6 m/s, whose
    // gust load factor -1.06 relieves the download): net tail load less
    // 4.4 g of the tail cone and the fin (5 kg each)
    let rear = rula(0, "HLW 421 VD n+4.4 B vorn");
    let net = tail
        .iter()
        .find(|c| c.title == "421 VD n+4.4 B vorn")
        .unwrap()
        .tail_load_n;
    assert!((rear.vertical_force_n - (net - 4.4 * 10.0 * G0)).abs() < 1.0);
    // x: between the tail point and the masses behind it (fin at 42 % of its
    // MAC, rudder 2 kg behind its hinge line)
    assert_eq!(
        (rear.vertical_force_n, rear.vertical_force_x_m),
        (-5017.0, 6.082)
    );
    let fin = rula(0, "441 SLW 15 Grad Schieben VA");
    assert_eq!(
        (
            fin.vertical_force_n,
            fin.horizontal_force_n,
            fin.torsion_moment_n_m
        ),
        // lever 0.501 m from the fin deck's centre of pressure (geometric
        // MAC height: 0.523 m, 1062 N m; loads.py 0.60 m); before the sweep
        // of the fin (slope x 0.995, load centre further up): 2030 N,
        // 1017 N m; balancing tail load with the lattice: -1416 -> -1396 N;
        // elevator balances 1 kg: -9.8 N
        (-1406.0, 2020.0, 1021.0)
    );
    assert_eq!(fin.horizontal_force_x_m, Some(6.325));
    let gear = rula(1, "499 Bugrad 2.25-fach + seitl.");
    // the forward masses are the engine group 255 kg and, since the mass
    // breakdown, the retracted nose gear 12 kg (before: 1156 N; with it
    // 891 N), since the equipment items also battery 12 kg and firewall 6 kg
    // (485 N); with the propeller item (engine group 227 + propeller 25 kg,
    // no second nose wheel) and the battery aft of the firewall: 816 N
    assert!(
        (gear.vertical_force_n - 816.0).abs() <= NOSE_GEAR_FORCE_N,
        "{}",
        gear.vertical_force_n
    );
    assert!((gear.horizontal_force_n - 4748.0).abs() <= NOSE_GEAR_FORCE_N);
    let torque = rula(1, "333/361 n=+4.4 + Motormoment");
    assert_eq!(
        (torque.vertical_force_n, torque.torsion_moment_n_m),
        // -4.4 (227 + 25 + 12 + 6) g: engine group, propeller, nose gear and
        // firewall; before the propeller item (255 + 12 + 12 + 6, battery
        // ahead of the firewall): -12298 N; before the breakdown: -11003 N
        (-11650.0, 1087.0)
    );
}

#[test]
fn legacy_project_reserve_factors() {
    let built = built_base();
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let runs = summary::run_decks(&built, &options);
    let run = summary::summarize(&built, &runs, "LEGACY_PROJECT.json");
    let rf: Vec<(String, f64)> = run
        .components
        .iter()
        .map(|c| {
            (
                c.name.clone(),
                c.governing.as_ref().unwrap().margin.unwrap(),
            )
        })
        .collect();
    // explicit (smeared library materials): wing 1.354, HT 1.271, rear
    // 2.655, forward 6.912; the generated project uses the ply stacks
    // (docs/PROJECT.md "Lay-up"; before the stacks: 1.354, 1.328, 2.756,
    // 6.912); the rear fuselage is governed by the 23.441(a)(1) full
    // rudder case since the fin model (before: 2.742, 15 deg sideslip);
    // the mass breakdown adds the retracted nose gear to the forward
    // segment (6.919 -> 6.635), the equipment items battery and firewall
    // (6.635 -> 6.250); the main gear relieves the wing deck since the wing
    // items are BALL blocks (wing 1.355 -> 1.375); the fin deck carries the
    // fin's inertia relief (3.054 -> 3.070); the control-surface transfer
    // sets (PKTL) 1.375 -> 1.374; the wing ground cases with the main gear
    // reactions: the braked roll 23.493(b) governs at y = 1.0 m (1.306);
    // the fuselage torsion of the fin cases from the fin deck's centre of
    // pressure; the fuselage as one structure with derived segments
    // (sections up to the clamps and the free ends): rear 2.388 -> 1.730
    // (6.053 m), forward 6.250 -> 6.244 (1.641 m); the fuselage line mass
    // (RUPL inertia of the structure and the items inside the segments):
    // rear 1.730 -> 1.724, forward 6.244 -> 5.562 (free ends); the
    // fuselage structure only aft of the firewall: rear 1.724 -> 1.723,
    // forward 5.562 -> 6.244; the propeller item (engine group without
    // the double-counted nose wheel) and the battery aft of the
    // firewall: forward 6.244 -> 6.562; the wing carry-through between
    // the spar frames, open under the canopy cutout (sill estimated, no
    // sill longerons): 0.524 at the main spar frame; the measured sill
    // (0.07 m, x = 2.16 ... 3.22 m: every section inside it open) with
    // sill longerons, torsion by the side-wall couple of the cutout bays:
    // rear 1.723 -> 1.494 (2.985 m), forward 6.562 -> 2.375 (2.447 m),
    // carry-through 0.524 -> 0.298; the computed bay torque split and
    // the sill profile's flange in the sections (2026-12-15): rear 1.553,
    // forward 2.867, carry-through 0.307; the shear-centre line computed
    // from the sections instead of 30 / 35 / 40 % chord: wing 1.306 ->
    // 1.300, HT 1.318 -> 1.290, fin 3.070 -> 3.122, rear 1.553 -> 1.552;
    // sweep in the spanwise lift distribution: HT 1.290 -> 1.286, fin
    // 3.122 -> 3.110 (load further outboard); gusts at 5486 m instead of
    // sea level (2026-12-16): HT 1.286 -> 1.247, rear 1.552 -> 1.460;
    // slopes, downwash and centres from the vortex lattice (2026-12-19):
    // HT 1.247 -> 1.209, rear 1.460 -> 1.423; with the fuselage in the
    // lattice: HT 1.209 -> 1.119, rear 1.423 -> 1.298;
    // tail gusts with the inertia of the gust, tail cases chosen with the
    // fuselage masses (2026-12-26): HT 1.119 -> 1.153, rear 1.298 -> 1.242;
    // tail cases chosen with the masses of their own loading (mass case A
    // with 34 kg of baggage): rear 1.242 -> 1.234; gust load factor 4.95 of
    // mass case A on the forward cantilever instead of n+ = 4.4: forward
    // 2.867 -> 2.781, carry-through 0.307 -> 0.277
    // elevator angle of the gust cases from the level flight before the gust:
    // HT 1.153 -> 1.154; elevator balances (1 kg) in the inertia of the tail:
    // HT 1.154 -> 1.157 (down gust, n = -1.06: the inertia relieves), rear
    // 1.234 -> 1.226 (421 VD n+4.4)
    // utilization also at the contour points between the segment ends
    // (2026-12-27): wing 1.300 -> 1.275, forward 2.781 -> 2.731
    // lay-ups that hold with the corrected checks: 7 instead of 6 mm core in
    // the box skin of the wing: 1.275 -> 1.276
    let expected = [
        ("wing", 1.276),
        ("horizontal_tail", 1.157),
        ("vertical_tail", 3.110),
        ("rear", 1.2255),
        ("forward", 2.731),
        ("carry_through", 0.277),
    ];
    assert_eq!(rf.len(), expected.len());
    for ((name, value), (n, e)) in rf.iter().zip(expected) {
        assert_eq!(name, n);
        assert!(
            (value - e).abs() < RESERVE_FACTOR,
            "{name}: RF {value} vs {e}"
        );
    }
    for component in &run.components {
        assert_eq!(component.run_errors, 0, "{component:?}");
    }
}

/// Flap turned up above VA: the cases at VA keep the flap at 0 deg, those at
/// VC and VD get the distribution, and the tail download falls by
/// q S c dc_m / l_H with dc_m of the flap.
#[test]
fn flap_turned_up_in_fast_flight() {
    let text = std::fs::read_to_string(base_project()).unwrap();
    let plain: serde_json::Value = serde_json::from_str(&text).unwrap();
    let mut value = plain.clone();
    let flap = serde_json::json!({
        "name": "flap_up", "control_surface": "flap", "effective_angle_deg": -4.9
    });
    value["components"]["wing"]["alpha_distributions"]
        .as_array_mut()
        .unwrap()
        .push(flap);
    let wing = &mut value["load_cases"]["regulation"]["wing"];
    wing["high_speed_flap"] =
        serde_json::json!({ "distribution": "flap_up", "above_speed_kmh": 314.8 });
    let build = |v: &serde_json::Value| {
        project::from_json(&v.to_string()).and_then(|p| project::build(&p, "t"))
    };
    let (before, after) = (build(&plain).unwrap(), build(&value).unwrap());

    for case in &after.loads.wing {
        let flaps_down = case.distributions.iter().any(|d| d == "flap_30");
        let up = case.distributions.iter().any(|d| d == "flap_up");
        assert_eq!(up, case.speed_kmh > 314.8 && !flaps_down, "{}", case.title);
    }
    let aero = after.loads.report.as_ref().unwrap().aero;
    let fast = aero.high_speed_flap.unwrap();
    let change = fast.cm0 - aero.cm0_clean;
    // 0.025 per degree on the part of c^2 in the span of the flap (49 %)
    assert!((0.050..0.075).contains(&change), "{change}");
    assert_eq!(aero.cm0_retracted(314.8), aero.cm0_clean);
    assert_eq!(aero.cm0_retracted(407.4), fast.cm0);

    let load = |b: &Built, title: &str| {
        let case = b.loads.horizontal_tail.iter().find(|c| c.title == title);
        case.unwrap_or_else(|| panic!("{title}")).air_load_n
    };
    let va = "423a VA hoch B vorn";
    assert!((load(&after, va) - load(&before, va)).abs() < ROUNDING_NOISE);
    let d = &after.derived;
    let vd_m_per_s = 563.8 / KMH_PER_MS;
    let arm = d.tail.as_ref().unwrap().neutral_point_x_m - aero.wing_body_aerodynamic_center_x_m;
    let relief = 0.5 * 1.225 * vd_m_per_s.powi(2) * d.wing.area_m2 * d.wing.mac_m * change / arm;
    let vd = "425 VD -7.6m/s B vorn";
    let found = load(&after, vd) - load(&before, vd);
    assert!(
        (found / relief - 1.0).abs() < FLAP_RELIEF_RELATIVE,
        "{found} {relief}"
    );

    // the flap itself: 2 masses x 6 cases more, trailing edge 10 deg up
    let cases = |b: &Built| {
        let flap = b.surfaces.iter().find(|s| s.name == "flap").unwrap();
        let up = flap.cases.iter().filter(|c| c.case.deflection_deg < 0.0);
        (flap.cases.len(), up.count())
    };
    assert_eq!(cases(&after).1, 12);
    assert_eq!(cases(&after).0, cases(&before).0 + 12);

    // not below the largest VA
    value["load_cases"]["regulation"]["wing"]["high_speed_flap"]["above_speed_kmh"] = 300.0.into();
    let error = build(&value).map(|_| ()).unwrap_err().to_string();
    assert!(error.contains("high_speed_flap.above_speed_kmh"), "{error}");
}

#[test]
fn regulation_input_errors_name_the_field() {
    let path = base_project();
    let text = std::fs::read_to_string(&path).unwrap();
    let value: serde_json::Value = serde_json::from_str(&text).unwrap();
    let build = |value: &serde_json::Value| {
        let project = project::from_json(&value.to_string()).unwrap();
        project::build(&project, "t")
            .map(|_| ())
            .unwrap_err()
            .to_string()
    };
    // the utility category needs n+ >= 4.4 (23.337(a)(2))
    let mut bad = value.clone();
    bad["load_factors"]["maneuver_positive"] = 4.0.into();
    let error = build(&bad);
    assert!(
        error.contains("load_factors.maneuver_positive") && error.contains("23.337(a)"),
        "{error}"
    );
    // the landing inertia load factor is at least 2.67 (23.473(g))
    let mut bad = value.clone();
    bad["load_cases"]["regulation"]["landing_inertia_load_factor"] = 2.5.into();
    let error = build(&bad);
    assert!(
        error.contains("landing_inertia_load_factor") && error.contains("23.473(g)"),
        "{error}"
    );
    // the take-off power is not below the maximum continuous power
    let mut bad = value.clone();
    bad["load_cases"]["regulation"]["engine"]["takeoff_power_kw"] = 200.0.into();
    let error = build(&bad);
    assert!(error.contains("takeoff_power_kw"), "{error}");
    // generated lists must not be given explicitly
    let mut bad = value.clone();
    bad["load_cases"]["fuselage"] = serde_json::json!([{
        "segment": "rear", "title": "x", "vertical_force_n": 1.0, "vertical_force_at": 6.0
    }]);
    assert!(build(&bad).contains("must be empty"));
    // unknown point of a mass item (the concentrated masses of the
    // generator come from the mass breakdown)
    let mut bad = value;
    bad["mass_breakdown"]["items"][0]["at"] = "nowhere".into();
    let error = project::from_json(&bad.to_string())
        .unwrap_err()
        .to_string();
    assert!(
        error.contains("mass_breakdown.items[0].at") && error.contains("unknown point"),
        "{error}"
    );
}

#[test]
fn legacy_project_checks_are_clean() {
    let built = built("LEGACY_PROJECT.json");
    for diagnostic in &built.diagnostics {
        assert_eq!(
            diagnostic.severity,
            project::checks::CheckSeverity::Info,
            "{diagnostic:?}"
        );
    }
}

#[test]
fn legacy_project_overrides_reproduce_the_hand_script() {
    // the hand script (loads.py) used 1 - d eps/d alpha = 0.605 and the
    // measured fin lever 0.60 m; with these overrides the HT gust loads and
    // the fin torsion move to the explicit (hand-script) values
    let path = base_project();
    let text = std::fs::read_to_string(&path).unwrap();
    let mut value: serde_json::Value = serde_json::from_str(&text).unwrap();
    value["load_cases"]["regulation"]["max_operating_altitude_m"] = serde_json::Value::Null;
    let hand_downwash_factor = 0.605;
    let hand_fin_lever_m = 0.60;
    value["load_cases"]["regulation"]["downwash_factor"] = hand_downwash_factor.into();
    value["load_cases"]["regulation"]["vertical_tail_center_of_pressure_height_m"] =
        hand_fin_lever_m.into();
    let project = project::from_json(&value.to_string()).unwrap();
    let generated = project::build(&project, "t").unwrap();
    let explicit = built("LEGACY_PROJECT_EXPLICIT.json");
    let report = generated.loads.report.as_ref().unwrap();
    assert_eq!(report.aero.wash_factor, hand_downwash_factor);
    let keys: Vec<(&str, f64, f64)> = report
        .overrides
        .iter()
        .map(|o| (o.key.as_str(), o.value, o.derived))
        .collect();
    assert_eq!(keys.len(), 2);
    assert_eq!(keys[0].0, "downwash_factor");
    assert!((keys[0].2 - 0.7560).abs() < LATTICE_COEFFICIENT, "{keys:?}");
    assert_eq!(keys[1].0, "vertical_tail_center_of_pressure_height_m");
    assert!((keys[1].2 - 0.523).abs() < FIN_LEVER_M);
    let infos: Vec<&str> = generated
        .diagnostics
        .iter()
        .filter(|d| d.check == "regulation_override")
        .map(|d| d.message.as_str())
        .collect();
    assert_eq!(infos.len(), 2, "{infos:?}");
    assert!(
        infos[0].contains("0.605 statt abgeleitet 0.756"),
        "{infos:?}"
    );
    assert!(
        infos[1].contains("0.600 statt abgeleitet 0.523"),
        "{infos:?}"
    );
    for d in &generated.diagnostics {
        assert_eq!(d.severity, project::checks::CheckSeverity::Info, "{d:?}");
    }
    let tail_mass = generated.project.components.horizontal_tail.as_ref();
    let tail_weight = tail_mass.unwrap().mass_kg * G0;
    // HT gusts: the tail slope of the lattice is 8 % below that of the
    // hand script (flap case: computed flap moment -0.234 instead
    // of the estimate -0.21)
    for (old, new, bound) in [
        ("425 VC -15m/s vorn", "425 VC -15.2m/s B vorn", 240.0),
        (
            "425 VD -7.6m/s vorn",
            "425 VD -7.6m/s B vorn",
            TAIL_GUST_VD_N,
        ),
        ("425 VF -7.6 Kl vorn", "425 VF -7.6m/s B vorn", 120.0),
    ] {
        let e = explicit
            .loads
            .horizontal_tail
            .iter()
            .find(|c| c.title == old)
            .unwrap();
        let g = generated
            .loads
            .horizontal_tail
            .iter()
            .find(|c| c.title == new)
            .unwrap_or_else(|| panic!("{new}"));
        // the hand script gives the tail mass n = 1 in a gust
        let load = g.air_load_n - tail_weight;
        assert!(
            (load - e.tail_load_n).abs() <= bound,
            "{new}: {load} vs {}",
            e.tail_load_n
        );
    }
    // fin torsion: lever 0.60 m as the hand script
    let fuselage = |loads: &project::loads::ResolvedLoads, title: &str| {
        loads
            .fuselage
            .iter()
            .find(|c| c.segment == 0 && c.title == title)
            .unwrap_or_else(|| panic!("{title}"))
            .clone()
    };
    for (old, new) in [
        ("441 SLW 15 Grad Schieben VA", "441 SLW 15 Grad Schieben VA"),
        ("443 SLW-Boe VC 15 m/s", "443 SLW-Boe VC 15.2 m/s"),
    ] {
        let e = fuselage(&explicit.loads, old);
        let g = fuselage(&generated.loads, new);
        assert!(
            (g.horizontal_force_n / e.horizontal_force_n - 1.0).abs() <= FIN_SWEEP_RELATIVE,
            "{new}"
        );
        assert!(
            (g.torsion_moment_n_m / e.torsion_moment_n_m - 1.0).abs() <= FIN_SWEEP_RELATIVE,
            "{new}: M_D {} vs {}",
            g.torsion_moment_n_m,
            e.torsion_moment_n_m
        );
    }
    // the symmetrical gust case is not extreme at any section with the
    // masses of its loading (421 VD at n+ is): compared by its unsymmetrical
    // load 23.427, (1 + 0.66)/2 = 0.83 of the air load
    let rear = fuselage(&generated.loads, "427(b) 425 VD -7.6m/s B vorn");
    let hand = fuselage(&explicit.loads, "425 Boe VD -7.6 m/s HLW");
    // rear-fuselage envelope: 3 % below, as the tail load; the 17 kg of tail
    // and tail cone with the load factor of the gust instead of n = 1
    let air = |c: &project::loads::ResolvedFuselageCase, n: f64| c.vertical_force_n + n * 17.0 * G0;
    let n = 1.0 - 2.06;
    assert!((air(&rear, n) / 0.83 - air(&hand, 1.0)).abs() <= TAIL_GUST_VD_N);
}

/// V-n diagrams of the Legacy project: one envelope per mass case, every
/// generated case with V and n inside, the generated corners covered.
#[test]
fn legacy_project_vn_diagrams() {
    use mulabit_core::project::regulation::envelope::vn_diagrams;
    let generated = built_base();
    let diagrams = vn_diagrams(&generated.project, &generated.loads);
    assert_eq!(diagrams.len(), 2);
    for diagram in &diagrams {
        let envelope = diagram.envelope.as_ref().unwrap();
        assert!(!diagram.points.is_empty());
        assert!(diagram.points.iter().all(|p| !p.outside), "{diagram:?}");
        // the generator has the corners A, D, F, the gusts and VF; the
        // negative stall corner G (VS_neg from CL_min) has no case
        let uncovered: Vec<&str> = diagram
            .uncovered_corners
            .iter()
            .map(|c| c.label.as_str())
            .collect();
        assert_eq!(uncovered, vec!["G"]);
        // stall speeds from the lift coefficients: VS = sqrt(2 m g/(rho0 S CL))
        let vs = |cl: f64| (2.0 * envelope.mass_kg * 9.80665 / (1.225 * 7.66 * cl)).sqrt() * 3.6;
        assert!((envelope.stall_speed_kmh / vs(1.5) - 1.0).abs() < STALL_SPEED_RELATIVE);
        assert!((envelope.negative_stall_speed_kmh / vs(0.9) - 1.0).abs() < STALL_SPEED_RELATIVE);
        assert!((envelope.stall_speed_flaps_kmh / vs(2.47) - 1.0).abs() < STALL_SPEED_RELATIVE);
        // VA above VS sqrt(n_max) (CS 23.335(c)(1)): A lies on the n_max line
        assert!(envelope.maneuver_stall_corner_kmh() < envelope.va_kmh);
        assert_eq!(envelope.maneuver_upper(envelope.va_kmh), 4.4);
    }
    // mass case A (light): the positive VC gust exceeds n_max
    assert!(diagrams[0]
        .envelope
        .as_ref()
        .unwrap()
        .corners
        .iter()
        .any(|c| c.label == "VC+"));
    // explicit load cases: points without an envelope
    let explicit = built("LEGACY_PROJECT_EXPLICIT.json");
    let diagrams = vn_diagrams(&explicit.project, &explicit.loads);
    assert!(diagrams.iter().all(|d| d.envelope.is_none()));
    assert!(diagrams.iter().any(|d| !d.points.is_empty()));
}

#[test]
fn legacy_wing_landing_cases() {
    let built = built_base();
    // App. C drag factor: 0.25 up to 3000 lb, 0.33 from 6000 lb
    assert_eq!(landing_drag_factor(998.0), LANDING_DRAG_FACTOR_LIGHT);
    assert!(
        (landing_drag_factor(4500.0 * mulabit_core::consts::KG_PER_LB) - 0.29).abs() < FLOAT_EXACT
    );
    let ground: Vec<_> = built
        .loads
        .wing
        .iter()
        .filter(|c| c.landing_lift_fraction.is_some())
        .collect();
    assert_eq!(ground.len(), 14);
    let weight = 998.0 * G0;
    let level = ground
        .iter()
        .find(|c| c.title == "B 479 eben L=2/3")
        .unwrap();
    assert_eq!(level.load_factor, LANDING_INERTIA_LOAD_FACTOR);
    let reaction = &level.point_loads[0];
    let vertical = 0.5 * (LANDING_INERTIA_LOAD_FACTOR - 2.0 / 3.0) * weight;
    assert!((reaction.force_n - vertical).abs() <= POINT_FORCE_ROUNDING_N + ROUNDING_NOISE);
    // drag K n W / 2 at the ground contact (z -1.07 m) below the chord
    // plane at y = 1.15 m: nose-down torsion
    let lever = -1.07 - (-0.3 + 1.15 * (5.0f64).to_radians().tan());
    let drag = 0.5 * LANDING_DRAG_FACTOR_LIGHT * LANDING_INERTIA_LOAD_FACTOR * weight;
    assert!(
        (reaction.torsion_moment_n_m - lever * drag).abs()
            <= POINT_MOMENT_ROUNDING_N_M + ROUNDING_NOISE
    );
    // gear inertia at the extended position
    assert!(
        (level.point_loads[1].force_n + LANDING_INERTIA_LOAD_FACTOR * 17.5 * G0).abs()
            <= POINT_FORCE_ROUNDING_N + ROUNDING_NOISE
    );
    let side = ground
        .iter()
        .find(|c| c.title == "A 485 Seite innen")
        .unwrap();
    let side_n = -SIDE_LOAD_INBOARD_FRACTION * 861.8 * G0;
    assert!(
        (side.point_loads[0].bending_moment_n_m + lever * side_n).abs()
            <= POINT_MOMENT_ROUNDING_N_M + ROUNDING_NOISE
    );
    // the deck: the root shear is the inertia of everything not on the
    // wing, n g (M - m_wing - BALL - gear) / 2
    let options = RunOptions {
        params: project::params(&built.project),
        ..Default::default()
    };
    let run = summary::run_deck(&built.decks[0], &options);
    for case in &ground {
        let out = run
            .output
            .load_cases
            .iter()
            .find(|o| o.title.trim() == case.title)
            .unwrap_or_else(|| panic!("{}", case.title));
        let mass = built.project.mass_cases[case.mass_case].mass_kg;
        let expected = 0.5 * case.load_factor * G0 * (mass - 90.0 - out.ballast_kg - 35.0);
        let root = out.stations[0].shear_force_n;
        assert!(
            (root - expected).abs() < GROUND_ROOT_SHEAR_TOLERANCE_N,
            "{}: Q {root} vs {expected}",
            case.title
        );
        // reaction and gear inertia first, then the sweep
        assert!(out.point_loads.len() >= 2);
    }
}
