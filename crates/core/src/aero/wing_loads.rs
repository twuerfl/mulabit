//! wing_loads -- load-case calculation (shear force Q, bending moment MB,
//! torsion moment MD) AS IN THE ORIGINAL PROGRAM.
//!
//! The torsion moment MD and the MB correction coupled to it, the load-case
//! scaling and the tail correction (load factor N1) follow the original
//! program.
//! Reference: an earlier Python prototype (ported step by step).
//!
//! Constants from [`crate::consts`], model/numerics parameters from
//! [`crate::params`] (via [`WingGeometry::params`]).
//!
//! Status: [V] checked against prototype/reference values/listing, [R]
//! follows the original but not verified by a run, [U] unverified/assumed.

use crate::aero::cores::interpolate_circulation;
use crate::consts::{DEG_TO_RAD, MULTHOPP_M, PI};
use crate::params::Params;
use crate::section::station_input::Planform;

/// Piecewise-linear interpolation (Fortran LIPOL) over the table (xs, fs):
/// the segment ends at the first node STRICTLY beyond x (in the direction
/// of the table); outside the table the end segment is extrapolated. [V]
pub fn interpolate_linear(x: f64, xs: &[f64], fs: &[f64]) -> f64 {
    let point_count = xs.len().min(fs.len());
    if point_count == 0 {
        return 0.0;
    }
    if point_count == 1 {
        return fs[0];
    }
    let direction = if xs[point_count - 1] - xs[0] >= 0.0 {
        1.0
    } else {
        -1.0
    };
    let mut j = point_count - 1;
    for i in 1..point_count {
        if (xs[i] - x) * direction > 0.0 {
            j = i;
            break;
        }
    }
    let (x0, f0, x1, f1) = (xs[j - 1], fs[j - 1], xs[j], fs[j]);
    f0 + (f1 - f0) * (x - x0) / (x1 - x0)
}

/// Function table f(x) as separate abscissa / ordinate vectors, evaluated
/// with [`interpolate_linear`].
#[derive(Clone, Debug, Default)]
pub struct Polyline {
    /// abscissae (usually span station y [m])
    pub x: Vec<f64>,
    /// function values f(x)
    pub f: Vec<f64>,
}

impl Polyline {
    /// From DLFF words (x1 f1 x2 f2 ...); an odd trailing word is dropped.
    pub fn from_pairs(words: &[f64]) -> Polyline {
        let pair_count = words.len() / 2;
        Polyline {
            x: (0..pair_count).map(|i| words[2 * i]).collect(),
            f: (0..pair_count).map(|i| words[2 * i + 1]).collect(),
        }
    }
    pub fn at(&self, y: f64) -> f64 {
        interpolate_linear(y, &self.x, &self.f)
    }
    pub fn len(&self) -> usize {
        self.x.len()
    }
    pub fn is_empty(&self) -> bool {
        self.x.is_empty()
    }
}

/// Centre-of-gravity line as the LADA loader prepares it: copy LADA set 2,
/// clamp x1 <= y_min to y_min ([`crate::params::NumParams::shear_center_y_min_m`]),
/// then REPLACE the LAST pair by (b/2, f(b/2)). [V]
pub fn prepare_cg_line(raw: &Polyline, half_span_m: f64, y_min: f64) -> Polyline {
    let mut line = raw.clone();
    if line.is_empty() {
        return line;
    }
    if line.x[0] <= y_min {
        line.x[0] = y_min;
    }
    let f_tip = line.at(half_span_m);
    let last = line.len() - 1;
    line.x[last] = half_span_m;
    line.f[last] = f_tip;
    line
}

/// Minimum word count of BALL set 2 (ballast position x(y)) for the ballast
/// moment M_b [-]: with fewer words the ballast acts at the profile
/// neutral point (manual Wilser p. 10: "fewer than 4 words"; confirmed by
/// the reference listing LEGACY.L). Card-format rule of the original, not a tuning
/// value: 4 words = at least two (y, x) pairs, the minimum for a polyline.
pub const BALLAST_MOMENT_MIN_WORDS: usize = 4;

/// Ballast tables used by the strip interpolation.
#[derive(Clone, Debug)]
pub struct Ballast<'a> {
    /// BALL set 1: ballast mass per length m'(y) [kg/m]
    pub mass_per_length: &'a Polyline,
    /// BALL set 2: ballast position x(y) [m]
    pub x_position: &'a Polyline,
    /// word count of BALL set 2; the ballast moment M_b only from
    /// [`BALLAST_MOMENT_MIN_WORDS`] words on
    pub x_word_count: usize,
    /// load factor N of the card (NOT the tail-corrected N1)
    pub card_load_factor: f64,
}

/// Flap contribution of a listed alpha distribution:
/// D -= k*alpha(y), A -= k*alpha(y)*(c/b2)^2, k = -dcm/dalpha word. [R]
#[derive(Clone, Debug)]
pub struct Flap<'a> {
    /// k = -dcm/dalpha of the distribution
    pub coefficient: f64,
    /// alpha polyline (y [m], alpha [deg])
    pub alpha_deg: &'a Polyline,
}

/// Profile pitching moment coefficient cm(y): UMR set 3, or a constant in
/// the neutral-point case.
#[derive(Clone, Debug)]
pub enum ProfileCm<'a> {
    /// ballast marker < 0 (neutral-point case): constant (`ModelParams::neutral_point_case_cm`) [V]
    Constant(f64),
    /// linear interpolation over UMR set 3 (a single word = constant)
    /// [V for 1 word, U otherwise]
    Table(&'a [f64]),
}

impl ProfileCm<'_> {
    fn at(&self, y: f64) -> f64 {
        match self {
            ProfileCm::Constant(value) => *value,
            ProfileCm::Table(words) => {
                if words.len() == 1 {
                    words[0]
                } else if words.is_empty() {
                    0.0
                } else {
                    let table = Polyline::from_pairs(words);
                    table.at(y)
                }
            }
        }
    }
}

/// Wing geometry for the strip integration.
#[derive(Clone, Debug)]
pub struct WingGeometry<'a> {
    /// model / numerics parameters (g, step width)
    pub params: &'a Params,
    /// profile neutral point xi_NP [fraction of chord]: MLTH word 2,
    /// otherwise `ModelParams::neutral_point_chord_fraction`
    pub neutral_point_chord_frac: f64,
    /// half span b/2 [m]
    pub half_span_m: f64,
    /// planform c(y), x_LE(y) (UMR sets 1/2 incl. tip ellipse)
    pub planform: &'a Planform,
    /// centre-of-gravity line AFTER the LADA loader ([`prepare_cg_line`])
    pub cg_line: &'a Polyline,
}

/// Input of one strip-integration pass.
#[derive(Clone, Debug)]
pub struct LoadPass<'a> {
    /// lift (circulation) table, 16 values tip..root:
    /// aA*gamma_1 + SUM gamma_k (+ roll balance)
    pub lift_table: [f64; 16],
    /// dynamic pressure q [Pa]
    pub dynamic_pressure_pa: f64,
    pub profile_cm: ProfileCm<'a>,
    pub flaps: Vec<Flap<'a>>,
    pub ballast: Option<Ballast<'a>>,
}

/// Section loads and local values at one output station.
#[derive(Clone, Copy, Debug, Default)]
pub struct StationLoads {
    /// shear force Q [N]
    pub shear_force_n: f64,
    /// bending moment MB [N m]
    pub bending_moment_n_m: f64,
    /// torsion moment MD [N m]
    pub torsion_moment_n_m: f64,
    /// chord c [m]
    pub chord_m: f64,
    /// centre of gravity (x_cg - x_LE)/c [fraction of chord]
    pub cg_chord_frac: f64,
    /// profile pitching moment coefficient incl. flap contributions
    pub cm: f64,
    /// local lift coefficient (listing column `CA LOK.`), from the
    /// aerodynamic gamma table (without mass relief), set by
    /// `Session::compute_load_case`; [`strip`] itself returns 0.
    pub ca_local: f64,
    /// x factor F = 1/sqrt(1+s^2) of the reference axis (slope s) at the
    /// station, as the cross-section prologue uses it
    pub x_factor: f64,
}

/// Result of one strip-integration pass.
#[derive(Clone, Debug)]
pub struct PassResult {
    /// per station (same order as `stations`)
    pub stations: Vec<StationLoads>,
    /// x position of the neutral point x_NP [m] = neutral-point moment
    /// accumulator / Q(root) (only used in the neutral-point case)
    pub neutral_point_x_m: f64,
    /// SUM h*(c_prev^2 + c^2) [m^3]; equivalent chord T(ERS) = this / S
    pub chord_squared_sum_m3: f64,
}

/// Values of the strip interpolation at one span station.
struct StripValues {
    /// net lift term E = gamma(y) - ballast relief
    lift: f64,
    /// torsion term A
    torsion: f64,
    chord_m: f64,
    cg_chord_frac: f64,
    leading_edge_x_m: f64,
    cm: f64,
}

/// Strip interpolation at y: chord and leading edge from the planform,
/// lift term E, ballast, centre-of-gravity line, torsion term
///
/// ```text
/// A = (xi - xi_NP) (E - E_b) (c/b2) 4 + cm (c/b2)^2 - M_b
/// ```
///
/// with ballast lift E_b = g m' n / (4 q b2) and ballast moment
/// M_b = (c xi_NP + x_LE - x_b) n g m' / (q b2^2). [V]
fn interpolate_strip(
    geo: &WingGeometry,
    pass: &LoadPass,
    circulation: &[f64; 17],
    y: f64,
) -> StripValues {
    let xi_np = geo.neutral_point_chord_frac;
    let gravity = geo.params.model.gravity_m_per_s2;
    let (chord, x_le) = geo.planform.chord_at(y);
    // E = quadratic interpolation over the lift table (theta = acos eta)
    let eta = y / geo.half_span_m;
    let lift = interpolate_circulation(eta.max(-1.0).min(1.0).acos(), circulation);
    let mut cm = pass.profile_cm.at(y);
    let mut ballast_lift = 0.0f64;
    let mut ballast_moment = 0.0f64;
    if let Some(ballast) = &pass.ballast {
        let table = ballast.mass_per_length;
        let mut mass_per_length = table.at(y);
        if table.is_empty() || y < table.x[0] || y > table.x[table.len() - 1] {
            mass_per_length = 0.0;
        }
        let weight_per_length = gravity * mass_per_length;
        ballast_lift = weight_per_length * ballast.card_load_factor
            / (pass.dynamic_pressure_pa * geo.half_span_m * 4.0);
        if ballast.x_word_count >= BALLAST_MOMENT_MIN_WORDS {
            let ballast_x = ballast.x_position.at(y);
            ballast_moment =
                (chord * xi_np + x_le - ballast_x) * ballast.card_load_factor * weight_per_length
                    / (pass.dynamic_pressure_pa * geo.half_span_m * geo.half_span_m);
        }
    }
    let cg_x = geo.cg_line.at(y);
    let xi = if chord != 0.0 {
        (cg_x - x_le) / chord
    } else {
        0.0
    };
    let chord_ratio = chord / geo.half_span_m;
    let chord_ratio_sq = chord_ratio * chord_ratio;
    let mut torsion = (xi - xi_np) * (lift - ballast_lift) * chord_ratio * 4.0
        + cm * chord_ratio_sq
        - ballast_moment;
    for flap in &pass.flaps {
        if flap.coefficient != 0.0 {
            let flap_cm = flap.coefficient * flap.alpha_deg.at(y);
            cm = cm - flap_cm;
            torsion = torsion - flap_cm * chord_ratio_sq;
        }
    }
    StripValues {
        lift: lift - ballast_lift,
        torsion,
        chord_m: chord,
        cg_chord_frac: xi,
        leading_edge_x_m: x_le,
        cm,
    }
}

/// Local lift coefficient at y from a gamma table (stations n = 1..16):
/// ca = 4 gamma(y) b2 / c(y), gamma interpolated as in [`strip`].
pub fn local_lift_coefficient(geo: &WingGeometry, lift_table: &[f64; 16], y: f64) -> f64 {
    let mut circulation = [0.0f64; 17];
    circulation[1..].copy_from_slice(lift_table);
    let chord = geo.planform.chord_at(y).0;
    if chord == 0.0 || geo.half_span_m == 0.0 {
        return 0.0;
    }
    let gamma = interpolate_circulation(
        (y / geo.half_span_m).max(-1.0).min(1.0).acos(),
        &circulation,
    );
    4.0 * gamma * geo.half_span_m / chord
}

/// Strip integration from the tip to the root (port of the Python prototype).
/// `stations` ascending (root first). Steps of at most
/// [`crate::params::NumParams::strip_step_m`], cut at every knot of the
/// centre-of-gravity line and at every output station; trapezoidal sums
///
/// ```text
/// dQ  = h (E_prev + E) q 2 b2
/// MB += h ((Q + h E q 2 b2) sec - (A_prev + A) t q b2^2/2)
/// MD += (A_prev + A) h q b2^2/2
/// ```
///
/// (t = slope of the reference axis, sec = sqrt(1 + t^2)); at a knot of the
/// centre-of-gravity line (MD, MB) are rotated into the new axis
/// direction. [V]
pub fn strip(geo: &WingGeometry, pass: &LoadPass, stations: &[f64]) -> PassResult {
    let mut circulation = [0.0f64; 17];
    for n in 1..=16 {
        circulation[n] = pass.lift_table[n - 1];
    }
    let half_span = geo.half_span_m;
    let shear_scale = pass.dynamic_pressure_pa * half_span * 2.0;
    let moment_scale = pass.dynamic_pressure_pa * half_span * half_span * 0.5;
    let knots = &geo.cg_line.x;
    let mut knot_index: isize = knots.len() as isize - 1;
    let mut y = half_span;
    let tip = interpolate_strip(geo, pass, &circulation, y);
    let (mut lift_prev, mut torsion_prev) = (tip.lift, tip.torsion);
    let (mut chord_prev, mut x_le_prev) = (tip.chord_m, tip.leading_edge_x_m);
    let (mut axis_slope, mut axis_cos, mut axis_sec, mut axis_sin) =
        (0.0f64, 1.0f64, 1.0f64, 0.0f64);
    let (mut shear, mut bending, mut torsion) = (0.0f64, 0.0f64, 0.0f64);
    let mut np_moment = 0.0f64;
    let mut chord_squared_sum = 0.0f64;
    let mut out = vec![StationLoads::default(); stations.len()];
    if stations.is_empty() {
        return PassResult {
            stations: out,
            neutral_point_x_m: 0.0,
            chord_squared_sum_m3: chord_squared_sum,
        };
    }
    let mut station_index: isize = stations.len() as isize - 1;
    loop {
        let mut step = geo.params.num.strip_step_m;
        if knot_index >= 0 && knots[knot_index as usize] > y - step {
            step = y - knots[knot_index as usize]; // cut at the cg-line knot
        }
        let mut at_station = false;
        if stations[station_index as usize] >= y - step {
            step = y - stations[station_index as usize]; // cut at the station
            at_station = true;
        }
        y = y - step;
        let strip = interpolate_strip(geo, pass, &circulation, y);
        let lift = strip.lift;
        let mut torsion_term = strip.torsion * axis_cos;
        let shear_increment_new = step * lift * shear_scale;
        let shear_increment = step * lift_prev * shear_scale + shear_increment_new;
        bending = bending
            + step
                * ((shear + shear_increment_new) * axis_sec
                    - (torsion_term + torsion_prev) * axis_slope * moment_scale);
        shear = shear + shear_increment;
        torsion = torsion + (torsion_prev + torsion_term) * step * moment_scale;
        // neutral-point accumulators (only evaluated in the neutral-point case)
        chord_squared_sum =
            chord_squared_sum + (chord_prev * chord_prev + strip.chord_m * strip.chord_m) * step;
        np_moment = np_moment
            + ((strip.chord_m + chord_prev) * geo.neutral_point_chord_frac
                + x_le_prev
                + strip.leading_edge_x_m)
                * shear_increment
                / 2.0;
        if knot_index >= 0 && knots[knot_index as usize] >= y {
            // rotate (MD, MB) into the axis direction of the next segment
            let (cos_old, sin_old) = (axis_cos, axis_sin);
            let knot = knot_index as usize;
            axis_slope = if knot_index >= 1 {
                (geo.cg_line.f[knot] - geo.cg_line.f[knot - 1])
                    / (geo.cg_line.x[knot] - geo.cg_line.x[knot - 1])
            } else {
                0.0
            };
            axis_sec = (axis_slope * axis_slope + 1.0).sqrt();
            axis_cos = 1.0 / axis_sec;
            axis_sin = axis_cos * axis_slope;
            let cos_delta = axis_cos * cos_old + axis_sin * sin_old;
            let sin_delta = sin_old * axis_cos - cos_old * axis_sin;
            let (torsion_rot, bending_rot) = (
                torsion * cos_delta - bending * sin_delta,
                bending * cos_delta + torsion * sin_delta,
            );
            torsion = torsion_rot;
            bending = bending_rot;
            torsion_term = torsion_term * axis_cos / cos_old;
            knot_index -= 1;
        }
        if at_station {
            out[station_index as usize] = StationLoads {
                shear_force_n: shear,
                bending_moment_n_m: bending,
                torsion_moment_n_m: torsion,
                chord_m: strip.chord_m,
                cg_chord_frac: strip.cg_chord_frac,
                cm: strip.cm,
                ca_local: 0.0,
                x_factor: 1.0 / axis_sec,
            };
            station_index -= 1;
        }
        lift_prev = lift;
        torsion_prev = torsion_term;
        chord_prev = strip.chord_m;
        x_le_prev = strip.leading_edge_x_m;
        if station_index < 0 {
            break;
        }
    }
    PassResult {
        stations: out,
        neutral_point_x_m: np_moment / shear,
        chord_squared_sum_m3: chord_squared_sum,
    }
}

/// A point load of a PKTL card (extension of the card format, not in the
/// original program; docs/CARDS.md "PKTL"). LIMIT load in deck axes: x
/// aft, y along the half span, z normal to the deck plane (the lift
/// direction).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PointLoad {
    /// Span station y [m] (0 <= y <= b/2).
    pub y_m: f64,
    /// Force F_z normal to the deck plane [N], positive like the lift.
    pub force_n: f64,
    /// Chordwise application point x [m] in the axes of LADA set 2 / BALL
    /// set 2; None: the force acts on the reference axis (no torsion of
    /// its own).
    pub x_m: Option<f64>,
    /// Concentrated moment about the y axis [N m], sign of MD (nose up
    /// positive).
    pub torsion_moment_n_m: f64,
    /// Concentrated moment about the x axis [N m], sign of MB (the
    /// moment of an upward force outboard of the cut is positive).
    pub bending_moment_n_m: f64,
    /// 1-based deck line of the card (0: generated).
    pub line: usize,
}

/// Slope t = dx/dy of the reference axis that [`strip`] uses for the cut
/// at station y: the segment [x_(k-1), x_k] of the prepared
/// centre-of-gravity line with x_(k-1) < y <= x_k (at a knot the
/// integration has already turned into the inboard segment); 0 inboard of
/// the first and outboard of the last knot.
fn reference_axis_slope_at(cg_line: &Polyline, y: f64) -> f64 {
    for k in 1..cg_line.len() {
        let (x0, x1) = (cg_line.x[k - 1], cg_line.x[k]);
        if x0 < y && y <= x1 && x1 != x0 {
            return (cg_line.f[k] - cg_line.f[k - 1]) / (x1 - x0);
        }
    }
    0.0
}

/// Cut loads (Q, MB, MD) of point loads at the output stations, in the
/// frame [`strip`] reports them: Q is the sum of the forces outboard of
/// the cut, the moment vector of forces and concentrated moments about
/// the reference-axis point (x_axis(y), y) is projected onto the axis
/// direction e_t = (t, 1)/sec (MD) and its normal e_b = (1, -t)/sec in the
/// deck plane (MB), t = slope at the station
/// ([`reference_axis_slope_at`]). A load at the station itself
/// (|y_P - y| <= `eps_m`) belongs to the cut (the inboard side of the
/// jump). Exact: no integration, the strip integration of the distributed
/// loads is not changed. The loads are linear, so they are superposed on
/// the strip results.
pub fn point_load_cuts(
    cg_line: &Polyline,
    loads: &[PointLoad],
    stations: &[f64],
    eps_m: f64,
) -> Vec<(f64, f64, f64)> {
    stations
        .iter()
        .map(|&y| {
            let slope = reference_axis_slope_at(cg_line, y);
            let sec = (1.0 + slope * slope).sqrt();
            let (cos, sin) = (1.0 / sec, slope / sec);
            let axis_x = cg_line.at(y);
            let (mut shear, mut moment_x, mut moment_y) = (0.0f64, 0.0f64, 0.0f64);
            for load in loads.iter().filter(|l| l.y_m >= y - eps_m) {
                let x = load.x_m.unwrap_or_else(|| cg_line.at(load.y_m));
                shear += load.force_n;
                moment_x += (load.y_m - y) * load.force_n + load.bending_moment_n_m;
                moment_y += (axis_x - x) * load.force_n + load.torsion_moment_n_m;
            }
            (
                shear,
                moment_x * cos - moment_y * sin,
                moment_x * sin + moment_y * cos,
            )
        })
        .collect()
}

/// LADA set 3: tail and fuselage data (DXSP, DLH, CMNL, TLTW, FLTW, DXNR).
#[derive(Clone, Copy, Debug, Default)]
pub struct TailData {
    /// DXSP: x offset of the aircraft centre of gravity [m]
    pub cg_shift_m: f64,
    /// DLH: tail lever arm L_H [m]
    pub tail_arm_m: f64,
    /// CMNL: zero-lift pitching moment coefficient cm0 of the tail
    pub tail_cm0: f64,
    /// TLTW: tail chord [m]
    pub tail_chord_m: f64,
    /// FLTW: tail area [m^2]
    pub tail_area_m2: f64,
    /// DXNR: neutral-point shift due to the fuselage [m]
    pub fuselage_np_shift_m: f64,
}

/// Input of the tail correction (load factor N1).
#[derive(Clone, Copy, Debug)]
pub struct TailCorrectionInput {
    pub tail: TailData,
    /// x_NP [m] (from the neutral-point case)
    pub neutral_point_x_m: f64,
    /// x of the centre-of-gravity line at the root, x_cg(0) [m]
    pub cg_line_root_x_m: f64,
    /// flight weight W [N] (incl. ballast)
    pub weight_n: f64,
    /// non-lifting weight MF [N] (incl. ballast)
    pub non_lifting_weight_n: f64,
    /// ballast weight [N]
    pub ballast_weight_n: f64,
    /// ballast marker >= 1 ?
    pub ballast_on: bool,
    /// ballast centre of gravity x [m] (None = none)
    pub ballast_cg_x_m: Option<f64>,
    /// wing area S [m^2]
    pub wing_area_m2: f64,
}

/// Result of [`tail_correction`].
#[derive(Clone, Copy, Debug)]
pub struct TailCorrection {
    /// corrected load factor N1 = N + dN
    pub load_factor: f64,
    /// wing lift coefficient after the correction
    pub wing_ca: f64,
}

/// Tail correction N1 = N + dN (manual: "n as total load factor"):
///
/// ```text
/// d   = x_NP - x_cg(0),           l_t = L_H - d
/// M2  = 2 MD_root + cm0_H t_H F_H W n / (S ca0)       (second term if ca0 != 0)
/// num = ((DXSP - DXNR) W + B lever + d (W - MF)) n - M2
/// N1  = num / X / l_t + n,        X = MF (- B with ballast)
/// ca  = (1 - (1 - N1/n0) X / W) ca
/// ```
///
/// Reproduces the original's intermediate values of a regression deck to ~5e-9. [V]
pub fn tail_correction(
    input: &TailCorrectionInput,
    load_factor: f64,
    card_load_factor: f64,
    wing_ca: f64,
    card_ca: f64,
    root_torsion_n_m: f64,
) -> TailCorrection {
    let tail = &input.tail;
    let mut relieved_weight = input.non_lifting_weight_n;
    let mut ballast_lever = 0.0f64;
    let np_offset = input.neutral_point_x_m - input.cg_line_root_x_m;
    if input.ballast_on {
        relieved_weight = relieved_weight - input.ballast_weight_n;
        ballast_lever = np_offset;
        if let Some(cg) = input.ballast_cg_x_m {
            ballast_lever = cg - input.cg_line_root_x_m;
        }
    }
    let tail_lever = tail.tail_arm_m - np_offset;
    let mut moment = root_torsion_n_m * 2.0;
    if card_ca != 0.0 {
        moment = moment
            + tail.tail_cm0 * tail.tail_chord_m * tail.tail_area_m2 * input.weight_n * load_factor
                / (input.wing_area_m2 * card_ca);
    }
    let lifting_weight = input.weight_n - input.non_lifting_weight_n;
    let numerator = ((tail.cg_shift_m - tail.fuselage_np_shift_m) * input.weight_n
        + input.ballast_weight_n * ballast_lever
        + np_offset * lifting_weight)
        * load_factor
        - moment;
    let n1 = numerator / relieved_weight / tail_lever + load_factor;
    let ratio = n1 / card_load_factor;
    let ca_new = (1.0 - (1.0 - ratio) * relieved_weight / input.weight_n) * wing_ca;
    TailCorrection {
        load_factor: n1,
        wing_ca: ca_new,
    }
}

/// Ballast mass and centre of gravity (see [`ballast_mass_and_cg`]).
#[derive(Clone, Copy, Debug)]
pub struct BallastSummary {
    /// total ballast mass [kg]
    pub mass_kg: f64,
    /// ballast centre of gravity x [m]; None when BALL set 2 has <= 1 word
    pub cg_x_m: Option<f64>,
}

/// Ballast mass and centre of gravity (BALL handler): nodes = union of the
/// y values of both sets,
///
/// ```text
/// mass = SUM (f_a + f_b) dy,   S = f_a + f_b
/// cg   = SUM (x_a (S + f_a) + x_b (S + f_b)) dy/3 / mass
/// ```
///
/// The node union is derived from the printed ballast listing [U]; the
/// result matches the reference listing of a regression deck [V].
pub fn ballast_mass_and_cg(
    mass_per_length: &Polyline,
    x_position: &Polyline,
    x_word_count: usize,
) -> BallastSummary {
    let mut ys: Vec<f64> = mass_per_length
        .x
        .iter()
        .chain(x_position.x.iter())
        .copied()
        .collect();
    ys.sort_by(|a, b| a.partial_cmp(b).unwrap());
    ys.dedup();
    let mut sum = 0.0f64;
    let mut moment = 0.0f64;
    for k in 1..ys.len() {
        let (ya, yb) = (ys[k - 1], ys[k]);
        let (fa, fb) = (mass_per_length.at(ya), mass_per_length.at(yb));
        let dy = yb - ya;
        let f_sum = fa + fb;
        sum = sum + f_sum * dy;
        if x_word_count > 1 {
            let (xa, xb) = (x_position.at(ya), x_position.at(yb));
            moment = moment + (xa * (f_sum + fa) + xb * (f_sum + fb)) * dy / 3.0;
        }
    }
    let cg = (x_word_count > 1 && sum != 0.0).then(|| moment / sum);
    BallastSummary {
        mass_kg: sum,
        cg_x_m: cg,
    }
}

/// Result of [`alpha_jump_correction`], per Multhopp station n = 1..16.
#[derive(Clone, Copy, Debug)]
pub struct JumpCorrection {
    /// correction of the right-hand side alpha_n [rad] (added before solving)
    pub rhs_rad: [f64; 16],
    /// circulation gamma_s of the split-off jumps (added after solving)
    pub gamma: [f64; 16],
}

/// Multhopp correction for jumps in the alpha distribution (Fortran SPRUK,
/// called with F=0 before and F=1 after solving). [V] against the VERTEILUNG
/// blocks (ALS and ALA) of an reference listing, 16/16 stations to 5 digits.
///
/// A jump exists where two consecutive corner points have the same y
/// (exact comparison `W[i] == W[i+2]`); only the pairs j = 1 .. (nw-6)/2
/// are searched (0-based, nw = word count of the ALS/ALA set incl. the
/// extra word). Per jump: eta* = y_j/b2, theta* = acos(eta*),
/// s* = sqrt(1-eta*^2), Dalpha = (alpha_{j+1} - alpha_j)*pi/180, and at the
/// stations n = 1..16 (eta_n = cos(n pi/32), s_n = sin):
///
/// ```text
/// f1 = ln|(s_n + s*)/(s_n - s*)|,
/// f2 = ln|(eta_n s* + s_n eta*)/(s_n eta* - eta_n s*)|
/// (for |s_n - s*| < eps: f1 = 0, f2 = 2 ln eta*  [R, not run-verified])
/// symmetric:      g = 2 theta* s_n + eta_n f2 - eta* f1
/// antisymmetric:  g = eta_n f1 - eta* f2
/// gamma_s = g * Dalpha * 2/pi
/// ```
///
/// F=0: right-hand side += -gamma_s * 2 b2/(c_n * a0/2) - Dalpha*[eta_n >= eta*]
/// (jump part split off); F=1: solution += gamma_s.
///
/// `words`: ALS/ALA set (y0 a0 y1 a1 ... [extra word]), alpha in degrees.
/// `chord[n-1]` = chord at station n [m], `lift_slope_half[n-1]` = a0/2 at
/// station n (the MLTH word). `eps` = [`crate::params::NumParams::alpha_jump_eps`].
pub fn alpha_jump_correction(
    words: &[f64],
    half_span_m: f64,
    antisymmetric: bool,
    chord: &[f64; 16],
    lift_slope_half: &[f64; 16],
    eps: f64,
) -> JumpCorrection {
    let mut rhs = [0.0f64; 16];
    let mut gamma_jump = [0.0f64; 16];
    let word_count = words.len();
    if word_count < 6 {
        return JumpCorrection {
            rhs_rad: rhs,
            gamma: gamma_jump,
        };
    }
    let mut j = 1usize;
    while 2 * j + 6 <= word_count {
        let i = 2 * j; // 0-based word index of y_j
        if words[i] == words[i + 2] {
            let eta_jump = words[i] / half_span_m;
            let dalpha = (words[i + 3] - words[i + 1]) * DEG_TO_RAD;
            let sin_jump = (1.0 - eta_jump * eta_jump).sqrt();
            let theta_jump = eta_jump.acos();
            for n in 1..=16usize {
                let eta_n = (PI * (n as f64) / ((MULTHOPP_M + 1) as f64)).cos();
                let sin_n = (1.0 - eta_n * eta_n).sqrt();
                let sin_diff = sin_n - sin_jump;
                let (f1, f2) = if sin_diff.abs() < eps {
                    (0.0, eta_jump.ln() * 2.0)
                } else {
                    let f1 = ((sin_n + sin_jump) / sin_diff).abs().ln();
                    let sin_n_eta_jump = sin_n * eta_jump;
                    let eta_n_sin_jump = eta_n * sin_jump;
                    (
                        f1,
                        ((eta_n_sin_jump + sin_n_eta_jump) / (sin_n_eta_jump - eta_n_sin_jump))
                            .abs()
                            .ln(),
                    )
                };
                let mut g = if antisymmetric {
                    eta_n * f1 - eta_jump * f2
                } else {
                    theta_jump * sin_n * 2.0 + eta_n * f2 - eta_jump * f1
                };
                g = g * dalpha * 2.0 / PI;
                gamma_jump[n - 1] = gamma_jump[n - 1] + g;
                let mut rhs_term =
                    -(half_span_m * g * 2.0 / (chord[n - 1] * lift_slope_half[n - 1]));
                if eta_n >= eta_jump {
                    rhs_term = rhs_term - dalpha;
                }
                rhs[n - 1] = rhs[n - 1] + rhs_term;
            }
        }
        j += 1;
    }
    JumpCorrection {
        rhs_rad: rhs,
        gamma: gamma_jump,
    }
}
