//! Station input of the cross-section part and the interface to the aero
//! part (NOTES.md §8, §11).
//!
//! The cross-section part only reads finished fields of the aero part
//! ([`SectionLoads`]):
//! * station y = LADA output stations, k = 1..n,
//! * envelopes of Q, MB, MD: after EVERY strip pass (also the first pass of
//!   a load case with tail correction and the neutral-point case) the value
//!   with the largest magnitude (signed, strictly larger) is taken per
//!   station, together with its load-case number. Reset only by UMR, not by
//!   UMRA,
//! * per-load-case cut loads Q, MB, MD per (station, load case); the last
//!   pass of a load case wins. Kept here in full precision (f64),
//! * x factor = 1/sec of the reference axis at the station.
//!
//! Station setup: MX = MB envelope, MZ = 0, Q = Q envelope, QH = 0, MT =
//! -MD envelope; per load case Q, MX = MB and MT = MD (negated in the stress
//! part). Chord T(y) and leading edge x_le(y): pair interpolation on UMR
//! sets 1/2, then the elliptical tip correction if an ellipse length (odd
//! trailing word of UMR set 1) is given.

use super::tables::interpolate_pairs;

/// Fuselage [-]: the RULA planform gives the half width T(y), the section
/// part needs the full width as its chord: chord = 2 T(y). Definition, not
/// a tuning value (original: section depth 2 a(x_k)).
pub const FUSELAGE_WIDTH_FACTOR: f64 = 2.0;

/// Cut loads of one station and load case.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct CutLoads {
    /// Shear force Q [N]
    pub shear_force_n: f64,
    /// Bending moment MB [N m]
    pub bending_moment_n_m: f64,
    /// Torsion moment MD [N m]
    pub torsion_moment_n_m: f64,
}

/// One station of a strip pass, as booked into [`SectionLoads::record`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StationCut {
    /// Station y [m]
    pub y_m: f64,
    /// x factor F [-]
    pub x_factor: f64,
    pub loads: CutLoads,
}

/// Loads of the aero part for the cross-section, index k = 1..n (0 =
/// placeholder).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SectionLoads {
    /// Station y [m]
    pub y_m: Vec<f64>,
    /// x factor F = cos(sweep of the reference axis) [-]
    pub x_factor: Vec<f64>,
    /// Envelopes Q [N], MB [N m], MD [N m] and their load case
    pub env_shear_force_n: Vec<f64>,
    pub env_bending_moment_n_m: Vec<f64>,
    pub env_torsion_moment_n_m: Vec<f64>,
    pub env_shear_force_lc: Vec<usize>,
    pub env_bending_moment_lc: Vec<usize>,
    pub env_torsion_moment_lc: Vec<usize>,
    /// Per load-case number (index 1..) and station (index 1..)
    pub per_load_case: Vec<Vec<CutLoads>>,
}

impl SectionLoads {
    /// UMR: clear everything.
    pub fn reset(&mut self) {
        *self = SectionLoads::default();
    }

    /// Book the result of a strip pass for load case `lc`; `sta[i]` =
    /// station i+1.
    pub fn record(&mut self, lc: usize, cuts: &[StationCut]) {
        let station_count = cuts.len();
        let grow = |v: &mut Vec<f64>| {
            if v.len() < station_count + 1 {
                v.resize(station_count + 1, 0.0);
            }
        };
        grow(&mut self.y_m);
        grow(&mut self.x_factor);
        grow(&mut self.env_shear_force_n);
        grow(&mut self.env_bending_moment_n_m);
        grow(&mut self.env_torsion_moment_n_m);
        for v in [
            &mut self.env_shear_force_lc,
            &mut self.env_bending_moment_lc,
            &mut self.env_torsion_moment_lc,
        ] {
            if v.len() < station_count + 1 {
                v.resize(station_count + 1, 0);
            }
        }
        if self.per_load_case.len() < lc + 1 {
            self.per_load_case.resize(lc + 1, Vec::new());
        }
        let row = &mut self.per_load_case[lc];
        row.clear();
        row.push(CutLoads::default());
        for (i, cut) in cuts.iter().enumerate() {
            let station = i + 1;
            let cut_loads = cut.loads;
            self.y_m[station] = cut.y_m;
            self.x_factor[station] = cut.x_factor;
            row.push(cut_loads);
            // |new| > |old| -> take it (signed)
            if cut_loads.torsion_moment_n_m.abs() > self.env_torsion_moment_n_m[station].abs() {
                self.env_torsion_moment_n_m[station] = cut_loads.torsion_moment_n_m;
                self.env_torsion_moment_lc[station] = lc;
            }
            if cut_loads.shear_force_n.abs() > self.env_shear_force_n[station].abs() {
                self.env_shear_force_n[station] = cut_loads.shear_force_n;
                self.env_shear_force_lc[station] = lc;
            }
            if cut_loads.bending_moment_n_m.abs() > self.env_bending_moment_n_m[station].abs() {
                self.env_bending_moment_n_m[station] = cut_loads.bending_moment_n_m;
                self.env_bending_moment_lc[station] = lc;
            }
        }
    }

    /// Number of stations.
    pub fn station_count(&self) -> usize {
        self.y_m.len().saturating_sub(1)
    }
}

/// Planform: UMR set 1 (y, T) and set 2 (y, x_le) as flat pairs, half span,
/// tip chord and tip ellipse.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Planform {
    /// Pairs (y [m], chord [m])
    pub chord_pairs: Vec<f64>,
    /// Pairs (y [m], leading-edge x [m])
    pub leading_edge_pairs: Vec<f64>,
    /// Half span [m]
    pub half_span_m: f64,
    /// Tip chord [m]
    pub tip_chord_m: f64,
    /// Ellipse length [m] (0 = no ellipse)
    pub ellipse_length_m: f64,
    /// x offset of the leading edge at the end of the ellipse [m]
    pub ellipse_le_offset_m: f64,
}

impl Planform {
    /// From UMR set 1 (y, T) and set 2 (y, x_le) as read: an odd trailing
    /// word is the ellipse length or the leading-edge offset respectively (a
    /// single word without a pair gives no ellipse). Half span and tip chord
    /// = last pair of set 1.
    pub fn from_umr(set1: &[f64], set2: &[f64]) -> Planform {
        let split = |words: &[f64]| -> (Vec<f64>, f64) {
            let even_len = words.len() - words.len() % 2;
            let tail = if words.len() % 2 == 1 && even_len >= 2 {
                words[even_len]
            } else {
                0.0
            };
            (words[..even_len].to_vec(), tail)
        };
        let (chord_pairs, ellipse_length_m) = split(set1);
        let (leading_edge_pairs, ellipse_le_offset_m) = split(set2);
        let pair_words = chord_pairs.len();
        let (half_span_m, tip_chord_m) = if pair_words >= 2 {
            (chord_pairs[pair_words - 2], chord_pairs[pair_words - 1])
        } else {
            (0.0, 0.0)
        };
        Planform {
            chord_pairs,
            leading_edge_pairs,
            half_span_m,
            tip_chord_m,
            ellipse_length_m,
            ellipse_le_offset_m,
        }
    }

    /// Chord T(y) [m] and leading edge x_le(y) [m]. Within the tip ellipse
    /// (u = (y - y0) / L, e = 1 - sqrt(1 - u^2)): x_le += offset e,
    /// T -= T_tip e.
    pub fn chord_at(&self, y: f64) -> (f64, f64) {
        let mut chord_m = interpolate_pairs(&self.chord_pairs, y);
        let mut xle = if self.leading_edge_pairs.is_empty() {
            0.0
        } else {
            interpolate_pairs(&self.leading_edge_pairs, y)
        };
        if self.ellipse_length_m != 0.0 {
            let y0 = self.half_span_m - self.ellipse_length_m;
            if y > y0 {
                let u = (y - y0) / self.ellipse_length_m;
                let e = 1.0 - (1.0 - u * u).abs().sqrt();
                xle += self.ellipse_le_offset_m * e;
                chord_m -= self.tip_chord_m * e;
            }
        }
        (chord_m, xle)
    }
}

/// Kind of section run: wing (STRT) or the two runs of the RUMP card.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SectionMode {
    /// Flag 0: wing/tail (STRT)
    #[default]
    Wing,
    /// Flag 1: fuselage, vertical loading (RULA load cases 2j-1): MT = 0, no
    /// load-case loop; the ratios per segment row are kept for flag 2
    Vertical,
    /// Flag 2: fuselage, horizontal loading (RULA load cases 2j): MZ = MX,
    /// MX = 0, QH = Q, Q = 0; per load-case pair (2j-1, 2j) superposed with
    /// the ratios of flag 1
    Horizontal,
}

impl SectionMode {
    /// Flag value of the original program
    pub fn flag(self) -> i32 {
        match self {
            SectionMode::Wing => 0,
            SectionMode::Vertical => 1,
            SectionMode::Horizontal => 2,
        }
    }
}

/// Position of a fuselage section in a bay of a canopy cutout (RUMP words
/// 8 and 9, extension of the card format): the torsion of the open section
/// is carried by the differential bending of the two side walls between
/// the frames bounding the bay (docs/CARDS.md "Cutout bay").
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CutoutBay {
    /// x of the section minus x of the bay middle [m] (lever arm of the
    /// wall couple; +-L/2 at the bounding frames).
    pub arm_m: f64,
    /// Bay length L between the bounding frames [m].
    pub length_m: f64,
}

/// Station data after the setup.
#[derive(Clone, Debug, PartialEq)]
pub struct StationInput {
    /// Station index k
    pub station: usize,
    pub mode: SectionMode,
    /// Span position of the cut [m]
    pub y_m: f64,
    /// Chord T [m]
    pub chord_m: f64,
    /// x of the leading edge [m] (planform)
    pub leading_edge_x_m: f64,
    /// x factor F [-]
    pub x_factor: f64,
    /// Envelopes: MX [N m], MZ [N m], Q [N], QH [N], MT [N m] (= -MD)
    pub moment_x_n_m: f64,
    pub moment_z_n_m: f64,
    pub shear_force_n: f64,
    pub horizontal_shear_force_n: f64,
    pub torsion_moment_n_m: f64,
    /// Reference values of the utilization: MX and Q envelope BEFORE the
    /// fuselage reordering (header line `QUERKRAFT Q=` prints the Q value)
    pub moment_x_ref_n_m: f64,
    pub shear_force_ref_n: f64,
    /// Load case of the MX, Q and MT envelope
    pub env_lc_moment_x: usize,
    pub env_lc_shear_force: usize,
    pub env_lc_torsion: usize,
    /// Per load case 1..nlc (index 0 placeholder): Q [N], MX [N m], MD [N m]
    pub lc_shear_force_n: Vec<f64>,
    pub lc_moment_x_n_m: Vec<f64>,
    pub lc_torsion_moment_n_m: Vec<f64>,
    /// Open fuselage section in a cutout bay (RUMP extension); None:
    /// Saint-Venant torsion of an open section.
    pub cutout_bay: Option<CutoutBay>,
    /// Fuselage section in a window row (RUMP extension); None: the whole
    /// contour or a single opening.
    pub window_bay: Option<super::window_bay::WindowBay>,
}

/// Station for the STRT value s = `card_value_m`: (first index i with y_i > s) - 1; no
/// station > s -> the last station. `None` without stations.
pub fn station_index(loads: &SectionLoads, card_value_m: f64) -> Option<usize> {
    let station_count = loads.station_count();
    if station_count == 0 {
        return None;
    }
    let next_index = (1..=station_count)
        .find(|&i| loads.y_m[i] > card_value_m)
        .unwrap_or(station_count + 1);
    Some((next_index - 1).max(1))
}

/// Setup of station `station` (wing, flag 0).
pub fn wing_station(
    loads: &SectionLoads,
    plan: &Planform,
    station: usize,
    nlc: usize,
) -> StationInput {
    station_with_mode(
        loads,
        plan,
        station,
        nlc,
        SectionMode::Wing,
        loads.x_factor[station],
    )
}

/// Setup of station `station` with mode and x factor (RUMP passes F = 1): vertical
/// -> MT = 0; horizontal -> MZ = MX, MX = 0, QH = Q, Q = 0; fuselage ->
/// T = 2 T(y) (planform = half fuselage width a(x) from the RULA card). The
/// reference values are copied before the reordering.
pub fn station_with_mode(
    loads: &SectionLoads,
    plan: &Planform,
    station: usize,
    nlc: usize,
    mode: SectionMode,
    x_factor: f64,
) -> StationInput {
    let y_m = loads.y_m[station];
    let (mut chord_m, x_le) = plan.chord_at(y_m);
    if mode != SectionMode::Wing {
        chord_m *= FUSELAGE_WIDTH_FACTOR;
    }
    let pick = |get: fn(&CutLoads) -> f64| -> Vec<f64> {
        let mut values = vec![0.0; nlc + 1];
        for (lc, v) in values.iter_mut().enumerate().skip(1) {
            if let Some(row) = loads
                .per_load_case
                .get(lc)
                .and_then(|rows| rows.get(station))
            {
                *v = get(row);
            }
        }
        values
    };
    let (mx_ref, q_ref) = (
        loads.env_bending_moment_n_m[station],
        loads.env_shear_force_n[station],
    );
    let (mut mx, mut mz, mut q, mut qh, mut mt) = (
        mx_ref,
        0.0,
        q_ref,
        0.0,
        -loads.env_torsion_moment_n_m[station],
    );
    match mode {
        SectionMode::Wing => {}
        SectionMode::Vertical => mt = 0.0,
        SectionMode::Horizontal => {
            (mz, mx) = (mx, 0.0);
            (qh, q) = (q, 0.0);
        }
    }
    StationInput {
        station,
        mode,
        y_m,
        chord_m,
        leading_edge_x_m: x_le,
        x_factor,
        moment_x_n_m: mx,
        moment_z_n_m: mz,
        shear_force_n: q,
        horizontal_shear_force_n: qh,
        torsion_moment_n_m: mt,
        moment_x_ref_n_m: mx_ref,
        shear_force_ref_n: q_ref,
        env_lc_moment_x: loads.env_bending_moment_lc[station],
        env_lc_shear_force: loads.env_shear_force_lc[station],
        env_lc_torsion: loads.env_torsion_moment_lc[station],
        lc_shear_force_n: pick(|c| c.shear_force_n),
        lc_moment_x_n_m: pick(|c| c.bending_moment_n_m),
        lc_torsion_moment_n_m: pick(|c| c.torsion_moment_n_m),
        cutout_bay: None,
        window_bay: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn planform_ellipse() {
        // set 1: (0, 2) (5, 1) + ellipse 1 m; set 2: (0, 0) (5, 1) + offset 0.2
        let planform = Planform::from_umr(&[0.0, 2.0, 5.0, 1.0, 1.0], &[0.0, 0.0, 5.0, 1.0, 0.2]);
        assert_eq!(
            (
                planform.half_span_m,
                planform.tip_chord_m,
                planform.ellipse_length_m,
                planform.ellipse_le_offset_m
            ),
            (5.0, 1.0, 1.0, 0.2)
        );
        assert_eq!(planform.chord_at(2.0), (1.6, 0.4));
        // tip: e = 1 -> T = 1 - 1 = 0, x_le = 1 + 0.2
        let (chord_m, x_le) = planform.chord_at(5.0);
        assert!(
            chord_m.abs() < crate::tolerance::FLOAT_EXACT
                && (x_le - 1.2).abs() < crate::tolerance::FLOAT_EXACT
        );
        let planform_no_ellipse = Planform::from_umr(&[0.0, 2.0, 5.0, 1.0], &[]);
        assert_eq!(planform_no_ellipse.chord_at(5.0), (1.0, 0.0));
    }
}
