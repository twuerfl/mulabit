//! Tables of the cross-section part (card reader -> contour walk), 1-based
//! like the Fortran arrays of the original program: index 0 is a placeholder,
//! `v[i]` = element i. Units as in the original: profile in % of the chord,
//! x/y in cm, thicknesses in mm, moduli in N/cm^2, angles in rad.
//!
//! The capacities below are those of the original program; card data beyond
//! them is rejected by the card reader with a diagnostic.

use crate::params::{ConnectorParams, NumParams};

/// Laminates (shells) 1..=21; laminate 21 is the rigid connector.
pub const MAX_LAMINATES: usize = 21;
/// Sections of the shell division along the contour (EINT card), 20 slots.
pub const MAX_EINT_SECTIONS: usize = 20;
/// Webs (STEG card), 5 slots.
pub const MAX_WEBS: usize = 5;
/// LIVT tables: 20 start pointers.
pub const MAX_LIVT_TABLES: usize = 20;
/// LIVT tables: 300 data words shared by all tables.
pub const LIVT_DATA_WORDS: usize = 300;
/// SCHA layer lists: 22 start pointers (shell s owns
/// `layer_words[shell_layer_start[s] .. shell_layer_start[s+1]-1]`).
pub const SCHA_POINTERS: usize = 22;
/// SCHA layer lists: data words shared by all shells [-]. Every shell can
/// take a full card, so the list cannot overflow. The original has 200
/// words in total: sandwich wings with many zones exceed them, and their
/// shells were dropped.
pub const SCHA_DATA_WORDS: usize = MAX_LAMINATES * crate::input::dlff::MAX_WORDS_PER_SET;
/// Profile buffer: 121 points.
pub const MAX_PROFILE_POINTS: usize = 121;

/// Homogenized laminate properties, index 1..=21.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Laminates {
    /// Total thickness D [mm]
    pub thickness_mm: Vec<f64>,
    /// E-weighted centroid depth measured from the outside = reference line
    /// of the wall [mm] (listing column DN)
    pub reference_depth_mm: Vec<f64>,
    /// G-weighted centroid depth [mm] (listing column DS)
    pub shear_centroid_depth_mm: Vec<f64>,
    /// Shear modulus of the shell [N/cm^2]
    pub shear_modulus_n_per_cm2: Vec<f64>,
    /// Density [g/cm^3]
    pub density_g_per_cm3: Vec<f64>,
    /// Density-weighted centroid depth = mass line [mm] (listing column DSS)
    pub mass_line_depth_mm: Vec<f64>,
    /// Membrane modulus E (spanwise) [N/cm^2]
    pub modulus_n_per_cm2: Vec<f64>,
    /// Allowable normal stress [N/cm^2]
    pub sigma_allow_n_per_cm2: Vec<f64>,
    /// Allowable shear stress [N/cm^2]
    pub tau_allow_n_per_cm2: Vec<f64>,
    /// Depth of the critical (lowest sigma_allow/E) layer [mm]; computed but
    /// not used further (the original program only writes it)
    pub critical_layer_depth_mm: Vec<f64>,
}

/// Materials (SCHI cards), index 1..=21, in N/cm^2.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Materials {
    /// 1st word * g: Young's modulus along the span
    pub e_span_n_per_cm2: Vec<f64>,
    /// 2nd word * g: Young's modulus across (chordwise)
    pub e_chord_n_per_cm2: Vec<f64>,
    /// 3rd word * g: shear modulus
    pub shear_modulus_n_per_cm2: Vec<f64>,
    /// 4th word: density [g/cm^3] (not scaled by g)
    pub density_g_per_cm3: Vec<f64>,
    /// 5th word * g: allowable normal stress
    pub sigma_allow_n_per_cm2: Vec<f64>,
    /// 6th word * g: allowable shear stress
    pub tau_allow_n_per_cm2: Vec<f64>,
}

/// Printed values of the homogenization (SCHALE block).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HomogenizationReport {
    /// Bending modulus from the spanwise moduli,
    /// EYB = 4 (SUM E_span t q - 3 z_e^2 SUM E_span t) / D^3 [N/cm^2];
    /// None without spanwise stiffness (E_span = 0 in every layer: no
    /// E-weighted centroid, not evaluated)
    pub bending_modulus_span_n_per_cm2: Option<f64>,
    /// Bending modulus from the chordwise moduli (EXB) [N/cm^2]; None
    /// without chordwise stiffness
    pub bending_modulus_chord_n_per_cm2: Option<f64>,
    /// Buckling modulus EBEUL = (sqrt(EYB EXB) + EXB) / 2 [N/cm^2]; None if
    /// EYB or EXB is not evaluated
    pub buckling_modulus_n_per_cm2: Option<f64>,
    /// E / E_ref [-]
    pub modulus_ratio: f64,
}

/// All tables of one cross-section.
#[derive(Clone, Debug, PartialEq)]
pub struct SectionTables {
    /// Profile x, y [% chord] and contour normal angle [rad] (card value /
    /// 1e4), points 1..=n
    pub profile_x_pct: Vec<f64>,
    pub profile_y_pct: Vec<f64>,
    pub profile_normal_angle: Vec<f64>,
    /// Number of profile points
    pub profile_points: usize,
    /// EINT sections: shell (laminate) number, search mode, boundary x
    /// relative [% chord], absolute [cm] or LIVT number
    pub eint_laminate: Vec<f64>,
    pub eint_search_mode: Vec<f64>,
    pub eint_pos_rel_pct: Vec<f64>,
    pub eint_pos_abs_cm: Vec<f64>,
    /// Number of webs
    pub web_count: i32,
    /// Webs: x on the upper/lower side relative [% chord] and absolute [cm]
    /// (or 999 * LIVT number), web laminate
    pub web_upper_rel_pct: Vec<f64>,
    pub web_upper_abs_cm: Vec<f64>,
    pub web_lower_rel_pct: Vec<f64>,
    pub web_lower_abs_cm: Vec<f64>,
    pub web_laminate: Vec<f64>,
    /// SCHA: layers of shell s = `layer_words[shell_layer_start[s] ..
    /// shell_layer_start[s+1]-1]` as pairs (material, thickness mm; a
    /// thickness < 0 is -LIVT number)
    pub shell_layer_start: Vec<i32>,
    pub layer_words: Vec<f64>,
    /// Laminate number of the rigid connector (21)
    pub connector_laminate: i32,
    /// LIVT table n = pairs (y [m], value) in
    /// `livt_data[livt_start[n] .. livt_start[n+1]-1]`
    pub livt_start: Vec<i32>,
    pub livt_data: Vec<f64>,
    pub laminates: Laminates,
    pub materials: Materials,
    /// STRT option `*Q`: straight contour pieces
    pub straight_pieces: bool,
    /// Option `*T`: additional printout of torsion/shear flow per cell. Stays
    /// set until `*TN` (the STRT/RUMP option scanner changes the flag only on
    /// `*T`/`*TN`; manual: "Default: *TN").
    pub print_torsion_detail: bool,
    /// Reference modulus = 1st word * g of the first SCHI card [N/cm^2]
    pub e_ref_n_per_cm2: f64,
}

/// Fortran IFIX (truncation towards 0).
pub(crate) fn ifix(x: f64) -> i32 {
    x.trunc() as i32
}

/// Fortran SIGN(a, b).
pub(crate) fn sign(a: f64, b: f64) -> f64 {
    if b >= 0.0 {
        a.abs()
    } else {
        -a.abs()
    }
}

/// Fortran NINT(x) as compiled: IFIX(x + SIGN(0.5, x)).
pub(crate) fn nint(x: f64) -> i32 {
    ifix(sign(0.5, x) + x)
}

fn one_based(n: usize) -> Vec<f64> {
    vec![0.0; n + 1]
}

impl Laminates {
    fn new() -> Self {
        let zeros = || one_based(MAX_LAMINATES);
        Laminates {
            thickness_mm: zeros(),
            reference_depth_mm: zeros(),
            shear_centroid_depth_mm: zeros(),
            shear_modulus_n_per_cm2: zeros(),
            density_g_per_cm3: zeros(),
            mass_line_depth_mm: zeros(),
            modulus_n_per_cm2: zeros(),
            sigma_allow_n_per_cm2: zeros(),
            tau_allow_n_per_cm2: zeros(),
            critical_layer_depth_mm: zeros(),
        }
    }
}

impl SectionTables {
    /// Program start: empty tables, laminate 21 = rigid connector, all SCHA
    /// pointers = 1.
    pub fn program_start(con: &ConnectorParams) -> Self {
        let mut lam = Laminates::new();
        let connector = MAX_LAMINATES;
        lam.thickness_mm[connector] = con.thickness_mm;
        lam.reference_depth_mm[connector] = con.reference_depth_mm;
        lam.shear_centroid_depth_mm[connector] = con.reference_depth_mm;
        lam.shear_modulus_n_per_cm2[connector] = con.shear_modulus_n_per_cm2;
        lam.modulus_n_per_cm2[connector] = con.membrane_modulus_n_per_cm2;
        lam.sigma_allow_n_per_cm2[connector] = con.sigma_allowable_n_per_cm2;
        lam.tau_allow_n_per_cm2[connector] = con.tau_allowable_n_per_cm2;
        let zeros = || one_based(MAX_LAMINATES);
        SectionTables {
            profile_x_pct: one_based(MAX_PROFILE_POINTS),
            profile_y_pct: one_based(MAX_PROFILE_POINTS),
            profile_normal_angle: one_based(MAX_PROFILE_POINTS),
            profile_points: 0,
            eint_laminate: one_based(MAX_EINT_SECTIONS),
            eint_search_mode: one_based(MAX_EINT_SECTIONS),
            eint_pos_rel_pct: one_based(MAX_EINT_SECTIONS),
            eint_pos_abs_cm: one_based(MAX_EINT_SECTIONS),
            web_count: 0,
            web_upper_rel_pct: one_based(MAX_WEBS),
            web_upper_abs_cm: one_based(MAX_WEBS),
            web_lower_rel_pct: one_based(MAX_WEBS),
            web_lower_abs_cm: one_based(MAX_WEBS),
            web_laminate: one_based(MAX_WEBS),
            shell_layer_start: vec![1; SCHA_POINTERS + 1],
            layer_words: one_based(SCHA_DATA_WORDS),
            connector_laminate: MAX_LAMINATES as i32,
            livt_start: vec![0; MAX_LIVT_TABLES + 2],
            livt_data: one_based(LIVT_DATA_WORDS),
            laminates: lam,
            materials: Materials {
                e_span_n_per_cm2: zeros(),
                e_chord_n_per_cm2: zeros(),
                shear_modulus_n_per_cm2: zeros(),
                density_g_per_cm3: zeros(),
                sigma_allow_n_per_cm2: zeros(),
                tau_allow_n_per_cm2: zeros(),
            },
            straight_pieces: false,
            print_torsion_detail: false,
            e_ref_n_per_cm2: 0.0,
        }
    }

    /// Value of LIVT table `table` at span position y [m] (pairs (y, value), search
    /// in the direction of the y values, linear inter-/extrapolation with the
    /// boundary interval).
    ///
    /// DEFECTS D4: with only one pair the original returns its y instead
    /// of its value; here the value (constant table). Undefined table -> 0.
    pub fn livt_value(&self, table: i32, y_m: f64) -> f64 {
        if table < 1 || table as usize > MAX_LIVT_TABLES {
            return 0.0;
        }
        let start = self.livt_start[table as usize];
        let end = self.livt_start[table as usize + 1];
        if start < 1 || end <= start {
            return 0.0;
        }
        interpolate_pairs(&self.livt_data[start as usize..end as usize], y_m)
    }

    /// Shell `lam` has layers with a LIVT thickness (the original marks this
    /// by negating the first material word; checked directly here).
    pub fn shell_has_livt(&self, lam: i32) -> bool {
        if lam < 1 || lam as usize > SCHA_POINTERS - 1 {
            return false;
        }
        let (j0, j1) = (
            self.shell_layer_start[lam as usize],
            self.shell_layer_start[lam as usize + 1] - 1,
        );
        let mut j = j0;
        while j < j1 {
            if self.layer_words[j as usize + 1] < 0.0 {
                return true;
            }
            j += 2;
        }
        false
    }

    /// Layers of shell `shell` as (material number, thickness mm or -LIVT number).
    pub fn shell_layers(&self, shell: usize) -> Vec<(i32, f64)> {
        if shell == 0 || shell >= SCHA_POINTERS {
            return Vec::new();
        }
        let (j0, j1) = (
            self.shell_layer_start[shell] as usize,
            self.shell_layer_start[shell + 1] as usize,
        );
        let mut layers = Vec::new();
        let mut j = j0;
        while j < j1 {
            layers.push((
                nint(self.layer_words[j].abs()),
                self.layer_words.get(j + 1).copied().unwrap_or(0.0),
            ));
            j += 2;
        }
        layers
    }

    /// Layer stack -> homogeneous shell for laminate `lam` at span position
    /// y [m]. Layers run from the outside inwards; a thickness < 0 is a LIVT
    /// number.
    ///
    /// With the layer depth z (from the outside, layer i from z0 = z - t to
    /// z) the sums are taken over the layers:
    /// * first moments `SUM P (z^2 - z0^2)` = `SUM P (2z - t) t`,
    /// * stiffness sums `SUM P t`,
    /// * second moments `SUM P (z^3 - z0^3)` = `SUM P t (z0^2 + z0 z + z^2)`,
    ///
    /// for P = E_span, E_chord, G and density. Centroid depth = first moment
    /// / (2 SUM P t), smeared property = SUM P t / D.
    ///
    /// Defect corrections (docs/DEFECTS.md): D1 critical depth
    /// initialised to 0 on every call (original: stale value); D2 layers with
    /// thickness 0 or material 0 are skipped (original: reads material 0
    /// from aliased memory, 0/0 in the minimum search).
    pub fn homogenize(&mut self, lam: i32, y_m: f64, num: &NumParams) -> HomogenizationReport {
        let lam_index = lam as usize;
        if lam_index == 0 || lam_index >= SCHA_POINTERS {
            return HomogenizationReport::default();
        }
        let (mut depth, mut e_span_first, mut e_span_t, mut e_chord_first, mut e_chord_t) =
            (0.0f64, 0.0, 0.0, 0.0, 0.0);
        let (mut shear_first, mut shear_t, mut density_t, mut density_first) =
            (0.0f64, 0.0, 0.0, 0.0);
        let (mut e_span_second, mut e_chord_second) = (0.0f64, 0.0);
        let mut min_sigma_ratio = num.allowable_ratio_start;
        let mut min_tau_ratio = num.allowable_ratio_start;
        let mut critical_depth = 0.0; // D1
        let j0 = self.shell_layer_start[lam_index];
        let j1 = self.shell_layer_start[lam_index + 1] - 1;
        let mut j = j0;
        while j <= j1 {
            let word_idx = j as usize;
            let mut t = self.layer_words.get(word_idx + 1).copied().unwrap_or(0.0);
            if t < 0.0 {
                t = self.livt_value(nint(-t), y_m);
            }
            self.layer_words[word_idx] = self.layer_words[word_idx].abs();
            let material = nint(self.layer_words[word_idx]);
            if t == 0.0 || material < 1 || material as usize > MAX_LAMINATES {
                j += 2; // D2
                continue;
            }
            let material = material as usize;
            let mat = &self.materials;
            let e_span = mat.e_span_n_per_cm2[material];
            let e_chord = mat.e_chord_n_per_cm2[material];
            let shear = mat.shear_modulus_n_per_cm2[material];
            // a layer without stiffness carries no stress (honeycomb in its
            // plane): it does not limit the strain of the shell
            if e_span != 0.0 {
                let ratio = mat.sigma_allow_n_per_cm2[material] / e_span;
                if ratio < min_sigma_ratio {
                    min_sigma_ratio = ratio;
                    critical_depth = depth;
                }
            }
            if shear != 0.0 {
                let ratio = mat.tau_allow_n_per_cm2[material] / shear;
                if ratio < min_tau_ratio {
                    min_tau_ratio = ratio;
                }
            }
            depth += t;
            // (z^2 - z0^2) = (2 z - t) t
            let first = (depth * 2.0 - t) * t;
            e_span_first += first * e_span;
            e_span_t += e_span * t;
            e_chord_first += e_chord * first;
            e_chord_t += e_chord * t;
            shear_first += shear * first;
            shear_t += shear * t;
            density_t += mat.density_g_per_cm3[material] * t;
            density_first += mat.density_g_per_cm3[material] * first;
            let top = depth - t;
            // t (z0^2 + z0 z + z^2) = z^3 - z0^3
            let cube = top * top + top * depth + depth * depth;
            e_chord_second += e_chord * t * cube;
            e_span_second += e_span * t * cube;
            j += 2;
        }
        let depth3 = depth.powi(3);
        // bending modulus about the E-weighted centroid; a shell without
        // stiffness in that direction (E = 0 in every layer) has no centroid
        // and no bending modulus: not evaluated
        let bending_modulus = |first: f64, total: f64, second: f64| {
            (total != 0.0).then(|| {
                let centroid = first / (total * 2.0);
                (second - centroid * centroid * total * 3.0) * 4.0 / depth3
            })
        };
        let bending_chord = bending_modulus(e_chord_first, e_chord_t, e_chord_second);
        let bending_span = bending_modulus(e_span_first, e_span_t, e_span_second);
        let buckling = bending_span
            .zip(bending_chord)
            .map(|(span, chord)| ((span * chord).sqrt() + chord) / 2.0);
        let half_depth = depth / 2.0;
        // Reference line = E-weighted centroid (DN). Without spanwise
        // stiffness (E = 0 in every layer) it is undefined; the wall is then
        // a pure shear wall and its line is the G-weighted centroid (DS), or
        // the mid-thickness without shear stiffness either. The SCHALE print
        // shows DN as not evaluated ([`super::ShellPrint`]).
        let reference_depth = if e_span_t != 0.0 {
            e_span_first / (e_span_t * 2.0)
        } else if shear_t != 0.0 {
            shear_first / (shear_t * 2.0)
        } else {
            half_depth
        };
        // Mass line = density-weighted centroid (DSS). A massless shell
        // (density 0 in every layer) has none; its mass terms vanish, the
        // mid-thickness only keeps them finite (0 x position). The SCHALE
        // print shows DSS as not evaluated.
        let mass_line_depth = if density_t != 0.0 {
            density_first / density_t / 2.0
        } else {
            half_depth
        };
        let lam_table = &mut self.laminates;
        lam_table.thickness_mm[lam_index] = depth;
        lam_table.reference_depth_mm[lam_index] = reference_depth;
        lam_table.sigma_allow_n_per_cm2[lam_index] = min_sigma_ratio * e_span_t / depth;
        lam_table.tau_allow_n_per_cm2[lam_index] = min_tau_ratio * shear_t / depth;
        lam_table.critical_layer_depth_mm[lam_index] = critical_depth;
        lam_table.shear_centroid_depth_mm[lam_index] = shear_first / (shear_t * 2.0);
        lam_table.shear_modulus_n_per_cm2[lam_index] = (shear_t / depth).abs();
        lam_table.density_g_per_cm3[lam_index] = (density_t / depth).abs();
        lam_table.mass_line_depth_mm[lam_index] = mass_line_depth;
        lam_table.modulus_n_per_cm2[lam_index] = e_span_t / depth;
        HomogenizationReport {
            bending_modulus_span_n_per_cm2: bending_span,
            bending_modulus_chord_n_per_cm2: bending_chord,
            buckling_modulus_n_per_cm2: buckling,
            modulus_ratio: lam_table.modulus_n_per_cm2[lam_index] / self.e_ref_n_per_cm2,
        }
    }
}

/// Linear interpolation in a pair table `pairs` = (y, value) pairs, searching in
/// the direction of the y values; outside the table the boundary interval is
/// extrapolated.
///
/// D4 fix: fewer than 2 pairs -> the value of the pair (original: its y).
pub fn interpolate_pairs(pairs: &[f64], y: f64) -> f64 {
    let word_count = pairs.len();
    if word_count < 4 {
        return if word_count >= 2 {
            pairs[1]
        } else {
            pairs.first().copied().unwrap_or(0.0)
        };
    }
    let last = word_count - word_count % 2 - 2;
    let dir = if pairs[last] - pairs[0] < 0.0 {
        -1.0
    } else {
        1.0
    };
    let mut k = 2;
    let mut yk = 0.0;
    let mut found = false;
    while k <= last {
        yk = pairs[k];
        if (yk - y) * dir > 0.0 {
            found = true;
            break;
        }
        k += 2;
    }
    if !found {
        k = last;
        yk = pairs[k];
    }
    let (y0, v0) = (pairs[k - 2], pairs[k - 1]);
    (pairs[k + 1] - v0) * (y - y0) / (yk - y0) + v0
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::section::ShellPrint;
    use crate::tolerance::FLOAT_EXACT;

    /// Tables with shell 1 = layers (material, thickness mm).
    fn one_shell(layers: &[(usize, f64)]) -> SectionTables {
        let mut tables = SectionTables::program_start(&ConnectorParams::default());
        let mut word = 1usize;
        for &(material, thickness_mm) in layers {
            tables.layer_words[word] = material as f64;
            tables.layer_words[word + 1] = thickness_mm;
            word += 2;
        }
        tables.shell_layer_start[1] = 1;
        for start in &mut tables.shell_layer_start[2..] {
            *start = word as i32;
        }
        tables
    }

    /// Material `index` with E_span, E_chord, G [N/cm^2] and density [g/cm^3].
    fn set_material(tables: &mut SectionTables, index: usize, e: f64, g: f64, density: f64) {
        let mat = &mut tables.materials;
        mat.e_span_n_per_cm2[index] = e;
        mat.e_chord_n_per_cm2[index] = e;
        mat.shear_modulus_n_per_cm2[index] = g;
        mat.density_g_per_cm3[index] = density;
        mat.sigma_allow_n_per_cm2[index] = 1.0e4;
        mat.tau_allow_n_per_cm2[index] = 1.0e4;
    }

    /// A shell with E = 0 in every layer (pure shear wall) has no
    /// E-weighted reference line DN and no bending moduli: not evaluated in
    /// the print, while the section line falls back to the G-weighted
    /// centroid (finite, no NaN in the contour walk).
    #[test]
    fn shell_without_stiffness_has_no_reference_line() {
        let mut tables = one_shell(&[(1, 1.0), (2, 3.0)]);
        set_material(&mut tables, 1, 0.0, 1.0e5, 1.5);
        set_material(&mut tables, 2, 0.0, 3.0e5, 1.5);
        let report = tables.homogenize(1, 0.0, &NumParams::default());
        let lam = &tables.laminates;
        // G-weighted centroid: (1e5 * 1 * 0.5 + 3e5 * 3 * 2.5) / (1e5 + 9e5) [mm]
        let shear_centroid = (1.0e5 * 0.5 + 9.0e5 * 2.5) / 1.0e6;
        assert_eq!(lam.reference_depth_mm[1], lam.shear_centroid_depth_mm[1]);
        assert!((lam.reference_depth_mm[1] - shear_centroid).abs() < FLOAT_EXACT);
        assert_eq!(report.bending_modulus_span_n_per_cm2, None);
        assert_eq!(report.bending_modulus_chord_n_per_cm2, None);
        assert_eq!(report.buckling_modulus_n_per_cm2, None);
        let print = ShellPrint::new(&tables, 1, 0.0, report);
        assert_eq!(print.reference_depth_mm, None);
        assert_eq!(print.mass_line_depth_mm, Some(2.0));
        let mut out = String::new();
        crate::section::listing::shell_block(&mut out, &print, '0');
        assert!(!out.contains("NaN"), "{out}");
        assert_eq!(
            out.matches(crate::strength::NOT_EVALUATED).count(),
            4,
            "{out}"
        );
    }

    /// A massless shell (density 0 in every layer) has no mass line DSS:
    /// not evaluated in the print, finite mid-thickness in the table (its
    /// mass terms are 0).
    #[test]
    fn massless_shell_has_no_mass_line() {
        let mut tables = one_shell(&[(1, 2.0)]);
        set_material(&mut tables, 1, 7.0e6, 3.0e5, 0.0);
        let report = tables.homogenize(1, 0.0, &NumParams::default());
        assert_eq!(tables.laminates.mass_line_depth_mm[1], 1.0);
        assert_eq!(tables.laminates.reference_depth_mm[1], 1.0);
        // single isotropic layer: bending modulus = membrane modulus
        let eyb = report.bending_modulus_span_n_per_cm2.unwrap();
        assert!((eyb / 7.0e6 - 1.0).abs() < FLOAT_EXACT, "{eyb}");
        let print = ShellPrint::new(&tables, 1, 0.0, report);
        assert_eq!(print.mass_line_depth_mm, None);
        assert_eq!(print.reference_depth_mm, Some(1.0));
        let mut out = String::new();
        crate::section::listing::shell_block(&mut out, &print, '0');
        assert!(!out.contains("NaN"), "{out}");
        assert_eq!(
            out.matches(crate::strength::NOT_EVALUATED).count(),
            1,
            "{out}"
        );
    }
}
