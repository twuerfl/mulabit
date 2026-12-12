//! Fuselage section in a window row (extension of the port, docs/PROJECT.md
//! "Side openings with a carrying roof", docs/CARDS.md "Window bay"): the
//! side openings cut the shell into a lower U section and a roof strip,
//! joined by the posts between the openings.
//!
//! **Method.** The two parts are the chords of a framed (Vierendeel) girder
//! with posts (Bruhn 1973, frames and cutouts; Niu 1988, window belts).
//! Both chords bend with the same curvature and carry an axial couple N h
//! (h = distance of their centroids): M = M_s + N h. The couple can change
//! only through the posts, which are smeared into a shear connection of the
//! stiffness K_s [N/m^2]: the partial-interaction equation of two-part
//! beams (Newmark, Siess, Viest 1951)
//!
//!   N'' = alpha^2 (N - c M),   alpha^2 = K_s (1/EA_l + 1/EA_r + h^2/EI_s),
//!   c = EA* h / EI_f,  EI_s = EI_l + EI_r,  EI_f = EI_s + EA* h^2,
//!   EA* = EA_l EA_r / (EA_l + EA_r),
//!
//! solved with the section constant over the row, the moment linear, N = 0
//! at a free end of the roof (next to an open cockpit) and no slip (N' = 0)
//! at the closed shell. Between two posts N is constant: it is taken at the
//! middle of the post bay, the rest of the moment there (Q times the lever
//! arm from the bay middle) bends the chords themselves. Limits: no posts
//! and free ends: N = 0, the chords side by side (EI_s); stiff posts: N =
//! c M, the full section (EI_f).

use crate::consts::CM_PER_M;

/// alpha L below which the posts count as absent (series limit of the
/// hyperbolic functions, rounding) [-].
const NEGLIGIBLE_INTERACTION: f64 = 1e-4;

/// Position of a fuselage section in a window row (RUMP words 10 to 15).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WindowBay {
    /// x of the section minus x of the post-bay middle [m].
    pub post_arm_m: f64,
    /// Length p of the post bay (post centre to post centre) [m].
    pub post_bay_length_m: f64,
    /// Post-bay middle from the forward end of the row [m].
    pub row_position_m: f64,
    /// Length L of the row [m].
    pub row_length_m: f64,
    /// The roof ends at the closed shell (forward, aft end); false: free
    /// end (open cockpit or windshield beside the row).
    pub closed_ends: [bool; 2],
    /// Shear stiffness of the posts per length of the row K_s [N/m^2]: both
    /// sides, force per relative x displacement of roof and lower shell;
    /// 0: no posts.
    pub post_stiffness_n_per_m2: f64,
}

/// Stiffness of one part (chord) of the section.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Chord {
    /// Axial stiffness EA [N].
    pub axial_stiffness_n: f64,
    /// Height of the centroid [m].
    pub centroid_y_m: f64,
    /// Bending stiffness about the own horizontal axis [N m^2].
    pub bending_stiffness_n_m2: f64,
}

/// The window bay solved for unit loads. Signs of the solver: the moment MX
/// puts the top into compression, dMX/dx = -Q.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WindowBaySolution {
    pub bay: WindowBay,
    /// Lower shell and roof.
    pub chords: [Chord; 2],
    /// EI_s = EI_l + EI_r (no axial couple) [N m^2].
    pub separate_bending_stiffness_n_m2: f64,
    /// EI_f of the full section [N m^2].
    pub full_bending_stiffness_n_m2: f64,
    /// Degree of composite action eta = N / (c M) at constant moment [-]:
    /// 0 separate chords, 1 full section.
    pub interaction: f64,
    /// Compression of the roof (tension of the lower shell) per unit moment
    /// MX [N per N m] and per unit shear force Q [N per N].
    pub axial_per_moment_per_m: f64,
    pub axial_per_shear: f64,
    /// Bending stiffness of the bay for the stick model EI_s / (1 - eta c h)
    /// [N m^2].
    pub effective_bending_stiffness_n_m2: f64,
}

/// cosh(a) / cosh(b) for |a| <= b without overflow.
fn cosh_ratio(a: f64, b: f64) -> f64 {
    let a = a.abs();
    ((a - b).exp() + (-a - b).exp()) / (1.0 + (-2.0 * b).exp())
}

impl WindowBaySolution {
    /// None: a chord without stiffness or the roof not above the lower
    /// shell.
    pub fn new(bay: WindowBay, lower: Chord, roof: Chord) -> Option<Self> {
        let positive = |v: f64| v > 0.0 && v.is_finite();
        let h = roof.centroid_y_m - lower.centroid_y_m;
        let (ea_l, ea_r) = (lower.axial_stiffness_n, roof.axial_stiffness_n);
        let separate = lower.bending_stiffness_n_m2 + roof.bending_stiffness_n_m2;
        if ![
            ea_l,
            ea_r,
            separate,
            h,
            bay.row_length_m,
            bay.post_bay_length_m,
        ]
        .into_iter()
        .all(positive)
        {
            return None;
        }
        let ea = ea_l * ea_r / (ea_l + ea_r);
        let full = separate + ea * h * h;
        let c = ea * h / full;
        let alpha = (bay.post_stiffness_n_per_m2.max(0.0) * (1.0 / ea + h * h / separate)).sqrt();
        let (xi, length) = (bay.row_position_m, bay.row_length_m);
        let al = alpha * length;
        // eta at constant moment and the length g: N = c (eta M_b + g M')
        let (interaction, lag_m) = if al < NEGLIGIBLE_INTERACTION {
            match bay.closed_ends {
                // the couple of the closed ends is constant: c M(L/2)
                [true, true] => (1.0, 0.5 * length - xi),
                _ => (0.0, 0.0),
            }
        } else {
            match bay.closed_ends {
                [false, false] => (1.0 - cosh_ratio(alpha * (xi - 0.5 * length), 0.5 * al), 0.0),
                [true, true] => {
                    // [cosh(a (L - xi)) - cosh(a xi)] / (a sinh(a L))
                    let sinh_over =
                        |u: f64| ((u - al).exp() + (-u - al).exp()) / (1.0 - (-2.0 * al).exp());
                    (
                        1.0,
                        (sinh_over(alpha * (length - xi)) - sinh_over(alpha * xi)) / alpha,
                    )
                }
                // one free end: M' lags only beside the closed end
                // (weighted so that it vanishes without posts)
                [closed_forward, _] => {
                    let to_closed = if closed_forward { xi } else { length - xi };
                    let sign = if closed_forward { 1.0 } else { -1.0 };
                    let free = cosh_ratio(0.0, al);
                    (
                        1.0 - cosh_ratio(alpha * to_closed, al),
                        sign * (-alpha * to_closed).exp() / alpha * (1.0 - free),
                    )
                }
            }
        };
        // M at the bay middle = MX + Q arm, M' = -Q
        let axial_per_moment = c * interaction;
        let axial_per_shear = c * (interaction * bay.post_arm_m - lag_m);
        Some(Self {
            bay,
            chords: [lower, roof],
            separate_bending_stiffness_n_m2: separate,
            full_bending_stiffness_n_m2: full,
            interaction,
            axial_per_moment_per_m: axial_per_moment,
            axial_per_shear,
            effective_bending_stiffness_n_m2: separate / (1.0 - axial_per_moment * h),
        })
    }

    /// Distance of the chord centroids h [m].
    pub fn lever_m(&self) -> f64 {
        self.chords[1].centroid_y_m - self.chords[0].centroid_y_m
    }

    /// Normal stress at height y of a chord (0 lower shell, 1 roof) per
    /// unit MX [N/cm^2 per N m] and per unit Q [N/cm^2 per N].
    pub fn sigma_per_load(&self, chord: usize, modulus_n_per_cm2: f64, y_cm: f64) -> [f64; 2] {
        let part = &self.chords[chord];
        let h = self.lever_m();
        let y = y_cm / CM_PER_M - part.centroid_y_m;
        let sign = if chord == 1 { -1.0 } else { 1.0 };
        let sigma = |own_moment: f64, axial: f64| {
            modulus_n_per_cm2
                * (-own_moment * y / self.separate_bending_stiffness_n_m2
                    + sign * axial / part.axial_stiffness_n)
        };
        [
            sigma(
                1.0 - self.axial_per_moment_per_m * h,
                self.axial_per_moment_per_m,
            ),
            sigma(-self.axial_per_shear * h, self.axial_per_shear),
        ]
    }

    /// Shear stiffness [N] against a vertical shear force from the
    /// stiffness of the walls alone: bending of the chords between the
    /// posts and slip of the posts in series with it.
    pub fn shear_stiffness_n(&self, walls_n: f64) -> f64 {
        let h = self.lever_m();
        let share = self.axial_per_moment_per_m;
        let p = self.bay.post_bay_length_m;
        let chords = (share * h * p).powi(2) / (12.0 * self.separate_bending_stiffness_n_m2);
        let posts = if self.bay.post_stiffness_n_per_m2 > 0.0 {
            share * share / self.bay.post_stiffness_n_per_m2
        } else {
            0.0
        };
        1.0 / (1.0 / walls_n + chords + posts)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Relative tolerance of the hand calculations.
    const TOLERANCE: f64 = 1e-9;

    /// Hand section: lower shell EA 100 MN at y = -0.2 m, EI 6 MN m^2; roof
    /// EA 50 MN at y = 0.4 m, EI 0.4 MN m^2. h = 0.6 m, EA* = 100/3 MN,
    /// EI_s = 6.4, EI_f = 6.4 + 100/3 x 0.36 = 18.4 MN m^2, neutral axis of
    /// the full section at y = (100 (-0.2) + 50 x 0.4)/150 = 0.
    fn solve(bay: WindowBay) -> WindowBaySolution {
        let chord = |ea: f64, y: f64, ei: f64| Chord {
            axial_stiffness_n: ea,
            centroid_y_m: y,
            bending_stiffness_n_m2: ei,
        };
        WindowBaySolution::new(bay, chord(100e6, -0.2, 6e6), chord(50e6, 0.4, 0.4e6)).unwrap()
    }

    fn bay(stiffness: f64, closed_ends: [bool; 2]) -> WindowBay {
        WindowBay {
            post_arm_m: 0.0,
            post_bay_length_m: 0.5,
            row_position_m: 0.75,
            row_length_m: 1.5,
            closed_ends,
            post_stiffness_n_per_m2: stiffness,
        }
    }

    fn close(a: f64, b: f64) {
        assert!((a - b).abs() <= TOLERANCE * b.abs().max(1e-12), "{a} {b}");
    }

    #[test]
    fn stiff_posts_give_the_full_section() {
        for ends in [[false, false], [false, true], [true, false], [true, true]] {
            let s = solve(bay(1e15, ends));
            close(s.effective_bending_stiffness_n_m2, 18.4e6);
            // sigma = -E M y / EI_f in both parts (E = 7e6 N/cm^2), y in m
            for (chord, y) in [(0, -0.7), (0, 0.1), (1, 0.3), (1, 0.6)] {
                let [m, q] = s.sigma_per_load(chord, 7e6, y * 100.0);
                close(m, -7e6 * y / 18.4e6);
                assert!(q.abs() < 1e-6, "{q}");
            }
        }
    }

    #[test]
    fn without_posts_the_parts_bend_side_by_side() {
        for ends in [[false, false], [false, true], [true, false]] {
            let s = solve(WindowBay {
                post_arm_m: 0.3,
                ..bay(0.0, ends)
            });
            close(s.effective_bending_stiffness_n_m2, 6.4e6);
            assert_eq!(s.interaction, 0.0);
            // each part about its own centroid with the curvature M / EI_s
            let [m, q] = s.sigma_per_load(0, 7e6, -70.0);
            close(m, 7e6 * 0.5 / 6.4e6);
            assert_eq!(q, 0.0);
            let [m, _] = s.sigma_per_load(1, 7e6, 60.0);
            close(m, -7e6 * 0.2 / 6.4e6);
        }
    }

    #[test]
    fn couple_of_closed_ends_without_posts_is_constant() {
        // one bay over the whole row, station 0.6 m aft of its middle: the
        // roof carries c M(middle), the rest bends the chords
        let s = solve(WindowBay {
            post_arm_m: 0.6,
            post_bay_length_m: 1.5,
            ..bay(0.0, [true, true])
        });
        let c = 100e6 / 3.0 * 0.6 / 18.4e6;
        close(s.axial_per_moment_per_m, c);
        close(s.axial_per_shear, c * 0.6);
        // pure shear Q = 1 with M(middle) = 0: MX = -0.6, no axial force
        close(
            s.axial_per_moment_per_m * -0.6 + s.axial_per_shear + 1.0,
            1.0,
        );
    }

    #[test]
    fn interaction_rises_with_the_posts() {
        let eta: Vec<f64> = [0.0, 1e6, 1e7, 1e8, 1e9]
            .iter()
            .map(|&k| solve(bay(k, [false, true])).interaction)
            .collect();
        assert!(eta.windows(2).all(|w| w[0] < w[1]) && eta[4] < 1.0);
        // by hand for K_s = 1e7: alpha^2 = 1e7 (3e-8 + 0.36/6.4e6) = 0.8625,
        // eta = 1 - cosh(alpha 0.75)/cosh(alpha 1.5)
        let alpha = 0.8625f64.sqrt();
        close(eta[2], 1.0 - (alpha * 0.75).cosh() / (alpha * 1.5).cosh());
    }

    #[test]
    fn shear_stiffness_by_hand() {
        // eta c = 1.08696 1/m; chords: (c h p)^2/(12 EI_s), walls 20 MN
        let s = solve(bay(1e12, [true, true]));
        let c = 100e6 / 3.0 * 0.6 / 18.4e6;
        let expected = 1.0 / 20e6 + (c * 0.6 * 0.5f64).powi(2) / (12.0 * 6.4e6) + c * c / 1e12;
        close(s.shear_stiffness_n(20e6), 1.0 / expected);
    }
}
