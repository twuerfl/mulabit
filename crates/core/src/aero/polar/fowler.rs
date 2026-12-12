//! Fowler flap: splits a single profile contour into the main element and the
//! extended flap, for a multi-element section solver.
//!
//! The split follows the flaps of the NACA and NASA wind tunnel reports:
//!
//! The sides of the clean airfoil are cubic splines through its points, so
//! the flap cut from them has no corners.
//!
//! * **Flap lower side** = the clean lower side behind [`CLEAN_LOWER_FROM`]
//!   flap chords, as on the GA(W)-1 Fowler flap (Wentz and Seetharam, NASA
//!   CR-2443, 1974). The flap leading edge lies at `x_f = 1 - flap_chord`.
//! * **Flap thickness** to [`THICKEST_POINT`] flap chords: the NACA
//!   four-digit thickness law, as the flap noses of NACA Report 664, which
//!   are NACA sections faired into the airfoil contour; at the thickest point
//!   the flap has the share [`FLAP_THICKNESS_SHARE`] of the local airfoil
//!   thickness.
//! * **Flap nose**: half the thickness on each side of a mean line, so the
//!   nose is round. Ahead of [`CLEAN_LOWER_FROM`] the mean line is the
//!   quadratic Taylor polynomial of the half thickness there, raised at the
//!   leading edge by [`NOSE_RAISE`]; it joins the rear flap in value, slope
//!   and curvature.
//! * **Flap upper side** behind the thickest point: a quintic to the clean
//!   upper side at the shroud trailing edge (`lip`), equal in value, slope
//!   and curvature at both ends; behind the lip the flap is the clean
//!   airfoil.
//! * **Main element**: the clean upper side to the lip, the clean lower side
//!   to the cove lip. The shroud under the upper skin is the flap upper side:
//!   the retracted flap fills it without play, as in the GA(W)-1 ordinates.
//! * **Cove**: for the solver the cove is closed by the "effective cove" of
//!   the Lockheed multi-element program (CR-2833, 1977): the real cove is a
//!   region of dead, separated air, whose dividing streamline reattaches on
//!   the shroud. Here it is a quadratic curve from the cove lip at `x_f` on
//!   the clean lower side to the shroud above the thickest point of the flap,
//!   tangent to the shroud there ([`COVE_TANGENT`]); the corner at the cove
//!   lip is rounded ([`COVE_LIP_ROUNDING`]). The real cove, the flap front
//!   offset by [`COVE_CLEARANCE`], is drawn by [`nested`] only.
//!
//! The flap is turned by the deflection and shifted until its foremost point
//! lies `overlap` ahead of the lip and the shortest distance from the lip to
//! the flap contour is `gap`, the flap below the lip (definitions of
//! CR-2443).
//!
//! **Why the effective cove** (RustFoil multi, NLF(1)-0215F, flap 25 %,
//! 20 deg, Re 5e6): a recessed cove did not converge at any angle with 240,
//! 360 and 480 panels per chord; the inviscid pressure in it is c_p = 0.9 to
//! 1.0, and a coupled attached boundary layer cannot run into air at rest.
//! CR-3687 (1983) found the cove shape of little influence on maximum lift as
//! long as the flow reattaches ahead of the slot.

use super::{Contour, PolarError};
use crate::consts::DEG_TO_RAD;

/// Fowler flap in the chord frame of the retracted airfoil (chord 1, nose at 0).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FowlerFlap {
    /// Chord of the flap [chord fraction], measured on the retracted airfoil: the flap leading edge lies at x = 1 - flap_chord.
    pub flap_chord: f64,
    /// Trailing edge of the shroud (upper skin of the main element) [chord fraction], behind the thickest point of the flap.
    pub lip: f64,
    /// Trailing edge down positive [rad].
    pub deflection_rad: f64,
    /// Gap: shortest distance from the shroud trailing edge to the flap contour [chord fraction].
    pub gap: f64,
    /// Overlap: x distance from the flap leading edge to the shroud trailing edge, positive when the flap nose lies ahead of the lip [chord fraction].
    pub overlap: f64,
}

/// Share of the local airfoil thickness taken by the flap at its thickest
/// point [-]. GA(W)-1 30 % flap (CR-2443): about 0.5 of the clean thickness;
/// the rear of a laminar airfoil is thinner, at 0.6 the NLF(1)-0215F flap
/// keeps a round nose of about 10 % thickness.
const FLAP_THICKNESS_SHARE: f64 = 0.6;

/// Thickest point of the flap behind its leading edge [flap chord], that of
/// the NACA four-digit sections.
const THICKEST_POINT: f64 = 0.3;

/// Point behind the flap leading edge from which the flap lower side is the
/// clean lower side [flap chord]. Ahead of it the round nose rises from the
/// lower side.
const CLEAN_LOWER_FROM: f64 = 0.1;

/// Thickness law of the NACA four-digit sections, closed trailing edge:
/// full thickness / thickness ratio = sum of `c_i * xi^p_i` with
/// p = 1/2, 1, 2, 3, 4 (NACA Report 460, twice the half thickness).
const NACA_THICKNESS: [f64; 5] = [2.969, -1.260, -3.516, 2.843, -1.036];

/// Raise of the flap leading edge above the mean line of the Taylor
/// polynomial [share of the thickest flap thickness], fading out to
/// [`CLEAN_LOWER_FROM`] as (1 - s)^3: puts the nose in the stream that
/// comes through the slot. Assumption: for the Legacy example (20 deg,
/// Re 4.5e6) the coupled solution converges at all angles with 0.1, with
/// none or 0.2 it fails at several.
const NOSE_RAISE: f64 = 0.1;

/// Length of the tangent of the effective cove at the shroud [share of the
/// x distance from the cove lip to the thickest point of the flap]. 0.5
/// bends the curve into the cove and the coupled solution fails; 0.3 lets it
/// rise steadily.
const COVE_TANGENT: f64 = 0.3;

/// Clearance between the retracted flap and the cove wall of the drawing
/// [chord fraction]. The GA(W)-1 ordinates have none; 0.003 c makes the two
/// contours distinct in the drawing.
const COVE_CLEARANCE: f64 = 0.003;

/// Stations along the flap chord, cosine spaced and dense at the nose [-].
const FLAP_STATIONS: usize = 60;

/// Points of the effective cove, without its ends [-].
const COVE_POINTS: usize = 15;

/// Length by which the corner of the effective cove at the cove lip is
/// rounded, along each of its two sides [chord fraction]: a slight rounding,
/// 2 % of a 25 % flap, which the coupled boundary layer passes more easily
/// than the sharp corner.
const COVE_LIP_ROUNDING: f64 = 0.005;

/// Points of the rounding at the cove lip, without its ends [-].
const ROUNDING_POINTS: usize = 6;

/// Largest flap chord [chord fraction]: beyond half the chord the split
/// is no flap any more.
const MAX_FLAP_CHORD: f64 = 0.5;

/// Largest deflection [deg]: the slotted flaps of the NACA reports reach
/// their maximum lift below 50 deg.
const MAX_DEFLECTION_DEG: f64 = 50.0;

/// Steps of the bisection for the vertical position of the flap [-]: halves
/// a bracket of 1 chord to below 1e-15.
const BISECTION_STEPS: usize = 60;

/// Main element and extended flap, each a closed contour (trailing edge -> upper side -> nose -> lower side -> trailing edge), in the frame of the retracted airfoil. The cove of the main element is the effective cove.
pub fn elements(contour: &Contour, flap: &FowlerFlap) -> Result<[Contour; 2], PolarError> {
    let split = Split::of(contour, flap)?;
    let main = split.main_element(false)?;
    let extended = place_flap(&split.flap, flap, split.lip)?;
    if crossing(main.points(), &extended) || inside(extended[0], main.points()) {
        return Err(PolarError("flap intersects the main element".into()));
    }
    Ok([main, Contour::new(extended)?])
}

/// Main element with the real cove and the retracted flap in it, for drawing.
pub fn nested(contour: &Contour, flap: &FowlerFlap) -> Result<[Contour; 2], PolarError> {
    let split = Split::of(contour, flap)?;
    Ok([split.main_element(true)?, Contour::new(split.flap.clone())?])
}

fn check_input(flap: &FowlerFlap, x_f: f64) -> Result<(), PolarError> {
    let finite = [
        flap.flap_chord,
        flap.lip,
        flap.deflection_rad,
        flap.gap,
        flap.overlap,
    ]
    .iter()
    .all(|v| v.is_finite());
    if !finite {
        return Err(PolarError("flap value that is no number".into()));
    }
    if flap.flap_chord <= 0.0 || flap.flap_chord >= MAX_FLAP_CHORD {
        return Err(PolarError("flap chord out of (0, 0.5)".into()));
    }
    if flap.lip <= x_f + THICKEST_POINT * flap.flap_chord || flap.lip >= 1.0 {
        return Err(PolarError(
            "lip not between the thickest point of the flap and the trailing edge".into(),
        ));
    }
    if flap.gap < 0.0 {
        return Err(PolarError("negative gap".into()));
    }
    if flap.deflection_rad < 0.0 || flap.deflection_rad > MAX_DEFLECTION_DEG * DEG_TO_RAD {
        return Err(PolarError("flap deflection out of 0 to 50 deg".into()));
    }
    Ok(())
}

/// Upper and lower side of the base contour, each with x rising, and the
/// cubic splines through them.
struct Sides {
    upper: Vec<[f64; 2]>,
    lower: Vec<[f64; 2]>,
    upper_spline: Spline,
    lower_spline: Spline,
}

impl Sides {
    fn of(contour: &Contour) -> Result<Sides, PolarError> {
        let points = contour.points();
        let nose = (0..points.len())
            .min_by(|&a, &b| points[a][0].total_cmp(&points[b][0]))
            .unwrap_or(0);
        let mut upper: Vec<[f64; 2]> = points[..=nose].to_vec();
        upper.reverse();
        let lower: Vec<[f64; 2]> = points[nose..].to_vec();
        let rising = |side: &[[f64; 2]]| side.windows(2).all(|w| w[1][0] >= w[0][0]);
        if upper.len() < 2 || lower.len() < 2 || !rising(&upper) || !rising(&lower) {
            return Err(PolarError(
                "contour not ordered trailing edge, upper side, nose, lower side".into(),
            ));
        }
        let (upper_spline, lower_spline) = (Spline::through(&upper), Spline::through(&lower));
        Ok(Sides {
            upper,
            lower,
            upper_spline,
            lower_spline,
        })
    }

    fn y_upper(&self, x: f64) -> f64 {
        self.upper_spline.value(x)
    }

    fn y_lower(&self, x: f64) -> f64 {
        self.lower_spline.value(x)
    }
}

/// Natural cubic spline y(x) through points with x rising; points with the
/// x of their predecessor are left out.
struct Spline {
    x: Vec<f64>,
    y: Vec<f64>,
    /// Second derivatives at the points.
    curvature: Vec<f64>,
}

impl Spline {
    fn through(points: &[[f64; 2]]) -> Spline {
        let mut x: Vec<f64> = Vec::with_capacity(points.len());
        let mut y: Vec<f64> = Vec::with_capacity(points.len());
        for p in points {
            if x.last().is_none_or(|&last| p[0] > last) {
                x.push(p[0]);
                y.push(p[1]);
            }
        }
        let n = x.len();
        let mut curvature = vec![0.0; n];
        if n > 2 {
            // Tridiagonal system for the inner second derivatives (Thomas).
            let mut diagonal = vec![0.0; n];
            let mut right = vec![0.0; n];
            for i in 1..n - 1 {
                let (h0, h1) = (x[i] - x[i - 1], x[i + 1] - x[i]);
                diagonal[i] = 2.0 * (h0 + h1);
                right[i] = 6.0 * ((y[i + 1] - y[i]) / h1 - (y[i] - y[i - 1]) / h0);
                if i > 1 {
                    let factor = h0 / diagonal[i - 1];
                    diagonal[i] -= factor * h0;
                    right[i] -= factor * right[i - 1];
                }
            }
            for i in (1..n - 1).rev() {
                let h1 = x[i + 1] - x[i];
                curvature[i] = (right[i] - h1 * curvature[i + 1]) / diagonal[i];
            }
        }
        Spline { x, y, curvature }
    }

    /// Value at x; straight beyond the ends.
    fn value(&self, x: f64) -> f64 {
        self.derivatives(x)[0]
    }

    /// Value, slope and second derivative at x; straight beyond the ends.
    fn derivatives(&self, x: f64) -> [f64; 3] {
        let n = self.x.len();
        if n < 2 {
            return [self.y.first().copied().unwrap_or(0.0), 0.0, 0.0];
        }
        let i = self.x.partition_point(|&v| v < x).clamp(1, n - 1);
        let (x0, x1, y0, y1) = (self.x[i - 1], self.x[i], self.y[i - 1], self.y[i]);
        let (c0, c1) = (self.curvature[i - 1], self.curvature[i]);
        let h = x1 - x0;
        if x <= self.x[0] {
            let m = (y1 - y0) / h - h * (2.0 * c0 + c1) / 6.0;
            return [y0 + m * (x - x0), m, 0.0];
        }
        if x >= self.x[n - 1] {
            let m = (y1 - y0) / h + h * (c0 + 2.0 * c1) / 6.0;
            return [y1 + m * (x - x1), m, 0.0];
        }
        let (a, b) = ((x1 - x) / h, (x - x0) / h);
        [
            a * y0 + b * y1 + ((a * a * a - a) * c0 + (b * b * b - b) * c1) * h * h / 6.0,
            (y1 - y0) / h + h * ((1.0 - 3.0 * a * a) * c0 + (3.0 * b * b - 1.0) * c1) / 6.0,
            a * c0 + b * c1,
        ]
    }
}

/// NACA four-digit thickness law, its first and second derivative at xi
/// in (0, 1] [-].
fn naca_thickness(xi: f64) -> [f64; 3] {
    let c = NACA_THICKNESS;
    let root = xi.sqrt();
    [
        c[0] * root + xi * (c[1] + xi * (c[2] + xi * (c[3] + xi * c[4]))),
        0.5 * c[0] / root + c[1] + xi * (2.0 * c[2] + xi * (3.0 * c[3] + xi * 4.0 * c[4])),
        -0.25 * c[0] / (root * xi) + 2.0 * c[2] + xi * (6.0 * c[3] + xi * 12.0 * c[4]),
    ]
}

/// Quintic Hermite curve over x in [x0, x1] from value, slope and second
/// derivative `a` at x0 to `b` at x1, at x.
fn quintic(x0: f64, a: [f64; 3], x1: f64, b: [f64; 3], x: f64) -> f64 {
    let h = x1 - x0;
    let s = (x - x0) / h;
    let (s3, s4, s5) = (s * s * s, s * s * s * s, s * s * s * s * s);
    let h0 = 1.0 - 10.0 * s3 + 15.0 * s4 - 6.0 * s5;
    let h1 = s - 6.0 * s3 + 8.0 * s4 - 3.0 * s5;
    let h2 = 0.5 * (s * s - 3.0 * s3 + 3.0 * s4 - s5);
    let h3 = 10.0 * s3 - 15.0 * s4 + 6.0 * s5;
    let h4 = -4.0 * s3 + 7.0 * s4 - 3.0 * s5;
    let h5 = 0.5 * (s3 - 2.0 * s4 + s5);
    h0 * a[0] + h1 * h * a[1] + h2 * h * h * a[2] + h3 * b[0] + h4 * h * b[1] + h5 * h * h * b[2]
}

/// The split of the clean contour: sides, flap sides and the retracted flap.
struct Split {
    sides: Sides,
    x_f: f64,
    /// Thickest point of the flap [chord fraction].
    x_s: f64,
    lip: [f64; 2],
    /// Flap upper side, leading edge to trailing edge, x rising; ahead of the
    /// lip it is the shroud.
    upper: Vec<[f64; 2]>,
    /// Retracted flap, trailing edge -> upper side -> nose -> lower side.
    flap: Vec<[f64; 2]>,
}

impl Split {
    fn of(contour: &Contour, flap: &FowlerFlap) -> Result<Split, PolarError> {
        let x_f = 1.0 - flap.flap_chord;
        check_input(flap, x_f)?;
        let sides = Sides::of(contour)?;
        let behind = |x: f64| x > x_f;
        if !sides.upper.iter().any(|p| behind(p[0])) || !sides.lower.iter().any(|p| behind(p[0])) {
            return Err(PolarError("contour without points behind the flap".into()));
        }
        let chord = flap.flap_chord;
        let lip = [flap.lip, sides.y_upper(flap.lip)];

        // Flap thickness after the NACA law, scaled to the share of the
        // airfoil thickness at the thickest point (x derivatives).
        let x_s = x_f + THICKEST_POINT * chord;
        let t_s = FLAP_THICKNESS_SHARE * (sides.y_upper(x_s) - sides.y_lower(x_s));
        let ratio = t_s / naca_thickness(THICKEST_POINT)[0];
        let naca = |x: f64| {
            let t = naca_thickness((x - x_f) / chord);
            [
                ratio * t[0],
                ratio * t[1] / chord,
                ratio * t[2] / (chord * chord),
            ]
        };
        // Upper side between the thickest point and the lip: quintic, equal
        // in value, slope and curvature to the NACA flap at the thickest
        // point and to the clean upper side at the lip.
        let (lower_s, nose_s) = (sides.lower_spline.derivatives(x_s), naca(x_s));
        let start = [0, 1, 2].map(|k| lower_s[k] + nose_s[k]);
        let end = sides.upper_spline.derivatives(flap.lip);
        // Ahead of x_b the mean line is the quadratic Taylor polynomial of
        // the half NACA thickness at x_b, at or above the half thickness (the
        // law is concave), so the lower side stays at or above the clean
        // one, and equal to it in value, slope and curvature at x_b; plus
        // the nose raise, which fades out with its first two derivatives.
        let x_b = x_f + CLEAN_LOWER_FROM * chord;
        let half_b = naca(x_b).map(|v| 0.5 * v);
        let sides_at = |x: f64| -> [f64; 2] {
            let y_l = sides.y_lower(x);
            if x < x_b {
                let d = x - x_b;
                let fade = (1.0 - (x - x_f) / (x_b - x_f)).powi(3);
                let mean = y_l
                    + half_b[0]
                    + half_b[1] * d
                    + 0.5 * half_b[2] * d * d
                    + NOSE_RAISE * t_s * fade;
                let half = 0.5 * naca(x)[0];
                [mean + half, mean - half]
            } else if x <= x_s {
                [y_l + naca(x)[0], y_l]
            } else if x < flap.lip {
                [quintic(x_s, start, flap.lip, end, x), y_l]
            } else {
                [sides.y_upper(x), y_l]
            }
        };

        let mut upper = Vec::with_capacity(FLAP_STATIONS + 1);
        let mut lower = Vec::with_capacity(FLAP_STATIONS + 1);
        for i in 0..FLAP_STATIONS {
            let angle = 0.5 * std::f64::consts::PI * i as f64 / FLAP_STATIONS as f64;
            let x = x_f + chord * (1.0 - angle.cos());
            let [u, l] = if i == 0 {
                // Leading edge, on the mean line.
                let d = x_f - x_b;
                let y = sides.y_lower(x_f)
                    + half_b[0]
                    + half_b[1] * d
                    + 0.5 * half_b[2] * d * d
                    + NOSE_RAISE * t_s;
                [y, y]
            } else {
                sides_at(x)
            };
            upper.push([x, u]);
            lower.push([x, l]);
        }
        let trailing_edge = [1.0, sides.y_upper(1.0)];
        upper.push(trailing_edge);
        lower.push(trailing_edge);

        let fits = (1..FLAP_STATIONS).all(|i| {
            let (u, l) = (upper[i], lower[i]);
            u[1] > l[1]
                && u[1] <= sides.y_upper(u[0]) + 1e-12
                && l[1] >= sides.y_lower(l[0]) - 1e-12
        });
        let rising = upper.windows(2).all(|w| w[1][0] > w[0][0]);
        if !fits || !rising {
            return Err(PolarError("flap leaves the airfoil".into()));
        }

        let mut points: Vec<[f64; 2]> = upper.iter().rev().copied().collect();
        points.extend(lower.iter().skip(1));
        Ok(Split {
            sides,
            x_f,
            x_s,
            lip,
            upper,
            flap: points,
        })
    }

    /// Main element: clean upper side to the lip, clean lower side to the
    /// cove lip, then the effective cove or, for `real`, the cove wall round
    /// the retracted flap, then the shroud to the lip.
    fn main_element(&self, real: bool) -> Result<Contour, PolarError> {
        let sides = &self.sides;
        // Upper side over the flap on the spline, at the flap stations, so
        // the upper skin and the shroud under it are the same curve.
        let mut points = vec![self.lip];
        points.extend(
            self.upper
                .iter()
                .rev()
                .filter(|p| p[0] < self.lip[0] && p[0] > self.x_f)
                .map(|p| [p[0], sides.y_upper(p[0])]),
        );
        points.extend(sides.upper.iter().rev().filter(|p| p[0] <= self.x_f));
        if real {
            points.extend(self.cove_wall(&sides.lower)?);
        } else {
            let cove_lip = [self.x_f, sides.y_lower(self.x_f)];
            // Quadratic curve to the shroud station nearest the thickest
            // point of the flap, tangent to the shroud there.
            let k = (1..self.upper.len() - 1)
                .min_by(|&a, &b| {
                    (self.upper[a][0] - self.x_s)
                        .abs()
                        .total_cmp(&(self.upper[b][0] - self.x_s).abs())
                })
                .ok_or_else(|| PolarError("no shroud behind the cove lip".into()))?;
            let touch = self.upper[k];
            let (before, after) = (self.upper[k - 1], self.upper[k + 1]);
            let slope = (after[1] - before[1]) / (after[0] - before[0]);
            let reach = COVE_TANGENT * (touch[0] - cove_lip[0]);
            let control = [touch[0] - reach, touch[1] - reach * slope];
            let cove = |t: f64| {
                let (a, b, c) = ((1.0 - t) * (1.0 - t), 2.0 * (1.0 - t) * t, t * t);
                [0, 1].map(|j| a * cove_lip[j] + b * control[j] + c * touch[j])
            };
            // Rounded corner: from the lower side ahead of the cove lip to
            // the cove curve behind it, with the cove lip as the control
            // point, tangent to both.
            let start_x = self.x_f - COVE_LIP_ROUNDING;
            let start = [start_x, sides.y_lower(start_x)];
            let to_control =
                ((control[0] - cove_lip[0]).powi(2) + (control[1] - cove_lip[1]).powi(2)).sqrt();
            let t_end = (0.5 * COVE_LIP_ROUNDING / to_control).min(0.5);
            let end = cove(t_end);
            points.extend(sides.lower.iter().skip(1).filter(|p| p[0] < start_x));
            points.push(start);
            for i in 1..=ROUNDING_POINTS {
                let t = i as f64 / (ROUNDING_POINTS + 1) as f64;
                let (a, b, c) = ((1.0 - t) * (1.0 - t), 2.0 * (1.0 - t) * t, t * t);
                points.push([0, 1].map(|j| a * start[j] + b * cove_lip[j] + c * end[j]));
            }
            for i in 0..=COVE_POINTS {
                let t = t_end + (1.0 - t_end) * i as f64 / (COVE_POINTS + 1) as f64;
                points.push(cove(t));
            }
            points.extend(self.upper[k..].iter().filter(|p| p[0] < self.lip[0]));
        }
        points.push(self.lip);
        Contour::new(points)
    }

    /// Clean lower side to the cove lip and the cove wall: the flap front
    /// offset outwards by the clearance, tapering to zero at the lip.
    fn cove_wall(&self, lower: &[[f64; 2]]) -> Result<Vec<[f64; 2]>, PolarError> {
        // Flap from its trailing edge along the lower side, round the nose,
        // along the upper side: clockwise, so the outward normal is the
        // tangent turned left.
        let ring: Vec<[f64; 2]> = self.flap.iter().rev().copied().collect();
        let nose = (0..ring.len())
            .min_by(|&a, &b| ring[a][0].total_cmp(&ring[b][0]))
            .unwrap_or(0);
        let taper = self.lip[0] - self.x_s;
        let offset: Vec<[f64; 2]> = (0..ring.len())
            .map(|i| {
                let (a, b) = (ring[i.saturating_sub(1)], ring[(i + 1).min(ring.len() - 1)]);
                let (tx, ty) = (b[0] - a[0], b[1] - a[1]);
                let length = (tx * tx + ty * ty).sqrt();
                let p = ring[i];
                let clearance = if i > nose {
                    COVE_CLEARANCE * ((self.lip[0] - p[0]) / taper).clamp(0.0, 1.0)
                } else {
                    COVE_CLEARANCE
                };
                [
                    p[0] - clearance * ty / length,
                    p[1] + clearance * tx / length,
                ]
            })
            .collect();
        // Cove lip where the offset lower side of the flap rises above the
        // clean lower side.
        let first = (1..=nose)
            .find(|&i| offset[i][1] > self.sides.y_lower(offset[i][0]))
            .ok_or_else(|| PolarError("cove wall misses the lower side".into()))?;
        let (a, b) = (offset[first - 1], offset[first]);
        let (da, db) = (
            a[1] - self.sides.y_lower(a[0]),
            b[1] - self.sides.y_lower(b[0]),
        );
        let x = a[0] + da / (da - db) * (b[0] - a[0]);
        let cove_lip = [x, self.sides.y_lower(x)];

        let mut points: Vec<[f64; 2]> = lower
            .iter()
            .skip(1)
            .filter(|p| p[0] < cove_lip[0])
            .copied()
            .collect();
        points.push(cove_lip);
        points.extend(offset[first..=nose].iter());
        points.extend(
            offset[nose + 1..]
                .iter()
                .filter(|p| p[0] < self.lip[0])
                .map(|p| [p[0], p[1].min(self.sides.y_upper(p[0]))]),
        );
        Ok(points)
    }
}

/// Turns the flap about its foremost point and shifts it to overlap and gap.
fn place_flap(
    retracted: &[[f64; 2]],
    flap: &FowlerFlap,
    lip: [f64; 2],
) -> Result<Vec<[f64; 2]>, PolarError> {
    let leading_edge = retracted
        .iter()
        .copied()
        .min_by(|a, b| a[0].total_cmp(&b[0]))
        .unwrap_or([0.0, 0.0]);
    let (sin, cos) = flap.deflection_rad.sin_cos();
    let mut turned: Vec<[f64; 2]> = retracted
        .iter()
        .map(|p| {
            let (dx, dy) = (p[0] - leading_edge[0], p[1] - leading_edge[1]);
            [dx * cos + dy * sin, -dx * sin + dy * cos]
        })
        .collect();
    let (front, front_y) = turned
        .iter()
        .map(|p| (p[0], p[1]))
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .unwrap_or((0.0, 0.0));
    let shift_x = lip[0] - flap.overlap - front;
    for p in turned.iter_mut() {
        p[0] += shift_x;
    }

    // Highest shift at which the flap still lies below the lip: the lip on
    // the upper contour of the flap, or, with the lip ahead of the flap, the
    // foremost point at the height of the lip.
    let crossings: Vec<f64> = turned
        .windows(2)
        .filter(|w| (w[0][0] - lip[0]) * (w[1][0] - lip[0]) <= 0.0 && w[0][0] != w[1][0])
        .map(|w| w[0][1] + (lip[0] - w[0][0]) / (w[1][0] - w[0][0]) * (w[1][1] - w[0][1]))
        .collect();
    let highest = match crossings.iter().copied().reduce(f64::max) {
        Some(y) => lip[1] - y,
        None => lip[1] - front_y,
    };
    let distance = |shift_y: f64| -> f64 {
        let shifted: Vec<[f64; 2]> = turned.iter().map(|p| [p[0], p[1] + shift_y]).collect();
        let d = distance_to(lip, &shifted);
        if inside(lip, &shifted) {
            -d
        } else {
            d
        }
    };
    let (mut high, mut low) = (highest, highest - 1.0);
    if distance(high) > flap.gap {
        return Err(PolarError("gap too small for the overlap".into()));
    }
    if distance(low) < flap.gap {
        return Err(PolarError("gap too large".into()));
    }
    for _ in 0..BISECTION_STEPS {
        let middle = 0.5 * (high + low);
        if distance(middle) > flap.gap {
            low = middle;
        } else {
            high = middle;
        }
    }
    let shift_y = 0.5 * (high + low);
    Ok(turned.into_iter().map(|p| [p[0], p[1] + shift_y]).collect())
}

/// Shortest distance from a point to a closed polygon.
fn distance_to(point: [f64; 2], polygon: &[[f64; 2]]) -> f64 {
    edges(polygon)
        .map(|(a, b)| {
            let (ex, ey) = (b[0] - a[0], b[1] - a[1]);
            let length2 = ex * ex + ey * ey;
            let t = if length2 > 0.0 {
                (((point[0] - a[0]) * ex + (point[1] - a[1]) * ey) / length2).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let (dx, dy) = (a[0] + t * ex - point[0], a[1] + t * ey - point[1]);
            (dx * dx + dy * dy).sqrt()
        })
        .fold(f64::INFINITY, f64::min)
}

/// Edges of a polygon, closed from the last point to the first.
fn edges(polygon: &[[f64; 2]]) -> impl Iterator<Item = ([f64; 2], [f64; 2])> + '_ {
    let n = polygon.len();
    (0..n).map(move |i| (polygon[i], polygon[(i + 1) % n]))
}

/// Whether a point lies inside a closed polygon (even-odd rule).
fn inside(point: [f64; 2], polygon: &[[f64; 2]]) -> bool {
    edges(polygon)
        .filter(|(a, b)| (a[1] > point[1]) != (b[1] > point[1]))
        .filter(|(a, b)| point[0] < a[0] + (point[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]))
        .count()
        % 2
        == 1
}

/// Whether an edge of one closed polygon crosses an edge of the other.
fn crossing(first: &[[f64; 2]], second: &[[f64; 2]]) -> bool {
    edges(first).any(|(a, b)| edges(second).any(|(c, d)| segments_meet(a, b, c, d)))
}

/// Whether the segments a-b and c-d have a point in common.
fn segments_meet(a: [f64; 2], b: [f64; 2], c: [f64; 2], d: [f64; 2]) -> bool {
    let side = |a: [f64; 2], b: [f64; 2], p: [f64; 2]| {
        (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])
    };
    // p on the line a-b lies on the segment when inside its bounding box.
    let on = |a: [f64; 2], b: [f64; 2], p: [f64; 2]| {
        p[0] >= a[0].min(b[0])
            && p[0] <= a[0].max(b[0])
            && p[1] >= a[1].min(b[1])
            && p[1] <= a[1].max(b[1])
    };
    let (s1, s2) = (side(a, b, c), side(a, b, d));
    let (s3, s4) = (side(c, d, a), side(c, d, b));
    if s1 * s2 < 0.0 && s3 * s4 < 0.0 {
        return true;
    }
    (s1 == 0.0 && on(a, b, c))
        || (s2 == 0.0 && on(a, b, d))
        || (s3 == 0.0 && on(c, d, a))
        || (s4 == 0.0 && on(c, d, b))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// NLF(1)-0215F of the Legacy example.
    fn base() -> Contour {
        let text = include_str!("../../../../../examples/legacy/LEGACY_PROJECT.json");
        let project: serde_json::Value = serde_json::from_str(text).expect("project");
        let points = project["airfoils"][0]["points"]
            .as_array()
            .expect("points")
            .iter()
            .map(|p| [p["x"].as_f64().expect("x"), p["y"].as_f64().expect("y")])
            .collect();
        Contour::new(points).expect("contour")
    }

    /// Flap of the Legacy example: 25 % chord, lip at 90 %, gap 2.5 % and
    /// overlap 2 %.
    fn legacy(deflection_deg: f64) -> FowlerFlap {
        FowlerFlap {
            flap_chord: 0.25,
            lip: 0.90,
            deflection_rad: deflection_deg * DEG_TO_RAD,
            gap: 0.025,
            overlap: 0.02,
        }
    }

    fn check(flap: &FowlerFlap) {
        let [main, extended] = elements(&base(), flap).expect("elements");
        for element in [&main, &extended] {
            let p = element.points();
            // Closed loop in the order trailing edge, upper side, nose, lower side:
            // counter-clockwise, so a positive area.
            let area: f64 = edges(p)
                .map(|(a, b)| a[0] * b[1] - b[0] * a[1])
                .sum::<f64>()
                * 0.5;
            assert!(area > 0.0, "orientation, area {area}");
            for (i, (a, b)) in edges(p).enumerate() {
                for (j, (c, d)) in edges(p).enumerate() {
                    let near = i == j || [a, b].iter().any(|q| *q == c || *q == d);
                    assert!(
                        near || !crossing(&[a, b], &[c, d]),
                        "contour crosses itself: {i} {a:?} {b:?}, {j} {c:?} {d:?}"
                    );
                }
            }
        }
        // Both elements end at a sharp trailing edge.
        let (m, f) = (main.points(), extended.points());
        assert_eq!(m[0], m[m.len() - 1]);
        assert_eq!(f[0], f[f.len() - 1]);

        assert!(!crossing(m, f) && !inside(f[0], m) && !inside(m[0], f));
        let lip = m[m.len() - 1];
        assert!((distance_to(lip, f) - flap.gap).abs() < 1e-9, "gap");
        let front = f.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
        assert!((lip[0] - front - flap.overlap).abs() < 1e-12, "overlap");
        // Flap below the lip, trailing edge down by the deflection.
        let le = f
            .iter()
            .copied()
            .min_by(|a, b| a[0].total_cmp(&b[0]))
            .expect("le");
        assert!(le[1] < lip[1]);
        let chord_angle = ((le[1] - f[0][1]) / (f[0][0] - le[0])).atan();
        assert!(
            chord_angle > flap.deflection_rad - 0.1,
            "deflection {chord_angle}"
        );
    }

    #[test]
    fn fowler_legacy_flap_at_several_deflections() {
        for deflection in [0.0, 10.0, 20.0, 30.0, 40.0] {
            check(&legacy(deflection));
        }
    }

    #[test]
    fn fowler_retracted_and_negative_overlap() {
        check(&FowlerFlap {
            overlap: -0.01,
            gap: 0.02,
            ..legacy(0.0)
        });
        check(&FowlerFlap {
            overlap: 0.02,
            gap: 0.005,
            ..legacy(20.0)
        });
    }

    #[test]
    fn fowler_wrong_inputs() {
        let contour = base();
        let wrong = [
            FowlerFlap {
                flap_chord: 0.0,
                ..legacy(20.0)
            },
            FowlerFlap {
                flap_chord: 0.6,
                ..legacy(20.0)
            },
            FowlerFlap {
                lip: 0.70,
                ..legacy(20.0)
            },
            FowlerFlap {
                lip: 1.0,
                ..legacy(20.0)
            },
            // Lip ahead of the thickest point of the flap (0.825).
            FowlerFlap {
                lip: 0.80,
                ..legacy(20.0)
            },
            FowlerFlap {
                gap: -0.01,
                ..legacy(20.0)
            },
            FowlerFlap {
                deflection_rad: -0.1,
                ..legacy(20.0)
            },
            FowlerFlap {
                deflection_rad: 1.2,
                ..legacy(20.0)
            },
            FowlerFlap {
                gap: f64::NAN,
                ..legacy(20.0)
            },
            // Lip 5 % ahead of the flap: no gap of 1 % possible below it.
            FowlerFlap {
                overlap: -0.05,
                gap: 0.01,
                ..legacy(20.0)
            },
        ];
        for flap in wrong {
            assert!(elements(&contour, &flap).is_err(), "{flap:?}");
        }
        let front: Vec<[f64; 2]> = contour
            .points()
            .iter()
            .map(|p| [0.5 * p[0], p[1]])
            .collect();
        let front = Contour::new(front).expect("contour");
        assert!(elements(&front, &legacy(20.0)).is_err());
    }

    #[test]
    fn fowler_nested_flap_fits_the_cove() {
        let contour = base();
        let [main, flap] = nested(&contour, &legacy(20.0)).expect("nested");
        let (m, f) = (main.points(), flap.points());
        // Both touch at the lip by construction; elsewhere no edges meet.
        let away = |a: &[f64; 2], b: &[f64; 2]| a[0].max(b[0]) < m[0][0] - 1e-3;
        for (a, b) in edges(m).filter(|(a, b)| away(a, b)) {
            for (c, d) in edges(f).filter(|(c, d)| away(c, d)) {
                assert!(
                    !segments_meet(a, b, c, d),
                    "cove {a:?} {b:?} flap {c:?} {d:?}"
                );
            }
        }
        let sides = Sides::of(&contour).expect("sides");
        for p in f.iter().filter(|p| p[0] > 0.76 && p[0] < 0.999) {
            assert!(p[1] <= sides.y_upper(p[0]) + 1e-12 && p[1] >= sides.y_lower(p[0]) - 1e-12);
        }
        // Flap lower side is the clean lower side; the flap nose at x_f.
        let front = f.iter().map(|p| p[0]).fold(f64::INFINITY, f64::min);
        assert!((front - 0.75).abs() < 1e-6, "flap leading edge {front}");
        // The effective cove main element ends at the same lip.
        let [computed, _] = elements(&contour, &legacy(20.0)).expect("elements");
        assert_eq!(computed.points()[0], m[0]);
    }

    /// Writes the elements for the multi-element solver (contours separated
    /// by `999 999`).
    #[test]
    #[ignore]
    fn fowler_dump_legacy() {
        let directory = std::env::var("FOWLER_DUMP").unwrap_or_else(|_| ".".into());
        let read = |name: &str, default: f64| -> f64 {
            std::env::var(name)
                .ok()
                .and_then(|v| v.parse().ok())
                .unwrap_or(default)
        };
        let (gap, overlap) = (read("FOWLER_GAP", 0.025), read("FOWLER_OVERLAP", 0.02));
        let write = |name: &str, elements: &[Contour]| {
            let mut text = format!("Legacy Fowler {name}\n");
            for (i, element) in elements.iter().enumerate() {
                if i > 0 {
                    text.push_str("999 999\n");
                }
                for p in element.points() {
                    text.push_str(&format!("{:.7} {:.7}\n", p[0], p[1]));
                }
            }
            std::fs::write(format!("{directory}/fowler_{name}.dat"), text).expect("write");
        };
        write("nested", &nested(&base(), &legacy(0.0)).expect("nested"));
        for deflection in [0.0, 10.0, 20.0, 30.0, 40.0] {
            let flap = FowlerFlap {
                gap,
                overlap,
                ..legacy(deflection)
            };
            let [main, flap] = match elements(&base(), &flap) {
                Ok(e) => e,
                Err(e) => {
                    println!("{deflection}: {e}");
                    continue;
                }
            };
            write(&deflection.to_string(), &[main, flap]);
        }
    }
}
