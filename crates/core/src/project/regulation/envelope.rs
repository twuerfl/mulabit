//! V-n diagram of the regulation (CS 23.333): manoeuvring envelope, gust
//! lines, flap envelope and the combined envelope of one mass case, as
//! data for the views, plus the check of load cases against it (points
//! outside, envelope corners without a load case).
//!
//! Speeds are equivalent air speeds [km/h EAS], load factors n [-]. The
//! envelope uses the numbers of the generator ([`Aircraft`]) and the
//! formulas of [`cs23`]; the views only draw it.
//!
//! Stall speeds: from the lift-coefficient limits of the project
//! (`aerodynamics.cl_max_clean`, `cl_max_flaps`, `cl_min`),
//! V = sqrt(2 m g / (rho0 S CL)) per mass case ([`cs23::stall_speed_kmh`]).
//! Without them the 1-g stall speed follows from the entered VA as
//! VS = VA / sqrt(n_max) (CS 23.335(c)(1): VA >= VS sqrt(n), equal for the
//! minimum VA), the negative stall speed from
//! [`NEGATIVE_STALL_SPEED_RATIO`] and the flap envelope uses the clean
//! stall curve; [`StallBasis::AssumedFromVa`] marks these values.

use super::cs23::{
    self, Aircraft, GUST_VC_M_PER_S, GUST_VD_M_PER_S, LEVEL_FLIGHT_LOAD_FACTOR,
    LOAD_FACTOR_AT_VD_NEGATIVE_BRANCH,
};
use super::LOAD_FACTOR_DECIMALS;
use crate::consts::M_PER_FT;
use crate::project::loads::ResolvedLoads;
use crate::project::model::Project;

/// CS 23.333(c)(1)(i) / 14 CFR 23.333(c)(1)(i): derived gust velocity at
/// VB, 66 ft/s [m/s] (commuter category; drawn only when the project gives
/// a speed "VB").
pub const GUST_VB_M_PER_S: f64 = 66.0 * M_PER_FT;

/// Ratio of the negative to the positive 1-g stall speed [-] when the
/// project gives no `aerodynamics.cl_min`: the same magnitude of CN is
/// assumed (VS_neg = VS). A real profile has a smaller |CN_min|, i.e. a larger ratio: the
/// negative stall curve and the corner G move to higher speeds.
pub const NEGATIVE_STALL_SPEED_RATIO: f64 = 1.0;

/// Samples of a stall curve and of the combined envelope over the speed
/// range [-] (drawing resolution only; the checks use the analytic
/// boundary functions).
pub const ENVELOPE_SPEED_SAMPLES: usize = 240;

/// Load-factor tolerance of the envelope checks [-]: the resolution of the
/// generated load factors on the LAST cards (0.01).
pub fn load_factor_tolerance() -> f64 {
    10f64.powi(-(LOAD_FACTOR_DECIMALS as i32))
}

/// Speed tolerance of the envelope checks [km/h]: half the 0.1 km/h
/// resolution of the entered speeds, so a case at an entered speed matches
/// the corner at that speed.
pub const SPEED_TOLERANCE_KMH: f64 = 0.05;

/// A gust line pair (23.333(c)): from (0, 1) to (V, 1 +- Delta n).
#[derive(Clone, Debug, PartialEq)]
pub struct GustLine {
    /// Speed name ("VB", "VC", "VD").
    pub speed_name: String,
    pub speed_kmh: f64,
    /// Derived gust velocity U_de [m/s].
    pub gust_m_per_s: f64,
    /// Load-factor increment Delta n (23.341).
    pub increment: f64,
}

/// A corner of the envelope that needs a load case.
#[derive(Clone, Debug, PartialEq)]
pub struct EnvelopeCorner {
    /// Label: "A", "D", "E", "F", "G" (manoeuvre, 23.333(d)), "VF" (flaps,
    /// 23.345), "VC+", "VC-", ... (gust).
    pub label: String,
    pub speed_kmh: f64,
    pub load_factor: f64,
}

/// Where a stall speed of the envelope comes from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StallBasis {
    /// Derived from the entered lift coefficient (CL_max, CL_min).
    LiftCoefficient,
    /// Assumed: VS = VA / sqrt(n_max); VS_neg = VS
    /// ([`NEGATIVE_STALL_SPEED_RATIO`]); VSF = VS.
    AssumedFromVa,
}

/// V-n envelope of one mass case.
#[derive(Clone, Debug, PartialEq)]
pub struct VnEnvelope {
    /// Name of the mass case.
    pub mass_case: String,
    pub mass_kg: f64,
    /// 1-g stall speed VS, flaps retracted [km/h].
    pub stall_speed_kmh: f64,
    /// Source of VS.
    pub stall_basis: StallBasis,
    /// Negative 1-g stall speed [km/h].
    pub negative_stall_speed_kmh: f64,
    /// Source of VS_neg.
    pub negative_stall_basis: StallBasis,
    /// 1-g stall speed with flaps fully extended VSF [km/h] (stall curve of
    /// the flap envelope).
    pub stall_speed_flaps_kmh: f64,
    /// Source of VSF.
    pub flaps_stall_basis: StallBasis,
    pub va_kmh: f64,
    pub vc_kmh: f64,
    pub vd_kmh: f64,
    /// Speed where the negative stall curve reaches n_min [km/h].
    pub vg_kmh: f64,
    pub vf_kmh: Option<f64>,
    pub n_positive: f64,
    pub n_negative: f64,
    pub n_flaps: Option<f64>,
    /// Gust lines (VB if given, VC, VD), each for + and - Delta n.
    pub gusts: Vec<GustLine>,
    /// Manoeuvring envelope, closed polygon (V [km/h], n): positive stall
    /// curve to A, n_max to D, down to E (VD, 0), linear to F (VC, n_min),
    /// n_min to G, negative stall curve back to the origin.
    pub maneuver: Vec<[f64; 2]>,
    /// Flap envelope (V, n): clean stall curve up to n_flaps, n_flaps to
    /// VF, down to n = 0; empty without flaps.
    pub flaps: Vec<[f64; 2]>,
    /// Combined envelope (manoeuvre and gusts, both limited by the stall
    /// curves), closed polygon (V, n).
    pub combined: Vec<[f64; 2]>,
    /// Corners on the boundary of the combined (or flap) envelope.
    pub corners: Vec<EnvelopeCorner>,
}

/// Linear interpolation in a polyline with increasing x (clamped).
fn interpolate(points: &[[f64; 2]], x: f64) -> f64 {
    match points {
        [] => 0.0,
        [only] => only[1],
        _ => {
            let k = points
                .windows(2)
                .position(|w| x <= w[1][0])
                .unwrap_or(points.len() - 2);
            let ([x0, y0], [x1, y1]) = (points[k], points[k + 1]);
            if x1 == x0 {
                y1
            } else {
                y0 + (y1 - y0) * ((x - x0) / (x1 - x0)).clamp(0.0, 1.0)
            }
        }
    }
}

impl VnEnvelope {
    /// The envelope of mass case `mass` of the generator aircraft (the
    /// aerodynamic coefficients must be filled: gusts need the wing lift
    /// slope); `vb_kmh`: speed VB for the 66 ft/s gust lines (optional).
    pub fn new(ac: &Aircraft, mass: usize, vb_kmh: Option<f64>) -> VnEnvelope {
        let point = &ac.masses[mass];
        let n_positive = ac.n_positive;
        let n_negative = ac.n_negative;
        let limits = ac.lift_limits;
        let stall = |cl: Option<f64>| {
            cl.map(|cl| cs23::stall_speed_kmh(point.mass_kg, ac.rho0, ac.wing_area_m2, cl))
        };
        let (stall_speed_kmh, stall_basis) = match stall(limits.cl_max_clean) {
            Some(v) => (v, StallBasis::LiftCoefficient),
            None => (point.va_kmh / n_positive.sqrt(), StallBasis::AssumedFromVa),
        };
        let (negative_stall_speed_kmh, negative_stall_basis) = match stall(limits.cl_min) {
            Some(v) => (v, StallBasis::LiftCoefficient),
            None => (
                NEGATIVE_STALL_SPEED_RATIO * stall_speed_kmh,
                StallBasis::AssumedFromVa,
            ),
        };
        let (stall_speed_flaps_kmh, flaps_stall_basis) = match stall(limits.cl_max_flaps) {
            Some(v) => (v, StallBasis::LiftCoefficient),
            None => (stall_speed_kmh, stall_basis),
        };
        let vg_kmh = (negative_stall_speed_kmh * (-n_negative).sqrt()).min(ac.vc_kmh);
        let gust = |name: &str, speed_kmh: f64, gust_m_per_s: f64| GustLine {
            speed_name: name.into(),
            speed_kmh,
            gust_m_per_s,
            increment: ac.gust_increment(mass, gust_m_per_s, speed_kmh),
        };
        let mut gusts = Vec::new();
        if let Some(vb) = vb_kmh {
            gusts.push(gust("VB", vb, GUST_VB_M_PER_S));
        }
        gusts.push(gust("VC", ac.vc_kmh, GUST_VC_M_PER_S));
        gusts.push(gust("VD", ac.vd_kmh, GUST_VD_M_PER_S));
        let mut envelope = VnEnvelope {
            mass_case: point.name.clone(),
            mass_kg: point.mass_kg,
            stall_speed_kmh,
            stall_basis,
            negative_stall_speed_kmh,
            negative_stall_basis,
            stall_speed_flaps_kmh,
            flaps_stall_basis,
            va_kmh: point.va_kmh,
            vc_kmh: ac.vc_kmh,
            vd_kmh: ac.vd_kmh,
            vg_kmh,
            vf_kmh: ac.vf_kmh.filter(|_| ac.n_flaps.is_some()),
            n_positive,
            n_negative,
            n_flaps: ac.n_flaps.filter(|_| ac.vf_kmh.is_some()),
            gusts,
            maneuver: Vec::new(),
            flaps: Vec::new(),
            combined: Vec::new(),
            corners: Vec::new(),
        };
        envelope.maneuver = envelope.maneuver_polygon();
        envelope.flaps = envelope.flap_polyline();
        envelope.combined = envelope.combined_polygon();
        envelope.corners = envelope.boundary_corners();
        envelope
    }

    /// Positive stall curve n = (V / VS)^2.
    pub fn stall_positive(&self, speed_kmh: f64) -> f64 {
        (speed_kmh / self.stall_speed_kmh).powi(2)
    }

    /// Stall curve with flaps extended n = (V / VSF)^2.
    pub fn stall_flaps(&self, speed_kmh: f64) -> f64 {
        (speed_kmh / self.stall_speed_flaps_kmh).powi(2)
    }

    /// Speed where the positive stall curve reaches n_max, VS sqrt(n_max)
    /// [km/h] (the minimum VA of CS 23.335(c)(1)).
    pub fn maneuver_stall_corner_kmh(&self) -> f64 {
        self.stall_speed_kmh * self.n_positive.sqrt()
    }

    /// Lower limit of VB of CS 23.335(d)(1) [km/h]: the smaller of the
    /// intersection of the positive stall curve with the VB gust line
    /// (n = 1 + k V, k = Delta n_B / VB) and VS sqrt(n_g), n_g the positive
    /// gust load factor at VC; by 23.335(d)(2) VB need not exceed VC.
    /// None without a VB gust line.
    pub fn minimum_vb_kmh(&self) -> Option<f64> {
        let vb = self.gusts.iter().find(|g| g.speed_name == "VB")?;
        let vc = self.gusts.iter().find(|g| g.speed_name == "VC")?;
        let vs = self.stall_speed_kmh;
        let k = vb.increment / vb.speed_kmh;
        // (V/VS)^2 = 1 + k V  ->  V^2 - k VS^2 V - VS^2 = 0
        let intersection = 0.5 * (k * vs * vs + ((k * vs * vs).powi(2) + 4.0 * vs * vs).sqrt());
        let gust_load_factor = LEVEL_FLIGHT_LOAD_FACTOR + vc.increment;
        Some(
            intersection
                .min(vs * gust_load_factor.sqrt())
                .min(self.vc_kmh),
        )
    }

    /// Negative stall curve n = -(V / VS_neg)^2.
    pub fn stall_negative(&self, speed_kmh: f64) -> f64 {
        -(speed_kmh / self.negative_stall_speed_kmh).powi(2)
    }

    /// Upper boundary of the manoeuvring envelope at V.
    pub fn maneuver_upper(&self, speed_kmh: f64) -> f64 {
        self.stall_positive(speed_kmh).min(self.n_positive)
    }

    /// Lower boundary of the manoeuvring envelope at V: negative stall
    /// curve, n_min up to VC, then linear to n = 0 at VD.
    pub fn maneuver_lower(&self, speed_kmh: f64) -> f64 {
        if speed_kmh <= self.vc_kmh {
            self.stall_negative(speed_kmh).max(self.n_negative)
        } else {
            let t = (speed_kmh - self.vc_kmh) / (self.vd_kmh - self.vc_kmh);
            self.n_negative + (LOAD_FACTOR_AT_VD_NEGATIVE_BRANCH - self.n_negative) * t
        }
    }

    /// Gust envelope polyline (V, n) for the sign +1 or -1: from (0, 1)
    /// through the gust points in speed order.
    fn gust_polyline(&self, sign: f64) -> Vec<[f64; 2]> {
        let mut points = vec![[0.0, LEVEL_FLIGHT_LOAD_FACTOR]];
        let mut gusts: Vec<&GustLine> = self.gusts.iter().collect();
        gusts.sort_by(|a, b| a.speed_kmh.total_cmp(&b.speed_kmh));
        points.extend(
            gusts
                .iter()
                .map(|g| [g.speed_kmh, LEVEL_FLIGHT_LOAD_FACTOR + sign * g.increment]),
        );
        points
    }

    /// Upper boundary of the combined envelope at V: manoeuvre or gust,
    /// the gust limited by the stall curve.
    pub fn combined_upper(&self, speed_kmh: f64) -> f64 {
        let gust = interpolate(&self.gust_polyline(1.0), speed_kmh);
        self.maneuver_upper(speed_kmh)
            .max(gust.min(self.stall_positive(speed_kmh)))
    }

    /// Lower boundary of the combined envelope at V.
    pub fn combined_lower(&self, speed_kmh: f64) -> f64 {
        let gust = interpolate(&self.gust_polyline(-1.0), speed_kmh);
        self.maneuver_lower(speed_kmh)
            .min(gust.max(self.stall_negative(speed_kmh)))
    }

    /// Upper boundary of the flap envelope at V (None above VF or without
    /// flaps).
    pub fn flaps_upper(&self, speed_kmh: f64) -> Option<f64> {
        let (vf, nf) = (self.vf_kmh?, self.n_flaps?);
        (speed_kmh <= vf + SPEED_TOLERANCE_KMH).then(|| self.stall_flaps(speed_kmh).min(nf))
    }

    /// Is (V, n) inside the combined or the flap envelope (with the check
    /// tolerances)?
    pub fn contains(&self, speed_kmh: f64, load_factor: f64) -> bool {
        let tol = load_factor_tolerance();
        if speed_kmh < -SPEED_TOLERANCE_KMH || speed_kmh > self.vd_kmh + SPEED_TOLERANCE_KMH {
            return false;
        }
        let v = speed_kmh.clamp(0.0, self.vd_kmh);
        let in_combined = load_factor <= self.combined_upper(v) + tol
            && load_factor >= self.combined_lower(v) - tol;
        let in_flaps = self
            .flaps_upper(v)
            .is_some_and(|upper| load_factor <= upper + tol && load_factor >= -tol);
        in_combined || in_flaps
    }

    /// Speeds 0 .. VD: uniform samples plus the characteristic speeds.
    fn speed_grid(&self, extra: &[f64]) -> Vec<f64> {
        let vd = self.vd_kmh;
        let mut speeds: Vec<f64> = (0..=ENVELOPE_SPEED_SAMPLES)
            .map(|i| vd * i as f64 / ENVELOPE_SPEED_SAMPLES as f64)
            .collect();
        speeds.extend(
            [
                self.va_kmh,
                self.vc_kmh,
                self.vg_kmh,
                self.maneuver_stall_corner_kmh(),
            ]
            .iter()
            .chain(extra)
            .chain(self.gusts.iter().map(|g| &g.speed_kmh))
            .filter(|&&v| v > 0.0 && v < vd),
        );
        speeds.sort_by(f64::total_cmp);
        speeds.dedup();
        speeds
    }

    fn maneuver_polygon(&self) -> Vec<[f64; 2]> {
        // the stall curve up to VS sqrt(n_max), then n_max (A lies on it
        // when VA >= VS sqrt(n_max), CS 23.335(c)(1))
        let corner = self.maneuver_stall_corner_kmh().min(self.vd_kmh);
        let mut upper: Vec<[f64; 2]> = self
            .speed_grid(&[])
            .into_iter()
            .filter(|&v| v < corner)
            .map(|v| [v, self.stall_positive(v)])
            .collect();
        upper.push([corner, self.maneuver_upper(corner)]);
        upper.push([self.vd_kmh, self.n_positive]);
        upper.push([self.vd_kmh, LOAD_FACTOR_AT_VD_NEGATIVE_BRANCH]);
        upper.push([self.vc_kmh, self.n_negative]);
        upper.push([self.vg_kmh, self.n_negative]);
        let negative: Vec<[f64; 2]> = self
            .speed_grid(&[])
            .into_iter()
            .filter(|&v| v <= self.vg_kmh)
            .rev()
            .map(|v| [v, self.stall_negative(v)])
            .collect();
        upper.extend(negative);
        upper
    }

    fn flap_polyline(&self) -> Vec<[f64; 2]> {
        let (Some(vf), Some(nf)) = (self.vf_kmh, self.n_flaps) else {
            return Vec::new();
        };
        let v_stall_flaps = (self.stall_speed_flaps_kmh * nf.sqrt()).min(vf);
        let mut points: Vec<[f64; 2]> = self
            .speed_grid(&[v_stall_flaps])
            .into_iter()
            .filter(|&v| v <= v_stall_flaps)
            .map(|v| [v, self.stall_flaps(v)])
            .collect();
        points.push([vf, nf]);
        points.push([vf, 0.0]);
        points
    }

    fn combined_polygon(&self) -> Vec<[f64; 2]> {
        let speeds = self.speed_grid(&[]);
        let mut polygon: Vec<[f64; 2]> = speeds
            .iter()
            .map(|&v| [v, self.combined_upper(v)])
            .collect();
        polygon.extend(speeds.iter().rev().map(|&v| [v, self.combined_lower(v)]));
        if let Some(&first) = polygon.first() {
            polygon.push(first);
        }
        polygon
    }

    /// All candidate corners; the ones on the boundary are kept.
    fn boundary_corners(&self) -> Vec<EnvelopeCorner> {
        let corner = |label: &str, speed_kmh: f64, load_factor: f64| EnvelopeCorner {
            label: label.into(),
            speed_kmh,
            load_factor,
        };
        let mut candidates = vec![
            corner("A", self.va_kmh, self.n_positive),
            corner("D", self.vd_kmh, self.n_positive),
            corner("E", self.vd_kmh, LOAD_FACTOR_AT_VD_NEGATIVE_BRANCH),
            corner("F", self.vc_kmh, self.n_negative),
            corner("G", self.vg_kmh, self.n_negative),
        ];
        for g in &self.gusts {
            for (sign, suffix) in [(1.0, "+"), (-1.0, "-")] {
                candidates.push(corner(
                    &format!("{}{suffix}", g.speed_name),
                    g.speed_kmh,
                    LEVEL_FLIGHT_LOAD_FACTOR + sign * g.increment,
                ));
            }
        }
        let tol = load_factor_tolerance();
        let mut corners: Vec<EnvelopeCorner> = candidates
            .into_iter()
            .filter(|c| {
                (c.load_factor - self.combined_upper(c.speed_kmh)).abs() <= tol
                    || (c.load_factor - self.combined_lower(c.speed_kmh)).abs() <= tol
            })
            .collect();
        if let (Some(vf), Some(nf)) = (self.vf_kmh, self.n_flaps) {
            corners.push(corner("VF", vf, nf));
        }
        corners
    }
}

/// A load case as a point of the V-n diagram.
#[derive(Clone, Debug, PartialEq)]
pub struct VnPoint {
    /// Component (German label, as the report: "Flügel", ...).
    pub component: String,
    pub title: String,
    pub speed_kmh: f64,
    pub load_factor: f64,
    /// Outside the combined and the flap envelope.
    pub outside: bool,
}

/// V-n diagram of one mass case: envelope (regulation source) and the
/// load cases with speed and load factor.
#[derive(Clone, Debug, PartialEq)]
pub struct VnDiagram {
    pub mass_case: String,
    /// None: explicit load cases (no regulation input, no envelope).
    pub envelope: Option<VnEnvelope>,
    pub points: Vec<VnPoint>,
    /// Corners of the envelope without a load case at (V, n).
    pub uncovered_corners: Vec<EnvelopeCorner>,
}

/// The V-n diagrams of a project, one per mass case: the envelopes of the
/// regulation generator with all generated cases that have V and n (any
/// component; a corner counts as covered by a case of any component), or
/// for explicit load cases the wing cases without an envelope.
pub fn vn_diagrams(project: &Project, loads: &ResolvedLoads) -> Vec<VnDiagram> {
    let wing_label = crate::project::build::ComponentKind::Wing.label();
    project
        .mass_cases
        .iter()
        .enumerate()
        .map(|(m, mass_case)| {
            let envelope = loads
                .report
                .as_ref()
                .and_then(|r| r.envelopes.iter().find(|e| e.mass_case == mass_case.name))
                .cloned();
            let mut points: Vec<VnPoint> = match &loads.report {
                Some(report) => report
                    .cases
                    .iter()
                    .filter(|c| c.mass_case.as_deref() == Some(mass_case.name.as_str()))
                    // ground cases (landing) are not flight points
                    .filter(|c| {
                        !loads.wing.iter().any(|w| {
                            w.landing_lift_fraction.is_some()
                                && w.title == c.title
                                && c.component == wing_label
                        })
                    })
                    .filter_map(|c| {
                        Some(VnPoint {
                            component: c.component.clone(),
                            title: c.title.clone(),
                            speed_kmh: c.speed_kmh?,
                            load_factor: c.load_factor?,
                            outside: false,
                        })
                    })
                    .collect(),
                None => loads
                    .wing
                    .iter()
                    .filter(|c| c.mass_case == m && c.landing_lift_fraction.is_none())
                    .map(|c| VnPoint {
                        component: wing_label.into(),
                        title: c.title.clone(),
                        speed_kmh: c.speed_kmh,
                        load_factor: c.load_factor,
                        outside: false,
                    })
                    .collect(),
            };
            let mut uncovered_corners = Vec::new();
            if let Some(envelope) = &envelope {
                for point in &mut points {
                    point.outside = !envelope.contains(point.speed_kmh, point.load_factor);
                }
                let tol = load_factor_tolerance();
                uncovered_corners = envelope
                    .corners
                    .iter()
                    .filter(|c| {
                        !points.iter().any(|p| {
                            (p.speed_kmh - c.speed_kmh).abs() <= SPEED_TOLERANCE_KMH
                                && (p.load_factor - c.load_factor).abs() <= tol
                        })
                    })
                    .cloned()
                    .collect();
            }
            VnDiagram {
                mass_case: mass_case.name.clone(),
                envelope,
                points,
                uncovered_corners,
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::project::model::AirplaneCategory;
    use crate::project::regulation::cs23::{AeroCoefficients, MassPoint};
    use crate::tolerance::{FLOAT_EXACT, ROUNDING_NOISE};

    /// Speeds against the hand calculation [km/h]: its values are written
    /// with seven decimals (5e-8), times sqrt(2.2) for VG.
    const HAND_SPEED_KMH: f64 = 1e-7;

    /// Utility aircraft: n = +4.4 / -2.2, VA = 300, VC = 400, VD = 560,
    /// VF = 220 km/h with n_flaps = 2, wing loading 1000 kg on 8 m^2.
    fn aircraft() -> Aircraft {
        Aircraft {
            category: AirplaneCategory::Utility,
            rho0: 1.225,
            wing_area_m2: 8.0,
            wing_span_m: 8.0,
            wing_mac_m: 1.0,
            pitch_surface_role: Default::default(),
            tail_x_m: 6.0,
            tail_area_m2: 1.2,
            tail_half_span_m: 1.3,
            tail_mass_kg: 7.0,
            delta_alpha_h_deg: 0.0,
            elevator_full_effective_deg: 8.0,
            fin: None,
            fuselage_length_m: 7.0,
            pitch_gyration_ratio: 0.38,
            yaw_gyration_ratio: 0.39,
            n_positive: 4.4,
            n_negative: -2.2,
            n_flaps: Some(2.0),
            vc_kmh: 400.0,
            vd_kmh: 560.0,
            vf_kmh: Some(220.0),
            masses: vec![MassPoint {
                name: "B".into(),
                mass_kg: 1000.0,
                va_kmh: 300.0,
            }],
            cgs: Vec::new(),
            aero: AeroCoefficients {
                wing_lift_slope_per_rad: 4.8,
                ..Default::default()
            },
            lift_limits: Default::default(),
            yawing_loads: None,
            engine_failure: None,
            canard_wash: Default::default(),
            gust_altitude: None,
            landing_mass_kg: None,
        }
    }

    #[test]
    fn maneuver_envelope_corners_and_boundaries() {
        let e = VnEnvelope::new(&aircraft(), 0, None);
        let vs = 300.0 / 4.4f64.sqrt();
        assert!((e.stall_speed_kmh - vs).abs() < FLOAT_EXACT);
        // stall curve reaches n_max exactly at VA, n = 1 at VS
        assert!((e.maneuver_upper(300.0) - 4.4).abs() < FLOAT_EXACT);
        assert!((e.maneuver_upper(vs) - 1.0).abs() < FLOAT_EXACT);
        assert_eq!(e.maneuver_upper(500.0), 4.4);
        // negative: stall curve to VG, n_min to VC, linear to 0 at VD
        assert!((e.vg_kmh - vs * 2.2f64.sqrt()).abs() < ROUNDING_NOISE);
        assert_eq!(e.maneuver_lower(350.0), -2.2);
        assert!((e.maneuver_lower(480.0) + 1.1).abs() < FLOAT_EXACT);
        assert!(e.maneuver_lower(560.0).abs() < FLOAT_EXACT);
        // polygon: closed through A, D, E, F, G
        for corner in [
            [300.0, 4.4],
            [560.0, 4.4],
            [560.0, 0.0],
            [400.0, -2.2],
            [e.vg_kmh, -2.2],
        ] {
            assert!(e.maneuver.contains(&corner), "{corner:?}");
        }
        assert_eq!(e.maneuver.first(), Some(&[0.0, 0.0]));
        assert_eq!(e.maneuver.last(), Some(&[0.0, 0.0]));
        // flap envelope: stall curve to n = 2, then to VF, down to 0
        assert_eq!(e.flaps[e.flaps.len() - 2], [220.0, 2.0]);
        assert_eq!(e.flaps.last(), Some(&[220.0, 0.0]));
    }

    #[test]
    fn gust_lines_and_combined_envelope() {
        // n_min = -1.76 (0.4 n_max): the negative VC gust (Delta n = 3.18)
        // goes below it, the positive one stays below n_max
        let mut ac = aircraft();
        ac.n_negative = -1.76;
        let e = VnEnvelope::new(&ac, 0, None);
        let (_, k_g) = ac.gust_factor(0);
        let dn_c = cs23::gust_load_factor_increment(
            k_g,
            1.225,
            GUST_VC_M_PER_S,
            400.0,
            4.8,
            ac.wing_loading(0),
        );
        assert_eq!(e.gusts.len(), 2);
        assert!((e.gusts[0].increment - dn_c).abs() < FLOAT_EXACT);
        // gust below n_max at VC: the combined upper boundary is the manoeuvre
        assert!(1.0 + dn_c < 4.4);
        assert_eq!(e.combined_upper(400.0), 4.4);
        // the negative VC gust goes below n_min: it governs the lower side
        assert!(1.0 - dn_c < -1.76);
        assert!((e.combined_lower(400.0) - (1.0 - dn_c)).abs() < FLOAT_EXACT);
        // corners on the boundary: A, D, F is inside (gust lower), VC-, VD-, VF
        let labels: Vec<&str> = e.corners.iter().map(|c| c.label.as_str()).collect();
        assert!(labels.contains(&"A") && labels.contains(&"D"));
        assert!(labels.contains(&"VC-") && labels.contains(&"VF"));
        assert!(!labels.contains(&"F") && !labels.contains(&"VC+"));
        // points
        assert!(e.contains(300.0, 4.4));
        assert!(e.contains(400.0, 1.0 - dn_c));
        assert!(!e.contains(300.0, 4.5));
        assert!(!e.contains(600.0, 1.0));
        assert!(e.contains(220.0, 2.0)); // flap corner
                                         // a VB gust line is added when VB is given
        assert_eq!(VnEnvelope::new(&ac, 0, Some(350.0)).gusts.len(), 3);
    }

    #[test]
    fn stall_speeds_from_lift_coefficients() {
        let mut ac = aircraft();
        ac.lift_limits = cs23::LiftLimits {
            cl_max_clean: Some(1.5),
            cl_max_flaps: Some(2.0),
            cl_min: Some(-1.0),
        };
        let e = VnEnvelope::new(&ac, 0, None);
        // hand calculation: W/S = 1000 * 9.80665 / 8 = 1225.83 N/m^2,
        // VS = sqrt(2 W/S / (1.225 CL)) * 3.6
        assert!((e.stall_speed_kmh - 131.498_006_5).abs() < HAND_SPEED_KMH);
        assert!((e.stall_speed_flaps_kmh - 113.880_614_2).abs() < HAND_SPEED_KMH);
        assert!((e.negative_stall_speed_kmh - 161.051_509_1).abs() < HAND_SPEED_KMH);
        assert_eq!(e.stall_basis, StallBasis::LiftCoefficient);
        // VS sqrt(4.4) = 275.8 < VA = 300: the stall curve meets n_max
        // before A, which lies on the n_max line
        let corner = e.maneuver_stall_corner_kmh();
        assert!(corner < 300.0);
        assert!(e.maneuver.contains(&[corner, 4.4]));
        assert_eq!(e.maneuver_upper(290.0), 4.4);
        assert!(e.contains(300.0, 4.4));
        // G at VS_neg sqrt(2.2)
        assert!((e.vg_kmh - 161.051_509_1 * 2.2f64.sqrt()).abs() < HAND_SPEED_KMH);
        // flap envelope: stall curve with VSF up to n = 2
        assert!(
            (e.flaps_upper(100.0).unwrap() - (100.0f64 / 113.880_614_2).powi(2)).abs()
                < ROUNDING_NOISE
        );
        // VA below VS sqrt(n_max): A is outside (diagnostic va_stall)
        ac.masses[0].va_kmh = 250.0;
        let e = VnEnvelope::new(&ac, 0, None);
        assert!(!e.contains(250.0, 4.4));
    }

    #[test]
    fn minimum_vb_of_23_335_d() {
        let mut ac = aircraft();
        ac.lift_limits.cl_max_clean = Some(1.5);
        let e = VnEnvelope::new(&ac, 0, Some(350.0));
        let vb_min = e.minimum_vb_kmh().unwrap();
        let vb = &e.gusts[0];
        // the stall curve meets the 66 ft/s line at vb_min (or VS sqrt(n_g))
        let on_line = 1.0 + vb.increment / vb.speed_kmh * vb_min;
        let vc_gust = 1.0 + e.gusts[1].increment;
        assert!(
            (e.stall_positive(vb_min) - on_line).abs() < ROUNDING_NOISE
                || (vb_min - e.stall_speed_kmh * vc_gust.sqrt()).abs() < ROUNDING_NOISE
        );
        assert!(vb_min <= e.vc_kmh);
        assert!(VnEnvelope::new(&ac, 0, None).minimum_vb_kmh().is_none());
    }
}
