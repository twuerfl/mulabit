//! Drawable cross-section.
//!
//! [`SectionDrawing`] is the interface between "where do the segments come
//! from" and "how are they drawn". Two sources:
//! * [`CoreSource`] -- the exact segment stream of the core
//!   ([`mulabit_core::section`], contour walk as in the original) with
//!   stresses, shear flows, centroid, shear centre, principal axes and
//!   strength margin (RF/MoS); only at computed STRT stations.
//! * [`PreviewSource`] -- preview from the cards (profile, EINT boundaries,
//!   layer thicknesses, vertical webs) for any y without a computation;
//!   marked as a preview in the user interface.
//!
//! Coordinates: x [cm] from the leading edge rearwards, z [cm] upwards
//! (core: x in the section plane, compressed by the x factor F).

use crate::i18n::tr;
use crate::trf;
use crate::views::{SCALE_RED, SCALE_YELLOW};
use mulabit_core::consts::MM2_PER_CM2;
use mulabit_core::consts::{CM_PER_M, MM_PER_CM};
use mulabit_core::input::structure::{SectionState, Side};
use mulabit_core::section::SectionStation;
use mulabit_core::strength::MarginKind;
use mulabit_core::tolerance::SAME_POINT_CM;

/// One shell piece (EINT segment).
#[derive(Clone, Debug, PartialEq)]
pub struct ShellPiece {
    /// EINT segment number
    pub eint_segment: usize,
    /// laminate (SCHA number)
    pub laminate: i32,
    pub side: Side,
    /// wall thickness [mm] (not exaggerated)
    pub thickness_mm: f64,
    /// outer contour [cm]
    pub outer: Vec<[f64; 2]>,
    /// inner contour [cm] (same point count, offset inwards by
    /// thickness * exaggeration)
    pub inner: Vec<[f64; 2]>,
}

impl ShellPiece {
    /// x range [cm]
    pub fn x_range(&self) -> (f64, f64) {
        let x_min = self
            .outer
            .iter()
            .map(|p| p[0])
            .fold(f64::INFINITY, f64::min);
        let x_max = self
            .outer
            .iter()
            .map(|p| p[0])
            .fold(f64::NEG_INFINITY, f64::max);
        (x_min, x_max)
    }

    /// Outline (outer contour forward, inner contour back)
    pub fn ring(&self) -> Vec<[f64; 2]> {
        let mut ring = self.outer.clone();
        ring.extend(self.inner.iter().rev());
        ring
    }
}

/// One web (centre line between the inner skins).
#[derive(Clone, Debug, PartialEq)]
pub struct WebPiece {
    /// STEG number
    pub number: usize,
    pub laminate: i32,
    /// wall thickness [mm]
    pub thickness_mm: f64,
    /// upper end [cm]
    pub top: [f64; 2],
    /// lower end [cm]
    pub bottom: [f64; 2],
}

impl WebPiece {
    /// Rectangle [cm] (width = thickness * exaggeration)
    pub fn quad(&self, thickness_exaggeration: f64) -> [[f64; 2]; 4] {
        let half_width = 0.5 * self.thickness_mm / MM_PER_CM * thickness_exaggeration;
        [
            [self.top[0] - half_width, self.top[1]],
            [self.top[0] + half_width, self.top[1]],
            [self.bottom[0] + half_width, self.bottom[1]],
            [self.bottom[0] - half_width, self.bottom[1]],
        ]
    }
}

/// Cell number and anchor point.
#[derive(Clone, Debug, PartialEq)]
pub struct CellLabel {
    pub number: usize,
    /// anchor point [cm]
    pub position: [f64; 2],
}

/// Everything the cross-section view draws.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SectionDrawing {
    /// span station y [m]
    pub y_m: f64,
    pub chord_m: f64,
    pub profile: String,
    /// outer contour (trailing edge upper -> nose -> trailing edge lower) [cm]
    pub contour: Vec<[f64; 2]>,
    pub shells: Vec<ShellPiece>,
    pub webs: Vec<WebPiece>,
    pub cells: Vec<CellLabel>,
    /// thickness exaggeration with which `inner` / `quad` were built
    pub thickness_exaggeration: f64,
    /// true = preview (not the segment generation of the original)
    pub preview: bool,
    /// exact segments (only [`CoreSource`])
    pub segments: Vec<SegmentPiece>,
    /// section properties and strength margins (only [`CoreSource`])
    pub analysis: Option<Analysis>,
    /// notes (e.g. boundary not found)
    pub notes: Vec<String>,
}

/// One segment of the core's segment stream.
#[derive(Clone, Debug, PartialEq)]
pub struct SegmentPiece {
    /// index in `SectionStation::result.stress.segments`
    pub index: usize,
    pub cell: usize,
    pub zone: usize,
    pub laminate: i32,
    /// rigid connector (laminate 21, not printed in the listing)
    pub connector: bool,
    /// segment start / end as computed by the core [cm] (skin: on the outer
    /// contour; web: on the web centre line)
    pub start_cm: [f64; 2],
    pub end_cm: [f64; 2],
    /// wall thickness [cm]
    pub thickness_cm: f64,
    /// arc length [cm]
    pub arc_length_cm: f64,
    /// wall sides as polylines from start to end [cm], with exaggeration:
    /// for a skin segment the outer side runs on the contour between the end
    /// points and the inner side thickness * exaggeration inwards; for a web
    /// (and a connector) two points each, centred on the segment line
    pub outer: Vec<[f64; 2]>,
    pub inner: Vec<[f64; 2]>,
    /// bending stress at start / end [N/cm^2]
    pub sigma_n_per_cm2: [f64; 2],
    /// shear stress from the shear force at start / end [N/cm^2]
    pub tau_shear_n_per_cm2: [f64; 2],
    /// shear stress from torsion [N/cm^2]
    pub tau_torsion_n_per_cm2: f64,
    /// largest limit stress ratio over the load cases at start / end
    /// (combined, sqrt((σ/σ_zul)² + (τ/τ_zul)²); RF = 1 / (j · ratio);
    /// internal, displayed only as RF / MoS); None = not evaluated (no
    /// allowables)
    pub stress_ratio: [Option<f64>; 2],
    /// load case governing the margin at start / end
    pub margin_load_case: [usize; 2],
}

impl SegmentPiece {
    /// Closed outline of the wall (outer side forward, inner side back).
    pub fn outline(&self) -> Vec<[f64; 2]> {
        let mut ring = self.outer.clone();
        ring.extend(self.inner.iter().rev());
        ring
    }

    /// Fraction of the path length at every point of `outer` (0 … 1).
    pub fn path_fractions(&self) -> Vec<f64> {
        let mut cumulative = vec![0.0];
        for w in self.outer.windows(2) {
            let step = ((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2)).sqrt();
            cumulative.push(cumulative.last().copied().unwrap_or(0.0) + step);
        }
        let total = cumulative.last().copied().unwrap_or(0.0);
        if total <= 0.0 {
            return (0..self.outer.len())
                .map(|i| i as f64 / (self.outer.len().max(2) - 1) as f64)
                .collect();
        }
        cumulative.iter().map(|c| c / total).collect()
    }

    /// Value of `overlay` at start / end (N/cm^2 or dimensionless).
    pub fn value(&self, overlay: Overlay) -> [f64; 2] {
        match overlay {
            Overlay::Laminate => [0.0; 2],
            Overlay::Sigma => self.sigma_n_per_cm2,
            Overlay::TauQ => self.tau_shear_n_per_cm2,
            Overlay::TauT => [self.tau_torsion_n_per_cm2; 2],
            Overlay::Tau => [
                self.tau_shear_n_per_cm2[0] + self.tau_torsion_n_per_cm2,
                self.tau_shear_n_per_cm2[1] + self.tau_torsion_n_per_cm2,
            ],
            // NaN = not evaluated: coloured grey like an unloaded segment
            Overlay::Margin => self.stress_ratio.map(|ratio| ratio.unwrap_or(f64::NAN)),
            // coloured per panel from the project run (cross-section view)
            Overlay::Buckling => [f64::NAN; 2],
        }
    }
}

/// Cell with its shear flows.
#[derive(Clone, Debug, PartialEq)]
pub struct CellFlow {
    pub number: usize,
    pub area_cm2: f64,
    /// torsion flow from the MT envelope [N/cm]
    pub torsion_flow_n_per_cm: f64,
    /// closing flow of the shear force [N/cm]
    pub closing_flow_n_per_cm: f64,
    /// anchor point [cm]
    pub position: [f64; 2],
}

/// Section properties of the station (core).
#[derive(Clone, Debug, PartialEq)]
pub struct Analysis {
    pub y_m: f64,
    pub chord_m: f64,
    /// x factor F of the reference axis
    pub x_factor: f64,
    /// section loads from the envelope: bending moment MX, shear force Q,
    /// torsion moment MT
    pub moment_x_n_m: f64,
    pub shear_force_n: f64,
    pub torsion_moment_n_m: f64,
    /// load case of the envelope for (MX, Q, MT)
    pub envelope_load_cases: [usize; 3],
    pub props: mulabit_core::section::SectionProps,
    /// twist, torsional stiffness GJ, mass per length from the segments
    /// (Bredt part, `*T` print)
    pub torsion: mulabit_core::section::stress::TorsionDetail,
    /// shear centre x [cm] (z is not computed); None = not evaluable
    /// (reference shear force 0)
    pub shear_centre_x_cm: Option<f64>,
    pub cells: Vec<CellFlow>,
    /// design load cases (core DESIGN LOADCASE rows; stress ratios,
    /// displayed as RF / MoS)
    pub design_load_cases: Vec<mulabit_core::section::stress::DesignLoadCase>,
    /// largest combined limit stress ratio and its load case (None: no
    /// stress checked against allowables)
    pub max_stress_ratio: Option<f64>,
    pub governing_load_case: usize,
    /// shear force integrated from the shear flows (check) [N]
    pub shear_force_check_n: f64,
    /// open section below a canopy: side walls as a couple
    pub cutout_walls: Option<mulabit_core::section::stress::CutoutWalls>,
    /// window row: lower shell and roof joined by the posts
    pub window_bay: Option<mulabit_core::section::window_bay::WindowBaySolution>,
    pub warnings: Vec<String>,
}

/// Distance from the wall up to which the contour counts as covered [cm].
const COVERED_DISTANCE_CM: f64 = 0.1;

impl SectionDrawing {
    /// Parts of the contour without a wall (canopy or window opening).
    pub fn open_contour(&self) -> Vec<Vec<[f64; 2]>> {
        let covered = |point: [f64; 2]| {
            self.segments.iter().filter(|s| !s.connector).any(|s| {
                s.outer.windows(2).any(|edge| {
                    let (a, b) = (edge[0], edge[1]);
                    let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
                    let length_sq = dx * dx + dz * dz;
                    let t = if length_sq > 0.0 {
                        (((point[0] - a[0]) * dx + (point[1] - a[1]) * dz) / length_sq)
                            .clamp(0.0, 1.0)
                    } else {
                        0.0
                    };
                    (a[0] + t * dx - point[0]).hypot(a[1] + t * dz - point[1]) < COVERED_DISTANCE_CM
                })
            })
        };
        let mut parts: Vec<Vec<[f64; 2]>> = Vec::new();
        let mut open_before = false;
        for edge in self.contour.windows(2) {
            let middle = [
                0.5 * (edge[0][0] + edge[1][0]),
                0.5 * (edge[0][1] + edge[1][1]),
            ];
            let open = !covered(middle);
            match parts.last_mut() {
                Some(part) if open && open_before => part.push(edge[1]),
                _ if open => parts.push(vec![edge[0], edge[1]]),
                _ => {}
            }
            open_before = open;
        }
        parts
    }
}

/// Colouring of the wall.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Overlay {
    #[default]
    Laminate,
    Sigma,
    TauQ,
    TauT,
    Tau,
    /// strength margin RF or MoS (per `[strength] margin`)
    Margin,
    /// buckling margin of the panels (project decks only)
    Buckling,
}

impl Overlay {
    /// All overlays in the order of the selection list.
    pub const ALL: [Overlay; 7] = [
        Overlay::Laminate,
        Overlay::Sigma,
        Overlay::TauQ,
        Overlay::TauT,
        Overlay::Tau,
        Overlay::Margin,
        Overlay::Buckling,
    ];

    /// Name in the display language; `margin`: the configured one.
    pub fn label(self, margin: MarginKind) -> &'static str {
        match (self, margin) {
            (Overlay::Laminate, _) => tr("Laminat"),
            (Overlay::Sigma, _) => tr("σ (Biegung, MX)"),
            (Overlay::TauQ, _) => tr("τ Querkraft (Q)"),
            (Overlay::TauT, _) => tr("τ Torsion (MT)"),
            (Overlay::Tau, _) => tr("τ gesamt"),
            (Overlay::Margin, MarginKind::Rf) => tr("RF (Festigkeit)"),
            (Overlay::Margin, MarginKind::Mos) => tr("MoS (Festigkeit)"),
            (Overlay::Buckling, MarginKind::Rf) => tr("RF (Beulen)"),
            (Overlay::Buckling, MarginKind::Mos) => tr("MoS (Beulen)"),
        }
    }

    /// signed (diverging colour scale)?
    pub fn signed(self) -> bool {
        !matches!(
            self,
            Overlay::Margin | Overlay::Buckling | Overlay::Laminate
        )
    }

    /// dimensionless?
    pub fn unitless(self) -> bool {
        matches!(self, Overlay::Margin | Overlay::Buckling)
    }
}

/// Stress unit of the display.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum StressUnit {
    /// N/cm^2 (as in the listing)
    #[default]
    NPerCm2,
    /// MPa = N/mm^2
    MPa,
}

impl StressUnit {
    pub fn label(self) -> &'static str {
        match self {
            StressUnit::NPerCm2 => "N/cm²",
            StressUnit::MPa => "MPa",
        }
    }
    /// Value in N/cm^2 -> display unit
    pub fn from_n_per_cm2(self, value: f64) -> f64 {
        match self {
            StressUnit::NPerCm2 => value,
            StressUnit::MPa => value / MM2_PER_CM2,
        }
    }
}

/// Colour scale: diverging blue-white-red (t in -1..1) or sequential
/// white-yellow-red (t in 0..1). Returns (r, g, b).
pub fn color_scale(t: f64, signed: bool) -> [u8; 3] {
    let lerp = |from: [f64; 3], to: [f64; 3], u: f64| -> [u8; 3] {
        let u = u.clamp(0.0, 1.0);
        [0, 1, 2].map(|i| (from[i] + (to[i] - from[i]) * u).round() as u8)
    };
    // Anchor colours (sRGB 0..255) of the ColorBrewer RdBu / YlOrRd style
    // scales: chosen for legibility, no physical meaning.
    /// Negative end of the diverging scale.
    const BLUE: [f64; 3] = [33.0, 102.0, 172.0];
    /// Neutral centre (zero / no load).
    const WHITE: [f64; 3] = [247.0, 247.0, 247.0];
    /// Neutral grey for values that are not finite (not evaluated).
    const NOT_FINITE: [u8; 3] = [128, 128, 128];
    if !t.is_finite() {
        return NOT_FINITE;
    }
    if signed {
        let t = t.clamp(-1.0, 1.0);
        if t < 0.0 {
            lerp(WHITE, BLUE, -t)
        } else {
            lerp(WHITE, SCALE_RED, t)
        }
    } else {
        let t = t.clamp(0.0, 1.0);
        if t < 0.5 {
            lerp(WHITE, SCALE_YELLOW, 2.0 * t)
        } else {
            lerp(SCALE_YELLOW, SCALE_RED, 2.0 * t - 1.0)
        }
    }
}

/// Full-scale value for `overlay`: max |v| over all non-connector segments
/// (1 if there is none).
pub fn overlay_range(segments: &[SegmentPiece], overlay: Overlay) -> f64 {
    let max_abs = segments
        .iter()
        .filter(|s| !s.connector)
        .flat_map(|s| s.value(overlay))
        .map(f64::abs)
        .filter(|v| v.is_finite())
        .fold(0.0, f64::max);
    if max_abs > 0.0 {
        max_abs
    } else {
        1.0
    }
}

/// Exact cross-section of a computed STRT station.
pub struct CoreSource<'a> {
    pub station: &'a SectionStation,
    /// card state (only for the profile name)
    pub state: &'a SectionState,
}

/// Lower bound for a segment length when normalizing its direction [cm]:
/// only guards the division for zero-length segments (far below any real
/// wall segment); larger values would distort the wall normal of very short
/// segments.
const MIN_SEGMENT_LENGTH_CM: f64 = 1e-12;

/// Distance of a point from a polyline.
#[cfg(test)]
fn distance_to_polyline(point: [f64; 2], polyline: &[[f64; 2]]) -> f64 {
    polyline
        .windows(2)
        .map(|w| {
            let (a, b) = (w[0], w[1]);
            let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
            let length_sq = dx * dx + dz * dz;
            let u = if length_sq > 0.0 {
                (((point[0] - a[0]) * dx + (point[1] - a[1]) * dz) / length_sq).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let foot = [a[0] + u * dx, a[1] + u * dz];
            ((point[0] - foot[0]).powi(2) + (point[1] - foot[1]).powi(2)).sqrt()
        })
        .fold(f64::INFINITY, f64::min)
}

impl SectionSource for CoreSource<'_> {
    fn label(&self) -> &'static str {
        tr("Segmentstrom (Kern)")
    }

    fn build(
        &self,
        _y: f64,
        _chord_m: f64,
        thickness_exaggeration: f64,
    ) -> Result<SectionDrawing, String> {
        let station = self.station;
        let solution = station.result.as_ref().map_err(|e| e.to_string())?;
        let stress = &solution.stress;
        let contour: Vec<[f64; 2]> = solution.outline_cm.iter().map(|&(x, z)| [x, z]).collect();
        let closed_contour = closed_polyline(&contour);
        // cell centres: mean of the segment midpoints (without connectors)
        let cell_count = stress.cells.len();
        let mut midpoint_sums = vec![([0.0f64; 2], 0usize); cell_count + 1];
        for segment in stress.segments.iter().filter(|g| !g.connector) {
            if segment.cell <= cell_count {
                let sum = &mut midpoint_sums[segment.cell];
                sum.0[0] += 0.5 * (segment.x1_cm + segment.x2_cm);
                sum.0[1] += 0.5 * (segment.y1_cm + segment.y2_cm);
                sum.1 += 1;
            }
        }
        let cell_centre = |cell: usize| -> [f64; 2] {
            let (sum, count) = midpoint_sums.get(cell).copied().unwrap_or(([0.0; 2], 0));
            if count == 0 {
                [0.0, 0.0]
            } else {
                [sum[0] / count as f64, sum[1] / count as f64]
            }
        };
        let segments = stress
            .segments
            .iter()
            .enumerate()
            .map(|(index, segment)| {
                let (start, end) = (
                    [segment.x1_cm, segment.y1_cm],
                    [segment.x2_cm, segment.y2_cm],
                );
                let wall_width = segment.thickness_cm * thickness_exaggeration;
                // Wall placement. The core's segment end points are not on
                // the shell reference line: a skin segment runs between two
                // points of the outer contour (the reference depth DN only
                // enters its integrals), a web segment runs on the web centre
                // line between the inner skin faces. Hence a skin is drawn
                // with its outer face on the contour (offset 0) and its inner
                // face t * exaggeration inwards; DN is not drawn and needs no
                // scaling, so the outer face stays on the contour for every
                // exaggeration. A web is drawn centred on its line.
                let skin = if segment.connector {
                    None
                } else {
                    skin_contour_path(
                        &contour,
                        start,
                        end,
                        segment.arc_length_cm,
                        segment.thickness_cm,
                    )
                };
                let (outer, inner) = match skin {
                    Some(path) => offset_path(&path, 0.0, wall_width),
                    None => {
                        let (dx, dz) = (end[0] - start[0], end[1] - start[1]);
                        let length = (dx * dx + dz * dz).sqrt().max(MIN_SEGMENT_LENGTH_CM);
                        let half = 0.5 * wall_width;
                        let normal = [-dz / length * half, dx / length * half];
                        // corner of the centred wall; a web end on a sloped
                        // skin would put one exaggerated corner outside the
                        // section, so the corner stops at the contour
                        let shift = |p: [f64; 2], sign: f64| {
                            let direction = [sign * normal[0], sign * normal[1]];
                            let t = ray_to_contour(p, direction, &closed_contour).min(1.0);
                            [p[0] + t * direction[0], p[1] + t * direction[1]]
                        };
                        (
                            vec![shift(start, -1.0), shift(end, -1.0)],
                            vec![shift(start, 1.0), shift(end, 1.0)],
                        )
                    }
                };
                SegmentPiece {
                    outer,
                    inner,
                    index,
                    cell: segment.cell,
                    zone: segment.zone,
                    laminate: segment.laminate,
                    connector: segment.connector,
                    start_cm: start,
                    end_cm: end,
                    thickness_cm: segment.thickness_cm,
                    arc_length_cm: segment.arc_length_cm,
                    sigma_n_per_cm2: [segment.sigma_start_n_per_cm2, segment.sigma_end_n_per_cm2],
                    tau_shear_n_per_cm2: [
                        segment.tau_shear_start_n_per_cm2,
                        segment.tau_shear_end_n_per_cm2,
                    ],
                    tau_torsion_n_per_cm2: segment.tau_torsion_n_per_cm2,
                    stress_ratio: [segment.utilization_start, segment.utilization_end],
                    margin_load_case: [segment.load_case_start, segment.load_case_end],
                }
            })
            .collect();
        let cells: Vec<CellLabel> = (1..=cell_count)
            .map(|cell| CellLabel {
                number: cell,
                position: cell_centre(cell),
            })
            .collect();
        let input = &station.input;
        let mut warnings = Vec::new();
        if stress.zero_allowable_segments > 0 {
            warnings.push(trf!(
                "{} Segmente mit zulässiger Spannung 0 (SCHI ohne SIGMA/TAU): dort nicht ausgewertet (–, grau)",
                "{} segments with allowable stress 0 (SCHI without SIGMA/TAU): not evaluated there (–, grey)",
                stress.zero_allowable_segments
            ));
        }
        if stress.limit_exceeded {
            warnings
                .push(tr("mehr als 60 Zeilen / 10 Design-Lastfälle (Original: Abbruch)").into());
        }
        let analysis = Analysis {
            y_m: input.y_m,
            chord_m: input.chord_m,
            x_factor: input.x_factor,
            moment_x_n_m: input.moment_x_n_m,
            shear_force_n: input.shear_force_n,
            torsion_moment_n_m: input.torsion_moment_n_m,
            envelope_load_cases: [
                input.env_lc_moment_x,
                input.env_lc_shear_force,
                input.env_lc_torsion,
            ],
            props: solution.props.clone(),
            torsion: stress.torsion.clone(),
            shear_centre_x_cm: stress.shear_centre_x_cm,
            cells: stress
                .cells
                .iter()
                .map(|cell| CellFlow {
                    number: cell.number,
                    area_cm2: cell.area_cm2,
                    torsion_flow_n_per_cm: cell.torsion_flow_n_per_cm,
                    closing_flow_n_per_cm: cell.closing_flow_n_per_cm,
                    position: cell_centre(cell.number),
                })
                .collect(),
            design_load_cases: stress.design_load_cases.clone(),
            max_stress_ratio: stress.max_utilization,
            governing_load_case: stress.max_utilization_load_case,
            shear_force_check_n: stress.shear_force_check_n,
            cutout_walls: stress.cutout_walls,
            window_bay: stress.window_bay,
            warnings,
        };
        Ok(SectionDrawing {
            y_m: input.y_m,
            chord_m: input.chord_m,
            profile: self
                .state
                .profile
                .as_ref()
                .map(|p| p.name.clone())
                .unwrap_or_default(),
            contour,
            shells: Vec::new(),
            webs: Vec::new(),
            cells,
            thickness_exaggeration,
            preview: false,
            segments,
            analysis: Some(analysis),
            notes: Vec::new(),
        })
    }
}

/// Largest distance of a skin segment end point from the drawn contour
/// polyline [cm] (drawing only): the end points lie on the curved profile,
/// which deviates from the polyline through the profile points by up to
/// about 0.1 cm on coarse fuselage contours; larger values attach segments
/// that do not lie on the skin to the contour.
const CONTOUR_SNAP_CM: f64 = 0.5;
/// Largest ratio of an end point's distance from the contour to the arc
/// length for a skin segment [-] (drawing only): a web half ends at the web
/// midpoint, about its own length away from the contour (ratio near 1),
/// while a skin segment's end points lie on the contour (ratio near 0).
const SKIN_MAX_END_DISTANCE_RATIO: f64 = 0.5;
/// Interior contour points closer than this to a segment end are dropped
/// [cm] (avoids tiny zig-zags at the segment ends in the drawing).
const MIN_PATH_STEP_CM: f64 = 0.1;
/// Accepted relative deviation of the contour path length from the arc
/// length of the segment [-] (drawing only; the arc length is measured on
/// the reference line, a few per cent shorter around the nose): smaller
/// values reject skins, larger values may follow the wrong way around the
/// contour.
const CONTOUR_PATH_TOLERANCE: f64 = 0.1;
/// Angle a skin segment turns through around the nose [rad] (drawing only):
/// the reference line lies at most one wall thickness inside the contour,
/// so it is up to thickness x angle shorter than the contour path. A
/// quarter turn is a segment from the leading edge to the first web; on a
/// small control-surface nose this exceeds the relative tolerance above.
const NOSE_TURN_RAD: f64 = std::f64::consts::FRAC_PI_2;

/// Arc-length position of the point of `polyline` nearest to `point` and
/// its distance.
fn project_on_polyline(point: [f64; 2], polyline: &[[f64; 2]], cumulative: &[f64]) -> (f64, f64) {
    let mut best = (0.0, f64::INFINITY);
    for (i, w) in polyline.windows(2).enumerate() {
        let (a, b) = (w[0], w[1]);
        let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
        let length_sq = dx * dx + dz * dz;
        let t = if length_sq > 0.0 {
            (((point[0] - a[0]) * dx + (point[1] - a[1]) * dz) / length_sq).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let q = [a[0] + t * dx, a[1] + t * dz];
        let distance = ((q[0] - point[0]).powi(2) + (q[1] - point[1]).powi(2)).sqrt();
        if distance < best.1 {
            best = (cumulative[i] + t * length_sq.sqrt(), distance);
        }
    }
    best
}

/// Points of the closed `polyline` from arc position `from` forward to
/// `to` (wrapping around), end points included.
fn contour_between(polyline: &[[f64; 2]], cumulative: &[f64], from: f64, to: f64) -> Vec<[f64; 2]> {
    let total = cumulative.last().copied().unwrap_or(0.0);
    let to = if to < from { to + total } else { to };
    let point_at = |s: f64| -> [f64; 2] {
        let s = if s > total { s - total } else { s };
        let i = cumulative
            .windows(2)
            .position(|w| s <= w[1])
            .unwrap_or(cumulative.len().saturating_sub(2));
        let length = cumulative[i + 1] - cumulative[i];
        let t = if length > 0.0 {
            (s - cumulative[i]) / length
        } else {
            0.0
        };
        let (a, b) = (polyline[i], polyline[i + 1]);
        [a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])]
    };
    let mut path = vec![point_at(from)];
    for lap in [0.0, total] {
        for (i, &c) in cumulative.iter().enumerate() {
            let c = c + lap;
            if c > from && c < to {
                path.push(polyline[i]);
            }
        }
    }
    path.push(point_at(to));
    path.dedup_by(|a, b| {
        (a[0] - b[0]).abs() < SAME_POINT_CM && (a[1] - b[1]).abs() < SAME_POINT_CM
    });
    path
}

/// The contour as a closed polyline (first point repeated at the end).
fn closed_polyline(contour: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut closed = contour.to_vec();
    if let (Some(&first), Some(&last)) = (closed.first(), closed.last()) {
        if (first[0] - last[0]).abs() > SAME_POINT_CM || (first[1] - last[1]).abs() > SAME_POINT_CM
        {
            closed.push(first);
        }
    }
    closed
}

/// Contour path of a skin segment from `start` to `end`: both end points
/// on the outer contour and the arc length matched by one of the two
/// contour paths between them. The path runs on the drawn contour polyline
/// (end points projected onto it), so the outer wall face coincides with
/// the drawn contour also for long, nearly straight skins whose chord would
/// sag into the section. None for webs (end point inside the section).
fn skin_contour_path(
    contour: &[[f64; 2]],
    start: [f64; 2],
    end: [f64; 2],
    arc_length_cm: f64,
    thickness_cm: f64,
) -> Option<CurvedPath> {
    if contour.len() < 3 || arc_length_cm <= 0.0 {
        return None;
    }
    let closed = closed_polyline(contour);
    let mut cumulative = vec![0.0];
    for w in closed.windows(2) {
        let step = ((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2)).sqrt();
        cumulative.push(cumulative.last().copied().unwrap_or(0.0) + step);
    }
    let total = cumulative.last().copied().unwrap_or(0.0);
    let (s_start, d_start) = project_on_polyline(start, &closed, &cumulative);
    let (s_end, d_end) = project_on_polyline(end, &closed, &cumulative);
    let end_distance = d_start.max(d_end);
    if end_distance > CONTOUR_SNAP_CM.min(SKIN_MAX_END_DISTANCE_RATIO * arc_length_cm)
        || total <= 0.0
    {
        return None;
    }
    let forward = (s_end - s_start).rem_euclid(total);
    let backward = total - forward;
    let along = (forward - arc_length_cm).abs() <= (backward - arc_length_cm).abs();
    let (length, path) = if along {
        (
            forward,
            contour_between(&closed, &cumulative, s_start, s_end),
        )
    } else {
        let mut path = contour_between(&closed, &cumulative, s_end, s_start);
        path.reverse();
        (backward, path)
    };
    // the projection of the end points shifts the path length by at most
    // their distances from the contour; the reference line inside a curved
    // wall is shorter, never longer
    let inset = if length > arc_length_cm {
        NOSE_TURN_RAD * thickness_cm
    } else {
        0.0
    };
    let tolerance = (CONTOUR_PATH_TOLERANCE * arc_length_cm).max(inset) + d_start + d_end;
    if (length - arc_length_cm).abs() > tolerance {
        return None;
    }
    // shoelace: counter-clockwise contour -> interior left of its direction
    let signed_area: f64 = closed
        .windows(2)
        .map(|w| w[0][0] * w[1][1] - w[1][0] * w[0][1])
        .sum();
    let inward_left = (signed_area > 0.0) == along;
    // interior points very close to an end point give a wrong local normal
    let (path_start, path_end) = (path[0], path[path.len() - 1]);
    let near = |p: &[f64; 2], q: [f64; 2]| {
        ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2)).sqrt() < MIN_PATH_STEP_CM
    };
    let count = path.len();
    let mut points: Vec<[f64; 2]> = path
        .into_iter()
        .enumerate()
        .filter(|(i, p)| *i == 0 || *i == count - 1 || !(near(p, path_start) || near(p, path_end)))
        .map(|(_, p)| p)
        .collect();
    if points.len() < 2 {
        points = vec![path_start, path_end];
    }
    // contour neighbours just beyond the ends (for the wall normal at the
    // ends, e.g. the bisector at a sharp trailing edge)
    let beyond = |s: f64, backwards: bool| -> [f64; 2] {
        if backwards {
            contour_between(
                &closed,
                &cumulative,
                (s - MIN_PATH_STEP_CM).rem_euclid(total),
                s,
            )[0]
        } else {
            let path = contour_between(
                &closed,
                &cumulative,
                s,
                (s + MIN_PATH_STEP_CM).rem_euclid(total),
            );
            path[path.len() - 1]
        }
    };
    Some(CurvedPath {
        points,
        before: beyond(s_start, along),
        after: beyond(s_end, !along),
        inward_left,
        contour: closed,
    })
}

/// Contour path of a skin segment.
struct CurvedPath {
    /// from the segment start to its end, on the contour polyline [cm]
    points: Vec<[f64; 2]>,
    /// contour points just before the start and just after the end [cm]
    before: [f64; 2],
    /// the closed contour polyline the path runs on [cm]
    contour: Vec<[f64; 2]>,
    after: [f64; 2],
    /// the interior lies left of the path direction
    inward_left: bool,
}

/// Ray crossings of the contour closer than this to the ray origin are
/// ignored [cm] (drawing only): they are the contour edges through the
/// origin itself; far below any wall thickness.
const RAY_START_CM: f64 = 1e-6;
/// Upper bound of the miter factor 1 / cos(half turning angle) of the wall
/// offset at a contour corner [-] (drawing only): exact parallel wall faces
/// up to a 120 degree turn; at sharper corners (trailing edge wedge) the
/// inner corner is kept on the bisector at twice the wall thickness instead
/// of running far ahead.
const MAX_MITER_FACTOR: f64 = 2.0;

/// Offsets a contour path along its local normals into the interior
/// (offsets [cm], positive inwards): outer and inner wall side.
fn offset_path(
    curved: &CurvedPath,
    outer_offset: f64,
    inner_offset: f64,
) -> (Vec<[f64; 2]>, Vec<[f64; 2]>) {
    let path = &curved.points;
    let n = path.len();
    let sign = if curved.inward_left { 1.0 } else { -1.0 };
    // inward unit normal of the edge a -> b (None for a degenerate edge)
    let edge_normal = |a: [f64; 2], b: [f64; 2]| -> Option<[f64; 2]> {
        let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
        let length = (dx * dx + dz * dz).sqrt();
        (length > MIN_SEGMENT_LENGTH_CM).then(|| [-sign * dz / length, sign * dx / length])
    };
    // miter offset direction per point: parallel wall faces on both edges
    let normals: Vec<[f64; 2]> = (0..n)
        .map(|i| {
            let prev = if i == 0 { curved.before } else { path[i - 1] };
            let next = if i + 1 == n {
                curved.after
            } else {
                path[i + 1]
            };
            let fallback = edge_normal(path[0], path[n - 1]).unwrap_or([0.0, 0.0]);
            let n1 = edge_normal(prev, path[i]);
            let n2 = edge_normal(path[i], next);
            let (n1, n2) = match (n1, n2) {
                (Some(a), Some(b)) => (a, b),
                (Some(a), None) | (None, Some(a)) => (a, a),
                (None, None) => (fallback, fallback),
            };
            let sum = [n1[0] + n2[0], n1[1] + n2[1]];
            let sum_length = sum[0].hypot(sum[1]);
            if sum_length <= MIN_SEGMENT_LENGTH_CM {
                return n1;
            }
            // |miter| = 1 / cos(half angle) = 2 / |n1 + n2|
            let factor = (2.0 / sum_length).min(MAX_MITER_FACTOR);
            [sum[0] / sum_length * factor, sum[1] / sum_length * factor]
        })
        .collect();
    // free depth along each offset direction (in units of the direction):
    // where the exaggerated wall is thicker than the section (thin trailing
    // edge) the wall face stops at the opposite contour
    let free: Vec<f64> = path
        .iter()
        .zip(&normals)
        .map(|(p, m)| ray_to_contour(*p, *m, &curved.contour))
        .collect();
    let side = |d: f64| -> Vec<[f64; 2]> {
        path.iter()
            .zip(&normals)
            .zip(&free)
            .map(|((p, m), &limit)| {
                let d = d.min(limit);
                [p[0] + m[0] * d, p[1] + m[1] * d]
            })
            .collect()
    };
    (side(outer_offset), side(inner_offset))
}

/// Smallest ray parameter t at which `origin + t * direction` crosses the
/// closed `contour` away from the origin (infinite if none). Crossings
/// closer than [`RAY_START_CM`] belong to the edges through the origin.
fn ray_to_contour(origin: [f64; 2], direction: [f64; 2], contour: &[[f64; 2]]) -> f64 {
    let length = direction[0].hypot(direction[1]);
    if length <= MIN_SEGMENT_LENGTH_CM {
        return f64::INFINITY;
    }
    let mut nearest = f64::INFINITY;
    for w in contour.windows(2) {
        let (a, b) = (w[0], w[1]);
        let edge = [b[0] - a[0], b[1] - a[1]];
        let denominator = direction[0] * edge[1] - direction[1] * edge[0];
        if denominator.abs() <= MIN_SEGMENT_LENGTH_CM {
            continue;
        }
        let to_a = [a[0] - origin[0], a[1] - origin[1]];
        let t = (to_a[0] * edge[1] - to_a[1] * edge[0]) / denominator;
        let u = (to_a[0] * direction[1] - to_a[1] * direction[0]) / denominator;
        if (0.0..=1.0).contains(&u) && t * length > RAY_START_CM {
            nearest = nearest.min(t);
        }
    }
    nearest
}

/// Source of a drawable cross-section.
pub trait SectionSource {
    /// Cross-section at y [m] with chord `chord_m` [m];
    /// `thickness_exaggeration` = factor applied to wall thicknesses.
    fn build(
        &self,
        y: f64,
        chord_m: f64,
        thickness_exaggeration: f64,
    ) -> Result<SectionDrawing, String>;
    /// Short label for the user interface.
    fn label(&self) -> &'static str;
}

/// Preview from the card state (see module documentation).
pub struct PreviewSource<'a> {
    pub state: &'a SectionState,
}

/// Profile points [%] scaled with the chord [m] -> [cm] (% * m = cm).
pub fn scale_profile(x_percent: &[f64], z_percent: &[f64], chord_m: f64) -> Vec<[f64; 2]> {
    x_percent
        .iter()
        .zip(z_percent)
        .map(|(&x, &z)| [x * chord_m, z * chord_m])
        .collect()
}

/// Inward unit normal per contour point (contour counter-clockwise: upper
/// side forwards, lower side rearwards -> inside = left).
pub fn inward_normals(contour: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let point_count = contour.len();
    (0..point_count)
        .map(|i| {
            let prev = contour[i.saturating_sub(1)];
            let next = contour[(i + 1).min(point_count - 1)];
            let (dx, dz) = (next[0] - prev[0], next[1] - prev[1]);
            let length = (dx * dx + dz * dz).sqrt();
            if length == 0.0 {
                [0.0, 0.0]
            } else {
                [-dz / length, dx / length]
            }
        })
        .collect()
}

/// Linear interpolation between two points, t in 0..1.
fn lerp(a: [f64; 2], b: [f64; 2], t: f64) -> [f64; 2] {
    [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]
}

/// z of the contour at x on one side (index range `range`): (index of the
/// contour edge, z); None outside.
fn contour_z_at(
    contour: &[[f64; 2]],
    range: std::ops::Range<usize>,
    x: f64,
) -> Option<(usize, f64)> {
    for i in range {
        if i + 1 >= contour.len() {
            break;
        }
        let (a, b) = (contour[i], contour[i + 1]);
        if (a[0] - x) * (b[0] - x) <= 0.0 && a[0] != b[0] {
            let t = (x - a[0]) / (b[0] - a[0]);
            return Some((i, lerp(a, b, t)[1]));
        }
    }
    None
}

/// Tolerance for "point lies on the outer contour of a shell" [cm]: absorbs
/// the rounding of the scaled profile coordinates; too small misses points
/// that are on the contour, too large merges neighbouring shells.
const ON_CONTOUR_TOLERANCE_CM: f64 = 1e-6;

impl SectionSource for PreviewSource<'_> {
    fn label(&self) -> &'static str {
        tr("Vorschau – Segmentbildung noch nicht im Kern")
    }

    fn build(
        &self,
        y: f64,
        chord_m: f64,
        thickness_exaggeration: f64,
    ) -> Result<SectionDrawing, String> {
        let state = self.state;
        let profile = state
            .profile
            .as_ref()
            .ok_or(tr("kein Profil (PROF-Karte, Format 3) vor dieser Station"))?;
        if chord_m <= 0.0 {
            return Err(trf!(
                "Tiefe {chord_m} m bei y = {y} m",
                "chord {chord_m} m at y = {y} m"
            ));
        }
        let contour = scale_profile(&profile.x_percent, &profile.y_percent, chord_m);
        let nose_index = profile.leading_edge_index();
        let mut notes = Vec::new();
        // --- shells: contour walk with the EINT boundaries ---
        // segment k runs until the contour crosses its boundary in the
        // search direction of its mode (as in the computation); then
        // segment k + 1 starts. The last segment reached ends at the
        // trailing edge.
        let bounds = state.active_boundaries();
        // boundary value [cm]: x (modes 1, 2) or y (modes 3, 4), both
        // % chord + offset
        let bound_values_cm: Vec<f64> = bounds
            .iter()
            .map(|b| state.x_cm(&b.position, y, chord_m))
            .collect();
        // (EINT segment, laminate, side, outer contour)
        let mut pieces: Vec<(usize, i32, Side, Vec<[f64; 2]>)> = Vec::new();
        let mut k = 0usize; // index into bounds
        let mut current: Vec<[f64; 2]> = vec![contour[0]];
        for i in 0..contour.len().saturating_sub(1) {
            let side = if i < nose_index {
                Side::Upper
            } else {
                Side::Lower
            };
            let (a, b) = (contour[i], contour[i + 1]);
            let mut t_previous = 0.0;
            while let Some(bound) = bounds.get(k) {
                let search = bound.search();
                let axis = usize::from(search.along_y);
                let delta = b[axis] - a[axis];
                let cut = bound_values_cm[k];
                // the piece moves in the search direction and ends at or
                // beyond the boundary
                let crosses = if search.increasing {
                    delta > 0.0 && b[axis] >= cut
                } else {
                    delta < 0.0 && b[axis] <= cut
                };
                if !crosses {
                    break;
                }
                let t = ((cut - a[axis]) / delta).clamp(t_previous, 1.0);
                let split = lerp(a, b, t);
                current.push(split);
                pieces.push((
                    bound.segment,
                    bound.laminate,
                    side,
                    std::mem::take(&mut current),
                ));
                current = vec![split];
                t_previous = t;
                k += 1;
            }
            current.push(b);
        }
        if bounds.is_empty() {
            notes.push(tr("keine EINT-Abschnitte: Kontur ohne Belegung").into());
        }
        let remainder_has_length = current.windows(2).any(|w| w[0] != w[1]);
        if remainder_has_length {
            let (last_segment, last_laminate) = match bounds.get(k) {
                Some(b) => (b.segment, b.laminate),
                None => {
                    if let Some(last) = bounds.last() {
                        notes.push(trf!(
                            "Kontur nach der Grenze von EINT {} ohne Abschnitt",
                            "contour beyond the boundary of EINT {} without a segment",
                            last.segment
                        ));
                    }
                    (0, 0)
                }
            };
            pieces.push((last_segment, last_laminate, Side::Lower, current));
        }
        let contour_normals = inward_normals(&contour);
        let mut shells = Vec::new();
        for (eint_segment, laminate, side, outer) in pieces {
            // zero-length pieces: a boundary crossed at the same point as
            // the previous one
            if !outer.windows(2).any(|w| w[0] != w[1]) {
                continue;
            }
            let thickness_mm = state.laminate_thickness_mm(laminate, y);
            let offset_cm = thickness_mm / MM_PER_CM * thickness_exaggeration;
            let piece_normals = inward_normals(&outer);
            // at kinks use the normal of the complete contour
            let inner = outer
                .iter()
                .zip(&piece_normals)
                .map(|(point, piece_normal)| {
                    let normal = contour
                        .iter()
                        .position(|c| c == point)
                        .map_or(*piece_normal, |j| contour_normals[j]);
                    [
                        point[0] + normal[0] * offset_cm,
                        point[1] + normal[1] * offset_cm,
                    ]
                })
                .collect();
            shells.push(ShellPiece {
                eint_segment,
                laminate,
                side,
                thickness_mm,
                outer,
                inner,
            });
        }
        // --- webs ---
        // wall thickness at the contour point (x, z): the shell whose outer
        // contour passes there
        let wall_mm = |x: f64, z: f64| -> f64 {
            shells
                .iter()
                .find(|s| {
                    s.outer.windows(2).any(|w| {
                        let (a, b) = (w[0], w[1]);
                        (a[0] - x) * (b[0] - x) <= 0.0
                            && a[0] != b[0]
                            && (lerp(a, b, (x - a[0]) / (b[0] - a[0]))[1] - z).abs()
                                < ON_CONTOUR_TOLERANCE_CM
                    })
                })
                .map_or(0.0, |s| s.thickness_mm)
        };
        let point_count = contour.len();
        let mut webs = Vec::new();
        for web in state.active_webs() {
            let x_upper = state.x_cm(&web.upper, y, chord_m);
            let x_lower = state.x_cm(&web.lower, y, chord_m);
            let (Some((_, z_upper)), Some((_, z_lower))) = (
                contour_z_at(&contour, 0..nose_index, x_upper),
                contour_z_at(&contour, nose_index..point_count, x_lower),
            ) else {
                notes.push(trf!(
                    "STEG {}: x = {x_upper:.2}/{x_lower:.2} cm ausserhalb der Kontur",
                    "STEG {}: x = {x_upper:.2}/{x_lower:.2} cm outside the contour",
                    web.number
                ));
                continue;
            };
            let top = [
                x_upper,
                z_upper - wall_mm(x_upper, z_upper) / MM_PER_CM * thickness_exaggeration,
            ];
            let bottom = [
                x_lower,
                z_lower + wall_mm(x_lower, z_lower) / MM_PER_CM * thickness_exaggeration,
            ];
            webs.push(WebPiece {
                number: web.number,
                laminate: web.laminate,
                thickness_mm: state.laminate_thickness_mm(web.laminate, y),
                top,
                bottom,
            });
        }
        // --- cells: between nose, webs and trailing edge ---
        let mut walls: Vec<f64> = webs
            .iter()
            .map(|w| 0.5 * (w.top[0] + w.bottom[0]))
            .collect();
        walls.sort_by(f64::total_cmp);
        let mut edges = vec![0.0];
        edges.extend(walls);
        edges.push(CM_PER_M * chord_m);
        let cells = edges
            .windows(2)
            .enumerate()
            .filter_map(|(i, e)| {
                let x_mid = 0.5 * (e[0] + e[1]);
                let z_upper = contour_z_at(&contour, 0..nose_index, x_mid)?.1;
                let z_lower = contour_z_at(&contour, nose_index..point_count, x_mid)?.1;
                Some(CellLabel {
                    number: i + 1,
                    position: [x_mid, 0.5 * (z_upper + z_lower)],
                })
            })
            .collect();
        Ok(SectionDrawing {
            y_m: y,
            chord_m,
            profile: profile.name.clone(),
            contour,
            shells,
            webs,
            cells,
            thickness_exaggeration,
            preview: true,
            notes,
            ..Default::default()
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mulabit_core::input::structure::*;
    use mulabit_core::input::SpanPoint;
    use mulabit_core::tolerance::{FLOAT_EXACT, ROUNDING_NOISE};

    #[test]
    fn curved_skin_follows_the_contour() {
        // circle r = 10 cm, 37 points from phi = 0 counter-clockwise
        let contour: Vec<[f64; 2]> = (0..37)
            .map(|i| {
                let phi = i as f64 * std::f64::consts::TAU / 36.0;
                [10.0 * phi.cos(), 10.0 * phi.sin()]
            })
            .collect();
        // the offset polygon of 36 chords lies between the circle r = 9 cm
        // and its chords: sagitta 9 (1 - cos 5 deg) = 0.034 cm [cm]
        const POLYGON_SAGITTA_CM: f64 = 0.05;
        let inside_by_1cm = |side: &[[f64; 2]]| {
            side.iter()
                .all(|p| ((p[0] * p[0] + p[1] * p[1]).sqrt() - 9.0).abs() < POLYGON_SAGITTA_CM)
        };
        let quarter = std::f64::consts::FRAC_PI_2 * 10.0;
        for reversed in [false, true] {
            let contour: Vec<[f64; 2]> = if reversed {
                contour.iter().rev().copied().collect()
            } else {
                contour.clone()
            };
            let path = skin_contour_path(&contour, [10.0, 0.0], [0.0, 10.0], quarter, 0.0).unwrap();
            let (outer, inner) = offset_path(&path, 0.0, 1.0);
            assert_eq!(outer.len(), inner.len());
            assert!(inside_by_1cm(&inner), "{inner:?}");
            let points = &path.points;
            let same = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).hypot(p[1] - q[1]) < 1e-9;
            assert!(same(points[0], [10.0, 0.0]) && same(*points.last().unwrap(), [0.0, 10.0]));
            assert!(points.len() >= 9, "{}", points.len());
            assert!(points.iter().all(|p| p[0] >= -1e-9 && p[1] >= -1e-9));
            // the long way round (three quarters)
            let path =
                skin_contour_path(&contour, [10.0, 0.0], [0.0, 10.0], 3.0 * quarter, 0.0).unwrap();
            assert!(inside_by_1cm(&offset_path(&path, 0.0, 1.0).1));
            assert!(path.points.iter().any(|p| p[1] < -5.0));
        }
        // straight segment (arc = chord) and end point off the contour: chord
        assert!(skin_contour_path(&contour, [10.0, 0.0], [0.0, 10.0], 14.15, 0.0).is_none());
        // the same length on the reference line of a 1 cm wall: a skin
        assert!(skin_contour_path(&contour, [10.0, 0.0], [0.0, 10.0], 14.15, 1.0).is_some());
        assert!(skin_contour_path(&contour, [5.0, 0.0], [0.0, 10.0], quarter, 0.0).is_none());
    }

    /// Distance below which a drawn wall point counts as on the contour [cm]:
    /// outer skin faces and inner faces stopped at the opposite contour lie
    /// on the contour polyline, so only rounding remains.
    const ON_CONTOUR_CM: f64 = 1e-6;
    /// Relative tolerance of the drawn wall thickness [-]: the miter offset
    /// keeps the wall faces parallel; the observed 5e-5 come from contour
    /// points closer than the minimum path step to a segment end, which
    /// are dropped from the path.
    const WALL_TOLERANCE: f64 = 1e-3;
    /// Largest distance a drawn wall point may lie outside the contour in
    /// the sweep over the public decks [cm]: the skin faces run on the
    /// contour polyline itself, so only rounding remains.
    const OUTSIDE_TOLERANCE_CM: f64 = 1e-6;

    /// Even-odd point-in-polygon test (closed polygon).
    fn inside(point: [f64; 2], polygon: &[[f64; 2]]) -> bool {
        let mut result = false;
        let n = polygon.len();
        for i in 0..n {
            let (a, b) = (polygon[i], polygon[(i + 1) % n]);
            if (a[1] > point[1]) != (b[1] > point[1])
                && point[0] < a[0] + (point[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0])
            {
                result = !result;
            }
        }
        result
    }

    /// Largest distance of a drawn wall point outside the contour [cm].
    fn largest_protrusion(drawing: &SectionDrawing) -> f64 {
        drawing
            .segments
            .iter()
            .filter(|g| !g.connector)
            .flat_map(|g| g.outer.iter().chain(&g.inner))
            .filter(|p| !inside(**p, &drawing.contour))
            .map(|p| distance_to_polyline(*p, &drawing.contour))
            .fold(0.0, f64::max)
    }

    fn deck_sections(raw: Vec<u8>) -> (Vec<SectionStation>, SectionState) {
        let decoded = crate::encoding::decode_dat(&raw);
        let (structure, _) = read(&crate::deck::Deck::parse(&decoded.text));
        let results = mulabit_core::aero::cards::run_bytes(raw, &Default::default());
        let state = structure
            .strt_cards
            .first()
            .map(|card| card.state.clone())
            .unwrap_or_default();
        (results.sections, state)
    }

    fn legacy_dir() -> std::path::PathBuf {
        std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/legacy")
    }

    fn legacy_project() -> mulabit_core::project::Built {
        let text = std::fs::read_to_string(legacy_dir().join("LEGACY_PROJECT.json")).unwrap();
        let project = mulabit_core::project::from_json(&text).unwrap();
        mulabit_core::project::build(&project, "LEGACY_PROJECT.json").unwrap()
    }

    /// Legacy wing root (deck and project): every skin segment (EINT
    /// laminates 1-4) is drawn with its outer face on the profile contour
    /// and its inner face inside, thickness * exaggeration away; the webs
    /// (STEG laminates 5, 6) are centred on their line.
    #[test]
    fn legacy_root_skins_lie_inside_the_contour() {
        let project = legacy_project();
        let wing = project
            .decks
            .iter()
            .find(|d| d.kind == mulabit_core::project::build::ComponentKind::Wing)
            .unwrap();
        let project_dat = mulabit_core::input::json::to_dat(&wing.document).unwrap();
        let decks = [
            std::fs::read(legacy_dir().join("LEGACY.DAT")).unwrap(),
            project_dat,
        ];
        for raw in decks {
            let (sections, state) = deck_sections(raw);
            for exaggeration in [1.0, 4.0] {
                let drawing = CoreSource {
                    station: &sections[0],
                    state: &state,
                }
                .build(0.0, 0.0, exaggeration)
                .unwrap();
                let contour = &drawing.contour;
                let (mut skins, mut webs) = (0, 0);
                for g in drawing.segments.iter().filter(|g| !g.connector) {
                    let wall = g.thickness_cm * exaggeration;
                    if (1..=4).contains(&g.laminate) {
                        skins += 1;
                        for p in &g.outer {
                            let d = distance_to_polyline(*p, contour);
                            assert!(d < ON_CONTOUR_CM, "skin {} outer {p:?}: {d}", g.index);
                        }
                        // inner face: inside, one wall from the outer face,
                        // or stopped at the opposite contour where the
                        // section is thinner (trailing edge); at x4 the wall
                        // exceeds the nose radius, where another part of the
                        // outer face comes closer than one wall
                        for p in &g.inner {
                            let to_contour = distance_to_polyline(*p, contour);
                            let on_contour = to_contour < ON_CONTOUR_CM;
                            assert!(inside(*p, contour) || on_contour, "skin {} {p:?}", g.index);
                            let d = distance_to_polyline(*p, &g.outer);
                            assert!(d < wall * MAX_MITER_FACTOR + ON_CONTOUR_CM, "{d} {wall}");
                        }
                        for p in &g.inner[1..g.inner.len() - 1] {
                            let d = distance_to_polyline(*p, &g.outer);
                            let clamped = distance_to_polyline(*p, contour) < ON_CONTOUR_CM;
                            assert!(
                                clamped
                                    || (d < wall * (1.0 + WALL_TOLERANCE)
                                        && (exaggeration > 1.0
                                            || d > wall * (1.0 - WALL_TOLERANCE))),
                                "skin {} {p:?}: {d} {wall}",
                                g.index
                            );
                        }
                    } else {
                        webs += 1;
                        assert!([5, 6].contains(&g.laminate), "{}", g.laminate);
                        for (o, i) in g.outer.iter().zip(&g.inner) {
                            let centre = [0.5 * (o[0] + i[0]), 0.5 * (o[1] + i[1])];
                            let width = (o[0] - i[0]).hypot(o[1] - i[1]);
                            assert!((width - wall).abs() < ROUNDING_NOISE);
                            assert!(
                                (centre[0] - g.start_cm[0]).abs() < ROUNDING_NOISE,
                                "vertical web centred: {centre:?}"
                            );
                        }
                    }
                }
                assert_eq!((skins, webs), (12, 4));
                assert!(largest_protrusion(&drawing) < OUTSIDE_TOLERANCE_CM);
            }
        }
    }

    /// No drawn wall leaves the contour in any public deck: wing, tails,
    /// fuselage (RUMP) decks, the project decks and the control surface
    /// sections, at true thickness and at the default exaggeration.
    #[test]
    fn walls_stay_inside_the_contour_in_the_public_decks() {
        let check = |label: &str, station: &SectionStation, state: &SectionState| {
            for exaggeration in [1.0, 4.0] {
                let Ok(drawing) = (CoreSource { station, state }).build(0.0, 0.0, exaggeration)
                else {
                    return;
                };
                let protrusion = largest_protrusion(&drawing);
                assert!(
                    protrusion < OUTSIDE_TOLERANCE_CM,
                    "{label} y {} x{exaggeration}: {protrusion}",
                    station.input.y_m
                );
            }
        };
        let mut count = 0;
        for entry in std::fs::read_dir(legacy_dir()).unwrap() {
            let path = entry.unwrap().path();
            if path.extension().is_some_and(|e| e == "DAT") {
                let (sections, state) = deck_sections(std::fs::read(&path).unwrap());
                for station in &sections {
                    check(&path.display().to_string(), station, &state);
                    count += 1;
                }
            }
        }
        let project = legacy_project();
        for deck in &project.decks {
            let dat = mulabit_core::input::json::to_dat(&deck.document).unwrap();
            let (sections, state) = deck_sections(dat);
            for station in &sections {
                check(&deck.deck_name, station, &state);
                count += 1;
            }
        }
        let empty = SectionState::default();
        for surface in &project.surfaces {
            for station in &surface.sections {
                check(&surface.name, station, &empty);
                count += 1;
            }
        }
        assert!(count > 50, "{count}");
    }

    /// Diamond profile: (100,0) -> (50,10) -> (0,0) -> (50,-10) -> (100,0)
    fn state() -> SectionState {
        let mut state = SectionState {
            profile: Some(Profile {
                name: "R".into(),
                x_percent: vec![100.0, 50.0, 0.0, 50.0, 100.0],
                y_percent: vec![0.0, 10.0, 0.0, -10.0, 0.0],
                angle_rad: vec![0.0; 5],
                line: 0,
            }),
            ..Default::default()
        };
        state.livt_tables.push(LivtTable {
            number: 1,
            points: vec![
                SpanPoint {
                    y_m: 0.0,
                    value: 20.0,
                },
                SpanPoint {
                    y_m: 10.0,
                    value: 10.0,
                },
            ],
            line: 0,
            comment: String::new(),
        });
        let laminate = |number, thickness_mm| Laminate {
            number,
            layers: vec![Layer {
                material: 1,
                thickness: LayerThickness::Mm(thickness_mm),
            }],
            line: 0,
            comment: String::new(),
        };
        state.laminates.insert(1, laminate(1, 1.0));
        state.laminates.insert(2, laminate(2, 2.0));
        let boundary = |segment, laminate, mode: f64, side, percent_chord, offset| Boundary {
            segment,
            laminate,
            mode,
            side,
            position: ChordPosition {
                percent_chord,
                offset,
            },
            line: 0,
        };
        // upper side up to LIVT 1 (x = 20 cm at y=0) laminate 1, then to lower 50 % laminate 2, rest 1
        state.eint_segments.insert(
            1,
            boundary(
                1,
                1,
                -1.0,
                Side::Upper,
                0.0,
                XOffset::Livt {
                    table: 1,
                    negate: false,
                },
            ),
        );
        state
            .eint_segments
            .insert(2, boundary(2, 2, -2.0, Side::Lower, 50.0, XOffset::Cm(0.0)));
        state
            .eint_segments
            .insert(3, boundary(3, 1, 2.0, Side::Lower, 100.0, XOffset::Cm(0.0)));
        state.webs.insert(
            1,
            Web {
                number: 1,
                laminate: 2,
                upper: ChordPosition {
                    percent_chord: 25.0,
                    offset: XOffset::Cm(0.0),
                },
                lower: ChordPosition {
                    percent_chord: 25.0,
                    offset: XOffset::Cm(0.0),
                },
                line: 0,
            },
        );
        state.web_count = 1;
        state
    }

    #[test]
    fn profile_scaling() {
        let contour = scale_profile(&[100.0, 0.0], &[0.0, -2.0], 1.5);
        assert_eq!(contour, vec![[150.0, 0.0], [0.0, -3.0]]);
    }

    #[test]
    fn normals_point_inward() {
        let contour = scale_profile(
            &[100.0, 50.0, 0.0, 50.0, 100.0],
            &[0.0, 10.0, 0.0, -10.0, 0.0],
            1.0,
        );
        let normals = inward_normals(&contour);
        assert!(
            normals[1][1] < 0.0,
            "upper side points down: {:?}",
            normals[1]
        );
        assert!(
            normals[3][1] > 0.0,
            "lower side points up: {:?}",
            normals[3]
        );
        assert!(
            normals[2][0] > 0.0,
            "nose points rearwards: {:?}",
            normals[2]
        );
    }

    #[test]
    fn preview_segments() {
        let state = state();
        let drawing = PreviewSource { state: &state }
            .build(0.0, 1.0, 1.0)
            .unwrap();
        assert!(drawing.preview);
        assert_eq!(drawing.shells.len(), 3, "{:?}", drawing.notes);
        // segment 1: upper side from the trailing edge (100) to x = 20 cm
        let (x_min, x_max) = drawing.shells[0].x_range();
        assert!((x_min - 20.0).abs() < ROUNDING_NOISE && (x_max - 100.0).abs() < ROUNDING_NOISE);
        assert_eq!(drawing.shells[0].laminate, 1);
        assert_eq!(drawing.shells[1].laminate, 2);
        assert_eq!(drawing.shells[1].thickness_mm, 2.0);
        let (x_min, x_max) = drawing.shells[1].x_range();
        assert!((x_min - 0.0).abs() < ROUNDING_NOISE && (x_max - 50.0).abs() < ROUNDING_NOISE);
        assert_eq!(drawing.shells[2].x_range(), (50.0, 100.0));
        // inner contour 1 mm = 0.1 cm inwards
        let outer = drawing.shells[2].outer[0];
        let inner = drawing.shells[2].inner[0];
        assert!(inner[1] > outer[1]);
        // web at 25 cm, between the inner skins
        assert_eq!(drawing.webs.len(), 1);
        let web = &drawing.webs[0];
        assert!((web.top[0] - 25.0).abs() < FLOAT_EXACT);
        assert!(
            (web.top[1] - (5.0 - 0.1)).abs() < FLOAT_EXACT,
            "{:?}",
            web.top
        );
        assert!(
            (web.bottom[1] - (-5.0 + 0.2)).abs() < FLOAT_EXACT,
            "{:?}",
            web.bottom
        );
        // two cells
        assert_eq!(drawing.cells.len(), 2);
        assert!(drawing.cells[0].position[0] < 25.0 && drawing.cells[1].position[0] > 25.0);
        // LIVT at y = 5: boundary at 15 cm
        let drawing_y5 = PreviewSource { state: &state }
            .build(5.0, 1.0, 1.0)
            .unwrap();
        assert!((drawing_y5.shells[0].x_range().0 - 15.0).abs() < ROUNDING_NOISE);
    }

    /// The search modes of the computation (Legacy-like EINT 1 1 3 2 2):
    /// x decreasing on the upper side, y decreasing around the nose, x
    /// increasing on the lower side; a stale segment beyond the trailing
    /// edge stays unused.
    #[test]
    fn preview_follows_the_search_modes() {
        let mut state = state();
        let boundary = |segment, laminate, mode: f64, percent_chord| Boundary {
            segment,
            laminate,
            mode,
            side: if mode == 1.0 {
                Side::Upper
            } else {
                Side::Lower
            },
            position: ChordPosition {
                percent_chord,
                offset: XOffset::Cm(0.0),
            },
            line: 0,
        };
        state.eint_segments.clear();
        for (k, laminate, mode, percent) in [
            (1, 1, 1.0, 60.0),
            (2, 2, 1.0, 30.0),
            (3, 1, 3.0, 0.0),
            (4, 2, 2.0, 30.0),
            (5, 1, 2.0, 100.0),
            (6, 2, 2.0, 50.0),
        ] {
            state
                .eint_segments
                .insert(k, boundary(k, laminate, mode, percent));
        }
        assert_eq!(state.active_boundaries().len(), 6);
        let drawing = PreviewSource { state: &state }
            .build(0.0, 1.0, 1.0)
            .unwrap();
        let segments: Vec<usize> = drawing.shells.iter().map(|s| s.eint_segment).collect();
        assert_eq!(segments, [1, 2, 3, 4, 5], "{:?}", drawing.notes);
        let ranges: Vec<(f64, f64)> = drawing.shells.iter().map(|s| s.x_range()).collect();
        let expected = [
            (60.0, 100.0),
            (30.0, 60.0),
            (0.0, 30.0),
            (0.0, 30.0),
            (30.0, 100.0),
        ];
        for (range, expected) in ranges.iter().zip(expected) {
            assert!(
                (range.0 - expected.0).abs() < ROUNDING_NOISE
                    && (range.1 - expected.1).abs() < ROUNDING_NOISE,
                "{ranges:?}"
            );
        }
        assert!(drawing.notes.is_empty(), "{:?}", drawing.notes);
    }

    #[test]
    fn exaggeration_scales_thickness() {
        let state = state();
        let drawing = PreviewSource { state: &state }
            .build(0.0, 1.0, 10.0)
            .unwrap();
        let web = &drawing.webs[0];
        assert!((web.top[1] - (5.0 - 1.0)).abs() < FLOAT_EXACT);
        let quad = web.quad(10.0);
        assert!((quad[1][0] - quad[0][0] - 2.0).abs() < FLOAT_EXACT);
    }

    #[test]
    fn no_profile_is_error() {
        let state = SectionState::default();
        assert!(PreviewSource { state: &state }
            .build(0.0, 1.0, 1.0)
            .is_err());
    }
}

#[cfg(all(test, proprietary_tests))]
#[path = "proprietary_tests/section.rs"]
mod proprietary_tests;
