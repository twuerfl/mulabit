//! Cross-section after the contour walk: neutral axis, shear flow (open
//! section + Bredt multi-cell closure), torsion, stresses per segment,
//! utilization per load case, DESIGN LOADCASE table, CHECK Q. NOTES.md §11.
//!
//! Notation: xs, ys = E-weighted centroid [cm]; exx = SUM EA (x-xs)^2,
//! eyy = SUM EA (y-ys)^2, exy = SUM EA (x-xs)(y-ys) [N cm^2],
//! det = eyy exx - exy^2; MX, MZ = bending moments [N m], Q, QH = vertical /
//! horizontal shear force [N], MT = torsion moment [N m].
//!
//! Extreme fibres: [`fibre_stress`], printed only in the `OLD SUMMARY`; not
//! ported: the x position of the extreme fibres (plot only). The `*T`
//! printout uses the values of [`TorsionDetail`] and [`Segment`]
//! ([`super::listing::torsion_block`]).

use super::contour_integral::{FlowIntegrals, OPENING_LAMINATE};
use super::contour_walk::{StreamRecord, WalkError, WalkResult};
use super::station_input::{CutoutBay, SectionMode, StationInput};
use super::tables::{nint, SectionTables};
use super::window_bay::{Chord, WindowBay, WindowBaySolution};
use crate::consts::{CM_PER_M, KG_PER_M_PER_G_PER_CM, MM_PER_CM, RAD_TO_DEG};
use crate::params::NumParams;

/// Bredt torsion scale [cm/m]: MT [N m] -> [N cm] (x 100) combined with
/// Bredt's T = 2 SUM A q (/ 2); the original's factor 50. Exact, not a tuning value.
pub const BREDT_TORSION_FACTOR: f64 = CM_PER_M / 2.0;
/// Segment rows per station [rows]: table size of the original (more ->
/// STOP); the port computes on and sets
/// [`StressReport::limit_exceeded`].
pub const MAX_SEGMENT_ROWS: usize = 60;
/// Different design load cases per station [entries]: table size of the
/// original (more -> STOP); the port keeps the entry and sets
/// [`StressReport::limit_exceeded`].
pub const MAX_DESIGN_LOAD_CASES: usize = 10;

/// Shear-flow integrals of the snapshot slots, column by column: one
/// vector per field of [`FlowIntegrals`] (same names), indexed by the
/// snapshot slot (1-based, index 0 unused). The combination and
/// reordering below works on whole columns.
struct FlowColumns {
    ea_y_over_gt: Vec<f64>,
    ea_x_over_gt: Vec<f64>,
    ea_over_gt: Vec<f64>,
    ds_over_gt: Vec<f64>,
    ea_y_arm: Vec<f64>,
    ea_x_arm: Vec<f64>,
    ea_arm: Vec<f64>,
    arm: Vec<f64>,
    ea_y_dy: Vec<f64>,
    ea_x_dy: Vec<f64>,
    ea_dy: Vec<f64>,
    dy: Vec<f64>,
    ea_y_dx: Vec<f64>,
    ea_x_dx: Vec<f64>,
    ea_dx: Vec<f64>,
    dx: Vec<f64>,
    ea_y: Vec<f64>,
    ea_x: Vec<f64>,
    ea: Vec<f64>,
    ea_y_ea_y_over_gt: Vec<f64>,
    ea_y_ea_x_over_gt: Vec<f64>,
    ea_y_ea_over_gt: Vec<f64>,
    ea_x_ea_x_over_gt: Vec<f64>,
    ea_x_ea_over_gt: Vec<f64>,
    ea_ea_over_gt: Vec<f64>,
}

impl FlowColumns {
    /// Columns of `slots + 1` entries from the walk's snapshots (slot 0 and
    /// slots without snapshot stay 0).
    fn from_snapshots(snapshots: &[FlowIntegrals], slots: usize) -> Self {
        let column = |field: fn(&FlowIntegrals) -> f64| {
            let mut values = vec![0.0; slots + 1];
            for (slot, snapshot) in snapshots.iter().enumerate().skip(1) {
                values[slot] = field(snapshot);
            }
            values
        };
        FlowColumns {
            ea_y_over_gt: column(|s| s.ea_y_over_gt),
            ea_x_over_gt: column(|s| s.ea_x_over_gt),
            ea_over_gt: column(|s| s.ea_over_gt),
            ds_over_gt: column(|s| s.ds_over_gt),
            ea_y_arm: column(|s| s.ea_y_arm),
            ea_x_arm: column(|s| s.ea_x_arm),
            ea_arm: column(|s| s.ea_arm),
            arm: column(|s| s.arm),
            ea_y_dy: column(|s| s.ea_y_dy),
            ea_x_dy: column(|s| s.ea_x_dy),
            ea_dy: column(|s| s.ea_dy),
            dy: column(|s| s.dy),
            ea_y_dx: column(|s| s.ea_y_dx),
            ea_x_dx: column(|s| s.ea_x_dx),
            ea_dx: column(|s| s.ea_dx),
            dx: column(|s| s.dx),
            ea_y: column(|s| s.ea_y),
            ea_x: column(|s| s.ea_x),
            ea: column(|s| s.ea),
            ea_y_ea_y_over_gt: column(|s| s.ea_y_ea_y_over_gt),
            ea_y_ea_x_over_gt: column(|s| s.ea_y_ea_x_over_gt),
            ea_y_ea_over_gt: column(|s| s.ea_y_ea_over_gt),
            ea_x_ea_x_over_gt: column(|s| s.ea_x_ea_x_over_gt),
            ea_x_ea_over_gt: column(|s| s.ea_x_ea_over_gt),
            ea_ea_over_gt: column(|s| s.ea_ea_over_gt),
        }
    }

    /// The final piece of the walk (integrals `last`, still running)
    /// continues slot 1: shift the static moments of slot 1 by the end
    /// values of `last` and add its integrals (sections with webs).
    fn continue_first_slot(&mut self, last: &FlowIntegrals) {
        // second moments first: they need the unshifted first moments
        let shift = [last.ea_y, last.ea_x, last.ea];
        let first = [
            self.ea_y_over_gt[1],
            self.ea_x_over_gt[1],
            self.ea_over_gt[1],
        ];
        let compliance = self.ds_over_gt[1];
        let shifted = |i: usize, j: usize, own: f64, of_last: f64| {
            own + shift[i] * first[j]
                + first[i] * shift[j]
                + shift[i] * shift[j] * compliance
                + of_last
        };
        self.ea_y_ea_y_over_gt[1] =
            shifted(0, 0, self.ea_y_ea_y_over_gt[1], last.ea_y_ea_y_over_gt);
        self.ea_y_ea_x_over_gt[1] =
            shifted(0, 1, self.ea_y_ea_x_over_gt[1], last.ea_y_ea_x_over_gt);
        self.ea_y_ea_over_gt[1] = shifted(0, 2, self.ea_y_ea_over_gt[1], last.ea_y_ea_over_gt);
        self.ea_x_ea_x_over_gt[1] =
            shifted(1, 1, self.ea_x_ea_x_over_gt[1], last.ea_x_ea_x_over_gt);
        self.ea_x_ea_over_gt[1] = shifted(1, 2, self.ea_x_ea_over_gt[1], last.ea_x_ea_over_gt);
        self.ea_ea_over_gt[1] = shifted(2, 2, self.ea_ea_over_gt[1], last.ea_ea_over_gt);
        self.ea_y_over_gt[1] =
            self.ds_over_gt[1] * last.ea_y + self.ea_y_over_gt[1] + last.ea_y_over_gt;
        self.ea_x_over_gt[1] =
            self.ds_over_gt[1] * last.ea_x + self.ea_x_over_gt[1] + last.ea_x_over_gt;
        self.ea_over_gt[1] = self.ds_over_gt[1] * last.ea + self.ea_over_gt[1] + last.ea_over_gt;
        self.ds_over_gt[1] += last.ds_over_gt;
        self.ea_y_arm[1] = self.arm[1] * last.ea_y + self.ea_y_arm[1] + last.ea_y_arm;
        self.ea_x_arm[1] = self.arm[1] * last.ea_x + self.ea_x_arm[1] + last.ea_x_arm;
        self.ea_arm[1] = self.arm[1] * last.ea + self.ea_arm[1] + last.ea_arm;
        self.arm[1] += last.arm;
        self.ea_y_dy[1] = self.dy[1] * last.ea_y + self.ea_y_dy[1] + last.ea_y_dy;
        self.ea_x_dy[1] = self.dy[1] * last.ea_x + self.ea_x_dy[1] + last.ea_x_dy;
        self.ea_dy[1] = self.dy[1] * last.ea + self.ea_dy[1] + last.ea_dy;
        self.dy[1] += last.dy;
        self.ea_y_dx[1] = self.dx[1] * last.ea_y + self.ea_y_dx[1] + last.ea_y_dx;
        self.ea_x_dx[1] = self.dx[1] * last.ea_x + self.ea_x_dx[1] + last.ea_x_dx;
        self.ea_dx[1] = self.dx[1] * last.ea + self.ea_dx[1] + last.ea_dx;
        self.dx[1] += last.dx;
        self.ea_y[1] += last.ea_y;
        self.ea_x[1] += last.ea_x;
        self.ea[1] += last.ea;
    }

    /// Open-section flow of the load with the coefficients `coefs`: the
    /// static-moment columns combined into the flow (times -det) and all
    /// columns reordered into zone order.
    fn open_flow(&self, web_count: usize, coefs: FlowCoefficients) -> OpenFlow {
        let combine = |target: &[f64], ea_x_col: &[f64], ea_col: &[f64]| {
            let mut column = target.to_vec();
            combine_and_reorder(
                web_count,
                &mut column,
                ea_x_col,
                ea_col,
                coefs.y,
                coefs.x,
                coefs.constant,
            );
            column
        };
        let reorder = |column: &[f64]| {
            let mut out = column.to_vec();
            combine_and_reorder(web_count, &mut out, column, column, 1.0, 0.0, 0.0);
            out
        };
        // INT (c . S)^2 / (G t) per slot, c = (c_y, -c_x, -c_0)
        let c = [coefs.y, -coefs.x, -coefs.constant];
        let squared: Vec<f64> = (0..self.ea_y.len())
            .map(|i| {
                let m = [
                    [
                        self.ea_y_ea_y_over_gt[i],
                        self.ea_y_ea_x_over_gt[i],
                        self.ea_y_ea_over_gt[i],
                    ],
                    [
                        self.ea_y_ea_x_over_gt[i],
                        self.ea_x_ea_x_over_gt[i],
                        self.ea_x_ea_over_gt[i],
                    ],
                    [
                        self.ea_y_ea_over_gt[i],
                        self.ea_x_ea_over_gt[i],
                        self.ea_ea_over_gt[i],
                    ],
                ];
                (0..3)
                    .map(|a| (0..3).map(|b| c[a] * m[a][b] * c[b]).sum::<f64>())
                    .sum()
            })
            .collect();
        OpenFlow {
            over_gt: combine(&self.ea_y_over_gt, &self.ea_x_over_gt, &self.ea_over_gt),
            arm_moment: combine(&self.ea_y_arm, &self.ea_x_arm, &self.ea_arm),
            force_y: combine(&self.ea_y_dy, &self.ea_x_dy, &self.ea_dy),
            force_x: combine(&self.ea_y_dx, &self.ea_x_dx, &self.ea_dx),
            ds_over_gt: reorder(&self.ds_over_gt),
            arm: reorder(&self.arm),
            dy: reorder(&self.dy),
            dx: reorder(&self.dx),
            end: combine(&self.ea_y, &self.ea_x, &self.ea),
            squared_over_gt: reorder(&squared),
        }
    }
}

/// Unit shear forces (Q, QH) [N] for the transverse shear stiffness:
/// vertical (along the section y axis) and horizontal (along x).
const UNIT_SHEAR_FORCES: [(f64, f64); 2] = [(1.0, 0.0), (0.0, 1.0)];

/// Bending stiffnesses about the centroid and the centroid (notation of
/// the module doc).
#[derive(Clone, Copy, Debug)]
struct BendingStiffness {
    exx: f64,
    eyy: f64,
    exy: f64,
    xs: f64,
    ys: f64,
}

impl BendingStiffness {
    /// Coefficients of the open-section flow of the shear forces Q, QH.
    fn flow_coefficients(&self, q: f64, qh: f64) -> FlowCoefficients {
        let BendingStiffness {
            exx,
            eyy,
            exy,
            xs,
            ys,
        } = *self;
        FlowCoefficients {
            y: exx * q - exy * qh,
            x: -(eyy * qh) + exy * q,
            constant: (ys * exx - xs * exy) * q - (ys * exy - xs * eyy) * qh,
        }
    }
}

/// Open-section shear flow q(s) = (ea_y c_y - ea_x c_x - ea c_0) (-1/det).
#[derive(Clone, Copy, Debug)]
struct FlowCoefficients {
    y: f64,
    x: f64,
    constant: f64,
}

/// Open-section flow integrals of one load per zone (index 1..), the flow
/// terms times -det: INT q/(G t), INT q r, INT q dy, INT q dx, the flow at
/// the zone end, INT q^2/(G t) (times det^2), and the geometric integrals
/// INT ds/(G t), INT r, INT dy, INT dx.
struct OpenFlow {
    over_gt: Vec<f64>,
    arm_moment: Vec<f64>,
    force_y: Vec<f64>,
    force_x: Vec<f64>,
    ds_over_gt: Vec<f64>,
    arm: Vec<f64>,
    dy: Vec<f64>,
    dx: Vec<f64>,
    end: Vec<f64>,
    squared_over_gt: Vec<f64>,
}

/// Resultants of an open flow: right-hand sides of the cell equations
/// (index 1..), moment about the origin and the force components.
struct OpenResultants {
    cell_rhs: Vec<f64>,
    moment: f64,
    q: f64,
    qh: f64,
}

impl OpenFlow {
    fn resultants(&self, web_count: usize, neg_inv_det: f64) -> OpenResultants {
        let cell_count = web_count + 1;
        let (open_over_gt, ds_over_gt, open_arm, arm, open_dy, dy, open_dx, dx, open_end) = (
            &self.over_gt,
            &self.ds_over_gt,
            &self.arm_moment,
            &self.arm,
            &self.force_y,
            &self.dy,
            &self.force_x,
            &self.dx,
            &self.end,
        );
        // open shear flow -> cell right-hand sides, force and moment check
        let mut cell_shear_rhs = vec![0.0; cell_count + 1];
        let (mut flow_moment, q_int, qh_int);
        if web_count == 0 {
            cell_shear_rhs[1] = -(open_over_gt[1] * neg_inv_det);
            flow_moment = open_arm[1] * neg_inv_det;
            q_int = open_dy[1] * neg_inv_det;
            qh_int = open_dx[1] * neg_inv_det;
        } else {
            let mut carry = open_end[1] * ds_over_gt[2] + open_over_gt[2];
            cell_shear_rhs[1] = -((carry + open_over_gt[1]) * neg_inv_det);
            flow_moment = (open_end[1] * arm[2] + open_arm[1] + open_arm[2]) * neg_inv_det;
            let mut q_sum = open_end[1] * dy[2] + open_dy[1] + open_dy[2];
            let mut qh_sum = open_end[1] * dx[2] + open_dx[1] + open_dx[2];
            for cell in 2..=web_count {
                let (ia, ib, ic) = (3 * cell - 3, 3 * cell - 2, 3 * cell - 1);
                let cell_over_gt = open_over_gt[ia] + open_over_gt[ic] - carry;
                carry = open_end[ia] * ds_over_gt[ib] + open_over_gt[ib];
                let mut flow_sum = open_end[ia] + open_end[ib];
                for j in ia + 3..=3 * web_count {
                    flow_sum += open_end[j];
                }
                flow_moment += (open_end[ia] * arm[ib]
                    + arm[ic] * flow_sum
                    + open_arm[ia]
                    + open_arm[ib]
                    + open_arm[ic])
                    * neg_inv_det;
                q_sum += open_end[ia] * dy[ib]
                    + dy[ic] * flow_sum
                    + open_dy[ia]
                    + open_dy[ib]
                    + open_dy[ic];
                qh_sum += open_end[ia] * dx[ib]
                    + dx[ic] * flow_sum
                    + open_dx[ia]
                    + open_dx[ib]
                    + open_dx[ic];
                cell_shear_rhs[cell] =
                    -((ds_over_gt[ic] * flow_sum + cell_over_gt + carry) * neg_inv_det);
            }
            cell_shear_rhs[cell_count] = (carry - open_over_gt[3 * web_count]) * neg_inv_det;
            flow_moment += open_arm[3 * web_count] * neg_inv_det;
            q_int = (open_dy[3 * web_count] + q_sum) * neg_inv_det;
            qh_int = (open_dx[3 * web_count] + qh_sum) * neg_inv_det;
        }
        OpenResultants {
            cell_rhs: cell_shear_rhs,
            moment: flow_moment,
            q: q_int,
            qh: qh_int,
        }
    }
}

/// Start of a zone in the segment stream: zone number, its cell and the
/// first zone of that cell.
#[derive(Clone, Copy, Debug)]
struct ZoneStart {
    zone: usize,
    cell: usize,
    cell_first_zone: usize,
}

/// The zones of the stream in stream order (same traversal as the segment
/// table of [`section_stress`]).
fn zone_layout(stream: &[f64], tab: &SectionTables, cell_count: usize) -> Vec<ZoneStart> {
    let (mut pos, mut cell, mut zone, mut cell_first_zone) = (0usize, 0usize, 0usize, 0usize);
    let mut last_group_end = false;
    let mut zones = Vec::new();
    loop {
        let prev_group_end = last_group_end;
        let item = next_item(stream, &mut pos, tab);
        last_group_end = matches!(item, StreamItem::Segment(g) if g.group_end);
        let new_zone = match item {
            StreamItem::NeighbourRef { .. } => continue,
            StreamItem::Cell { .. } => {
                cell += 1;
                if cell > cell_count {
                    break;
                }
                cell_first_zone = zone + 1;
                true
            }
            StreamItem::Segment(_) => prev_group_end,
        };
        if new_zone {
            zone += 1;
            zones.push(ZoneStart {
                zone,
                cell,
                cell_first_zone,
            });
        }
    }
    zones
}

/// Shear flow at the start of a zone [N/cm]: the closing flow of its cell
/// plus the open flow carried over from the preceding zones of the cell.
fn zone_start_flow_of(
    start: ZoneStart,
    web_count: usize,
    zone_closing: &[f64],
    open_end: &[f64],
    neg_inv_det: f64,
) -> f64 {
    let at = |v: &[f64], i: usize| v.get(i).copied().unwrap_or(0.0);
    let ZoneStart {
        zone,
        cell,
        cell_first_zone,
    } = start;
    let mut flow = at(zone_closing, zone);
    let pos_in_cell = zone as i64 - cell_first_zone as i64;
    if pos_in_cell >= 1 {
        flow += at(open_end, zone - 1) * neg_inv_det;
    }
    if pos_in_cell > 1 {
        flow += at(open_end, zone - 2) * neg_inv_det;
        for j in 3 * cell..=3 * web_count {
            flow += at(open_end, j) * neg_inv_det;
        }
    }
    flow
}

/// Transverse shear stiffness k G A [N] of a unit shear force through the
/// shear centre: 1 / INT q^2 ds / (G t) over all zones (complementary
/// energy; q = open flow + closing flow of the zero-twist Bredt solution,
/// G t of the laminate as for the torsional stiffness). Per zone with the
/// start flow q_0 and the open part (times -det) o(s):
/// INT q^2/(G t) = INT o^2/(G t)/det^2 + 2 q_0 INT o/(G t)/(-det)
/// + q_0^2 INT ds/(G t). None if the energy is not positive and finite
/// or a zone lies outside the combined slots.
fn shear_stiffness(
    zones: &[ZoneStart],
    web_count: usize,
    open: &OpenFlow,
    zone_closing: &[f64],
    neg_inv_det: f64,
) -> Option<f64> {
    let combined_zones = (3 * web_count).max(1);
    let mut energy = 0.0;
    for &start in zones {
        if start.zone > combined_zones {
            return None;
        }
        let q0 = zone_start_flow_of(start, web_count, zone_closing, &open.end, neg_inv_det);
        let z = start.zone;
        energy += open.squared_over_gt[z] * neg_inv_det * neg_inv_det
            + 2.0 * q0 * open.over_gt[z] * neg_inv_det
            + q0 * q0 * open.ds_over_gt[z];
    }
    (energy > 0.0 && energy.is_finite()).then(|| 1.0 / energy)
}

/// Segment record of the stream, decoded with the laminate properties.
#[derive(Clone, Copy, Debug)]
struct StreamSegment {
    laminate: i32,
    /// Wall thickness H [cm]
    thickness_cm: f64,
    /// Arc length A [cm]
    arc_length_cm: f64,
    /// Shear modulus G [N/cm^2] and |density| [g/cm^3] of the laminate
    shear_modulus: f64,
    density: f64,
    /// Running static moments at the segment end
    ea_y: f64,
    ea_x: f64,
    ea: f64,
    /// Last segment of a zone
    group_end: bool,
    x1_cm: f64,
    y1_cm: f64,
    x2_cm: f64,
    y2_cm: f64,
}

/// One element of the segment stream (see [`super::contour_walk`]).
#[derive(Clone, Copy, Debug)]
enum StreamItem {
    /// Cell header (also the end marker -1: area 1)
    Cell {
        area_cm2: f64,
    },
    /// The current cell shares the web with zone `zone_offset` (counted
    /// from 1) of cell `cell`
    NeighbourRef {
        cell: usize,
        zone_offset: usize,
    },
    Segment(StreamSegment),
}

/// Read the next stream element at `pos` (past the end the stream reads as
/// -1). A negative first word is a cell header, a negative second word a
/// neighbour reference; otherwise 9 words form a segment record.
fn next_item(stream: &[f64], pos: &mut usize, tab: &SectionTables) -> StreamItem {
    let mut words = [0.0; StreamRecord::WORDS];
    let mut word_index = 0usize;
    loop {
        *pos += 1;
        let word = stream.get(*pos - 1).copied().unwrap_or(-1.0);
        words[word_index] = word;
        if word < 0.0 && word_index <= 1 {
            return if word_index == 0 {
                StreamItem::Cell {
                    area_cm2: -words[0],
                }
            } else {
                StreamItem::NeighbourRef {
                    cell: nint(words[0]) as usize,
                    zone_offset: nint(-words[1]) as usize,
                }
            };
        }
        word_index += 1;
        if word_index >= StreamRecord::WORDS {
            break;
        }
    }
    let record = StreamRecord::from_words(&words);
    let laminate = nint(record.laminate);
    let lam = &tab.laminates;
    let lam_index = (laminate.unsigned_abs() as usize).min(lam.thickness_mm.len() - 1);
    StreamItem::Segment(StreamSegment {
        laminate,
        thickness_cm: lam.thickness_mm[lam_index] / MM_PER_CM,
        arc_length_cm: record.arc_length_cm,
        shear_modulus: lam.shear_modulus_n_per_cm2[lam_index],
        density: lam.density_g_per_cm3[lam_index].abs(),
        ea_y: record.ea_y,
        ea_x: record.ea_x,
        ea: record.ea.abs(),
        group_end: record.ea < 0.0,
        x1_cm: record.x1_cm,
        y1_cm: record.y1_cm,
        x2_cm: record.x2_cm,
        y2_cm: record.y2_cm,
    })
}

/// `target := reorder(target c_y - ea_x c_x - ea c_0)`: combine the three
/// static-moment columns of an integral into the open-section shear flow
/// and reorder the snapshot slots into cell order (slot order of the walk:
/// front cell first part, then per web two parts + the cell behind it).
#[allow(clippy::too_many_arguments)]
fn combine_and_reorder(
    web_count: usize,
    target: &mut [f64],
    ea_x_col: &[f64],
    ea_col: &[f64],
    coef_y: f64,
    coef_x: f64,
    coef_0: f64,
) {
    let combined = |i: usize| target[i] * coef_y - ea_x_col[i] * coef_x - ea_col[i] * coef_0;
    if web_count == 0 {
        target[1] = combined(1);
        return;
    }
    let mut reordered = vec![0.0; 3 * web_count + 1];
    reordered[1] = combined(web_count + 1);
    reordered[2] = combined(web_count + 2);
    reordered[3 * web_count] = combined(1);
    for i in 1..web_count {
        reordered[3 * i] = combined(2 * i + web_count + 1);
        reordered[3 * i + 1] = combined(2 * i + web_count + 2);
        reordered[3 * i + 2] = combined(web_count - i + 1);
    }
    target[1..=3 * web_count].copy_from_slice(&reordered[1..=3 * web_count]);
}

/// Relative pivot threshold of the Bredt cell system: a pivot smaller than
/// this times the largest diagonal entry (sum of the cell compliances
/// A/(H G)) marks the system as singular or so ill-conditioned that the
/// cell flows would be rounding noise. The matrix is symmetric and
/// diagonally dominant for every physical cell arrangement (pivots of the
/// order of the smallest cell compliance, >= 1e-6 of the largest in all
/// decks); a singular system only arises from degenerate input (cells
/// without own wall, zero-length webs). Chosen by the port: 1e-12 is far
/// below every real pivot and far above the 1e-16 rounding level. Larger
/// values would reject legitimate sections with very stiff webs.
pub const BREDT_SINGULAR_PIVOT_REL: f64 = 1e-12;

/// Solve M X = B (several right-hand sides). Gauss with column pivoting.
/// Err if a matrix entry is not finite (zero wall thickness or shear
/// modulus) or a pivot falls below [`BREDT_SINGULAR_PIVOT_REL`] times the
/// largest diagonal entry (singular / ill-conditioned cell system).
pub(crate) fn gauss(m: &mut [Vec<f64>], b: &mut [Vec<f64>]) -> Result<(), WalkError> {
    let size = m.len();
    if m.iter().flatten().any(|v| !v.is_finite()) {
        return Err(WalkError::NotEvaluable(
            "Bredt-Zellensystem: Nachgiebigkeit A/(H G) nicht endlich (Wanddicke oder Schubmodul 0)"
                .into(),
        ));
    }
    let largest_diagonal = (0..size).map(|i| m[i][i].abs()).fold(0.0, f64::max);
    for col in 0..size {
        let pivot = (col..size)
            .max_by(|&i, &j| m[i][col].abs().total_cmp(&m[j][col].abs()))
            .unwrap_or(col);
        m.swap(col, pivot);
        b.swap(col, pivot);
        if m[col][col].abs() <= BREDT_SINGULAR_PIVOT_REL * largest_diagonal {
            return Err(WalkError::NotEvaluable(format!(
                "Bredt-Zellensystem singulaer (Pivot {:e} in Zeile {} von {size})",
                m[col][col],
                col + 1
            )));
        }
        for row in col + 1..size {
            let factor = m[row][col] / m[col][col];
            if factor == 0.0 {
                continue;
            }
            for k in col..size {
                m[row][k] -= factor * m[col][k];
            }
            for k in 0..b[row].len() {
                b[row][k] -= factor * b[col][k];
            }
        }
    }
    for col in (0..size).rev() {
        for k in 0..b[col].len() {
            let mut sum = b[col][k];
            for j in col + 1..size {
                sum -= m[col][j] * b[j][k];
            }
            b[col][k] = sum / m[col][col];
        }
    }
    Ok(())
}

/// Stresses at a contour point between the ends of a segment: a segment of
/// a curved wall is long (a fuselage skin from crown to belly), and its loads
/// are not linear between the ends. Not in the original program.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SegmentPoint {
    /// Arc length from the segment start [cm]
    pub arc_length_cm: f64,
    /// Point of the outer contour [cm]
    pub x_cm: f64,
    pub y_cm: f64,
    /// As the values of the same name at the ends of [`Segment`]
    pub sigma_n_per_cm2: f64,
    pub shear_flow_n_per_cm: f64,
    pub sigma_torsion_n_per_cm2: f64,
    pub sigma_shear_n_per_cm2: f64,
}

/// One contour segment (row of the segment table, or a connector).
#[derive(Clone, Debug, PartialEq)]
pub struct Segment {
    /// Cell (1..) and zone (listing column J)
    pub cell: usize,
    pub zone: usize,
    /// Start and end point [cm] (origin profile nose): for a skin segment
    /// two points of the outer contour (the reference depth enters only the
    /// integrals), for a web segment points of the web centre line between
    /// the inner skin faces; connectors have zero length
    pub x1_cm: f64,
    pub y1_cm: f64,
    pub x2_cm: f64,
    pub y2_cm: f64,
    /// Laminate number (listing NR)
    pub laminate: i32,
    /// Rigid connector (laminate 21, not printed in the original)
    pub connector: bool,
    /// Arc length A [cm], wall thickness H [cm]
    pub arc_length_cm: f64,
    pub thickness_cm: f64,
    /// Shear modulus G [N/cm^2] and density |GAMMA| [g/cm^3] of the laminate
    pub shear_modulus_n_per_cm2: f64,
    pub density_g_per_cm3: f64,
    /// Normal stress at start/end from the MX envelope [N/cm^2]
    pub sigma_start_n_per_cm2: f64,
    pub sigma_end_n_per_cm2: f64,
    /// Shear stress from the shear force at start/end and from torsion
    /// [N/cm^2]
    pub tau_shear_start_n_per_cm2: f64,
    pub tau_shear_end_n_per_cm2: f64,
    pub tau_torsion_n_per_cm2: f64,
    /// Shear flow from the shear force at start/end and from torsion [N/cm]
    /// (= tau H)
    pub shear_flow_start_n_per_cm: f64,
    pub shear_flow_end_n_per_cm: f64,
    pub torsion_flow_n_per_cm: f64,
    /// Normal stress at start/end from the torsion envelope [N/cm^2]: the
    /// side-wall couple of an open section in a cutout bay (wall bending);
    /// 0 otherwise.
    pub sigma_torsion_start_n_per_cm2: f64,
    pub sigma_torsion_end_n_per_cm2: f64,
    /// Normal stress at start/end from the shear-force envelope Q
    /// [N/cm^2]: bending of the roof and the lower shell between the posts
    /// of a window row ([`super::window_bay`]); 0 otherwise.
    pub sigma_shear_start_n_per_cm2: f64,
    pub sigma_shear_end_n_per_cm2: f64,
    /// Utilization J = sqrt(JN^2 + JT^2) at start/end and the governing
    /// load case. None = not evaluated: the laminate has no allowable
    /// stresses (SCHI without SIGMA/TAU), or it is a connector; load case 0
    /// then.
    pub utilization_start: Option<f64>,
    pub load_case_start: usize,
    pub utilization_end: Option<f64>,
    pub load_case_end: usize,
    /// Largest J at the contour points between the ends and its load case,
    /// where it exceeds that of both ends; else None and 0. In a skin from
    /// crown to belly both ends are free of shear and the largest shear flow
    /// lies between them. Not in the original program.
    pub utilization_between: Option<f64>,
    pub load_case_between: usize,
    /// Contour points between the ends, in contour order (web segments and
    /// connectors: none).
    pub path: Vec<SegmentPoint>,
    /// Arc length on the outer contour, on which the end points lie [cm]
    /// (web segments and connectors: 0)
    pub contour_arc_cm: f64,
}

/// Cell (listing `ZELLE k  A QCM`).
#[derive(Clone, Debug, PartialEq)]
pub struct Cell {
    pub number: usize,
    /// Enclosed area [cm^2]
    pub area_cm2: f64,
    /// Bredt solution for the cell areas as right-hand side (= torsion flow
    /// up to the factor MT 50 / SUM A x; solution 1) and closing flow of the
    /// shear force (solution 2) [N/cm]
    pub unit_torsion_flow: f64,
    pub closing_flow_n_per_cm: f64,
    /// Torsion shear flow of the cell from the MT envelope [N/cm]
    pub torsion_flow_n_per_cm: f64,
}

/// Torsion values of the Bredt part (printed only with `*T`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TorsionDetail {
    /// Twist from the MT envelope [deg/m]
    pub twist_deg_per_m: f64,
    /// Torsional stiffness GJ = MT / twist = 4 SUM A_c x_c [N cm^2]
    /// (x_c = Bredt solution for the right-hand side cell area); not printed
    /// in the original
    pub torsional_stiffness_n_cm2: f64,
    /// Mass per length SUM |GAMMA| H A over all segments [kg/m]
    pub mass_kg_per_m: f64,
}

/// Row of the DESIGN LOADCASE table.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DesignLoadCase {
    pub load_case: usize,
    /// Utilization J and its normal (JN) and shear (JT) parts
    pub utilization: f64,
    pub utilization_normal: f64,
    pub utilization_shear: f64,
}

/// Stress ratios at one point of a segment: stress per unit load and
/// allowable stress [1/(N m), 1/N, 1/N].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PointRatios {
    /// Normal stress per MX.
    pub normal_of_moment: f64,
    /// Shear stress per Q.
    pub shear_of_force: f64,
    /// Normal stress per Q (window row, else 0).
    pub normal_of_force: f64,
}

/// Stress ratios of a segment row at its start, at the contour points of its
/// path and at its end, see [`StressReport::row_stress_ratios`].
pub type RowRatios = Vec<PointRatios>;

/// Stress result of a station.
#[derive(Clone, Debug, PartialEq)]
pub struct StressReport {
    /// CHECK Q: shear forces Q(INT), QH(INT) integrated from the shear flow
    /// [N]
    pub shear_force_check_n: f64,
    pub horizontal_shear_force_check_n: f64,
    /// Angle of the neutral axis [rad] and its distance from the origin [cm]
    pub neutral_axis_angle_rad: f64,
    pub neutral_axis_distance_cm: f64,
    /// Shear centre x [cm] = moment of the shear flow / reference Q. None =
    /// not evaluable: the reference shear force is 0 (no shear flow to take
    /// the moment of).
    pub shear_centre_x_cm: Option<f64>,
    pub cells: Vec<Cell>,
    /// All segments in stream order (including connectors)
    pub segments: Vec<Segment>,
    /// Design load cases of the segment ends, the table of the listing.
    pub design_load_cases: Vec<DesignLoadCase>,
    /// MAXIMUM SAFETY FACTOR of the listing: largest utilization at the
    /// segment ends and its load case, as in the original program. None = not
    /// evaluated.
    pub end_max_utilization: Option<f64>,
    pub end_max_utilization_load_case: usize,
    /// Largest utilization at the ends and the contour points between them
    /// with its stress ratios; the strength evaluation takes it. None = not
    /// evaluated: no segment has allowable stresses.
    pub governing: Option<DesignLoadCase>,
    /// Utilization and load case of `governing`.
    pub max_utilization: Option<f64>,
    pub max_utilization_load_case: usize,
    /// The original would stop (> 60 rows or > 10 design load cases)
    pub limit_exceeded: bool,
    /// Segments with allowable stress 0: not evaluated (utilization None;
    /// original: division by 0, DEFECTS D3)
    pub zero_allowable_segments: usize,
    /// Twist, GJ, mass per length (Bredt part)
    pub torsion: TorsionDetail,
    /// Ratios per printed segment row (index 0 = row 1; None: segment without
    /// allowables). The fuselage's vertical run stores them, the horizontal
    /// run superposes them per load-case pair.
    pub row_stress_ratios: Vec<Option<RowRatios>>,
    /// Bending stress at the extreme fibres: [largest, smallest distance v
    /// from the neutral axis], with the reference modulus [N/cm^2]; columns
    /// SIGMA1/SIGMA2 of the `OLD SUMMARY`
    pub extreme_fibre_sigma_n_per_cm2: [f64; 2],
    /// Bending compliance 1/EI in the moment plane [1/(N cm^2)] (BIEG).
    /// Original: with the sign of the MX envelope -- corrected (DEFECTS
    /// F19)
    pub bending_compliance_per_n_cm2: f64,
    /// Shear centre y on the neutral axis through XSC: (XSC - XS) sin/cos +
    /// YS (wing run) [cm]; None if XSC is not evaluable
    pub shear_centre_y_cm: Option<f64>,
    /// Right-hand sides of the cell equations (`*T` printout `RESEI=`) and
    /// the torsion (ST) and closing (SS) flow per zone [N/cm]
    pub cell_shear_rhs: Vec<f64>,
    pub zone_torsion_flow_n_per_cm: Vec<f64>,
    pub zone_closing_flow_n_per_cm: Vec<f64>,
    /// Transverse shear stiffness k G A [N] for a vertical (along the
    /// section y axis) and a horizontal (along x) shear force through the
    /// shear centre: 1 / INT q^2 ds / (G t) of the unit-force flow (open
    /// flow + zero-twist cell closure; G t as for GJ). Not in the original
    /// program and not printed. None = not evaluable (energy not positive
    /// or not finite).
    pub shear_stiffness_vertical_n: Option<f64>,
    pub shear_stiffness_horizontal_n: Option<f64>,
    /// Open section in a cutout bay: its side walls carry the torsion as a
    /// couple (extension of the port); None otherwise.
    pub cutout_walls: Option<CutoutWalls>,
    /// Section in a window row: lower shell and roof coupled by the posts
    /// (extension of the port); None otherwise.
    pub window_bay: Option<WindowBaySolution>,
}

/// A wall segment of a section in a window row.
#[derive(Clone, Copy, Debug, Default)]
struct WindowSegment {
    /// 0 lower shell, 1 roof.
    chord: usize,
    /// Shear flow at start and end per unit Q and per unit QH [1/cm].
    unit_flow: [[f64; 2]; 2],
}

/// A section in a window row: the two chords solved and the shear flow of
/// every stream segment (openings included, flow 0).
struct WindowSection {
    solution: WindowBaySolution,
    segments: Vec<WindowSegment>,
    /// Shear stiffness of the walls for a vertical and a horizontal shear
    /// force, both chords sheared in proportion to their EI [N].
    walls_shear_stiffness_n: [f64; 2],
    /// Resultants of the unit flows (check sums, 1 = exact) [-].
    flow_check: [f64; 2],
}

/// The chords of a section in a window row: the walls between the two
/// openings. Each chord is an open section; its shear flow is zero at the
/// openings, V_i = Q EI_i / EI_s (equal change of curvature), q = -Q S_i /
/// EI_s with S_i about the chord's own centroid. None: not exactly two
/// openings or a chord without stiffness.
fn window_section(
    stream: &[f64],
    tab: &SectionTables,
    cell_count: usize,
    bay: WindowBay,
) -> Option<WindowSection> {
    let walls = stream_segments(stream, tab, cell_count);
    let open = |i: usize| walls[i].laminate == OPENING_LAMINATE;
    // EA and rise of a wall over its chord line in y and x [cm], from the
    // running static moments: the wall as a parabola between its ends
    // (mean 2/3 of the rise, own variance 4/45 rise^2)
    let shapes: Vec<(f64, [f64; 2])> = (0..walls.len())
        .map(|i| {
            let g = &walls[i];
            let before = i.checked_sub(1).map_or([0.0; 3], |k| {
                let p = &walls[k];
                [p.ea, p.ea_y, p.ea_x]
            });
            let ea = g.ea - before[0];
            let rise = |moment: f64, a: f64, b: f64| 1.5 * (moment / ea - 0.5 * (a + b));
            if ea > 0.0 {
                let y = rise(g.ea_y - before[1], g.y1_cm, g.y2_cm);
                (ea, [y, rise(g.ea_x - before[2], g.x1_cm, g.x2_cm)])
            } else {
                (0.0, [0.0; 2])
            }
        })
        .collect();
    // walk the closed contour from an opening: the runs of walls
    let first = (0..walls.len()).find(|&i| open(i))?;
    let mut runs: Vec<Vec<usize>> = Vec::new();
    let mut inside = false;
    for i in (first..walls.len()).chain(0..first) {
        if open(i) {
            inside = false;
        } else {
            if !inside {
                runs.push(Vec::new());
            }
            inside = true;
            runs.last_mut().expect("a run").push(i);
        }
    }
    let [a, b] = <[Vec<usize>; 2]>::try_from(runs).ok()?;
    // centroid and stiffness of a run: EA [N], x, y [cm], EI_x, EI_y [N cm^2]
    let properties = |run: &[usize]| -> [f64; 5] {
        let mut sums = [0.0f64; 5];
        for &i in run {
            let (g, (ea, [rise_y, rise_x])) = (&walls[i], shapes[i]);
            let x = 0.5 * (g.x1_cm + g.x2_cm) + rise_x / 1.5;
            let y = 0.5 * (g.y1_cm + g.y2_cm) + rise_y / 1.5;
            let own = |d: f64, rise: f64| d * d / 12.0 + 4.0 / 45.0 * rise * rise;
            sums[0] += ea;
            sums[1] += ea * x;
            sums[2] += ea * y;
            sums[3] += ea * (y * y + own(g.y2_cm - g.y1_cm, rise_y));
            sums[4] += ea * (x * x + own(g.x2_cm - g.x1_cm, rise_x));
        }
        let [ea, ea_x, ea_y, ea_yy, ea_xx] = sums;
        let (x, y) = (ea_x / ea, ea_y / ea);
        [ea, x, y, ea_yy - ea * y * y, ea_xx - ea * x * x]
    };
    let (pa, pb) = (properties(&a), properties(&b));
    let (lower, roof, pl, pr) = if pa[2] < pb[2] {
        (a, b, pa, pb)
    } else {
        (b, a, pb, pa)
    };
    let cm2_per_m2 = CM_PER_M * CM_PER_M;
    let chord = |p: &[f64; 5]| Chord {
        axial_stiffness_n: p[0],
        centroid_y_m: p[2] / CM_PER_M,
        bending_stiffness_n_m2: p[3] / cm2_per_m2,
    };
    let solution = WindowBaySolution::new(bay, chord(&pl), chord(&pr))?;
    let stiffness = [pl[3] + pr[3], pl[4] + pr[4]];
    let mut segments = vec![WindowSegment::default(); walls.len()];
    let (mut compliance, mut flow_check) = ([0.0f64; 2], [0.0f64; 2]);
    for (number, run, p) in [(0, &lower, &pl), (1, &roof, &pr)] {
        // static moments about the chord centroid (y for Q, x for QH)
        let mut moment = [0.0f64; 2];
        for &i in run {
            let (g, (ea, rise)) = (&walls[i], shapes[i]);
            segments[i].chord = number;
            let ends = [
                [g.y1_cm - p[2], g.y2_cm - p[2]],
                [g.x1_cm - p[1], g.x2_cm - p[1]],
            ];
            let step = [g.y2_cm - g.y1_cm, g.x2_cm - g.x1_cm];
            for k in 0..2 {
                let [d1, d2] = ends[k];
                let flow = |m: f64| -m / stiffness[k];
                let start = flow(moment[k]);
                let middle = flow(moment[k] + ea * (0.125 * (3.0 * d1 + d2) + rise[k] / 3.0));
                moment[k] += ea * (0.5 * (d1 + d2) + rise[k] / 1.5);
                let end = flow(moment[k]);
                segments[i].unit_flow[k] = [start, end];
                // Simpson over the parabola of the flow
                let mean_sq = (start * start + 4.0 * middle * middle + end * end) / 6.0;
                compliance[k] += mean_sq * g.arc_length_cm / (g.shear_modulus * g.thickness_cm);
                // integral of the flow along the parabola of the wall
                flow_check[k] += (start + 4.0 * middle + end) / 6.0 * step[k]
                    - 2.0 / 3.0 * rise[k] * (end - start);
            }
        }
    }
    Some(WindowSection {
        solution,
        segments,
        walls_shear_stiffness_n: compliance.map(|c| 1.0 / c),
        flow_check,
    })
}

/// The segments of the stream in order (openings and connectors included).
fn stream_segments(stream: &[f64], tab: &SectionTables, cell_count: usize) -> Vec<StreamSegment> {
    let mut out = Vec::new();
    let (mut pos, mut cell) = (0usize, 0usize);
    loop {
        match next_item(stream, &mut pos, tab) {
            StreamItem::Cell { .. } => {
                cell += 1;
                if cell > cell_count {
                    return out;
                }
            }
            StreamItem::NeighbourRef { .. } => {}
            StreamItem::Segment(g) => out.push(g),
        }
    }
}

/// Side walls of an open fuselage section in a cutout bay (extension of
/// the port, docs/CARDS.md "Cutout bay"): the torque T is carried by the
/// differential bending of the two walls between the frames bounding the
/// bay (Bruhn, *Analysis and Design of Flight Vehicle Structures*, 1973,
/// and Niu, *Airframe Structural Design*, 1988: cutouts in semi-monocoque
/// shells; docs/REFERENCES.md). The walls are the
/// contour halves left and right of the section middle (the sill caps and
/// the floor or bottom half belong to them); each is a beam in its own
/// (vertical) plane with the couple force F = T/b (b = section width),
/// opposite on the two walls, and the moment F (x - x_mid), zero at the
/// bay middle and F L/2 at the frames (walls guided at both frames).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CutoutWalls {
    /// Lever arm from the bay middle and bay length [m] (RUMP card).
    pub arm_m: f64,
    pub length_m: f64,
    /// Width b of the section (wall to wall) [m]
    pub width_m: f64,
    /// Split of the walls (section middle) [cm]
    pub middle_x_cm: f64,
    /// Per wall [left, right]: centroid height [cm], bending stiffness in
    /// the wall plane EI [N cm^2] and shear stiffness G A = SUM G t dy^2/s
    /// [N] (uniform shear strain over the wall's vertical projection)
    pub centroid_y_cm: [f64; 2],
    pub bending_stiffness_n_cm2: [f64; 2],
    pub shear_stiffness_n: [f64; 2],
    /// Equivalent torsional stiffness of the bay GJ_eq = b^2 L / (c_l +
    /// c_r), c = L^3/(12 EI) + L/(G A) of a wall guided at both frames
    /// [N m^2]
    pub torsional_stiffness_n_m2: f64,
}

impl CutoutWalls {
    /// Couple force on each wall per unit torque, F/T = 1/b [1/m].
    pub fn force_per_torque_per_m(&self) -> f64 {
        1.0 / self.width_m
    }

    /// Wall index (0 left, 1 right) and sign of the couple of a segment.
    fn side(&self, x1_cm: f64, x2_cm: f64) -> (usize, f64) {
        if 0.5 * (x1_cm + x2_cm) >= self.middle_x_cm {
            (1, 1.0)
        } else {
            (0, -1.0)
        }
    }

    /// Normal stress at a point (x, y) of a wall per unit torque [N/cm^2
    /// per N m]: the wall of the point (a piece crossing the middle
    /// belongs to both walls).
    fn sigma_per_torque(&self, modulus: f64, x_cm: f64, y_cm: f64) -> f64 {
        let (wall, sign) = self.side(x_cm, x_cm);
        let moment_n_cm = self.arm_m / self.width_m * CM_PER_M;
        sign * modulus * moment_n_cm * (y_cm - self.centroid_y_cm[wall])
            / self.bending_stiffness_n_cm2[wall]
    }

    /// Shear stress of a segment per unit torque (along the contour)
    /// [N/cm^2 per N m].
    fn tau_per_torque(&self, g: &StreamSegment) -> f64 {
        let (wall, sign) = self.side(g.x1_cm, g.x2_cm);
        if g.arc_length_cm <= 0.0 {
            return 0.0;
        }
        sign / self.width_m * g.shear_modulus * (g.y2_cm - g.y1_cm)
            / (g.arc_length_cm * self.shear_stiffness_n[wall])
    }
}

/// The side walls of an open section in a cutout bay; None if a wall has
/// no bending or shear stiffness. In a window row the walls of the lower
/// shell alone (the roof is not counted).
fn cutout_walls(
    stream: &[f64],
    tab: &SectionTables,
    cell_count: usize,
    bay: CutoutBay,
    window: Option<&WindowSection>,
    x_scale: f64,
) -> Option<CutoutWalls> {
    let mut walls: Vec<(StreamSegment, f64)> = Vec::new();
    for (i, g) in stream_segments(stream, tab, cell_count)
        .into_iter()
        .enumerate()
    {
        let on_roof = window.is_some_and(|w| w.segments[i].chord == 1);
        if g.laminate == OPENING_LAMINATE || g.laminate == tab.connector_laminate || on_roof {
            continue;
        }
        let lam =
            (g.laminate.unsigned_abs() as usize).min(tab.laminates.modulus_n_per_cm2.len() - 1);
        walls.push((g, tab.laminates.modulus_n_per_cm2[lam]));
    }
    // width and middle from the contour points (the piece end points miss
    // the widest point of a side wall)
    let outline_x = (1..=tab.profile_points).map(|p| tab.profile_x_pct[p] * x_scale);
    let (x_min, x_max) = outline_x.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| {
        (a.min(x), b.max(x))
    });
    let width_cm = x_max - x_min;
    if width_cm.is_nan() || width_cm <= 0.0 {
        return None;
    }
    let mut result = CutoutWalls {
        arm_m: bay.arm_m,
        length_m: bay.length_m,
        width_m: width_cm / CM_PER_M,
        middle_x_cm: 0.5 * (x_min + x_max),
        centroid_y_cm: [0.0; 2],
        bending_stiffness_n_cm2: [0.0; 2],
        shear_stiffness_n: [0.0; 2],
        torsional_stiffness_n_m2: 0.0,
    };
    let (mut ea, mut ea_y, mut ea_yy) = ([0.0f64; 2], [0.0f64; 2], [0.0f64; 2]);
    for (g, modulus) in &walls {
        // a piece crossing the middle (the bottom or the floor) is split
        // there; the arc length is shared in proportion to x
        let (x1, x2) = (g.x1_cm, g.x2_cm);
        let mid = result.middle_x_cm;
        let split = if (x1 - mid) * (x2 - mid) < 0.0 {
            (mid - x1) / (x2 - x1)
        } else {
            1.0
        };
        let y_split = g.y1_cm + split * (g.y2_cm - g.y1_cm);
        for (fraction, ya, yb, x) in [
            (split, g.y1_cm, y_split, x1),
            (1.0 - split, y_split, g.y2_cm, x2),
        ] {
            if fraction <= 0.0 {
                continue;
            }
            let (wall, _) = result.side(x, x);
            let (s, t) = (fraction * g.arc_length_cm, g.thickness_cm);
            let (mean, dy) = (0.5 * (ya + yb), yb - ya);
            ea[wall] += modulus * t * s;
            ea_y[wall] += modulus * t * s * mean;
            ea_yy[wall] += modulus * t * s * (mean * mean + dy * dy / 12.0);
            if s > 0.0 {
                result.shear_stiffness_n[wall] += g.shear_modulus * t * dy * dy / s;
            }
        }
    }
    let mut compliance = 0.0;
    let length = bay.length_m;
    for wall in 0..2 {
        if ea[wall].is_nan() || ea[wall] <= 0.0 {
            return None;
        }
        let centroid = ea_y[wall] / ea[wall];
        result.centroid_y_cm[wall] = centroid;
        result.bending_stiffness_n_cm2[wall] = ea_yy[wall] - ea[wall] * centroid * centroid;
        let ei_n_m2 = result.bending_stiffness_n_cm2[wall] / (CM_PER_M * CM_PER_M);
        let ga = result.shear_stiffness_n[wall];
        if !(ei_n_m2 > 0.0 && ga > 0.0) {
            return None;
        }
        compliance += length.powi(3) / (12.0 * ei_n_m2) + length / ga;
    }
    result.torsional_stiffness_n_m2 = result.width_m * result.width_m * length / compliance;
    Some(result)
}

/// Stress per unit reference load (`stress / reference_load`). The
/// reference load is the envelope of the station (the signed load-case
/// value of largest magnitude), so a reference of 0 means that every load
/// case has 0 of this load: the contribution `load * ratio` of every load
/// case is then exactly 0, and so is the returned ratio. (D3: the original
/// divides unchecked and hangs.)
fn per_unit_load(stress: f64, reference_load: f64) -> f64 {
    if reference_load == 0.0 {
        0.0
    } else {
        stress / reference_load
    }
}

/// Stresses and utilization of a station. `vertical` = row ratios of the
/// preceding vertical fuselage run (only for [`SectionMode::Horizontal`]).
pub fn section_stress(
    tab: &SectionTables,
    walk: &WalkResult,
    input: &StationInput,
    num: &NumParams,
    vertical: &[Option<RowRatios>],
) -> Result<StressReport, WalkError> {
    let web_count = tab.web_count.max(0) as usize;
    let cell_count = web_count + 1;
    let (xs, ys) = (walk.centroid_x_cm, walk.centroid_y_cm);
    let (eyy, exx, exy) = (
        walk.bending_stiffness_yy_n_cm2,
        walk.bending_stiffness_xx_n_cm2,
        walk.bending_stiffness_xy_n_cm2,
    );
    let (mx, mz, q, qh, mt) = (
        input.moment_x_n_m,
        input.moment_z_n_m,
        input.shear_force_n,
        input.horizontal_shear_force_n,
        input.torsion_moment_n_m,
    );
    // ---- neutral axis: tan(angle) = (MX exy + MZ eyy) / (MX exx + MZ exy) ----
    let na_sin_part = mx * exy + mz * eyy;
    let na_cos_part = mx * exx + mz * exy;
    let na_angle = na_sin_part.atan2(na_cos_part);
    let (na_cos, na_sin) = (na_angle.cos(), na_angle.sin());
    let d_na = ys * na_cos - xs * na_sin;
    let det = eyy * exx - exy * exy;
    // no axial stiffness at all (E = 0 in every wall): no centroid
    if walk.totals.axial_stiffness_n == 0.0 {
        return Err(WalkError::NotEvaluable(
            "Querschnitt ohne Dehnsteifigkeit (EA = 0): kein Schwerpunkt".to_string(),
        ));
    }
    // det = 0: all EA on one line -- neutral axis, curvature and shear flow
    // are not defined
    if !(det > 0.0 && det.is_finite()) {
        return Err(WalkError::NotEvaluable(format!(
            "Biegesteifigkeits-Determinante EJX EJY - EJXY^2 = {det:e} N^2 cm^4 nicht positiv"
        )));
    }
    let eref_over_det = tab.e_ref_n_per_cm2 / det;
    // E_ref * curvature (moment in N m): sigma = -E d eref_curvature 100 / E_ref
    let mut eref_curvature = 0.0;
    if na_cos.abs() > num.stress_cos_upper {
        eref_curvature = eref_over_det * na_cos_part / na_cos;
    }
    if na_cos.abs() < num.stress_cos_lower {
        eref_curvature = eref_over_det * na_sin_part / na_sin;
    }
    let neg_inv_det = -(1.0 / det);
    // open-section shear flow q(s) = (ea_y c_y - ea_x c_x - ea c_0) (-1/det)
    let bending = BendingStiffness {
        exx,
        eyy,
        exy,
        xs,
        ys,
    };
    let coefs = bending.flow_coefficients(q, qh);

    // ---- section integrals per snapshot slot: one column per integral ----
    let slot_count = 3 * web_count + 2;
    let mut cols = FlowColumns::from_snapshots(
        &walk.flow_snapshots,
        slot_count.max(walk.flow_snapshots.len()),
    );
    if web_count > 0 {
        cols.continue_first_slot(&walk.totals.flow);
    }
    // after the combination: open-flow integrals (times -det) per cell slot
    let open = cols.open_flow(web_count, coefs);
    let resultants = open.resultants(web_count, neg_inv_det);
    let cell_shear_rhs = resultants.cell_rhs;
    let (mut flow_moment, q_int, qh_int) = (resultants.moment, resultants.q, resultants.qh);
    // unit shear forces Q = 1, QH = 1 (transverse shear stiffness): the
    // same open flow and cell closure, no listing output
    let unit_open = UNIT_SHEAR_FORCES
        .map(|(q, qh)| cols.open_flow(web_count, bending.flow_coefficients(q, qh)));
    let unit_cell_rhs = unit_open
        .each_ref()
        .map(|o| o.resultants(web_count, neg_inv_det).cell_rhs);

    // ---- Bredt: cell matrix, torsion + closing flow ----
    let stream = &walk.segment_stream;
    let zone_count = 3 * web_count + 2;
    let mut cell_matrix = vec![vec![0.0; cell_count]; cell_count];
    // right-hand sides: [0] cell area (torsion), [1] open-flow rhs (closing),
    // [2], [3] the open-flow rhs of the unit shear forces
    let rhs_columns = 2 + UNIT_SHEAR_FORCES.len();
    let mut rhs = vec![vec![0.0; rhs_columns]; cell_count];
    let mut area = vec![0.0; cell_count + 1];
    let mut first_zone = vec![0usize; cell_count + 2];
    let mut zone_compliance = vec![0.0; zone_count + 2];
    let mut mass = 0.0;
    // opening (canopy cutout): its first segment; Saint-Venant stiffness
    // SUM G t^3 s / 3 of the walls for the open section
    let mut opening: Option<StreamSegment> = None;
    let mut open_torsion_stiffness = 0.0;
    let (mut pos, mut zone, mut cell) = (0usize, 1usize, 0usize);
    loop {
        match next_item(stream, &mut pos, tab) {
            StreamItem::Cell { area_cm2 } => {
                cell += 1;
                if cell > cell_count {
                    break;
                }
                area[cell] = area_cm2;
                rhs[cell - 1][0] = area[cell];
                rhs[cell - 1][1] = cell_shear_rhs[cell];
                for (k, unit_rhs) in unit_cell_rhs.iter().enumerate() {
                    rhs[cell - 1][2 + k] = unit_rhs[cell];
                }
                first_zone[cell] = zone;
            }
            StreamItem::NeighbourRef {
                cell: neighbour,
                zone_offset,
            } => {
                if neighbour >= 1 && neighbour <= cell_count && cell >= 1 {
                    let compliance = zone_compliance
                        .get(first_zone[neighbour] + zone_offset - 1)
                        .copied()
                        .unwrap_or(0.0);
                    cell_matrix[neighbour - 1][cell - 1] = -compliance;
                    cell_matrix[cell - 1][neighbour - 1] = -compliance;
                    cell_matrix[cell - 1][cell - 1] += compliance;
                }
            }
            StreamItem::Segment(g) => {
                if g.laminate == OPENING_LAMINATE {
                    // no wall, no mass, no compliance; the first one gives
                    // the open flow in the opening (constant through it)
                    opening.get_or_insert(g);
                    if g.group_end {
                        zone += 1;
                    }
                    continue;
                }
                let (thickness_cm, arc, shear) = (g.thickness_cm, g.arc_length_cm, g.shear_modulus);
                if g.laminate != tab.connector_laminate {
                    open_torsion_stiffness +=
                        shear * thickness_cm * thickness_cm * thickness_cm * arc / 3.0;
                }
                let compliance = arc / (thickness_cm * shear);
                mass += g.density * thickness_cm * arc * KG_PER_M_PER_G_PER_CM;
                if zone < zone_compliance.len() {
                    zone_compliance[zone] += compliance;
                }
                if g.group_end {
                    zone += 1;
                }
                if cell >= 1 {
                    cell_matrix[cell - 1][cell - 1] += compliance;
                }
            }
        }
    }
    if let Some(gap) = opening {
        // open section (single cell with an opening): no Bredt closure;
        // the constant closing flow cancels the open flow in the opening
        // (zero flow there), no torsion flow (Saint-Venant torsion below)
        if cell_count != 1 {
            return Err(WalkError::NotEvaluable(
                "Öffnung (Schale 0) nur in einzelligen Querschnitten (ohne Stege)".into(),
            ));
        }
        let open_flow_at_gap = |c: FlowCoefficients| {
            (gap.ea_y * c.y - gap.ea_x * c.x - gap.ea * c.constant) * neg_inv_det
        };
        rhs[0][0] = 0.0;
        rhs[0][1] = -open_flow_at_gap(coefs);
        for (k, (q, qh)) in UNIT_SHEAR_FORCES.iter().enumerate() {
            rhs[0][2 + k] = -open_flow_at_gap(bending.flow_coefficients(*q, *qh));
        }
    } else {
        gauss(&mut cell_matrix, &mut rhs)?;
    }
    let mut sum_area_flow = 0.0;
    let mut closing_moment = 0.0;
    for cc in 1..=cell_count {
        closing_moment += rhs[cc - 1][1] * area[cc] * 2.0;
        sum_area_flow += rhs[cc - 1][0] * area[cc];
    }
    // torsional stiffness GJ = 4 SUM A x must be positive for a closed
    // section; otherwise twist and torsion flows are not evaluable
    let open_section = opening.is_some();
    if open_section && !(open_torsion_stiffness > 0.0 && open_torsion_stiffness.is_finite()) {
        return Err(WalkError::NotEvaluable(format!(
            "Torsionssteifigkeit des offenen Querschnitts GJ = {open_torsion_stiffness:e} N cm^2 \
             nicht positiv"
        )));
    }
    if !open_section && !(sum_area_flow > 0.0 && sum_area_flow.is_finite()) {
        return Err(WalkError::NotEvaluable(format!(
            "Torsionssteifigkeit GJ = {:e} N cm^2 nicht positiv (Zellflaeche 0?)",
            4.0 * sum_area_flow
        )));
    }
    // scale of the unit torsion solution for the MT envelope (open
    // section: no torsion flow, twist from the Saint-Venant stiffness)
    // open section in a cutout bay: the side-wall couple carries the
    // torsion, its equivalent stiffness replaces Saint-Venant's
    let window = match input.window_bay {
        Some(bay) => Some(
            window_section(stream, tab, cell_count, bay).ok_or_else(|| {
                WalkError::NotEvaluable(
                    "Fensterreihe: Querschnitt braucht genau zwei Seitenöffnungen, Dach und Unterschale Steifigkeit".into(),
                )
            })?,
        ),
        None => None,
    };
    let walls = match input.cutout_bay.filter(|_| open_section) {
        Some(bay) => {
            let x_scale = input.x_factor * input.chord_m;
            let found = cutout_walls(stream, tab, cell_count, bay, window.as_ref(), x_scale);
            Some(found.ok_or_else(|| {
                WalkError::NotEvaluable(
                    "Ausschnittfeld: Seitenwand ohne Biege- oder Schubsteifigkeit".into(),
                )
            })?)
        }
        None => None,
    };
    if let Some(w) = &walls {
        open_torsion_stiffness = w.torsional_stiffness_n_m2 * CM_PER_M * CM_PER_M;
    }
    let (torsion_scale, torsion) = if open_section {
        (
            0.0,
            TorsionDetail {
                twist_deg_per_m: mt * CM_PER_M * CM_PER_M / open_torsion_stiffness * RAD_TO_DEG,
                torsional_stiffness_n_cm2: open_torsion_stiffness,
                mass_kg_per_m: mass,
            },
        )
    } else {
        let torsion_scale = mt * BREDT_TORSION_FACTOR / sum_area_flow;
        (
            torsion_scale,
            TorsionDetail {
                twist_deg_per_m: torsion_scale * BREDT_TORSION_FACTOR * RAD_TO_DEG,
                torsional_stiffness_n_cm2: 4.0 * sum_area_flow,
                mass_kg_per_m: mass,
            },
        )
    };
    let mut zone_torsion = vec![0.0; zone_count + 2];
    // closing flow per zone for the rhs columns 1.. (load, unit forces)
    let mut zone_closing_columns = vec![vec![0.0; zone_count + 2]; rhs_columns - 1];
    let (mut pos, mut zone, mut cell) = (0usize, 1usize, 0usize);
    loop {
        match next_item(stream, &mut pos, tab) {
            StreamItem::Cell { .. } => {
                cell += 1;
                if cell > cell_count {
                    break;
                }
            }
            StreamItem::NeighbourRef {
                cell: neighbour,
                zone_offset,
            } => {
                let zone_index = first_zone.get(neighbour).copied().unwrap_or(0) + zone_offset - 1;
                if cell >= 1 && zone_index < zone_torsion.len() {
                    zone_torsion[zone_index] -= rhs[cell - 1][0] * torsion_scale;
                    for (k, closing) in zone_closing_columns.iter_mut().enumerate() {
                        closing[zone_index] -= rhs[cell - 1][1 + k];
                    }
                }
            }
            StreamItem::Segment(g) => {
                if g.group_end {
                    if cell >= 1 && zone < zone_torsion.len() {
                        zone_torsion[zone] = rhs[cell - 1][0] * torsion_scale;
                        for (k, closing) in zone_closing_columns.iter_mut().enumerate() {
                            closing[zone] = rhs[cell - 1][1 + k];
                        }
                    }
                    zone += 1;
                }
            }
        }
    }
    let zone_closing = zone_closing_columns[0].clone();
    // transverse shear stiffness k G A of the unit forces (complementary
    // energy of the zero-twist flow)
    let zones = zone_layout(stream, tab, cell_count);
    let [shear_stiffness_vertical, shear_stiffness_horizontal]: [Option<f64>; 2] =
        std::array::from_fn(|k| {
            shear_stiffness(
                &zones,
                web_count,
                &unit_open[k],
                &zone_closing_columns[1 + k],
                neg_inv_det,
            )
        });
    // shear centre x = moment of the shear flow / reference Q (the Q
    // envelope before the fuselage reordering, not the zeroed Q)
    flow_moment += closing_moment;
    let x_sc = (input.shear_force_ref_n != 0.0).then(|| flow_moment / input.shear_force_ref_n);
    let cells: Vec<Cell> = (1..=cell_count)
        .map(|c| Cell {
            number: c,
            area_cm2: area[c],
            unit_torsion_flow: rhs[c - 1][0],
            closing_flow_n_per_cm: rhs[c - 1][1],
            torsion_flow_n_per_cm: rhs[c - 1][0] * torsion_scale,
        })
        .collect();

    // ---- segment table ----
    let mut segments = Vec::new();
    let mut design: Vec<DesignLoadCase> = Vec::new();
    let mut governing_design: Option<DesignLoadCase> = None;
    let mut limit = false;
    let (mut max_j, mut max_lc) = (None::<f64>, 0usize);
    let (mut pos, mut cell, mut zone, mut cell_first_zone) = (0usize, 0usize, 0usize, 0usize);
    let mut last_group_end = false;
    // shear flow at the start of the zone and of the current segment
    let (mut zone_start_flow, mut flow_at_start) = (0.0f64, 0.0f64);
    let mut rows = 0usize;
    let mut stream_index = 0usize;
    let mut zero_allowable = 0usize;
    let mut row_ratios: Vec<Option<RowRatios>> = Vec::new();
    let at = |v: &Vec<f64>, i: usize| v.get(i).copied().unwrap_or(0.0);
    loop {
        let prev_group_end = last_group_end;
        let item = next_item(stream, &mut pos, tab);
        last_group_end = matches!(item, StreamItem::Segment(g) if g.group_end);
        let mut new_zone = false;
        match item {
            StreamItem::NeighbourRef { .. } => continue,
            StreamItem::Cell { .. } => {
                cell += 1;
                if cell > cell_count {
                    break;
                }
                cell_first_zone = zone + 1;
                new_zone = true;
            }
            StreamItem::Segment(_) => {
                if prev_group_end {
                    new_zone = true;
                }
            }
        }
        if new_zone {
            zone += 1;
            zone_start_flow = zone_start_flow_of(
                ZoneStart {
                    zone,
                    cell,
                    cell_first_zone,
                },
                web_count,
                &zone_closing,
                &open.end,
                neg_inv_det,
            );
            flow_at_start = zone_start_flow;
        }
        let StreamItem::Segment(g) = item else {
            continue;
        };
        let window_segment = window.as_ref().map(|w| (w, w.segments[stream_index]));
        let on_roof = window_segment.is_some_and(|(_, segment)| segment.chord == 1);
        let path = walk.segment_paths.get(stream_index);
        let contour_arc_cm = path.map_or(0.0, |p| p.contour_arc_cm);
        stream_index += 1;
        if g.laminate == OPENING_LAMINATE {
            // no wall: not a row of the table; the flow runs on (zero
            // through the opening)
            flow_at_start = (g.ea_y * coefs.y - g.ea_x * coefs.x - g.ea * coefs.constant)
                * neg_inv_det
                + zone_start_flow;
            continue;
        }
        let thickness_cm = g.thickness_cm;
        // open section: Saint-Venant shear stress tau = MT G t / GJ at
        // the wall surface (as the flow tau t)
        let (torsion_flow, tau_t) = if on_roof {
            // window row: the side walls of the lower shell carry it
            (0.0, 0.0)
        } else if let Some(w) = &walls {
            // side-wall couple: shear of the wall per unit torque
            let tau = mt * w.tau_per_torque(&g);
            (tau * thickness_cm, tau)
        } else if open_section {
            let tau = mt * CM_PER_M * g.shear_modulus * thickness_cm / open_torsion_stiffness;
            (tau * thickness_cm, tau)
        } else {
            let flow = at(&zone_torsion, zone);
            (flow, flow / thickness_cm)
        };
        // distances of the end points from the neutral axis [cm]
        let d1 = (g.y1_cm * na_cos - g.x1_cm * na_sin) - d_na;
        let d2 = (g.y2_cm * na_cos - g.x2_cm * na_sin) - d_na;
        let lam_index =
            (g.laminate.unsigned_abs() as usize).min(tab.laminates.modulus_n_per_cm2.len() - 1);
        let modulus = tab.laminates.modulus_n_per_cm2[lam_index];
        let mut sig1 = -(modulus * d1 * eref_curvature * CM_PER_M / tab.e_ref_n_per_cm2);
        let mut sig2 = -(modulus * d2 * eref_curvature * CM_PER_M / tab.e_ref_n_per_cm2);
        let mut flow_at_end = (g.ea_y * coefs.y - g.ea_x * coefs.x - g.ea * coefs.constant)
            * neg_inv_det
            + zone_start_flow;
        // window row: the chords between the openings (the curvature about
        // the vertical axis is that of the full section)
        let mut sigma_shear = [0.0f64; 2];
        if let Some((w, segment)) = &window_segment {
            let flow = |end: usize| q * segment.unit_flow[0][end] + qh * segment.unit_flow[1][end];
            (flow_at_start, flow_at_end) = (flow(0), flow(1));
            if input.mode != SectionMode::Horizontal {
                let [a, b] = [g.y1_cm, g.y2_cm]
                    .map(|y| w.solution.sigma_per_load(segment.chord, modulus, y));
                (sig1, sig2) = (mx * a[0], mx * b[0]);
                sigma_shear = [q * a[1], q * b[1]];
            }
        }
        let tau2 = flow_at_end / thickness_cm;
        let tau1 = flow_at_start / thickness_cm;
        let (flow1, flow2) = (flow_at_start, flow_at_end);
        flow_at_start = flow_at_end;
        let lower_walls = walls.as_ref().filter(|_| !on_roof);
        let path: Vec<SegmentPoint> = path
            .iter()
            .flat_map(|p| &p.points)
            .map(|p| {
                let distance = (p.y_cm * na_cos - p.x_cm * na_sin) - d_na;
                let mut sigma =
                    -(modulus * distance * eref_curvature * CM_PER_M / tab.e_ref_n_per_cm2);
                let mut flow = (p.ea_y * coefs.y - p.ea_x * coefs.x - p.ea * coefs.constant)
                    * neg_inv_det
                    + zone_start_flow;
                let mut sigma_shear = 0.0;
                if let Some((w, segment)) = &window_segment {
                    // the flow of a chord is known at the segment ends only
                    flow = flow1 + (flow2 - flow1) * p.arc_length_cm / g.arc_length_cm;
                    if input.mode != SectionMode::Horizontal {
                        let per_load = w.solution.sigma_per_load(segment.chord, modulus, p.y_cm);
                        sigma = mx * per_load[0];
                        sigma_shear = q * per_load[1];
                    }
                }
                SegmentPoint {
                    arc_length_cm: p.arc_length_cm,
                    x_cm: p.x_cm,
                    y_cm: p.y_cm,
                    sigma_n_per_cm2: sigma,
                    shear_flow_n_per_cm: flow,
                    sigma_torsion_n_per_cm2: lower_walls
                        .map_or(0.0, |w| mt * w.sigma_per_torque(modulus, p.x_cm, p.y_cm)),
                    sigma_shear_n_per_cm2: sigma_shear,
                }
            })
            .collect();
        let mut seg = Segment {
            cell,
            zone,
            x1_cm: g.x1_cm,
            y1_cm: g.y1_cm,
            x2_cm: g.x2_cm,
            y2_cm: g.y2_cm,
            laminate: g.laminate,
            connector: g.laminate == tab.connector_laminate,
            arc_length_cm: g.arc_length_cm,
            thickness_cm,
            shear_modulus_n_per_cm2: g.shear_modulus,
            density_g_per_cm3: g.density,
            sigma_start_n_per_cm2: sig1,
            sigma_end_n_per_cm2: sig2,
            tau_shear_start_n_per_cm2: tau1,
            tau_shear_end_n_per_cm2: tau2,
            tau_torsion_n_per_cm2: tau_t,
            shear_flow_start_n_per_cm: flow1,
            shear_flow_end_n_per_cm: flow2,
            torsion_flow_n_per_cm: torsion_flow,
            sigma_torsion_start_n_per_cm2: lower_walls
                .map_or(0.0, |w| mt * w.sigma_per_torque(modulus, g.x1_cm, g.y1_cm)),
            sigma_torsion_end_n_per_cm2: lower_walls
                .map_or(0.0, |w| mt * w.sigma_per_torque(modulus, g.x2_cm, g.y2_cm)),
            sigma_shear_start_n_per_cm2: sigma_shear[0],
            sigma_shear_end_n_per_cm2: sigma_shear[1],
            utilization_start: None,
            load_case_start: 0,
            utilization_end: None,
            load_case_end: 0,
            utilization_between: None,
            load_case_between: 0,
            path,
            contour_arc_cm,
        };
        if seg.connector {
            segments.push(seg);
            continue;
        }
        // utilization per load case
        let sigma_allow = tab.laminates.sigma_allow_n_per_cm2[lam_index];
        let tau_allow = tab.laminates.tau_allow_n_per_cm2[lam_index];
        // horizontal fuselage run: ratios of the same row from the vertical
        // run (both runs walk the same contour, so the rows correspond)
        let points = seg.path.len() + 2;
        let vertical_ratios = vertical
            .get(row_ratios.len())
            .and_then(Option::as_ref)
            .filter(|row| row.len() == points);
        let pair_without_vertical =
            input.mode == SectionMode::Horizontal && vertical_ratios.is_none();
        if sigma_allow == 0.0 || tau_allow == 0.0 || pair_without_vertical {
            // not evaluable: no allowables -> no utilization, no fake 0
            zero_allowable += 1;
            row_ratios.push(None);
            segments.push(seg);
            rows += 1;
            if rows > MAX_SEGMENT_ROWS {
                limit = true;
            }
            continue;
        }
        // reference: MX/Q envelope before the fuselage reordering
        let ratios = |sigma: f64, tau: f64, sigma_shear: f64| PointRatios {
            normal_of_moment: per_unit_load(sigma, input.moment_x_ref_n_m) / sigma_allow,
            shear_of_force: per_unit_load(tau, input.shear_force_ref_n) / tau_allow,
            normal_of_force: per_unit_load(sigma_shear, input.shear_force_ref_n) / sigma_allow,
        };
        let mut row = Vec::with_capacity(points);
        row.push(ratios(sig1, tau1, sigma_shear[0]));
        row.extend(seg.path.iter().map(|p| {
            ratios(
                p.sigma_n_per_cm2,
                p.shear_flow_n_per_cm / thickness_cm,
                p.sigma_shear_n_per_cm2,
            )
        }));
        row.push(ratios(sig2, tau2, sigma_shear[1]));
        // side-wall couple per unit torque: normal stress at the points
        // (wall bending) and wall shear; it replaces the torsion ratio
        let r_torsion = match lower_walls {
            Some(w) => w.tau_per_torque(&g) / tau_allow,
            None => per_unit_load(tau_t, input.torsion_moment_n_m) / tau_allow,
        };
        let couple_sigma = |point: usize| {
            lower_walls.map_or(0.0, |w| {
                let (x, y) = if point == 0 {
                    (g.x1_cm, g.y1_cm)
                } else {
                    seg.path
                        .get(point - 1)
                        .map_or((g.x2_cm, g.y2_cm), |p| (p.x_cm, p.y_cm))
                };
                w.sigma_per_torque(modulus, x, y) / sigma_allow
            })
        };
        // vertical fuselage run: no load-case loop
        let nlc = if input.mode == SectionMode::Vertical {
            0
        } else {
            input.lc_shear_force_n.len().saturating_sub(1)
        };
        // the governing load case of a point
        let governing = |point: usize| -> DesignLoadCase {
            let ratio = row[point];
            let couple = couple_sigma(point);
            let vertical_ratio = vertical_ratios.map_or(PointRatios::default(), |v| v[point]);
            let mut best = DesignLoadCase {
                load_case: 0,
                utilization: 0.0,
                utilization_normal: 0.0,
                utilization_shear: 0.0,
            };
            let mut best_squared = 0.0;
            // vertical loads (MX, Q) of the pair partner
            let (mut vertical_mx, mut vertical_q) = (0.0f64, 0.0f64);
            for lc in 1..=nlc {
                let (qlc, mxlc, mtlc) = (
                    input.lc_shear_force_n[lc],
                    input.lc_moment_x_n_m[lc],
                    -input.lc_torsion_moment_n_m[lc],
                );
                let pair = input.mode == SectionMode::Horizontal;
                if pair && lc % 2 == 1 {
                    // odd load case (vertical) of the pair: only remember it
                    (vertical_mx, vertical_q) = (mxlc, qlc);
                    continue;
                }
                let mut normal =
                    mxlc * ratio.normal_of_moment + qlc * ratio.normal_of_force + mtlc * couple;
                let mut shear = qlc * ratio.shear_of_force + mtlc * r_torsion;
                if pair {
                    normal += vertical_ratio.normal_of_moment * vertical_mx
                        + vertical_ratio.normal_of_force * vertical_q;
                    shear += vertical_ratio.shear_of_force * vertical_q;
                }
                let squared = normal * normal + shear * shear;
                if best_squared < squared {
                    best_squared = squared;
                    best = DesignLoadCase {
                        load_case: lc,
                        utilization: 0.0,
                        utilization_normal: normal,
                        utilization_shear: shear,
                    };
                }
            }
            best.utilization = best_squared.sqrt();
            best
        };
        let ends = [governing(0), governing(points - 1)];
        // the largest utilization between the ends, if it exceeds both
        let between = (1..points - 1)
            .map(governing)
            .filter(|p| ends.iter().all(|end| p.utilization > end.utilization))
            .reduce(|a, b| if b.utilization > a.utilization { b } else { a });
        (seg.utilization_start, seg.load_case_start) =
            (Some(ends[0].utilization), ends[0].load_case);
        (seg.utilization_end, seg.load_case_end) = (Some(ends[1].utilization), ends[1].load_case);
        if let Some(p) = &between {
            (seg.utilization_between, seg.load_case_between) = (Some(p.utilization), p.load_case);
        }
        for entry in ends.into_iter().chain(between) {
            if governing_design.is_none_or(|max| max.utilization < entry.utilization) {
                governing_design = Some(entry);
            }
        }
        for entry in ends {
            if max_j.is_none_or(|max| max < entry.utilization) {
                max_j = Some(entry.utilization);
                max_lc = entry.load_case;
            }
            if let Some(known) = design.iter_mut().find(|d| d.load_case == entry.load_case) {
                if entry.utilization - known.utilization > 0.0 {
                    *known = entry;
                }
            } else {
                if design.len() >= MAX_DESIGN_LOAD_CASES {
                    limit = true;
                }
                design.push(entry);
            }
        }
        row_ratios.push(Some(row));
        segments.push(seg);
        rows += 1;
        if rows > MAX_SEGMENT_ROWS {
            limit = true;
        }
    }
    let mut fibre_sigma = fibre_stress(
        tab,
        input,
        xs,
        ys,
        na_cos,
        na_sin,
        eref_curvature,
        num.fibre_kink_tolerance_rad,
    );
    // eref_curvature / E_ref / MX = |MX| hypot(exx, exy) / det / MX (at
    // MZ = 0); F19: without the sign of the envelope
    let mut bending_compliance = exx.hypot(exy) / det;
    let (mut q_int, mut qh_int, mut x_sc) = (q_int, qh_int, x_sc);
    let mut shear_stiffness_n = [shear_stiffness_vertical, shear_stiffness_horizontal];
    if let Some(w) = &window {
        let solution = &w.solution;
        bending_compliance =
            1.0 / (solution.effective_bending_stiffness_n_m2 * CM_PER_M * CM_PER_M);
        (q_int, qh_int) = (q * w.flow_check[0], qh * w.flow_check[1]);
        // sections symmetric about the middle (openings on both sides)
        x_sc = x_sc.map(|_| xs);
        let positive = |v: f64| Some(v).filter(|v| *v > 0.0 && v.is_finite());
        let [vertical, horizontal] = w.walls_shear_stiffness_n;
        shear_stiffness_n = [
            positive(solution.shear_stiffness_n(vertical)),
            positive(horizontal),
        ];
        if input.mode != SectionMode::Horizontal {
            // top and bottom of the contour
            let mut extremes = [(f64::NEG_INFINITY, 0.0), (f64::INFINITY, 0.0)];
            for s in &segments {
                for (y, sigma) in [
                    (
                        s.y1_cm,
                        s.sigma_start_n_per_cm2 + s.sigma_shear_start_n_per_cm2,
                    ),
                    (s.y2_cm, s.sigma_end_n_per_cm2 + s.sigma_shear_end_n_per_cm2),
                ] {
                    if y > extremes[0].0 {
                        extremes[0] = (y, sigma);
                    }
                    if y < extremes[1].0 {
                        extremes[1] = (y, sigma);
                    }
                }
            }
            fibre_sigma = extremes.map(|e| e.1);
        }
    }
    // neutral axis vertical (na_cos = 0): the line through XSC parallel to
    // it does not cross the height YS -> YSC = YS
    let y_sc = x_sc.map(|x_sc| {
        if na_cos != 0.0 {
            (x_sc - xs) * na_sin / na_cos + ys
        } else {
            ys
        }
    });
    Ok(StressReport {
        extreme_fibre_sigma_n_per_cm2: fibre_sigma,
        bending_compliance_per_n_cm2: bending_compliance,
        shear_centre_y_cm: y_sc,
        shear_force_check_n: q_int,
        horizontal_shear_force_check_n: qh_int,
        neutral_axis_angle_rad: na_angle,
        neutral_axis_distance_cm: d_na,
        shear_centre_x_cm: x_sc,
        cells,
        segments,
        design_load_cases: design,
        end_max_utilization: max_j,
        end_max_utilization_load_case: max_lc,
        governing: governing_design,
        max_utilization: governing_design.map(|g| g.utilization),
        max_utilization_load_case: governing_design.map_or(0, |g| g.load_case),
        limit_exceeded: limit,
        zero_allowable_segments: zero_allowable,
        torsion,
        row_stress_ratios: row_ratios,
        cell_shear_rhs,
        zone_torsion_flow_n_per_cm: zone_torsion,
        zone_closing_flow_n_per_cm: zone_closing,
        shear_stiffness_vertical_n: shear_stiffness_n[0],
        shear_stiffness_horizontal_n: shear_stiffness_n[1],
        cutout_walls: walls,
        window_bay: window.map(|w| w.solution),
    })
}

/// Extreme fibres: profile points in the centroid system, rotated onto the
/// neutral axis (u along, v distance); the points with the largest and the
/// smallest v (start values 0, strict comparisons). If the point is not at
/// the contour end and the normal angles to both neighbours differ by at
/// least `kink_tol`, a parabola v(u) is laid through the three points and
/// its vertex taken. Stress = -v eref_curvature 100 (N m -> N cm),
/// reference modulus.
#[allow(clippy::too_many_arguments)]
pub fn fibre_stress(
    tab: &SectionTables,
    input: &StationInput,
    xs: f64,
    ys: f64,
    na_cos: f64,
    na_sin: f64,
    eref_curvature: f64,
    kink_tol: f64,
) -> [f64; 2] {
    let point_count = tab.profile_points;
    if point_count == 0 {
        return [0.0; 2];
    }
    let mut u = vec![0.0; point_count + 2];
    let mut v = vec![0.0; point_count + 2];
    let (mut vmax, mut vmin) = (0.0, 0.0);
    let (mut imax, mut imin) = (1usize, 1usize);
    for p in 1..=point_count {
        let x_cm = tab.profile_x_pct[p] * input.x_factor * input.chord_m - xs;
        let y_cm = tab.profile_y_pct[p] * input.chord_m - ys;
        u[p] = na_cos * x_cm + na_sin * y_cm;
        v[p] = na_cos * y_cm - na_sin * x_cm;
        if v[p] > vmax {
            vmax = v[p];
            imax = p;
        }
        if v[p] < vmin {
            vmin = v[p];
            imin = p;
        }
    }
    let normal_angle = &tab.profile_normal_angle;
    let mut out = [0.0; 2];
    for (o, &i) in out.iter_mut().zip([imax, imin].iter()) {
        let mut v_extreme = v[i];
        if i != point_count
            && i != 1
            && (normal_angle[i] - normal_angle[i + 1]).abs() >= kink_tol
            && (normal_angle[i] - normal_angle[i - 1]).abs() >= kink_tol
        {
            // v = a u^2 + b u + c through the points i-1, i, i+1
            let (u0, u1, u2) = (u[i - 1], u[i], u[i + 1]);
            let secant_slope = (v[i] - v[i - 1]) / (u1 - u0);
            let a = ((v[i + 1] - (u2 - u0) * secant_slope) - v[i - 1]) / ((u2 - u1) * (u2 - u0));
            let c = (u1 * a - secant_slope) * u0 + v[i - 1];
            let b = secant_slope - (u0 + u1) * a;
            // vertex u = -b / (2 a)
            let vertex_u = -(b * 0.5) / a;
            v_extreme = (vertex_u * a + b) * vertex_u + c;
        }
        *o = -(v_extreme * eref_curvature * CM_PER_M);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Tolerance [-] of the 2x2 Gauss solution (values ~0.5..0.8, a few
    /// roundings): a few ulp, exposes any pivoting or substitution error.
    const GAUSS_TOL: f64 = 1e-15;

    #[test]
    fn gauss_solves_a_regular_system() {
        let mut matrix = vec![vec![4.0, -1.0], vec![-1.0, 3.0]];
        let mut rhs = vec![vec![1.0, 0.0], vec![2.0, 1.0]];
        gauss(&mut matrix, &mut rhs).unwrap();
        // [4 -1; -1 3] x = (1, 2) -> x = (5/11, 9/11)
        assert!((rhs[0][0] - 5.0 / 11.0).abs() < GAUSS_TOL);
        assert!((rhs[1][0] - 9.0 / 11.0).abs() < GAUSS_TOL);
    }

    #[test]
    fn gauss_rejects_a_singular_system() {
        // two cells sharing their whole wall: rows linearly dependent
        let mut matrix = vec![vec![2.0, -2.0], vec![-2.0, 2.0]];
        let mut rhs = vec![vec![1.0], vec![1.0]];
        let error = gauss(&mut matrix, &mut rhs).unwrap_err();
        assert!(
            matches!(error, WalkError::NotEvaluable(ref reason) if reason.contains("singulaer"))
        );
    }

    #[test]
    fn gauss_rejects_infinite_compliance() {
        let mut matrix = vec![vec![f64::INFINITY]];
        let mut rhs = vec![vec![1.0]];
        assert!(matches!(
            gauss(&mut matrix, &mut rhs),
            Err(WalkError::NotEvaluable(_))
        ));
    }
}
