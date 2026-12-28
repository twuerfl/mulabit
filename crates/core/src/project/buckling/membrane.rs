//! Membrane loads of a panel from the section stresses: the contour segments
//! divided into pieces over which the loads are linear. A segment of a
//! fuselage skin runs from one longeron or web to the next, e.g. from crown to
//! belly; the bending stress over it is a cosine and the shear flow has its
//! peak at the side, between two ends without shear.

use super::arc_curvature;
use crate::buckling::ritz::{LoadDistribution, PieceLoad};
use crate::consts::{MM_PER_CM, PI};
use crate::output::json::SolutionOut;

/// Largest angle [rad] over which the loads of a curved wall are taken as
/// linear: the bending stress of a ring is sigma_0 cos(angle), which a chord
/// over 15 degrees misses by at most 1 - cos(7.5 deg) = 0.9 %. Chosen by the
/// port: larger pieces lose the peak of the load between their ends, smaller
/// ones cost time.
const PIECE_ANGLE_RAD: f64 = 15.0 * PI / 180.0;

/// Pieces of a wall over the whole depth of the section [-]. In a straight
/// wall the bending stress is linear, but the shear flow is a parabola over
/// the depth; a chord over 1/6 of it misses at most 1/6^2 = 3 % of the rise.
/// Chosen by the port, as [`PIECE_ANGLE_RAD`].
const PIECES_OVER_DEPTH: f64 = 6.0;

/// A part of a contour segment over which the loads are taken as linear,
/// as fractions of the arc length of the segment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct PieceSpan {
    pub(super) segment: usize,
    pub(super) from: f64,
    pub(super) to: f64,
}

/// Depth of the section [cm]: extent of its contour in y.
pub(super) fn section_depth_cm(solution: &SolutionOut) -> f64 {
    let (low, high) = solution
        .outline
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), p| {
            (low.min(p.y_cm), high.max(p.y_cm))
        });
    high - low
}

/// Curvature 1/R [1/mm] of a segment taken as a circular arc, from arc and
/// chord of the outer contour; 0 for a web. The arc length of the segment
/// record does not belong to the chord of its end points: in a skin it lies on
/// the wall line inside (a 24 degree arc of a wall 1 mm inside R = 500 mm
/// would lose 15 % of its curvature, a short one all of it), and that of a web
/// goes on to the wall lines of the skins (a flat web would seem curved). A
/// sliver shorter than the wall is thick is a corner, no shell: 0.
pub(super) fn segment_curvature(solution: &SolutionOut, segment: usize) -> f64 {
    let s = &solution.segments[segment];
    let chord = (s.x2_cm - s.x1_cm).hypot(s.y2_cm - s.y1_cm);
    let arc = solution
        .segment_paths
        .get(segment)
        .map_or(0.0, |path| path.contour_arc_cm);
    if arc < s.thickness_cm {
        return 0.0;
    }
    arc_curvature(arc * MM_PER_CM, chord * MM_PER_CM)
}

/// The segments of a panel divided into equal parts of at most
/// [`PIECE_ANGLE_RAD`] and 1/[`PIECES_OVER_DEPTH`] of the section depth. The
/// division follows from the geometry alone, so it is the same for all load
/// cases and lay-ups. A segment without contour points between its ends (a
/// web, a short cap) stays one piece.
pub(super) fn piece_spans(
    run_segments: &[usize],
    solution: &SolutionOut,
    section_depth_cm: f64,
) -> Vec<PieceSpan> {
    let mut spans = Vec::new();
    for &segment in run_segments {
        let s = &solution.segments[segment];
        let path = solution.segment_paths.get(segment);
        let count = if path.is_none_or(|path| path.points.is_empty()) {
            1
        } else {
            let angle = segment_curvature(solution, segment) * s.arc_length_cm * MM_PER_CM;
            let depth_share = (s.y2_cm - s.y1_cm).abs() / section_depth_cm;
            (angle / PIECE_ANGLE_RAD)
                .max(PIECES_OVER_DEPTH * depth_share)
                .ceil()
                .max(1.0) as usize
        };
        let fraction = |k: usize| k as f64 / count as f64;
        spans.extend((0..count).map(|k| PieceSpan {
            segment,
            from: fraction(k),
            to: fraction(k + 1),
        }));
    }
    spans
}

/// Membrane loads [N/mm] of a section run over the pieces of a panel, from
/// the stresses at the contour points: of the bending moment, the shear force
/// and the torsion.
pub(super) fn membrane_loads(spans: &[PieceSpan], solution: &SolutionOut) -> [LoadDistribution; 3] {
    let per_cm_to_per_mm = 1.0 / MM_PER_CM;
    let mut loads = [(); 3].map(|_| LoadDistribution {
        pieces: Vec::with_capacity(spans.len()),
    });
    for span in spans {
        let s = &solution.segments[span.segment];
        let normal = |sigma: f64| sigma * s.thickness_cm * per_cm_to_per_mm;
        // (fraction of the arc, [N_x, N_xy of Q, N_x of Q, N_x of MT]); the
        // normal flows of Q (window row) and of MT (side-wall couple of a
        // cutout bay) go with the load-case factors of their shear flow
        let points: Vec<(f64, [f64; 4])> = solution
            .point_stresses(span.segment)
            .map(|p| {
                let values = [
                    normal(p.sigma_n_per_cm2),
                    p.shear_flow_n_per_cm * per_cm_to_per_mm,
                    normal(p.sigma_shear_n_per_cm2),
                    normal(p.sigma_torsion_n_per_cm2),
                ];
                (p.fraction, values)
            })
            .collect();
        let at = |fraction: f64| -> [f64; 4] {
            let next = points
                .partition_point(|p| p.0 < fraction)
                .clamp(1, points.len() - 1);
            let ((f0, before), (f1, after)) = (points[next - 1], points[next]);
            if fraction <= f0 || f1 <= f0 {
                return before;
            }
            if fraction >= f1 {
                return after;
            }
            let t = (fraction - f0) / (f1 - f0);
            [0, 1, 2, 3].map(|i| before[i] + t * (after[i] - before[i]))
        };
        let [start, end] = [at(span.from), at(span.to)];
        let torsion = s.torsion_flow_n_per_cm * per_cm_to_per_mm;
        let piece = |nx: usize, nxy: [f64; 2]| PieceLoad {
            nx: [start[nx], end[nx]],
            nxy,
            ..Default::default()
        };
        loads[0].pieces.push(piece(0, [0.0; 2]));
        loads[1].pieces.push(piece(2, [start[1], end[1]]));
        loads[2].pieces.push(piece(3, [torsion; 2]));
    }
    loads
}

#[cfg(test)]
pub(super) mod tests {
    use super::super::super::layup::ZoneOwner;
    use super::super::super::model::LayupZone;
    use super::super::super::ply_strength::for_each_load;
    use super::super::{Cut, CutCase, RunBasis};
    use super::*;
    use crate::buckling::ritz::{self, Along, Edges, Panel, PanelPiece, Terms};
    use crate::buckling::stiffness_from_abd;
    use crate::input::dlff::DlffReader;
    use crate::laminate::{abd, Lamina, PlyElastic};
    use crate::output::json::{section_output, SectionOut};
    use crate::params::Params;
    use crate::section::cards::SectionReader;
    use crate::section::fuselage::{contour, run_rump_with, Fuselage};

    /// Ring of the tests: radius [mm] of the outer contour, wall [mm].
    const RADIUS_MM: f64 = 500.0;
    const WALL_MM: f64 = 2.0;
    /// Contour points of the ring (3 degrees each).
    const POINTS: usize = 121;
    /// Agreement with the thin-ring formulas [-]: they take the radius of the
    /// contour, the section that of the wall 1 mm inside (0.2 % in R, 0.6 % in
    /// R^2 and R^3).
    const THIN_RING: f64 = 0.01;

    /// The ring under a vertical load, divided at the given positions of
    /// the partition (shell 1; search mode, % of the width).
    fn ring(regions: &[(i32, f64)]) -> SectionOut {
        ring_runs(regions)[0].clone()
    }

    /// The vertical and the horizontal run of [`ring`].
    pub(in super::super) fn ring_runs(regions: &[(i32, f64)]) -> [SectionOut; 2] {
        let at_41 = |head: &str, data: &str| format!("{head:<40}{data}\n");
        let mut text = at_41("SCHI 01 Test", "2500000 2500000 961538 1.9 29600 2780  N");
        text += &format!("SCHA 1 1 {WALL_MM}\nSTEG 0\n");
        for (i, (mode, x_pct)) in regions.iter().enumerate() {
            text += &format!("EINT {} 1 {mode} {x_pct:.4} 0\n", i + 1);
        }
        text += &at_41("RULA Test", "-1000 0 0 3.0  F");
        text += "0 0.5 4 0.5  1.0 2.0   N\n";
        text += &format!("RUMP  1.00 0.5 0.5 0.5 0.5 0.5  *P 0 0 {POINTS}\nENDE\n");
        let params = Params::default();
        let mut reader = DlffReader::from_bytes(text.into_bytes());
        let mut section = SectionReader::new(&params);
        let mut fuselage = Fuselage::default();
        while let Some(name) = reader.next_card() {
            match &name {
                b"SCHI" => section.card_schi(&mut reader, &params),
                b"SCHA" => {
                    section.card_scha(&mut reader, &params);
                }
                b"STEG" => section.card_steg(&mut reader),
                b"EINT" => section.card_eint(&mut reader),
                b"RULA" => {
                    fuselage.card_rula(&mut reader, &params);
                }
                b"RUMP" => {
                    let card = section.card_rump(&mut reader).unwrap();
                    let result =
                        run_rump_with(&mut section, &fuselage, &card, &params, contour).unwrap();
                    return [&result.vertical, &result.horizontal]
                        .map(|run| section_output(0, run));
                }
                _ => {}
            }
        }
        panic!("no RUMP card")
    }

    /// Right side -> crown -> (left side) -> belly -> right side.
    const COARSE: [(i32, f64); 3] = [(1, 0.0), (2, 0.0), (2, 50.0)];

    /// Indices of the walls (segments without the rigid connectors).
    fn walls(solution: &SolutionOut) -> Vec<usize> {
        (0..solution.segments.len())
            .filter(|&i| !solution.segments[i].connector)
            .collect()
    }

    fn value_at(pieces: &[f64], loads: &[[f64; 2]], s_mm: f64) -> f64 {
        let mut start = 0.0;
        for (width, load) in pieces.iter().zip(loads) {
            if s_mm <= start + width {
                return load[0] + (load[1] - load[0]) * (s_mm - start) / width;
            }
            start += width;
        }
        panic!("outside the panel")
    }

    /// Ring under bending M and shear force V about its horizontal axis:
    /// sigma t = M/(pi R^2) cos(angle from the crown), so 0.7071 of the crown
    /// value at 45 degrees where the chord from crown to side gives 0.5; the
    /// shear flow is V/(pi R) sin(angle): V/(pi R) at the side, while both
    /// ends of the segment from crown to belly are free of shear.
    #[test]
    fn loads_of_a_ring_between_the_segment_ends() {
        let section = ring(&COARSE);
        let solution = section.solution.as_ref().unwrap();
        let depth = section_depth_cm(solution);
        assert!((depth - 0.2 * RADIUS_MM).abs() < 1e-6, "{depth}");
        let segment = walls(solution)[1];
        let spans = piece_spans(&[segment], solution, depth);
        // half circle in pieces of 15 degrees (the arc on the wall line is
        // a little shorter than that of the contour)
        assert!((11..=12).contains(&spans.len()), "{}", spans.len());
        let arc_mm = solution.segments[segment].arc_length_cm * MM_PER_CM;
        let widths: Vec<f64> = spans.iter().map(|p| arc_mm * (p.to - p.from)).collect();
        let [bending, shear, _] = membrane_loads(&spans, solution);
        let nx: Vec<[f64; 2]> = bending.pieces.iter().map(|p| p.nx).collect();
        let nxy: Vec<[f64; 2]> = shear.pieces.iter().map(|p| p.nxy).collect();
        let area_mm2 = PI * RADIUS_MM * RADIUS_MM;
        let crown = section.loads.bending_moment_x_n_m.abs() * 1000.0 / area_mm2;
        let side = section.loads.shear_force_n.abs() / (PI * RADIUS_MM);
        assert!(crown > 0.0 && side > 0.0);
        let close = |found: f64, expected: f64, what: &str| {
            assert!(
                (found.abs() - expected).abs() <= THIN_RING * expected,
                "{what}: {found} against {expected}"
            );
        };
        close(value_at(&widths, &nx, 0.0), crown, "crown");
        close(
            value_at(&widths, &nx, 0.25 * arc_mm),
            0.5_f64.sqrt() * crown,
            "45 degrees",
        );
        close(value_at(&widths, &nxy, 0.5 * arc_mm), side, "side");
        close(
            value_at(&widths, &nxy, arc_mm / 6.0),
            0.5 * side,
            "30 degrees",
        );
        for end in [nxy[0][0], nxy[nxy.len() - 1][1]] {
            assert!(end.abs() < THIN_RING * side, "{end}");
        }
    }

    /// The strength checks see the shear peak at the side of the ring, V/(pi R)
    /// = 0.637 V/R N/mm, although both ends of its one wall (crown to belly)
    /// are free of shear:
    /// * loads of the ply check: largest N_xy = V/(pi R), and there no N_x,
    /// * section utilization: J = V/(pi R t)/tau_allow at the side against
    ///   M/(pi R^2 t)/sigma_allow at the crown (J^2 = J_crown^2 cos^2 + J_side^2
    ///   sin^2 has no larger value between them).
    #[test]
    fn strength_checks_see_the_shear_peak_between_the_ends() {
        let runs = ring_runs(&COARSE);
        let solution = runs[0].solution.as_ref().unwrap();
        let wall = walls(solution)[1];
        let (shear_n, moment_nmm) = (
            runs[0].loads.shear_force_n.abs(),
            runs[0].loads.bending_moment_x_n_m.abs() * 1000.0,
        );
        let side = shear_n / (PI * RADIUS_MM);
        let crown = moment_nmm / (PI * RADIUS_MM * RADIUS_MM);
        let project = crate::project::from_json(include_str!(
            "../../../../../examples/varieze/VARIEZE_PROJECT.json"
        ))
        .unwrap();
        let zones = [LayupZone {
            name: "skin".into(),
            label: None,
            shell: i64::from(solution.segments[wall].laminate),
            stack: "any".into(),
            pse: false,
        }];
        let owner = ZoneOwner {
            key: "ring".into(),
            path: String::new(),
            structure: &[],
            box_layout: None,
            hinge_spar: false,
            zones: &zones,
            reference_y_m: 0.0,
            distributions_allowed: false,
        };
        let cut = Cut {
            section_index: 0,
            position_m: 1.0,
            runs: vec![RunBasis {
                section: &runs[0],
                factors: vec![[1.0; 3]],
            }],
            cases: vec![CutCase {
                number: 1,
                title: None,
            }],
        };
        let mut points = Vec::new();
        for_each_load(&project, &owner, &cut, None, |p| {
            if p.segment == wall {
                points.push(p.load);
            }
        });
        let peak = points.iter().max_by(|a, b| a[2].total_cmp(&b[2])).unwrap();
        assert!((peak[2] / side - 1.0).abs() < THIN_RING, "{peak:?} {side}");
        assert!(peak[0].abs() < 0.03 * crown, "{peak:?} {crown}");
        for end in [points[0], points[points.len() - 1]] {
            assert!(end[2].abs() < THIN_RING * side, "{end:?}");
        }
        // the horizontal run evaluates the load case; allowables of the SCHI
        // card: 296 and 27.8 MPa
        let solution = runs[1].solution.as_ref().unwrap();
        let s = &solution.segments[wall];
        let of_side = side / WALL_MM / 27.8;
        let of_crown = crown / WALL_MM / 296.0;
        assert!(of_side > 2.5 * of_crown);
        for (found, expected) in [
            (s.utilization_start, of_crown),
            (s.utilization_between, of_side),
            (s.utilization_end, of_crown),
            (solution.max_utilization, of_side),
        ] {
            let ratio = found.unwrap() / expected;
            assert!((ratio - 1.0).abs() < THIN_RING, "{found:?} {expected}");
        }
        assert_eq!(s.load_case_between, Some(2));
    }

    /// The curvature is that of the contour, for a long segment as for a short
    /// one, whose wall line is shorter than its chord on the contour.
    #[test]
    fn curvature_of_the_ring() {
        for regions in [
            COARSE.to_vec(),
            // 6 degrees on both sides of the crown, the rest as before
            vec![(1, 5.2264), (1, -5.2264), (2, 0.0), (2, 50.0)],
        ] {
            let section = ring(&regions);
            let solution = section.solution.as_ref().unwrap();
            for i in walls(solution) {
                let radius = 1.0 / segment_curvature(solution, i);
                assert!((radius / RADIUS_MM - 1.0).abs() < 2e-3, "{i}: {radius}");
            }
        }
    }

    /// The factor of the panel from crown to belly does not depend on the
    /// number of segments the contour is divided into (one or seven).
    #[test]
    fn panel_factor_does_not_depend_on_the_partition() {
        let fine: Vec<(i32, f64)> = [0.0_f64, 24.0, 48.0, 72.0]
            .iter()
            .map(|angle| (1, -50.0 * angle.to_radians().sin()))
            .chain(
                [72.0_f64, 48.0, 24.0]
                    .iter()
                    .map(|angle| (2, -50.0 * angle.to_radians().sin())),
            )
            .chain([(2, 0.0), (2, 50.0)])
            .collect();
        let wall = abd(&[Lamina {
            elastic: PlyElastic {
                e1_mpa: 25_000.0,
                e2_mpa: 25_000.0,
                g12_mpa: 25_000.0 / 2.6,
                nu12: 0.3,
            },
            thickness_mm: WALL_MM,
            angle_deg: 0.0,
            strength: None,
        }]);
        let factor = |regions: &[(i32, f64)], segments: std::ops::Range<usize>| {
            let section = ring(regions);
            let solution = section.solution.as_ref().unwrap();
            let segments = walls(solution)[segments].to_vec();
            let spans = piece_spans(&segments, solution, section_depth_cm(solution));
            let pieces = spans
                .iter()
                .map(|p| {
                    let s = &solution.segments[p.segment];
                    PanelPiece {
                        width_mm: s.arc_length_cm * MM_PER_CM * (p.to - p.from),
                        stiffness: stiffness_from_abd(&wall, None),
                        curvature_per_mm: segment_curvature(solution, p.segment),
                    }
                })
                .collect();
            let panel = Panel {
                pieces,
                edges: Edges::SimplySupported,
            };
            let loads = membrane_loads(&spans, solution);
            let along = Along::Finite { length_mm: 1000.0 };
            let terms = Terms {
                along: 8,
                across: 14,
            };
            [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [1.0, 1.0, 0.0]]
                .map(|c| ritz::single_critical_factor(&panel, &loads, &c, along, terms).unwrap())
        };
        let coarse = factor(&COARSE, 1..2);
        let fine = factor(&fine, 1..8);
        for (a, b) in coarse.iter().zip(&fine) {
            assert!((a / b - 1.0).abs() < 0.02, "{coarse:?} {fine:?}");
        }
    }
}
