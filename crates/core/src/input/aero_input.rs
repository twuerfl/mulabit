//! Input data of the aerodynamic, mass and load-case cards for the drawing
//! views -- pure data extraction from the [`Deck`] (no numerics): alpha
//! distributions (ALS/ALA) with the distribution number as in the
//! dispatcher, flap/aileron ranges detected from them, LADA and BALL cards.

use super::deck::Deck;
use super::{span_points, SpanPoint};
use crate::consts::RAD_TO_DEG;

/// An alpha distribution (ALS/ALA) as seen by the last MLTH card.
#[derive(Clone, Debug, PartialEq)]
pub struct AlphaDistribution {
    /// distribution number (1 = base distribution, as `Distribution::number`)
    pub number: usize,
    /// +1 symmetric (ALS), -1 antisymmetric (ALA)
    pub symmetry: i32,
    /// alpha(y) polygon; `value` = alpha [deg]
    pub alpha_deg: Vec<SpanPoint>,
    /// extra word -dcm/dalpha (odd word count of the set)
    pub minus_dcm_dalpha: Option<f64>,
    /// 0-based card line; None = implicit (base distribution, roll
    /// distribution)
    pub line: Option<usize>,
}

/// Linear alpha distribution 0 at the root, one radian (in degrees) at the
/// tip b/2 -- the value of the implicit base and roll distributions there.
fn unit_alpha_polygon(root_alpha_deg: f64, half_span_m: f64) -> Vec<SpanPoint> {
    vec![
        SpanPoint {
            y_m: 0.0,
            value: root_alpha_deg,
        },
        SpanPoint {
            y_m: half_span_m,
            value: RAD_TO_DEG,
        },
    ]
}

/// Alpha distributions of the last MLTH card (rules of the dispatcher: UMR
/// resets, ALS after ALA is rejected, before the first ALA the roll
/// distribution (0,0)-(b/2, 57.29578 deg) is inserted).
/// `half_span_m` = half span b/2 [m] (for the roll distribution).
pub fn alpha_distributions(deck: &Deck, half_span_m: f64) -> Vec<AlphaDistribution> {
    let base = |half_span_m: f64| AlphaDistribution {
        number: 1,
        symmetry: 1,
        alpha_deg: unit_alpha_polygon(RAD_TO_DEG, half_span_m),
        minus_dcm_dalpha: None,
        line: None,
    };
    let mut current = vec![base(half_span_m)];
    let mut at_mlth: Option<Vec<AlphaDistribution>> = None;
    for card in &deck.cards {
        match card.name.as_str() {
            "UMR" | "UMRA" => current = vec![base(half_span_m)],
            "ALS" | "ALA" => {
                let symmetry = if card.name == "ALS" { 1 } else { -1 };
                let has_ala = current.iter().any(|d| d.symmetry < 0);
                if symmetry > 0 && has_ala {
                    continue; // rejected by the dispatcher
                }
                if symmetry < 0 && !has_ala {
                    current.push(AlphaDistribution {
                        number: current.len() + 1,
                        symmetry: -1,
                        alpha_deg: unit_alpha_polygon(0.0, half_span_m),
                        minus_dcm_dalpha: None,
                        line: None,
                    });
                }
                let words = card.sets(1).into_iter().next().unwrap_or_default();
                current.push(AlphaDistribution {
                    number: current.len() + 1,
                    symmetry,
                    alpha_deg: span_points(&words),
                    minus_dcm_dalpha: (words.len() % 2 == 1).then(|| words[words.len() - 1]),
                    line: Some(card.line),
                });
            }
            "MLTH" => at_mlth = Some(current.clone()),
            _ => {}
        }
    }
    at_mlth.unwrap_or(current)
}

/// Span range of a flap / control surface, detected from jumps in the
/// alpha polygon (two points with the same y). The chordwise position is
/// not contained in the cards.
#[derive(Clone, Debug, PartialEq)]
pub struct ControlSurface {
    /// distribution number
    pub distribution: usize,
    /// +1 symmetric (flap), -1 antisymmetric (aileron)
    pub symmetry: i32,
    /// inner end of the range y [m]
    pub y_start_m: f64,
    /// outer end of the range y [m]
    pub y_end_m: f64,
    /// deflection alpha [deg] (mean over the range)
    pub alpha_deg: f64,
}

/// Ranges between jumps with alpha != 0.
pub fn control_surfaces(distributions: &[AlphaDistribution]) -> Vec<ControlSurface> {
    let mut out = Vec::new();
    for dist in distributions.iter().filter(|d| d.line.is_some()) {
        let pts = &dist.alpha_deg;
        let jump = |i: usize| -> bool {
            (i > 0 && pts[i - 1].y_m == pts[i].y_m && pts[i - 1].value != pts[i].value)
                || (i + 1 < pts.len()
                    && pts[i + 1].y_m == pts[i].y_m
                    && pts[i + 1].value != pts[i].value)
        };
        let mut i = 0;
        while i + 1 < pts.len() {
            let (start, next) = (pts[i], pts[i + 1]);
            if next.y_m > start.y_m
                && (start.value != 0.0 || next.value != 0.0)
                && (jump(i) || jump(i + 1))
            {
                // connected pieces with alpha != 0 up to the next jump
                let y_start_m = start.y_m;
                let mut j = i + 1;
                let mut alpha_integral = (start.value + next.value) * 0.5 * (next.y_m - start.y_m);
                while !jump(j) && j + 1 < pts.len() && pts[j + 1].y_m > pts[j].y_m {
                    alpha_integral +=
                        (pts[j].value + pts[j + 1].value) * 0.5 * (pts[j + 1].y_m - pts[j].y_m);
                    j += 1;
                }
                let y_end_m = pts[j].y_m;
                out.push(ControlSurface {
                    distribution: dist.number,
                    symmetry: dist.symmetry,
                    y_start_m,
                    y_end_m,
                    alpha_deg: if y_end_m > y_start_m {
                        alpha_integral / (y_end_m - y_start_m)
                    } else {
                        start.value
                    },
                });
                i = j;
            } else {
                i += 1;
            }
        }
    }
    out
}

/// LADA card (mass case): set 1 total mass, non-lifting mass, (y, dy) pairs
/// of the station spacing; set 2 shear-centre line (y, x); set 3 tail data.
#[derive(Clone, Debug, PartialEq)]
pub struct LadaCard {
    /// 0-based card line
    pub line: usize,
    /// total mass [kg]
    pub total_mass_kg: f64,
    /// non-lifting mass [kg]
    pub non_lifting_mass_kg: f64,
    /// station spacing: from y [m] on, step `value` = dy [m]
    pub station_spacing_m: Vec<SpanPoint>,
    /// shear-centre line as read; `value` = x [m]
    pub shear_center_x_m: Vec<SpanPoint>,
    /// set 3 as read (DXSP, DLH, CMNL, TLTW, FLTW, DXNR)
    pub tail_set: Vec<f64>,
    /// comment line before the card
    pub comment: String,
}

/// BALL card: ballast mass per length m'(y) [kg/m] and position x(y) [m].
#[derive(Clone, Debug, PartialEq)]
pub struct BallCard {
    /// 0-based card line
    pub line: usize,
    /// set 1: `value` = mass per length [kg/m]
    pub mass_per_length_kg_per_m: Vec<SpanPoint>,
    /// set 2: `value` = x [m]
    pub x_m: Vec<SpanPoint>,
    /// comment line before the card
    pub comment: String,
}

impl BallCard {
    /// Ballast mass of both wing halves [kg] (trapezoidal integral of
    /// m'(y), times 2).
    pub fn total_mass_kg(&self) -> f64 {
        2.0 * self
            .mass_per_length_kg_per_m
            .windows(2)
            .map(|w| 0.5 * (w[0].value + w[1].value) * (w[1].y_m - w[0].y_m))
            .sum::<f64>()
    }
}

/// All LADA cards of the deck.
pub fn lada_cards(deck: &Deck) -> Vec<LadaCard> {
    deck.cards_named("LADA")
        .map(|card| {
            let sets = card.sets(3);
            let first_set = sets.first().cloned().unwrap_or_default();
            LadaCard {
                line: card.line,
                total_mass_kg: first_set.first().copied().unwrap_or(0.0),
                non_lifting_mass_kg: first_set.get(1).copied().unwrap_or(0.0),
                station_spacing_m: span_points(first_set.get(2..).unwrap_or(&[])),
                shear_center_x_m: sets.get(1).map(|v| span_points(v)).unwrap_or_default(),
                tail_set: sets.get(2).cloned().unwrap_or_default(),
                comment: deck.comment_before(card.line),
            }
        })
        .collect()
}

/// All BALL cards of the deck.
pub fn ball_cards(deck: &Deck) -> Vec<BallCard> {
    deck.cards_named("BALL")
        .map(|card| {
            let sets = card.sets(2);
            BallCard {
                line: card.line,
                mass_per_length_kg_per_m: sets.first().map(|v| span_points(v)).unwrap_or_default(),
                x_m: sets.get(1).map(|v| span_points(v)).unwrap_or_default(),
                comment: deck.comment_before(card.line),
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn polys_and_surfaces() {
        let text = "UMR X               0 1 5 1 F\n0 0 5 0\nALS 0 0 0.93 0 0.93 16.6 3.2 16.6 3.2 0 5 0 0.025\nALA 0 0 3.2 0 3.2 8.33 4.75 8.33 4.75 0 5 0 0.025\nMLTH 3\n";
        let deck = Deck::parse(text);
        let dists = alpha_distributions(&deck, 5.0);
        assert_eq!(dists.len(), 4); // base, ALS, roll, ALA
        assert_eq!(dists[1].number, 2);
        assert_eq!(dists[2].line, None);
        assert_eq!(dists[3].symmetry, -1);
        assert_eq!(dists[3].minus_dcm_dalpha, Some(0.025));
        let surfaces = control_surfaces(&dists);
        assert_eq!(surfaces.len(), 2);
        assert_eq!(
            (
                surfaces[0].y_start_m,
                surfaces[0].y_end_m,
                surfaces[0].symmetry
            ),
            (0.93, 3.2, 1)
        );
        assert!((surfaces[0].alpha_deg - 16.6).abs() < 1e-12);
        assert_eq!(
            (
                surfaces[1].y_start_m,
                surfaces[1].y_end_m,
                surfaces[1].distribution
            ),
            (3.2, 4.75, 4)
        );
    }

    #[test]
    fn lada_ball() {
        let text = "LADA 1148 950 F\n0 0.68 0.68 0.025  F\n0 0.632 4.786 0.455  F\n0.242 3.691\nBALL 0 0 1 10 2 10 2 0  F\n0 0 1 0.3 2 0.3 2 0\n";
        let deck = Deck::parse(text);
        let lada = lada_cards(&deck);
        assert_eq!(lada[0].total_mass_kg, 1148.0);
        assert_eq!(
            lada[0].station_spacing_m,
            vec![
                SpanPoint {
                    y_m: 0.0,
                    value: 0.68
                },
                SpanPoint {
                    y_m: 0.68,
                    value: 0.025
                }
            ]
        );
        assert_eq!(lada[0].shear_center_x_m.len(), 2);
        let ball = ball_cards(&deck);
        assert_eq!(ball[0].mass_per_length_kg_per_m.len(), 4);
        assert!((ball[0].total_mass_kg() - 2.0 * 15.0).abs() < 1e-12);
        assert_eq!(ball[0].x_m.len(), 4);
    }
}
