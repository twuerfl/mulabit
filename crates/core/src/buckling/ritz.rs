//! Rayleigh-Ritz buckling of a (curved, sandwich, anisotropic,
//! unsymmetric) panel under combined membrane loads. Theory and
//! assumptions: docs/BUCKLING.md.
//!
//! Panel axes: x along the panel (span, fuselage axis), y across it along
//! the contour (0 .. b), z = outward normal (the first stack layer is
//! outside). The panel consists of pieces across the width, each with its
//! own stiffness, curvature 1/R_y and linearly varying loads, so a web
//! under bending (N_x linear over the depth) or a skin with a shear-flow
//! gradient is one panel.
//!
//! Energy (Donnell shallow shell, first-order shear deformation when the
//! stack is a sandwich):
//!
//! * membrane strains eps_x = u,x, eps_y = v,y + w/R, gamma_xy = u,y + v,x;
//! * curvatures kappa = (-w,xx, -w,yy, -2 w,xy) (classical), or
//!   (psi_x,x, psi_y,y, psi_x,y + psi_y,x) with the transverse shear strains
//!   gamma_xz = w,x + psi_x, gamma_yz = w,y + psi_y (sandwich);
//! * U = 1/2 INT [eps^T A eps + 2 eps^T B kappa + kappa^T D kappa
//!   + gamma^T A_s gamma] dA (full A, B, D including A16, B16, D16, D26);
//! * load potential V = 1/2 INT [N_x w,x^2 + 2 N_xy w,x w,y + N_y w,y^2] dA
//!   (tension positive).
//!
//! The displacements are double series of one-dimensional functions
//! ([`super::basis`]); (K + lambda G) q = 0 gives the load factor lambda of
//! the applied loads. u, v, psi carry no load term, so they are condensed
//! statically (K* = K_ww - K_wr K_rr^-1 K_rw) and the eigenproblem has only
//! the w unknowns. Properties depend only on y, so every matrix entry is a
//! product of an x integral and a y integral.

use super::basis::{self, Family, Tabulated};
use super::eigen::{self, Matrix};
use crate::consts::PI;
use crate::laminate::Matrix3;

/// Edge condition of all four edges (long panel: the two long edges).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Edges {
    /// w = 0, M_n = 0; in-plane: tangential displacement 0, normal force 0
    /// (Navier type, "S2").
    SimplySupported,
    /// w = 0, w,n = 0 (psi = 0 for a sandwich); in-plane as simply
    /// supported.
    Clamped,
}

/// Stiffness of a panel piece (CLT, mm and N).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PanelStiffness {
    /// A [N/mm], B [N], D [N mm] (laminate axes, first layer outside).
    pub a: Matrix3,
    pub b: Matrix3,
    pub d: Matrix3,
    /// Transverse shear stiffness [A55 (xz), A44 (yz), A45 (coupling)]
    /// [N/mm] of a sandwich (first-order shear deformation); None: classical
    /// plate (Kirchhoff).
    pub transverse_shear: Option<[f64; 3]>,
}

/// A piece of the panel width.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PanelPiece {
    pub width_mm: f64,
    pub stiffness: PanelStiffness,
    /// Curvature 1/R across the panel [1/mm] (0: flat; positive: convex
    /// outward, e.g. a D-nose or a fuselage shell).
    pub curvature_per_mm: f64,
}

/// Membrane loads of one piece, linear from its start to its end
/// [N/mm, tension positive].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PieceLoad {
    pub nx: [f64; 2],
    pub ny: [f64; 2],
    pub nxy: [f64; 2],
}

/// A load distribution over the panel (one entry per piece); the load of a
/// load case is a linear combination of distributions.
#[derive(Clone, Debug, PartialEq)]
pub struct LoadDistribution {
    pub pieces: Vec<PieceLoad>,
}

impl LoadDistribution {
    /// The same load on every piece (constant over the width).
    pub fn uniform(pieces: usize, nx: f64, ny: f64, nxy: f64) -> Self {
        LoadDistribution {
            pieces: vec![
                PieceLoad {
                    nx: [nx; 2],
                    ny: [ny; 2],
                    nxy: [nxy; 2],
                };
                pieces
            ],
        }
    }
}

/// A panel across its width.
#[derive(Clone, Debug, PartialEq)]
pub struct Panel {
    pub pieces: Vec<PanelPiece>,
    pub edges: Edges,
}

impl Panel {
    pub fn width_mm(&self) -> f64 {
        self.pieces.iter().map(|p| p.width_mm).sum()
    }

    /// Largest laminate thickness estimate sqrt(12 D11/A11) [mm] (used for
    /// the shortest admissible wavelength).
    pub(super) fn bending_thickness_mm(&self) -> f64 {
        self.pieces
            .iter()
            .map(|p| {
                let (a11, d11) = (p.stiffness.a[0][0], p.stiffness.d[0][0]);
                if a11 > 0.0 {
                    (12.0 * d11 / a11).sqrt()
                } else {
                    0.0
                }
            })
            .fold(0.0, f64::max)
    }
}

/// Along-the-panel domain of the series.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Along {
    /// Finite panel of length a [mm] between ribs/frames.
    Finite { length_mm: f64 },
    /// Infinitely long panel, mode periodic with the half-wavelength l
    /// [mm] (wave number pi/l).
    Wave { half_wavelength_mm: f64 },
}

/// Number of series terms along (x) and across (y) the panel.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Terms {
    pub along: usize,
    pub across: usize,
}

/// |B| entries below this fraction of max|A| times the thickness, and
/// curvatures below this fraction of 1/b, are treated as zero for the
/// decision whether the in-plane displacements u, v enter the model [-].
/// Chosen by the port: then w and (u, v) decouple up to rounding, the
/// condensation would not change lambda; any real coupling or curvature
/// is orders of magnitude larger.
pub const MEMBRANE_COUPLING_NEGLIGIBLE: f64 = 1e-9;

/// Smallest |mu| of the reduced problem relative to max|A| that counts as
/// a negative eigenvalue (buckling possible) [-]. Chosen by the port:
/// rounding of the reduction is ~1e-15; a load without any compressive
/// part gives mu >= 0 up to that noise and is reported as "no
/// buckling" instead of an astronomically large lambda.
pub const NEGATIVE_EIGENVALUE_RELATIVE: f64 = 1e-11;

/// Transverse shear stiffness of a piece without a core inside a
/// sandwich panel model: k A66 with the Reissner-Mindlin shear correction
/// k = 5/6 (homogeneous section; E. Reissner, J. Appl. Mech. 12, 1945).
const SHEAR_CORRECTION: f64 = 5.0 / 6.0;

/// Gauss points per piece across the panel in addition to two per series
/// term [-]: the integrands are products of two trial functions of at most
/// `across` half-waves; 2 per term plus this reserve integrates them to
/// rounding. Chosen by the port (checked by the closed-form tests).
const QUADRATURE_RESERVE: usize = 8;

/// Points of the periodic rule over one wavelength [-]: products of two
/// first-harmonic functions are trigonometric polynomials of degree 2,
/// integrated exactly by any uniform rule with more than 2 points.
const PERIODIC_POINTS: usize = 8;

/// Derivative orders (dx, dy) of the two w factors and the load picked
/// from a piece, of one term of the load potential.
type LoadProduct = (usize, usize, usize, usize, fn(&PieceLoad) -> [f64; 2]);

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Field {
    W,
    U,
    V,
    Px,
    Py,
}

/// One contribution to a generalized strain: scale * d^(dx+dy) field /
/// dx^dx dy^dy (times the curvature 1/R if `curvature`).
#[derive(Clone, Copy, Debug)]
struct Term {
    field: Field,
    dx: usize,
    dy: usize,
    scale: f64,
    curvature: bool,
}

const fn term(field: Field, dx: usize, dy: usize, scale: f64) -> Term {
    Term {
        field,
        dx,
        dy,
        scale,
        curvature: false,
    }
}

/// Generalized strains (eps_x, eps_y, gamma_xy, kappa_x, kappa_y,
/// kappa_xy, gamma_xz, gamma_yz) of the model.
fn strain_terms(membrane: bool, shear: bool) -> Vec<Vec<Term>> {
    let mut comps: Vec<Vec<Term>> = vec![Vec::new(); 8];
    if membrane {
        comps[0] = vec![term(Field::U, 1, 0, 1.0)];
        comps[1] = vec![
            term(Field::V, 0, 1, 1.0),
            Term {
                curvature: true,
                ..term(Field::W, 0, 0, 1.0)
            },
        ];
        comps[2] = vec![term(Field::U, 0, 1, 1.0), term(Field::V, 1, 0, 1.0)];
    }
    if shear {
        comps[3] = vec![term(Field::Px, 1, 0, 1.0)];
        comps[4] = vec![term(Field::Py, 0, 1, 1.0)];
        comps[5] = vec![term(Field::Px, 0, 1, 1.0), term(Field::Py, 1, 0, 1.0)];
        comps[6] = vec![term(Field::W, 1, 0, 1.0), term(Field::Px, 0, 0, 1.0)];
        comps[7] = vec![term(Field::W, 0, 1, 1.0), term(Field::Py, 0, 0, 1.0)];
    } else {
        comps[3] = vec![term(Field::W, 2, 0, -1.0)];
        comps[4] = vec![term(Field::W, 0, 2, -1.0)];
        comps[5] = vec![term(Field::W, 1, 1, -2.0)];
    }
    comps
}

/// Entry (r, s) of the 8 x 8 constitutive matrix of a piece.
fn constitutive(stiffness: &PanelStiffness, shear: bool, r: usize, s: usize) -> f64 {
    match (r, s) {
        (0..=2, 0..=2) => stiffness.a[r][s],
        (0..=2, 3..=5) => stiffness.b[r][s - 3],
        (3..=5, 0..=2) => stiffness.b[s][r - 3],
        (3..=5, 3..=5) => stiffness.d[r - 3][s - 3],
        (6, 6) | (7, 7) if shear => match stiffness.transverse_shear {
            Some(values) => values[r - 6],
            None => SHEAR_CORRECTION * stiffness.a[2][2],
        },
        (6, 7) | (7, 6) if shear => stiffness.transverse_shear.map_or(0.0, |v| v[2]),
        _ => 0.0,
    }
}

/// Quadrature across the panel: (y, weight, piece, fraction within the
/// piece).
struct AcrossRule {
    y: Vec<f64>,
    weight: Vec<f64>,
    piece: Vec<usize>,
    fraction: Vec<f64>,
}

fn across_rule(panel: &Panel, terms: usize) -> AcrossRule {
    let mut rule = AcrossRule {
        y: Vec::new(),
        weight: Vec::new(),
        piece: Vec::new(),
        fraction: Vec::new(),
    };
    let mut start = 0.0;
    let per_piece = 2 * terms + QUADRATURE_RESERVE;
    for (index, piece) in panel.pieces.iter().enumerate() {
        let end = start + piece.width_mm;
        let (nodes, weights) = basis::gauss_legendre(per_piece, start, end);
        for (y, w) in nodes.into_iter().zip(weights) {
            rule.fraction.push((y - start) / piece.width_mm);
            rule.y.push(y);
            rule.weight.push(w);
            rule.piece.push(index);
        }
        start = end;
    }
    rule
}

/// Functions of a field along the panel.
fn along_family(field: Field, edges: Edges, along: Along) -> Family {
    match (along, edges) {
        (Along::Wave { half_wavelength_mm }, _) => Family::Periodic {
            wave_number: PI / half_wavelength_mm,
        },
        (Along::Finite { .. }, Edges::SimplySupported) => match field {
            Field::W | Field::V | Field::Py => Family::Sine,
            Field::U | Field::Px => Family::Cosine,
        },
        (Along::Finite { .. }, Edges::Clamped) => match field {
            Field::W => Family::ClampedBeam,
            Field::U => Family::Cosine,
            Field::V | Field::Px | Field::Py => Family::Sine,
        },
    }
}

/// Functions of a field across the panel.
fn across_family(field: Field, edges: Edges) -> Family {
    match (edges, field) {
        (Edges::SimplySupported, Field::W | Field::U | Field::Px) => Family::Sine,
        (Edges::SimplySupported, Field::V | Field::Py) => Family::Cosine,
        (Edges::Clamped, Field::W) => Family::ClampedBeam,
        (Edges::Clamped, Field::V) => Family::Cosine,
        (Edges::Clamped, Field::U | Field::Px | Field::Py) => Family::Sine,
    }
}

struct FieldTables<'a> {
    field: Field,
    offset: usize,
    x: Tabulated,
    y: &'a Tabulated,
}

impl FieldTables<'_> {
    fn dofs(&self) -> usize {
        self.x.count * self.y.count
    }
}

/// Stiffness K* (w unknowns, after condensation) and load matrices of one
/// along-configuration, reduced with the Cholesky factor of K*.
pub struct Prepared {
    /// A_i = L^-1 G_i L^-T per load distribution.
    reduced: Vec<Matrix>,
    /// Smallest and largest eigenvalue of every A_i (Weyl bounds).
    extremes: Vec<(f64, f64)>,
}

impl Prepared {
    /// Lower bound of lambda_cr for the coefficients (Weyl's inequality:
    /// mu_min(sum c_i A_i) >= sum mu_min(c_i A_i)); None: no buckling is
    /// possible. Used to skip load cases that cannot govern.
    pub fn lower_bound(&self, coefficients: &[f64]) -> Option<f64> {
        let mu: f64 = self
            .extremes
            .iter()
            .zip(coefficients)
            .map(|(&(low, high), &c)| if c >= 0.0 { c * low } else { c * high })
            .sum();
        let scale: f64 = self
            .extremes
            .iter()
            .zip(coefficients)
            .map(|(&(low, high), &c)| c.abs() * low.abs().max(high.abs()))
            .sum();
        (mu < -NEGATIVE_EIGENVALUE_RELATIVE * scale).then(|| -1.0 / mu)
    }
}

/// The model needs the in-plane displacements (curvature or B coupling).
fn needs_membrane(panel: &Panel) -> bool {
    let width = panel.width_mm();
    panel.pieces.iter().any(|p| {
        let s = &p.stiffness;
        let a_max = s.a.iter().flatten().fold(0.0_f64, |m, v| m.max(v.abs()));
        let h = (12.0 * s.d[0][0].abs() / s.a[0][0].abs().max(f64::MIN_POSITIVE)).sqrt();
        let b_max = s.b.iter().flatten().fold(0.0_f64, |m, v| m.max(v.abs()));
        b_max > MEMBRANE_COUPLING_NEGLIGIBLE * a_max * h
            || p.curvature_per_mm.abs() * width > MEMBRANE_COUPLING_NEGLIGIBLE
    })
}

/// x integral INT w a^(da)_i b^(db)_k dx over the along rule.
fn x_integral(x_weights: &[f64], a: &Tabulated, da: usize, b: &Tabulated, db: usize) -> Vec<f64> {
    let mut out = vec![0.0; a.count * b.count];
    for (q, &w) in x_weights.iter().enumerate() {
        let (va, vb) = (&a.values[da][q], &b.values[db][q]);
        for i in 0..a.count {
            let wi = w * va[i];
            for k in 0..b.count {
                out[i * b.count + k] += wi * vb[k];
            }
        }
    }
    out
}

/// y integral INT weight a^(da)_j b^(db)_l dy over the across rule.
fn y_integral(
    rule: &AcrossRule,
    a: &Tabulated,
    da: usize,
    b: &Tabulated,
    db: usize,
    weight: &dyn Fn(usize) -> f64,
) -> Vec<f64> {
    let mut out = vec![0.0; a.count * b.count];
    for q in 0..rule.y.len() {
        let w = rule.weight[q] * weight(q);
        if w == 0.0 {
            continue;
        }
        let (va, vb) = (&a.values[da][q], &b.values[db][q]);
        for j in 0..a.count {
            let wj = w * va[j];
            for l in 0..b.count {
                out[j * b.count + l] += wj * vb[l];
            }
        }
    }
    out
}

/// Add s * ix (x) iy into the block of the fields a, b.
fn scatter(m: &mut Matrix, ta: &FieldTables, tb: &FieldTables, ix: &[f64], iy: &[f64], s: f64) {
    let (nya, nyb) = (ta.y.count, tb.y.count);
    for i in 0..ta.x.count {
        for k in 0..tb.x.count {
            let xv = s * ix[i * tb.x.count + k];
            if xv == 0.0 {
                continue;
            }
            for j in 0..nya {
                let row = ta.offset + i * nya + j;
                for l in 0..nyb {
                    let col = tb.offset + k * nyb + l;
                    m[(row, col)] += xv * iy[j * nyb + l];
                }
            }
        }
    }
}

/// Product of two fields in the energy or the load potential: the x
/// derivatives of both and the integral across the panel.
struct Block {
    /// Indices into [`Across::fields`].
    a: usize,
    b: usize,
    dxa: usize,
    dxb: usize,
    /// INT weight a^(dy)_j b^(dy)_l dy, all terms with the same x
    /// derivatives summed.
    iy: Vec<f64>,
}

/// Add an integral to the block with the same fields and x derivatives.
fn add_block(blocks: &mut Vec<Block>, new: Block) {
    let key = |b: &Block| (b.a, b.b, b.dxa, b.dxb);
    match blocks.iter_mut().find(|b| key(b) == key(&new)) {
        Some(block) => {
            for (sum, v) in block.iy.iter_mut().zip(&new.iy) {
                *sum += v;
            }
        }
        None => blocks.push(new),
    }
}

/// Everything of the Ritz model that does not depend on the length or the
/// half-wavelength: the functions and integrals across the panel, shared
/// by all wavelengths of a long panel.
struct Across<'a> {
    panel: &'a Panel,
    rule: AcrossRule,
    membrane: bool,
    shear: bool,
    /// Functions across the panel per field, w first.
    fields: Vec<(Field, Tabulated)>,
    /// Stiffness blocks, built when a factor is not in the cache.
    stiffness: std::cell::OnceCell<Vec<Block>>,
}

impl<'a> Across<'a> {
    /// None: a panel without width.
    fn new(panel: &'a Panel, terms: usize) -> Option<Self> {
        let width = panel.width_mm();
        if width <= 0.0 || panel.pieces.is_empty() {
            return None;
        }
        let rule = across_rule(panel, terms);
        let membrane = needs_membrane(panel);
        let shear = panel
            .pieces
            .iter()
            .any(|p| p.stiffness.transverse_shear.is_some());
        let mut fields = vec![Field::W];
        if membrane {
            fields.extend([Field::U, Field::V]);
        }
        if shear {
            fields.extend([Field::Px, Field::Py]);
        }
        let fields = fields
            .into_iter()
            .map(|f| {
                let family = across_family(f, panel.edges);
                (f, basis::tabulate(family, terms, width, &rule.y))
            })
            .collect();
        Some(Across {
            panel,
            rule,
            membrane,
            shear,
            fields,
            stiffness: std::cell::OnceCell::new(),
        })
    }

    fn index(&self, field: Field) -> usize {
        self.fields
            .iter()
            .position(|(f, _)| *f == field)
            .expect("field present")
    }

    /// The blocks of the strain energy.
    fn stiffness_blocks(&self) -> &[Block] {
        self.stiffness.get_or_init(|| {
            let pieces = &self.panel.pieces;
            let rule = &self.rule;
            let comps = strain_terms(self.membrane, self.shear);
            let mut blocks = Vec::new();
            for r in 0..8 {
                for s in 0..8 {
                    let c: Vec<f64> = pieces
                        .iter()
                        .map(|p| constitutive(&p.stiffness, self.shear, r, s))
                        .collect();
                    if c.iter().all(|v| *v == 0.0) {
                        continue;
                    }
                    for ta in &comps[r] {
                        for tb in &comps[s] {
                            let (a, b) = (self.index(ta.field), self.index(tb.field));
                            let scale = ta.scale * tb.scale;
                            let iy = y_integral(
                                rule,
                                &self.fields[a].1,
                                ta.dy,
                                &self.fields[b].1,
                                tb.dy,
                                &|q| {
                                    let piece = rule.piece[q];
                                    let factor = |t: &Term| {
                                        if t.curvature {
                                            pieces[piece].curvature_per_mm
                                        } else {
                                            1.0
                                        }
                                    };
                                    scale * c[piece] * factor(ta) * factor(tb)
                                },
                            );
                            add_block(
                                &mut blocks,
                                Block {
                                    a,
                                    b,
                                    dxa: ta.dx,
                                    dxb: tb.dx,
                                    iy,
                                },
                            );
                        }
                    }
                }
            }
            blocks
        })
    }

    /// The blocks of the load potential INT [N_x w,x^2 + 2 N_xy w,x w,y +
    /// N_y w,y^2] dA of one distribution.
    fn load_blocks(&self, dist: &LoadDistribution) -> Vec<Block> {
        let rule = &self.rule;
        let load_at = |q: usize, pick: fn(&PieceLoad) -> [f64; 2]| {
            let Some(piece) = dist.pieces.get(rule.piece[q]) else {
                return 0.0;
            };
            let [start, end] = pick(piece);
            start + (end - start) * rule.fraction[q]
        };
        let w = &self.fields[0].1;
        LOAD_PRODUCTS
            .into_iter()
            .map(|(dxa, dya, dxb, dyb, pick)| Block {
                a: 0,
                b: 0,
                dxa,
                dxb,
                iy: y_integral(rule, w, dya, w, dyb, &|q| load_at(q, pick)),
            })
            .filter(|b| b.iy.iter().any(|v| *v != 0.0))
            .collect()
    }

    /// The first `count` fields with their functions along the panel.
    fn tables(
        &self,
        count: usize,
        along: Along,
        terms: Terms,
        rule: &AlongRule,
    ) -> Vec<FieldTables<'_>> {
        let mut offset = 0;
        self.fields
            .iter()
            .take(count)
            .map(|(field, y)| {
                let family = along_family(*field, self.panel.edges, along);
                let table = FieldTables {
                    field: *field,
                    offset,
                    x: basis::tabulate(family, terms.along, rule.length, &rule.points),
                    y,
                };
                offset += table.dofs();
                table
            })
            .collect()
    }
}

/// Matrix of order `n` from blocks and the functions along the panel.
fn assemble_blocks(blocks: &[Block], tables: &[FieldTables], rule: &AlongRule, n: usize) -> Matrix {
    let mut m = eigen::zeros(n);
    for block in blocks {
        let (a, b) = (&tables[block.a], &tables[block.b]);
        let ix = x_integral(&rule.weights, &a.x, block.dxa, &b.x, block.dxb);
        scatter(&mut m, a, b, &ix, &block.iy, 1.0);
    }
    m
}

/// Entries per generation of the stiffness-factor cache [-]: one
/// evaluation of a project's panels prepares a few thousand
/// configurations, its neighbours in the optimizer (one zone changed)
/// share most of them. Fewer entries cost hits: 6000 made the Legacy
/// optimize slower. Chosen by the port.
const FACTOR_CACHE_ENTRIES: usize = 20_000;
/// Numbers of all factors per generation of the stiffness-factor cache [-]:
/// 64 million of 8 bytes are about 500 MB, two generations 1 GB. A factor of
/// a flat panel has 48^2, one of a curved panel up to 240^2 of them, so the
/// number of entries alone does not bound the memory. Affects memory and run
/// time only. Chosen by the port.
const FACTOR_CACHE_VALUES: usize = 64_000_000;

/// Cholesky factors L of the condensed stiffness K* = L L^T by panel
/// configuration (stiffness, geometry, edges, along, terms); the load
/// matrices change with every load, the stiffness only with the panel.
/// A hit returns exactly the factor the assembly would compute.
#[derive(Default)]
struct FactorCache {
    current: std::collections::HashMap<u128, Option<std::sync::Arc<Matrix>>>,
    previous: std::collections::HashMap<u128, Option<std::sync::Arc<Matrix>>>,
    /// Numbers of the factors in `current`.
    values: usize,
}

impl FactorCache {
    /// Store a factor; a full generation becomes the previous one.
    fn insert(&mut self, key: u128, factor: Option<std::sync::Arc<Matrix>>) {
        let values = factor.as_ref().map_or(0, |l| l.nrows() * l.ncols());
        if self.current.len() >= FACTOR_CACHE_ENTRIES || self.values + values > FACTOR_CACHE_VALUES
        {
            self.previous = std::mem::take(&mut self.current);
            self.values = 0;
        }
        self.values += values;
        self.current.insert(key, factor);
    }
}

static FACTORS: std::sync::Mutex<Option<FactorCache>> = std::sync::Mutex::new(None);

/// Seeds of the two 64-bit halves of a configuration key [-]: two
/// independent hashes of the same words give a 128-bit key, so a key
/// collision of different configurations is practically excluded. Any two
/// distinct odd constants work; these are the multiplier and increment of
/// the PCG random number generator (O'Neill 2014), chosen only as
/// well-mixed bit patterns.
const KEY_SEED_HIGH: u64 = 6_364_136_223_846_793_005;
const KEY_SEED_LOW: u64 = 1_442_695_040_888_963_407;

/// Key of a panel configuration: 128 bits of two hashes over the exact
/// bit patterns of everything the stiffness depends on.
fn factor_key(panel: &Panel, along: Along, terms: Terms) -> u128 {
    use std::hash::{Hash, Hasher};
    let mut words: Vec<u64> = Vec::with_capacity(8 + 32 * panel.pieces.len());
    words.push(match panel.edges {
        Edges::SimplySupported => 0,
        Edges::Clamped => 1,
    });
    match along {
        Along::Finite { length_mm } => words.extend([0, length_mm.to_bits()]),
        Along::Wave { half_wavelength_mm } => words.extend([1, half_wavelength_mm.to_bits()]),
    }
    words.extend([terms.along as u64, terms.across as u64]);
    for piece in &panel.pieces {
        words.push(piece.width_mm.to_bits());
        words.push(piece.curvature_per_mm.to_bits());
        let s = &piece.stiffness;
        for m in [&s.a, &s.b, &s.d] {
            words.extend(m.iter().flatten().map(|v| v.to_bits()));
        }
        match s.transverse_shear {
            Some(v) => words.extend([1, v[0].to_bits(), v[1].to_bits(), v[2].to_bits()]),
            None => words.push(0),
        }
    }
    let hash = |seed: u64| {
        let mut h = std::collections::hash_map::DefaultHasher::new();
        seed.hash(&mut h);
        words.hash(&mut h);
        h.finish()
    };
    (u128::from(hash(KEY_SEED_HIGH)) << 64) | u128::from(hash(KEY_SEED_LOW))
}

/// The cached factor of a configuration, or the computed one (stored).
fn cached_factor(
    key: u128,
    compute: impl FnOnce() -> Option<Matrix>,
) -> Option<std::sync::Arc<Matrix>> {
    {
        let mut guard = FACTORS.lock().unwrap_or_else(|e| e.into_inner());
        let cache = guard.get_or_insert_with(FactorCache::default);
        if let Some(found) = cache.current.get(&key) {
            return found.clone();
        }
        if let Some(found) = cache.previous.remove(&key) {
            cache.insert(key, found.clone());
            return found;
        }
    }
    let factor = compute().map(std::sync::Arc::new);
    let mut guard = FACTORS.lock().unwrap_or_else(|e| e.into_inner());
    let cache = guard.get_or_insert_with(FactorCache::default);
    cache.insert(key, factor.clone());
    factor
}

/// The assembled (not condensed) stiffness of one configuration with its
/// field tables (w first).
struct Assembled<'a> {
    k: Matrix,
    tables: Vec<FieldTables<'a>>,
    n_w: usize,
}

/// Assemble the stiffness of all fields (w, and u, v, psi where needed).
fn assemble<'a>(across: &'a Across, along: Along, terms: Terms, rule: &AlongRule) -> Assembled<'a> {
    let tables = across.tables(across.fields.len(), along, terms, rule);
    let total = tables.iter().map(|t| t.dofs()).sum();
    Assembled {
        k: assemble_blocks(across.stiffness_blocks(), &tables, rule, total),
        n_w: tables[0].dofs(),
        tables,
    }
}

/// Partial sums of [`dot`] [-]: independent sums let the compiler use the
/// vector registers. Chosen by the port; changes the last digits only.
const DOT_LANES: usize = 8;

/// Scalar product of two columns of the same length. The condensation spends
/// nearly all of its time here: a plain sum made it ten times slower.
fn dot(a: &[f64], b: &[f64]) -> f64 {
    let (a_blocks, b_blocks) = (a.chunks_exact(DOT_LANES), b.chunks_exact(DOT_LANES));
    let rest: f64 = a_blocks
        .remainder()
        .iter()
        .zip(b_blocks.remainder())
        .map(|(x, y)| x * y)
        .sum();
    let mut sums = [0.0; DOT_LANES];
    for (x, y) in a_blocks.zip(b_blocks) {
        for lane in 0..DOT_LANES {
            sums[lane] += x[lane] * y[lane];
        }
    }
    sums.iter().sum::<f64>() + rest
}

/// Static condensation of u, v, psi: K* = K_ww - K_wr K_rr^-1 K_rw (w
/// unknowns only); None if K_rr is not positive definite.
fn condense(k: &Matrix, n_w: usize) -> Option<Matrix> {
    let total = k.nrows();
    let k_star = if total > n_w {
        let n_r = total - n_w;
        let k_rr = Matrix::from_fn(n_r, n_r, |i, j| k[(n_w + i, n_w + j)]);
        let l_rr = eigen::cholesky(&k_rr)?;
        // Y = L_rr^-1 K_rw (n_r x n_w)
        let k_rw = Matrix::from_fn(n_r, n_w, |i, j| k[(n_w + i, j)]);
        let y = eigen::forward_substitute(&l_rr, &k_rw);
        // K* = K_ww - Y^T Y, symmetrized against rounding; Y by columns
        let columns: Vec<&[f64]> = y.as_slice().chunks_exact(n_r).collect();
        let mut ks = eigen::zeros(n_w);
        for i in 0..n_w {
            for j in i..n_w {
                let mean = 0.5 * (k[(i, j)] + k[(j, i)]);
                let value = mean - dot(columns[i], columns[j]);
                ks[(i, j)] = value;
                ks[(j, i)] = value;
            }
        }
        ks
    } else {
        k.clone()
    };
    Some(k_star)
}

/// Quadrature along the panel.
struct AlongRule {
    points: Vec<f64>,
    weights: Vec<f64>,
    /// Integration length [mm].
    length: f64,
}

fn along_rule(along: Along, terms: Terms) -> AlongRule {
    let ((points, weights), length) = match along {
        Along::Finite { length_mm } => (
            basis::gauss_legendre(2 * terms.along + QUADRATURE_RESERVE, 0.0, length_mm),
            length_mm,
        ),
        Along::Wave { half_wavelength_mm } => (
            basis::periodic_rule(PERIODIC_POINTS, 2.0 * half_wavelength_mm),
            2.0 * half_wavelength_mm,
        ),
    };
    AlongRule {
        points,
        weights,
        length,
    }
}

/// The four products of the load potential (N_x, N_xy twice, N_y).
const LOAD_PRODUCTS: [LoadProduct; 4] = [
    (1, 0, 1, 0, |p| p.nx),
    (1, 0, 0, 1, |p| p.nxy),
    (0, 1, 1, 0, |p| p.nxy),
    (0, 1, 0, 1, |p| p.ny),
];

/// The reduced load matrices L^-1 G L^-T of one along-configuration (K* =
/// L L^T), one per set of load blocks; None if the stiffness is not
/// positive definite (no bending stiffness).
fn reduced_loads(
    across: &Across,
    loads: &[Vec<Block>],
    along: Along,
    terms: Terms,
) -> Option<Vec<Matrix>> {
    let rule = along_rule(along, terms);
    let l = cached_factor(factor_key(across.panel, along, terms), || {
        let assembled = assemble(across, along, terms, &rule);
        eigen::cholesky(&condense(&assembled.k, assembled.n_w)?)
    })?;
    let w = across.tables(1, along, terms, &rule);
    let reduce = |blocks: &Vec<Block>| {
        let g = assemble_blocks(blocks, &w, &rule, w[0].dofs());
        eigen::reduce(&l, &g)
    };
    Some(loads.iter().map(reduce).collect())
}

fn prepare_on(
    across: &Across,
    loads: &[Vec<Block>],
    along: Along,
    terms: Terms,
) -> Option<Prepared> {
    let reduced = reduced_loads(across, loads, along, terms)?;
    let extremes = reduced
        .iter()
        .map(eigen::extreme_symmetric_eigenvalues)
        .collect();
    Some(Prepared { reduced, extremes })
}

/// Assemble and reduce the problem for one along-configuration; None if
/// the stiffness is not positive definite (no bending stiffness).
pub fn prepare(
    panel: &Panel,
    loads: &[LoadDistribution],
    along: Along,
    terms: Terms,
) -> Option<Prepared> {
    let across = Across::new(panel, terms.across)?;
    let loads: Vec<_> = loads.iter().map(|d| across.load_blocks(d)).collect();
    prepare_on(&across, &loads, along, terms)
}

/// [`critical_factor`] of a single load case, without the preparation for
/// others.
pub fn single_critical_factor(
    panel: &Panel,
    loads: &[LoadDistribution],
    coefficients: &[f64],
    along: Along,
    terms: Terms,
) -> Option<f64> {
    let across = Across::new(panel, terms.across)?;
    let load = [across.load_blocks(&combined_load(loads, coefficients))];
    factor_of_reduced(reduced_loads(&across, &load, along, terms)?.first()?)
}

/// Load factor lambda_cr of the load sum(coefficients_i * distribution_i)
/// (lambda times the load buckles the panel); None: no buckling under this
/// load (no compressive or shear part).
pub fn critical_factor(prepared: &Prepared, coefficients: &[f64]) -> Option<f64> {
    let first = prepared.reduced.first()?;
    let mut a = eigen::zeros(first.nrows());
    for (m, &c) in prepared.reduced.iter().zip(coefficients) {
        if c == 0.0 {
            continue;
        }
        for (target, value) in a.as_mut_slice().iter_mut().zip(m.as_slice()) {
            *target += c * value;
        }
    }
    factor_of_reduced(&a)
}

/// Load factor of a reduced load matrix.
fn factor_of_reduced(a: &Matrix) -> Option<f64> {
    let scale = eigen::max_abs(a);
    if scale == 0.0 || !scale.is_finite() {
        return None;
    }
    let mu = eigen::smallest_symmetric_eigenvalue(a);
    (mu < -NEGATIVE_EIGENVALUE_RELATIVE * scale).then(|| -1.0 / mu)
}

/// Exponent of the p-norm over the utilizations 1/lambda_i of the lowest
/// modes whose gradient is the sensitivity of a (nearly) repeated
/// critical load factor [-]. Chosen by the port: a mode 5 % above the
/// first gets the weight 1.05^-32 = 0.21, one 10 % above 0.05, so the
/// gradient is that of lambda_1 unless a mode switch is imminent (curved
/// panels under combined loads have clusters of modes; with p = 8 a mode
/// 10 % above still weighed 0.47 and the gradient missed the one of
/// lambda_1 by up to 40 % on the Legacy wing skin).
pub const MODE_AGGREGATION_EXPONENT: f64 = 32.0;

/// Modes with lambda_i up to this multiple of the smallest lambda_1 enter
/// the aggregate [-]. Chosen by the port: a mode at 1.25 lambda_1 has the
/// weight 1.25^-32 = 8e-4 of the first, so leaving the higher modes out
/// changes the gradient by less than 0.1 %.
pub const NEAR_MODE_RATIO: f64 = 1.25;

/// At most this many modes enter the aggregate [-]. Chosen by the port:
/// the double series of a plate has at most a few modes within
/// [`NEAR_MODE_RATIO`] of the first (e.g. m and m+1 half-waves of a long
/// plate in compression, both shear directions).
pub const MAX_AGGREGATED_MODES: usize = 4;

/// First-order sensitivity of the critical load factor of one panel
/// configuration (along, terms, load) from its buckling mode(s).
///
/// With the condensed problem (K* + lambda G) q = 0 and the mode
/// normalized to q^T K* q = 1 (q = L^-T y, y the unit eigenvector of
/// L^-1 G L^-T), the derivative of a simple eigenvalue is (Haftka and
/// Gürdal, *Elements of Structural Optimization*, eigenvalue sensitivity)
///
/// ```text
/// d lambda / d p = -q^T (dK*/dp + lambda dG/dp) q / (q^T G q)
/// d ln lambda / d p = Q^T (dK/dp) Q + lambda q^T (dG/dp) q
/// ```
///
/// since q^T G q = -1/lambda. Q = (q, -K_rr^-1 K_rw q) is the full mode
/// with the condensed u, v, psi; it makes q^T dK*/dp q = Q^T dK/dp Q
/// (the derivative of the condensation drops out, K_rw q + K_rr Q_r = 0).
/// K is linear in the constitutive matrix C (8 x 8 of A, B, D and the
/// transverse shear stiffness), so Q^T dK Q = sum_rs dC_rs W_rs with the
/// mode energies W_rs = INT eps_r eps_s dA per piece. Likewise G is linear
/// in the membrane loads, so the load term is a density per quadrature
/// point across the panel. Nearly repeated eigenvalues (within
/// [`NEAR_MODE_RATIO`]) are aggregated: the gradient is the one of
/// -ln of the p-norm of u_i = 1/lambda_i, i.e. sum_i w_i d ln lambda_i
/// with w_i = u_i^p / sum_j u_j^p (p = [`MODE_AGGREGATION_EXPONENT`]);
/// for an exactly repeated eigenvalue this is the mean over the
/// eigenspace, which does not depend on the arbitrary basis of the
/// eigenvectors.
#[derive(Clone, Debug, PartialEq)]
pub struct ModeSensitivity {
    /// Smallest load factor of this solve.
    pub lambda: f64,
    /// Number of aggregated modes.
    pub modes: usize,
    shear: bool,
    /// Per piece: d ln lambda / d C_rs [1 per unit of C_rs].
    energy: Vec<[[f64; 8]; 8]>,
    /// Per piece: INT w eps_s dA of the (weighted) modes; the curvature
    /// 1/R enters eps_y = v,y + w/R, so d ln lambda / d(1/R) =
    /// 2 sum_s C_ys INT w eps_s dA (C of the piece).
    curvature_energy: Vec<[f64; 8]>,
    /// Constitutive matrix of every piece (for the curvature term).
    constitutive: Vec<[[f64; 8]; 8]>,
    /// Per quadrature point across the panel: piece, fraction within the
    /// piece and d ln lambda / d (N_x, N_xy, N_y) of the point [mm/N].
    load_density: Vec<(usize, f64, [f64; 3])>,
}

impl ModeSensitivity {
    /// Change of ln lambda for a change of the piece stiffnesses (one
    /// per piece; the transverse shear `Some` exactly where the panel has
    /// it).
    pub fn stiffness_log_change(&self, change: &[PanelStiffness]) -> f64 {
        self.energy
            .iter()
            .zip(change)
            .map(|(w, c)| {
                let mut sum = 0.0;
                for (r, row) in w.iter().enumerate() {
                    for (s, value) in row.iter().enumerate() {
                        if *value != 0.0 {
                            sum += value * constitutive(c, self.shear, r, s);
                        }
                    }
                }
                sum
            })
            .sum()
    }

    /// Change of ln lambda for a change of the curvatures 1/R of the
    /// pieces [1/mm] (one per piece; the geometry of a section follows
    /// the wall thickness).
    pub fn curvature_log_change(&self, change: &[f64]) -> f64 {
        self.curvature_energy
            .iter()
            .zip(&self.constitutive)
            .zip(change)
            .map(|((v, c), dk)| 2.0 * dk * (0..8).map(|s| c[1][s] * v[s]).sum::<f64>())
            .sum()
    }

    /// Change of ln lambda for a change of the membrane load of the
    /// governing case (the combined distribution, [`combined_load`]).
    pub fn load_log_change(&self, change: &LoadDistribution) -> f64 {
        self.load_density
            .iter()
            .map(|&(piece, fraction, d)| {
                let Some(load) = change.pieces.get(piece) else {
                    return 0.0;
                };
                let at = |v: [f64; 2]| v[0] + (v[1] - v[0]) * fraction;
                d[0] * at(load.nx) + d[1] * at(load.nxy) + d[2] * at(load.ny)
            })
            .sum()
    }
}

/// The load sum(coefficients_i * distribution_i) as one distribution.
pub fn combined_load(loads: &[LoadDistribution], coefficients: &[f64]) -> LoadDistribution {
    let pieces = loads.iter().map(|d| d.pieces.len()).max().unwrap_or(0);
    let mut out = LoadDistribution {
        pieces: vec![PieceLoad::default(); pieces],
    };
    for (dist, &c) in loads.iter().zip(coefficients) {
        if c == 0.0 {
            continue;
        }
        for (target, piece) in out.pieces.iter_mut().zip(&dist.pieces) {
            for end in 0..2 {
                target.nx[end] += c * piece.nx[end];
                target.ny[end] += c * piece.ny[end];
                target.nxy[end] += c * piece.nxy[end];
            }
        }
    }
    out
}

/// Sensitivity of the critical load factor of the load
/// sum(coefficients_i * distribution_i) in one along-configuration
/// ([`ModeSensitivity`]); None: not positive definite or no buckling.
pub fn mode_sensitivity(
    panel: &Panel,
    loads: &[LoadDistribution],
    coefficients: &[f64],
    along: Along,
    terms: Terms,
) -> Option<ModeSensitivity> {
    mode_sensitivity_within(panel, loads, coefficients, along, terms, NEAR_MODE_RATIO)
}

/// [`mode_sensitivity`] with the modes up to `near_ratio` lambda_1 (1: the
/// first mode alone, for the tests against finite differences).
fn mode_sensitivity_within(
    panel: &Panel,
    loads: &[LoadDistribution],
    coefficients: &[f64],
    along: Along,
    terms: Terms,
    near_ratio: f64,
) -> Option<ModeSensitivity> {
    let model = Across::new(panel, terms.across)?;
    let rule = &model.rule;
    let x_rule = along_rule(along, terms);
    let (x_points, x_weights) = (&x_rule.points, &x_rule.weights);
    let assembled = assemble(&model, along, terms, &x_rule);
    let n_w = assembled.n_w;
    let l = eigen::cholesky(&condense(&assembled.k, n_w)?)?;
    let w = &assembled.tables[0];
    let load = combined_load(loads, coefficients);
    let load_blocks = model.load_blocks(&load);
    let g = assemble_blocks(&load_blocks, &assembled.tables[..1], &x_rule, n_w);
    let a = eigen::reduce(&l, &g);
    let scale = eigen::max_abs(&a);
    if scale == 0.0 || !scale.is_finite() {
        return None;
    }
    let (values, vectors) = eigen::symmetric_eigen(&a)?;
    let mut order: Vec<usize> = (0..values.len()).collect();
    order.sort_by(|&i, &j| values[i].total_cmp(&values[j]));
    let mu_1 = values[order[0]];
    if mu_1 >= -NEGATIVE_EIGENVALUE_RELATIVE * scale {
        return None;
    }
    let lambda = -1.0 / mu_1;
    // modes within the ratio: lambda_i = -1/mu_i <= ratio lambda_1
    let chosen: Vec<usize> = order
        .iter()
        .copied()
        .take(MAX_AGGREGATED_MODES)
        .filter(|&i| values[i] < 0.0 && -1.0 / values[i] <= near_ratio * lambda)
        .collect();
    let utilization = |i: usize| (-values[i] * lambda).powf(MODE_AGGREGATION_EXPONENT);
    let total: f64 = chosen.iter().map(|&i| utilization(i)).sum();
    // the remaining fields: Q_r = -K_rr^-1 K_rw q
    let total_dofs = assembled.k.nrows();
    let n_r = total_dofs - n_w;
    let l_rr = if n_r > 0 {
        Some(eigen::cholesky(&Matrix::from_fn(n_r, n_r, |i, j| {
            assembled.k[(n_w + i, n_w + j)]
        }))?)
    } else {
        None
    };
    let pieces = panel.pieces.len();
    let mut energy = vec![[[0.0; 8]; 8]; pieces];
    let mut curvature_energy = vec![[0.0; 8]; pieces];
    let mut load_density: Vec<(usize, f64, [f64; 3])> = (0..rule.y.len())
        .map(|q| (rule.piece[q], rule.fraction[q], [0.0; 3]))
        .collect();
    let comps = strain_terms(model.membrane, model.shear);
    for &mode in &chosen {
        let weight = utilization(mode) / total;
        let lambda_i = -1.0 / values[mode];
        let y = Matrix::from_fn(n_w, 1, |i, _| vectors[(i, mode)]);
        let q = eigen::backward_substitute(&l, &y);
        let mut full = vec![0.0; total_dofs];
        for (i, v) in full.iter_mut().take(n_w).enumerate() {
            *v = q[(i, 0)];
        }
        if let Some(l_rr) = &l_rr {
            let k_rw_q = Matrix::from_fn(n_r, 1, |i, _| {
                (0..n_w)
                    .map(|j| assembled.k[(n_w + i, j)] * q[(j, 0)])
                    .sum()
            });
            let z = eigen::backward_substitute(l_rr, &eigen::forward_substitute(l_rr, &k_rw_q));
            for i in 0..n_r {
                full[n_w + i] = -z[(i, 0)];
            }
        }
        // across sums a_i(y_q) = sum_j Q_ij Y_j^(dy)(y_q) of a field table
        let across = |t: &FieldTables, dy: usize, yq: usize| -> Vec<f64> {
            let ny = t.y.count;
            (0..t.x.count)
                .map(|i| {
                    (0..ny)
                        .map(|j| full[t.offset + i * ny + j] * t.y.values[dy][yq][j])
                        .sum()
                })
                .collect()
        };
        let table = |f: Field| {
            assembled
                .tables
                .iter()
                .find(|t| t.field == f)
                .expect("field present")
        };
        for yq in 0..rule.y.len() {
            let piece = rule.piece[yq];
            let mut eps = vec![[0.0; 8]; x_points.len()];
            for (r, terms_r) in comps.iter().enumerate() {
                for t in terms_r {
                    let tab = table(t.field);
                    let factor = t.scale
                        * if t.curvature {
                            panel.pieces[piece].curvature_per_mm
                        } else {
                            1.0
                        };
                    let a = across(tab, t.dy, yq);
                    for (xq, e) in eps.iter_mut().enumerate() {
                        let xv = &tab.x.values[t.dx][xq];
                        e[r] += factor * xv.iter().zip(&a).map(|(x, a)| x * a).sum::<f64>();
                    }
                }
            }
            let w_across = across(w, 0, yq);
            let wy = weight * rule.weight[yq];
            for (xq, e) in eps.iter().enumerate() {
                let wxy = wy * x_weights[xq];
                if model.membrane {
                    let wv: f64 = w.x.values[0][xq]
                        .iter()
                        .zip(&w_across)
                        .map(|(x, a)| x * a)
                        .sum();
                    for s in 0..8 {
                        curvature_energy[piece][s] += wxy * wv * e[s];
                    }
                }
                for r in 0..8 {
                    if e[r] == 0.0 {
                        continue;
                    }
                    for s in 0..8 {
                        energy[piece][r][s] += wxy * e[r] * e[s];
                    }
                }
            }
            // load densities: lambda_i q^T G(N) q per unit N at the point
            let mut products = [0.0; 4];
            for (k, (dxa, dya, dxb, dyb, _)) in LOAD_PRODUCTS.iter().enumerate() {
                let (a, b) = (across(w, *dya, yq), across(w, *dyb, yq));
                for (xq, &wx) in x_weights.iter().enumerate() {
                    let xa = &w.x.values[*dxa][xq];
                    let xb = &w.x.values[*dxb][xq];
                    let fa: f64 = xa.iter().zip(&a).map(|(x, v)| x * v).sum();
                    let fb: f64 = xb.iter().zip(&b).map(|(x, v)| x * v).sum();
                    products[k] += wx * fa * fb;
                }
            }
            let scale = weight * lambda_i * rule.weight[yq];
            let d = &mut load_density[yq].2;
            d[0] += scale * products[0];
            d[1] += scale * (products[1] + products[2]);
            d[2] += scale * products[3];
        }
    }
    let constitutive_of = |p: &PanelPiece| {
        let mut c = [[0.0; 8]; 8];
        for (r, row) in c.iter_mut().enumerate() {
            for (s, v) in row.iter_mut().enumerate() {
                *v = constitutive(&p.stiffness, model.shear, r, s);
            }
        }
        c
    };
    Some(ModeSensitivity {
        lambda,
        modes: chosen.len(),
        shear: model.shear,
        energy,
        curvature_energy,
        constitutive: panel.pieces.iter().map(constitutive_of).collect(),
        load_density,
    })
}

/// Shortest half-wavelength of the long-panel search relative to the
/// panel width, and never below the bending thickness [-] (a shorter wave
/// is no plate mode; a sandwich reaches its shear-crimping asymptote
/// well above it). Chosen by the port.
pub const LONG_PANEL_SHORTEST_WAVE: f64 = 0.02;
/// Longest half-wavelength relative to the panel width [-]: plate modes
/// of flat panels have l <= b (shear: about 1.25 b), curved panels under
/// shear somewhat longer; 10 b covers them. Chosen by the port.
pub const LONG_PANEL_LONGEST_WAVE: f64 = 10.0;
/// Grid points of the half-wavelength search (log spaced) [-]: neighbouring
/// wavelengths differ by 31 %; the parabolic refinement in ln(l) then
/// finds the minimum to about 0.1 % (lambda is flat near it; checked
/// against the refined value by the validation tests). Chosen by the port.
pub const LONG_PANEL_GRID: usize = 24;

/// Half-wavelengths of the long-panel search grid [mm].
pub fn wave_grid(panel: &Panel) -> Vec<f64> {
    let b = panel.width_mm();
    let shortest = (LONG_PANEL_SHORTEST_WAVE * b).max(panel.bending_thickness_mm());
    let longest = LONG_PANEL_LONGEST_WAVE * b;
    let ratio = (longest / shortest).ln() / (LONG_PANEL_GRID - 1) as f64;
    (0..LONG_PANEL_GRID)
        .map(|i| shortest * (ratio * i as f64).exp())
        .collect()
}

/// Long panel prepared on the wavelength grid.
pub struct LongPanel {
    pub half_wavelengths_mm: Vec<f64>,
    prepared: Vec<Option<Prepared>>,
}

pub fn prepare_long(panel: &Panel, loads: &[LoadDistribution], terms: Terms) -> LongPanel {
    let half_wavelengths_mm = wave_grid(panel);
    let across = Across::new(panel, terms.across);
    let blocks: Vec<_> = across
        .iter()
        .flat_map(|a| loads.iter().map(|d| a.load_blocks(d)))
        .collect();
    let prepared = half_wavelengths_mm
        .iter()
        .map(|&half_wavelength_mm| {
            let along = Along::Wave { half_wavelength_mm };
            prepare_on(across.as_ref()?, &blocks, along, terms)
        })
        .collect();
    LongPanel {
        half_wavelengths_mm,
        prepared,
    }
}

/// Lower bound of lambda over the wavelength grid ([`Prepared::lower_bound`]);
/// None: no buckling at any wavelength of the grid.
pub fn long_lower_bound(long: &LongPanel, coefficients: &[f64]) -> Option<f64> {
    long.prepared
        .iter()
        .filter_map(|p| p.as_ref()?.lower_bound(coefficients))
        .min_by(f64::total_cmp)
}

/// Minimum of lambda over the wavelength grid with a parabolic refinement
/// in ln(l): (lambda_cr, half-wavelength [mm]); None: no buckling.
pub fn long_critical_factor(long: &LongPanel, coefficients: &[f64]) -> Option<(f64, f64)> {
    // the wavelengths in the order of their lower bounds, until none can
    // undercut the best one; the neighbours of the minimum afterwards
    let mut order: Vec<(f64, usize)> = long
        .prepared
        .iter()
        .enumerate()
        .filter_map(|(i, p)| Some((p.as_ref()?.lower_bound(coefficients)?, i)))
        .collect();
    order.sort_by(|a, b| a.0.total_cmp(&b.0));
    let value_at = |i: usize| critical_factor(long.prepared[i].as_ref()?, coefficients);
    let mut values: Vec<Option<Option<f64>>> = vec![None; long.prepared.len()];
    let mut minimum: Option<(usize, f64)> = None;
    for (bound, i) in order {
        if minimum.is_some_and(|(_, best)| bound > best) {
            break;
        }
        let value = value_at(i);
        values[i] = Some(value);
        if let Some(v) = value {
            if minimum.is_none_or(|(k, best)| v < best || (v == best && i < k)) {
                minimum = Some((i, v));
            }
        }
    }
    let (index, best) = minimum?;
    let l = &long.half_wavelengths_mm;
    if index == 0 || index + 1 == values.len() {
        return Some((best, l[index]));
    }
    let known = |i: usize| values[i].unwrap_or_else(|| value_at(i));
    let (Some(y0), Some(y2)) = (known(index - 1), known(index + 1)) else {
        return Some((best, l[index]));
    };
    let curvature = y0 - 2.0 * best + y2;
    if curvature <= 0.0 {
        return Some((best, l[index]));
    }
    let shift = 0.5 * (y0 - y2) / curvature;
    let value = best - (y2 - y0) * (y2 - y0) / (8.0 * curvature);
    let h = (l[index + 1] / l[index]).ln();
    Some((value.min(best), l[index] * (shift * h).exp()))
}

/// Golden-section steps of the local refinement [-]: the bracket of two
/// grid steps (ln-width 0.54) shrinks by 0.618 per step; 12 steps leave
/// an ln(l) uncertainty of 2e-3, where lambda (flat at its minimum) is
/// exact to ~1e-5. Chosen by the port.
const GOLDEN_STEPS: usize = 12;

/// Long panel: lambda_cr minimized over the half-wavelength by a grid
/// search and golden-section refinement (each step a full assembly; for
/// the validation). (lambda_cr, l [mm]).
pub fn long_refined(
    panel: &Panel,
    loads: &[LoadDistribution],
    coefficients: &[f64],
    terms: Terms,
) -> Option<(f64, f64)> {
    let long = prepare_long(panel, loads, terms);
    let (_, l0) = long_critical_factor(&long, coefficients)?;
    long_refined_near(panel, loads, coefficients, terms, l0)
}

/// Step in ln(l) of the parabola through the estimate [-]: a third of a
/// grid step. The estimate is off by ~0.01 to 0.05; after the parabola
/// lambda, flat at its minimum, agrees with the golden section to ~1e-5.
/// Larger steps fit the curve worse, smaller ones need more steps to
/// enclose the minimum. Chosen by the port.
const PARABOLA_STEP: f64 = 0.09;

/// Minimum of `f` near `x` by steps of [`PARABOLA_STEP`] to a lower
/// neighbour on both sides and a parabola through the three points:
/// (value, position), an evaluated point; None: not enclosed within
/// `range`.
fn enclosed_minimum(f: &dyn Fn(f64) -> f64, x: f64, range: (f64, f64)) -> Option<(f64, f64)> {
    let h = PARABOLA_STEP;
    let (mut x, mut y) = (x, f(x));
    let (mut left, mut right) = (f(x - h), f(x + h));
    while left < y || right < y {
        if left < right {
            (x, right, y) = (x - h, y, left);
            left = f(x - h);
        } else {
            (x, left, y) = (x + h, y, right);
            right = f(x + h);
        }
        if x - h < range.0 || x + h > range.1 {
            return None;
        }
    }
    let curvature = left - 2.0 * y + right;
    if !(curvature.is_finite() && curvature > 0.0) {
        return None;
    }
    let vertex = x + 0.5 * h * (left - right) / curvature;
    let at_vertex = f(vertex);
    Some(if at_vertex < y {
        (at_vertex, vertex)
    } else {
        (y, x)
    })
}

/// Minimum of lambda over ln(l) within one grid step of
/// the estimate `l0` (the governing case of a project panel: the grid
/// estimate of fewer terms is the start). (lambda_cr, l [mm]).
pub fn long_refined_near(
    panel: &Panel,
    loads: &[LoadDistribution],
    coefficients: &[f64],
    terms: Terms,
    l0: f64,
) -> Option<(f64, f64)> {
    let across = Across::new(panel, terms.across)?;
    let load = [across.load_blocks(&combined_load(loads, coefficients))];
    let eval = |half_wavelength_mm: f64| {
        let along = Along::Wave { half_wavelength_mm };
        reduced_loads(&across, &load, along, terms)
            .and_then(|reduced| factor_of_reduced(reduced.first()?))
            .unwrap_or(f64::INFINITY)
    };
    let grid = wave_grid(panel);
    let step = (grid[1] / grid[0]).ln();
    let (mut a, mut b) = (
        (l0.ln() - step).max(grid[0].ln()),
        (l0.ln() + step).min(grid[grid.len() - 1].ln()),
    );
    if let Some((value, x)) = enclosed_minimum(&|x| eval(x.exp()), l0.ln(), (a, b)) {
        return Some((value, x.exp()));
    }
    // not enclosed (minimum at the end of the search range): golden section
    let golden = (5.0_f64.sqrt() - 1.0) / 2.0;
    let mut c = b - golden * (b - a);
    let mut d = a + golden * (b - a);
    let (mut fc, mut fd) = (eval(c.exp()), eval(d.exp()));
    for _ in 0..GOLDEN_STEPS {
        if fc < fd {
            b = d;
            d = c;
            fd = fc;
            c = b - golden * (b - a);
            fc = eval(c.exp());
        } else {
            a = c;
            c = d;
            fc = fd;
            d = a + golden * (b - a);
            fd = eval(d.exp());
        }
    }
    let (value, l) = if fc < fd {
        (fc, c.exp())
    } else {
        (fd, d.exp())
    };
    value.is_finite().then_some((value, l))
}

/// Largest |X16|, |X26| of A, B, D relative to the largest entry of the
/// same matrix below which a panel is treated as free of shear-extension
/// and bending-twist coupling [-]: then x -> -x is a symmetry and both
/// shear directions give the same lambda (one evaluation suffices).
/// Chosen by the port: rounding of the CLT sums is ~1e-15.
pub const SHEAR_COUPLING_NEGLIGIBLE: f64 = 1e-9;

impl Panel {
    /// Both shear directions give the same lambda (no 16/26 coupling).
    pub fn shear_direction_symmetric(&self) -> bool {
        self.pieces.iter().all(|p| {
            let s = &p.stiffness;
            let core = s
                .transverse_shear
                .is_none_or(|v| v[2].abs() <= SHEAR_COUPLING_NEGLIGIBLE * v[0].max(v[1]));
            core && [&s.a, &s.b, &s.d].iter().all(|m| {
                let max = m.iter().flatten().fold(0.0_f64, |acc, v| acc.max(v.abs()));
                m[0][2].abs().max(m[1][2].abs()) <= SHEAR_COUPLING_NEGLIGIBLE * max
            })
        })
    }
}

#[cfg(test)]
mod sensitivity_tests {
    use super::*;
    use crate::laminate::{abd, Lamina, PlyElastic};

    /// Relative tolerance of an analytic gradient against central finite
    /// differences of the full solve (smooth, simple eigenvalue).
    const GRADIENT_TOLERANCE: f64 = 1e-4;
    /// Relative step of the central differences.
    const STEP: f64 = 1e-5;

    fn carbon(angle_deg: f64, thickness_mm: f64) -> Lamina {
        Lamina {
            elastic: PlyElastic {
                e1_mpa: 135_000.0,
                e2_mpa: 9_000.0,
                g12_mpa: 5_000.0,
                nu12: 0.3,
            },
            strength: None,
            angle_deg,
            thickness_mm,
        }
    }

    /// Unsymmetric angle-ply stack (A16, B, D16 coupling).
    fn stiffness(sandwich: bool) -> PanelStiffness {
        let s = abd(&[carbon(30.0, 0.4), carbon(-45.0, 0.3), carbon(0.0, 0.6)]);
        PanelStiffness {
            a: s.a,
            b: s.b,
            d: s.d,
            transverse_shear: sandwich.then_some([900.0, 700.0, 80.0]),
        }
    }

    fn scaled(s: &PanelStiffness, f: f64) -> PanelStiffness {
        PanelStiffness {
            a: s.a.map(|r| r.map(|v| v * f)),
            b: s.b.map(|r| r.map(|v| v * f)),
            d: s.d.map(|r| r.map(|v| v * f)),
            transverse_shear: s.transverse_shear.map(|v| v.map(|x| x * f)),
        }
    }

    /// A change direction touching every entry differently.
    fn direction(s: &PanelStiffness) -> PanelStiffness {
        let mut d = scaled(s, 0.0);
        for i in 0..3 {
            for j in 0..3 {
                let f = 0.3 + 0.1 * (i + j) as f64;
                d.a[i][j] = f * s.a[i][j];
                d.b[i][j] = (1.0 - f) * s.b[i][j];
                d.d[i][j] = (0.5 + 0.2 * f) * s.d[i][j];
            }
        }
        d.transverse_shear = s
            .transverse_shear
            .map(|[x, y, c]| [0.4 * x, -0.2 * y, 0.7 * c]);
        d
    }

    fn add(s: &PanelStiffness, d: &PanelStiffness, h: f64) -> PanelStiffness {
        let mut out = *s;
        for i in 0..3 {
            for j in 0..3 {
                out.a[i][j] += h * d.a[i][j];
                out.b[i][j] += h * d.b[i][j];
                out.d[i][j] += h * d.d[i][j];
            }
        }
        out.transverse_shear = s
            .transverse_shear
            .zip(d.transverse_shear)
            .map(|(v, w)| [v[0] + h * w[0], v[1] + h * w[1], v[2] + h * w[2]]);
        out
    }

    /// Two pieces of different curvature (membrane condensation active).
    fn panel_of(s: PanelStiffness, curvature: f64) -> Panel {
        Panel {
            pieces: vec![
                PanelPiece {
                    width_mm: 120.0,
                    stiffness: s,
                    curvature_per_mm: curvature,
                },
                PanelPiece {
                    width_mm: 80.0,
                    stiffness: s,
                    curvature_per_mm: 0.5 * curvature,
                },
            ],
            edges: Edges::SimplySupported,
        }
    }

    fn loads() -> Vec<LoadDistribution> {
        vec![
            LoadDistribution {
                pieces: vec![
                    PieceLoad {
                        nx: [-10.0, -8.0],
                        ..Default::default()
                    },
                    PieceLoad {
                        nx: [-8.0, -3.0],
                        ..Default::default()
                    },
                ],
            },
            LoadDistribution::uniform(2, 0.0, 0.0, 4.0),
        ]
    }

    const TERMS: Terms = Terms {
        along: 5,
        across: 5,
    };

    fn lambda(panel: &Panel, loads: &[LoadDistribution], along: Along) -> f64 {
        critical_factor(&prepare(panel, loads, along, TERMS).unwrap(), &[1.0, 0.7]).unwrap()
    }

    fn check(sandwich: bool, curvature: f64, along: Along) {
        let s = stiffness(sandwich);
        let panel = panel_of(s, curvature);
        // the first mode alone (a simple eigenvalue: the derivative exists)
        let sens =
            mode_sensitivity_within(&panel, &loads(), &[1.0, 0.7], along, TERMS, 1.0).unwrap();
        let reference = lambda(&panel, &loads(), along);
        assert!(
            (sens.lambda - reference).abs() <= 1e-9 * reference,
            "{} vs {reference}",
            sens.lambda
        );
        assert_eq!(sens.modes, 1);
        // scaling identity: lambda is homogeneous of degree 1 in C
        let own = sens.stiffness_log_change(&[s, s]);
        assert!((own - 1.0).abs() < 1e-9, "{own}");
        // and of degree -1 in the load
        let load = combined_load(&loads(), &[1.0, 0.7]);
        let own_load = sens.load_log_change(&load);
        assert!((own_load + 1.0).abs() < 1e-9, "{own_load}");
        // stiffness direction against central differences
        let d = direction(&s);
        let analytic = sens.stiffness_log_change(&[d, d]);
        let at = |h: f64| {
            let p = add(&s, &d, h);
            lambda(&panel_of(p, curvature), &loads(), along).ln()
        };
        let fd = (at(STEP) - at(-STEP)) / (2.0 * STEP);
        assert!(
            (analytic - fd).abs() <= GRADIENT_TOLERANCE * fd.abs(),
            "stiffness: {analytic} vs {fd}"
        );
        // curvature change of both pieces (the section geometry follows
        // the wall thickness)
        if curvature != 0.0 {
            let dk = [0.3 * curvature, -0.2 * curvature];
            let analytic = sens.curvature_log_change(&dk);
            let at = |h: f64| {
                let mut p = panel.clone();
                for (piece, d) in p.pieces.iter_mut().zip(dk) {
                    piece.curvature_per_mm += h * d;
                }
                lambda(&p, &loads(), along).ln()
            };
            let fd = (at(STEP) - at(-STEP)) / (2.0 * STEP);
            assert!(
                (analytic - fd).abs() <= GRADIENT_TOLERANCE * fd.abs(),
                "curvature: {analytic} vs {fd}"
            );
        }
        // a load change that is not proportional (more shear on piece 2)
        let change = LoadDistribution {
            pieces: vec![
                PieceLoad {
                    nx: [1.0, -2.0],
                    ..Default::default()
                },
                PieceLoad {
                    nxy: [0.5, 3.0],
                    ny: [-0.3, 0.2],
                    ..Default::default()
                },
            ],
        };
        let analytic = sens.load_log_change(&change);
        let at = |h: f64| {
            let mut l = loads();
            l.push(change.clone());
            critical_factor(&prepare(&panel, &l, along, TERMS).unwrap(), &[1.0, 0.7, h])
                .unwrap()
                .ln()
        };
        let fd = (at(STEP) - at(-STEP)) / (2.0 * STEP);
        assert!(
            (analytic - fd).abs() <= GRADIENT_TOLERANCE * fd.abs(),
            "load: {analytic} vs {fd}"
        );
    }

    #[test]
    fn flat_classical_finite_panel() {
        check(false, 0.0, Along::Finite { length_mm: 260.0 });
    }

    #[test]
    fn curved_sandwich_finite_panel() {
        check(true, 1.0 / 900.0, Along::Finite { length_mm: 150.0 });
    }

    #[test]
    fn curved_long_panel_at_fixed_wavelength() {
        check(
            false,
            1.0 / 900.0,
            Along::Wave {
                half_wavelength_mm: 90.0,
            },
        );
    }

    #[test]
    fn repeated_eigenvalue_is_aggregated() {
        // square isotropic plate, a/b = sqrt(2): m = 1 and m = 2 buckle at
        // the same compressive load; the gradient is the mean over both
        let e = 70_000.0;
        let iso = PanelStiffness {
            a: [[e, 0.3 * e, 0.0], [0.3 * e, e, 0.0], [0.0, 0.0, 0.35 * e]],
            b: [[0.0; 3]; 3],
            d: [[e, 0.3 * e, 0.0], [0.3 * e, e, 0.0], [0.0, 0.0, 0.35 * e]]
                .map(|r| r.map(|v| v / 12.0)),
            transverse_shear: None,
        };
        let panel = Panel {
            pieces: vec![PanelPiece {
                width_mm: 100.0,
                stiffness: iso,
                curvature_per_mm: 0.0,
            }],
            edges: Edges::SimplySupported,
        };
        let load = [LoadDistribution::uniform(1, -1.0, 0.0, 0.0)];
        let along = Along::Finite {
            length_mm: 100.0 * 2.0_f64.sqrt(),
        };
        let sens = mode_sensitivity(&panel, &load, &[1.0], along, TERMS).unwrap();
        assert!(sens.modes >= 2, "{}", sens.modes);
        let own = sens.stiffness_log_change(&[iso]);
        assert!((own - 1.0).abs() < 1e-9, "{own}");
        // D11 only: m = 1 and m = 2 have different d ln lambda / d D11;
        // the aggregate lies between the one-sided derivatives
        let mut d11 = scaled(&iso, 0.0);
        d11.d[0][0] = iso.d[0][0];
        let analytic = sens.stiffness_log_change(&[d11]);
        let at = |h: f64| {
            let mut p = panel.clone();
            p.pieces[0].stiffness.d[0][0] *= 1.0 + h;
            critical_factor(&prepare(&p, &load, along, TERMS).unwrap(), &[1.0])
                .unwrap()
                .ln()
        };
        let (up, down) = ((at(STEP) - at(0.0)) / STEP, (at(0.0) - at(-STEP)) / STEP);
        let (low, high) = (up.min(down), up.max(down));
        assert!(high - low > 0.05 * high, "kink expected: {low} {high}");
        assert!(
            low < analytic && analytic < high,
            "{low} < {analytic} < {high}"
        );
    }
}

#[cfg(test)]
mod cache_tests {
    use super::*;

    /// The size of the factors bounds a generation, not only their number:
    /// 64e6 / 4000^2 = 4 factors of order 4000 fit, the fifth starts a new one.
    #[test]
    fn large_factors_start_a_new_generation() {
        let mut cache = FactorCache::default();
        let factor = std::sync::Arc::new(eigen::zeros(4000));
        for key in 0..4 {
            cache.insert(key, Some(factor.clone()));
        }
        assert_eq!((cache.current.len(), cache.previous.len()), (4, 0));
        cache.insert(4, Some(factor.clone()));
        assert_eq!((cache.current.len(), cache.previous.len()), (1, 4));
        assert_eq!(cache.values, 16_000_000);
    }
}
