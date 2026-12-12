// SPDX-License-Identifier: MIT OR Apache-2.0
//! Straight 3D beam element (12 DOF: u, v, w, theta_x, theta_y, theta_z at
//! both ends): stiffness of the Euler-Bernoulli beam with optional
//! transverse shear flexibility (Timoshenko shear parameter) and an
//! optional product of the bending stiffness EI_12 (bending coupled in the
//! two planes, [`coupled_bending`]), consistent
//! mass with torsional inertia and an offset of the mass centre from the
//! elastic axis (bending-torsion coupling), and the lumped alternative.
//!
//! Provenance: [`hermite`], the plane layout ([`PLANE_V`], [`PLANE_W`],
//! [`SLOPE_SIGN_W`]) and the stiffness assembly of [`local_stiffness`] are
//! ported from rust-fea `crates/fea-elements/src/bar.rs` (functions
//! `hermite`, `local_k`; MIT OR Apache-2.0, commit
//! bf49d5aa98bd001afb49e71531eab4009ae1b53e), reduced to principal axes
//! (no pin flags, no end offsets); the coupled bending with EI_12 is new
//! (exact flexibility of the prismatic Timoshenko cantilever). The mass matrix
//! with mass offset and torsional inertia is new (Gauss quadrature of the
//! kinetic energy of the mass centre, see [`local_consistent_mass`]).
//! Reference: J. S. Przemieniecki, *Theory of Matrix Structural Analysis*,
//! McGraw-Hill 1968, §5.4 (beam stiffness with shear), §11.3 (consistent
//! mass).

/// 12 x 12 element matrix, `m[i][j]`.
pub type Matrix12 = [[f64; 12]; 12];

/// Local DOFs of bending in the x-y plane (v, theta_z at end A and B):
/// slope dv/dx = theta_z.
pub const PLANE_V: [usize; 4] = [1, 5, 7, 11];
/// Local DOFs of bending in the x-z plane (w, theta_y at end A and B).
pub const PLANE_W: [usize; 4] = [2, 4, 8, 10];
/// Sign that turns the slope dw/dx of the x-z plane into the rotation
/// theta_y = -dw/dx.
pub const SLOPE_SIGN_W: [f64; 4] = [1.0, -1.0, 1.0, -1.0];

/// Section properties at one end of an element (SI units).
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct BeamSection {
    /// Axial stiffness EA [N].
    pub ea_n: f64,
    /// Bending stiffness for deflection w along local z (about local y)
    /// [N m^2].
    pub ei_w_n_m2: f64,
    /// Bending stiffness for deflection v along local y (about local z)
    /// [N m^2].
    pub ei_v_n_m2: f64,
    /// Product of the bending stiffness in the local axes,
    /// INT E y z dA about the elastic centre [N m^2]: couples the bending
    /// in the two planes (0: local axes = principal axes). The matrix
    /// [[EI_w, EI_12], [EI_12, EI_v]] must be positive definite
    /// ([`BeamSection::bending_is_positive_definite`]).
    pub ei_12_n_m2: f64,
    /// Torsional stiffness GJ [N m^2].
    pub gj_n_m2: f64,
    /// Transverse shear stiffness k G A for w and v [N]; None: rigid in
    /// shear (Euler-Bernoulli).
    pub shear_stiffness_w_n: Option<f64>,
    pub shear_stiffness_v_n: Option<f64>,
    /// Mass per length [kg/m].
    pub mass_kg_per_m: f64,
    /// Mass centre relative to the elastic axis in the local y and z
    /// directions [m].
    pub mass_offset_y_m: f64,
    pub mass_offset_z_m: f64,
    /// Mass moment of inertia per length about the axis through the mass
    /// centre parallel to the beam [kg m] (= m r_g^2).
    pub torsional_inertia_kg_m: f64,
}

impl BeamSection {
    /// Linear interpolation between two sections (t = 0: a, 1: b).
    pub fn lerp(a: &BeamSection, b: &BeamSection, t: f64) -> BeamSection {
        let f = |x: f64, y: f64| x + (y - x) * t;
        let fo = |x: Option<f64>, y: Option<f64>| match (x, y) {
            (Some(x), Some(y)) => Some(f(x, y)),
            _ => None,
        };
        BeamSection {
            ea_n: f(a.ea_n, b.ea_n),
            ei_w_n_m2: f(a.ei_w_n_m2, b.ei_w_n_m2),
            ei_v_n_m2: f(a.ei_v_n_m2, b.ei_v_n_m2),
            ei_12_n_m2: f(a.ei_12_n_m2, b.ei_12_n_m2),
            gj_n_m2: f(a.gj_n_m2, b.gj_n_m2),
            shear_stiffness_w_n: fo(a.shear_stiffness_w_n, b.shear_stiffness_w_n),
            shear_stiffness_v_n: fo(a.shear_stiffness_v_n, b.shear_stiffness_v_n),
            mass_kg_per_m: f(a.mass_kg_per_m, b.mass_kg_per_m),
            mass_offset_y_m: f(a.mass_offset_y_m, b.mass_offset_y_m),
            mass_offset_z_m: f(a.mass_offset_z_m, b.mass_offset_z_m),
            torsional_inertia_kg_m: f(a.torsional_inertia_kg_m, b.torsional_inertia_kg_m),
        }
    }

    /// Scale every stiffness (EA, EI_w, EI_v, EI_12, GJ, k G A) by
    /// `factor`; the mass stays.
    pub fn scale_stiffness(&mut self, factor: f64) {
        self.ea_n *= factor;
        self.ei_w_n_m2 *= factor;
        self.ei_v_n_m2 *= factor;
        self.ei_12_n_m2 *= factor;
        self.gj_n_m2 *= factor;
        self.shear_stiffness_w_n = self.shear_stiffness_w_n.map(|k| k * factor);
        self.shear_stiffness_v_n = self.shear_stiffness_v_n.map(|k| k * factor);
    }

    /// The bending matrix [[EI_w, EI_12], [EI_12, EI_v]] is positive
    /// definite (always true without EI_12 for positive EI).
    pub fn bending_is_positive_definite(&self) -> bool {
        self.ei_12_n_m2 == 0.0
            || (self.ei_w_n_m2 > 0.0
                && self.ei_w_n_m2 * self.ei_v_n_m2 - self.ei_12_n_m2 * self.ei_12_n_m2 > 0.0)
    }
}

/// Hermite bending matrix of one plane for the DOFs (w_A, slope_A, w_B,
/// slope_B) with the shear parameter `phi` = 12 EI/(k G A L^2) (Timoshenko
/// beam; `phi = 0` is the Euler-Bernoulli matrix), `ei` the bending
/// rigidity. Ported from rust-fea `bar.rs` (see module docs).
pub fn hermite(ei: f64, phi: f64, l: f64) -> [[f64; 4]; 4] {
    let c = ei / ((1.0 + phi) * l * l * l);
    let (l1, l2) = (l, l * l);
    [
        [12.0 * c, 6.0 * l1 * c, -12.0 * c, 6.0 * l1 * c],
        [
            6.0 * l1 * c,
            (4.0 + phi) * l2 * c,
            -6.0 * l1 * c,
            (2.0 - phi) * l2 * c,
        ],
        [-12.0 * c, -6.0 * l1 * c, 12.0 * c, -6.0 * l1 * c],
        [
            6.0 * l1 * c,
            (2.0 - phi) * l2 * c,
            -6.0 * l1 * c,
            (4.0 + phi) * l2 * c,
        ],
    ]
}

/// Shear parameter phi = 12 EI/(k G A L^2); 0 without shear flexibility.
fn shear_parameter(ei: f64, shear_stiffness: Option<f64>, l: f64) -> f64 {
    match shear_stiffness {
        Some(kga) if kga > 0.0 => 12.0 * ei / (kga * l * l),
        _ => 0.0,
    }
}

/// Local 12 x 12 stiffness of a prismatic element of length `l` [m] with
/// the section `s` (the mean of the end sections; Przemieniecki §5.4).
/// With a product EI_12 != 0 the bending of both planes comes from
/// [`coupled_bending`] (the section must satisfy
/// [`BeamSection::bending_is_positive_definite`]).
pub fn local_stiffness(s: &BeamSection, l: f64) -> Matrix12 {
    let mut k = [[0.0; 12]; 12];
    let ea = s.ea_n / l;
    let gj = s.gj_n_m2 / l;
    for (i, j, sign) in [(0, 0, 1.0), (0, 6, -1.0), (6, 0, -1.0), (6, 6, 1.0)] {
        k[i][j] = sign * ea;
        k[i + 3][j + 3] = sign * gj;
    }
    if s.ei_12_n_m2 != 0.0 {
        let coupled = coupled_bending(s, l);
        for (a, &(dof_a, sign_a)) in COUPLED_DOFS.iter().enumerate() {
            for (b, &(dof_b, sign_b)) in COUPLED_DOFS.iter().enumerate() {
                k[dof_a][dof_b] = sign_a * sign_b * coupled[a][b];
            }
        }
        return k;
    }
    let hv = hermite(
        s.ei_v_n_m2,
        shear_parameter(s.ei_v_n_m2, s.shear_stiffness_v_n, l),
        l,
    );
    let hw = hermite(
        s.ei_w_n_m2,
        shear_parameter(s.ei_w_n_m2, s.shear_stiffness_w_n, l),
        l,
    );
    for a in 0..4 {
        for b in 0..4 {
            k[PLANE_V[a]][PLANE_V[b]] = hv[a][b];
            k[PLANE_W[a]][PLANE_W[b]] = SLOPE_SIGN_W[a] * SLOPE_SIGN_W[b] * hw[a][b];
        }
    }
    k
}

/// Local DOF and sign of the generalized bending coordinates of
/// [`coupled_bending`], in its order (w, v, w', v') at end A, then at end
/// B: theta_y = -w', theta_z = v'.
const COUPLED_DOFS: [(usize, f64); 8] = [
    (2, 1.0),
    (1, 1.0),
    (4, -1.0),
    (5, 1.0),
    (8, 1.0),
    (7, 1.0),
    (10, -1.0),
    (11, 1.0),
];

/// Bending stiffness of both planes with the product EI_12 and the shear
/// flexibility, for the generalized coordinates (w, v, w', v') at end A
/// and B (w' = dw/dx, v' = dv/dx: rotations of the section).
///
/// Flexibility of the cantilever clamped at A under the end forces
/// Q = (Q_w, Q_v) and end moments M (work conjugate to w', v'): the
/// moment along the beam is m(x) = M + Q (l - x), the curvature
/// C m(x) with C = D^-1, D = [[EI_w, EI_12], [EI_12, EI_v]] (bending
/// energy 1/2 k^T D k, k = (w'', v''); strain -y v'' - z w'', so
/// EI_12 = INT E y z dA), and the shear strain S Q with
/// S = diag(1/(k G A)_w, 1/(k G A)_v). Complementary energy:
/// F = [[l^3/3 C + l S, l^2/2 C], [l^2/2 C, l C]], K_BB = F^-1; the end A
/// forces from equilibrium, E = [[-I, 0], [-l I, -I]]: K_AA = E K_BB E^T,
/// K_AB = E K_BB. Exact for the prismatic Timoshenko beam; without EI_12
/// it is [`hermite`] of each plane.
pub fn coupled_bending(s: &BeamSection, l: f64) -> [[f64; 8]; 8] {
    let det = s.ei_w_n_m2 * s.ei_v_n_m2 - s.ei_12_n_m2 * s.ei_12_n_m2;
    let c = [
        [s.ei_v_n_m2 / det, -s.ei_12_n_m2 / det],
        [-s.ei_12_n_m2 / det, s.ei_w_n_m2 / det],
    ];
    let shear = [s.shear_stiffness_w_n, s.shear_stiffness_v_n]
        .map(|k| k.filter(|&k| k > 0.0).map_or(0.0, |k| 1.0 / k));
    let mut flexibility = [[0.0; 4]; 4];
    for i in 0..2 {
        for j in 0..2 {
            flexibility[i][j] = l * l * l / 3.0 * c[i][j];
            flexibility[i][2 + j] = l * l / 2.0 * c[i][j];
            flexibility[2 + i][j] = l * l / 2.0 * c[i][j];
            flexibility[2 + i][2 + j] = l * c[i][j];
        }
        flexibility[i][i] += l * shear[i];
    }
    let kbb = invert4(&flexibility);
    // end A forces in terms of end B forces: f_A = E f_B
    let mut e = [[0.0; 4]; 4];
    for i in 0..2 {
        e[i][i] = -1.0;
        e[2 + i][i] = -l;
        e[2 + i][2 + i] = -1.0;
    }
    let mul = |a: &[[f64; 4]; 4], b: &[[f64; 4]; 4]| -> [[f64; 4]; 4] {
        std::array::from_fn(|i| std::array::from_fn(|j| (0..4).map(|p| a[i][p] * b[p][j]).sum()))
    };
    let transpose = |a: &[[f64; 4]; 4]| -> [[f64; 4]; 4] {
        std::array::from_fn(|i| std::array::from_fn(|j| a[j][i]))
    };
    let kab = mul(&e, &kbb);
    let kaa = mul(&kab, &transpose(&e));
    let kba = transpose(&kab);
    let mut k = [[0.0; 8]; 8];
    for i in 0..4 {
        for j in 0..4 {
            k[i][j] = kaa[i][j];
            k[i][4 + j] = kab[i][j];
            k[4 + i][j] = kba[i][j];
            k[4 + i][4 + j] = kbb[i][j];
        }
    }
    k
}

/// Inverse of a symmetric positive definite 4 x 4 matrix (Gauss-Jordan,
/// no pivoting needed).
fn invert4(a: &[[f64; 4]; 4]) -> [[f64; 4]; 4] {
    let mut m = *a;
    let mut inv: [[f64; 4]; 4] =
        std::array::from_fn(|i| std::array::from_fn(|j| if i == j { 1.0 } else { 0.0 }));
    for col in 0..4 {
        let pivot = m[col][col];
        for j in 0..4 {
            m[col][j] /= pivot;
            inv[col][j] /= pivot;
        }
        for row in 0..4 {
            if row != col {
                let factor = m[row][col];
                for j in 0..4 {
                    m[row][j] -= factor * m[col][j];
                    inv[row][j] -= factor * inv[col][j];
                }
            }
        }
    }
    inv
}

/// Gauss-Legendre points and weights on [0, 1], 4 points: exact for
/// polynomials up to degree 7 — the product of two cubic Hermite functions
/// and a linear mass distribution of the consistent mass.
pub(crate) const GAUSS_POINTS_4: [(f64, f64); 4] = [
    (0.069_431_844_202_973_71, 0.173_927_422_568_726_93),
    (0.330_009_478_207_571_87, 0.326_072_577_431_273_07),
    (0.669_990_521_792_428_1, 0.326_072_577_431_273_07),
    (0.930_568_155_797_026_3, 0.173_927_422_568_726_93),
];

/// Consistent local mass of an element of length `l` whose properties
/// vary linearly from section `a` to section `b`.
///
/// The mass centre of a cross section sits at (e_y, e_z) from the elastic
/// axis; its velocity follows from the beam motion as a rigid section:
/// u_c = u - e_y theta_z + e_z theta_y, v_c = v - e_z theta_x,
/// w_c = w + e_y theta_x. Kinetic energy per length
/// T' = m/2 (u_c^2 + v_c^2 + w_c^2)' + I_c/2 theta_x'^2 with I_c the
/// torsional inertia about the mass centre; u and theta_x interpolate
/// linearly, v and w with the cubic Hermite functions (theta_z = dv/dx,
/// theta_y = -dw/dx), rotary inertia of bending is neglected (slender
/// beam). M = INT N^T m N + I_c N_t^T N_t dx by 4-point Gauss quadrature
/// (exact). Without offset and torsional inertia this is the classical
/// consistent mass ml/420 [156 22l 54 -13l ...] (Przemieniecki §11.3).
pub fn local_consistent_mass(a: &BeamSection, b: &BeamSection, l: f64) -> Matrix12 {
    let mut m = [[0.0; 12]; 12];
    for (xi, weight) in GAUSS_POINTS_4 {
        let s = BeamSection::lerp(a, b, xi);
        let w = weight * l;
        // Hermite functions and their x-derivatives for (v_A, theta_A, v_B, theta_B)
        let (x2, x3) = (xi * xi, xi * xi * xi);
        let h = [
            1.0 - 3.0 * x2 + 2.0 * x3,
            l * (xi - 2.0 * x2 + x3),
            3.0 * x2 - 2.0 * x3,
            l * (-x2 + x3),
        ];
        let dh = [
            (-6.0 * xi + 6.0 * x2) / l,
            1.0 - 4.0 * xi + 3.0 * x2,
            (6.0 * xi - 6.0 * x2) / l,
            -2.0 * xi + 3.0 * x2,
        ];
        let lin = [1.0 - xi, xi];
        // rows: u, v, w, theta_x, theta_y, theta_z along the element
        let mut field = [[0.0; 12]; 6];
        for (end, &n) in lin.iter().enumerate() {
            field[0][6 * end] = n;
            field[3][6 * end + 3] = n;
        }
        for k in 0..4 {
            field[1][PLANE_V[k]] = h[k];
            field[5][PLANE_V[k]] = dh[k];
            field[2][PLANE_W[k]] = SLOPE_SIGN_W[k] * h[k];
            field[4][PLANE_W[k]] = -SLOPE_SIGN_W[k] * dh[k];
        }
        let (ey, ez) = (s.mass_offset_y_m, s.mass_offset_z_m);
        let mut centre = [[0.0; 12]; 3];
        for j in 0..12 {
            centre[0][j] = field[0][j] - ey * field[5][j] + ez * field[4][j];
            centre[1][j] = field[1][j] - ez * field[3][j];
            centre[2][j] = field[2][j] + ey * field[3][j];
        }
        for i in 0..12 {
            for j in 0..12 {
                let translational: f64 = (0..3).map(|r| centre[r][i] * centre[r][j]).sum();
                m[i][j] += w
                    * (s.mass_kg_per_m * translational
                        + s.torsional_inertia_kg_m * field[3][i] * field[3][j]);
            }
        }
    }
    m
}

/// A lumped end mass of an element: mass [kg], centre of gravity offset
/// from the node in local axes [m], torsional inertia about the local x
/// axis through the centre of gravity and rotary inertia about the local
/// y and z axes through the node [kg m^2].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LumpedEnd {
    pub mass_kg: f64,
    pub offset_local_m: [f64; 3],
    pub torsional_inertia_kg_m2: f64,
    pub rotary_inertia_kg_m2: f64,
}

impl LumpedEnd {
    /// Inertia tensor in local axes: diag(I_x, I_r, I_r).
    pub fn inertia_local(&self) -> [[f64; 3]; 3] {
        let (ix, ir) = (self.torsional_inertia_kg_m2, self.rotary_inertia_kg_m2);
        [[ix, 0.0, 0.0], [0.0, ir, 0.0], [0.0, 0.0, ir]]
    }
}

/// HRZ rotary inertia of a lumped end: half element mass times l^2 over
/// this divisor [-]: the consistent rotational diagonal 4 m l^3/420 scaled
/// by m l / (2 * 156 m l/420) gives m l^3/78 = (m l/2) l^2/39 (Hinton,
/// Rock, Zienkiewicz 1976).
const HRZ_ROTARY_DIVISOR: f64 = 39.0;

/// Lumped end masses of an element of length `l`: each end gets the half
/// element next to it (trapezoidal rule between the end and the midpoint
/// section), its mean mass-centre offset and torsional inertia, and the
/// rotary inertia of the HRZ lumping (diagonal of the consistent mass
/// scaled to the element mass: m l^3/78 per end for a uniform element,
/// i.e. the half mass times l^2/39; E. Hinton, T. Rock, O. C. Zienkiewicz,
/// Earthquake Eng. Struct. Dyn. 4 (1976) 245-249) — without it the bending
/// rotations would carry no mass (singular M).
pub fn lumped_ends(a: &BeamSection, b: &BeamSection, l: f64) -> [LumpedEnd; 2] {
    let mid = BeamSection::lerp(a, b, 0.5);
    [a, b].map(|s| {
        let half = |x: f64, y: f64| 0.25 * l * (x + y);
        LumpedEnd {
            mass_kg: half(s.mass_kg_per_m, mid.mass_kg_per_m),
            offset_local_m: [
                0.0,
                0.5 * (s.mass_offset_y_m + mid.mass_offset_y_m),
                0.5 * (s.mass_offset_z_m + mid.mass_offset_z_m),
            ],
            torsional_inertia_kg_m2: half(s.torsional_inertia_kg_m, mid.torsional_inertia_kg_m),
            rotary_inertia_kg_m2: half(s.mass_kg_per_m, mid.mass_kg_per_m) * l * l
                / HRZ_ROTARY_DIVISOR,
        }
    })
}

/// Lumped mass of an element: the [`lumped_ends`] as rigid point masses on
/// the nodes ([`point_mass_matrix`] in local axes).
pub fn local_lumped_mass(a: &BeamSection, b: &BeamSection, l: f64) -> Matrix12 {
    let mut m = [[0.0; 12]; 12];
    for (end, lumped) in lumped_ends(a, b, l).iter().enumerate() {
        let block = point_mass_matrix(
            lumped.mass_kg,
            lumped.offset_local_m,
            lumped.inertia_local(),
        );
        for i in 0..6 {
            for j in 0..6 {
                m[6 * end + i][6 * end + j] += block[i][j];
            }
        }
    }
    m
}

/// 6 x 6 mass matrix of a rigid point mass on a node (CONM2): mass `mass`
/// [kg], centre of gravity at `offset` [m] from the node, inertia tensor
/// `inertia` about its own centre of gravity [kg m^2], all in the axes of
/// the node DOFs. Velocity of the centre: u_n + omega x r, so
/// M = [[m I, -m [r]x], [m [r]x, I_c - m [r]x [r]x]].
pub fn point_mass_matrix(mass: f64, offset: [f64; 3], inertia: [[f64; 3]; 3]) -> [[f64; 6]; 6] {
    let [x, y, z] = offset;
    let skew = [[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]];
    let mut m = [[0.0; 6]; 6];
    for i in 0..3 {
        m[i][i] = mass;
        for j in 0..3 {
            m[i][3 + j] = -mass * skew[i][j];
            m[3 + i][j] = mass * skew[i][j];
            let rr: f64 = (0..3).map(|k| skew[i][k] * skew[k][j]).sum();
            m[3 + i][3 + j] = inertia[i][j] - mass * rr;
        }
    }
    m
}

/// Local axes of an element from A to B: unit vectors (e_x along the
/// beam, e_y, e_z) with e_z the component of `up` normal to e_x; None for
/// a zero length or `up` parallel to the beam.
pub fn local_axes(a: [f64; 3], b: [f64; 3], up: [f64; 3]) -> Option<([[f64; 3]; 3], f64)> {
    let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let l = dot(d, d).sqrt();
    if l <= 0.0 || !l.is_finite() {
        return None;
    }
    let ex = scale(d, 1.0 / l);
    let z = sub(up, scale(ex, dot(up, ex)));
    let zn = dot(z, z).sqrt();
    if zn <= AXIS_PARALLEL_LIMIT * dot(up, up).sqrt() {
        return None;
    }
    let ez = scale(z, 1.0 / zn);
    let ey = cross(ez, ex);
    Some(([ex, ey, ez], l))
}

/// Smallest component of the `up` vector normal to the beam, relative to
/// |up|, for which the local axes are defined [-]: below it `up` is
/// (nearly) parallel to the beam and e_z undefined. Chosen: sin(0.06 deg).
const AXIS_PARALLEL_LIMIT: f64 = 1e-3;

/// Transform a local element matrix to global axes: K_g = T^T K_l T with
/// T = diag(R, R, R, R), R rows = local axes.
pub fn to_global(local: &Matrix12, axes: &[[f64; 3]; 3]) -> Matrix12 {
    let mut t = [[0.0; 12]; 12];
    for block in 0..4 {
        for i in 0..3 {
            for j in 0..3 {
                t[3 * block + i][3 * block + j] = axes[i][j];
            }
        }
    }
    let mut kt = [[0.0; 12]; 12];
    for i in 0..12 {
        for j in 0..12 {
            kt[i][j] = (0..12).map(|p| local[i][p] * t[p][j]).sum();
        }
    }
    let mut out = [[0.0; 12]; 12];
    for i in 0..12 {
        for j in 0..12 {
            out[i][j] = (0..12).map(|p| t[p][i] * kt[p][j]).sum();
        }
    }
    out
}

pub(crate) fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub(crate) fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
pub(crate) fn scale(a: [f64; 3], f: f64) -> [f64; 3] {
    [a[0] * f, a[1] * f, a[2] * f]
}
pub(crate) fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tolerance::FLOAT_EXACT;

    fn section(m: f64) -> BeamSection {
        BeamSection {
            ea_n: 1.0,
            ei_w_n_m2: 1.0,
            ei_v_n_m2: 1.0,
            gj_n_m2: 1.0,
            mass_kg_per_m: m,
            ..Default::default()
        }
    }

    #[test]
    fn consistent_mass_matches_the_classical_matrix() {
        let (m, l) = (3.0, 2.0);
        let mm = local_consistent_mass(&section(m), &section(m), l);
        let c = m * l / 420.0;
        assert!((mm[1][1] - 156.0 * c).abs() < FLOAT_EXACT);
        assert!((mm[1][5] - 22.0 * l * c).abs() < FLOAT_EXACT);
        assert!((mm[1][7] - 54.0 * c).abs() < FLOAT_EXACT);
        assert!((mm[1][11] + 13.0 * l * c).abs() < FLOAT_EXACT);
        assert!((mm[5][5] - 4.0 * l * l * c).abs() < FLOAT_EXACT);
        assert!((mm[2][4] + 22.0 * l * c).abs() < FLOAT_EXACT);
        assert!((mm[0][0] - m * l / 3.0).abs() < FLOAT_EXACT);
        assert!((mm[0][6] - m * l / 6.0).abs() < FLOAT_EXACT);
        // rigid translation carries the full mass
        let total: f64 = [1, 7].iter().flat_map(|&i| [1, 7].map(|j| mm[i][j])).sum();
        assert!((total - m * l).abs() < FLOAT_EXACT);
    }

    /// Agreement of two exact element matrices of the same beam [-]
    /// (flexibility inversion vs. closed form): rounding only.
    const SAME_MATRIX: f64 = 1e-10;

    fn bending_section(ei_12: f64, shear: Option<f64>) -> BeamSection {
        BeamSection {
            ea_n: 1.0e8,
            ei_w_n_m2: 3.0e4,
            ei_v_n_m2: 7.0e4,
            ei_12_n_m2: ei_12,
            gj_n_m2: 1.0e4,
            shear_stiffness_w_n: shear,
            shear_stiffness_v_n: shear.map(|k| 2.0 * k),
            ..Default::default()
        }
    }

    fn max_abs(k: &Matrix12) -> f64 {
        k.iter().flatten().fold(0.0, |m, v| m.max(v.abs()))
    }

    #[test]
    fn coupled_bending_without_product_is_the_hermite_matrix() {
        let l = 0.7;
        for shear in [None, Some(2.0e5)] {
            let s = bending_section(0.0, shear);
            let reference = local_stiffness(&s, l);
            let coupled = coupled_bending(&s, l);
            let mut k = reference;
            for (a, &(dof_a, sign_a)) in COUPLED_DOFS.iter().enumerate() {
                for (b, &(dof_b, sign_b)) in COUPLED_DOFS.iter().enumerate() {
                    k[dof_a][dof_b] = sign_a * sign_b * coupled[a][b];
                }
            }
            let scale = max_abs(&reference);
            for i in 0..12 {
                for j in 0..12 {
                    assert!(
                        (k[i][j] - reference[i][j]).abs() < SAME_MATRIX * scale,
                        "{shear:?} [{i}][{j}] {} {}",
                        k[i][j],
                        reference[i][j]
                    );
                }
            }
        }
    }

    #[test]
    fn product_of_inertia_is_a_rotated_principal_section() {
        // principal stiffnesses rotated by alpha about the beam axis:
        // D = R diag(EI_1, EI_2) R^T in (w'', v''); equal k G A in both
        // planes is invariant under the rotation
        let (ei_1, ei_2, alpha, l) = (2.0e4, 9.0e4, 0.4f64, 0.8);
        let (c, s) = (alpha.cos(), alpha.sin());
        let principal = BeamSection {
            ei_w_n_m2: ei_1,
            ei_v_n_m2: ei_2,
            ei_12_n_m2: 0.0,
            shear_stiffness_v_n: Some(3.0e5),
            ..bending_section(0.0, Some(3.0e5))
        };
        let rotated = BeamSection {
            ei_w_n_m2: c * c * ei_1 + s * s * ei_2,
            ei_v_n_m2: s * s * ei_1 + c * c * ei_2,
            ei_12_n_m2: c * s * (ei_2 - ei_1),
            ..principal
        };
        // local axes of the rotated element: the principal axes turned by
        // -alpha about x, so that (w, v) = R (w_1, v_1) with
        // R = [[c, s], [-s, c]] in the (w, v) order of D: D = R diag R^T
        let axes_principal = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let axes_rotated = [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]];
        let k_principal = to_global(&local_stiffness(&principal, l), &axes_principal);
        let k_rotated = to_global(&local_stiffness(&rotated, l), &axes_rotated);
        let scale = max_abs(&k_principal);
        for i in 0..12 {
            for j in 0..12 {
                assert!(
                    (k_rotated[i][j] - k_principal[i][j]).abs() < SAME_MATRIX * scale,
                    "[{i}][{j}] {} {}",
                    k_rotated[i][j],
                    k_principal[i][j]
                );
            }
        }
    }

    #[test]
    fn tip_load_deflects_along_the_coupled_direction() {
        // cantilever (end A clamped) with a tip force F along local z:
        // w = F (l^3/3 C_ww + l/(k G A)_w), v = F l^3/3 C_vw,
        // C = D^-1, so v/w = -EI_12/EI_v without shear
        let (l, force) = (1.5, 100.0);
        let s = bending_section(1.2e4, Some(4.0e5));
        let k = local_stiffness(&s, l);
        let dofs = [7, 8, 10, 11];
        let mut kbb = [[0.0; 4]; 4];
        for (a, &i) in dofs.iter().enumerate() {
            for (b, &j) in dofs.iter().enumerate() {
                kbb[a][b] = k[i][j];
            }
        }
        let flexibility = invert4(&kbb);
        let (v, w) = (flexibility[0][1] * force, flexibility[1][1] * force);
        let det = s.ei_w_n_m2 * s.ei_v_n_m2 - s.ei_12_n_m2.powi(2);
        let w_expected =
            force * (l.powi(3) / 3.0 * s.ei_v_n_m2 / det + l / s.shear_stiffness_w_n.unwrap());
        let v_expected = force * l.powi(3) / 3.0 * (-s.ei_12_n_m2 / det);
        assert!(
            (w / w_expected - 1.0).abs() < SAME_MATRIX,
            "{w} {w_expected}"
        );
        assert!(
            (v / v_expected - 1.0).abs() < SAME_MATRIX,
            "{v} {v_expected}"
        );
        assert!(v < 0.0, "positive EI_12 turns a +z load towards -y");
    }

    #[test]
    fn point_mass_rigid_rotation_inertia() {
        // mass 2 at r = (0, 3, 0): rotation about x gives I = m r^2
        let mm = point_mass_matrix(2.0, [0.0, 3.0, 0.0], [[0.5, 0.0, 0.0], [0.0; 3], [0.0; 3]]);
        assert!((mm[3][3] - (0.5 + 18.0)).abs() < FLOAT_EXACT);
        // theta_x moves the mass in +z: coupling w - theta_x = m y
        assert!((mm[2][3] - 6.0).abs() < FLOAT_EXACT);
        assert!((mm[3][2] - 6.0).abs() < FLOAT_EXACT);
    }

    #[test]
    fn offset_mass_coupling_matches_point_mass() {
        // consistent mass of a rigidly moving element (all DOFs of A = B):
        // the same as a point mass of m l with the offset
        let mut s = section(2.0);
        s.mass_offset_y_m = 0.1;
        s.mass_offset_z_m = -0.05;
        s.torsional_inertia_kg_m = 0.3;
        let l = 1.5;
        let mm = local_consistent_mass(&s, &s, l);
        // rigid motion: theta_x = 1 at both ends -> centre velocity (0, -e_z, e_y)
        let mut q = [0.0; 12];
        q[3] = 1.0;
        q[9] = 1.0;
        let energy: f64 = (0..12)
            .map(|i| (0..12).map(|j| q[i] * mm[i][j] * q[j]).sum::<f64>())
            .sum();
        let expected = s.mass_kg_per_m * l * (0.1f64.powi(2) + 0.05f64.powi(2)) + 0.3 * l;
        assert!(
            (energy - expected).abs() < FLOAT_EXACT,
            "{energy} {expected}"
        );
    }
}
