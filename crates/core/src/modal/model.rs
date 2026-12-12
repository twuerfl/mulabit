// SPDX-License-Identifier: MIT OR Apache-2.0
//! Stick model: nodes, beam elements, point masses, rigid links and
//! single-point constraints; assembly of K and M in global axes,
//! elimination of the dependent and constrained DOFs (u = T q) and the
//! normal modes with the rust-fea dense eigen solver.

use super::beam::{self, BeamSection};
use fea_linalg::eigen::{DenseEigen, EigenRequest, EigenSolver, Normalization};
use fea_linalg::DenseMatrix;
use fea_linalg::Matrix as FeaMatrix;

// The faer backend registers itself at link time (see buckling::eigen).
use fea_linalg_faer as _;

/// DOFs per node: u_x, u_y, u_z, theta_x, theta_y, theta_z (global axes).
pub const DOFS_PER_NODE: usize = 6;
/// Index of the first rotation DOF of a node (theta_x).
pub const FIRST_ROTATION_DOF: usize = 3;

/// A node [m] (global axes) with the component it belongs to (index into
/// the caller's component list; used for the mode classification).
#[derive(Clone, Debug, PartialEq)]
pub struct Node {
    pub position_m: [f64; 3],
    pub component: usize,
}

/// A beam element between two nodes; the properties vary linearly from
/// `section_a` to `section_b` (stiffness: the mean of both).
#[derive(Clone, Debug, PartialEq)]
pub struct BeamElement {
    pub node_a: usize,
    pub node_b: usize,
    /// Direction of the local z axis (its component normal to the beam).
    pub up: [f64; 3],
    pub section_a: BeamSection,
    pub section_b: BeamSection,
}

/// A rigid point mass on a node (CONM2): offset of its centre of gravity
/// from the node and inertia tensor about its centre of gravity, global
/// axes.
#[derive(Clone, Debug, PartialEq)]
pub struct PointMass {
    pub node: usize,
    pub name: String,
    pub mass_kg: f64,
    pub offset_m: [f64; 3],
    pub inertia_kg_m2: [[f64; 3]; 3],
}

/// Rigid link (RBE2, all six DOFs): the dependent node moves with the
/// independent one as a rigid body.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RigidLink {
    pub independent: usize,
    pub dependent: usize,
}

/// Translations of a hinged node that follow the independent node.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HingeTranslation {
    /// All three (the locating hinge of a control surface).
    Located,
    /// The two transverse to the hinge axis; the translation along the
    /// axis is a DOF of its own (the sliding hinge: the other hinge
    /// locates the surface axially).
    Sliding,
    /// None: the node keeps its own translations (a locked actuator away
    /// from the hinges, which transmits only the moment about the axis).
    Free,
}

/// Spherical hinge (RBE2 with released DOFs): the dependent node follows
/// the rigid-body translation of the independent one as selected by
/// `translation`; it transmits forces only, so all three rotations of the
/// dependent node are DOFs of its own, except the rotation about `axis`
/// when `axis_rotation_locked` (a locked actuator). Used for the
/// control-surface hinges and the locked actuators. Constraints on the
/// dependent node apply to its own DOFs (half model: hinges in the plane
/// of symmetry).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HingeLink {
    pub independent: usize,
    pub dependent: usize,
    /// Unit vector of the hinge axis (global).
    pub axis: [f64; 3],
    /// Translations tied to the independent node.
    pub translation: HingeTranslation,
    /// The rotation about the axis follows the independent node (a locked
    /// actuator: a rigid control circuit).
    pub axis_rotation_locked: bool,
}

/// Length below which a direction left after removing the locked hinge
/// axis (Gram-Schmidt) is dropped as linearly dependent [-].
const DEPENDENT_DIRECTION: f64 = 1e-9;

/// Orthonormal basis of the span of `candidates` with the component
/// along `remove` (a unit vector) taken out first.
fn free_directions(candidates: &[[f64; 3]], remove: Option<[f64; 3]>) -> Vec<[f64; 3]> {
    let mut basis: Vec<[f64; 3]> = Vec::new();
    for &c in candidates {
        let mut v = c;
        for b in remove.iter().chain(&basis) {
            let along = beam::dot(v, *b);
            v = std::array::from_fn(|k| v[k] - along * b[k]);
        }
        let length = beam::dot(v, v).sqrt();
        if length > DEPENDENT_DIRECTION {
            basis.push(v.map(|x| x / length));
        }
    }
    basis
}

/// Rotational spring between two nodes about an axis (the actuator of a
/// control surface): strain energy k/2 ((theta_a - theta_b) . axis)^2.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RotationalSpring {
    pub node_a: usize,
    pub node_b: usize,
    /// Unit vector of the spring axis (global).
    pub axis: [f64; 3],
    /// Stiffness [N m/rad].
    pub stiffness_n_m_per_rad: f64,
}

/// Fitting between two nodes (the wing carry-through on the fuselage
/// frames): at `point_m` the rigid-body motions of both nodes (rigid arms
/// from each node to the point) are equal along each of `directions`
/// (global unit vectors) -- eliminated as linear constraints -- or, with
/// `stiffness_n_per_m`, joined by a translational spring along each
/// direction. A fitting transmits forces along its directions only, no
/// moments. Rigid fittings are eliminated after the rigid links and
/// hinges; a redundant one (already satisfied by the other constraints)
/// is skipped.
#[derive(Clone, Debug, PartialEq)]
pub struct Fitting {
    pub node_a: usize,
    pub node_b: usize,
    /// Fitting point [m] (global).
    pub point_m: [f64; 3],
    /// Transmitted directions (global unit vectors).
    pub directions: Vec<[f64; 3]>,
    /// Spring stiffness per direction [N/m]; None = rigid.
    pub stiffness_n_per_m: Option<f64>,
}

/// Relative size of a fitting constraint in the reduced DOFs (against its
/// largest coefficient before the substitution) below which it is
/// already satisfied by the other constraints and skipped [-].
const REDUNDANT_FITTING: f64 = 1e-9;

/// Mass matrix formulation of the beam elements.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, schemars::JsonSchema)]
#[serde(rename_all = "snake_case")]
pub enum MassFormulation {
    /// Consistent (Hermite) mass with offset and torsional inertia.
    #[default]
    Consistent,
    /// Half the element mass as a rigid point mass at each end.
    Lumped,
}

/// The stick model.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Model {
    pub nodes: Vec<Node>,
    pub beams: Vec<BeamElement>,
    pub point_masses: Vec<PointMass>,
    pub rigid_links: Vec<RigidLink>,
    /// Hinges with a released rotation (control surfaces).
    pub hinge_links: Vec<HingeLink>,
    /// Rotational springs (actuators).
    pub springs: Vec<RotationalSpring>,
    /// Fittings (rigid or sprung translational joints with arms).
    pub fittings: Vec<Fitting>,
    /// Constrained DOFs: (node, dof 0..5).
    pub constraints: Vec<(usize, usize)>,
    pub mass_formulation: MassFormulation,
}

/// Normal modes of a model.
#[derive(Clone, Debug)]
pub struct Modes {
    /// Natural frequencies [Hz], ascending.
    pub frequencies_hz: Vec<f64>,
    /// Eigenvalues omega^2 [1/s^2] (may be slightly negative for
    /// rigid-body modes: round-off).
    pub eigenvalues: Vec<f64>,
    /// Mode shapes per mode: 6 DOFs per node (global axes, dependent and
    /// constrained DOFs included), scaled to a largest translation of 1 m.
    pub shapes: Vec<Vec<f64>>,
    /// Generalized mass phi^T M phi of the scaled shapes [kg].
    pub generalized_mass_kg: Vec<f64>,
}

/// Errors of the model.
#[derive(Clone, Debug, PartialEq)]
pub enum ModelError {
    /// An element without a defined axis system (zero length, `up`
    /// parallel to the beam).
    Element(usize),
    /// A node index out of range.
    Node(usize),
    /// The eigen solver failed.
    Solver(String),
    /// A hinge whose independent node is itself hinged, or a rigid link
    /// hanging on a hinged node (not supported).
    Hinge(usize),
    /// An element whose bending matrix [[EI_w, EI_12], [EI_12, EI_v]] is
    /// not positive definite.
    Bending(usize),
}

impl std::fmt::Display for ModelError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ModelError::Element(i) => write!(
                f,
                "Balkenelement {i}: Länge 0 oder Hochachse parallel zur Balkenachse"
            ),
            ModelError::Node(i) => write!(f, "Knoten {i} existiert nicht"),
            ModelError::Solver(s) => write!(f, "Eigenwertlöser: {s}"),
            ModelError::Hinge(i) => write!(
                f,
                "Scharnier {i}: unabhängiger Knoten selbst gelenkig angeschlossen (nicht unterstützt)"
            ),
            ModelError::Bending(i) => write!(
                f,
                "Balkenelement {i}: Biegesteifigkeitsmatrix mit EI_12 nicht positiv definit"
            ),
        }
    }
}

/// Sparse rows of the reduction u = T q: per full DOF the pairs
/// (independent DOF index, coefficient).
pub type Reduction = Vec<Vec<(usize, f64)>>;

/// The reduction, the number of independent DOFs and the eliminated DOF
/// (node, dof) per rigid fitting direction
/// ([`Model::reduction_with_pivots`]).
pub type RigidReduction = (Reduction, usize, Vec<Option<(usize, usize)>>);

impl Model {
    /// Add a node, returning its index.
    pub fn add_node(&mut self, position_m: [f64; 3], component: usize) -> usize {
        self.nodes.push(Node {
            position_m,
            component,
        });
        self.nodes.len() - 1
    }

    /// Total DOFs (before elimination).
    pub fn dof_count(&self) -> usize {
        DOFS_PER_NODE * self.nodes.len()
    }

    /// Local axes and length of a beam element.
    pub fn beam_axes(&self, index: usize) -> Result<([[f64; 3]; 3], f64), ModelError> {
        let e = &self.beams[index];
        let a = self.node(e.node_a)?.position_m;
        let b = self.node(e.node_b)?.position_m;
        beam::local_axes(a, b, e.up).ok_or(ModelError::Element(index))
    }

    fn node(&self, i: usize) -> Result<&Node, ModelError> {
        self.nodes.get(i).ok_or(ModelError::Node(i))
    }

    /// Global stiffness and mass element matrices of a beam.
    pub fn beam_matrices(
        &self,
        index: usize,
    ) -> Result<(beam::Matrix12, beam::Matrix12), ModelError> {
        let e = &self.beams[index];
        let (axes, l) = self.beam_axes(index)?;
        let mean = BeamSection::lerp(&e.section_a, &e.section_b, 0.5);
        if !mean.bending_is_positive_definite() {
            return Err(ModelError::Bending(index));
        }
        let k = beam::local_stiffness(&mean, l);
        let m = match self.mass_formulation {
            MassFormulation::Consistent => {
                beam::local_consistent_mass(&e.section_a, &e.section_b, l)
            }
            MassFormulation::Lumped => beam::local_lumped_mass(&e.section_a, &e.section_b, l),
        };
        Ok((beam::to_global(&k, &axes), beam::to_global(&m, &axes)))
    }

    /// Assembled global K and M (all DOFs), dense row major.
    pub fn assemble(&self) -> Result<(Vec<f64>, Vec<f64>), ModelError> {
        let n = self.dof_count();
        let mut k = vec![0.0; n * n];
        let mut m = vec![0.0; n * n];
        for index in 0..self.beams.len() {
            let (ke, me) = self.beam_matrices(index)?;
            let e = &self.beams[index];
            let dofs: Vec<usize> = (0..12)
                .map(|i| {
                    let node = if i < 6 { e.node_a } else { e.node_b };
                    DOFS_PER_NODE * node + i % 6
                })
                .collect();
            for i in 0..12 {
                for j in 0..12 {
                    k[dofs[i] * n + dofs[j]] += ke[i][j];
                    m[dofs[i] * n + dofs[j]] += me[i][j];
                }
            }
        }
        for p in &self.point_masses {
            self.node(p.node)?;
            let block = beam::point_mass_matrix(p.mass_kg, p.offset_m, p.inertia_kg_m2);
            let base = DOFS_PER_NODE * p.node;
            for i in 0..6 {
                for j in 0..6 {
                    m[(base + i) * n + base + j] += block[i][j];
                }
            }
        }
        for spring in &self.springs {
            self.node(spring.node_a)?;
            self.node(spring.node_b)?;
            let e = spring.axis;
            let (a, b) = (
                DOFS_PER_NODE * spring.node_a + 3,
                DOFS_PER_NODE * spring.node_b + 3,
            );
            for i in 0..3 {
                for j in 0..3 {
                    let v = spring.stiffness_n_m_per_rad * e[i] * e[j];
                    k[(a + i) * n + a + j] += v;
                    k[(b + i) * n + b + j] += v;
                    k[(a + i) * n + b + j] -= v;
                    k[(b + i) * n + a + j] -= v;
                }
            }
        }
        for fitting in &self.fittings {
            let Some(stiffness) = fitting.stiffness_n_per_m else {
                continue;
            };
            for row in self.fitting_rows(fitting)? {
                for &(i, a) in &row {
                    for &(j, b) in &row {
                        k[i * n + j] += stiffness * a * b;
                    }
                }
            }
        }
        Ok((k, m))
    }

    /// Per direction of a fitting the relative motion of the two arm ends
    /// at the fitting point as a row over the full DOFs: e . (u_a +
    /// theta_a x r_a) - e . (u_b + theta_b x r_b), r = point - node;
    /// e . (theta x r) = theta . (r x e).
    pub fn fitting_rows(&self, fitting: &Fitting) -> Result<Vec<Vec<(usize, f64)>>, ModelError> {
        let ends = [(fitting.node_a, 1.0), (fitting.node_b, -1.0)];
        let mut rows = Vec::with_capacity(fitting.directions.len());
        for &e in &fitting.directions {
            let mut row = Vec::with_capacity(12);
            for &(node, sign) in &ends {
                let r = beam::sub(fitting.point_m, self.node(node)?.position_m);
                let arm = beam::cross(r, e);
                for k in 0..3 {
                    row.push((DOFS_PER_NODE * node + k, sign * e[k]));
                    row.push((DOFS_PER_NODE * node + FIRST_ROTATION_DOF + k, sign * arm[k]));
                }
            }
            row.retain(|&(_, c)| c != 0.0);
            rows.push(row);
        }
        Ok(rows)
    }

    /// Force of every sprung fitting per direction [N] (positive: node a
    /// moves along the direction relative to node b, the spring pulls it
    /// back) for the full displacement vector `u`; None for a rigid one.
    pub fn fitting_forces(&self, u: &[f64]) -> Result<Vec<Option<Vec<f64>>>, ModelError> {
        self.fittings
            .iter()
            .map(|f| {
                let rows = self.fitting_rows(f)?;
                Ok(f.stiffness_n_per_m.map(|k| {
                    rows.iter()
                        .map(|row| k * row.iter().map(|&(i, c)| c * u[i]).sum::<f64>())
                        .collect()
                }))
            })
            .collect()
    }

    /// Static displacements (all DOFs) under the nodal loads `loads`
    /// (forces and moments per DOF, global): K_r q = T^T f, u = T q. The
    /// model must be held (constraints): a free model is singular.
    pub fn static_displacements(&self, loads: &[f64]) -> Result<Vec<f64>, ModelError> {
        let mut all = self.static_displacements_many(&[loads])?;
        Ok(all.pop().unwrap_or_default())
    }

    /// Static displacements for several load vectors with one
    /// factorization (see [`Model::static_displacements`]).
    pub fn static_displacements_many(&self, loads: &[&[f64]]) -> Result<Vec<Vec<f64>>, ModelError> {
        let (k, _) = self.assemble()?;
        let (t, reduced) = self.reduction()?;
        let mut a = reduced_matrix(&k, &t, self.dof_count(), reduced);
        let mut b: Vec<Vec<f64>> = loads
            .iter()
            .map(|case| {
                let mut b = vec![0.0; reduced];
                for (row, &f) in t.iter().zip(case.iter()) {
                    for &(i, c) in row {
                        b[i] += c * f;
                    }
                }
                b
            })
            .collect();
        // Gauss with partial pivoting (dense, symmetric positive definite
        // when the model is held)
        for col in 0..reduced {
            let pivot = (col..reduced)
                .max_by(|&i, &j| {
                    a[i * reduced + col]
                        .abs()
                        .total_cmp(&a[j * reduced + col].abs())
                })
                .unwrap_or(col);
            if a[pivot * reduced + col] == 0.0 {
                return Err(ModelError::Solver(
                    "Steifigkeitsmatrix singulär (Modell nicht gehalten)".into(),
                ));
            }
            if pivot != col {
                for c in 0..reduced {
                    a.swap(pivot * reduced + c, col * reduced + c);
                }
                for b in &mut b {
                    b.swap(pivot, col);
                }
            }
            for row in col + 1..reduced {
                let factor = a[row * reduced + col] / a[col * reduced + col];
                if factor == 0.0 {
                    continue;
                }
                for c in col..reduced {
                    a[row * reduced + c] -= factor * a[col * reduced + c];
                }
                for b in &mut b {
                    b[row] -= factor * b[col];
                }
            }
        }
        Ok(b.iter()
            .map(|b| {
                let mut q = vec![0.0; reduced];
                for row in (0..reduced).rev() {
                    let sum: f64 = (row + 1..reduced)
                        .map(|c| a[row * reduced + c] * q[c])
                        .sum();
                    q[row] = (b[row] - sum) / a[row * reduced + row];
                }
                t.iter()
                    .map(|row| row.iter().map(|&(i, c)| c * q[i]).sum())
                    .collect()
            })
            .collect())
    }

    /// Strain energy of a mode shape per rotational spring [J for the
    /// scaled shape].
    pub fn spring_energies(&self, shape: &[f64]) -> Vec<f64> {
        self.springs
            .iter()
            .map(|s| {
                let rotation = |node: usize| -> f64 {
                    (0..3)
                        .map(|i| s.axis[i] * shape[DOFS_PER_NODE * node + 3 + i])
                        .sum()
                };
                let relative = rotation(s.node_a) - rotation(s.node_b);
                0.5 * s.stiffness_n_m_per_rad * relative * relative
            })
            .collect()
    }

    /// Total mass [kg] and centre of gravity [m] (global): the beam mass
    /// integrated along the elements (mass centres with their offsets,
    /// linear between the end sections) and the point masses.
    pub fn mass_properties(&self) -> Result<(f64, [f64; 3]), ModelError> {
        let mut total = 0.0;
        let mut moment = [0.0; 3];
        for (index, e) in self.beams.iter().enumerate() {
            let (axes, l) = self.beam_axes(index)?;
            let a = self.node(e.node_a)?.position_m;
            for (xi, weight) in beam::GAUSS_POINTS_4 {
                let s = BeamSection::lerp(&e.section_a, &e.section_b, xi);
                let mass = weight * l * s.mass_kg_per_m;
                for k in 0..3 {
                    let position = a[k]
                        + xi * l * axes[0][k]
                        + s.mass_offset_y_m * axes[1][k]
                        + s.mass_offset_z_m * axes[2][k];
                    moment[k] += mass * position;
                }
                total += mass;
            }
        }
        for p in &self.point_masses {
            let node = self.node(p.node)?.position_m;
            total += p.mass_kg;
            for k in 0..3 {
                moment[k] += p.mass_kg * (node[k] + p.offset_m[k]);
            }
        }
        let cg = if total > 0.0 {
            moment.map(|v| v / total)
        } else {
            [f64::NAN; 3]
        };
        Ok((total, cg))
    }

    /// Inertia tensor about the centre of gravity [kg m^2] (global axes,
    /// products negative: I_xy = -INT x y dm): the beam mass integrated as
    /// in [`mass_properties`](Self::mass_properties) with its torsional
    /// inertia about the element axis, the point masses with their own
    /// tensors. The same quantity as the rigid-body rotations of the
    /// consistent mass matrix.
    pub fn inertia_about_cg(&self) -> Result<[[f64; 3]; 3], ModelError> {
        let (_, cg) = self.mass_properties()?;
        let mut tensor = [[0.0; 3]; 3];
        // parallel axes: m (r^2 E - r r^T)
        let mut add_mass = |mass: f64, position: [f64; 3]| {
            let r = beam::sub(position, cg);
            let r2 = beam::dot(r, r);
            for i in 0..3 {
                for j in 0..3 {
                    let unit = if i == j { r2 } else { 0.0 };
                    tensor[i][j] += mass * (unit - r[i] * r[j]);
                }
            }
        };
        let mut own = [[0.0; 3]; 3];
        for (index, e) in self.beams.iter().enumerate() {
            let (axes, l) = self.beam_axes(index)?;
            let a = self.node(e.node_a)?.position_m;
            for (xi, weight) in beam::GAUSS_POINTS_4 {
                let s = BeamSection::lerp(&e.section_a, &e.section_b, xi);
                let position = std::array::from_fn(|k| {
                    a[k] + xi * l * axes[0][k]
                        + s.mass_offset_y_m * axes[1][k]
                        + s.mass_offset_z_m * axes[2][k]
                });
                add_mass(weight * l * s.mass_kg_per_m, position);
                for i in 0..3 {
                    for j in 0..3 {
                        own[i][j] +=
                            weight * l * s.torsional_inertia_kg_m * axes[0][i] * axes[0][j];
                    }
                }
            }
        }
        for p in &self.point_masses {
            let node = self.node(p.node)?.position_m;
            add_mass(p.mass_kg, std::array::from_fn(|k| node[k] + p.offset_m[k]));
            for i in 0..3 {
                for j in 0..3 {
                    own[i][j] += p.inertia_kg_m2[i][j];
                }
            }
        }
        Ok(std::array::from_fn(|i| {
            std::array::from_fn(|j| tensor[i][j] + own[i][j])
        }))
    }

    /// Transformation u = T q of the full DOFs onto the independent ones:
    /// per full DOF the list (independent index, coefficient). Dependent
    /// nodes of rigid links follow their independent node (chains are
    /// resolved), constrained DOFs are zero.
    pub fn reduction(&self) -> Result<(Reduction, usize), ModelError> {
        self.reduction_with_pivots().map(|(t, count, _)| (t, count))
    }

    /// [`Model::reduction`] and per direction of the rigid fittings (in
    /// order) the DOF (node, dof) its constraint eliminated -- the
    /// dependent DOF of its equation, e.g. for an MPC --, None if it was
    /// redundant (or has no free term of its own).
    pub fn reduction_with_pivots(&self) -> Result<RigidReduction, ModelError> {
        let n_nodes = self.nodes.len();
        // master of every node (rigid-link chains resolved)
        let mut master: Vec<Option<usize>> = vec![None; n_nodes];
        for link in &self.rigid_links {
            self.node(link.independent)?;
            self.node(link.dependent)?;
            master[link.dependent] = Some(link.independent);
        }
        // hinged nodes: their rows follow from their master's rows below
        let mut hinged = vec![false; n_nodes];
        for (i, hinge) in self.hinge_links.iter().enumerate() {
            self.node(hinge.independent)?;
            self.node(hinge.dependent)?;
            if master[hinge.dependent].is_some() {
                return Err(ModelError::Hinge(i));
            }
            hinged[hinge.dependent] = true;
        }
        for (i, hinge) in self.hinge_links.iter().enumerate() {
            if hinged[hinge.independent] {
                return Err(ModelError::Hinge(i));
            }
        }
        for link in &self.rigid_links {
            if hinged[link.independent] {
                return Err(ModelError::Hinge(0));
            }
        }
        let root = |mut node: usize| {
            let mut guard = 0;
            while let Some(next) = master[node] {
                node = next;
                guard += 1;
                if guard > n_nodes {
                    break;
                }
            }
            node
        };
        let constrained = |node: usize, dof: usize| self.constraints.contains(&(node, dof));
        // independent numbering: DOFs of root nodes that are not constrained
        let mut index = vec![None; self.dof_count()];
        let mut count = 0;
        for node in 0..n_nodes {
            if master[node].is_some() || hinged[node] {
                continue;
            }
            for dof in 0..DOFS_PER_NODE {
                if !constrained(node, dof) {
                    index[DOFS_PER_NODE * node + dof] = Some(count);
                    count += 1;
                }
            }
        }
        let mut t = vec![Vec::new(); self.dof_count()];
        for node in 0..n_nodes {
            if hinged[node] {
                continue;
            }
            let m = root(node);
            let r = beam::sub(self.nodes[node].position_m, self.nodes[m].position_m);
            for dof in 0..DOFS_PER_NODE {
                let row = &mut t[DOFS_PER_NODE * node + dof];
                if m == node {
                    if let Some(i) = index[DOFS_PER_NODE * node + dof] {
                        row.push((i, 1.0));
                    }
                    continue;
                }
                // rigid body: u_s = u_m + theta_m x r, theta_s = theta_m
                let mut add = |master_dof: usize, c: f64| {
                    if c != 0.0 {
                        if let Some(i) = index[DOFS_PER_NODE * m + master_dof] {
                            row.push((i, c));
                        }
                    }
                };
                match dof {
                    0 => {
                        add(0, 1.0);
                        add(4, r[2]);
                        add(5, -r[1]);
                    }
                    1 => {
                        add(1, 1.0);
                        add(5, r[0]);
                        add(3, -r[2]);
                    }
                    2 => {
                        add(2, 1.0);
                        add(3, r[1]);
                        add(4, -r[0]);
                    }
                    d => add(d, 1.0),
                }
                // a constrained dependent DOF is not enforced (the link wins)
            }
        }
        // hinged nodes: translations rigid body on the (already reduced)
        // master rows as far as tied, the rest DOFs of their own
        let unit =
            |k: usize| -> [f64; 3] { std::array::from_fn(|i| if i == k { 1.0 } else { 0.0 }) };
        for hinge in &self.hinge_links {
            let (s, m) = (hinge.dependent, hinge.independent);
            let r = beam::sub(self.nodes[s].position_m, self.nodes[m].position_m);
            let rows: Vec<Vec<(usize, f64)>> = (0..DOFS_PER_NODE)
                .map(|d| t[DOFS_PER_NODE * m + d].clone())
                .collect();
            let combine = |terms: &[(usize, f64)]| -> Vec<(usize, f64)> {
                let mut out = Vec::new();
                for &(dof, c) in terms {
                    if c != 0.0 {
                        out.extend(rows[dof].iter().map(|&(i, v)| (i, c * v)));
                    }
                }
                out
            };
            // own DOFs along the given directions: u_s += q e
            let mut own = |t: &mut Reduction, first_dof: usize, directions: &[[f64; 3]]| {
                for e in directions {
                    let q = count;
                    count += 1;
                    for k in 0..3 {
                        if e[k] != 0.0 {
                            t[DOFS_PER_NODE * s + first_dof + k].push((q, e[k]));
                        }
                    }
                }
            };
            let unconstrained = |first_dof: usize| -> Vec<[f64; 3]> {
                (0..3)
                    .filter(|&k| !constrained(s, first_dof + k))
                    .map(unit)
                    .collect()
            };
            match hinge.translation {
                HingeTranslation::Free => {
                    for k in 0..3 {
                        t[DOFS_PER_NODE * s + k].clear();
                    }
                    own(&mut t, 0, &unconstrained(0));
                }
                HingeTranslation::Located | HingeTranslation::Sliding => {
                    t[DOFS_PER_NODE * s] = combine(&[(0, 1.0), (4, r[2]), (5, -r[1])]);
                    t[DOFS_PER_NODE * s + 1] = combine(&[(1, 1.0), (5, r[0]), (3, -r[2])]);
                    t[DOFS_PER_NODE * s + 2] = combine(&[(2, 1.0), (3, r[1]), (4, -r[0])]);
                    if hinge.translation == HingeTranslation::Sliding {
                        own(&mut t, 0, &[hinge.axis]);
                    }
                }
            }
            // rotations: free (force-only hinge), the one about the axis
            // tied when locked: theta_s = e (e . theta_m) + own transverse
            let e = hinge.axis;
            for k in 0..3 {
                t[DOFS_PER_NODE * s + FIRST_ROTATION_DOF + k] = if hinge.axis_rotation_locked {
                    combine(&[(3, e[k] * e[0]), (4, e[k] * e[1]), (5, e[k] * e[2])])
                } else {
                    Vec::new()
                };
            }
            let locked = hinge.axis_rotation_locked.then_some(e);
            own(
                &mut t,
                FIRST_ROTATION_DOF,
                &free_directions(&unconstrained(FIRST_ROTATION_DOF), locked),
            );
        }
        // rigid fittings: each direction a linear constraint g . q = 0 on
        // the reduced DOFs; eliminate the grid DOF with the largest
        // coefficient, q_p = -SUM g_k q_k / g_p
        let mut grid_dof: Vec<Option<(usize, usize)>> = vec![None; count];
        for (full, slot) in index.iter().enumerate() {
            if let Some(q) = slot {
                grid_dof[*q] = Some((full / DOFS_PER_NODE, full % DOFS_PER_NODE));
            }
        }
        let mut eliminated = vec![false; count];
        let mut pivots = Vec::new();
        for fitting in self
            .fittings
            .iter()
            .filter(|f| f.stiffness_n_per_m.is_none())
        {
            for row in self.fitting_rows(fitting)? {
                let scale = row.iter().map(|&(_, c)| c.abs()).fold(0.0, f64::max);
                let mut g: Vec<(usize, f64)> = Vec::new();
                for &(dof, c) in &row {
                    for &(q, v) in &t[dof] {
                        add_term(&mut g, q, c * v);
                    }
                }
                // candidates: grid DOFs that are terms of the equation
                // itself (the dependent DOF of an MPC must be one)
                let own = |q: usize| {
                    grid_dof[q].is_some_and(|(node, dof)| {
                        row.iter()
                            .any(|&(full, _)| full == DOFS_PER_NODE * node + dof)
                    })
                };
                let pivot = g
                    .iter()
                    .filter(|&&(q, _)| own(q))
                    .max_by(|a, b| a.1.abs().total_cmp(&b.1.abs()))
                    .copied()
                    .filter(|&(_, gp)| gp.abs() > REDUNDANT_FITTING * scale);
                let Some((p, gp)) = pivot else {
                    pivots.push(None);
                    continue;
                };
                for r in t.iter_mut() {
                    let Some(at) = r.iter().position(|&(q, _)| q == p) else {
                        continue;
                    };
                    let (_, c) = r.swap_remove(at);
                    for &(q, gq) in &g {
                        if q != p {
                            add_term(r, q, -c * gq / gp);
                        }
                    }
                }
                eliminated[p] = true;
                pivots.push(grid_dof[p]);
            }
        }
        if !eliminated.contains(&true) {
            return Ok((t, count, pivots));
        }
        let mut renumber = vec![0usize; count];
        let mut next = 0;
        for q in 0..count {
            renumber[q] = next;
            if !eliminated[q] {
                next += 1;
            }
        }
        for r in t.iter_mut() {
            r.retain(|&(q, c)| !eliminated[q] && c != 0.0);
            for term in r.iter_mut() {
                term.0 = renumber[term.0];
            }
        }
        Ok((t, next, pivots))
    }

    /// Normal modes: the lowest `count` roots (all if None).
    pub fn modes(&self, count: Option<usize>) -> Result<Modes, ModelError> {
        let (k, m) = self.assemble()?;
        let n = self.dof_count();
        let (t, reduced) = self.reduction()?;
        let project = |a: &[f64]| -> DenseMatrix<f64> {
            let dense = reduced_matrix(a, &t, n, reduced);
            let mut out = DenseMatrix::zeros(reduced, reduced);
            for r in 0..reduced {
                for c in 0..reduced {
                    out[(r, c)] = dense[r * reduced + c];
                }
            }
            out
        };
        let (kr, mr) = (project(&k), project(&m));
        // all roots: the near-zero group of the solver must be complete
        // before it can be separated
        let request = EigenRequest {
            n_roots: None,
            normalization: Normalization::Mass,
            ..Default::default()
        };
        let mut solution = DenseEigen
            .solve(
                &FeaMatrix::from_dense_real(kr.clone()),
                &FeaMatrix::from_dense_real(mr.clone()),
                &request,
            )
            .map_err(|e| ModelError::Solver(e.to_string()))?;
        let roots = solution.eigenvalues.len();
        let returned = count.map_or(roots, |c| c.min(roots));
        solution.eigenvalues.truncate(returned);
        solution.frequencies_hz.truncate(returned);
        let mut shapes = Vec::new();
        let mut generalized_mass_kg = Vec::new();
        for mode in 0..solution.eigenvalues.len() {
            let q: Vec<f64> = (0..reduced).map(|i| solution.vectors[(i, mode)]).collect();
            let mut u: Vec<f64> = t
                .iter()
                .map(|row| row.iter().map(|&(i, c)| c * q[i]).sum())
                .collect();
            // scale: largest translation = 1 m, sign: that component positive
            let mut largest = 0.0_f64;
            for node in 0..self.nodes.len() {
                for d in 0..3 {
                    let v = u[DOFS_PER_NODE * node + d];
                    if v.abs() > largest.abs() {
                        largest = v;
                    }
                }
            }
            let scale = if largest != 0.0 { 1.0 / largest } else { 1.0 };
            u.iter_mut().for_each(|v| *v *= scale);
            // mass normalized q: phi^T M phi = 1 -> scaled: 1/scale^2
            generalized_mass_kg.push(solution.generalized_mass[mode] * scale * scale);
            shapes.push(u);
        }
        Ok(Modes {
            frequencies_hz: solution.frequencies_hz,
            eigenvalues: solution.eigenvalues,
            shapes,
            generalized_mass_kg,
        })
    }

    /// Strain energy of a mode shape per beam element, split into
    /// (axial, w-bending, v-bending, torsion) in local axes [J for the
    /// scaled shape].
    pub fn element_energies(&self, shape: &[f64]) -> Result<Vec<[f64; 4]>, ModelError> {
        let mut out = Vec::with_capacity(self.beams.len());
        for (index, e) in self.beams.iter().enumerate() {
            let (axes, l) = self.beam_axes(index)?;
            let mean = BeamSection::lerp(&e.section_a, &e.section_b, 0.5);
            let k = beam::local_stiffness(&mean, l);
            let mut local = [0.0; 12];
            for (end, node) in [e.node_a, e.node_b].into_iter().enumerate() {
                for block in 0..2 {
                    let g = &shape[DOFS_PER_NODE * node + 3 * block..][..3];
                    for i in 0..3 {
                        local[6 * end + 3 * block + i] = beam::dot(axes[i], [g[0], g[1], g[2]]);
                    }
                }
            }
            let energy = |dofs: &[usize]| -> f64 {
                let mut sum = 0.0;
                for &i in dofs {
                    for &j in dofs {
                        sum += local[i] * k[i][j] * local[j];
                    }
                }
                0.5 * sum
            };
            out.push([
                energy(&[0, 6]),
                energy(&beam::PLANE_W),
                energy(&beam::PLANE_V),
                energy(&[3, 9]),
            ]);
        }
        Ok(out)
    }
}

/// A_r = T^T A T (dense, row major reduced x reduced) of the dense full
/// matrix `a` (n x n) with the sparse rows of T.
fn reduced_matrix(a: &[f64], t: &Reduction, n: usize, reduced: usize) -> Vec<f64> {
    let mut at = vec![0.0; n * reduced]; // A T, row major n x reduced
    for i in 0..n {
        for (j, row) in t.iter().enumerate() {
            let v = a[i * n + j];
            if v == 0.0 {
                continue;
            }
            for &(c, coeff) in row {
                at[i * reduced + c] += v * coeff;
            }
        }
    }
    let mut out = vec![0.0; reduced * reduced];
    for (i, row) in t.iter().enumerate() {
        for &(r, coeff) in row {
            for c in 0..reduced {
                out[r * reduced + c] += coeff * at[i * reduced + c];
            }
        }
    }
    out
}

/// Add c to the coefficient of q in a sparse row.
fn add_term(row: &mut Vec<(usize, f64)>, q: usize, c: f64) {
    match row.iter_mut().find(|(i, _)| *i == q) {
        Some(term) => term.1 += c,
        None => row.push((q, c)),
    }
}
