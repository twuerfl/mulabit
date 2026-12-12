//! Coupling of a control surface to its parent (wing, horizontal tail,
//! fin): the motion of the supports with the bending and twist of the
//! parent, computed on the stick model (docs/PROJECT.md "More than two
//! supports").
//!
//! The stick model carries the parent without the stiffness of its control
//! surfaces (rigid-mass model), held at the wing centre. Rigid-body motions
//! of the parent give no reactions, so the place where the model is held
//! does not matter. For every statically indeterminate surface:
//!
//! * a unit reaction at every support gives the compliance matrix,
//! * the cut loads of every parent load case, applied as nodal loads, give
//!   the motion of the supports. The parent deck contains the reactions r0
//!   of the first pass (supports on a parent at rest); the motion without
//!   them is w + C r0, so one further pass is exact.
//!
//! The reactions of neighbouring surfaces stay those of the first pass.

use super::supports::Supports;
use super::{parent_frame, ParentFrame, SurfaceResult};
use crate::modal::beam::{cross, dot, sub};
use crate::modal::{DOFS_PER_NODE, FIRST_ROTATION_DOF};
use crate::output::json::Output;
use crate::project::build::{fitted_title, ComponentKind, LOAD_CASE_TITLE_LENGTH};
use crate::project::model::{ControlSurfaceModel, ParentComponent, Project};
use crate::project::modes::{self, ModesOptions, StickComponent, StickModel};
use crate::project::summary::{case_title, DeckRun};
use crate::project::Built;

/// Motion of the supports for one load case of the surface.
#[derive(Clone, Debug, PartialEq)]
pub struct CaseMotion {
    /// Title of the surface case.
    pub case: String,
    /// Motion without the reactions of the surface [m], on tracks followed
    /// by the twists [rad].
    pub free: Vec<f64>,
}

/// Coupling of one surface to its parent.
#[derive(Clone, Debug, PartialEq)]
pub struct ParentCoupling {
    /// Compliance of the parent at the supports, order of the reactions
    /// [m/N, rad/(N m)].
    pub compliance: Vec<Vec<f64>>,
    /// The surface cases combined with a parent case.
    pub cases: Vec<CaseMotion>,
}

/// The coupling of a surface, or why there is none (German).
#[derive(Clone, Debug, PartialEq)]
pub struct SurfaceCoupling {
    pub parent: ParentComponent,
    pub index: usize,
    pub coupling: Result<ParentCoupling, String>,
}

/// Does the project have a statically indeterminate control surface?
pub fn needed(project: &Project) -> bool {
    project
        .components
        .control_surface_lists()
        .into_iter()
        .flat_map(|(_, list)| list)
        .filter_map(Supports::of)
        .any(|s| s.determinate().is_none())
}

/// Unit load of one reaction on a parent node, and the direction in which
/// the motion is read (the same vector: force along the normal with its
/// moment about the node, or moment about the hinge line).
struct Probe {
    node: usize,
    vector: [f64; DOFS_PER_NODE],
}

impl Probe {
    fn load(&self, dofs: usize) -> Vec<f64> {
        let mut load = vec![0.0; dofs];
        let first = DOFS_PER_NODE * self.node;
        load[first..first + DOFS_PER_NODE].copy_from_slice(&self.vector);
        load
    }

    fn read(&self, displacements: &[f64]) -> f64 {
        let first = DOFS_PER_NODE * self.node;
        self.vector
            .iter()
            .zip(&displacements[first..])
            .map(|(a, b)| a * b)
            .sum()
    }
}

fn six(force: [f64; 3], moment: [f64; 3]) -> [f64; DOFS_PER_NODE] {
    [
        force[0], force[1], force[2], moment[0], moment[1], moment[2],
    ]
}

/// Nodes of the parent beam on the modelled side (right half, right fin)
/// with their stations, root to tip.
fn parent_nodes(stick: &StickModel, parent: ParentComponent) -> Vec<(f64, usize)> {
    let component = match parent {
        ParentComponent::Wing => StickComponent::Wing,
        ParentComponent::HorizontalTail => StickComponent::HorizontalTail,
        ParentComponent::VerticalTail => StickComponent::VerticalTail,
    };
    let mut nodes: Vec<(f64, usize)> = (0..stick.model.nodes.len())
        .filter(|&n| stick.components[n] == component && stick.model.nodes[n].position_m[1] >= 0.0)
        .map(|n| (stick.node_info[n].0, n))
        .collect();
    nodes.sort_by(|a, b| a.0.total_cmp(&b.0));
    nodes
}

/// The probes of all reactions of a surface.
fn probes(
    stick: &StickModel,
    nodes: &[(f64, usize)],
    frame: &ParentFrame,
    hinge_point: &dyn Fn(f64) -> [f64; 3],
    supports: &Supports,
) -> Option<Vec<Probe>> {
    let stations = supports.stations();
    let normal = frame.normal();
    let axis = {
        let d = sub(
            hinge_point(*stations.last()?),
            hinge_point(*stations.first()?),
        );
        let length = dot(d, d).sqrt();
        if length <= 0.0 {
            return None;
        }
        // positive moment: a force along the normal behind the hinge line
        let y = stations[0];
        let aft = sub(frame.global_point(y, 1.0), frame.global_point(y, 0.0));
        let sign = dot(d, cross(aft, normal)).signum();
        d.map(|v| sign * v / length)
    };
    let at_support = |&y: &f64| {
        let &(_, node) = nodes
            .iter()
            .min_by(|a, b| (a.0 - y).abs().total_cmp(&(b.0 - y).abs()))?;
        Some((
            node,
            sub(hinge_point(y), stick.model.nodes[node].position_m),
        ))
    };
    let places: Vec<(usize, [f64; 3])> = stations.iter().map(at_support).collect::<Option<_>>()?;
    let forces = places.iter().map(|&(node, arm)| Probe {
        node,
        vector: six(normal, cross(arm, normal)),
    });
    let moments = places.iter().map(|&(node, _)| Probe {
        node,
        vector: six([0.0; 3], axis),
    });
    Some(if supports.hold_rotation() {
        forces.chain(moments).collect()
    } else {
        forces.collect()
    })
}

/// Cut loads (y, MB, MD) of the parent load case `title`, root to tip.
fn parent_cuts(output: &Output, title: &str) -> Option<Vec<[f64; 3]>> {
    let fitted = fitted_title(title, LOAD_CASE_TITLE_LENGTH);
    let case = output.section_loads.load_cases.iter().find(|c| {
        case_title(output, c.load_case).is_some_and(|t| t == title.trim() || t == fitted.trim())
    })?;
    Some(
        case.stations
            .iter()
            .map(|s| [s.position_m, s.bending_moment_n_m, s.torsion_moment_n_m])
            .collect(),
    )
}

/// Bending and torsion at station `y` (linear between the output stations,
/// zero at the tip).
fn cut_at(cuts: &[[f64; 3]], tip: f64, y: f64) -> [f64; 2] {
    let i = cuts.partition_point(|c| c[0] <= y);
    let end = [tip, 0.0, 0.0];
    let a = if i == 0 {
        cuts.first()
    } else {
        cuts.get(i - 1)
    };
    let a = a.unwrap_or(&end);
    let b = cuts.get(i).unwrap_or(&end);
    let t = if b[0] > a[0] {
        ((y - a[0]) / (b[0] - a[0])).clamp(0.0, 1.0)
    } else {
        0.0
    };
    [a[1] + t * (b[1] - a[1]), a[2] + t * (b[2] - a[2])]
}

/// Nodal loads on a beam through `points` (root to tip) whose internal
/// bending moments at the points and torsion moments per element are the
/// given ones: the moments `bending` are linear along each element with the
/// constant shear force that belongs to them. `normal` is the direction of
/// a positive load.
fn loads_from_cuts(
    points: &[[f64; 3]],
    bending_n_m: &[f64],
    torsion_n_m: &[f64],
    normal: [f64; 3],
) -> Vec<[f64; DOFS_PER_NODE]> {
    let mut loads = vec![[0.0; DOFS_PER_NODE]; points.len()];
    for k in 0..points.len().saturating_sub(1) {
        let d = sub(points[k + 1], points[k]);
        let length = dot(d, d).sqrt();
        if length <= 0.0 {
            continue;
        }
        let d = d.map(|v| v / length);
        let about = cross(d, normal);
        let shear = (bending_n_m[k] - bending_n_m[k + 1]) / length;
        let torsion = 0.5 * (torsion_n_m[k] + torsion_n_m[k + 1]);
        // the element hands its resultant to its inner node and takes it
        // from the outer one
        for (node, bending, sign) in [(k, bending_n_m[k], -1.0), (k + 1, bending_n_m[k + 1], 1.0)] {
            for i in 0..3 {
                loads[node][i] += sign * shear * normal[i];
                loads[node][FIRST_ROTATION_DOF + i] += sign * (bending * about[i] + torsion * d[i]);
            }
        }
    }
    loads
}

/// The couplings of all statically indeterminate surfaces from the deck
/// runs and the surface results of the first pass.
pub fn couple(built: &Built, runs: &[DeckRun]) -> Vec<SurfaceCoupling> {
    let project = &built.project;
    let surfaces: Vec<(ParentComponent, usize, Supports)> = project
        .components
        .control_surface_lists()
        .into_iter()
        .flat_map(|(parent, list)| {
            list.iter()
                .enumerate()
                .filter_map(move |(index, s)| Some((parent, index, Supports::of(s)?)))
        })
        .filter(|(_, _, s)| s.determinate().is_none())
        .collect();
    let options = ModesOptions {
        control_surfaces: Some(ControlSurfaceModel::Rigid),
        nodes_at_supports: true,
        ..ModesOptions::default()
    };
    let stick = held_stick(built, runs, &options);
    surfaces
        .into_iter()
        .map(|(parent, index, supports)| SurfaceCoupling {
            parent,
            index,
            coupling: stick
                .as_ref()
                .map_err(Clone::clone)
                .and_then(|stick| couple_surface(built, runs, stick, parent, index, &supports)),
        })
        .collect()
}

/// The stick model held at the wing centre.
fn held_stick(
    built: &Built,
    runs: &[DeckRun],
    options: &ModesOptions,
) -> Result<StickModel, String> {
    let mut stick = modes::build_model(built, runs, options)?;
    let root = parent_nodes(&stick, ParentComponent::Wing)
        .first()
        .ok_or("kein Flügelknoten im Stabmodell")?
        .1;
    stick
        .model
        .constraints
        .extend((0..DOFS_PER_NODE).map(|dof| (root, dof)));
    Ok(stick)
}

fn couple_surface(
    built: &Built,
    runs: &[DeckRun],
    stick: &StickModel,
    parent: ParentComponent,
    index: usize,
    supports: &Supports,
) -> Result<ParentCoupling, String> {
    const NO_BEAM: &str = "Mutterbauteil ohne Balken im Stabmodell";
    let frame = parent_frame(&built.project, &built.derived, parent).ok_or(NO_BEAM)?;
    let lists = built.project.components.control_surface_lists();
    let surface = lists
        .iter()
        .find(|(p, _)| *p == parent)
        .and_then(|(_, list)| list.get(index))
        .ok_or(NO_BEAM)?;
    let nodes = parent_nodes(stick, parent);
    let hinge_point =
        |y: f64| frame.global_point(y, super::hinge_line_fraction(surface, &frame, y));
    let probes = probes(stick, &nodes, &frame, &hinge_point, supports).ok_or(NO_BEAM)?;
    let dofs = stick.model.dof_count();
    let mut loads: Vec<Vec<f64>> = probes.iter().map(|p| p.load(dofs)).collect();
    // the parent cases, each once
    let first_pass: Option<&SurfaceResult> = built
        .surfaces
        .iter()
        .find(|s| s.parent == parent && s.index == index);
    let kind = match parent {
        ParentComponent::Wing => ComponentKind::Wing,
        ParentComponent::HorizontalTail => ComponentKind::HorizontalTail,
        ParentComponent::VerticalTail => ComponentKind::VerticalTail,
    };
    let output = runs.iter().find(|r| r.deck.kind == kind).map(|r| &r.output);
    let points: Vec<[f64; 3]> = nodes
        .iter()
        .map(|&(_, n)| stick.model.nodes[n].position_m)
        .collect();
    let mut titles: Vec<&str> = Vec::new();
    for case in first_pass.iter().flat_map(|s| &s.cases) {
        let Some(title) = case.case.parent_case.as_deref() else {
            continue;
        };
        if titles.contains(&title) {
            continue;
        }
        let Some(cuts) = output.and_then(|o| parent_cuts(o, title)) else {
            continue;
        };
        let at: Vec<[f64; 2]> = nodes
            .iter()
            .map(|&(y, _)| cut_at(&cuts, frame.span_m(), y))
            .collect();
        let bending: Vec<f64> = at.iter().map(|c| c[0]).collect();
        let torsion: Vec<f64> = at.iter().map(|c| c[1]).collect();
        let mut load = vec![0.0; dofs];
        for (&(_, node), values) in
            nodes
                .iter()
                .zip(loads_from_cuts(&points, &bending, &torsion, frame.normal()))
        {
            for (i, v) in values.iter().enumerate() {
                load[DOFS_PER_NODE * node + i] += v;
            }
        }
        titles.push(title);
        loads.push(load);
    }
    let slices: Vec<&[f64]> = loads.iter().map(Vec::as_slice).collect();
    let motions = stick
        .model
        .static_displacements_many(&slices)
        .map_err(|e| e.to_string())?;
    let (unit, cases) = motions.split_at(probes.len());
    let compliance: Vec<Vec<f64>> = probes
        .iter()
        .map(|p| unit.iter().map(|u| p.read(u)).collect())
        .collect();
    let cases = first_pass
        .iter()
        .flat_map(|s| &s.cases)
        .filter_map(|case| {
            let title = case.case.parent_case.as_deref()?;
            let motion = &cases[titles.iter().position(|t| *t == title)?];
            let reactions: Vec<f64> = case
                .hinge_reactions_n
                .iter()
                .chain(&case.track_moments_n_m)
                .copied()
                .collect();
            let free = probes
                .iter()
                .zip(&compliance)
                .map(|(p, row)| {
                    let own: f64 = row.iter().zip(&reactions).map(|(c, r)| c * r).sum();
                    p.read(motion) + own
                })
                .collect();
            Some(CaseMotion {
                case: case.case.title.clone(),
                free,
            })
        })
        .collect();
    Ok(ParentCoupling { compliance, cases })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::modal::{BeamElement, BeamSection, Model};

    /// A swept cantilever, loaded by the nodal loads of given cut loads: the
    /// tip moves as the integrated curvature and twist say,
    /// constant MB: w = MB L^2 / 2 EI, constant MD: phi = MD L / GJ (nose
    /// up: a point behind the axis goes down), tip force F: w = F L^3 / 3 EI.
    #[test]
    fn cut_loads_bend_the_beam_by_hand() {
        let (ei, gj, length) = (3.0e4, 2.0e4, 3.0);
        let (sin, cos) = 20f64.to_radians().sin_cos();
        let section = BeamSection {
            ea_n: 1.0e8,
            ei_w_n_m2: ei,
            ei_v_n_m2: 10.0 * ei,
            gj_n_m2: gj,
            ..BeamSection::default()
        };
        let normal = [0.0, 0.0, 1.0];
        let mut model = Model::default();
        let points: Vec<[f64; 3]> = (0..=6)
            .map(|i| {
                let s = length * i as f64 / 6.0;
                [s * sin, s * cos, 0.0]
            })
            .collect();
        for &p in &points {
            model.add_node(p, 0);
        }
        for i in 0..6 {
            model.beams.push(BeamElement {
                node_a: i,
                node_b: i + 1,
                up: normal,
                section_a: section,
                section_b: section,
            });
        }
        model.constraints.extend((0..DOFS_PER_NODE).map(|k| (0, k)));
        let tip = |bending: &[f64], torsion: &[f64]| {
            let load: Vec<f64> = loads_from_cuts(&points, bending, torsion, normal)
                .into_iter()
                .flatten()
                .collect();
            let u = model.static_displacements(&load).unwrap();
            let d = [sin, cos, 0.0];
            let twist = dot([u[39], u[40], u[41]], d);
            (u[38], twist)
        };
        let zero = [0.0; 7];
        let (w, twist) = tip(&[40.0; 7], &zero);
        assert!((w - 40.0 * 9.0 / (2.0 * ei)).abs() < 1e-9 && twist.abs() < 1e-12);
        let (w, twist) = tip(&zero, &[25.0; 7]);
        assert!(w.abs() < 1e-12 && (twist - 25.0 * 3.0 / gj).abs() < 1e-9);
        let force: Vec<f64> = (0..=6).map(|i| 12.0 * (3.0 - 0.5 * i as f64)).collect();
        let (w, _) = tip(&force, &zero);
        assert!((w - 12.0 * 27.0 / (3.0 * ei)).abs() < 1e-9);
    }

    #[test]
    fn cuts_between_the_stations() {
        let cuts = [[0.0, 10.0, 4.0], [1.0, 6.0, 2.0]];
        assert_eq!(cut_at(&cuts, 2.0, 0.5), [8.0, 3.0]);
        assert_eq!(cut_at(&cuts, 2.0, 1.5), [3.0, 1.0]);
        assert_eq!(cut_at(&cuts, 2.0, 2.0), [0.0, 0.0]);
    }
}
