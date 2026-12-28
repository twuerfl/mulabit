//! Classification of the elastic modes: symmetry from the mirror image of the
//! shape, component and deformation from the strain energies, names.

use super::*;

/// Mirror partner of every node (itself on the plane y = 0); None without
/// a partner.
pub(super) fn mirror_map(model: &Model) -> Vec<Option<usize>> {
    let nodes = &model.nodes;
    (0..nodes.len())
        .map(|i| {
            let [x, y, z] = nodes[i].position_m;
            (0..nodes.len()).find(|&j| {
                let p = nodes[j].position_m;
                (p[0] - x).abs() < MIRROR_TOLERANCE_M
                    && (p[1] + y).abs() < MIRROR_TOLERANCE_M
                    && (p[2] - z).abs() < MIRROR_TOLERANCE_M
            })
        })
        .collect()
}

/// Symmetry of a mode shape: the mirror image of a symmetric mode is the
/// mode itself (u_x, u_z, theta_y even; u_y, theta_x, theta_z odd).
fn symmetry_of(shape: &[f64], mirror: &[Option<usize>]) -> Symmetry {
    const PARITY: [f64; 6] = [1.0, -1.0, 1.0, -1.0, 1.0, -1.0];
    let (mut even, mut odd) = (0.0, 0.0);
    for (i, partner) in mirror.iter().enumerate() {
        let Some(j) = *partner else { continue };
        for d in 0..3 {
            // translations only (the rotations have other units)
            let a = shape[DOFS_PER_NODE * i + d];
            let b = PARITY[d] * shape[DOFS_PER_NODE * j + d];
            even += (a - b).powi(2);
            odd += (a + b).powi(2);
        }
    }
    if even <= odd {
        Symmetry::Symmetric
    } else {
        Symmetry::Antisymmetric
    }
}

/// German label of a symmetry.
pub(super) fn symmetry_label(symmetry: Symmetry) -> &'static str {
    match symmetry {
        Symmetry::Symmetric => "symmetrisch",
        Symmetry::Antisymmetric => "antisymmetrisch",
    }
}

/// German label of a classification; `role`: role of the horizontal
/// surface.
pub fn label(class: &ModeClass, role: HorizontalSurfaceRole) -> String {
    let deformation = match class.deformation {
        Deformation::VerticalBending => "Biegung",
        Deformation::InPlaneBending => "Schwenkbiegung",
        Deformation::Torsion => "Torsion",
        Deformation::Axial => "längs",
        Deformation::Rotation => "Drehschwingung",
    };
    let tail_label = |short: &str| match class.deformation {
        Deformation::Axial => format!("{short} längs"),
        _ => format!("{short}-{deformation}"),
    };
    let what = match (class.component, class.deformation) {
        (StickComponent::Wing, Deformation::VerticalBending) => "Flügelbiegung".into(),
        (StickComponent::Wing, Deformation::InPlaneBending) => "Flügel-Schwenkbiegung".into(),
        (StickComponent::Wing, Deformation::Torsion) => "Flügeltorsion".into(),
        (StickComponent::Wing, Deformation::Axial) => "Flügel längs".into(),
        // both panels of a V-tail bend normal to their own plane
        (StickComponent::HorizontalTail, Deformation::VerticalBending) if role.is_v_tail() => {
            format!("{}-Flächenbiegung", role.short_label())
        }
        (StickComponent::HorizontalTail, _) => tail_label(role.short_label()),
        (StickComponent::Fuselage, Deformation::VerticalBending) => "Rumpf-Vertikalbiegung".into(),
        (StickComponent::Fuselage, Deformation::InPlaneBending) => "Rumpf-Seitenbiegung".into(),
        (StickComponent::Fuselage, Deformation::Torsion) => "Rumpftorsion".into(),
        (StickComponent::Fuselage, Deformation::Axial) => "Rumpf längs".into(),
        (StickComponent::VerticalTail, _) => tail_label("SLW"),
        (component, _) => format!("{}-{deformation}", component.label(role)),
    };
    format!("{}. {what} {}", class.order, symmetry_label(class.symmetry))
}

/// Strain energies of an elastic mode by stick component and kind
/// (columns: axial, w-bending, v-bending, torsion, rotation; the rotation
/// of a control surface is its torsion and its actuator spring), their
/// total and the symmetry of the mode.
pub(super) struct EnergyTable {
    rows: [[f64; 5]; StickComponent::ALL.len()],
    total: f64,
    symmetry: Symmetry,
}

impl EnergyTable {
    /// Share of the hinge rotation of a control surface in the mode's
    /// strain energy.
    fn rotation_share(&self, component: StickComponent) -> f64 {
        self.rows[component.index()][4] / self.total
    }
}

pub(super) fn energy_table(
    model: &Model,
    components: &[StickComponent],
    shape: &[f64],
    mirror: &[Option<usize>],
    half: HalfModel,
) -> Option<EnergyTable> {
    let energies = model.element_energies(shape).ok()?;
    let mut rows = [[0.0; 5]; StickComponent::ALL.len()];
    for (beam, e) in model.beams.iter().zip(&energies) {
        let component = components[beam.node_a];
        let c = component.index();
        for k in 0..4 {
            let column = if k == 3 && component.is_control_surface() {
                4
            } else {
                k
            };
            rows[c][column] += e[k];
        }
    }
    for (spring, e) in model.springs.iter().zip(model.spring_energies(shape)) {
        rows[components[spring.node_a].index()][4] += e;
    }
    let total: f64 = rows.iter().flatten().sum();
    if total.is_nan() || total <= 0.0 {
        return None;
    }
    let symmetry = match half {
        HalfModel::Full => symmetry_of(shape, mirror),
        HalfModel::Symmetric => Symmetry::Symmetric,
        HalfModel::Antisymmetric => Symmetry::Antisymmetric,
    };
    Some(EnergyTable {
        rows,
        total,
        symmetry,
    })
}

/// Smallest share of a control surface's hinge rotation in the strain
/// energy of a mode for it to be named that surface's rotation mode when
/// no mode is dominated by the rotation [-]: the rotation is then the
/// largest single participation of the surface (in a dense spectrum the
/// rotation couples with surface and fuselage bending and rarely holds
/// the majority); a generic classification threshold, no aircraft data.
pub const SURFACE_ROTATION_PARTICIPATION: f64 = 0.25;

/// The rotation modes by participation (mode index, surface): for every
/// control surface and symmetry without a mode whose dominant
/// deformation is its rotation, the mode with the largest rotation share
/// of that surface among the modes whose largest component energy is
/// that surface's, if at least [`SURFACE_ROTATION_PARTICIPATION`].
pub(super) fn rotation_modes(tables: &[Option<EnergyTable>]) -> Vec<(usize, StickComponent)> {
    let mut out = Vec::new();
    for surface in StickComponent::ALL
        .iter()
        .copied()
        .filter(|c| c.is_control_surface())
    {
        for symmetry in [Symmetry::Symmetric, Symmetry::Antisymmetric] {
            let candidates = || {
                tables
                    .iter()
                    .enumerate()
                    .filter_map(|(i, t)| t.as_ref().map(|t| (i, t)))
                    .filter(|(_, t)| t.symmetry == symmetry)
            };
            let dominated = candidates().any(|(_, t)| {
                let (component, kind) = dominant(t);
                component == surface && kind == Deformation::Rotation
            });
            if dominated {
                continue;
            }
            // only modes dominated by the surface itself (a mode of the
            // main structure keeps its name, e.g. the wing torsion with
            // the flap rotation in it)
            let best = candidates()
                .filter(|(i, _)| !out.iter().any(|(m, _)| m == i))
                .filter(|(_, t)| dominant(t).0 == surface)
                .map(|(i, t)| (i, t.rotation_share(surface)))
                .max_by(|a, b| a.1.total_cmp(&b.1));
            if let Some((mode, share)) = best {
                if share >= SURFACE_ROTATION_PARTICIPATION {
                    out.push((mode, surface));
                }
            }
        }
    }
    out
}

const KINDS: [Deformation; 5] = [
    Deformation::Axial,
    Deformation::VerticalBending,
    Deformation::InPlaneBending,
    Deformation::Torsion,
    Deformation::Rotation,
];

/// The component with the most strain energy and its largest kind.
pub(super) fn dominant(table: &EnergyTable) -> (StickComponent, Deformation) {
    let component = *StickComponent::ALL
        .iter()
        .max_by(|a, b| {
            let sum = |c: &StickComponent| table.rows[c.index()].iter().sum::<f64>();
            sum(a).total_cmp(&sum(b))
        })
        .expect("components");
    let row = table.rows[component.index()];
    let k = (0..KINDS.len())
        .max_by(|&a, &b| row[a].total_cmp(&row[b]))
        .expect("five kinds");
    (component, KINDS[k])
}

/// Classification of an elastic mode: the dominant component and kind,
/// or the rotation of `rotation_of` (participation, [`rotation_modes`]).
pub(super) fn classify(
    table: &EnergyTable,
    rotation_of: Option<StickComponent>,
    counters: &mut Vec<(StickComponent, Deformation, Symmetry, usize)>,
) -> ModeClass {
    let (component, kind) = match rotation_of {
        Some(surface) => (surface, Deformation::Rotation),
        None => dominant(table),
    };
    let row = table.rows[component.index()];
    let k = KINDS.iter().position(|d| *d == kind).expect("a kind");
    let key = (component, kind, table.symmetry);
    let order = match counters.iter_mut().find(|c| (c.0, c.1, c.2) == key) {
        Some(c) => {
            c.3 += 1;
            c.3
        }
        None => {
            counters.push((key.0, key.1, key.2, 1));
            1
        }
    };
    ModeClass {
        component,
        deformation: kind,
        symmetry: table.symmetry,
        order,
        component_energy_share: row.iter().sum::<f64>() / table.total,
        deformation_energy_share: row[k] / table.total,
    }
}

/// English name of a classification (listing).
pub(super) fn english_name(class: &ModeClass, role: HorizontalSurfaceRole) -> String {
    let component = match class.component {
        StickComponent::Wing => "wing",
        StickComponent::HorizontalTail => role.english_label(),
        StickComponent::Fuselage => "fuselage",
        StickComponent::VerticalTail => "vertical tail",
        StickComponent::Aileron => "aileron",
        StickComponent::Flap => "flap",
        StickComponent::Elevator if role.is_v_tail() => "ruddervator",
        StickComponent::Elevator => "elevator",
        StickComponent::Rudder => "rudder",
    };
    let deformation = match (class.component, class.deformation) {
        (StickComponent::Fuselage, Deformation::VerticalBending) => "vertical bending",
        (StickComponent::Fuselage, Deformation::InPlaneBending) => "lateral bending",
        (StickComponent::HorizontalTail, Deformation::VerticalBending) if role.is_v_tail() => {
            "panel bending"
        }
        (_, Deformation::VerticalBending) => "bending",
        (_, Deformation::InPlaneBending) => "in-plane bending",
        (_, Deformation::Torsion) => "torsion",
        (_, Deformation::Axial) => "axial",
        (_, Deformation::Rotation) => "rotation",
    };
    let symmetry = match class.symmetry {
        Symmetry::Symmetric => "symmetric",
        Symmetry::Antisymmetric => "antisymmetric",
    };
    let ordinal = match class.order {
        1 => "1st".to_string(),
        2 => "2nd".to_string(),
        3 => "3rd".to_string(),
        n => format!("{n}th"),
    };
    format!("{ordinal} {component} {deformation}, {symmetry}")
}
