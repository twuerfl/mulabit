//! Fuselage line mass m'(x) and its lumping onto the cuts of a fuselage
//! cantilever (docs/PROJECT.md "Fuselage line mass").
//!
//! The masses carried by the fuselage are the rows of the mass breakdown
//! attached to the fuselage or the vertical tail: the derived fuselage
//! structure, distributed like the shell of the stick model (perimeter of
//! the section, ramp-weighted to an entered empty CG), the exterior
//! finish (the same shell distribution without the ramp), the rings of the
//! frames with a profile at their stations, and the items at their positions
//! (spread uniformly over the x length of an
//! `inertia_box`, else points). A cantilever cut sees the masses on its
//! free side. Per interval between two neighbouring cuts (and beyond the
//! free-end section) the masses are lumped into one load at their centre
//! of gravity: Q and M at every cut are then exact, and the deck carries
//! a handful of RUPL cards per load case instead of the distribution.

use super::derive::Derived;
use super::masses::{self, MassRowKind};
use super::model::*;

/// Which loading of the payload and fuel items a load case takes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Loading {
    /// The loading of this mass case (index into `Project::mass_cases`).
    Case(usize),
    /// Per item the largest loading of all mass cases: the cases without a
    /// mass case of their own (engine, landing, side load), conservative.
    Largest,
}

/// How a mass is spread along x.
#[derive(Clone, Debug, PartialEq)]
pub enum MassSpread {
    /// At the x of its centre of gravity.
    Point,
    /// Uniformly over [start, end] (the x length of the item's
    /// `inertia_box`, a homogeneous cuboid).
    Uniform { start_m: f64, end_m: f64 },
    /// Piecewise linear mass per length (x [m], m' [kg/m]): the fuselage
    /// structure and the fuselage finish.
    Table(Vec<(f64, f64)>),
}

/// One mass carried by the fuselage.
#[derive(Clone, Debug, PartialEq)]
pub struct FuselageMassPart {
    /// Row name of the mass breakdown.
    pub name: String,
    /// Mass (both sides of a mirrored item) [kg].
    pub mass_kg: f64,
    /// Centre of gravity x [m] and y [m] (a mirrored pair: y = 0).
    pub x_m: f64,
    pub y_m: f64,
    pub spread: MassSpread,
    /// A concentrated mass of the fuselage cases (an empty item of the
    /// fuselage, the ring of a frame or a row of the vertical tail): at or
    /// beyond the free-end
    /// section it is in the RULA resultant, not in the RUPL loads.
    pub concentrated: bool,
}

/// The masses carried by the fuselage in one loading.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FuselageLineMass {
    pub parts: Vec<FuselageMassPart>,
}

/// A lumped mass of the interval between two cuts (or beyond the free
/// end) of a cantilever.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MassLump {
    /// Centre of gravity x of the lump [m] (inside its interval).
    pub x_m: f64,
    /// Mass [kg].
    pub mass_kg: f64,
    /// First moment about the plane of symmetry, sum m y [kg m] (torsion of
    /// the vertical inertia of off-centre masses).
    pub y_moment_kg_m: f64,
}

/// Shortest x length of a uniform spread [m]: a shorter `inertia_box`
/// is a point. Far below any item size.
const MIN_SPREAD_LENGTH_M: f64 = 1e-6;

impl FuselageMassPart {
    /// Mass [kg] and first moment sum m x [kg m] of the part within the
    /// interval [a, b] of x (a <= b). A point counts when a <= x <= b; the
    /// caller makes the intervals disjoint for points.
    fn within(&self, a: f64, b: f64) -> (f64, f64) {
        match &self.spread {
            MassSpread::Point => {
                if self.x_m >= a && self.x_m <= b {
                    (self.mass_kg, self.mass_kg * self.x_m)
                } else {
                    (0.0, 0.0)
                }
            }
            MassSpread::Uniform { start_m, end_m } => {
                let (lo, hi) = (a.max(*start_m), b.min(*end_m));
                if hi <= lo {
                    return (0.0, 0.0);
                }
                let m = self.mass_kg * (hi - lo) / (end_m - start_m);
                (m, m * 0.5 * (lo + hi))
            }
            MassSpread::Table(nodes) => table_within(nodes, a, b),
        }
    }
}

/// Mass and first moment of a piecewise linear m'(x) within [a, b],
/// exact for the linear pieces (zero outside the table).
fn table_within(nodes: &[(f64, f64)], a: f64, b: f64) -> (f64, f64) {
    let mut mass = 0.0;
    let mut moment = 0.0;
    for w in nodes.windows(2) {
        let ((x0, q0), (x1, q1)) = (w[0], w[1]);
        let (lo, hi) = (a.max(x0), b.min(x1));
        if hi <= lo || x1 <= x0 {
            continue;
        }
        let at = |x: f64| q0 + (q1 - q0) * (x - x0) / (x1 - x0);
        let (qa, qb) = (at(lo), at(hi));
        let length = hi - lo;
        // linear load on [lo, hi]: integral and first moment
        mass += 0.5 * (qa + qb) * length;
        moment += length / 6.0 * (qa * (2.0 * lo + hi) + qb * (lo + 2.0 * hi));
    }
    (mass, moment)
}

/// The masses carried by the fuselage (rows of the mass breakdown attached
/// to the fuselage or the vertical tail) for a loading; `ground`: items
/// with an `extended_position` there (landing gear extended). None
/// without a mass breakdown or a fuselage outline.
pub fn line_mass(
    project: &Project,
    derived: &Derived,
    loading: Loading,
    ground: bool,
) -> Option<FuselageLineMass> {
    let report = derived.mass_breakdown.as_ref()?;
    let breakdown = project.mass_breakdown.as_ref()?;
    project.components.fuselage.as_ref()?;
    // rows of the loading: one case, or per row the largest of all cases
    let mut rows: Vec<masses::MassRow> = Vec::new();
    let cases: Vec<&masses::MassCaseBreakdown> = match loading {
        Loading::Case(m) => report.cases.get(m).into_iter().collect(),
        Loading::Largest => report.cases.iter().collect(),
    };
    for case in cases {
        for row in case
            .rows
            .iter()
            .filter(|r| project.components.carried_by_fuselage(&r.attached_to))
        {
            // an item may have the name of a control surface: the kind tells
            // them apart
            match rows
                .iter_mut()
                .find(|r| r.name == row.name && r.kind == row.kind)
            {
                Some(kept) if kept.mass_kg < row.mass_kg => *kept = row.clone(),
                Some(_) => {}
                None => rows.push(row.clone()),
            }
        }
    }
    let sill_pieces = masses::sill_longeron_pieces(project);
    let mut parts = Vec::new();
    for row in rows.into_iter().filter(|r| r.mass_kg > 0.0) {
        let fin = row.attached_to == "vertical_tail";
        if matches!(
            row.kind,
            MassRowKind::FuselageStructure | MassRowKind::Finish
        ) {
            // the finish lies on the shell without the weighting to an
            // entered empty CG (its mass and position are known)
            let target_x = (row.kind == MassRowKind::FuselageStructure)
                .then_some(report.fuselage_structure_target_x_m)
                .flatten();
            let table = masses::fuselage_structure_line_mass(project, row.mass_kg, target_x);
            let Some(cg) = row.cg_m else { continue };
            if table.is_empty() {
                continue;
            }
            parts.push(FuselageMassPart {
                name: row.name,
                mass_kg: row.mass_kg,
                x_m: cg[0],
                y_m: 0.0,
                spread: MassSpread::Table(table),
                concentrated: false,
            });
            continue;
        }
        if row.kind == MassRowKind::SillLongeron {
            // the caps along their x range, piecewise constant per lay-up
            let cutout = row
                .name
                .strip_suffix(masses::SILL_LONGERON_ROW_SUFFIX)
                .unwrap_or(&row.name);
            let table = masses::sill_longeron_line_mass(&sill_pieces, cutout);
            if let (Some(cg), false) = (row.cg_m, table.is_empty()) {
                parts.push(FuselageMassPart {
                    name: row.name,
                    mass_kg: row.mass_kg,
                    x_m: cg[0],
                    y_m: 0.0,
                    spread: MassSpread::Table(table),
                    concentrated: false,
                });
            }
            continue;
        }
        let item = (row.kind == MassRowKind::Item)
            .then(|| breakdown.items.iter().find(|i| i.name == row.name))
            .flatten();
        let mut cg = row.cg_m;
        if let Some(p) = item.and_then(|i| i.extended_position).filter(|_| ground) {
            let mirrored = item.is_some_and(|i| i.mirrored);
            cg = Some([p.x_m, if mirrored { 0.0 } else { p.y_m }, p.z_m]);
        }
        // a position that is not known is reported by the mass checks
        let Some(cg) = cg else { continue };
        let length = item
            .and_then(|i| i.inertia_box)
            .map_or(0.0, |b| b.x_m.max(0.0));
        let spread = if length > MIN_SPREAD_LENGTH_M {
            MassSpread::Uniform {
                start_m: cg[0] - 0.5 * length,
                end_m: cg[0] + 0.5 * length,
            }
        } else {
            MassSpread::Point
        };
        parts.push(FuselageMassPart {
            name: row.name,
            mass_kg: row.mass_kg,
            x_m: cg[0],
            y_m: cg[1],
            spread,
            concentrated: fin || row.category == MassCategory::Empty,
        });
    }
    Some(FuselageLineMass { parts })
}

impl FuselageLineMass {
    /// The concentrated masses. Those at or beyond the free-end section of a
    /// cantilever belong to the resultant of its cases; [`Self::lumps`]
    /// leaves out exactly the same parts.
    pub fn concentrated(&self) -> impl Iterator<Item = &FuselageMassPart> {
        self.parts.iter().filter(|p| p.concentrated)
    }

    /// Total mass [kg].
    pub fn total_kg(&self) -> f64 {
        self.parts.iter().map(|p| p.mass_kg).sum()
    }

    /// Masses [kg] of the forward cantilever (up to and including its
    /// clamp station), of the wing carry-through between the clamps and of
    /// the rear cantilever (from its clamp station on). A point at a clamp
    /// station is seen by that clamp cut; with one spar frame (both clamps
    /// equal) it counts forward.
    pub fn split_kg(&self, forward_clamp_x_m: f64, rear_clamp_x_m: f64) -> [f64; 3] {
        let mut ahead = 0.0;
        let mut behind = 0.0;
        for part in &self.parts {
            ahead += part
                .within_open_below(f64::NEG_INFINITY, forward_clamp_x_m)
                .0;
            let rear = if rear_clamp_x_m <= forward_clamp_x_m {
                part.within_open_below(rear_clamp_x_m, f64::INFINITY)
            } else {
                part.within_open_above(rear_clamp_x_m, f64::INFINITY)
            };
            behind += rear.0;
        }
        let total = self.total_kg();
        [ahead, total - ahead - behind, behind]
    }

    /// The line mass in bins of `width_m` from the foremost to the aftmost
    /// mass: (bin start [m], bin end [m], mass [kg]); m'(x) of a bin is
    /// its mass / width (a point mass counts in the bin containing it).
    pub fn bins(&self, width_m: f64) -> Vec<(f64, f64, f64)> {
        let mut start = f64::INFINITY;
        let mut end = f64::NEG_INFINITY;
        for part in &self.parts {
            let (a, b) = match &part.spread {
                MassSpread::Point => (part.x_m, part.x_m),
                MassSpread::Uniform { start_m, end_m } => (*start_m, *end_m),
                MassSpread::Table(nodes) => match (nodes.first(), nodes.last()) {
                    (Some(f), Some(l)) => (f.0, l.0),
                    _ => continue,
                },
            };
            start = start.min(a);
            end = end.max(b);
        }
        if !(width_m > 0.0 && end >= start) {
            return Vec::new();
        }
        let count = (((end - start) / width_m).floor() as usize) + 1;
        let mut bins: Vec<(f64, f64, f64)> = (0..count)
            .map(|k| {
                let a = start + k as f64 * width_m;
                (a, a + width_m, 0.0)
            })
            .collect();
        for part in &self.parts {
            if matches!(part.spread, MassSpread::Point) {
                let k = (((part.x_m - start) / width_m).floor() as usize).min(count - 1);
                bins[k].2 += part.mass_kg;
            } else {
                for bin in &mut bins {
                    bin.2 += part.within(bin.0, bin.1).0;
                }
            }
        }
        bins
    }

    /// Mass on the free side of the cuts of a cantilever, lumped per
    /// interval. `cuts`: the section stations, ascending; `forward`: the
    /// free end is the first cut (forward segment), else the last. A cut
    /// sees the masses on its free side, a point mass at the cut
    /// included; the concentrated masses at or beyond the free-end
    /// section are in the RULA resultant and left out here. Masses on the
    /// clamp side of every cut load no cut and are left out. Lumps without
    /// mass are dropped.
    pub fn lumps(&self, cuts: &[f64], forward: bool) -> Vec<MassLump> {
        let (Some(&first), Some(&last)) = (cuts.first(), cuts.last()) else {
            return Vec::new();
        };
        let mut lumps = Vec::new();
        // intervals from the free end towards the clamp; for the forward
        // segment (-inf, c1], (c1, c2], ...; for the rear one [cn, inf),
        // [c(n-1), cn), ...
        let n = cuts.len();
        for k in 0..n {
            // interval k = 0 lies beyond the free-end section
            let (a, b) = if forward {
                (
                    if k == 0 {
                        f64::NEG_INFINITY
                    } else {
                        cuts[k - 1]
                    },
                    cuts[k],
                )
            } else {
                let i = n - 1 - k;
                (cuts[i], if k == 0 { f64::INFINITY } else { cuts[i + 1] })
            };
            let mut mass = 0.0;
            let mut moment_x = 0.0;
            let mut moment_y = 0.0;
            for part in &self.parts {
                // a concentrated mass at or beyond the free-end section is
                // wholly in the RULA resultant (also an inertia box
                // reaching into the segment)
                let in_resultant = part.concentrated
                    && if forward {
                        part.x_m <= first
                    } else {
                        part.x_m >= last
                    };
                if in_resultant {
                    continue;
                }
                let (m, mx) = if forward {
                    part.within_open_below(a, b)
                } else {
                    part.within_open_above(a, b)
                };
                mass += m;
                moment_x += mx;
                moment_y += m * part.y_m;
            }
            if mass > 0.0 {
                let x = (moment_x / mass).clamp(a, b);
                lumps.push(MassLump {
                    x_m: x,
                    mass_kg: mass,
                    y_moment_kg_m: moment_y,
                });
            }
        }
        lumps
    }
}

impl FuselageMassPart {
    /// [`Self::within`] on (a, b]: a point at a belongs to the interval
    /// below (forward segment, free side below the cut).
    fn within_open_below(&self, a: f64, b: f64) -> (f64, f64) {
        if matches!(self.spread, MassSpread::Point) && self.x_m <= a {
            return (0.0, 0.0);
        }
        self.within(a, b)
    }

    /// [`Self::within`] on [a, b): a point at b belongs to the interval
    /// above (rear segment, free side above the cut).
    fn within_open_above(&self, a: f64, b: f64) -> (f64, f64) {
        if matches!(self.spread, MassSpread::Point) && self.x_m >= b {
            return (0.0, 0.0);
        }
        self.within(a, b)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::consts::G0;
    use crate::section::fuselage::FuselagePointLoad;
    use crate::tolerance::ROUNDING_NOISE;

    /// Cut loads (Q, M) of the vertical case of lumps loaded with n g, by
    /// the RUPL rule (the load acts on the cuts between it and the clamp).
    fn cut_loads(lumps: &[MassLump], n: f64, x: f64, clamp_x_m: f64) -> (f64, f64) {
        let mut q = 0.0;
        let mut m = 0.0;
        for lump in lumps {
            let load = FuselagePointLoad {
                line: 0,
                x_m: lump.x_m,
                vertical_force_n: -n * G0 * lump.mass_kg,
                horizontal_force_n: 0.0,
                torsion_moment_n_m: 0.0,
                clamp_x_m,
            };
            if load.acts_on(x) {
                q += load.vertical_force_n;
                m += (load.x_m - x) * load.vertical_force_n;
            }
        }
        (q, m)
    }

    fn part(mass_kg: f64, x_m: f64, spread: MassSpread, concentrated: bool) -> FuselageMassPart {
        FuselageMassPart {
            name: String::new(),
            mass_kg,
            x_m,
            y_m: 0.0,
            spread,
            concentrated,
        }
    }

    /// Uniform m' on a rear cantilever clamped at x = 1 m, free end at the
    /// fuselage end 5 m (cuts 1 .. 5): Q = n g m' L and M = n g m' L^2/2
    /// at every cut, L = 5 - x, the clamp included -- exact, not only in
    /// the limit of a fine distribution.
    #[test]
    fn uniform_line_mass_closed_form() {
        let (q, n) = (10.0, 3.8);
        let mass = FuselageLineMass {
            parts: vec![part(
                40.0,
                3.0,
                MassSpread::Table(vec![(1.0, q), (5.0, q)]),
                false,
            )],
        };
        let cuts = [1.0, 2.0, 3.5, 5.0];
        let lumps = mass.lumps(&cuts, false);
        for &x in &cuts {
            let length = 5.0 - x;
            let (shear, moment) = cut_loads(&lumps, n, x, 1.0);
            let expected_q = -n * G0 * q * length;
            let expected_m = -n * G0 * q * length * length / 2.0;
            assert!(
                (shear - expected_q).abs() < ROUNDING_NOISE * 1e3,
                "Q at {x}"
            );
            assert!(
                (moment - expected_m).abs() < ROUNDING_NOISE * 1e3,
                "M at {x}"
            );
        }
        // the same on a forward cantilever (free end at 1 m, clamp 5 m)
        let lumps = mass.lumps(&cuts, true);
        for &x in &cuts {
            let length = x - 1.0;
            let (shear, moment) = cut_loads(&lumps, n, x, 5.0);
            assert!((shear + n * G0 * q * length).abs() < ROUNDING_NOISE * 1e3);
            assert!((moment - n * G0 * q * length * length / 2.0).abs() < ROUNDING_NOISE * 1e3);
        }
    }

    /// A point mass inside the segment loads the cuts on its clamp side
    /// only; a point at a cut belongs to that cut; a concentrated mass
    /// beyond the free end is in the resultant (no lump), a payload mass
    /// there is a lump.
    #[test]
    fn point_masses_inside_and_beyond() {
        let mass = FuselageLineMass {
            parts: vec![
                part(22.0, 2.0, MassSpread::Point, true),
                part(6.0, 1.5, MassSpread::Point, true),
                part(
                    255.0,
                    1.0,
                    MassSpread::Uniform {
                        start_m: 0.5,
                        end_m: 1.6,
                    },
                    true,
                ),
                part(30.0, 1.2, MassSpread::Point, false),
                part(5.0, 2.2, MassSpread::Point, true),
            ],
        };
        // forward cantilever: free end 1.5, clamp 2.5
        let cuts = [1.5, 2.2, 2.5];
        let lumps = mass.lumps(&cuts, true);
        let n = 1.0;
        let w = |m: f64| -n * G0 * m;
        assert!((cut_loads(&lumps, n, 1.5, 2.5).0 - w(30.0)).abs() < 1e-9);
        assert!((cut_loads(&lumps, n, 2.2, 2.5).0 - w(57.0)).abs() < 1e-9);
        let (q, m) = cut_loads(&lumps, n, 2.5, 2.5);
        assert!((q - w(57.0)).abs() < 1e-9);
        let expected = w(30.0) * (1.2 - 2.5) + w(22.0) * (2.0 - 2.5) + w(5.0) * (2.2 - 2.5);
        assert!((m - expected).abs() < 1e-9);
        assert!((mass.total_kg() - 318.0).abs() < 1e-12);
    }

    /// Mass and moment of a linear table piece, clipped.
    #[test]
    fn table_integral() {
        let nodes = [(0.0, 0.0), (2.0, 4.0)];
        let (m, mx) = table_within(&nodes, 1.0, 3.0);
        // m' = 2x on [1, 2]: 3 kg, moment 14/3
        assert!((m - 3.0).abs() < 1e-12);
        assert!((mx - 14.0 / 3.0).abs() < 1e-12);
    }
}
