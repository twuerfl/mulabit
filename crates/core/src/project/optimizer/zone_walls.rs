//! Structural mass of the components from the zone areas of the optimizer:
//! the walls of the computed cross sections with the stacks of the project.
//! After a change of the stacks the mass follows without a new computation.

use super::evaluate::{wall_area, zone_geometry, zone_masses};
use super::plan::{self, OwnerPlan};
use super::Target;
use crate::output::json::{section_output, SectionOut};
use crate::project::summary::DeckRun;
use crate::project::{fuselage_segments, Built, Project};

/// Mass of one lay-up zone of the modelled part.
#[derive(Clone, Debug, PartialEq)]
pub struct ZoneMass {
    pub zone: String,
    pub area_m2: f64,
    pub mass_kg: f64,
}

/// Mass of the lay-up zones of a component: skins, webs and caps with the
/// adhesive films of the cores, without ribs, frames, the profile flanges
/// of sill longerons, bonded joints, fittings and paint.
#[derive(Clone, Debug, PartialEq)]
pub struct StructuralMass {
    /// How often the aircraft has the modelled part (2: both halves).
    pub count: usize,
    /// Zones of the modelled part (one half of a wing).
    pub zones: Vec<ZoneMass>,
}

impl StructuralMass {
    /// The modelled part [kg].
    pub fn part_kg(&self) -> f64 {
        self.zones.iter().map(|z| z.mass_kg).sum()
    }

    /// All parts of the aircraft, both halves of a wing [kg].
    pub fn total_kg(&self) -> f64 {
        self.count as f64 * self.part_kg()
    }
}

/// The walls of the zones of one component in the computed cross sections.
#[derive(Clone, Debug)]
pub struct ZoneWalls {
    owner: OwnerPlan,
    /// Per station the wall length of every zone [m].
    perimeters: Vec<(f64, Vec<f64>)>,
}

/// The walls of every component with lay-up zones, as the optimizer sees them
/// before it changes anything.
pub fn zone_walls(built: &Built, runs: &[DeckRun]) -> Vec<ZoneWalls> {
    let project = &built.project;
    let settings = project.optimizer.clone().unwrap_or_default();
    let (owners, _) = plan::plan(project, &built.derived, &settings);
    owners
        .into_iter()
        .filter_map(|owner| {
            let (perimeters, _) = match &owner.target {
                Target::Deck(name) => {
                    let companions = owner.companions.iter().map(|c| &c.deck);
                    let decks = std::iter::once(name).chain(companions);
                    let runs = decks.filter_map(|d| runs.iter().find(|r| &r.deck.name == d));
                    zone_geometry(runs.flat_map(|r| &r.output.sections), &owner)
                }
                Target::Surface(parent, index) => {
                    let surface = built
                        .surfaces
                        .iter()
                        .find(|s| s.parent == *parent && s.index == *index)?;
                    let sections = surface.sections.iter().enumerate();
                    let sections: Vec<SectionOut> =
                        sections.map(|(i, s)| section_output(i, s)).collect();
                    zone_geometry(&sections, &owner)
                }
            };
            (!perimeters.is_empty()).then_some(ZoneWalls { owner, perimeters })
        })
        .collect()
}

impl ZoneWalls {
    /// Are these the walls of the component `key` ("wing",
    /// "fuselage/<segment>")? The wing carry-through belongs to the segment
    /// whose lay-up it has.
    pub fn is_of(&self, key: &str) -> bool {
        self.owner.key == key || self.owner.companions.iter().any(|c| c.key == key)
    }

    /// Mass with the stacks of `project`, which may differ from those the
    /// sections were computed with: the walls stay.
    pub fn mass(&self, project: &Project) -> StructuralMass {
        let (resolved, _) = fuselage_segments::resolved(project);
        let masses = zone_masses(&resolved, &self.owner, &self.perimeters);
        let zones = self.owner.zones.iter().zip(masses).enumerate();
        StructuralMass {
            count: project.components.part_count(&self.owner.key),
            zones: zones
                .map(|(k, (zone, mass_kg))| ZoneMass {
                    zone: zone.name.clone(),
                    area_m2: wall_area(&self.perimeters, k, self.owner.range_m),
                    mass_kg,
                })
                .collect(),
        }
    }
}
