//! Named definitions and their references (`project::definition_edit`).

use mulabit_core::aero::cards::RunOptions;
use mulabit_core::input::json::InputError;
use mulabit_core::project::definition_edit::{
    add_airfoil, assign, choices, copy, current, fixed_names, free_name, is_optional, names,
    new_stack, options, problems, references, remove, rename, used_by, DefinitionError,
    DefinitionKind, Place,
};
use mulabit_core::project::layup::{generated_materials, zone_owners, MAX_PLY_NAME_LENGTH};
use mulabit_core::project::{
    self, profile_edit, summary, CarryThrough, ConcentratedMass, FuselageCrossSection,
    HighSpeedFlap, ParentComponent, ProfileShape, Project, ValueRef, WindowPosts,
};
use serde_json::{json, Value};
use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;

const EXAMPLES: [&str; 5] = [
    "legacy/LEGACY_PROJECT.json",
    "legacy/LEGACY_PROJECT_FOWLER.json",
    "varieze/VARIEZE_PROJECT.json",
    "vtail4/VTAIL4_PROJECT.json",
    "starship/STARSHIP_PROJECT.json",
];

/// A name no example has.
const NEW_NAME: &str = "renamed_definition";

fn example(file: &str) -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(file);
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

/// The Legacy with two fuselage cross sections, one at a station, and two cap
/// profiles, one at the sill longeron: a valid project with definitions of
/// every managed kind.
fn legacy_with_every_definition() -> Project {
    let mut p = example("legacy/LEGACY_PROJECT.json");
    let fuselage = p.components.fuselage.as_mut().unwrap();
    let section = FuselageCrossSection {
        name: "tail".into(),
        label: Some("Heck".into()),
        half_width_m: 0.47,
        upper_m: 0.3835,
        lower_m: 0.3835,
        upper_shape_factor: Some(1.0),
        lower_shape_factor: None,
        note: None,
    };
    let unused = FuselageCrossSection {
        name: "unused".into(),
        ..section.clone()
    };
    // no point of the top view has this x
    let station = fuselage.height.iter_mut().find(|p| p.x_m == 4.0).unwrap();
    station.cross_section = Some(section.name.clone());
    (station.upper_m, station.lower_m) = (None, None);
    fuselage.cross_sections = vec![section, unused];
    let name = profile_edit::add_from_sill(&mut p, 0, "sill_angle").unwrap();
    let kind = DefinitionKind::SectionProfile;
    let unused = copy(&mut p, kind, &name).unwrap();
    rename(&mut p, kind, &unused, "unused_profile").unwrap();
    p
}

/// The project as the GUI holds it: with derived fuselage segments.
fn resolved(project: &Project) -> Project {
    project::build(project, "test.json")
        .unwrap()
        .input_project()
        .clone()
}

fn all_names(project: &Project, kind: DefinitionKind) -> Vec<String> {
    names(project, kind).into_iter().map(Into::into).collect()
}

fn errors(project: &Project) -> Vec<String> {
    let errors = project::validate(project);
    errors.iter().map(ToString::to_string).collect()
}

// ---------------------------------------------------------------------
// the walk against the schema
// ---------------------------------------------------------------------

/// What a text field of the project file is.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Text {
    /// Names a definition of a kind; the walk must visit it.
    Reference(DefinitionKind),
    /// Names something that is no kind yet (zones, spar lines, conditions
    /// ...).
    OtherReference,
    /// Defines a name, a title or a remark.
    Free,
}

/// Every text field of the model as "Type.field". A field missing here is
/// new: decide what it is and, for a reference to a kind, add it to the walk
/// of `definition_edit`.
const TEXT_FIELDS: &[(&str, Text)] = {
    use DefinitionKind::*;
    use Text::*;
    &[
        ("LayupZone.stack", Reference(Stack)),
        ("CarryThrough.floor_stack", Reference(Stack)),
        ("WindowPosts.stack", Reference(Stack)),
        ("PressureBulkhead.stack", Reference(Stack)),
        ("CapProfile.flange_stack", Reference(Stack)),
        ("AirfoilStation.airfoil", Reference(Airfoil)),
        ("ControlSurfaceSection.airfoil", Reference(Airfoil)),
        ("FowlerFlapAirfoil.airfoil", Reference(Airfoil)),
        ("StackLayer.ply", Reference(Ply)),
        ("StackLayer.core", Reference(Core)),
        ("PressureBulkhead.frame", Reference(Frame)),
        ("CapProfile.crippling_curve", Reference(CripplingCurve)),
        ("FuselageHeightPoint.cross_section", Reference(CrossSection)),
        ("SillLongeron.profile_name", Reference(SectionProfile)),
        ("Frame.profile_name", Reference(SectionProfile)),
        ("SectionProfile.stack", Reference(Stack)),
        // points and mass items
        ("ConcentratedMass.at", Reference(Point)),
        ("EngineInput.mass", Reference(MassItem)),
        ("Frame.carries", Reference(Point)),
        ("FuselageLoadCase.horizontal_force_at", Reference(Point)),
        ("FuselageLoadCase.vertical_force_at", Reference(Point)),
        ("MassCase.loading_kg", Reference(MassItem)),
        ("MassItem.at", Reference(Point)),
        ("NoseGearInput.main_gear", Reference(Point)),
        ("NoseGearInput.main_gear_mass", Reference(MassItem)),
        ("NoseGearInput.wheel", Reference(Point)),
        ("PropellerInput.mass", Reference(MassItem)),
        // mass cases, speeds, load factors, load cases, distributions
        ("Environment.load_cases", Reference(LoadCaseTitle)),
        ("FrequencyLimits.mass_case", Reference(MassCase)),
        ("HighSpeedFlap.distribution", Reference(AlphaDistribution)),
        ("MassCase.speeds_kmh", Reference(Speed)),
        (
            "RegulationWingInput.aileron_va_distribution",
            Reference(AlphaDistribution),
        ),
        (
            "RegulationWingInput.aileron_vd_distribution",
            Reference(AlphaDistribution),
        ),
        (
            "RegulationWingInput.base_distributions",
            Reference(AlphaDistribution),
        ),
        (
            "RegulationWingInput.flap_distribution",
            Reference(AlphaDistribution),
        ),
        ("StiffnessTarget.load_case", Reference(LoadCaseTitle)),
        ("TailLoadCase.mass_case", Reference(MassCase)),
        ("TailLoadCase.speed", Reference(Speed)),
        ("WingLoadCase.distributions", Reference(AlphaDistribution)),
        ("WingLoadCase.load_factor", Reference(LoadFactor)),
        ("WingLoadCase.mass_case", Reference(MassCase)),
        ("WingLoadCase.speed", Reference(Speed)),
        // components, zones, spar lines, segments, control surfaces
        ("BucklingSettings.cap_crippling_zones", OtherReference),
        ("FuelTank.front_line", OtherReference),
        ("FuelTank.rear_line", OtherReference),
        ("FuselageLoadCase.segment", Reference(FuselageSegment)),
        ("NamedAlphaDistribution.control_surface", OtherReference),
        ("OptimizerSettings.core_allowed_zones", OtherReference),
        ("OptimizerSettings.fixed_zones", OtherReference),
        ("OptimizerSettings.inactive_variables", OtherReference),
        ("ShellRegion.to_line", OtherReference),
        ("SillLongeron.zone", OtherReference),
        ("StiffnessTarget.component", OtherReference),
        ("WebOnLine.line", OtherReference),
        ("ZoneCondition.component", OtherReference),
        ("ZoneCondition.zone", OtherReference),
        // material conditions (`condition_edit`)
        ("CoreCondition.condition", OtherReference),
        ("Environment.condition", OtherReference),
        ("PlyCondition.condition", OtherReference),
        ("ZoneCondition.condition", OtherReference),
        // names, titles, remarks; the names of `load_factors` and
        // `speeds_kmh` are the keys
        ("AircraftAerodynamics.canard_upwash_note", Free),
        ("Airfoil.name", Free),
        ("Airfoil.source", Free),
        ("CarryThrough.bay_torque_note", Free),
        ("CarryThrough.fitting_note", Free),
        ("ConcentratedMass.name", Free),
        ("ControlSurface.label", Free),
        ("ControlSurface.name", Free),
        ("CoreCondition.source", Free),
        ("CoreMaterial.label", Free),
        ("CoreMaterial.name", Free),
        ("CoreMaterial.source", Free),
        ("CripplingCurve.name", Free),
        ("CripplingCurve.note", Free),
        ("CripplingCurve.source", Free),
        ("DragMeasurements.note", Free),
        ("DragPenalty.note", Free),
        ("Environment.name", Free),
        ("Finish.label", Free),
        ("Finish.note", Free),
        ("Finish.source", Free),
        ("Frame.label", Free),
        ("Frame.name", Free),
        ("FuelTank.label", Free),
        ("FuselageCrossSection.label", Free),
        ("FuselageCrossSection.name", Free),
        ("FuselageCrossSection.note", Free),
        ("FuselageCutout.label", Free),
        ("FuselageCutout.name", Free),
        ("FuselageLoadCase.title", Free),
        ("FuselageSegment.deck_name", Free),
        ("FuselageSegment.name", Free),
        ("FuselageStructure.deck_name_stem", Free),
        ("LayupZone.label", Free),
        ("LayupZone.name", Free),
        ("LibraryMaterial.name", Free),
        ("LiftingSurface.deck_name", Free),
        ("LiftingSurface.title", Free),
        ("MassBreakdown.note", Free),
        ("MassBreakdown.source", Free),
        ("MassCase.name", Free),
        ("MassCase.title", Free),
        ("MassItem.label", Free),
        ("MassItem.name", Free),
        ("MassItem.note", Free),
        ("MassItem.source", Free),
        ("NamedAlphaDistribution.name", Free),
        ("PerformanceInput.note", Free),
        ("PlyCondition.source", Free),
        ("PlyMaterial.label", Free),
        ("PlyMaterial.name", Free),
        ("PlyMaterial.source", Free),
        ("Pressurization.source", Free),
        ("Project.description", Free),
        ("Project.format", Free),
        ("Project.load_factors", Free),
        ("Project.name", Free),
        ("Project.schema_version", Free),
        ("Project.speeds_kmh", Free),
        ("PropellerModelInput.note", Free),
        ("ReferencePoint.label", Free),
        ("ReferencePoint.name", Free),
        ("Rib.label", Free),
        ("RunwayInput.note", Free),
        ("SectionValuesBasis.kept", Free),
        ("SectionValuesBasis.solver", Free),
        ("SectionProfile.label", Free),
        ("SectionProfile.name", Free),
        ("SectionProfile.note", Free),
        ("SillLongeron.note", Free),
        ("SparLine.name", Free),
        ("Stack.label", Free),
        ("Stack.name", Free),
        ("Stack.source", Free),
        ("StiffnessTarget.name", Free),
        ("StiffnessTarget.reason", Free),
        ("StoredPolar.contour", Free),
        ("StoredPolar.solver", Free),
        ("TailLoadCase.title", Free),
        ("VerticalTail.deck_name", Free),
        ("VerticalTail.title", Free),
        ("WindowPosts.note", Free),
        ("WingLoadCase.title", Free),
        // cards of a deck entered as steps
        ("Step.comment", Free),
        ("Step.dat_lines", Free),
        ("Step.line_label", Free),
        ("Step.lines", Free),
        ("Step.name", Free),
        ("Step.reason", Free),
        ("Step.text", Free),
        ("Step.title", Free),
    ]
};

/// Reference fields the schema allows but the program ignores: only the wing
/// has a carry-through.
const IGNORED_PATHS: [&str; 1] = ["components.horizontal_tail.carry_through.floor_stack"];

/// Walks the schema from the project down and collects the text fields.
struct SchemaWalk<'a> {
    types: &'a serde_json::Map<String, Value>,
    /// Path (list items as "[]") -> "Type.field".
    fields: BTreeMap<String, String>,
    /// Types on the way down (a type inside itself is not entered again).
    open: Vec<String>,
}

impl SchemaWalk<'_> {
    /// `owner`: "Type.field" of the value; `name`: its type name.
    fn visit(&mut self, schema: &Value, path: &str, owner: &str, type_name: &str) {
        let Some(schema) = schema.as_object() else {
            return;
        };
        if let Some(reference) = schema.get("$ref").and_then(Value::as_str) {
            let name = reference.rsplit('/').next().unwrap().to_string();
            if !self.open.contains(&name) {
                self.open.push(name.clone());
                let target = &self.types[&name];
                self.visit(target, path, owner, &name);
                self.open.pop();
            }
        }
        for key in ["anyOf", "oneOf", "allOf", "prefixItems"] {
            for part in schema
                .get(key)
                .and_then(Value::as_array)
                .into_iter()
                .flatten()
            {
                self.visit(part, path, owner, type_name);
            }
        }
        if let Some(items) = schema.get("items") {
            self.visit(items, &format!("{path}[]"), owner, type_name);
        }
        for (field, value) in schema
            .get("properties")
            .and_then(Value::as_object)
            .into_iter()
            .flatten()
        {
            let below = if path.is_empty() {
                field.clone()
            } else {
                format!("{path}.{field}")
            };
            self.visit(value, &below, &format!("{type_name}.{field}"), type_name);
        }
        let is_map = schema
            .get("additionalProperties")
            .is_some_and(Value::is_object);
        if is_map {
            let values = &schema["additionalProperties"];
            self.visit(values, &format!("{path}.*"), owner, type_name);
        }
        let is_text = match schema.get("type") {
            Some(Value::String(t)) => t == "string",
            Some(Value::Array(list)) => list.iter().any(|t| t == "string"),
            _ => false,
        };
        let is_choice = schema.contains_key("enum") || schema.contains_key("const");
        if is_map || (is_text && !is_choice) {
            self.fields.insert(path.to_string(), owner.to_string());
        }
    }
}

fn schema_text_fields() -> BTreeMap<String, String> {
    let schema = project::schema_value();
    let mut walk = SchemaWalk {
        types: schema["$defs"].as_object().unwrap(),
        fields: BTreeMap::new(),
        open: Vec::new(),
    };
    walk.visit(&schema, "", "Project", "Project");
    walk.fields
}

#[test]
fn every_text_field_is_classified() {
    let found: BTreeSet<String> = schema_text_fields().into_values().collect();
    let table: BTreeSet<String> = TEXT_FIELDS.iter().map(|(f, _)| f.to_string()).collect();
    assert_eq!(table.len(), TEXT_FIELDS.len(), "a field stands twice");
    let new: Vec<_> = found.difference(&table).collect();
    assert!(new.is_empty(), "not classified: {new:?}");
    let gone: Vec<_> = table.difference(&found).collect();
    assert!(gone.is_empty(), "not in the schema any more: {gone:?}");
}

/// A Legacy with every kind of reference: only for the walk, not to compute.
fn project_with_every_reference() -> Project {
    let mut p = legacy_with_every_definition();
    let stack = all_names(&p, DefinitionKind::Stack)[0].clone();
    let zone = p.components.wing.layup_zones[0].clone();
    let section = p.components.wing.control_surfaces[0].section.clone();
    let mut fowler = example("legacy/LEGACY_PROJECT_FOWLER.json").airfoils;
    fowler.retain(|a| a.fowler_flap.is_some());
    p.airfoils.extend(fowler);
    let c = &mut p.components;
    let carry_through = c
        .wing
        .carry_through
        .get_or_insert_with(CarryThrough::default);
    carry_through.floor_stack = Some(stack.clone());
    let tail = c.horizontal_tail.as_mut().unwrap();
    let fin = c.vertical_tail.as_mut().unwrap();
    for (zones, surfaces) in [
        (&mut c.wing.layup_zones, &mut c.wing.control_surfaces),
        (&mut tail.layup_zones, &mut tail.control_surfaces),
        (&mut fin.layup_zones, &mut fin.control_surfaces),
    ] {
        zones.push(zone.clone());
        surfaces[0].layup_zones.push(zone.clone());
        surfaces[0].section = section.clone();
    }
    let fuselage = c.fuselage.as_mut().unwrap();
    fuselage.window_posts = Some(WindowPosts {
        stack: stack.clone(),
        note: None,
    });
    let starship = example("starship/STARSHIP_PROJECT.json");
    fuselage.pressurization = starship.components.fuselage.unwrap().pressurization;
    let frame = fuselage.frames[0].name.clone();
    for bulkhead in fuselage.pressurization.as_mut().unwrap().bulkheads_mut() {
        bulkhead.frame = frame.clone();
        bulkhead.stack = Some(stack.clone());
    }
    // one sill longeron with the named profile, one with its own
    let mut opening = fuselage.cutouts[0].clone();
    opening.name = "second_opening".into();
    fuselage.cutouts.push(opening);
    assert!(profile_edit::assign(&mut p, 0, None));
    let fuselage = p.components.fuselage.as_mut().unwrap();
    let sill = fuselage.cutouts[0].sill_longeron.as_mut().unwrap();
    sill.profile.as_mut().unwrap().flange_stack = Some(stack.clone());
    let definition = &mut p.laminates.as_mut().unwrap().profiles[0];
    definition.profile.flange_stack = Some(stack);
    add_load_input(&mut p);
    p
}

/// Every reference of the masses and load cases.
fn add_load_input(p: &mut Project) {
    let explicit = example("legacy/LEGACY_PROJECT_EXPLICIT.json");
    p.load_cases.wing = explicit.load_cases.wing;
    p.load_cases.horizontal_tail = explicit.load_cases.horizontal_tail;
    p.load_cases.fuselage = explicit.load_cases.fuselage;
    let title = p.load_cases.wing[0].title.clone();
    let distribution = p.components.wing.alpha_distributions[0].name.clone();
    let point = p.reference_points[0].name.clone();
    let item = p.mass_breakdown.as_ref().unwrap().items[0].name.clone();
    p.load_cases.fuselage[0].horizontal_force_at = Some(ValueRef::Name(point.clone()));
    // an override of a speed of the aircraft
    p.mass_cases[0].speeds_kmh.insert("VC".into(), 300.0);
    p.environments[0].load_cases = Some(vec!["23.473".into(), title.clone()]);
    p.stiffness_targets[0].load_case = Some(title);
    p.optimizer =
        Some(serde_json::from_value(json!({ "frequency_limits": { "mass_case": "A" } })).unwrap());
    let regulation = p.load_cases.regulation.as_mut().unwrap();
    regulation.concentrated_masses.push(ConcentratedMass {
        name: "ballast".into(),
        mass_kg: 1.0,
        at: ValueRef::Name(point.clone()),
    });
    let wing = &mut regulation.wing;
    for field in [
        &mut wing.flap_distribution,
        &mut wing.aileron_va_distribution,
        &mut wing.aileron_vd_distribution,
    ] {
        *field = Some(distribution.clone());
    }
    wing.base_distributions = vec![distribution.clone()];
    wing.high_speed_flap = Some(HighSpeedFlap {
        distribution,
        above_speed_kmh: 300.0,
    });
    let propeller = regulation.engine.as_mut().unwrap().propeller.as_mut();
    propeller.unwrap().mass = Some(item.clone());
    regulation.nose_gear.as_mut().unwrap().main_gear_mass = Some(item);
    let frame = &mut p.components.fuselage.as_mut().unwrap().frames[0];
    frame.carries = vec![point];
    profile_edit::add_for_frame(p, 0, "ring").unwrap();
}

/// The same with entered fuselage segments instead of structure ranges.
fn project_with_entered_segments() -> Project {
    let mut p = resolved(&example("legacy/LEGACY_PROJECT.json"));
    let fuselage = p.components.fuselage.as_mut().unwrap();
    fuselage.structure = None;
    for segment in &mut fuselage.segments {
        segment.derived = None;
    }
    p
}

/// "a[12].b" -> "a[].b"
fn without_numbers(path: &str) -> String {
    path.chars().filter(|c| !c.is_ascii_digit()).collect()
}

/// The walk visits exactly the fields of the schema that are references to a
/// kind, each with the right kind.
#[test]
fn the_walk_visits_every_reference_field() {
    let class: BTreeMap<&str, Text> = TEXT_FIELDS.iter().copied().collect();
    let expected: BTreeMap<String, DefinitionKind> = schema_text_fields()
        .into_iter()
        .filter_map(|(path, field)| match class[field.as_str()] {
            Text::Reference(kind) => Some((path, kind)),
            _ => None,
        })
        .filter(|(path, _)| !IGNORED_PATHS.contains(&path.as_str()))
        .collect();
    let mut visited = BTreeMap::new();
    for p in [
        project_with_every_reference(),
        project_with_entered_segments(),
    ] {
        let file: Value = serde_json::from_str(&project::to_json(&p)).unwrap();
        for r in references(&p) {
            // the path leads to the name in the file
            let pointer = r.path.replace(['.', '['], "/").replace(']', "");
            let value = file.pointer(&format!("/{pointer}")).unwrap();
            let mut field = r.path.as_str();
            if value.is_number() {
                // the name is the key of a table
                field = field.strip_suffix(&format!(".{}", r.name)).unwrap();
            } else {
                assert_eq!(value.as_str(), Some(r.name.as_str()));
            }
            visited.insert(without_numbers(field), r.kind);
        }
    }
    assert_eq!(visited, expected);
}

// ---------------------------------------------------------------------
// rename
// ---------------------------------------------------------------------

#[test]
fn renaming_every_definition_and_back() {
    let examples = EXAMPLES.map(|file| (file, example(file)));
    let named = ("every definition", legacy_with_every_definition());
    for (file, project) in examples.into_iter().chain([named]) {
        let original = resolved(&project);
        let file_text = project::to_json(&original);
        let messages = errors(&original);
        for kind in DefinitionKind::MANAGED.iter().copied() {
            for old in all_names(&original, kind) {
                let context = format!("{file} {kind:?} {old}");
                let mut p = original.clone();
                let uses = used_by(&p, kind, &old).len();
                rename(&mut p, kind, &old, &format!(" {NEW_NAME} ")).unwrap();
                assert!(used_by(&p, kind, &old).is_empty(), "{context}");
                assert_eq!(used_by(&p, kind, NEW_NAME).len(), uses, "{context}");
                assert!(!names(&p, kind).contains(&old.as_str()), "{context}");
                // the copies in derived segments as well
                if kind == DefinitionKind::Stack {
                    let owners = zone_owners(&p);
                    let mut zones = owners.iter().flat_map(|o| o.zones);
                    assert!(zones.all(|z| z.stack != old), "{context}");
                }
                assert_eq!(errors(&p), messages, "{context}");
                rename(&mut p, kind, NEW_NAME, &old).unwrap();
                assert!(p == original, "{context}");
                assert_eq!(project::to_json(&p), file_text, "{context}");
            }
        }
    }
}

/// While another error keeps the fuselage segments from being derived again,
/// the structure range and the copies in the segments both follow.
#[test]
fn renaming_in_an_invalid_project() {
    let mut p = resolved(&example("legacy/LEGACY_PROJECT.json"));
    let fuselage = p.components.fuselage.as_mut().unwrap();
    let range = &mut fuselage.structure.as_mut().unwrap().ranges[0];
    range.x_end_m = range.x_start_m;
    let old = range.layup_zones[0].stack.clone();
    assert!(!errors(&p).is_empty());
    let stacks = |p: &Project| {
        let fuselage = p.components.fuselage.as_ref().unwrap();
        let ranges = &fuselage.structure.as_ref().unwrap().ranges;
        let mut zones: Vec<String> = Vec::new();
        for zone in ranges.iter().flat_map(|r| &r.layup_zones) {
            zones.push(zone.stack.clone());
        }
        let mut copies = Vec::new();
        for zone in fuselage.segments.iter().flat_map(|s| &s.layup_zones) {
            copies.push(zone.stack.clone());
        }
        (zones, copies)
    };
    let count = |list: &[String], name: &str| list.iter().filter(|s| *s == name).count();
    let (ranges, copies) = stacks(&p);
    let before = (count(&ranges, &old), count(&copies, &old));
    assert!(before.0 > 0 && before.1 > 0);
    rename(&mut p, DefinitionKind::Stack, &old, NEW_NAME).unwrap();
    let (ranges, copies) = stacks(&p);
    assert_eq!((count(&ranges, &old), count(&copies, &old)), (0, 0));
    let after = (count(&ranges, NEW_NAME), count(&copies, NEW_NAME));
    assert_eq!(after, before);
}

#[test]
fn names_that_are_refused() {
    let mut p = legacy_with_every_definition();
    let before = p.clone();
    for kind in DefinitionKind::MANAGED.iter().copied() {
        let list = all_names(&p, kind);
        let (first, second) = (list[0].clone(), list[1].clone());
        assert_eq!(
            rename(&mut p, kind, &first, "  "),
            Err(DefinitionError::MissingName)
        );
        assert_eq!(
            rename(&mut p, kind, &first, &second),
            Err(DefinitionError::NameTaken { name: second })
        );
        assert_eq!(
            rename(&mut p, kind, NEW_NAME, "x"),
            Err(DefinitionError::Unknown {
                name: NEW_NAME.into()
            })
        );
        // the same name, also with blanks: nothing to do
        assert_eq!(rename(&mut p, kind, &first, &format!("{first} ")), Ok(()));
    }
    let ply = all_names(&p, DefinitionKind::Ply)[0].clone();
    assert_eq!(
        rename(
            &mut p,
            DefinitionKind::Ply,
            &ply,
            &"x".repeat(MAX_PLY_NAME_LENGTH + 1)
        ),
        Err(DefinitionError::NameTooLong {
            max_characters: MAX_PLY_NAME_LENGTH
        })
    );
    let kind = DefinitionKind::Frame;
    let frame = all_names(&p, kind)[0].clone();
    let refused = Err(DefinitionError::NotManaged { kind });
    assert_eq!(rename(&mut p, kind, &frame, "x"), refused);
    assert_eq!(remove(&mut p, kind, &frame), refused);
    assert_eq!(copy(&mut p, kind, &frame), None);
    assert!(p == before);
}

/// The names do not enter the numbers: the whole result document is the same
/// but for the names.
#[test]
fn results_do_not_depend_on_the_names() {
    let original = example("legacy/LEGACY_PROJECT.json");
    let mut renamed = original.clone();
    let mut pairs = Vec::new();
    for (kind, new) in [
        (DefinitionKind::Stack, "zz_renamed_stack"),
        (DefinitionKind::Ply, "zz_renamed_ply"),
        (DefinitionKind::Airfoil, "zz_renamed_airfoil"),
    ] {
        let used = |name: &String| !used_by(&original, kind, name).is_empty();
        let old = all_names(&original, kind).into_iter().find(used).unwrap();
        rename(&mut renamed, kind, &old, new).unwrap();
        pairs.push((old, new));
    }
    let run = |p: &Project| {
        let built = project::build(p, "test.json").unwrap();
        let options = RunOptions {
            params: project::params(&built.project),
            ..Default::default()
        };
        let runs = summary::run_decks(&built, &options);
        summary::to_json(&summary::summarize(&built, &runs, "test.json"))
    };
    let mut result = run(&renamed);
    assert!(result.contains(pairs[0].1));
    for (old, new) in &pairs {
        result = result.replace(new, old);
    }
    let expected = run(&original);
    for (line, (a, b)) in result.lines().zip(expected.lines()).enumerate() {
        assert_eq!(a, b, "line {}", line + 1);
    }
    assert_eq!(result.len(), expected.len());
}

// ---------------------------------------------------------------------
// copy, new, delete
// ---------------------------------------------------------------------

#[test]
fn copies_have_a_free_name_and_change_no_deck() {
    let mut p = legacy_with_every_definition();
    let decks = |p: &Project| {
        let built = project::build(p, "test.json").unwrap();
        let documents = built.decks.into_iter().map(|d| d.document);
        documents.collect::<Vec<_>>()
    };
    let before = decks(&p);
    for kind in DefinitionKind::MANAGED.iter().copied() {
        let name = all_names(&p, kind)[0].clone();
        assert_eq!(free_name(&p, kind, &name), format!("{name}_2"));
        assert_eq!(copy(&mut p, kind, &name), Some(format!("{name}_2")));
        assert_eq!(copy(&mut p, kind, &name), Some(format!("{name}_3")));
        assert_eq!(names(&p, kind).last(), Some(&format!("{name}_3").as_str()));
        assert!(used_by(&p, kind, &format!("{name}_2")).is_empty());
        assert_eq!(copy(&mut p, kind, NEW_NAME), None);
    }
    let stacks = &p.laminates.as_ref().unwrap().stacks;
    let original = &stacks[0];
    let copied = stacks.last().unwrap();
    assert_eq!(copied.layers, original.layers);
    assert_eq!(copied.label, original.label);
    assert!(decks(&p) == before);

    // a name of full length is shortened for the number
    let kind = DefinitionKind::Ply;
    let ply = all_names(&p, kind)[0].clone();
    let long = "x".repeat(MAX_PLY_NAME_LENGTH);
    rename(&mut p, kind, &ply, &long).unwrap();
    let short = format!("{}_2", "x".repeat(MAX_PLY_NAME_LENGTH - 2));
    assert_eq!(copy(&mut p, kind, &long), Some(short));
    assert!(errors(&p).is_empty());
}

#[test]
fn new_definitions() {
    for file in EXAMPLES {
        let mut p = example(file);
        let materials = generated_materials(&p).len();
        let first = new_stack(&mut p).unwrap();
        let second = new_stack(&mut p).unwrap();
        assert_ne!(first, second);
        assert_eq!(generated_materials(&p).len(), materials, "{file}");
        assert!(errors(&p).is_empty(), "{file}");
        let airfoil = p.airfoils[0].clone();
        let name = add_airfoil(&mut p, airfoil);
        assert_eq!(p.airfoils.last().unwrap().name, name);
        assert_eq!(name, format!("{}_2", p.airfoils[0].name));
        assert!(errors(&p).is_empty(), "{file}");
    }
    let mut p = example("legacy/LEGACY_PROJECT.json");
    // without a layer to copy: the first ply material
    let laminates = p.laminates.as_mut().unwrap();
    laminates.stacks.clear();
    let ply = laminates.ply_materials[0].name.clone();
    new_stack(&mut p).unwrap();
    let laminates = p.laminates.as_mut().unwrap();
    let layer = &laminates.stacks[0].layers[0];
    assert_eq!((layer.ply.as_ref(), layer.count), (Some(&ply), Some(1)));
    // without a ply material: none
    laminates.ply_materials.clear();
    assert_eq!(new_stack(&mut p), None);
    p.laminates = None;
    assert_eq!(new_stack(&mut p), None);
}

/// Every kind of place keeps a definition from being deleted.
#[test]
fn used_definitions_cannot_be_deleted() {
    let mut places = BTreeSet::new();
    for base in [
        project_with_every_reference(),
        project_with_entered_segments(),
    ] {
        // a definition of its own for every reference
        for (i, reference) in references(&base).into_iter().enumerate() {
            let kind = reference.kind;
            if !DefinitionKind::MANAGED.contains(&kind) {
                continue;
            }
            let context = &reference.path;
            let variant = format!("{:?}", reference.place);
            let variant = variant.split(' ').next().unwrap().to_string();
            // each kind of place once is enough
            if !places.insert(variant) && i % 20 != 0 {
                continue;
            }
            let mut p = base.clone();
            let own = copy(&mut p, kind, &reference.name)
                .unwrap_or_else(|| add_missing(&mut p, kind, &reference.name));
            point_to(&mut p, &reference.path, &own);
            let uses = used_by(&p, kind, &own);
            assert_eq!(uses.len(), 1, "{context}");
            assert_eq!((&uses[0].path, &uses[0].place), (context, &reference.place));
            let before = p.clone();
            let refused = remove(&mut p, kind, &own);
            assert_eq!(refused, Err(DefinitionError::InUse { uses }), "{context}");
            assert!(p == before);
            point_to(&mut p, context, &reference.name);
            remove(&mut p, kind, &own).unwrap();
            assert!(!names(&p, kind).contains(&own.as_str()));
        }
    }
    let expected = [
        "Zone",
        "RangeZone",
        "CarryThroughFloor",
        "WindowPosts",
        "BulkheadStack",
        "CapFlange",
        "AirfoilStation",
        "ControlSurfaceSection",
        "FowlerBase",
        "StackLayer",
        // station of the fuselage outline, named cap profile and its use
        "Row",
    ];
    assert_eq!(places, expected.map(String::from).into());
}

/// The base airfoil of a Fowler airfoil may be missing in the test project.
fn add_missing(p: &mut Project, kind: DefinitionKind, wanted: &str) -> String {
    assert_eq!(kind, DefinitionKind::Airfoil, "{wanted}");
    let airfoil = p.airfoils[0].clone();
    add_airfoil(p, airfoil)
}

/// Writes a name to a path of the project file.
fn point_to(p: &mut Project, path: &str, name: &str) {
    let mut file: Value = serde_json::from_str(&project::to_json(p)).unwrap();
    let pointer = path.replace(['.', '['], "/").replace(']', "");
    *file.pointer_mut(&format!("/{pointer}")).unwrap() = name.into();
    *p = serde_json::from_value(file).unwrap();
}

/// The reasons of defects D1 and D2: uses that are no zones and no stations.
#[test]
fn uses_beside_zones_and_stations() {
    let p = example("vtail4/VTAIL4_PROJECT.json");
    let posts = p.components.fuselage.as_ref().unwrap();
    let stack = posts.window_posts.as_ref().unwrap().stack.clone();
    let uses = used_by(&p, DefinitionKind::Stack, &stack);
    assert!(uses.iter().any(|r| r.place == Place::WindowPosts));

    let p = example("legacy/LEGACY_PROJECT_FOWLER.json");
    let flap = p.airfoils.iter().find_map(|a| a.fowler_flap.as_ref());
    let uses = used_by(&p, DefinitionKind::Airfoil, &flap.unwrap().airfoil);
    let base =
        |r: &&project::definition_edit::Reference| matches!(r.place, Place::FowlerBase { .. });
    assert!(uses.iter().any(|r| base(&r)));
}

// ---------------------------------------------------------------------
// assignments
// ---------------------------------------------------------------------

/// The places that are assigned here, all present in
/// [`project_with_every_reference`].
fn assigned_places(p: &Project) -> Vec<Place> {
    let mut places: Vec<Place> = references(p).into_iter().map(|r| r.place).collect();
    places.retain(|place| {
        matches!(
            place,
            Place::CarryThroughFloor
                | Place::WindowPosts
                | Place::BulkheadStack { .. }
                | Place::BulkheadFrame { .. }
                | Place::CapFlange { .. }
                | Place::ControlSurfaceSection { .. }
        )
    });
    places
}

/// Every place takes another definition and gives the file back afterwards,
/// the optional ones also without a name.
#[test]
fn assignments_there_and_back() {
    let original = project_with_every_reference();
    let places = assigned_places(&original);
    let kinds: BTreeSet<String> = places
        .iter()
        .map(|p| format!("{p:?}").split(' ').next().unwrap().to_string())
        .collect();
    assert_eq!(kinds.len(), 6);
    let changed_path = |p: &Project, place: &Place| {
        let all = references(p).into_iter();
        let mut found = all.filter(|r| r.place == *place).map(|r| r.path);
        found.next().unwrap()
    };
    for place in places {
        let context = format!("{place:?}");
        let first = current(&original, &place).unwrap();
        let list = choices(&original, &place);
        let other = list.iter().find(|c| **c != first).expect("a second one");
        let mut p = original.clone();
        assert!(assign(&mut p, &place, Some(other)), "{context}");
        assert_eq!(current(&p, &place).as_ref(), Some(other), "{context}");
        // nothing else changed
        let path = changed_path(&original, &place);
        let (mut written, mut expected) = (p.clone(), original.clone());
        point_to(&mut written, &path, other);
        point_to(&mut expected, &path, other);
        assert!(written == expected, "{context}");
        let before = p.clone();
        assert!(!assign(&mut p, &place, Some("unknown")), "{context}");
        assert_eq!(p, before, "{context}");
        let optional = is_optional(&place);
        assert_eq!(assign(&mut p, &place, None), optional, "{context}");
        assert_eq!(current(&p, &place).is_none(), optional, "{context}");
        assert!(assign(&mut p, &place, Some(&first)), "{context}");
        assert_eq!(p, original, "{context}");
    }
}

/// An optional reference that is absent leaves no trace once it is taken away
/// again.
#[test]
fn absent_assignments_come_back_absent() {
    let p = example("starship/STARSHIP_PROJECT.json");
    let legacy = example("legacy/LEGACY_PROJECT.json");
    let cutouts = &legacy.components.fuselage.as_ref().unwrap().cutouts;
    let cutout = cutouts.iter().position(|c| {
        let sill = c.sill_longeron.as_ref();
        sill.is_some_and(|s| s.profile.is_some())
    });
    let cutout = cutout.unwrap();
    for (mut original, place) in [
        (legacy.clone(), Place::CarryThroughFloor),
        (p.clone(), Place::CarryThroughFloor),
        (legacy.clone(), Place::WindowPosts),
        (legacy, Place::CapFlange { cutout }),
        (p.clone(), Place::BulkheadStack { aft: false }),
        (p, Place::BulkheadStack { aft: true }),
    ] {
        assert!(assign(&mut original, &place, None), "{place:?}");
        let text = project::to_json(&original);
        let mut p = original.clone();
        let stack = choices(&p, &place)[0].clone();
        assert!(assign(&mut p, &place, Some(&stack)), "{place:?}");
        assert_eq!(current(&p, &place), Some(stack), "{place:?}");
        assert_eq!(errors(&p), errors(&original), "{place:?}");
        assert!(assign(&mut p, &place, None), "{place:?}");
        assert_eq!(project::to_json(&p), text, "{place:?}");
    }

    // the block stays while it says something else, and an empty one that
    // had no floor is not touched
    let mut p = example("legacy/LEGACY_PROJECT.json");
    let place = Place::CarryThroughFloor;
    let stack = choices(&p, &place)[0].clone();
    for block in [
        CarryThrough::default(),
        CarryThrough {
            fitting_note: Some("note".into()),
            ..Default::default()
        },
    ] {
        p.components.wing.carry_through = Some(block.clone());
        assert!(assign(&mut p, &place, None));
        assert_eq!(p.components.wing.carry_through.as_ref(), Some(&block));
    }
    assert!(assign(&mut p, &place, Some(&stack)));
    assert!(assign(&mut p, &place, None));
    assert!(p.components.wing.carry_through.is_some());
}

/// A place that does not exist or is assigned elsewhere is refused.
#[test]
fn places_that_cannot_be_assigned() {
    let original = example("varieze/VARIEZE_PROJECT.json");
    let stack = all_names(&original, DefinitionKind::Stack)[0].clone();
    let airfoil = original.airfoils[0].name.clone();
    let zone = references(&original)
        .into_iter()
        .find(|r| matches!(r.place, Place::Zone { .. }))
        .unwrap();
    let none = usize::MAX;
    let component = ParentComponent::Wing;
    for (place, name) in [
        (Place::BulkheadStack { aft: true }, &stack),
        (Place::CapFlange { cutout: none }, &stack),
        (
            Place::ControlSurfaceSection {
                component,
                index: none,
            },
            &airfoil,
        ),
        (zone.place.clone(), &stack),
    ] {
        let mut p = original.clone();
        assert!(!assign(&mut p, &place, Some(name)), "{place:?}");
        assert!(!assign(&mut p, &place, None), "{place:?}");
        assert_eq!(p, original);
    }
    assert!(choices(&original, &zone.place).is_empty());
    assert_eq!(current(&original, &zone.place), Some(zone.name));
}

/// Stacks with a thickness over the span are no choice, but the place keeps
/// one it has.
#[test]
fn no_choice_of_a_thickness_over_the_span() {
    let mut p = project_with_every_reference();
    let stacks = &mut p.laminates.as_mut().unwrap().stacks;
    let tapered = stacks[0].name.clone();
    let layer = &mut stacks[0].layers[0];
    layer.count = None;
    layer.thickness_distribution = Some(1);
    let other = stacks[1].name.clone();
    let count = stacks.len();
    let all = |s: &project::Stack| s.layers.iter().all(|l| l.thickness_distribution.is_none());
    let usable = stacks.iter().filter(|s| all(s)).count();
    assert!(usable < count);
    for place in assigned_places(&p) {
        if !is_optional(&place) {
            continue;
        }
        let list = choices(&p, &place);
        assert_eq!(list.len(), usable, "{place:?}");
        assert!(!list.contains(&tapered), "{place:?}");
        assert_eq!(current(&p, &place).as_ref(), Some(&tapered));
        let before = p.clone();
        assert!(assign(&mut p, &place, Some(&tapered)));
        assert_eq!(p, before);
        let mut changed = p.clone();
        if list.contains(&other) {
            assert!(assign(&mut changed, &place, Some(&other)));
            assert!(!assign(&mut changed, &place, Some(&tapered)));
        }
    }
}

/// A flange stack that is unknown or has a thickness over the span is
/// reported; the project loads and computes.
#[test]
fn flange_stack_that_does_not_count_is_reported() {
    let messages = |p: &Project| -> Vec<String> {
        assert_eq!(errors(p), [] as [&str; 0]);
        let built = project::build(p, "test.json").unwrap();
        let found = built.diagnostics.iter();
        let found = found.filter(|d| d.check == "flange_stack");
        found.map(|d| d.message.clone()).collect()
    };
    for file in EXAMPLES {
        assert!(messages(&example(file)).is_empty(), "{file}");
    }
    let mut p = example("legacy/LEGACY_PROJECT.json");
    fn profile(p: &mut Project) -> &mut project::CapProfile {
        let cutouts = &mut p.components.fuselage.as_mut().unwrap().cutouts;
        let mut sills = cutouts.iter_mut().filter_map(|c| c.sill_longeron.as_mut());
        sills.find_map(|s| s.profile.as_mut()).unwrap()
    }
    let stack = all_names(&p, DefinitionKind::Stack)[0].clone();
    profile(&mut p).flange_stack = Some(stack);
    assert!(messages(&p).is_empty());
    profile(&mut p).flange_stack = Some("unknown".into());
    let found = messages(&p);
    assert_eq!(found.len(), 1);
    assert!(found[0].contains("„unknown“ gibt es nicht; das Profil zählt"));
    // a flat cap has nothing outside the wall that could be missing
    profile(&mut p).shape = ProfileShape::Rectangle;
    assert!(messages(&p)[0].ends_with("gibt es nicht"));
}

// ---------------------------------------------------------------------
// masses, points, speeds, load factors, load cases
// ---------------------------------------------------------------------

const EXPLICIT: &str = "legacy/LEGACY_PROJECT_EXPLICIT.json";

/// Adds speeds and a load factor whose names are not fixed, used by the first
/// wing load case if there is one, so that there is something to rename.
fn with_free_names(mut p: Project) -> Project {
    p.speeds_kmh.insert("cruise".into(), 280.0);
    p.mass_cases[0].speeds_kmh.insert("cruise".into(), 270.0);
    p.mass_cases[1].speeds_kmh.insert("approach".into(), 150.0);
    p.load_factors.insert("gust".into(), 3.0);
    if let Some(case) = p.load_cases.wing.first_mut() {
        case.mass_case = p.mass_cases[0].name.clone();
        case.speed = ValueRef::Name("cruise".into());
        case.load_factor = ValueRef::Name("gust".into());
        p.stiffness_targets = vec![serde_json::from_value(json!({
            "name": "tip", "component": "wing", "kind": "tip_deflection",
            "load_case": case.title, "max_deflection_m": 1.0, "reason": "test"
        }))
        .unwrap()];
    }
    p
}

/// Every row of the tables, forth and back: the uses follow, no name is left
/// over, the file is the same afterwards.
#[test]
fn renaming_the_rows_of_the_tables_and_back() {
    for file in EXAMPLES.into_iter().chain([EXPLICIT]) {
        let original = resolved(&with_free_names(example(file)));
        assert_eq!(texts(problems(&original)), [""; 0], "{file}");
        let messages = errors(&original);
        for kind in DefinitionKind::TABLE_ROWS.iter().copied() {
            for old in all_names(&original, kind) {
                let context = format!("{file} {kind:?} {old}");
                let mut p = original.clone();
                let uses = used_by(&p, kind, &old).len();
                let result = rename(&mut p, kind, &old, "renamed");
                if fixed_names(&p, kind).contains(&old.as_str()) {
                    assert_eq!(result, Err(DefinitionError::FixedName { name: old }));
                    assert!(p == original, "{context}");
                    continue;
                }
                assert_eq!(result, Ok(()), "{context}");
                assert!(!names(&p, kind).contains(&old.as_str()), "{context}");
                assert!(used_by(&p, kind, &old).is_empty(), "{context}");
                assert_eq!(used_by(&p, kind, "renamed").len(), uses, "{context}");
                assert_eq!(texts(problems(&p)), [""; 0], "{context}");
                assert_eq!(errors(&p), messages, "{context}");
                rename(&mut p, kind, "renamed", &old).unwrap();
                assert_eq!(project::to_json(&p), project::to_json(&original));
                assert!(p == original, "{context}");
            }
        }
    }
}

fn texts(errors: Vec<InputError>) -> Vec<String> {
    errors.iter().map(ToString::to_string).collect()
}

/// The decks are the same but for the names: load cases by hand and the load
/// generator with a mass breakdown.
#[test]
fn decks_do_not_depend_on_the_names_of_the_tables() {
    let decks = |p: &Project| {
        let built = project::build(p, "test.json").unwrap();
        let documents = built.decks.iter().map(|d| format!("{:?}", d.document));
        documents.collect::<Vec<_>>()
    };
    for file in [EXPLICIT, "legacy/LEGACY_PROJECT.json"] {
        let original = with_free_names(example(file));
        let expected = decks(&original);
        let mut p = original.clone();
        // names that stand in the decks as text; given back at the end
        let mut shown = Vec::new();
        for kind in DefinitionKind::TABLE_ROWS.iter().copied() {
            for (i, old) in all_names(&original, kind).into_iter().enumerate() {
                if fixed_names(&p, kind).contains(&old.as_str()) {
                    continue;
                }
                // a longer mass case makes the generated titles too long
                let new = match kind {
                    DefinitionKind::MassCase => ["X", "Y"][i].to_string(),
                    _ => format!("zz{i}"),
                };
                rename(&mut p, kind, &old, &new).unwrap();
                if matches!(
                    kind,
                    DefinitionKind::MassCase | DefinitionKind::LoadCaseTitle
                ) {
                    shown.push((kind, old, new));
                }
            }
        }
        assert_eq!(texts(problems(&p)), [""; 0]);
        project::build(&p, "test.json").unwrap();
        for (kind, old, new) in &shown {
            rename(&mut p, *kind, new, old).unwrap();
        }
        let found = decks(&p);
        assert_eq!(found.len(), expected.len());
        for (a, b) in found.iter().zip(&expected) {
            let differs = a.bytes().zip(b.bytes()).position(|(a, b)| a != b);
            let near = |text: &str, at: usize| -> String {
                text.chars().skip(at.saturating_sub(80)).take(160).collect()
            };
            if let Some(at) = differs {
                panic!("{file}:\n{}\n{}", near(a, at), near(b, at));
            }
            assert_eq!(a.len(), b.len(), "{file}");
        }
    }
}

#[test]
fn table_names_that_are_refused() {
    let original = with_free_names(example("legacy/LEGACY_PROJECT.json"));
    let mut p = original.clone();
    let taken = |name: &str| Err(DefinitionError::NameTaken { name: name.into() });
    let fixed = |name: &str| Err(DefinitionError::FixedName { name: name.into() });
    use DefinitionKind::*;
    assert_eq!(rename(&mut p, MassCase, "A", "B"), taken("B"));
    assert_eq!(
        rename(&mut p, MassCase, "A", " "),
        Err(DefinitionError::MissingName)
    );
    assert_eq!(rename(&mut p, Speed, "cruise", "VA"), taken("VA"));
    assert_eq!(rename(&mut p, Speed, "cruise", "VB"), fixed("VB"));
    assert_eq!(rename(&mut p, Speed, "VC", "VC "), Ok(()));
    // a derived point hides an entered one
    let derived = "wing_neutral_point";
    assert_eq!(rename(&mut p, Point, "engine_cg", derived), fixed(derived));
    assert_eq!(free_name(&p, Point, derived), format!("{derived}_2"));
    for kind in [AlphaDistribution, FuselageSegment] {
        let resolved = resolved(&p);
        let name = all_names(&resolved, kind)[0].clone();
        let refused = Err(DefinitionError::NotManaged { kind });
        assert_eq!(rename(&mut resolved.clone(), kind, &name, "x"), refused);
        assert_eq!(remove(&mut resolved.clone(), kind, &name), refused);
        assert_eq!(copy(&mut resolved.clone(), kind, &name), None);
    }
    assert!(p == original);

    // a loading without an item keeps its value
    p.mass_cases[0].loading_kg.insert("lost".into(), 5.0);
    let before = p.clone();
    let item = "occupants";
    assert!(p.mass_cases[0].loading_kg.contains_key(item));
    assert_eq!(rename(&mut p, MassItem, item, "lost"), taken("lost"));
    assert!(p == before);
}

#[test]
fn rows_of_the_tables_are_copied_and_deleted() {
    use DefinitionKind::*;
    for file in EXAMPLES.into_iter().chain([EXPLICIT]) {
        let original = with_free_names(example(file));
        for kind in [MassCase, MassItem, Point, Speed, LoadFactor] {
            for name in all_names(&original, kind) {
                let context = format!("{file} {kind:?} {name}");
                let mut p = original.clone();
                let new = copy(&mut p, kind, &name).unwrap();
                assert_eq!(new, format!("{name}_2"), "{context}");
                assert!(used_by(&p, kind, &new)
                    .iter()
                    .all(|r| r.path.starts_with("mass_cases[")));
                assert_eq!(names(&p, kind).len(), names(&original, kind).len() + 1);
                for case in &mut p.mass_cases {
                    // the overrides of a copied speed
                    if p.speeds_kmh.contains_key(&new) {
                        case.speeds_kmh.remove(&new);
                    }
                }
                remove(&mut p, kind, &new).unwrap();
                assert!(kind == Speed || p == original, "{context}");
                assert!(!names(&p, kind).contains(&new.as_str()), "{context}");
                // the original: only if nothing uses it
                let mut p = original.clone();
                let uses = used_by(&p, kind, &name);
                let result = remove(&mut p, kind, &name);
                if uses.is_empty() {
                    assert_eq!(result, Ok(()), "{context}");
                    assert!(!names(&p, kind).contains(&name.as_str()), "{context}");
                } else {
                    assert_eq!(result, Err(DefinitionError::InUse { uses }), "{context}");
                    assert!(p == original, "{context}");
                }
            }
        }
    }
    // concentrated masses are the items without a mass breakdown
    let mut p = example(EXPLICIT);
    p.load_cases.regulation = example("legacy/LEGACY_PROJECT.json").load_cases.regulation;
    let regulation = p.load_cases.regulation.as_mut().unwrap();
    let engine = regulation.engine.as_ref().unwrap().mass.clone();
    regulation.concentrated_masses = vec![ConcentratedMass {
        name: engine.clone(),
        mass_kg: 200.0,
        at: ValueRef::Value(0.5),
    }];
    assert_eq!(names(&p, MassItem), [engine.as_str()]);
    let second = copy(&mut p, MassItem, &engine).unwrap();
    rename(&mut p, MassItem, &engine, "motor").unwrap();
    assert_eq!(names(&p, MassItem), ["motor", second.as_str()]);
    let regulation = p.load_cases.regulation.as_ref().unwrap();
    assert_eq!(regulation.engine.as_ref().unwrap().mass, "motor");
    remove(&mut p, MassItem, &second).unwrap();
    assert_eq!(names(&p, MassItem), ["motor"]);

    // titles do not tell the cases apart
    let mut p = example(EXPLICIT);
    let title = all_names(&p, LoadCaseTitle)[0].clone();
    assert_eq!(copy(&mut p, LoadCaseTitle, &title), None);
    let refused = Err(DefinitionError::NotManaged {
        kind: LoadCaseTitle,
    });
    assert_eq!(remove(&mut p, LoadCaseTitle, &title), refused);
}

/// A speed of the aircraft that a mass case changes is used there; one that
/// only mass cases have is defined there.
#[test]
fn speeds_of_the_mass_cases() {
    let kind = DefinitionKind::Speed;
    let mut p = with_free_names(example(EXPLICIT));
    assert_eq!(
        names(&p, kind),
        ["VC", "VD", "VF", "cruise", "VA", "approach"]
    );
    let paths = |p: &Project, name: &str| -> Vec<String> {
        let uses = used_by(p, kind, name);
        uses.into_iter().map(|r| r.path).collect()
    };
    let expected = [
        "load_cases.wing[0].speed",
        "mass_cases[0].speeds_kmh.cruise",
    ];
    assert_eq!(paths(&p, "cruise"), expected);
    assert!(paths(&p, "approach").is_empty());
    rename(&mut p, kind, "cruise", "fast").unwrap();
    assert_eq!(p.speeds_kmh["fast"], 280.0);
    assert_eq!(p.mass_cases[0].speeds_kmh["fast"], 270.0);
    remove(&mut p, kind, "approach").unwrap();
    assert!(!p.mass_cases[1].speeds_kmh.contains_key("approach"));
}

/// An environment names an entered case by its title; paragraphs stay.
#[test]
fn paragraphs_are_no_load_case_titles() {
    let kind = DefinitionKind::LoadCaseTitle;
    let mut p = example(EXPLICIT);
    let title = p.load_cases.wing[0].title.clone();
    p.environments = example("legacy/LEGACY_PROJECT.json").environments;
    p.environments[0].load_cases = Some(vec!["23.473".into(), title.clone()]);
    let uses = used_by(&p, kind, &title);
    assert_eq!(uses.len(), 1);
    assert_eq!(uses[0].path, "environments[0].load_cases[1]");
    rename(&mut p, kind, &title, "first").unwrap();
    assert_eq!(p.load_cases.wing[0].title, "first");
    let entries = p.environments[0].load_cases.clone().unwrap();
    assert_eq!(entries, ["23.473", "first"]);
    assert_eq!(texts(problems(&p)), [""; 0]);
}

/// The choices of a reference to a point are the points of the computation.
#[test]
fn options_are_the_known_names() {
    for file in EXAMPLES.into_iter().chain([EXPLICIT]) {
        let p = resolved(&example(file));
        let built = project::build(&p, "test.json").unwrap();
        let points = options(&p, DefinitionKind::Point);
        let mut found: Vec<(&str, bool)> =
            points.iter().map(|o| (o.name.as_str(), o.fixed)).collect();
        found.sort_unstable();
        let known = built.derived.points.iter();
        let known: Vec<_> = known.map(|(n, p)| (n.as_str(), p.derived)).collect();
        assert_eq!(found, known, "{file}");
    }
    let p = with_free_names(example(EXPLICIT));
    let speeds = options(&p, DefinitionKind::Speed);
    let free: Vec<_> = speeds.iter().filter(|o| !o.fixed).collect();
    assert_eq!(free.len(), 2);
}

/// Unknown names are listed with their field but do not keep a file from
/// loading.
#[test]
fn unknown_names_are_listed() {
    let mut p = example(EXPLICIT);
    let messages = errors(&p);
    p.load_cases.wing[1].mass_case = "C".into();
    p.load_cases.wing[2].speed = ValueRef::Name("VX".into());
    p.load_cases.fuselage[0].vertical_force_at = ValueRef::Name("nowhere".into());
    // a speed of another mass case
    p.mass_cases[0].speeds_kmh.insert("slow".into(), 150.0);
    p.load_cases.horizontal_tail[0].mass_case = p.mass_cases[1].name.clone();
    p.load_cases.horizontal_tail[0].speed = ValueRef::Name("slow".into());
    let list = problems(&p);
    let paths: Vec<&str> = list.iter().map(|e| e.path.as_str()).collect();
    assert_eq!(
        paths,
        [
            "load_cases.wing[1].mass_case",
            "load_cases.fuselage[0].vertical_force_at",
            "load_cases.wing[2].speed",
            "load_cases.horizontal_tail[0].speed",
        ]
    );
    assert_eq!(list[0].message, "unknown mass case \"C\"; known: A, B");
    assert_eq!(errors(&p), messages);

    // the load generator reads the VA of every mass case; the computation
    // reports it at the same place
    let mut p = example("legacy/LEGACY_PROJECT.json");
    p.mass_cases[1].speeds_kmh.clear();
    let list = problems(&p);
    assert_eq!(list.len(), 1);
    assert_eq!(list[0].path, "mass_cases[1].speeds_kmh");
    let text = "unknown speed \"VA\" for mass case \"B\"";
    assert!(list[0].message.starts_with(text), "{}", list[0].message);
    assert_eq!(errors(&p), [""; 0]);
    let refused = project::build(&p, "test").err().map(|e| e.to_string());
    let refused = refused.expect("no loads without VA");
    assert!(
        refused.contains(&format!("mass_cases[1].speeds_kmh: {text}")),
        "{refused}"
    );

    // fuselage segments that are not derived yet, titles of generated cases
    let mut p = example("legacy/LEGACY_PROJECT.json");
    p.load_cases.fuselage = example(EXPLICIT).load_cases.fuselage;
    p.stiffness_targets[0].load_case = Some("A Reiseflug VC n=1".into());
    assert_eq!(texts(problems(&p)), [""; 0]);
}

/// The longest title that a case can have in its deck.
#[test]
fn length_of_a_load_case_title() {
    let kind = DefinitionKind::LoadCaseTitle;
    let original = example(EXPLICIT);
    let cases = &original.load_cases;
    for (title, max_characters) in [
        (&cases.wing[0].title, 26),
        (&cases.horizontal_tail[0].title, 26),
        (&cases.fuselage[0].title, 35),
    ] {
        let mut p = original.clone();
        let refused = Err(DefinitionError::NameTooLong { max_characters });
        let long = "x".repeat(max_characters + 1);
        assert_eq!(rename(&mut p, kind, title, &long), refused);
        rename(&mut p, kind, title, &long[1..]).unwrap();
        project::build(&p, "test.json").unwrap();
    }
}
