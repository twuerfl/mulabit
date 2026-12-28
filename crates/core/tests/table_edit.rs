//! Rows and fields of the input tables (`project::table_edit`).

use mulabit_core::input::json::InputError;
use mulabit_core::project::definition_edit::{references, rename, DefinitionKind};
use mulabit_core::project::table_edit::{
    add, add_entry, can_remove, cg_limits_form, choices, copy, entry_names, fields, fields_of,
    form_of, generator_use, hints, info, move_row, path, remove, row_named, rows, set,
    set_cg_limits_form, set_form, set_load_source, uses, value, CgLimitsForm, Field, FieldType,
    GeneratorUse, Table,
};
use mulabit_core::project::{
    self, AirplaneCategory, CgLimits, CgPosition, ConcentratedMass, LoadSource, MassAttachment,
    MassCategory, Project, RegulationLoadInput, ValueRef,
};
use serde_json::{json, Value};
use std::collections::BTreeSet;
use std::path::PathBuf;

const LEGACY: &str = "legacy/LEGACY_PROJECT.json";
const EXPLICIT: &str = "legacy/LEGACY_PROJECT_EXPLICIT.json";
const EXAMPLES: [&str; 7] = [
    LEGACY,
    EXPLICIT,
    "legacy/LEGACY_PROJECT_FOWLER.json",
    "varieze/VARIEZE_PROJECT.json",
    "vtail4/VTAIL4_PROJECT.json",
    "starship/STARSHIP_PROJECT.json",
    "starship/STARSHIP_OPTIMIZED_PROJECT.json",
];

/// Rounding of a converted coordinate [m].
const ROUNDED_M: f64 = 1e-4;

/// Fields of a row type that are tables of their own.
const LEFT_OUT: [(Table, &str); 10] = [
    (Table::MassSummary, "items"),
    (Table::MassSummary, "finish"),
    (Table::LoadSource, "wing"),
    (Table::LoadSource, "horizontal_tail"),
    (Table::LoadSource, "fuselage"),
    (Table::LoadSource, "regulation"),
    (Table::Regulation, "engine"),
    (Table::Regulation, "nose_gear"),
    (Table::Regulation, "concentrated_masses"),
    (Table::Engine, "propeller"),
];
const LOAD_CASES: [Table; 3] = [Table::WingCases, Table::TailCases, Table::FuselageCases];

fn example(file: &str) -> Project {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(file);
    project::from_json(&std::fs::read_to_string(path).unwrap()).unwrap()
}

/// The explicit example with a filled input of the load generator, without a
/// mass breakdown: the only one with concentrated masses.
fn with_concentrated_masses() -> Project {
    let mut p = example(EXPLICIT);
    add(&mut p, Table::Regulation).unwrap();
    for (name, mass_kg, at) in [
        ("engine_group", 227.0, json!("engine_cg")),
        ("firewall", 6.0, json!(1.7)),
    ] {
        let row = add(&mut p, Table::ConcentratedMasses).unwrap();
        let old = rows(&p, Table::ConcentratedMasses)[row]["name"].clone();
        rename(
            &mut p,
            DefinitionKind::MassItem,
            old.as_str().unwrap(),
            name,
        )
        .unwrap();
        let table = Table::ConcentratedMasses;
        assert!(set(&mut p, table, row, "mass_kg", json!(mass_kg)));
        assert!(set(&mut p, table, row, "at", at));
    }
    p
}

/// The examples and [`with_concentrated_masses`].
fn projects() -> Vec<(&'static str, Project)> {
    let mut list: Vec<_> = EXAMPLES.map(|file| (file, example(file))).into();
    list.push(("concentrated masses", with_concentrated_masses()));
    list
}

fn regulation(project: &Project) -> &RegulationLoadInput {
    project.load_cases.regulation.as_ref().unwrap()
}

fn errors(project: &Project) -> Vec<String> {
    let errors = project::validate(project).into_iter();
    errors.map(|e: InputError| e.to_string()).collect()
}

fn loads(project: &Project) -> String {
    let built = project::build(project, "test.json").unwrap();
    format!("{:?}", built.loads)
}

/// The fields of a table with those of its forms.
fn all_fields(table: Table) -> Vec<&'static Field> {
    let forms = |f: &'static Field| f.forms.iter().flat_map(|form| form.fields);
    let list = fields(table).iter();
    list.flat_map(|f| std::iter::once(f).chain(forms(f)))
        .collect()
}

fn field(table: Table, key: &str) -> &'static Field {
    fields(table).iter().find(|f| f.key == key).unwrap()
}

/// Key of the form of a quantity.
fn form(project: &Project, table: Table, row: usize, key: &str) -> Option<&'static str> {
    form_of(&rows(project, table)[row], field(table, key)).map(|f| f.key)
}

fn number(project: &Project, table: Table, row: usize, key: &str) -> f64 {
    value(&rows(project, table)[row], key)
        .and_then(Value::as_f64)
        .unwrap()
}

/// Collects the dotted keys of the fields below a schema.
fn leaves(schema: &Value, types: &Value, prefix: &str, list: &mut BTreeSet<String>) -> bool {
    let mut inner = false;
    if let Some(reference) = schema.get("$ref").and_then(Value::as_str) {
        let name = reference.rsplit('/').next().unwrap();
        inner |= leaves(&types[name], types, prefix, list);
    }
    for key in ["anyOf", "oneOf"] {
        for part in schema
            .get(key)
            .and_then(Value::as_array)
            .into_iter()
            .flatten()
        {
            inner |= leaves(part, types, prefix, list);
        }
    }
    let properties = schema.get("properties").and_then(Value::as_object);
    for (name, below) in properties.into_iter().flatten() {
        inner = true;
        let key = format!("{prefix}{name}");
        if !leaves(below, types, &format!("{key}."), list) {
            list.insert(key);
        }
    }
    inner
}

/// A new field of the model fails this test until it has a label in
/// `table_edit` (or is a table of its own).
#[test]
fn every_field_of_the_schema_is_there() {
    let schema = project::schema_value();
    for table in Table::ALL {
        let shown: BTreeSet<String> = all_fields(table)
            .iter()
            .filter(|f| f.forms.is_empty())
            .map(|f| f.key.to_string())
            .collect();
        let Some(row_type) = table.row_type() else {
            assert_eq!(shown, BTreeSet::from(["name".into(), "value".into()]));
            continue;
        };
        let mut found = BTreeSet::new();
        leaves(&schema["$defs"][row_type], &schema["$defs"], "", &mut found);
        found.retain(|key| {
            let first = key.split('.').next().unwrap();
            !LEFT_OUT.contains(&(table, first))
        });
        assert_eq!(shown, found, "{table:?}");
    }
}

#[test]
fn every_field_has_a_type_and_labels() {
    let p = example("vtail4/VTAIL4_PROJECT.json");
    for table in Table::ALL {
        assert!(!table.label().is_empty());
        for f in all_fields(table) {
            let context = format!("{table:?} {}", f.key);
            assert!(!f.label.is_empty(), "{context}");
            assert!(f.forms.iter().all(|form| !form.label.is_empty()));
            let info = info(table, f.key).unwrap_or_else(|| panic!("{context}: no type"));
            let is_choice = matches!(
                info.field_type,
                FieldType::Choice(_) | FieldType::ChoiceList(_)
            );
            let choices = choices(&p, table, f.key);
            assert!(!is_choice || !choices.is_empty(), "{context}");
            assert!(choices.iter().all(|c| !c.label.is_empty()), "{context}");
        }
    }
    let i = |table, key| info(table, key).unwrap();
    assert_eq!(i(Table::MassCases, "mass_kg").field_type, FieldType::Number);
    assert!(!i(Table::MassCases, "mass_kg").optional);
    let fuel = i(Table::MassCases, "fuel_kg");
    assert!(fuel.optional && fuel.default == Some(json!(0.0)));
    assert!(fuel.description.starts_with("Fuel in the wing tank"));
    assert_eq!(i(Table::MassItems, "mirrored").field_type, FieldType::Bool);
    assert!(!i(Table::MassItems, "position.x_m").optional);
    assert!(i(Table::MassItems, "position.z_m").optional);
    assert_eq!(i(Table::MassItems, "note").field_type, FieldType::Text);
    assert_eq!(
        i(Table::MassItems, "category").field_type,
        FieldType::Choice(["empty", "payload", "fuel"].map(String::from).into())
    );
    assert!(info(Table::MassItems, "nothing").is_none());
}

/// The reference fields are those of the walk of `definition_edit`.
#[test]
fn references_have_the_kind_of_the_walk() {
    let mut seen = BTreeSet::new();
    for (_, mut p) in projects() {
        // a value of a mass case is a reference to the speed of the aircraft
        let (speed, value) = p.speeds_kmh.first_key_value().unwrap();
        let entry = (speed.clone(), *value);
        p.mass_cases[0].speeds_kmh.extend([entry]);
        for reference in references(&p) {
            for table in Table::ALL.into_iter().filter(|t| !t.is_map()) {
                for row in 0..rows(&p, table).len() {
                    let row_path = path(&p, table, row, "") + ".";
                    let Some(key) = reference.path.strip_prefix(&row_path) else {
                        continue;
                    };
                    let own = |f: &&&Field| {
                        let rest = key.strip_prefix(f.key);
                        rest.is_some_and(|r| r.is_empty() || r.starts_with(['.', '[']))
                    };
                    let all = all_fields(table);
                    let plain = |f: &&&Field| f.forms.is_empty() && own(f);
                    let Some(f) = all.iter().find(plain) else {
                        // it belongs to a table below this one
                        let first = key.split(['.', '[']).next().unwrap();
                        let below = LEFT_OUT.contains(&(table, first));
                        assert!(below, "{}", reference.path);
                        continue;
                    };
                    let kind = match info(table, f.key).unwrap().field_type {
                        FieldType::Reference(kind)
                        | FieldType::ReferenceOrNumber(kind)
                        | FieldType::ReferenceList(kind)
                        | FieldType::NumberMap(kind) => kind,
                        _ => panic!("{} is a reference", reference.path),
                    };
                    assert_eq!(kind, reference.kind, "{}", reference.path);
                    seen.insert((table, f.key));
                }
            }
        }
    }
    let mut listed = BTreeSet::new();
    for table in Table::ALL {
        for f in all_fields(table) {
            if matches!(
                info(table, f.key).unwrap().field_type,
                FieldType::Reference(_)
                    | FieldType::ReferenceOrNumber(_)
                    | FieldType::ReferenceList(_)
                    | FieldType::NumberMap(_)
            ) {
                listed.insert((table, f.key));
            }
        }
    }
    assert_eq!(seen, listed);
}

/// Writing back what is there changes nothing in the file, not even a blank
/// remark (the Starship has some).
#[test]
fn present_values_written_back() {
    let mut written = BTreeSet::new();
    for (file, original) in projects() {
        let text = project::to_json(&original);
        let mut p = original.clone();
        for table in Table::ALL {
            for (i, row) in rows(&original, table).iter().enumerate() {
                for f in fields_of(table, row) {
                    let Some(present) = value(row, f.key) else {
                        continue;
                    };
                    let context = format!("{file} {table:?} {i} {}", f.key);
                    let done = match info(table, f.key).unwrap().field_type {
                        FieldType::Name(_) | FieldType::Forms => {
                            assert!(!set(&mut p, table, i, f.key, present.clone()));
                            continue;
                        }
                        FieldType::NumberMap(_) => {
                            let entries = present.as_object().unwrap().iter();
                            entries
                                .map(|(k, v)| (format!("{}.{k}", f.key), v))
                                .all(|(key, v)| set(&mut p, table, i, &key, v.clone()))
                        }
                        _ => set(&mut p, table, i, f.key, present.clone()),
                    };
                    assert!(done, "{context}");
                    written.insert(table);
                }
            }
        }
        assert_eq!(project::to_json(&p), text, "{file}");
        assert!(p == original, "{file}");
    }
    assert_eq!(written, BTreeSet::from(Table::ALL));
}

#[test]
fn values_of_every_type() {
    let original = example(LEGACY);
    let mut p = original.clone();
    let items = &original.mass_breakdown.as_ref().unwrap().items;
    let item = items
        .iter()
        .position(|i| i.at.is_some() && i.category == MassCategory::Empty && !i.mirrored)
        .unwrap();
    let mut accept = |table, row, key: &str, new: Value| {
        assert!(set(&mut p, table, row, key, new), "{table:?} {key}");
    };
    accept(Table::Points, 0, "x_m", json!(1.25));
    accept(Table::Points, 0, "z_m", Value::Null);
    accept(Table::Points, 0, "label", json!("Motor"));
    accept(Table::LoadFactors, 0, "value", json!(2.5));
    accept(Table::MassCases, 0, "mass_kg", json!(1000));
    accept(Table::MassCases, 0, "speeds_kmh.VA", json!(300.0));
    accept(Table::MassCases, 0, "loading_kg.occupants", Value::Null);
    accept(Table::MassItems, item, "attached_to", json!("wing"));
    accept(Table::MassItems, item, "mirrored", json!(true));
    accept(Table::MassItems, item, "at", json!("wing_neutral_point"));
    accept(Table::MassItems, item, "position.y_m", json!(0.8));
    accept(Table::MassItems, item, "note", json!("  "));
    assert_eq!(p.reference_points[0].x_m, 1.25);
    assert_eq!(p.reference_points[0].z_m, 0.0);
    assert_eq!(p.reference_points[0].label.as_deref(), Some("Motor"));
    assert_eq!(p.load_factors.values().next(), Some(&2.5));
    assert_eq!(p.mass_cases[0].mass_kg, 1000.0);
    assert_eq!(p.mass_cases[0].speeds_kmh["VA"], 300.0);
    assert!(!p.mass_cases[0].loading_kg.contains_key("occupants"));
    let changed = &p.mass_breakdown.as_ref().unwrap().items[item];
    assert!(changed.mirrored);
    assert_eq!(changed.note, None);
    // x and z of the point: only y is entered, and nothing without one
    assert_eq!(changed.position.unwrap().y_m, 0.8);
    assert_eq!(changed.position.unwrap().x_m, 0.0);
    assert!(set(
        &mut p,
        Table::MassItems,
        item,
        "position.y_m",
        json!(0.0)
    ));
    assert_eq!(
        p.mass_breakdown.as_ref().unwrap().items[item].position,
        None
    );

    if p.mass_breakdown.as_ref().unwrap().finish.is_none() {
        add(&mut p, Table::Finish).unwrap();
    }
    let components = json!(["wing", "fuselage"]);
    assert!(set(&mut p, Table::Finish, 0, "components", components));
    let finish = p.mass_breakdown.as_ref().unwrap().finish.as_ref().unwrap();
    assert_eq!(finish.components.len(), 2);
}

#[test]
fn refused_values_change_nothing() {
    let mut p = example(LEGACY);
    let original = p.clone();
    let item = |category| {
        let items = &original.mass_breakdown.as_ref().unwrap().items;
        items.iter().position(|i| i.category == category).unwrap()
    };
    let engine = item(MassCategory::Empty);
    let empty_name = &original.mass_breakdown.as_ref().unwrap().items[engine].name;
    let refused = [
        (Table::Points, 0, "x_m", json!("far")),
        (Table::Points, 0, "x_m", Value::Null),
        (Table::Points, 0, "name", json!("other")),
        (Table::Points, 0, "y_m", json!(1.0)),
        (Table::Points, 99, "x_m", json!(1.0)),
        (Table::Speeds, 0, "value", Value::Null),
        (Table::Speeds, 0, "name", json!("VX")),
        (Table::MassCases, 0, "mass_kg", json!(true)),
        (Table::MassCases, 0, "loading_kg", json!({})),
        (Table::MassCases, 0, "loading_kg.nothing", json!(1.0)),
        (Table::MassCases, 0, "loading_kg.occupants", json!("two")),
        (Table::MassCases, 0, "loading_kg.", json!(1.0)),
        // generated load cases take it from the aircraft
        (Table::MassCases, 0, "speeds_kmh.VC", json!(1.0)),
        (Table::MassItems, engine, "category", json!("heavy")),
        (Table::MassItems, engine, "category", Value::Null),
        (Table::MassItems, engine, "at", json!("nowhere")),
        (Table::MassItems, engine, "place", json!("point")),
        (Table::MassItems, engine, "inertia_box.y_m", json!("wide")),
        (Table::MassSummary, 1, "empty_mass_kg", json!(1.0)),
        (Table::MassSummary, 0, "items", json!([])),
    ];
    for (table, row, key, new) in refused {
        assert!(!set(&mut p, table, row, key, new), "{table:?} {key}");
        assert!(p == original, "{table:?} {key}");
    }
    // an item that is always there is no loading
    let key = format!("loading_kg.{empty_name}");
    assert!(!set(&mut p, Table::MassCases, 0, &key, json!(1.0)));
    // the coordinates of an item at a point, and the other form
    for (i, row) in rows(&p.clone(), Table::MassItems).iter().enumerate() {
        let other = match form_of(row, field(Table::MassItems, "place")).unwrap().key {
            "point" => ("position.x_m", json!(1.0)),
            _ => ("at", json!("wing_neutral_point")),
        };
        assert!(!set(&mut p, Table::MassItems, i, other.0, other.1));
    }
    assert!(p == original);
}

/// Names with dots are entries of the loading like any other.
#[test]
fn names_with_dots() {
    let mut p = example(LEGACY);
    rename(&mut p, DefinitionKind::MassItem, "occupants", "crew 1.5 m").unwrap();
    let key = "loading_kg.crew 1.5 m";
    assert!(set(&mut p, Table::MassCases, 0, key, json!(81.0)));
    assert_eq!(p.mass_cases[0].loading_kg["crew 1.5 m"], 81.0);
    assert_eq!(number(&p, Table::MassCases, 0, key), 81.0);
    assert_eq!(
        path(&p, Table::MassCases, 0, key),
        format!("mass_cases[0].{key}")
    );
}

/// The messages of the validation have the paths of the fields.
#[test]
fn messages_at_the_fields() {
    let mut p = example(LEGACY);
    let item = p.mass_breakdown.as_ref().unwrap().items.len() - 1;
    if p.mass_breakdown.as_ref().unwrap().finish.is_none() {
        add(&mut p, Table::Finish).unwrap();
    }
    for (table, row, key) in [
        (Table::MassItems, item, "mass_kg"),
        (Table::MassSummary, 0, "empty_mass_kg"),
        (Table::Finish, 0, "areal_mass_kg_per_m2"),
        (Table::MassCases, 0, "loading_kg.occupants"),
    ] {
        let mut p = p.clone();
        assert!(set(&mut p, table, row, key, json!(-1.0)));
        let paths: Vec<String> = project::validate(&p).into_iter().map(|e| e.path).collect();
        assert_eq!(paths, [path(&p, table, row, key)]);
    }
    // a message of the load generator
    let row = row_named(&p, Table::LoadFactors, "maneuver_positive").unwrap();
    assert!(set(&mut p, Table::LoadFactors, row, "value", json!(1.0)));
    let errors = project::build(&p, "test.json").unwrap_err();
    let expected = path(&p, Table::LoadFactors, row, "value");
    assert_eq!(expected, "load_factors.maneuver_positive");
    assert!(errors.0.iter().any(|e| e.path == expected));
}

#[test]
fn centre_of_gravity_there_and_back() {
    let mut p = example(EXPLICIT);
    let forms = |p: &Project| form(p, Table::MassCases, 0, "cg").unwrap();
    assert!(set_form(&mut p, Table::MassCases, 0, "cg", "x_m"));
    assert_eq!(forms(&p), "x_m");
    let x = number(&p, Table::MassCases, 0, "cg.x_m");
    assert!(set_form(&mut p, Table::MassCases, 0, "cg", "mac_pct"));
    let Some(CgPosition::MacPct(pct)) = p.mass_cases[0].cg else {
        panic!("not in % MAC");
    };
    assert!((0.0..100.0).contains(&pct));
    assert!(!set(&mut p, Table::MassCases, 0, "cg.x_m", json!(1.0)));
    assert!(set_form(&mut p, Table::MassCases, 0, "cg", "x_m"));
    assert!((number(&p, Table::MassCases, 0, "cg.x_m") - x).abs() <= ROUNDED_M);
    assert!(!set_form(&mut p, Table::MassCases, 0, "cg", "inch"));
    assert!(!set_form(&mut p, Table::MassCases, 0, "mass_kg", "x_m"));
    assert!(set_form(&mut p, Table::MassCases, 0, "cg", "none"));
    assert_eq!((p.mass_cases[0].cg, forms(&p)), (None, "none"));
    // without a breakdown nothing computes one
    let before = p.clone();
    assert!(!set_form(&mut p, Table::MassCases, 0, "cg", "x_m"));
    assert!(p == before);

    // with a breakdown: that of the items
    let mut p = example(LEGACY);
    p.mass_cases[0].cg = None;
    p.mass_breakdown.as_mut().unwrap().empty_cg = None;
    let built = project::build(&p, "test.json").unwrap();
    assert!(set_form(&mut p, Table::MassCases, 0, "cg", "x_m"));
    let x = number(&p, Table::MassCases, 0, "cg.x_m");
    assert!((x - built.derived.mass_cases[0].cg_x_m).abs() <= ROUNDED_M);
    assert!(set_form(
        &mut p,
        Table::MassSummary,
        0,
        "empty_cg",
        "mac_pct"
    ));
    let pct = number(&p, Table::MassSummary, 0, "empty_cg.mac_pct");
    let breakdown = built.derived.mass_breakdown.as_ref().unwrap();
    assert!((pct - breakdown.empty_cg_mac_pct.unwrap()).abs() < 0.01);
}

#[test]
fn forms_of_an_item() {
    let mut p = example(LEGACY);
    let row = add(&mut p, Table::MassItems).unwrap();
    let item = |p: &Project| p.mass_breakdown.as_ref().unwrap().items[row].clone();
    let key = "place";
    assert_eq!(form(&p, Table::MassItems, row, key), Some("point"));
    assert!(set(&mut p, Table::MassItems, row, "at", json!("engine_cg")));
    assert!(set(
        &mut p,
        Table::MassItems,
        row,
        "position.y_m",
        json!(0.3)
    ));
    assert!(set_form(&mut p, Table::MassItems, row, key, "coordinates"));
    let engine = p.reference_points.iter().find(|p| p.name == "engine_cg");
    let engine = engine.unwrap().clone();
    let position = item(&p).position.unwrap();
    assert!((position.x_m - engine.x_m).abs() <= ROUNDED_M);
    assert!((position.z_m - engine.z_m).abs() <= ROUNDED_M);
    assert_eq!((position.y_m, item(&p).at), (0.3, None));
    assert_eq!(errors(&p), [""; 0]);
    // the nearest point, y stays
    let near = position.x_m + 0.001;
    assert!(set(
        &mut p,
        Table::MassItems,
        row,
        "position.x_m",
        json!(near)
    ));
    assert!(set_form(&mut p, Table::MassItems, row, key, "point"));
    assert_eq!(item(&p).at.as_deref(), Some("engine_cg"));
    assert_eq!(item(&p).position.unwrap().y_m, 0.3);
    assert_eq!(errors(&p), [""; 0]);

    let key = "extended_place";
    assert_eq!(form(&p, Table::MassItems, row, key), Some("none"));
    assert!(!set(
        &mut p,
        Table::MassItems,
        row,
        "extended_position.x_m",
        json!(1.0)
    ));
    assert!(set_form(&mut p, Table::MassItems, row, key, "coordinates"));
    let extended = item(&p).extended_position.unwrap();
    assert!((extended.x_m - engine.x_m).abs() <= ROUNDED_M);
    assert_eq!(extended.y_m, 0.3);
    assert!(set_form(&mut p, Table::MassItems, row, key, "none"));
    assert_eq!(item(&p).extended_position, None);

    let key = "inertia";
    assert_eq!(form(&p, Table::MassItems, row, key), Some("none"));
    assert!(set_form(&mut p, Table::MassItems, row, key, "box"));
    assert_eq!(item(&p).inertia_box.unwrap().x_m, 0.0);
    assert!(set(&mut p, Table::MassItems, row, "mass_kg", json!(12.0)));
    for (edge, length) in [("x_m", 1.0), ("y_m", 2.0), ("z_m", 3.0)] {
        let edge = format!("inertia_box.{edge}");
        assert!(set(&mut p, Table::MassItems, row, &edge, json!(length)));
    }
    let cuboid = item(&p).inertia_box;
    assert!(set_form(&mut p, Table::MassItems, row, key, "tensor"));
    // I_xx = m (l_y^2 + l_z^2)/12 with 12 kg
    let tensor = item(&p).inertia_kg_m2.unwrap();
    for (found, by_hand) in [(tensor.xx, 13.0), (tensor.yy, 10.0), (tensor.zz, 5.0)] {
        assert!((found - by_hand).abs() < 1e-9, "{found} {by_hand}");
    }
    assert_eq!(item(&p).inertia_box, None);
    assert!(set_form(&mut p, Table::MassItems, row, key, "box"));
    assert_eq!(item(&p).inertia_box, cuboid);
    assert_eq!(item(&p).inertia_kg_m2, None);
    assert!(set_form(&mut p, Table::MassItems, row, key, "none"));
    assert_eq!(item(&p).inertia_box, None);
}

/// The other forms of the limits have the same loads; new limits contain the
/// mass cases.
#[test]
fn forms_of_the_limits() {
    let mut p = example(LEGACY);
    assert_eq!(cg_limits_form(&p), CgLimitsForm::Constant);
    let row = &rows(&p, Table::CgLimits)[0];
    let keys: Vec<_> = fields_of(Table::CgLimits, row)
        .iter()
        .map(|f| f.key)
        .collect();
    assert!(!keys.contains(&"mass_kg") && keys.contains(&"aft"));
    assert_eq!(path(&p, Table::CgLimits, 0, "aft"), "cg_limits.aft");
    assert_eq!(add(&mut p, Table::CgLimits), None);
    let expected = loads(&p);
    let original = p.clone();

    assert!(set_cg_limits_form(&mut p, CgLimitsForm::ByMass));
    assert_eq!(loads(&p), expected);
    let keys = fields_of(Table::CgLimits, &rows(&p, Table::CgLimits)[0]);
    assert!(keys.iter().any(|f| f.key == "mass_kg"));
    while rows(&p, Table::CgLimits).len() < 5 {
        let row = add(&mut p, Table::CgLimits).unwrap();
        assert!(number(&p, Table::CgLimits, row, "mass_kg") > 0.0);
    }
    let Some(CgLimits::ByMass(list)) = &p.cg_limits else {
        panic!("not by mass");
    };
    assert!(list.windows(2).all(|w| w[0].mass_kg < w[1].mass_kg));
    assert_eq!(errors(&p), [""; 0]);
    let checks = project::build(&p, "test.json").unwrap().diagnostics;
    assert!(checks
        .iter()
        .all(|d| d.severity != project::checks::CheckSeverity::Error));
    assert!(remove(&mut p, Table::CgLimits, 0));
    assert_eq!(path(&p, Table::CgLimits, 1, "aft"), "cg_limits[1].aft");
    assert!(set_cg_limits_form(&mut p, CgLimitsForm::Constant));
    assert_eq!(loads(&p), expected);
    let x = |p: &Project| {
        let built = project::build(p, "test.json").unwrap();
        built.derived.cg_limits.unwrap().outer_range()
    };
    let (found, before) = (x(&p), x(&original));
    assert!((found[0] - before[0]).abs() <= ROUNDED_M);
    assert!((found[1] - before[1]).abs() <= ROUNDED_M);

    assert!(remove(&mut p, Table::CgLimits, 0));
    assert_eq!(cg_limits_form(&p), CgLimitsForm::None);
    assert_eq!(add(&mut p, Table::CgLimits), Some(0));
    let built = project::build(&p, "test.json").unwrap();
    let [forward, aft] = built.derived.cg_limits.as_ref().unwrap().outer_range();
    for case in &built.derived.mass_cases {
        assert!((forward..=aft).contains(&case.cg_x_m), "{}", case.name);
    }
}

/// New rows load and leave the loads as they are; a used row stays.
#[test]
fn rows_added_copied_moved_and_deleted() {
    for (file, original) in [
        (LEGACY, example(LEGACY)),
        ("VTAIL4", example("vtail4/VTAIL4_PROJECT.json")),
        (EXPLICIT, example(EXPLICIT)),
        ("concentrated masses", with_concentrated_masses()),
    ] {
        let expected = loads(&original);
        let mut p = original.clone();
        for table in [Table::Points, Table::MassItems, Table::Finish] {
            let count = rows(&p, table).len();
            if let Some(row) = add(&mut p, table) {
                assert_eq!((row, rows(&p, table).len()), (count, count + 1));
                assert_eq!(errors(&p), [""; 0], "{file} {table:?}");
                assert_eq!(loads(&p), expected, "{file} {table:?}");
                assert!(remove(&mut p, table, row));
                assert!(p == original, "{file} {table:?}");
            } else {
                let only = table == Table::Finish && count == 1;
                assert!(
                    only || original.mass_breakdown.is_none(),
                    "{file} {table:?}"
                );
            }
        }
        for table in Table::ALL.into_iter().filter(|t| t.kind().is_some()) {
            for row in 0..rows(&original, table).len() {
                let mut p = original.clone();
                let new = copy(&mut p, table, row).unwrap();
                assert_eq!(rows(&p, table).len(), rows(&original, table).len() + 1);
                let name = |row: usize| rows(&p, table)[row][table.name_key()].clone();
                assert_ne!(name(new), name(row));
                // the original only without a use
                let mut p = original.clone();
                let used = !uses(&p, table, row).is_empty();
                assert_eq!(can_remove(&p, table, row), !used);
                assert_eq!(remove(&mut p, table, row), !used);
                assert_eq!(p == original, used);
            }
            let count = rows(&original, table).len();
            let mut p = original.clone();
            assert!(!can_remove(&p, table, count));
            assert!(!move_row(&mut p, table, 0, count));
            assert!(p == original);
            if count > 1 {
                assert_eq!(move_row(&mut p, table, 0, count - 1), table.can_move());
                assert_eq!(p == original, !table.can_move());
                move_row(&mut p, table, count - 1, 0);
                assert!(p == original);
            }
        }
    }
}

#[test]
fn a_new_mass_case_computes_with_its_speed() {
    let mut p = example(LEGACY);
    let row = add(&mut p, Table::MassCases).unwrap();
    assert_eq!(p.mass_cases[row].name, "C");
    assert_eq!(
        p.mass_cases[row].mass_kg,
        p.mass_breakdown.as_ref().unwrap().empty_mass_kg
    );
    assert_eq!(errors(&p), [""; 0]);
    let choices = choices(&p, Table::MassCases, "speeds_kmh");
    assert_eq!(choices.len(), 1);
    let key = format!("speeds_kmh.{}", choices[0].value);
    let va = p.mass_cases[0].speeds_kmh["VA"];
    assert!(set(&mut p, Table::MassCases, row, &key, json!(va)));
    let built = project::build(&p, "test.json").unwrap();
    let breakdown = built.derived.mass_breakdown.unwrap();
    assert!(breakdown.cases[row].sum_ok);

    // a copy has the values of its row and computes at once: a longer name
    // would not fit into the titles of the generated load cases
    let mut p = example(LEGACY);
    for name in ["C", "D"] {
        let row = copy(&mut p, Table::MassCases, 0).unwrap();
        assert_eq!(p.mass_cases[row].name, name);
        assert_eq!(p.mass_cases[row].speeds_kmh, p.mass_cases[0].speeds_kmh);
        assert_eq!(p.mass_cases[row].loading_kg, p.mass_cases[0].loading_kg);
    }
    project::build(&p, "test.json").unwrap();

    // without a breakdown the first case gives mass and centre of gravity
    let mut p = example(EXPLICIT);
    let row = add(&mut p, Table::MassCases).unwrap();
    assert_eq!(p.mass_cases[row].cg, p.mass_cases[0].cg);
    assert_eq!(errors(&p), [""; 0]);
}

#[test]
fn entries_of_the_maps() {
    let mut p = example(LEGACY);
    let original = p.clone();
    let offered = entry_names(&p, Table::Speeds);
    assert!(offered.contains(&"VB"));
    // VA stands in the mass cases
    assert!(!offered.contains(&"VA") && !offered.contains(&"VC"));
    assert!(entry_names(&p, Table::Points).is_empty());
    assert_eq!(add(&mut p, Table::Speeds), None);
    for (name, value) in [("VC", 1.0), ("VA", 1.0), (" ", 1.0), ("VX", f64::NAN)] {
        assert_eq!(add_entry(&mut p, Table::Speeds, name, value), None);
    }
    assert_eq!(add_entry(&mut p, Table::Points, "here", 1.0), None);
    assert!(p == original);
    let row = add_entry(&mut p, Table::Speeds, " A approach ", 150.0).unwrap();
    assert_eq!(row, 0);
    assert_eq!(p.speeds_kmh["A approach"], 150.0);
    assert!(set(&mut p, Table::Speeds, row, "value", json!(160.0)));
    assert_eq!(p.speeds_kmh["A approach"], 160.0);
    // renamed, the row moves
    rename(&mut p, DefinitionKind::Speed, "A approach", "approach").unwrap();
    let row = row_named(&p, Table::Speeds, "approach").unwrap();
    assert_eq!(row, p.speeds_kmh.len() - 1);
    assert_eq!(path(&p, Table::Speeds, row, "value"), "speeds_kmh.approach");
    assert!(remove(&mut p, Table::Speeds, row));
    assert!(p == original);
}

/// A new breakdown takes over the concentrated masses, the engine too.
#[test]
fn a_new_mass_breakdown() {
    let mut p = example(LEGACY);
    let breakdown = p.mass_breakdown.take().unwrap();
    assert_eq!(rows(&p, Table::MassItems), [json!(null); 0]);
    assert_eq!(add(&mut p, Table::MassItems), None);
    assert_eq!(add(&mut p, Table::Finish), None);
    let cg = CgPosition::MacPct(25.0);
    for case in &mut p.mass_cases {
        case.loading_kg.clear();
        case.cg = Some(cg);
    }
    let regulation = p.load_cases.regulation.as_mut().unwrap();
    let engine = regulation.engine.as_mut().unwrap();
    let engine_mass = engine.mass.clone();
    engine.propeller.as_mut().unwrap().mass = None;
    if let Some(gear) = &mut regulation.nose_gear {
        gear.main_gear_mass = None;
    }
    regulation.concentrated_masses = vec![
        ConcentratedMass {
            name: engine_mass.clone(),
            mass_kg: 200.0,
            at: ValueRef::Name("engine_cg".into()),
        },
        ConcentratedMass {
            name: "ballast".into(),
            mass_kg: 5.0,
            at: ValueRef::Value(4.5),
        },
    ];
    assert_eq!(errors(&p), [""; 0]);
    assert_eq!(add(&mut p, Table::MassSummary), Some(0));
    assert_eq!(add(&mut p, Table::MassSummary), None);
    assert_eq!(errors(&p), [""; 0]);
    let new = p.mass_breakdown.as_ref().unwrap();
    let heaviest = p.mass_cases.iter().map(|c| c.mass_kg - c.fuel_kg);
    assert_eq!(new.empty_mass_kg, heaviest.fold(0.0, f64::max));
    assert!(new.note.as_ref().unwrap().contains("Annahme"));
    assert_eq!(new.items.len(), 2);
    assert_eq!(new.items[0].name, engine_mass);
    assert_eq!(new.items[0].at.as_deref(), Some("engine_cg"));
    assert_eq!(new.items[1].position.unwrap().x_m, 4.5);
    let regulation = p.load_cases.regulation.as_ref().unwrap();
    assert!(regulation.concentrated_masses.is_empty());
    project::build(&p, "test.json").unwrap();

    // deleted only when it is empty
    assert!(!remove(&mut p, Table::MassSummary, 0));
    let mut p = example(LEGACY);
    p.mass_breakdown = Some(project::MassBreakdown {
        items: Vec::new(),
        finish: None,
        ..breakdown
    });
    assert!(remove(&mut p, Table::MassSummary, 0));
    assert!(p.mass_breakdown.is_none());
}

#[test]
fn components_to_choose() {
    let p = example("vtail4/VTAIL4_PROJECT.json");
    let choices = choices(&p, Table::MassItems, "attached_to");
    let values: Vec<&str> = choices.iter().map(|c| c.value.as_str()).collect();
    assert_eq!(values, ["fuselage", "wing", "horizontal_tail"]);
    assert_eq!(choices[2].label, p.horizontal_surface_role().label());
}

#[test]
fn types_of_the_load_input() {
    let i = |table, key| info(table, key).unwrap();
    let cylinders = i(Table::Engine, "cylinders");
    assert_eq!(cylinders.field_type, FieldType::Integer);
    assert!(!cylinders.optional);
    let blades = i(Table::Propeller, "blades");
    assert!(blades.field_type == FieldType::Integer && blades.optional);
    assert_eq!(
        i(Table::WingCases, "speed").field_type,
        FieldType::ReferenceOrNumber(DefinitionKind::Speed)
    );
    let at = i(Table::FuselageCases, "horizontal_force_at");
    assert_eq!(
        at.field_type,
        FieldType::ReferenceOrNumber(DefinitionKind::Point)
    );
    assert!(at.optional);
    assert_eq!(
        i(Table::WingCases, "distributions").field_type,
        FieldType::ReferenceList(DefinitionKind::AlphaDistribution)
    );
    let keys = ["normal", "utility", "acrobatic"].map(String::from).into();
    assert_eq!(
        i(Table::Regulation, "category").field_type,
        FieldType::Choice(keys)
    );
    assert_eq!(
        i(Table::WingCases, "title").field_type,
        FieldType::Name(DefinitionKind::LoadCaseTitle)
    );
}

#[test]
fn whole_numbers_lists_and_names_or_numbers() {
    let mut p = example(LEGACY);
    let original = p.clone();
    for (table, key, new) in [
        (Table::Engine, "cylinders", json!(4.5)),
        (Table::Engine, "cylinders", json!(-1)),
        (Table::Engine, "cylinders", json!(5_000_000_000_u64)),
        (Table::Engine, "cylinders", Value::Null),
        (Table::Engine, "mass", json!("occupants")),
        (Table::Engine, "mass", Value::Null),
        (Table::Engine, "propeller", Value::Null),
        // the item of a main gear on the wing has no load on the fuselage
        (Table::NoseGear, "main_gear_mass", json!("main_gear")),
        (Table::NoseGear, "wheel", json!("nowhere")),
        (Table::NoseGear, "wheel", json!(1.0)),
        (Table::Regulation, "category", json!("commuter")),
        (Table::Regulation, "wing.base_distributions", json!(["x"])),
        (
            Table::Regulation,
            "wing.base_distributions",
            json!("washout"),
        ),
        (Table::Regulation, "wing.high_speed_flap", Value::Null),
        (
            Table::Regulation,
            "wing.high_speed_flap.distribution",
            Value::Null,
        ),
        (Table::Regulation, "engine", Value::Null),
    ] {
        assert!(!set(&mut p, table, 0, key, new), "{table:?} {key}");
        assert!(p == original, "{table:?} {key}");
    }
    let lists = json!(["washout", "flap_30"]);
    for (table, key, new) in [
        (Table::Engine, "cylinders", json!(4)),
        (Table::Engine, "takeoff_power_kw", json!(240.0)),
        (Table::Propeller, "mass", Value::Null),
        (Table::Propeller, "blades", json!(2)),
        (Table::NoseGear, "main_gear", json!("engine_cg")),
        (Table::Regulation, "category", json!("normal")),
        (Table::Regulation, "max_operating_altitude_m", Value::Null),
        (Table::Regulation, "wing.flap_distribution", Value::Null),
        (Table::Regulation, "wing.base_distributions", lists),
    ] {
        assert!(set(&mut p, table, 0, key, new), "{table:?} {key}");
    }
    let r = regulation(&p);
    let engine = r.engine.as_ref().unwrap();
    assert_eq!(
        (engine.cylinders, engine.takeoff_power_kw),
        (4, Some(240.0))
    );
    let propeller = engine.propeller.as_ref().unwrap();
    assert_eq!((&propeller.mass, propeller.blades), (&None, Some(2)));
    assert_eq!(r.nose_gear.as_ref().unwrap().main_gear, "engine_cg");
    assert_eq!(r.category, AirplaneCategory::Normal);
    assert_eq!(r.max_operating_altitude_m, None);
    assert_eq!(r.wing.flap_distribution, None);
    assert_eq!(r.wing.base_distributions, ["washout", "flap_30"]);

    let mut p = example(EXPLICIT);
    let fuselage = p.load_cases.fuselage.len() - 1;
    for (table, row, key, new, fits) in [
        (Table::WingCases, 0, "speed", json!(250.0), true),
        (Table::WingCases, 1, "speed", json!("VC"), true),
        (Table::WingCases, 1, "speed", json!("VX"), false),
        (Table::WingCases, 1, "speed", Value::Null, false),
        (
            Table::WingCases,
            0,
            "load_factor",
            json!("flaps_positive"),
            true,
        ),
        (Table::WingCases, 0, "mass_case", json!("Z"), false),
        (Table::WingCases, 0, "distributions", Value::Null, true),
        (Table::TailCases, 0, "new_block", json!(true), true),
        (
            Table::FuselageCases,
            fuselage,
            "horizontal_force_at",
            Value::Null,
            true,
        ),
        (
            Table::FuselageCases,
            fuselage,
            "vertical_force_at",
            json!("engine_cg"),
            true,
        ),
        (
            Table::FuselageCases,
            fuselage,
            "segment",
            json!("middle"),
            false,
        ),
    ] {
        assert_eq!(set(&mut p, table, row, key, new), fits, "{table:?} {key}");
    }
    let wing = &p.load_cases.wing;
    assert_eq!(wing[0].speed, ValueRef::Value(250.0));
    assert_eq!(wing[1].speed, ValueRef::Name("VC".into()));
    assert_eq!(wing[0].load_factor, ValueRef::Name("flaps_positive".into()));
    assert!(wing[0].distributions.is_empty());
    assert!(p.load_cases.horizontal_tail[0].new_block);
    let case = &p.load_cases.fuselage[fuselage];
    assert_eq!(case.horizontal_force_at, None);
    assert_eq!(case.vertical_force_at, ValueRef::Name("engine_cg".into()));
}

#[test]
fn mass_items_of_the_generator() {
    let names = |p: &Project, table, key| -> Vec<String> {
        let choices = choices(p, table, key).into_iter();
        choices.map(|c| c.value).collect()
    };
    // one engine per side on the wing
    let p = example("starship/STARSHIP_PROJECT.json");
    assert!(names(&p, Table::Engine, "mass").contains(&"engine_group".into()));
    // the main gear on the fuselage
    let p = example("varieze/VARIEZE_PROJECT.json");
    assert!(names(&p, Table::NoseGear, "main_gear_mass").contains(&"main_gear".into()));
    // an engine item on one side only is refused by the validation
    let mut p = example(LEGACY);
    let items = &mut p.mass_breakdown.as_mut().unwrap().items;
    let engine = items.iter_mut().find(|i| i.name == "engine_group").unwrap();
    (engine.attached_to, engine.mirrored) = (MassAttachment::Wing, false);
    assert!(!names(&p, Table::Engine, "mass").contains(&"engine_group".into()));
    assert!(!errors(&p).is_empty());
    let p = with_concentrated_masses();
    let expected = ["engine_group", "firewall"];
    assert_eq!(names(&p, Table::Engine, "mass"), expected);
    // the generator looks for it in the breakdown
    assert!(names(&p, Table::Propeller, "mass").is_empty());
}

#[test]
fn flap_in_fast_flight() {
    let mut p = example(LEGACY);
    let original = p.clone();
    let key = "wing.high_speed_flap";
    let table = Table::Regulation;
    assert_eq!(form(&p, table, 0, key), Some("turned_up"));
    let distribution = "wing.high_speed_flap.distribution";
    assert_eq!(
        path(&p, table, 0, distribution),
        "load_cases.regulation.wing.high_speed_flap.distribution"
    );
    assert!(set_form(&mut p, table, 0, key, "none"));
    assert_eq!(regulation(&p).wing.high_speed_flap, None);
    assert!(!set(&mut p, table, 0, distribution, json!("flap_up_10")));
    project::build(&p, "test.json").unwrap();
    // the flap turned up and the largest VA: the values of the example
    assert!(set_form(&mut p, table, 0, key, "turned_up"));
    assert!(p == original);

    // no flap can be turned up
    let mut p = example("vtail4/VTAIL4_PROJECT.json");
    let before = p.clone();
    assert!(!set_form(&mut p, table, 0, key, "turned_up"));
    assert!(p == before);
}

/// From entered to generated load cases and back, with every table created.
#[test]
fn source_of_the_load_cases() {
    let mut p = example(EXPLICIT);
    let original = p.clone();
    // entered cases are not deleted on the way
    let source = |p: &mut Project, key: &str| set(p, Table::LoadSource, 0, "source", json!(key));
    assert!(!source(&mut p, "regulation"));
    assert!(source(&mut p, "explicit"));
    assert!(!source(&mut p, "guess"));
    assert!(p == original);
    assert_eq!(
        path(&p, Table::LoadSource, 0, "source"),
        "load_cases.source"
    );
    assert!(!can_remove(&p, Table::LoadSource, 0));
    assert_eq!(add(&mut p, Table::LoadSource), None);

    assert!(set_load_source(&mut p, LoadSource::Regulation));
    assert!(LOAD_CASES.iter().all(|t| rows(&p, *t).is_empty()));
    let input = regulation(&p);
    assert_eq!(input.category, AirplaneCategory::Utility);
    assert_eq!(input.wing.base_distributions, ["washout"]);
    // tau = 1 - (theta - sin theta)/pi, cos theta = 2 c_f/c - 1, c_f/c = 0.33
    // is 0.689; times 20 deg
    let elevator = input.elevator_full_effective_deg;
    assert!((elevator - 13.78).abs() < 0.01, "{elevator}");
    assert_eq!(errors(&p), [""; 0]);
    let built = project::build(&p, "test.json").unwrap();
    assert!(!built.loads.wing.is_empty());
    // generated cases exclude entered ones
    for table in LOAD_CASES {
        assert_eq!(add(&mut p, table), None);
    }
    assert!(!can_remove(&p, Table::Regulation, 0));
    assert!(source(&mut p, "explicit"));
    assert!(remove(&mut p, Table::Regulation, 0));
    assert_eq!(p.load_cases, project::LoadCases::default());

    // without an elevator there is no start value
    let mut p = original;
    p.components
        .horizontal_tail
        .as_mut()
        .unwrap()
        .control_surfaces = Vec::new();
    let before = p.clone();
    assert!(!set_load_source(&mut p, LoadSource::Regulation));
    assert!(p == before);
}

/// What is said before a speed or load factor is deleted is what happens: the
/// computation stops exactly without a required one.
#[test]
fn deleting_what_the_load_generator_reads() {
    use GeneratorUse::*;
    let name = |p: &Project, table, row: usize| {
        let name = rows(p, table)[row]["name"].clone();
        name.as_str().unwrap().to_string()
    };
    for (file, if_present) in [
        (LEGACY, &[][..]),
        ("starship/STARSHIP_PROJECT.json", &["VB", "VMC"][..]),
    ] {
        let mut original = example(file);
        // the performance reads VC too; not the subject here
        original.performance = None;
        original.speeds_kmh.insert("own".into(), 100.0);
        original.load_factors.insert("own".into(), 1.0);
        assert!(project::build(&original, "test.json").is_ok());
        for table in [Table::Speeds, Table::LoadFactors] {
            for row in 0..rows(&original, table).len() {
                let name = name(&original, table, row);
                let mut p = original.clone();
                let found = generator_use(&p, table, row, "");
                assert!(remove(&mut p, table, row), "{file} {name}");
                let stops = project::build(&p, "test.json").is_err();
                assert_eq!(found == Some(Required), stops, "{file} {name}");
                let optional = if_present.contains(&name.as_str());
                assert_eq!(found == Some(IfPresent), optional, "{file} {name}");
                if name == "own" {
                    assert_eq!(found, None);
                }
            }
        }
    }

    // VB: only the gust lines
    let mut p = example(LEGACY);
    let vb = add_entry(&mut p, Table::Speeds, "VB", 250.0).unwrap();
    assert_eq!(generator_use(&p, Table::Speeds, vb, ""), Some(IfPresent));

    // the VA of a mass case, then with one of the aircraft in its place
    let key = "speeds_kmh.VA";
    let va = |p: &Project| generator_use(p, Table::MassCases, 0, key);
    assert_eq!(va(&p), Some(Required));
    let aircraft_va = add_entry(&mut p, Table::Speeds, "VA", 300.0);
    // the name is taken by the mass cases
    assert_eq!(aircraft_va, None);
    p.speeds_kmh.insert("VA".into(), 300.0);
    let row = row_named(&p, Table::Speeds, "VA").unwrap();
    assert_eq!(va(&p), Some(ReplacesAircraftSpeed));
    assert_eq!(generator_use(&p, Table::Speeds, row, ""), None);
    assert!(set(&mut p, Table::MassCases, 0, key, Value::Null));
    assert!(project::build(&p, "test.json").is_ok());
    assert_eq!(va(&p), None);
    assert_eq!(generator_use(&p, Table::Speeds, row, ""), Some(Required));

    // without flap cases their values are not read
    let input = p.load_cases.regulation.as_mut().unwrap();
    assert!(input.wing.flap_distribution.take().is_some());
    for (table, name) in [
        (Table::Speeds, "VF"),
        (Table::LoadFactors, "flaps_positive"),
    ] {
        let row = row_named(&p, table, name).unwrap();
        assert_eq!(generator_use(&p, table, row, ""), None);
    }
    // entered load cases
    assert!(set_load_source(&mut p, LoadSource::Explicit));
    let vc = row_named(&p, Table::Speeds, "VC").unwrap();
    assert_eq!(generator_use(&p, Table::Speeds, vc, ""), None);
}

/// A new engine and propeller stop the computation until their data are
/// entered; then the project computes.
#[test]
fn engine_propeller_and_nose_gear_created() {
    let mut p = example(LEGACY);
    let expected = loads(&p);
    let original = p.clone();
    // the performance needs the propeller
    assert!(!can_remove(&p, Table::Engine, 0));
    assert!(!remove(&mut p, Table::Propeller, 0));
    let performance = p.performance.take();
    for table in [Table::Propeller, Table::Engine, Table::NoseGear] {
        assert!(remove(&mut p, table, 0), "{table:?}");
        assert!(rows(&p, table).is_empty());
    }
    assert_eq!(add(&mut p, Table::Propeller), None);
    for table in [Table::Engine, Table::Propeller, Table::NoseGear] {
        assert_eq!(add(&mut p, table), Some(0), "{table:?}");
        assert_eq!(add(&mut p, table), None, "{table:?}");
    }
    assert_eq!(errors(&p), [""; 0]);
    let hint = hints(&p);
    assert_eq!(hint.len(), 1);
    assert_eq!(hint[0].path, path(&p, Table::Engine, 0, "power_kw"));
    let paths: Vec<String> = {
        let errors = project::build(&p, "test.json").unwrap_err();
        errors.0.into_iter().map(|e| e.path).collect()
    };
    for (table, key) in [
        (Table::Engine, "cylinders"),
        (Table::Engine, "takeoff_propeller_rpm"),
        (Table::Propeller, "diameter_m"),
    ] {
        assert!(paths.contains(&path(&p, table, 0, key)), "{key} {paths:?}");
    }
    for table in [Table::Engine, Table::Propeller] {
        let entered = rows(&original, table);
        for f in fields(table) {
            if let Some(present) = value(&entered[0], f.key) {
                assert!(set(&mut p, table, 0, f.key, present.clone()));
            }
        }
    }
    assert_eq!(hints(&p), []);
    // the heaviest item is the engine, the lowest points are the wheels
    p.performance = performance;
    assert!(p == original);
    assert_eq!(loads(&p), expected);
}

/// New and copied load cases compute; a title in use stays.
#[test]
fn load_cases_added_and_copied() {
    let original = example(EXPLICIT);
    for table in LOAD_CASES {
        let mut p = original.clone();
        let row = add(&mut p, table).unwrap();
        assert_eq!(row, rows(&original, table).len());
        assert_eq!(errors(&p), [""; 0]);
        project::build(&p, "test.json").unwrap();
        assert!(remove(&mut p, table, row));
        assert!(p == original);

        // the title of a copy is as long as the deck allows
        let long = "t".repeat(table.max_title_length().unwrap());
        let title = rows(&p, table)[0]["title"].clone();
        let title = title.as_str().unwrap();
        rename(&mut p, DefinitionKind::LoadCaseTitle, title, &long).unwrap();
        let copied = copy(&mut p, table, 0).unwrap();
        assert_eq!(copied, 1);
        let title = rows(&p, table)[1]["title"].clone();
        let title = title.as_str().unwrap();
        assert!(title.len() == long.len() && title != long, "{title}");
        assert_eq!(hints(&p), []);
        project::build(&p, "test.json").unwrap();
    }

    // a stiffness target names a case: the last one with the title stays
    let mut p = original;
    let title = p.load_cases.wing[0].title.clone();
    let target = json!({
        "name": "tip", "component": "wing", "kind": "tip_deflection",
        "load_case": title, "max_deflection_m": 1.0, "reason": "test"
    });
    p.stiffness_targets = vec![serde_json::from_value(target).unwrap()];
    assert!(!remove(&mut p, Table::WingCases, 0));
    p.load_cases.wing[1].title = title;
    assert!(remove(&mut p, Table::WingCases, 1));
    assert!(!remove(&mut p, Table::WingCases, 0));

    // the loads of a V-tail are generated
    let mut p = example("vtail4/VTAIL4_PROJECT.json");
    assert!(set_load_source(&mut p, LoadSource::Explicit));
    assert_eq!(add(&mut p, Table::TailCases), None);
    assert!(add(&mut p, Table::WingCases).is_some());
}

/// A title that is too long is an error of the computation, not shortened.
#[test]
fn hint_at_a_long_title() {
    for table in LOAD_CASES {
        let mut p = example(EXPLICIT);
        assert_eq!(hints(&p), []);
        let limit = table.max_title_length().unwrap();
        let title = |length: usize| "t".repeat(length);
        let mut set_title = |length| {
            let cases = &mut p.load_cases;
            match table {
                Table::WingCases => cases.wing[0].title = title(length),
                Table::TailCases => cases.horizontal_tail[0].title = title(length),
                _ => cases.fuselage[0].title = title(length),
            }
            let hints = hints(&p);
            (hints, project::build(&p, "test.json").is_ok())
        };
        assert_eq!(set_title(limit), (Vec::new(), true), "{table:?}");
        let (hints, computes) = set_title(limit + 1);
        assert!(!computes, "{table:?}");
        assert_eq!(hints.len(), 1);
        assert!(hints[0].path.ends_with("[0].title"), "{}", hints[0].path);
        assert!(hints[0].message.contains("nicht gekürzt"));
    }
}

/// The sum shown while editing is the total of the mass breakdown.
#[test]
fn sum_of_a_mass_case() {
    use mulabit_core::project::masses::mass_case_sum_kg;
    for file in EXAMPLES {
        let p = example(file);
        let run = project::build(&p, file).unwrap();
        let report = mulabit_core::project::masses::breakdown(&run.project, &run.derived);
        for (i, case) in p.mass_cases.iter().enumerate() {
            let sum = mass_case_sum_kg(&p, case);
            match (&report, sum) {
                (Some(report), Some(sum)) => {
                    let total = report.cases[i].total_kg;
                    assert!((sum - total).abs() < 1e-6, "{file}: {sum} and {total}");
                }
                (report, sum) => assert!(report.is_none() && sum.is_none(), "{file}"),
            }
        }
    }
}
