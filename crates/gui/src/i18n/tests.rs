//! Completeness of the translation tables and a source scan for texts
//! that bypass [`tr`] / [`trf!`](crate::trf).

use super::*;
use std::collections::HashSet;
use std::path::{Path, PathBuf};

/// A string literal found in a source file.
struct Literal {
    /// literal text (escapes not resolved)
    text: String,
    /// line number (1-based)
    line: usize,
    /// code before the literal (from the previous literal on, without
    /// whitespace)
    before: String,
}

/// String literals of a Rust source up to its `#[cfg(test)]` module
/// (comments, char literals and raw strings handled).
fn literals(source: &str) -> Vec<Literal> {
    let end = source.find("#[cfg(test)]").unwrap_or(source.len());
    let bytes = &source.as_bytes()[..end];
    let mut out = Vec::new();
    let mut before = String::new();
    let mut line = 1;
    let mut i = 0;
    while i < bytes.len() {
        let c = bytes[i];
        match c {
            b'\n' => {
                line += 1;
                i += 1;
            }
            b'/' if bytes.get(i + 1) == Some(&b'/') => {
                while i < bytes.len() && bytes[i] != b'\n' {
                    i += 1;
                }
            }
            b'/' if bytes.get(i + 1) == Some(&b'*') => {
                i += 2;
                while i + 1 < bytes.len() && !(bytes[i] == b'*' && bytes[i + 1] == b'/') {
                    if bytes[i] == b'\n' {
                        line += 1;
                    }
                    i += 1;
                }
                i += 2;
            }
            b'\'' => {
                // char literal ('x', '\n', '"') or lifetime ('a)
                if bytes.get(i + 1) == Some(&b'\\') {
                    i += 2;
                    while i < bytes.len() && bytes[i] != b'\'' {
                        i += 1;
                    }
                    i += 1;
                } else if bytes.get(i + 2) == Some(&b'\'') {
                    i += 3;
                } else {
                    // multi-byte char literal or lifetime
                    let rest = &source[i + 1..end];
                    match rest.chars().next() {
                        Some(ch) if rest[ch.len_utf8()..].starts_with('\'') => {
                            i += 1 + ch.len_utf8() + 1;
                        }
                        _ => {
                            before.push('\'');
                            i += 1;
                        }
                    }
                }
            }
            b'r' if (bytes.get(i + 1) == Some(&b'"') || bytes.get(i + 1) == Some(&b'#'))
                && (i == 0 || !(bytes[i - 1].is_ascii_alphanumeric() || bytes[i - 1] == b'_')) =>
            {
                let mut hashes = 0;
                let mut j = i + 1;
                while bytes.get(j) == Some(&b'#') {
                    hashes += 1;
                    j += 1;
                }
                if bytes.get(j) != Some(&b'"') {
                    before.push('r');
                    i += 1;
                    continue;
                }
                let close: String = std::iter::once('"')
                    .chain("#".repeat(hashes).chars())
                    .collect();
                let start = j + 1;
                let stop = source[start..end].find(&close).map_or(end, |p| start + p);
                let text = &source[start..stop];
                out.push(Literal {
                    text: text.to_string(),
                    line,
                    before: std::mem::take(&mut before),
                });
                line += text.matches('\n').count();
                i = stop + close.len();
            }
            b'"' => {
                let start = i + 1;
                let mut j = start;
                while j < bytes.len() && bytes[j] != b'"' {
                    if bytes[j] == b'\\' {
                        j += 1;
                    }
                    j += 1;
                }
                let text = &source[start..j.min(end)];
                out.push(Literal {
                    text: text.to_string(),
                    line,
                    before: std::mem::take(&mut before),
                });
                line += text.matches('\n').count();
                i = j + 1;
            }
            c if c.is_ascii_whitespace() => i += 1,
            _ => {
                let ch = source[i..end].chars().next().unwrap();
                before.push(ch);
                i += ch.len_utf8();
            }
        }
    }
    out
}

/// Does the code before a literal end with a call of `name(`?
fn ends_with_call(before: &str, name: &str) -> bool {
    before.strip_suffix(name).is_some_and(|head| {
        !head
            .chars()
            .last()
            .is_some_and(|c| c.is_alphanumeric() || c == '_')
    })
}

/// Literal classes: the key of `tr("…")`, the German / English format
/// string of `trf!(…)`, or something else.
#[derive(Debug, PartialEq)]
enum Kind {
    Tr,
    TrfGerman,
    TrfEnglish,
    Other,
}

fn classify(literals: &[Literal]) -> Vec<Kind> {
    let mut kinds: Vec<Kind> = Vec::with_capacity(literals.len());
    for literal in literals {
        let kind = if ends_with_call(&literal.before, "tr(") {
            Kind::Tr
        } else if ends_with_call(&literal.before, "trf!(") {
            Kind::TrfGerman
        } else if literal.before == "," && kinds.last() == Some(&Kind::TrfGerman) {
            Kind::TrfEnglish
        } else {
            Kind::Other
        };
        kinds.push(kind);
    }
    kinds
}

/// GUI sources (without the translation tables themselves and the test-only
/// `proprietary_tests/`).
fn sources() -> Vec<(PathBuf, String)> {
    fn walk(dir: &Path, out: &mut Vec<(PathBuf, String)>) {
        let mut entries: Vec<_> = std::fs::read_dir(dir).unwrap().flatten().collect();
        entries.sort_by_key(|e| e.path());
        for entry in entries {
            let path = entry.path();
            if path.is_dir() {
                if path
                    .file_name()
                    .is_some_and(|n| n != "i18n" && n != "proprietary_tests")
                {
                    walk(&path, out);
                }
            } else if path.extension().is_some_and(|e| e == "rs") {
                out.push((path.clone(), std::fs::read_to_string(&path).unwrap()));
            }
        }
    }
    let mut out = Vec::new();
    walk(&Path::new(env!("CARGO_MANIFEST_DIR")).join("src"), &mut out);
    out
}

/// Resolves the escapes `\"`, `\\`, `\n` of a literal text.
fn unescape(text: &str) -> String {
    let mut out = String::new();
    let mut chars = text.chars();
    while let Some(c) = chars.next() {
        if c == '\\' {
            match chars.next() {
                Some('n') => out.push('\n'),
                Some('t') => out.push('\t'),
                Some(other) => out.push(other),
                None => {}
            }
        } else {
            out.push(c);
        }
    }
    out
}

#[test]
fn tables_are_complete_and_unique() {
    let mut keys = HashSet::new();
    for table in TABLES {
        for (de, en) in table.iter() {
            assert!(!de.is_empty(), "empty German key");
            assert!(!en.trim().is_empty(), "no English text for {de:?}");
            assert!(keys.insert(*de), "duplicate key {de:?}");
            assert_eq!(
                de.trim_end() != *de,
                en.trim_end() != *en,
                "trailing whitespace differs: {de:?} / {en:?}"
            );
            assert_eq!(
                de.contains('\n'),
                en.contains('\n'),
                "line breaks differ: {de:?} / {en:?}"
            );
        }
    }
}

#[test]
fn every_tr_key_has_a_translation() {
    let mut missing = Vec::new();
    for (path, source) in sources() {
        let literals = literals(&source);
        let kinds = classify(&literals);
        for (literal, kind) in literals.iter().zip(&kinds) {
            if *kind == Kind::Tr && !english().contains_key(unescape(&literal.text).as_str()) {
                missing.push(format!(
                    "{}:{}: {:?}",
                    path.display(),
                    literal.line,
                    literal.text
                ));
            }
        }
    }
    assert!(
        missing.is_empty(),
        "tr() keys without translation:\n{}",
        missing.join("\n")
    );
}

#[test]
fn trf_has_both_format_strings() {
    for (path, source) in sources() {
        let literals = literals(&source);
        let kinds = classify(&literals);
        for (i, kind) in kinds.iter().enumerate() {
            if *kind == Kind::TrfGerman {
                assert_eq!(
                    kinds.get(i + 1),
                    Some(&Kind::TrfEnglish),
                    "{}:{}: trf! without English format string",
                    path.display(),
                    literals[i].line
                );
            }
        }
    }
}

/// Labels that come as `&'static str` from enums (core and GUI) and are
/// translated with `tr(label)` at the call site.
#[test]
fn enum_labels_have_translations() {
    use mulabit_core::input::deck::Group;
    use mulabit_core::project::build::ComponentKind;
    let mut labels: Vec<&str> = [
        Group::Geometry,
        Group::Aerodynamics,
        Group::Masses,
        Group::LoadCases,
        Group::Structure,
        Group::Other,
    ]
    .iter()
    .map(|g| g.label())
    .collect();
    {
        use mulabit_core::project::definition_edit::DefinitionKind;
        let kinds = [
            DefinitionKind::Frame,
            DefinitionKind::CripplingCurve,
            DefinitionKind::AlphaDistribution,
            DefinitionKind::FuselageSegment,
        ];
        labels.extend(
            kinds
                .iter()
                .chain(DefinitionKind::MANAGED)
                .chain(DefinitionKind::TABLE_ROWS)
                .map(|k| k.label()),
        );
    }
    labels.extend(mulabit_core::project::new_project::Template::ALL.map(|t| t.label()));
    // the input tables: titles, fields, forms and the choices of the schema
    // (a project with every component offers them all)
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../examples/legacy/LEGACY_PROJECT.json"
    );
    let project = std::fs::read_to_string(path).unwrap();
    let project = mulabit_core::project::from_json(&project).unwrap();
    let mut choices = Vec::new();
    {
        use mulabit_core::project::table_edit::{self, CgLimitsForm, FieldType, Table};
        labels.extend(CgLimitsForm::ALL.map(|f| f.label()));
        for table in Table::ALL {
            labels.push(table.label());
            for field in table_edit::fields(table) {
                labels.push(field.label);
                labels.extend(field.forms.iter().map(|form| form.label));
                let of_forms = field.forms.iter().flat_map(|form| form.fields);
                for part in std::iter::once(field).chain(of_forms) {
                    labels.push(part.label);
                    let info = table_edit::info(table, part.key).unwrap();
                    if let FieldType::Choice(keys) | FieldType::ChoiceList(keys) = &info.field_type
                    {
                        let offered = table_edit::choices(&project, table, part.key);
                        assert_eq!(offered.len(), keys.len(), "{}", part.key);
                        choices.extend(offered);
                    }
                }
            }
        }
    }
    labels.extend(choices.iter().map(|c| c.label.as_str()));
    labels.extend(
        [
            ComponentKind::Wing,
            ComponentKind::HorizontalTail,
            ComponentKind::VerticalTail,
            ComponentKind::FuselageSegment,
        ]
        .iter()
        .map(|k| k.label()),
    );
    for margin in [
        mulabit_core::strength::MarginKind::Rf,
        mulabit_core::strength::MarginKind::Mos,
    ] {
        labels.extend(crate::section::Overlay::ALL.map(|o| o.label(margin)));
    }
    {
        use mulabit_core::project::HorizontalSurfaceRole;
        for role in [
            HorizontalSurfaceRole::Tail,
            HorizontalSurfaceRole::Canard,
            HorizontalSurfaceRole::VTail,
        ] {
            labels.extend([role.label(), role.control_surface_label()]);
        }
    }
    {
        use mulabit_core::project::regulation::cs23_controls::SurfaceKindCode;
        use mulabit_core::project::ParentComponent;
        labels.extend(
            [
                SurfaceKindCode::Flap,
                SurfaceKindCode::Aileron,
                SurfaceKindCode::Elevator,
                SurfaceKindCode::Rudder,
                SurfaceKindCode::Ruddervator,
            ]
            .iter()
            .map(|k| k.label()),
        );
        labels.extend(
            [
                ParentComponent::Wing,
                ParentComponent::HorizontalTail,
                ParentComponent::VerticalTail,
            ]
            .iter()
            .map(|p| p.label()),
        );
        {
            use mulabit_core::project::layup::Construction;
            use mulabit_core::project::FramePurpose;
            labels.extend([Construction::Sandwich, Construction::SolidLaminate].map(|c| c.label()));
            {
                use mulabit_core::project::optimizer::Governing;
                labels.extend(
                    [
                        Governing::Strength,
                        Governing::Buckling,
                        Governing::Stiffness,
                        Governing::Manufacturing,
                        Governing::Bounds,
                        Governing::Fixed,
                    ]
                    .map(|g| g.label()),
                );
            }
            labels.extend(
                [
                    FramePurpose::Firewall,
                    FramePurpose::EngineMount,
                    FramePurpose::SparAttachment,
                    FramePurpose::Gear,
                    FramePurpose::TailAttachment,
                    FramePurpose::Other,
                ]
                .map(|p| p.label()),
            );
        }
        {
            use mulabit_core::project::library::{
                EntryKind, Fibre, WoodProduct, WoodValueBasis, ZoneKind,
            };
            use mulabit_core::project::PlyForm;
            labels.extend(Fibre::ALL.map(|f| f.label()));
            labels.extend(ZoneKind::ALL.map(|z| z.label()));
            labels.extend(
                [
                    EntryKind::Ply,
                    EntryKind::Core,
                    EntryKind::Stack,
                    EntryKind::WoodData,
                ]
                .map(|k| k.label()),
            );
            labels.extend(PlyForm::ALL.map(|f| f.label()));
            labels.extend([WoodProduct::SolidWood, WoodProduct::Plywood].map(|p| p.label()));
            labels.extend(
                [
                    WoodValueBasis::CalculationValue,
                    WoodValueBasis::RegulationMinimum,
                ]
                .map(|b| b.label()),
            );
        }
        // section-station reasons of the core
        labels.extend([
            "Scharnier",
            "Scharnier innen",
            "Scharnier Mitte",
            "Scharnier außen",
            "Schiene",
            "Schiene innen",
            "Schiene Mitte",
            "Schiene außen",
            "Antrieb",
            "max. Feldmoment",
        ]);
    }
    labels.retain(|label| !english().contains_key(label));
    labels.sort_unstable();
    labels.dedup();
    assert!(labels.is_empty(), "no translation for {labels:?}");
}

/// German words that mark a literal as a user-visible German text.
const GERMAN_WORDS: &[&str] = &[
    "und",
    "oder",
    "der",
    "die",
    "das",
    "den",
    "dem",
    "des",
    "nicht",
    "kein",
    "keine",
    "mit",
    "bei",
    "von",
    "aus",
    "ein",
    "eine",
    "einer",
    "nach",
    "oben",
    "unten",
    "links",
    "rechts",
    "vorn",
    "hinten",
    "nur",
    "noch",
    "alle",
    "ist",
    "sind",
    "wird",
    "zum",
    "zur",
    "im",
    "am",
    "Klick",
    "Lastfall",
    "Lastfalls",
    "Flügel",
    "Rumpf",
    "Werkstoff",
    "Werkstoffe",
    "Laminat",
    "Laminate",
    "Holm",
    "Steg",
    "Stege",
    "Gurt",
    "Schale",
    "Schalen",
    "Querschnitt",
    "Grundriss",
    "Massen",
    "Fehler",
    "Warnung",
    "Hinweis",
    "Hinweise",
    "Datei",
    "Zeile",
    "Karte",
    "Karten",
    "Spannung",
    "Spannungen",
    "Ausgabe",
    "Eingabe",
    "Stelle",
    "Bauteil",
    "Bauteile",
    "Wurzel",
    "Spitze",
    "Vorderkante",
    "Hinterkante",
    "Verteilung",
    "Verteilungen",
    "Dicke",
    "Breite",
    "Tiefe",
    "Ruder",
    "Klappe",
    "Neutralpunkt",
    "Schwerpunkt",
    "Lasten",
    "Summe",
    "gesamt",
    "Wert",
    "Werte",
    "leer",
    "Bereich",
    "Punkt",
    "Achse",
    "Stationen",
    "Fall",
    "Länge",
    "Fläche",
    "Kraft",
    "Speichern",
    "Laden",
    "laden",
    "anzeigen",
    "Anzeige",
    "Neu",
    "Beenden",
    "Abbrechen",
    "Verwerfen",
    "Referenz",
    "Parameter",
    "Einheiten",
    "Sprache",
    "Rohtext",
    "Kartenliste",
    "Vergleich",
    "Übersicht",
    "Schnittlasten",
    "Lastfälle",
    "Aerodynamik",
    "Seitenansicht",
    "Draufsicht",
    "Vorderansicht",
    "Höhenleitwerk",
    "Seitenleitwerk",
    "Querruder",
    "Landeklappe",
    "Bugrad",
    "Hauptfahrwerk",
    "Segment",
    "Segmente",
    "Deck",
    "öffnen",
    "Öffnen",
    "berechnet",
    "Berechnung",
    "bereit",
    "rechnet",
    "Kern",
    "Vorschau",
    "Zustand",
    "Ende",
    "Anfang",
    "Skalierung",
    "Farbe",
    "Legende",
    "Mittelwert",
    "Zug",
    "Druck",
    "Schub",
    "Biegung",
    "Torsion",
    "Gewicht",
    "Ballast",
    "Kraftstoff",
    "Tank",
    "Profil",
    "Auftrieb",
    "Abwind",
    "Geschwindigkeit",
    "Höhe",
    "Dichte",
];

/// German-looking literals that are not user-visible GUI texts
/// (`file: literal`).
const NOT_GUI_TEXT: &[&str] = &[];

fn looks_german(text: &str) -> bool {
    if text.chars().any(|c| "äöüÄÖÜß".contains(c)) {
        return true;
    }
    text.split(|c: char| !c.is_alphanumeric())
        .any(|word| GERMAN_WORDS.contains(&word))
}

/// Source scan: German-looking string literals must go through `tr` or
/// `trf!` (exceptions listed in [`NOT_GUI_TEXT`]).
#[test]
fn no_untranslated_german_literals() {
    let mut found = Vec::new();
    for (path, source) in sources() {
        let file = path.file_name().unwrap().to_string_lossy().into_owned();
        let literals = literals(&source);
        let kinds = classify(&literals);
        for (literal, kind) in literals.iter().zip(&kinds) {
            if *kind != Kind::Other || !looks_german(&literal.text) {
                continue;
            }
            // serde names and plot / widget ids are not shown
            if literal.before.ends_with("rename=")
                || literal.before.ends_with("id_salt(")
                || literal.before.ends_with("Id::new(")
                || literal.before.ends_with("Plot::new(")
                || literal.before.ends_with("Grid::new(")
                || literal.before.ends_with("Id::unique(")
                || literal.before.ends_with("TableBuilder::new(")
            {
                continue;
            }
            let entry = format!("{file}: {}", literal.text);
            if NOT_GUI_TEXT.contains(&entry.as_str()) {
                continue;
            }
            found.push(format!(
                "{}:{}: {:?}",
                path.display(),
                literal.line,
                literal.text
            ));
        }
    }
    assert!(
        found.is_empty(),
        "{} German literals outside tr()/trf!():\n{}",
        found.len(),
        found.join("\n")
    );
}

#[test]
fn lookup_and_fallback() {
    assert_eq!(tr_in(Lang::De, "Grundriss"), "Grundriss");
    assert_eq!(tr_in(Lang::En, "Grundriss"), "Planform");
    assert_eq!(tr_in(Lang::En, "kein Eintrag xyz"), "kein Eintrag xyz");
}

#[test]
fn scanner_classifies_literals() {
    let source = r#"
        let a = tr("Grundriss"); // "Kommentar"
        let b = trf!("x = {x} für", "x = {x} for", x = 1);
        let c = '"'; let d = format!("roh {}", 'ü');
        let e = r"raw";
    "#;
    let literals = literals(source);
    let texts: Vec<&str> = literals.iter().map(|l| l.text.as_str()).collect();
    assert_eq!(
        texts,
        ["Grundriss", "x = {x} für", "x = {x} for", "roh {}", "raw"]
    );
    assert_eq!(
        classify(&literals),
        [
            Kind::Tr,
            Kind::TrfGerman,
            Kind::TrfEnglish,
            Kind::Other,
            Kind::Other
        ]
    );
}

/// Every special character of the GUI texts is in the fonts of the program
/// (a missing one is drawn as an empty box).
#[test]
fn fonts_contain_every_character() {
    fn collect(dir: &std::path::Path, found: &mut std::collections::BTreeMap<char, String>) {
        for entry in std::fs::read_dir(dir).unwrap() {
            let path = entry.unwrap().path();
            if path.is_dir() {
                collect(&path, found);
            } else if path.extension().is_some_and(|e| e == "rs") {
                let text = std::fs::read_to_string(&path).unwrap();
                for line in text.lines() {
                    let line = line.trim_start();
                    if line.starts_with("//") {
                        continue;
                    }
                    for c in line.chars().filter(|c| !c.is_ascii()) {
                        found.entry(c).or_insert_with(|| path.display().to_string());
                    }
                }
            }
        }
    }
    let mut found = Default::default();
    let source = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src");
    collect(&source, &mut found);
    let ctx = egui::Context::default();
    ctx.set_fonts(crate::views::fonts());
    ctx.run_ui(Default::default(), |_| {})
        .textures_delta
        .clear();
    let font = egui::FontId::proportional(12.0);
    let missing: Vec<_> = found
        .iter()
        .filter(|(c, _)| !ctx.fonts_mut(|f| f.has_glyph(&font, **c)))
        .collect();
    assert!(missing.is_empty(), "not in the fonts: {missing:?}");
}
