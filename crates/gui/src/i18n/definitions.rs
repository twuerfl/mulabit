//! Translation table (German key, English text): named definitions of the
//! project, the places that use them and the question for the scope of a
//! change.

pub const TABLE: &[(&str, &str)] = &[
    ("Fensterstege", "Window posts"),
    ("Druckspant vorn", "Forward pressure bulkhead"),
    ("Druckspant hinten", "Aft pressure bulkhead"),
    ("Definitionen", "Definitions"),
    ("Crippling-Kurve", "Crippling curve"),
    ("Massenposten", "Mass item"),
    ("Geschwindigkeit", "Speed"),
    ("Lastvielfaches", "Load factor"),
    ("Alpha-Verteilung", "Alpha distribution"),
    ("Rumpfsegment", "Fuselage segment"),
    ("Außer hier auch:", "Besides here also:"),
    (
        "Für welche Stellen gilt die Änderung?",
        "Which places does the change apply to?",
    ),
    ("nur hier", "only here"),
    (
        "Diese Stelle bekommt eine Kopie der Definition, nur die Kopie ändert sich.",
        "This place gets a copy of the definition; only the copy changes.",
    ),
    (
        "Die Antwort gilt, solange dieselbe Stelle gewählt bleibt.",
        "The answer holds while the same place stays selected.",
    ),
    (
        "Dicke über y: im Lagenaufbau der Zone",
        "Thickness over y: in the lay-up of the zone",
    ),
    ("Der Name fehlt.", "The name is missing."),
    ("hier nicht änderbar", "not editable here"),
    ("Kopieren", "Copy"),
    ("Löschen", "Delete"),
    ("Umbenennen", "Rename"),
    (
        "Alle Verweise auf den Namen folgen.",
        "All references to the name follow.",
    ),
    (
        "Der Optimierer kann jeden Kern des Projekts wählen, auch die Kopie.",
        "The optimizer can choose every core of the project, also the copy.",
    ),
    ("verwendet", "used"),
    ("nicht verwendet", "not used"),
    ("Neuer Stapel", "New stack"),
    (
        "eine Lage aus einem Werkstoff, den das Projekt schon hat",
        "one ply of a material the project already has",
    ),
    (
        "Das Projekt hat keinen Lagenwerkstoff.",
        "The project has no ply material.",
    ),
    (
        "Aus der Werkstoffbibliothek …",
        "From the material library …",
    ),
    (
        "Zur Seite „Werkstoffbibliothek“: Einträge übernehmen",
        "To the page “Material library”: add entries",
    ),
    (
        "Werte: Datensätze und Umgebungen",
        "Values: data sets and environments",
    ),
    (
        "Zur Seite, auf der die Kennwerte bearbeitet werden",
        "To the page where the properties are edited",
    ),
    (
        "Definition anklicken: Verwendung und Inhalt",
        "Click a definition to see its uses and content",
    ),
    ("Rumpfquerschnitt", "Fuselage cross section"),
    ("Gurt- oder Spantprofil", "Cap or frame profile"),
];
