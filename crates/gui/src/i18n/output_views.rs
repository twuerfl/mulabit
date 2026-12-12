//! Translation table (German key, English text): output views (overview,
//! distributions, load case tables, V-n, comparison) and parameters.

pub const TABLE: &[(&str, &str)] = &[
    // parameters
    ("fest vorgegeben", "fixed"),
    (
        "Einheiten und Herkunft: docs/PARAMETERS.md. Ändern über eine TOML-Datei.",
        "Units and origin: docs/PARAMETERS.md. Change via a TOML file.",
    ),
    (
        "\nMoS = RF − 1 (ebenso MoS_σ, MoS_τ).",
        "\nMoS = RF − 1 (likewise MoS_σ, MoS_τ).",
    ),
    // overview
    (
        "Lastfälle (Wurzelwerte, sichere Lasten)",
        "Load cases (root values, limit loads)",
    ),
    (
        "keine Lastfälle mit N = 1 abgelegt",
        "no load cases with N = 1 stored",
    ),
    // load case tables
    ("Tabelle kopieren (TSV)", "Copy table (TSV)"),
    ("→ zur Eingabezeile", "→ to the input line"),
    // distributions
    (
        "Keine Verteilungen (MLTH-Karte fehlt oder Rechnung läuft).",
        "No distributions (MLTH card missing or computation running).",
    ),
    // V-n
    (
        "Keine gerechneten Lastfälle mit V > 0 (LAST-Karten, Rechnung).",
        "No computed load cases with V > 0 (LAST cards, computation).",
    ),
    (
        "Keine LFS-Karte: Hüllkurve nicht verfügbar, Rahmen aus n_max/n_min der Fälle.",
        "No LFS card: envelope not available, frame from n_max/n_min of the cases.",
    ),
    ("n_max (Fälle)", "n_max (cases)"),
    ("n_min (Fälle)", "n_min (cases)"),
    // comparison
    ("Referenz-Listing laden…", "Load reference listing…"),
    (
        "kein Listing geladen (.L/.ERG des Originalprogramms)",
        "no listing loaded (.L/.ERG of the original program)",
    ),
    ("Listing-Titel", "Listing title"),
    ("Größe:", "Quantity:"),
    ("Ist (Rechnung)", "Computed"),
    ("Soll (Listing)", "Reference (listing)"),
    ("innerhalb Druckrundung", "within print rounding"),
    ("außerhalb Druckrundung", "outside print rounding"),
    ("± Toleranz", "± tolerance"),
];
