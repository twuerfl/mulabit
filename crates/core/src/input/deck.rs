//! Card model with line references (for display, navigation, plausibility
//! checks and lossless write-back). The computation runs through the
//! dispatcher ([`crate::aero::cards`]); this model does not change any numerics.
//!
//! Rules as in the DLFF reader ([`crate::input::dlff`]):
//! * card name in columns 1-4; a line with `C` in column 1 is a comment,
//!   blank lines are skipped;
//! * if the last word of a line is an `F` word, DLFF continues in column 1
//!   of the next line -- even if that line starts with `C` (case
//!   of a regression deck: `CLADA ... F` becomes continuation data);
//! * lines starting with a blank/digit/sign/point belong to the current
//!   card.
//!
//! The numbers of a card are read by [`Card::sets`] with the real
//! [`DlffReader`] (same word semantics as the dispatcher); the start column
//! of the first set comes from [`crate::aero::cards::first_data_column`].
//!
//! Lossless: [`Deck::write`] returns the original text; changed cards are
//! replaced line by line by [`Deck::replace_card`], everything else is kept
//! byte for byte.

use crate::encoding::encode_cp850_lossy;
use crate::input::dlff::{DiagKind, Diagnostic, DlffReader, Severity};

/// Card names known to the core: the card table of the original
/// dispatcher, the comment card `LEER` and the point-load extensions
/// `PKTL` and `RUPL` (docs/CARDS.md).
pub const KNOWN_CARDS: [&str; 26] = [
    "UMR", "ALS", "ALA", "MLTH", "ENDE", "PROF", "SCHI", "SCHA", "STEG", "EINT", "STRT", "LADA",
    "LAST", "UMRA", "LIVT", "BALL", "LFS", "LAKO", "RUMP", "ABW", "LSTB", "RULA", "BIEG", "LEER",
    "PKTL", "RUPL",
];

/// Topic group of a card (navigation of the GUI input view). The serde
/// names are the former German variant names (persisted GUI state).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum Group {
    #[serde(rename = "Geometrie")]
    Geometry,
    #[serde(rename = "Aerodynamik")]
    Aerodynamics,
    #[serde(rename = "Massen")]
    Masses,
    #[serde(rename = "Lastfaelle")]
    LoadCases,
    #[serde(rename = "Struktur")]
    Structure,
    #[serde(rename = "Sonstige")]
    Other,
}

impl Group {
    /// All groups in the display order of the GUI.
    pub const ALL: [Group; 6] = [
        Group::Geometry,
        Group::Aerodynamics,
        Group::Masses,
        Group::LoadCases,
        Group::Structure,
        Group::Other,
    ];

    /// GUI label (German, user-visible).
    pub fn label(self) -> &'static str {
        match self {
            Group::Geometry => "Geometrie",
            Group::Aerodynamics => "Aerodynamik",
            Group::Masses => "Massen",
            Group::LoadCases => "Lastfälle",
            Group::Structure => "Struktur",
            Group::Other => "Sonstige",
        }
    }

    /// Group of a card name.
    pub fn of(name: &str) -> Group {
        match name {
            "UMR" | "UMRA" => Group::Geometry,
            "ALS" | "ALA" | "MLTH" => Group::Aerodynamics,
            "LADA" | "BALL" => Group::Masses,
            "LAST" | "LAKO" | "LFS" | "PKTL" => Group::LoadCases,
            "PROF" | "SCHI" | "SCHA" | "STEG" | "EINT" | "LIVT" | "STRT" => Group::Structure,
            _ => Group::Other,
        }
    }
}

/// Kind of a physical line.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LineKind {
    Blank,
    Comment,
    /// card line (name in columns 1-4)
    CardStart,
    /// data/continuation of the current card
    Data,
    /// starts with `C`, but is read as continuation because of a preceding `F`
    CommentAsData,
    /// data before the first card (ignored by the core)
    Orphan,
}

/// A card with its lines.
#[derive(Clone, Debug)]
pub struct Card {
    /// card name (trimmed, e.g. "UMR")
    pub name: String,
    /// 0-based first line
    pub line: usize,
    /// 0-based lines of the card (card line + continuations; without pure
    /// comment lines, which DLFF skips)
    pub lines: Vec<usize>,
    /// text of the card (lines in `lines`, with `\n`)
    pub text: String,
}

impl Card {
    /// Is the card name known to the core?
    pub fn is_known(&self) -> bool {
        KNOWN_CARDS.contains(&self.name.as_str())
    }

    /// Topic group of the card.
    pub fn group(&self) -> Group {
        Group::of(&self.name)
    }

    /// Start column of the first data set (as the handler in the dispatcher).
    pub fn first_data_column(&self) -> usize {
        crate::aero::cards::first_data_column(&self.name)
    }

    /// DLFF sets of the card (at most `max_sets`), read with the core
    /// reader. Further sets only while the card is not finished.
    pub fn sets(&self, max_sets: usize) -> Vec<Vec<f64>> {
        let mut reader = DlffReader::from_bytes(encode_cp850_lossy(&self.text));
        let mut out = Vec::new();
        if reader.next_card().is_none() {
            return out;
        }
        let mut words = vec![0.0f64; SET_BUFFER_WORDS];
        let mut column = self.first_data_column();
        while out.len() < max_sets {
            if !out.is_empty() && reader.at_card_end() {
                break;
            }
            let count = reader.read_set(column, &mut words, SET_BUFFER_WORDS);
            out.push(words[..count].to_vec());
            column = 1;
            if reader.eof {
                break;
            }
        }
        out
    }

    /// Text in columns 5-30 (title of the LAST card, name of the UMR card).
    pub fn title(&self) -> String {
        let first = self.text.lines().next().unwrap_or("");
        first
            .chars()
            .skip(4)
            .take(26)
            .collect::<String>()
            .trim()
            .to_owned()
    }
}

/// Word buffer size used by [`Card::sets`] [-] (GUI card preview): sets
/// longer than this keep counting words but only the first values are
/// stored; the set itself ends at [`crate::input::dlff::MAX_WORDS_PER_SET`].
/// Chosen by the port for the preview, which shows no card with longer
/// sets; raising it to `MAX_WORDS_PER_SET` would only store more words.
const SET_BUFFER_WORDS: usize = 256;

/// Segmented raw text.
#[derive(Clone, Debug, Default)]
pub struct Deck {
    /// kind of every physical line (0-based)
    pub line_kinds: Vec<LineKind>,
    pub cards: Vec<Card>,
    /// original lines (without line end)
    pub lines: Vec<String>,
}

/// Does the line end with a continuation word (word with `F`, otherwise
/// only number characters)?
fn ends_with_continuation_word(line: &str) -> bool {
    let Some(last) = line.split([' ', ',']).rfind(|w| !w.is_empty()) else {
        return false;
    };
    last.contains('F')
        && last.chars().all(|c| {
            c == 'F' || c.is_ascii_digit() || matches!(c, '.' | '+' | '-' | 'E' | 'D' | 'e' | 'd')
        })
}

/// Can a card name start with this character (letter except `C`)?
fn is_card_start_char(c: char) -> bool {
    c.is_ascii_alphabetic() && c != 'C'
}

impl Deck {
    /// Segment a text into lines and cards.
    pub fn parse(text: &str) -> Deck {
        let mut line_kinds = Vec::new();
        let mut cards: Vec<Card> = Vec::new();
        let mut raw = Vec::new();
        let mut continuation = false;
        for (i, line) in text.split('\n').enumerate() {
            let line = line.strip_suffix('\r').unwrap_or(line);
            raw.push(line.to_owned());
            let first = line.chars().next();
            let kind = if continuation {
                if first == Some('C') {
                    LineKind::CommentAsData
                } else if line.trim().is_empty() {
                    // DLFF skips blank lines at the start of a set
                    LineKind::Blank
                } else {
                    LineKind::Data
                }
            } else if line.trim().is_empty() {
                LineKind::Blank
            } else if first == Some('C') {
                LineKind::Comment
            } else if first.is_some_and(is_card_start_char) {
                LineKind::CardStart
            } else if cards.is_empty() {
                LineKind::Orphan
            } else {
                LineKind::Data
            };
            match kind {
                LineKind::CardStart => {
                    let name: String = line.chars().take(4).collect::<String>().trim().to_owned();
                    cards.push(Card {
                        name,
                        line: i,
                        lines: vec![i],
                        text: format!("{line}\n"),
                    });
                }
                LineKind::Data | LineKind::CommentAsData => {
                    if let Some(card) = cards.last_mut() {
                        card.lines.push(i);
                        card.text.push_str(line);
                        card.text.push('\n');
                    }
                }
                _ => {}
            }
            if kind != LineKind::Blank {
                continuation = matches!(
                    kind,
                    LineKind::CardStart | LineKind::Data | LineKind::CommentAsData
                ) && ends_with_continuation_word(line);
            }
            line_kinds.push(kind);
        }
        Deck {
            line_kinds,
            cards,
            lines: raw,
        }
    }

    /// Write the text back (LF; unchanged == input without CR).
    pub fn write(&self) -> String {
        self.lines.join("\n")
    }

    /// Replace the lines of card `idx` (first to last, including comments
    /// in between) by `text` and segment again.
    pub fn replace_card(&mut self, idx: usize, text: &str) {
        let Some(card) = self.cards.get(idx) else {
            return;
        };
        let (first_line, last_line) = (card.line, *card.lines.last().unwrap_or(&card.line));
        let mut lines = self.lines[..first_line].to_vec();
        lines.extend(text.trim_end_matches('\n').split('\n').map(str::to_owned));
        lines.extend_from_slice(&self.lines[last_line + 1..]);
        *self = Deck::parse(&lines.join("\n"));
    }

    /// All cards with the given name.
    pub fn cards_named<'a>(&'a self, name: &'a str) -> impl Iterator<Item = &'a Card> + 'a {
        self.cards.iter().filter(move |c| c.name == name)
    }

    /// Nearest comment directly before line `line` (blank lines in between
    /// are skipped; without the leading `C`); empty if there is none or it
    /// contains no letter/digit. Used as description of a card.
    pub fn comment_before(&self, line: usize) -> String {
        let mut i = line;
        while i > 0 {
            i -= 1;
            match self.line_kinds.get(i) {
                Some(LineKind::Comment) => {
                    let text = self.lines[i].get(1..).unwrap_or("").trim();
                    if text.chars().any(|c| c.is_alphanumeric()) {
                        return text.to_owned();
                    }
                }
                Some(LineKind::Blank) => {}
                _ => break,
            }
        }
        String::new()
    }

    /// First card with the given name.
    pub fn first_card(&self, name: &str) -> Option<&Card> {
        self.cards.iter().find(|c| c.name == name)
    }
}

/// Segment a text and check its structure: data before the first card,
/// unknown card names, `C` lines as continuation (1-based lines).
pub fn parse(text: &str) -> (Deck, Vec<Diagnostic>) {
    let deck = Deck::parse(text);
    let mut diagnostics = Vec::new();
    let mut push = |line: usize, severity, kind, message: String| {
        diagnostics.push(Diagnostic {
            line: Some(line + 1),
            severity,
            kind,
            message,
        })
    };
    for (i, line_kind) in deck.line_kinds.iter().enumerate() {
        match line_kind {
            LineKind::Orphan => push(
                i,
                Severity::Warning,
                DiagKind::WrongLine,
                "Daten vor der ersten Karte (werden ignoriert)".into(),
            ),
            LineKind::CommentAsData => push(
                i,
                Severity::Warning,
                DiagKind::CommentAsContinuation,
                "Zeile mit 'C' nach 'F'-Fortsetzung wird als Daten gelesen".into(),
            ),
            _ => {}
        }
    }
    for card in &deck.cards {
        if !card.is_known() {
            push(
                card.line,
                Severity::Warning,
                DiagKind::WrongLine,
                format!("unbekannte Karte '{}'", card.name),
            );
        }
    }
    diagnostics.sort_by_key(|diagnostic| diagnostic.line);
    (deck, diagnostics)
}

/// Planform figures from the first UMR card (set 1: (y, chord) pairs).
#[derive(Clone, Debug, PartialEq)]
pub struct UmrSummary {
    /// half span b/2 [m] (last y of set 1)
    pub half_span_m: f64,
    /// wing area S of both halves [m^2]
    pub area_m2: f64,
    /// aspect ratio Lambda = b^2/S [-]
    pub aspect_ratio: f64,
    /// number of (y, chord) points
    pub point_count: usize,
}

/// As the UMR handler of the dispatcher: b/2 = last y, S = 2 * trapezoidal
/// integral of the chord c(y), Lambda = (2 b/2)^2 / S.
pub fn umr_summary(deck: &Deck) -> Option<UmrSummary> {
    let umr = deck.first_card("UMR")?;
    let sets = umr.sets(1);
    let chord_set = sets.first()?;
    let point_count = chord_set.len() / 2;
    if point_count == 0 {
        return None;
    }
    let mut area_m2 = 0.0;
    for i in 0..point_count - 1 {
        area_m2 += 0.5
            * (chord_set[2 * i + 1] + chord_set[2 * i + 3])
            * (chord_set[2 * i + 2] - chord_set[2 * i]);
    }
    area_m2 *= 2.0;
    let half_span_m = chord_set[2 * (point_count - 1)];
    let aspect_ratio = if area_m2 > 0.0 {
        (2.0 * half_span_m).powi(2) / area_m2
    } else {
        0.0
    };
    Some(UmrSummary {
        half_span_m,
        area_m2,
        aspect_ratio,
        point_count,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn segmentation_basic() {
        let text = "C Kopf\nUMR TEST            0 1.4 0.6 1.4 5.0 0.8 0.0  F\n0 0 0.6 0 5.0 0.2 0  -0.02\nC\nALS 0 0 5.0 0 0.02\nMLTH 3.0\n";
        let deck = Deck::parse(text);
        let names: Vec<&str> = deck.cards.iter().map(|c| c.name.as_str()).collect();
        assert_eq!(names, ["UMR", "ALS", "MLTH"]);
        assert_eq!(deck.cards[0].lines, vec![1, 2]);
        assert_eq!(deck.line_kinds[3], LineKind::Comment);
        let sets = deck.cards[0].sets(3);
        assert_eq!(sets[0], vec![0.0, 1.4, 0.6, 1.4, 5.0, 0.8, 0.0]);
        assert_eq!(sets[1], vec![0.0, 0.0, 0.6, 0.0, 5.0, 0.2, 0.0]);
        assert_eq!(sets[2], vec![-0.02]);
        let summary = umr_summary(&deck).unwrap();
        assert_eq!(summary.half_span_m, 5.0);
        assert!((summary.area_m2 - 2.0 * (0.6 * 1.4 + 0.5 * (1.4 + 0.8) * 4.4)).abs() < 1e-12);
    }

    #[test]
    fn comment_after_f_is_data() {
        let text = "LADA 1200 900 F\nCLADA 1300 1100 F\n0 0.4\n";
        let deck = Deck::parse(text);
        assert_eq!(deck.line_kinds[1], LineKind::CommentAsData);
        assert_eq!(deck.cards.len(), 1);
        assert_eq!(deck.cards[0].lines, vec![0, 1, 2]);
    }

    #[test]
    fn last_title_with_f_is_not_continuation() {
        let text = "LAST 01V POS ABFANGEN vA      03.80 250.00 2 1  1\nLAST 02 x 1\n";
        let deck = Deck::parse(text);
        assert_eq!(deck.cards.len(), 2);
        assert_eq!(deck.cards[0].title(), "01V POS ABFANGEN vA");
        assert_eq!(deck.cards[0].sets(1)[0], vec![3.8, 250.0, 2.0, 1.0]);
    }

    #[test]
    fn write_lossless_and_replace() {
        let text = "C Kopf\nUMR G 1         0 2 1 6 1 F\n0 0 6 0\n  \nMLTH 3\nXYZ 1\n";
        let (deck, diags) = parse(text);
        assert_eq!(deck.write(), text);
        assert_eq!(diags.len(), 1);
        assert_eq!(diags[0].line, Some(6));
        let mut deck2 = deck.clone();
        deck2.replace_card(1, "MLTH 2.5\n");
        assert_eq!(deck2.write(), text.replace("MLTH 3", "MLTH 2.5"));
    }

    #[test]
    fn groups() {
        assert_eq!(Group::of("UMRA"), Group::Geometry);
        assert_eq!(Group::of("MLTH"), Group::Aerodynamics);
        assert_eq!(Group::of("BALL"), Group::Masses);
        assert_eq!(Group::of("LFS"), Group::LoadCases);
        assert_eq!(Group::of("STRT"), Group::Structure);
        assert_eq!(Group::of("ENDE"), Group::Other);
    }
}

#[cfg(all(test, proprietary_tests))]
#[path = "../proprietary_tests/deck.rs"]
mod proprietary_tests;
