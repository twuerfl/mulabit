//! dlff -- free-format card reader (re-implementation of the DLFF routine of
//! the original MULABIT program). The word/set semantics follow the original reader exactly,
//! see [`DlffReader::read_set_signed`].
//!
//! Format (from Eppler's documentation): a WORD looks like a number in
//! FORTRAN F format (-.368, 3.98765; the trailing point of an integer may be
//! omitted). Words are separated by a comma OR a blank. A SET ends when the
//! last word is followed by 'comma,blank' or 'blank,blank' (a double
//! separator). If a word contains the character 'F', DLFF continues reading
//! in column 1 of the next line. The card name is in columns 1-4.
//!
//! Line semantics as gfortran `read(u,'(A)') line` with `character(256)`:
//! records end at '\n', a trailing '\r' (CRLF) is removed, the line is
//! truncated to 256 bytes or padded with blanks; `len_trim` only strips
//! blanks. Everything is byte oriented (the .dat files are CP437/Latin-1).

use std::path::Path;

/// Line buffer length [bytes], chosen by the port: longer lines are
/// truncated, shorter ones padded with blanks. Larger than
/// [`CARD_COLUMNS`] so the input echo and comment lines keep text beyond
/// column 80; a smaller value would cut long comment lines in the echo.
pub const LINE_BUFFER_LEN: usize = 256;

/// Card columns seen by the original reader [columns]: the card is read
/// with `READ(...,'(A80)')`, so DLFF only sees columns 1..80 (punched-card
/// width). A word reaching column 81
/// ends there.
pub const CARD_COLUMNS: usize = 80;

/// A set ends after this many words [-]: size of the shared DLFF buffer of
/// the original (X(1..300)). The
/// longest card sets (PROF, RUMP contours) stay below it.
pub const MAX_WORDS_PER_SET: usize = 300;

/// Severity of a [`Diagnostic`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Severity {
    /// harmless (e.g. a blank line the original prints as `WRONG LINE`)
    Info,
    /// input is processed differently from what was probably intended
    Warning,
    /// card/set rejected (error message of the original)
    Error,
}

/// Kind of a [`Diagnostic`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DiagKind {
    /// A line with `C` in column 1 was read as a continuation line (after
    /// `F`), i.e. NOT treated as a comment (the original reader reads the
    /// next line without checking for a comment).
    CommentAsContinuation,
    /// Original reader: character outside `0123456789.,+-F ` ->
    /// `DLFF ERROR IN LINE`, the set ends with a negative word count.
    InvalidCharacter,
    /// Dispatcher: unknown card name (`WRONG LINE`).
    WrongLine,
    /// Card rejected by its handler (`WRONG LINE`), e.g. ALS after ALA.
    CardRejected,
    /// Card read, but not implemented in the Rust port.
    NotImplemented,
    /// other message of the original (LADA/UMR/LAKO error texts)
    Message,
    /// A set was ended by a double separator and the card handler read no
    /// further set, but the rest of the line still holds numbers: they are
    /// silently ignored by the original (typical typo: two blanks inside a
    /// data set).
    IgnoredNumbers,
}

/// Diagnostic with a line reference (1-based physical line number of the
/// file).
#[derive(Clone, Debug, PartialEq)]
pub struct Diagnostic {
    pub line: Option<usize>,
    pub severity: Severity,
    pub kind: DiagKind,
    pub message: String,
}

/// State of the card reader: current line + cursor (1-based like Fortran).
pub struct DlffReader {
    data: Vec<u8>,
    /// byte offset of the next physical line in `data`
    offset: usize,
    /// current line, padded with blanks to [`LINE_BUFFER_LEN`]
    pub line: [u8; LINE_BUFFER_LEN],
    /// used length of the current line (len_trim)
    pub line_len: usize,
    /// cursor (next character to read, 1-based column)
    pub cursor: usize,
    /// is the line in the buffer valid?
    pub has_line: bool,
    /// end of file reached
    pub eof: bool,
    /// 1-based number of the current physical line (0 = none yet)
    pub line_number: usize,
    /// collected diagnostics (reader + card handlers)
    pub diagnostics: Vec<Diagnostic>,
    /// the last set was aborted by an invalid character (original: negative
    /// word count)
    set_aborted: bool,
    /// the last set on the current line ended at a double separator; cursor
    /// column behind it (checked for unread numbers when the line is left)
    set_end_column: Option<usize>,
}

impl DlffReader {
    /// Reader on a byte buffer (file content).
    pub fn from_bytes(data: Vec<u8>) -> Self {
        DlffReader {
            data,
            offset: 0,
            line: [b' '; LINE_BUFFER_LEN],
            line_len: 0,
            cursor: 1,
            has_line: false,
            eof: false,
            line_number: 0,
            diagnostics: Vec::new(),
            set_aborted: false,
            set_end_column: None,
        }
    }

    /// Was the last set aborted by an invalid character (original: word
    /// count returned negative)?
    pub fn last_set_failed(&self) -> bool {
        self.set_aborted
    }

    /// Append a diagnostic for the current line.
    pub fn add_diagnostic(&mut self, severity: Severity, kind: DiagKind, message: String) {
        let line = if self.line_number > 0 {
            Some(self.line_number)
        } else {
            None
        };
        self.diagnostics.push(Diagnostic {
            line,
            severity,
            kind,
            message,
        });
    }

    /// Current line as text (Latin-1, right-trimmed) for messages.
    pub fn line_text(&self) -> String {
        self.line[..self.line_len]
            .iter()
            .map(|&b| b as char)
            .collect()
    }

    /// Read the next physical line raw like `READ(5,'(A80)')` (no comment
    /// or blank-line check), columns 1..80. `None` at EOF.
    pub fn read_raw_line(&mut self) -> Option<Vec<u8>> {
        self.load_line();
        if self.eof {
            return None;
        }
        Some(self.line[..CARD_COLUMNS].to_vec())
    }

    /// New reader on the same file content, starting at line 1 (`REWIND`,
    /// used by the input echo of the ENDE card).
    pub fn rewound(&self) -> DlffReader {
        DlffReader::from_bytes(self.data.clone())
    }

    /// `dlff_open`: open a file. `None` = opening failed (ios/=0). A read
    /// error after a successful open (e.g. a directory) behaves like
    /// gfortran: immediate EOF.
    pub fn open(filename: &Path) -> Option<Self> {
        use std::io::Read;
        let mut file = std::fs::File::open(filename).ok()?;
        let mut data = Vec::new();
        if file.read_to_end(&mut data).is_err() {
            data.clear();
        }
        Some(Self::from_bytes(data))
    }

    /// Load the next physical line into the buffer (raw, uninterpreted).
    fn load_line(&mut self) {
        self.check_ignored_numbers();
        if self.offset >= self.data.len() {
            self.eof = true;
            self.has_line = false;
            return;
        }
        let rest = &self.data[self.offset..];
        let (mut record, advance) = match rest.iter().position(|&c| c == b'\n') {
            Some(newline) => (&rest[..newline], newline + 1),
            None => (rest, rest.len()),
        };
        if record.last() == Some(&b'\r') {
            record = &record[..record.len() - 1];
        }
        self.line = [b' '; LINE_BUFFER_LEN];
        let copied = record.len().min(LINE_BUFFER_LEN);
        self.line[..copied].copy_from_slice(&record[..copied]);
        self.offset += advance;
        self.line_number += 1;
        let mut trimmed_len = LINE_BUFFER_LEN;
        while trimmed_len > 0 && self.line[trimmed_len - 1] == b' ' {
            trimmed_len -= 1;
        }
        self.line_len = trimmed_len;
        self.cursor = 1;
        self.has_line = true;
    }

    /// Character at a 1-based column.
    #[inline]
    fn char_at(&self, column: usize) -> u8 {
        self.line[column - 1]
    }

    /// `dlff_card`: fetch the next card name (columns 1-4); comment lines
    /// ('C...') and blank lines are skipped. `None` at EOF.
    /// Afterwards the cursor is on column 5 (start of text/data).
    pub fn next_card(&mut self) -> Option<[u8; 4]> {
        loop {
            self.load_line();
            if self.eof {
                return None;
            }
            if self.line_len == 0 {
                continue; // blank line
            }
            if self.line[0] == b'C' {
                continue; // comment (C line)
            }
            let mut name = [b' '; 4];
            name.copy_from_slice(&self.line[0..4]);
            self.cursor = 5; // cursor behind the name
            return Some(name);
        }
    }

    /// Read one DLFF set (original semantics, see
    /// [`read_set_signed`](Self::read_set_signed)): `start_column <= 1`
    /// means "continue at the cursor" (original column 0), otherwise an
    /// absolute start column. Returns the word count (a set aborted by an
    /// invalid character yields the words read so far, see
    /// [`last_set_failed`](Self::last_set_failed)).
    pub fn read_set(&mut self, start_column: usize, values: &mut [f64], max_words: usize) -> usize {
        let column = if start_column <= 1 { 0 } else { start_column };
        self.read_set_signed(column, values, max_words)
            .unsigned_abs() as usize
    }

    /// The original DLFF, rebuilt 1:1:
    ///  * `column != 0` sets the cursor ABSOLUTELY, `column == 0` continues
    ///    at the cursor.
    ///  * Character classes (16 characters): digits, `.` (fraction digits
    ///    follow), `+` (ignored), `-` (sign -1, anywhere in the word), `,`
    ///    and blank (end of word), `F` (read the next line with READ '(A80)'
    ///    WITHOUT a comment check, column 1, the word continues). Column > 80
    ///    = end of word.
    ///  * A word without a digit ends the set -- i.e. every double
    ///    separator, a separator directly at the start of the set and the end
    ///    of the line. A new line is read ONLY via `F`.
    ///  * Any other character: message `DLFF ERROR IN LINE` + line, return
    ///    value = -(words read so far); the cursor stays on the character
    ///    (further calls with column 0 fail again).
    ///  * The set ends after [`MAX_WORDS_PER_SET`] words.
    ///  Numeric value: the original computes `10^(-fraction digits) * sign *
    ///  mantissa` in extended precision; here the same decimal number is parsed with
    ///  correct rounding by `str::parse` (difference at most in the last
    ///  digit for mantissas > 2^53 or through the extended-precision power -- unverified).
    pub fn read_set_signed(&mut self, column: usize, values: &mut [f64], max_words: usize) -> i64 {
        self.set_aborted = false;
        self.set_end_column = None;
        if column != 0 {
            self.cursor = column;
        }
        let mut word_count: usize = 0;
        loop {
            let mut negative = false;
            let mut after_point = false;
            let mut int_digits: Vec<u8> = Vec::new();
            let mut frac_digits: Vec<u8> = Vec::new();
            loop {
                if self.cursor > CARD_COLUMNS || !self.has_line {
                    break; // column >= 81 -> end of word
                }
                let character = self.char_at(self.cursor);
                match character {
                    b'0'..=b'9' => {
                        if after_point {
                            frac_digits.push(character);
                        } else {
                            int_digits.push(character);
                        }
                        self.cursor += 1;
                    }
                    b'.' => {
                        after_point = true;
                        self.cursor += 1;
                    }
                    b'+' => self.cursor += 1,
                    b'-' => {
                        negative = true;
                        self.cursor += 1;
                    }
                    b',' | b' ' => {
                        self.cursor += 1;
                        break;
                    }
                    b'F' => {
                        self.load_continuation_line();
                        if self.eof {
                            break;
                        }
                    }
                    _ => {
                        let message = format!(
                            "DLFF ERROR IN LINE (Zeichen '{}' in Spalte {}): {}",
                            character as char,
                            self.cursor,
                            self.line_text()
                        );
                        self.add_diagnostic(Severity::Error, DiagKind::InvalidCharacter, message);
                        self.set_aborted = true;
                        return -(word_count as i64);
                    }
                }
            }
            if int_digits.is_empty() && frac_digits.is_empty() {
                // word without a digit -> end of set
                if self.has_line && !self.eof && self.cursor <= CARD_COLUMNS {
                    self.set_end_column = Some(self.cursor);
                }
                return word_count as i64;
            }
            let mut text = String::with_capacity(int_digits.len() + frac_digits.len() + 3);
            if negative {
                text.push('-');
            }
            if int_digits.is_empty() {
                text.push('0');
            }
            text.extend(int_digits.iter().map(|&b| b as char));
            if !frac_digits.is_empty() {
                text.push('.');
                text.extend(frac_digits.iter().map(|&b| b as char));
            }
            let value: f64 = text.parse().unwrap_or(0.0);
            if word_count < max_words {
                values[word_count] = value;
            }
            word_count += 1;
            if word_count >= MAX_WORDS_PER_SET || self.eof {
                return word_count as i64;
            }
        }
    }

    /// Leaving the current line: if the last set ended at a double separator
    /// and no further set was read, numbers behind it are ignored by the
    /// original -> warning (the computation is unchanged).
    fn check_ignored_numbers(&mut self) {
        let Some(column) = self.set_end_column.take() else {
            return;
        };
        if !self.has_line || column > CARD_COLUMNS {
            return;
        }
        // count number words up to the first word with a character outside
        // the DLFF alphabet (`; comment`, `*T`, text): that rest is a remark
        let rest = &self.line[column - 1..CARD_COLUMNS];
        let ignored = rest
            .split(|&b| b == b' ' || b == b',')
            .take_while(|word| {
                word.iter()
                    .all(|b| b.is_ascii_digit() || matches!(b, b'.' | b'+' | b'-' | b'F'))
            })
            .filter(|word| word.iter().any(u8::is_ascii_digit))
            .count();
        if ignored == 0 {
            return;
        }
        let message = format!(
            "Datensatz durch Doppelblank beendet, {} weitere Zahl{} der Zeile ab Spalte {} ignoriert: {}",
            ignored,
            if ignored == 1 { "" } else { "en" },
            column,
            self.line_text()
        );
        self.add_diagnostic(Severity::Warning, DiagKind::IgnoredNumbers, message);
    }

    /// Load a continuation line ('F'): next physical line, cursor on column
    /// 1. If it starts with `C`, it is still read as data (as the original
    /// reader does) -> diagnostic.
    fn load_continuation_line(&mut self) {
        self.load_line();
        if self.eof || self.line_len == 0 || self.line[0] != b'C' {
            return;
        }
        let mut name = [b' '; 4];
        name.copy_from_slice(&self.line[1..5]);
        let card_kind = crate::aero::cards::card_kind(&name);
        let what = if card_kind.is_some() && name != *b"    " {
            format!(
                "Kommentar-Kartenzeile '{}'",
                String::from_utf8_lossy(&self.line[0..5])
            )
        } else {
            "Kommentarzeile".to_string()
        };
        let message = format!(
            "{} nach 'F' als Fortsetzungszeile gelesen (kein Kommentar!): {}",
            what,
            self.line_text()
        );
        let severity = if card_kind.is_some() {
            Severity::Warning
        } else {
            Severity::Info
        };
        self.add_diagnostic(severity, DiagKind::CommentAsContinuation, message);
    }

    /// Is the current card finished? Original semantics (path "column >=
    /// 81" of DLFF): exactly when reading on (column 0) would immediately
    /// yield 0 words, i.e. the cursor is behind column 80 or on a
    /// blank/comma. Does not move the cursor.
    pub fn at_card_end(&self) -> bool {
        !self.has_line
            || self.cursor > CARD_COLUMNS
            || matches!(self.char_at(self.cursor), b' ' | b',')
    }
}

/// Static check (without a run, independent of the mode): lines starting
/// with `C` that directly follow a data line whose last non-blank character
/// is an `F` (continuation character). DLFF reads such lines as a
/// continuation ('C' -> DLFF ERROR, the set aborts). Heuristic: only the
/// end of the line is checked, not whether DLFF actually reaches the `F` (a
/// double blank before `F` ends the set earlier, the `F` then acts in the
/// next set -- usually anyway).
pub fn scan_comment_continuations(data: &[u8]) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    let mut previous_ends_with_f = false;
    for (i, raw) in data.split(|&b| b == b'\n').enumerate() {
        let line: Vec<u8> = raw.iter().copied().filter(|&b| b != b'\r').collect();
        let is_comment = line.first() == Some(&b'C');
        if is_comment && previous_ends_with_f {
            let mut name = [b' '; 4];
            for (k, &b) in line.iter().skip(1).take(4).enumerate() {
                name[k] = b;
            }
            let is_card = crate::aero::cards::card_kind(&name).is_some() && name != *b"    ";
            let text: String = line.iter().take(CARD_COLUMNS).map(|&b| b as char).collect();
            out.push(Diagnostic {
                line: Some(i + 1),
                severity: if is_card {
                    Severity::Warning
                } else {
                    Severity::Info
                },
                kind: DiagKind::CommentAsContinuation,
                message: format!(
                    "{} folgt auf eine Zeile mit 'F' und wird als Fortsetzungszeile gelesen: {}",
                    if is_card {
                        "auskommentierte Karte"
                    } else {
                        "Kommentarzeile"
                    },
                    text.trim_end()
                ),
            });
        }
        // a C line read as continuation that ends with 'F' continues the chain
        let last = line.iter().take(CARD_COLUMNS).rposition(|&b| b != b' ');
        let ends_with_f = matches!(last, Some(k) if line[k] == b'F' && (k == 0 || matches!(line[k - 1], b' ' | b',' | b'0'..=b'9' | b'.')));
        previous_ends_with_f = ends_with_f && (!is_comment || previous_ends_with_f);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Original DLFF: a double blank ends the set, the next set (column 0)
    /// starts at the `F` and reads the following line; `-` anywhere in the
    /// word negates; 'C' as continuation line = DLFF error with a
    /// diagnostic (line number).
    #[test]
    fn original_sets_and_comment_continuation() {
        let src =
            b"LADA 1148 950 F\r\nCLADA 1307 1110 F\r\nX\r\nUMR  1 2.5  F\r\n3 4-  F\r\n.5\r\n";
        let mut reader = DlffReader::from_bytes(src.to_vec());
        let mut words = [0.0f64; 10];
        assert_eq!(&reader.next_card().unwrap(), b"LADA");
        assert_eq!(reader.read_set_signed(6, &mut words, 10), -2);
        assert_eq!(&words[..2], &[1148.0, 950.0]);
        assert!(reader.last_set_failed());
        let kinds: Vec<_> = reader
            .diagnostics
            .iter()
            .map(|d| (d.line, d.kind))
            .collect();
        assert_eq!(
            kinds,
            vec![
                (Some(2), DiagKind::CommentAsContinuation),
                (Some(2), DiagKind::InvalidCharacter)
            ]
        );
        assert_eq!(reader.diagnostics[0].severity, Severity::Warning); // CLADA = card name
                                                                       // the cursor stays on 'C': the next set fails again, 0 words
        assert_eq!(reader.read_set_signed(0, &mut words, 10), 0);
        assert_eq!(&reader.next_card().unwrap(), b"X   ");
        assert_eq!(&reader.next_card().unwrap(), b"UMR ");
        assert_eq!(reader.read_set_signed(6, &mut words, 10), 2);
        assert_eq!(&words[..2], &[1.0, 2.5]);
        assert_eq!(reader.read_set_signed(0, &mut words, 10), 2); // from 'F': "3 4-"
        assert_eq!(&words[..2], &[3.0, -4.0]);
        assert_eq!(reader.read_set_signed(0, &mut words, 10), 1);
        assert_eq!(words[0], 0.5);
        assert_eq!(reader.diagnostics.len(), 3); // DLFF error of the 2nd attempt
    }

    /// A double blank inside a data set: the set ends, numbers behind it
    /// that no further set reads are reported when the line is left; the
    /// `  F` continuation idiom and remarks (`; ...`, `*T`) are not.
    #[test]
    fn ignored_numbers_behind_double_blank() {
        let src = b"LADA 1 2  F\r\n0.2 3.6 0    0.4 1.2\r\nSCHA 1 2  ; Schaum 17\r\nSTRT 1  *T\r\nENDE\r\n";
        let mut reader = DlffReader::from_bytes(src.to_vec());
        let mut words = [0.0f64; 10];
        assert_eq!(&reader.next_card().unwrap(), b"LADA");
        assert_eq!(reader.read_set(6, &mut words, 10), 2);
        assert_eq!(reader.read_set(0, &mut words, 10), 3);
        assert_eq!(&words[..3], &[0.2, 3.6, 0.0]);
        for name in [b"SCHA", b"STRT", b"ENDE"] {
            assert_eq!(&reader.next_card().unwrap(), name);
            reader.read_set(6, &mut words, 10);
        }
        let ignored: Vec<_> = reader
            .diagnostics
            .iter()
            .map(|d| (d.line, d.kind, d.severity))
            .collect();
        assert_eq!(
            ignored,
            vec![(Some(2), DiagKind::IgnoredNumbers, Severity::Warning)]
        );
        assert!(reader.diagnostics[0].message.contains("2 weitere Zahlen"));
    }

    #[test]
    fn set_reading() {
        let mut reader = DlffReader::from_bytes(b"UMR  1 2,3  F\r\n4 5 , 6\nC c\nLAST\n".to_vec());
        assert_eq!(&reader.next_card().unwrap(), b"UMR ");
        let mut words = [0.0; 10];
        // from column 6 (a separator at the start of a set ends the set);
        // "  F" is a double separator, the next set starts at the F and
        // reads the following line
        let count = reader.read_set(6, &mut words, 10);
        assert_eq!(&words[..count], &[1.0, 2.0, 3.0]);
        let count = reader.read_set(1, &mut words, 10);
        assert_eq!(&words[..count], &[4.0, 5.0]);
        // " , " is a double separator: end of set; the rest of the card
        // counts as finished (cursor on a blank)
        assert!(reader.at_card_end());
        assert_eq!(&reader.next_card().unwrap(), b"LAST");
        assert!(reader.next_card().is_none());
    }
}
