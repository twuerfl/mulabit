//! Character set of the `.dat` files: UTF-8 internally, CP850 + CRLF on
//! disk (as for the original MULABIT program). Optionally UTF-8 (then also CRLF).

use oem_cp::code_table::{DECODING_TABLE_CP850, ENCODING_TABLE_CP850};

/// Encoding of a file on disk.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum DiskEncoding {
    /// DOS code page 850 (default, original format)
    Cp850,
    /// UTF-8 (only if the file already was UTF-8 or explicitly chosen)
    Utf8,
}

impl DiskEncoding {
    /// Display label.
    pub fn label(self) -> &'static str {
        match self {
            DiskEncoding::Cp850 => "CP850",
            DiskEncoding::Utf8 => "UTF-8",
        }
    }
}

/// Result of decoding a file.
#[derive(Clone, Debug)]
pub struct Decoded {
    /// text with `\n` as line end
    pub text: String,
    pub encoding: DiskEncoding,
    /// the file (mostly) had CRLF line ends
    pub crlf: bool,
}

/// Bytes -> UTF-8 text. Valid UTF-8 with non-ASCII characters is detected
/// as UTF-8 (CP850 umlauts alone are never valid UTF-8), otherwise CP850.
/// CRLF -> LF; single CRs are kept.
pub fn decode_dat(bytes: &[u8]) -> Decoded {
    let crlf_count = bytes.windows(2).filter(|w| w == b"\r\n").count();
    let lf_count = bytes.iter().filter(|&&b| b == b'\n').count();
    let crlf = lf_count > 0 && crlf_count * 2 >= lf_count;
    let (raw, encoding) = match std::str::from_utf8(bytes) {
        Ok(s) if !s.is_ascii() => (s.to_owned(), DiskEncoding::Utf8),
        _ => (
            oem_cp::decode_string_complete_table(bytes, &DECODING_TABLE_CP850),
            DiskEncoding::Cp850,
        ),
    };
    Decoded {
        text: raw.replace("\r\n", "\n"),
        encoding,
        crlf,
    }
}

/// Character that cannot be represented in CP850.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EncodeError {
    /// 1-based line
    pub line: usize,
    /// the offending character
    pub character: char,
}

impl std::fmt::Display for EncodeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "Zeile {}: Zeichen '{}' (U+{:04X}) ist in CP850 nicht darstellbar",
            self.line, self.character, self.character as u32
        )
    }
}

/// UTF-8 text (LF) -> bytes with CRLF in the requested encoding.
pub fn encode_dat(text: &str, encoding: DiskEncoding) -> Result<Vec<u8>, EncodeError> {
    let mut out = Vec::with_capacity(text.len() + text.len() / 40);
    for (i, line) in text.split_inclusive('\n').enumerate() {
        let (body, has_newline) = match line.strip_suffix('\n') {
            Some(body) => (body, true),
            None => (line, false),
        };
        // do not double a CR already present before the LF
        let body = body.strip_suffix('\r').unwrap_or(body);
        match encoding {
            DiskEncoding::Utf8 => out.extend_from_slice(body.as_bytes()),
            DiskEncoding::Cp850 => {
                for character in body.chars() {
                    match encode_char(character) {
                        Some(byte) => out.push(byte),
                        None => {
                            return Err(EncodeError {
                                line: i + 1,
                                character,
                            })
                        }
                    }
                }
            }
        }
        if has_newline {
            out.extend_from_slice(b"\r\n");
        }
    }
    Ok(out)
}

/// Lossy conversion to CP850 (not representable -> `?`), for the
/// computation core and the DLFF reader.
pub fn encode_cp850_lossy(text: &str) -> Vec<u8> {
    text.chars()
        .map(|c| encode_char(c).unwrap_or(b'?'))
        .collect()
}

/// CP850 bytes -> text (listings and `.dat` files use DOS code page 850).
pub fn decode_cp850(bytes: &[u8]) -> String {
    oem_cp::decode_string_complete_table(bytes, &DECODING_TABLE_CP850)
}

/// One character -> CP850 byte (ASCII unchanged).
fn encode_char(character: char) -> Option<u8> {
    if (character as u32) < 0x80 {
        Some(character as u8)
    } else {
        ENCODING_TABLE_CP850.get(&character).copied()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn umlauts_and_crlf() {
        let text = "C Flügel Größe Äß\nUMR 1 2\n";
        let bytes = encode_dat(text, DiskEncoding::Cp850).unwrap();
        assert_eq!(
            bytes,
            b"C Fl\x81gel Gr\x94\xe1e \x8e\xe1\r\nUMR 1 2\r\n".to_vec()
        );
        let decoded = decode_dat(&bytes);
        assert_eq!(decoded.text, text);
        assert_eq!(decoded.encoding, DiskEncoding::Cp850);
    }

    #[test]
    fn no_trailing_newline_kept() {
        let bytes = encode_dat("A\nB", DiskEncoding::Cp850).unwrap();
        assert_eq!(bytes, b"A\r\nB");
    }

    #[test]
    fn utf8_detected_and_kept() {
        let raw = "C Flügel\r\n".as_bytes();
        let decoded = decode_dat(raw);
        assert_eq!(decoded.encoding, DiskEncoding::Utf8);
        assert_eq!(encode_dat(&decoded.text, decoded.encoding).unwrap(), raw);
    }

    #[test]
    fn unencodable_reported() {
        let error = encode_dat("ok\nπ≈€\n", DiskEncoding::Cp850).unwrap_err();
        assert_eq!(error.line, 2);
    }
}

#[cfg(all(test, proprietary_tests))]
#[path = "proprietary_tests/encoding.rs"]
mod proprietary_tests;
