//! Line comparison within print rounding (listing of the original program
//! against the reimplementation).

use mulabit_core::listing::PRINT_ROUNDING_SLACK;

/// File/output as lines (CR removed, right-trimmed; bytes read as Latin-1).
pub fn listing_lines(bytes: &[u8]) -> Vec<String> {
    bytes
        .iter()
        .map(|&byte| byte as char)
        .collect::<String>()
        .replace('\r', "")
        .split('\n')
        .map(|line| line.trim_end().to_string())
        .collect()
}

/// A printed number and half a unit of its last printed digit (Fw.d or
/// Ew.d format): `(value, half_unit)`.
pub fn parse_printed_number(token: &str) -> Option<(f64, f64)> {
    let value: f64 = token.parse().ok()?;
    let mantissa = token.split('E').next().unwrap();
    let decimals = mantissa
        .split('.')
        .nth(1)
        .map_or(0, |fraction| fraction.len());
    let mut half_unit = 0.5 * 10f64.powi(-(decimals as i32));
    if let Some(exponent) = token.split('E').nth(1) {
        half_unit *= 10f64.powi(exponent.parse::<i32>().unwrap());
    }
    Some((value, half_unit))
}

/// Lines equal up to print rounding: same tokens, numbers at most half a
/// unit of the last digit apart on each side. `map` may transform the
/// numbers of the original line first: (token index, value) -> value.
pub fn same_line_mapped(
    rust_line: &str,
    original_line: &str,
    map: &dyn Fn(usize, f64) -> f64,
) -> Result<(), String> {
    let (rust_tokens, original_tokens): (Vec<&str>, Vec<&str>) = (
        rust_line.split_whitespace().collect(),
        original_line.split_whitespace().collect(),
    );
    if rust_tokens.len() != original_tokens.len() {
        return Err(format!("token count\n R {rust_line}\n B {original_line}"));
    }
    for (i, (rust_token, original_token)) in rust_tokens.iter().zip(&original_tokens).enumerate() {
        match (
            parse_printed_number(rust_token),
            parse_printed_number(original_token),
        ) {
            (Some((rust_value, rust_half)), Some((original_value, original_half))) => {
                if (rust_value - map(i, original_value)).abs()
                    > rust_half + original_half + PRINT_ROUNDING_SLACK
                {
                    return Err(format!(
                        "{rust_token} vs {original_token}\n R {rust_line}\n B {original_line}"
                    ));
                }
            }
            _ if rust_token == original_token => {}
            _ => {
                return Err(format!(
                    "{rust_token} vs {original_token}\n R {rust_line}\n B {original_line}"
                ))
            }
        }
    }
    Ok(())
}

/// [`same_line_mapped`] without transformation.
pub fn same_line(rust_line: &str, original_line: &str) -> Result<(), String> {
    same_line_mapped(rust_line, original_line, &|_, value| value)
}
