//! Fortran edit descriptors (gfortran behaviour) for the output.
//!
//! Reproduced is the fixed-point format of the load-case output:
//!  * `Fw.d`  -- fixed point with field width w and d fraction digits.
//!    Rounding = exact decimal expansion of the original value with
//!    round-half-even (gfortran ROUND=unspecified -> snprintf; Rust's
//!    `{:.d}` rounds identically). A sign also for -0.0 and for negative
//!    values that round to 0 ("-0.000", as gfortran). The leading "0" before
//!    the point is dropped when the width would not suffice otherwise;
//!    overflow -> w asterisks.
//! Checked empirically against gfortran.

/// Fortran `Fw.d` (gfortran): `x` in a field of width `w` with `d`
/// fraction digits.
pub fn fortran_f(x: f64, w: usize, d: usize) -> String {
    let stars = || "*".repeat(w);
    if x.is_nan() {
        return if w >= 3 {
            format!("{:>w$}", "NaN", w = w)
        } else {
            stars()
        };
    }
    if x.is_infinite() {
        let text = if x > 0.0 {
            if w >= 8 {
                "Infinity"
            } else {
                "Inf"
            }
        } else if w >= 9 {
            "-Infinity"
        } else {
            "-Inf"
        };
        return if text.len() <= w {
            format!("{:>w$}", text, w = w)
        } else {
            stars()
        };
    }
    let mut digits = format!("{:.*}", d, x.abs());
    if d == 0 {
        digits.push('.'); // gfortran: F8.0 -> "2."
    }
    let negative = x.is_sign_negative();
    let mut body = String::with_capacity(w + 1);
    if negative {
        body.push('-');
    }
    body.push_str(&digits);
    if body.len() > w {
        // drop the leading zero: "0.500" -> ".500"
        if digits.starts_with("0.") {
            body.clear();
            if negative {
                body.push('-');
            }
            body.push_str(&digits[1..]);
        }
    }
    if body.len() > w {
        return stars();
    }
    format!("{:>w$}", body, w = w)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn f_format_cases() {
        // Expected values from gfortran (probe_fmt.f90, see README).
        assert_eq!(fortran_f(-0.0004, 7, 3), " -0.000");
        assert_eq!(fortran_f(-0.0, 7, 4), "-0.0000");
        assert_eq!(fortran_f(0.0, 7, 3), "  0.000");
        assert_eq!(fortran_f(0.0005, 7, 3), "  0.001");
        assert_eq!(fortran_f(0.125, 4, 2), "0.12");
        assert_eq!(fortran_f(0.0625, 7, 3), "  0.062");
        assert_eq!(fortran_f(0.0625, 8, 1), "     0.1");
        assert_eq!(fortran_f(2.5, 8, 0), "      2.");
        assert_eq!(fortran_f(-2.5, 5, 3), "*****");
        assert_eq!(fortran_f(0.5, 4, 3), ".500");
        assert_eq!(fortran_f(-0.5, 5, 3), "-.500");
        assert_eq!(fortran_f(-0.5, 4, 3), "****");
        assert_eq!(fortran_f(123456789.0, 12, 3), "************");
        assert_eq!(fortran_f(-9.9996, 7, 3), "-10.000");
        assert_eq!(fortran_f(-9.9996, 8, 1), "   -10.0");
    }
}
