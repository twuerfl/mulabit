//! New airfoils for `airfoils`: a NACA four-digit section made from its
//! formula (Abbott, von Doenhoff & Stivers, NACA Report 824, 1945) or
//! a coordinate file in the Selig or Lednicer format, as the UIUC airfoil
//! database and XFOIL write them (docs/PROJECT.md "Airfoils").

use super::model::{Airfoil, AirfoilPoint};
use std::f64::consts::PI;

/// Points per side of a generated section, cosine spaced [-].
const NACA_POINTS_PER_SIDE: usize = 60;
/// Thickness coefficients of the NACA four-digit series, the last one for
/// a closed trailing edge (instead of -0.1015).
const NACA_THICKNESS: [f64; 5] = [0.2969, -0.1260, -0.3516, 0.2843, -0.1036];
/// Fewest points of a file [-].
const MIN_FILE_POINTS: usize = 10;

/// NACA four-digit section `code` ("2412"), sharp trailing edge.
pub fn naca_four(code: &str) -> Result<Airfoil, String> {
    let code = code
        .trim()
        .trim_start_matches(|c: char| !c.is_ascii_digit());
    let digits: Vec<u32> = code.chars().filter_map(|c| c.to_digit(10)).collect();
    if digits.len() != 4 || code.chars().count() != 4 {
        return Err(format!(
            "\"{code}\" ist keine vierstellige NACA-Bezeichnung"
        ));
    }
    let camber = f64::from(digits[0]) / 100.0;
    let position = f64::from(digits[1]) / 10.0;
    let thickness = f64::from(digits[2] * 10 + digits[3]) / 100.0;
    if thickness <= 0.0 || (camber > 0.0 && position == 0.0) {
        return Err(format!("NACA {code}: Dicke 0 oder Wölbung ohne Lage"));
    }
    let [a0, a1, a2, a3, a4] = NACA_THICKNESS;
    let half = |x: f64| 5.0 * thickness * (a0 * x.sqrt() + x * (a1 + x * (a2 + x * (a3 + x * a4))));
    // camber line and its slope
    let line = |x: f64| -> (f64, f64) {
        if camber == 0.0 {
            (0.0, 0.0)
        } else if x < position {
            let p2 = position * position;
            (
                camber / p2 * (2.0 * position * x - x * x),
                2.0 * camber / p2 * (position - x),
            )
        } else {
            let q2 = (1.0 - position).powi(2);
            (
                camber / q2 * (1.0 - 2.0 * position + 2.0 * position * x - x * x),
                2.0 * camber / q2 * (position - x),
            )
        }
    };
    let side = |x: f64, sign: f64| {
        let (yc, slope) = line(x);
        let angle = slope.atan();
        let t = half(x);
        [x - sign * t * angle.sin(), yc + sign * t * angle.cos()]
    };
    let n = NACA_POINTS_PER_SIDE;
    let x = |k: usize| 0.5 * (1.0 - (PI * k as f64 / n as f64).cos());
    let upper = (0..=n).rev().map(|k| side(x(k), 1.0));
    let lower = (1..=n).map(|k| side(x(k), -1.0));
    let mut points: Vec<[f64; 2]> = upper.chain(lower).collect();
    // the formula closes at x = 1 within rounding: one point
    let last = points.len() - 1;
    points[0] = [1.0, 0.0];
    points[last] = [1.0, 0.0];
    Ok(Airfoil {
        name: format!("NACA {code}"),
        source: Some(
            "NACA four-digit series, generated (NACA Report 824), closed trailing edge".into(),
        ),
        points: points
            .into_iter()
            .map(|[x, y]| AirfoilPoint { x, y })
            .collect(),
        fowler_flap: None,
    })
}

/// Number pairs of a line, None: not two numbers.
fn pair(line: &str) -> Option<[f64; 2]> {
    let mut values = line
        .split(|c: char| c.is_whitespace() || c == ',' || c == ';')
        .filter(|s| !s.is_empty())
        .map(str::parse::<f64>);
    let x = values.next()?.ok()?;
    let y = values.next()?.ok()?;
    (values.next().is_none() && x.is_finite() && y.is_finite()).then_some([x, y])
}

/// Airfoil of a coordinate file: Selig (round from the trailing edge) or
/// Lednicer (point counts, then both sides from the leading edge). The
/// contour is moved (foremost point to the origin) and scaled to the chord 1, runs over the upper side
/// first, and an open trailing edge is closed at the middle of its gap.
/// `file_name` names it when the file has no title line.
pub fn from_coordinates(text: &str, file_name: &str) -> Result<Airfoil, String> {
    let lines: Vec<&str> = text.lines().map(str::trim).collect();
    let first = lines
        .iter()
        .position(|l| !l.is_empty())
        .ok_or("leere Datei")?;
    let (name, body) = match pair(lines[first]) {
        Some(_) => (file_name.to_string(), &lines[first..]),
        None => (lines[first].to_string(), &lines[first + 1..]),
    };
    let numbers: Vec<[f64; 2]> = body.iter().filter_map(|l| pair(l)).collect();
    let lednicer = numbers.first().is_some_and(|p| p[0] > 1.5 && p[1] > 1.5);
    let mut points: Vec<[f64; 2]> = if lednicer {
        let (n_upper, n_lower) = (numbers[0][0] as usize, numbers[0][1] as usize);
        let rest = &numbers[1..];
        if rest.len() != n_upper + n_lower {
            return Err(format!(
                "Lednicer-Format: {n_upper} + {n_lower} Punkte angekündigt, {} gefunden",
                rest.len()
            ));
        }
        let (upper, lower) = rest.split_at(n_upper);
        // upper from the trailing edge to the nose, lower on; the nose once
        let mut all: Vec<[f64; 2]> = upper.iter().rev().copied().collect();
        let skip = usize::from(lower.first() == upper.first());
        all.extend(lower.iter().skip(skip));
        all
    } else {
        numbers
    };
    if points.len() < MIN_FILE_POINTS {
        return Err(format!("nur {} Koordinatenpaare", points.len()));
    }
    let (nose, _) = points
        .iter()
        .enumerate()
        .min_by(|a, b| a.1[0].total_cmp(&b.1[0]))
        .ok_or("keine Punkte")?;
    if nose == 0 || nose + 1 == points.len() {
        return Err("die Kontur läuft nicht von der Hinterkante um die Nase zurück".into());
    }
    let mean = |s: &[[f64; 2]]| s.iter().map(|p| p[1]).sum::<f64>() / s.len() as f64;
    if mean(&points[..nose]) < mean(&points[nose + 1..]) {
        points.reverse();
    }
    // the leading edge (foremost point) to the origin
    let [x0, y0] = *points
        .iter()
        .min_by(|a, b| a[0].total_cmp(&b[0]))
        .ok_or("keine Punkte")?;
    let x1 = points
        .iter()
        .map(|p| p[0])
        .fold(f64::NEG_INFINITY, f64::max);
    let chord = x1 - x0;
    if chord.is_nan() || chord <= 0.0 {
        return Err("Profiltiefe null".into());
    }
    for p in &mut points {
        *p = [(p[0] - x0) / chord, (p[1] - y0) / chord];
    }
    let last = points.len() - 1;
    let closed = points[0] == points[last];
    if !closed {
        let middle = [
            0.5 * (points[0][0] + points[last][0]),
            0.5 * (points[0][1] + points[last][1]),
        ];
        points[0] = middle;
        points[last] = middle;
    }
    let mut source = format!("imported from {file_name}");
    if !closed {
        source.push_str(", trailing edge closed at the middle of its gap");
    }
    Ok(Airfoil {
        name,
        source: Some(source),
        points: points
            .into_iter()
            .map(|[x, y]| AirfoilPoint { x, y })
            .collect(),
        fowler_flap: None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::project::airfoils::thickness_ratio;

    fn xy(a: &Airfoil) -> Vec<[f64; 2]> {
        a.points.iter().map(|p| [p.x, p.y]).collect()
    }

    /// NACA 2412: 12 % thick, camber 2 % at 40 %, upper side first.
    #[test]
    fn naca_2412() {
        let a = naca_four("2412").unwrap();
        let points = xy(&a);
        assert!((thickness_ratio(&points) - 0.12).abs() < 0.002);
        assert_eq!(points.first(), points.last());
        assert!(points[NACA_POINTS_PER_SIDE / 2][1] > 0.0);
        assert!(naca_four("241").is_err() && naca_four("0000").is_err());
        assert_eq!(naca_four("NACA 0012").unwrap().name, "NACA 0012");
    }

    /// The same section written as Selig, as Lednicer and as Selig round
    /// the other way gives the same contour.
    #[test]
    fn selig_and_lednicer() {
        let a = xy(&naca_four("0015").unwrap());
        let n = NACA_POINTS_PER_SIDE;
        let line = |p: &[f64; 2]| format!("{:.6} {:.6}", p[0], p[1]);
        let selig = format!(
            "NACA 0015\n{}",
            a.iter().map(line).collect::<Vec<_>>().join("\n")
        );
        let upper: Vec<String> = a[..=n].iter().rev().map(line).collect();
        let lower: Vec<String> = a[n..].iter().map(line).collect();
        let lednicer = format!(
            "NACA 0015\n{}. {}.\n\n{}\n\n{}\n",
            n + 1,
            n + 1,
            upper.join("\n"),
            lower.join("\n")
        );
        let reversed = a.iter().rev().map(line).collect::<Vec<_>>().join("\n");
        for (text, name) in [
            (selig, "NACA 0015"),
            (lednicer, "NACA 0015"),
            (reversed, "x.dat"),
        ] {
            let read = from_coordinates(&text, "x.dat").unwrap();
            assert_eq!(read.name, name);
            let points = xy(&read);
            assert_eq!(points.len(), a.len());
            for (p, q) in points.iter().zip(&a) {
                assert!((p[0] - q[0]).abs() < 2e-6 && (p[1] - q[1]).abs() < 2e-6);
            }
        }
        assert!(from_coordinates("nothing\n1 2\n", "x.dat").is_err());
    }

    /// An open trailing edge is closed at the middle, the chord scaled to 1.
    #[test]
    fn open_trailing_edge_and_chord() {
        let a = xy(&naca_four("0012").unwrap());
        let text: String = a
            .iter()
            .enumerate()
            .map(|(k, p)| {
                let gap = if k == 0 {
                    0.002
                } else if k + 1 == a.len() {
                    -0.002
                } else {
                    0.0
                };
                format!("{} {}\n", 2.0 * p[0], 2.0 * (p[1] + gap))
            })
            .collect();
        let read = xy(&from_coordinates(&text, "open.dat").unwrap());
        assert_eq!(read.first(), read.last());
        assert!((read[0][0] - 1.0).abs() < 1e-12 && read[0][1].abs() < 1e-12);
    }
}
