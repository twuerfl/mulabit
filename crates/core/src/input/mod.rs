//! Input: free-format card reader ([`dlff`]), card model with line
//! references ([`deck`], [`parse`]), preview readers of the aero/mass cards
//! ([`aero_input`]) and the cross-section cards ([`structure`]), and the
//! wing geometry for the drawing views ([`geometry`]).

pub mod aero_input;
pub mod deck;
pub mod dlff;
pub mod geometry;
pub mod json;
pub mod structure;

pub use deck::parse;

/// One point of a spanwise table read from a card: span coordinate y [m]
/// and a value whose meaning and unit are given by the field holding the
/// table (e.g. alpha [deg], x [m], mass per length [kg/m]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SpanPoint {
    /// span coordinate y [m]
    pub y_m: f64,
    /// value at y (unit see the containing field)
    pub value: f64,
}

/// Word pairs `(y, value)` of a DLFF set as span points; an odd trailing
/// word is ignored.
pub fn span_points(words: &[f64]) -> Vec<SpanPoint> {
    words
        .chunks(2)
        .filter(|pair| pair.len() == 2)
        .map(|pair| SpanPoint {
            y_m: pair[0],
            value: pair[1],
        })
        .collect()
}
