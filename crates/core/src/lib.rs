//! mulabit-core -- core of MULABIT (method: H. Wilser, Diplomarbeit): card
//! reader and input model, Multhopp lifting line, load cases (Q, MB, MD),
//! LFS/LAKO envelope, listing parser, cross-section strength.
//!
//! Modules:
//!  * [`input`]    -- input: [`input::dlff`] (free-format card reader with
//!    the semantics of DLFF), lossless card model
//!    ([`input::parse`] -> [`input::deck::Deck`]), preview readers
//!    ([`input::aero_input`], [`input::structure`]) and drawing geometry
//!    ([`input::geometry`])
//!  * [`aero`]     -- aerodynamics/load cases: [`aero::cores`] (numerical
//!    kernels), [`aero::cards`] (dispatcher + card handlers, run results),
//!    [`aero::wing_loads`] (load-case path as in the original, reference:
//!    reference listings), [`aero::lfs`] (LFS/LAKO), [`aero::regulation`]
//!    (airworthiness regulations of the envelope), [`aero::lstb`]
//!  * [`section`]  -- cross section/strength (card reader, contour walk,
//!    Bredt shear flow, stresses, utilization), run per STRT station
//!  * [`strength`] -- strength margins (RF or MoS) from the utilization J at
//!    limit load and the safety factor j (`[strength]`)
//!  * [`encoding`] -- CP850/UTF-8 + CRLF of the `.dat` files
//!  * [`fmt`]      -- fixed-point format `Fw.d` (gfortran compatible)
//!  * [`listing`]  -- parser for MULABIT listings `.L`/`.ERG`
//!  * [`output`]   -- machine-readable output (JSON document + schema)
//!  * [`consts`]   -- mathematical/physical constants, ISA atmosphere
//!  * [`params`]   -- model and numerical parameters (TOML configurable)
//!  * [`wood`]     -- wood: unit conversion, catalogue keys, correction
//!    rules after H. Winter (moisture, temperature, grain angle)
//!
//! Constants: [`consts`] (exact values, no widened single-precision
//! literals); adjustable quantities: [`params`] (docs/PARAMETERS.md). The
//! evaluation order of expressions follows the original (no reordering of
//! sums).

// Closeness to the original over idiom: `a = a + b` (same form as in the
// original), index loops like the DO loops, max/min instead of clamp.
#![allow(
    clippy::assign_op_pattern,
    clippy::needless_range_loop,
    clippy::manual_clamp,
    clippy::manual_memcpy,
    clippy::doc_lazy_continuation
)]

pub mod aero;
pub mod buckling;
pub mod consts;
pub mod encoding;
pub mod fmt;
pub mod input;
pub mod laminate;
pub mod listing;
pub mod modal;
pub mod output;
pub mod params;
pub mod project;
pub mod section;
pub mod strength;
pub mod tolerance;
pub mod wood;

/// With `MULABIT_REQUIRE_FIXTURES=1` the unit tests against the proprietary
/// regression decks (`src/proprietary_tests/`) must be compiled in.
#[cfg(test)]
#[test]
fn proprietary_unit_tests_present_when_required() {
    let present = cfg!(proprietary_tests);
    let required = std::env::var("MULABIT_REQUIRE_FIXTURES").is_ok_and(|value| value == "1");
    assert!(
        present || !required,
        "src/proprietary_tests/ missing (MULABIT_REQUIRE_FIXTURES=1)"
    );
}
