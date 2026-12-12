//! MULABIT GUI: desktop user interface (egui/eframe) for the Rust
//! reimplementation (crate `mulabit-core`). Uses only its public API.

pub mod app;
pub mod background;
pub mod compute;
pub mod i18n;
pub mod model;
pub mod plausi;
pub mod section;
pub mod units;
pub mod views;

/// The listing parser lives in the core (`mulabit_core::listing`).
pub use mulabit_core::input::deck;
pub use mulabit_core::{encoding, listing};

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
