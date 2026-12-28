//! Internationalisation of the GUI texts (German / English).
//!
//! Lightweight, no dependencies:
//!
//! * [`tr`] translates a fixed text. The key is the German text itself
//!   (gettext style), the English text comes from the static tables in the
//!   submodules (one table per GUI area). Without an entry the German text
//!   is shown (a test makes sure every `tr("…")` literal in the sources has
//!   an entry).
//! * [`trf!`](crate::trf) formats a text with arguments: both the German
//!   and the English format string are written at the call site, so the
//!   compiler checks both against the arguments.
//!
//! The active language is a process-wide setting ([`set_lang`]), persisted
//! by the app in its eframe storage. Diagnostics produced by the core and
//! the listing texts are not translated (they stay German / original).

mod aircraft;
mod common;
mod definitions;
mod input_tables;
mod input_views;
mod output_views;
mod project_editing;
mod section;

use std::collections::HashMap;
use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::OnceLock;

/// Display language of the GUI (persisted; variant names are the stored
/// names).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum Lang {
    #[default]
    De,
    En,
}

impl Lang {
    /// All languages in switch order.
    pub const ALL: [Lang; 2] = [Lang::De, Lang::En];

    /// Short label for the switch.
    pub fn label(self) -> &'static str {
        match self {
            Lang::De => "DE",
            Lang::En => "EN",
        }
    }

    /// Name of the language in that language (tooltip of the switch).
    pub fn native_name(self) -> &'static str {
        match self {
            Lang::De => "Deutsch",
            Lang::En => "English",
        }
    }
}

/// Active language (0 = German, 1 = English).
static LANG: AtomicU8 = AtomicU8::new(0);

/// The active display language.
pub fn lang() -> Lang {
    match LANG.load(Ordering::Relaxed) {
        1 => Lang::En,
        _ => Lang::De,
    }
}

/// Sets the display language (process-wide).
pub fn set_lang(lang: Lang) {
    LANG.store(
        match lang {
            Lang::De => 0,
            Lang::En => 1,
        },
        Ordering::Relaxed,
    );
}

/// All translation tables (German key, English text).
const TABLES: [&[(&str, &str)]; 8] = [
    common::TABLE,
    input_views::TABLE,
    output_views::TABLE,
    section::TABLE,
    aircraft::TABLE,
    project_editing::TABLE,
    definitions::TABLE,
    input_tables::TABLE,
];

/// Lookup German -> English, built once.
fn english() -> &'static HashMap<&'static str, &'static str> {
    static MAP: OnceLock<HashMap<&'static str, &'static str>> = OnceLock::new();
    MAP.get_or_init(|| TABLES.iter().flat_map(|t| t.iter().copied()).collect())
}

/// Text `de` in language `lang` (German key -> table entry; without an
/// entry the German text).
pub fn tr_in(lang: Lang, de: &str) -> &str {
    match lang {
        Lang::De => de,
        Lang::En => english().get(de).copied().unwrap_or(de),
    }
}

/// Text `de` in the active language.
pub fn tr(de: &str) -> &str {
    tr_in(lang(), de)
}

/// Formats in the active language: `trf!("deutsch {x}", "english {x}",
/// args…)`. Both format strings are checked by the compiler.
#[macro_export]
macro_rules! trf {
    ($de:literal, $en:literal $(, $arg:expr)* $(,)?) => {
        match $crate::i18n::lang() {
            $crate::i18n::Lang::De => format!($de $(, $arg)*),
            $crate::i18n::Lang::En => format!($en $(, $arg)*),
        }
    };
}

#[cfg(test)]
mod tests;
