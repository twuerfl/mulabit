//! The checks the optimizer considers (`optimizer.excluded_checks`): one
//! place for the search and for the judgement of the verification run.

use super::super::buckling::BucklingModes;
use super::super::critical::MarginCheck;

/// The checks that are constraints; the others are not evaluated.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Considered {
    excluded: Vec<MarginCheck>,
}

impl Considered {
    pub(super) fn all() -> Self {
        Self::without(&[])
    }

    pub(super) fn without(excluded: &[MarginCheck]) -> Self {
        Considered {
            excluded: excluded.to_vec(),
        }
    }

    /// A single check (the margin of an excluded check for the report).
    pub(super) fn only(check: MarginCheck) -> Self {
        Considered {
            excluded: MarginCheck::ALL
                .into_iter()
                .filter(|c| *c != check)
                .collect(),
        }
    }

    pub(super) fn has(&self, check: MarginCheck) -> bool {
        !self.excluded.contains(&check)
    }

    pub(super) fn is_all(&self) -> bool {
        self.excluded.is_empty()
    }

    pub(super) fn buckling_modes(&self) -> BucklingModes {
        BucklingModes {
            panel: self.has(MarginCheck::PanelBuckling),
            wrinkling: self.has(MarginCheck::Wrinkling),
            dimpling: self.has(MarginCheck::Dimpling),
            crimping: self.has(MarginCheck::Crimping),
            column_buckling: self.has(MarginCheck::ColumnBuckling),
            crippling: self.has(MarginCheck::Crippling),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_check_is_the_complement_of_the_others() {
        for check in MarginCheck::ALL {
            let only = Considered::only(check);
            let without = Considered::without(&[check]);
            for other in MarginCheck::ALL {
                assert_eq!(only.has(other), other == check);
                assert_eq!(without.has(other), other != check);
            }
        }
        assert_eq!(Considered::all().buckling_modes(), BucklingModes::ALL);
    }
}
