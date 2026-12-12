//! Central unit table for the display (original units <-> SI).
//!
//! Computation and storage always use the original units (bit-identical to
//! the original); conversion happens only for display. Many quantities are
//! already SI in the original (Q in N, MB/MD in N*m, y/T in m, masses in
//! kg) -- at the moment the switch visibly changes only the speed (km/h <->
//! m/s); also prepared: force in kp, moduli in kgf/cm^2 (structure cards,
//! SCHI).

/// Display unit system (persisted; variant names are the stored names).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum UnitSystem {
    /// as in the `.dat` file / listing
    #[default]
    Original,
    Si,
}

impl UnitSystem {
    pub fn label(self) -> &'static str {
        match self {
            UnitSystem::Original => crate::i18n::tr("Original"),
            UnitSystem::Si => "SI",
        }
    }
}

/// Physical quantities that are displayed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Quantity {
    /// span coordinate y, chord T
    Length,
    /// shear force Q
    Force,
    /// bending / torsion moment MB, MD
    Moment,
    /// flight speed V
    Velocity,
    Mass,
    /// dynamic pressure q
    Pressure,
    /// weight force, kp in the original (LADA/BALL loads, where given as a force)
    WeightForce,
    /// Young's / shear modulus (SCHI card), kgf/cm^2 in the original
    Modulus,
    /// dimensionless (N, CA, cm, SMP%)
    Dimensionless,
}

/// Table entry: original label, SI label and conversion factor
/// (value_si = si_per_original * value_original).
pub struct UnitDef {
    pub original_label: &'static str,
    pub si_label: &'static str,
    pub si_per_original: f64,
}

pub use mulabit_core::consts::G0;
/// kp -> N (standard gravity, [`mulabit_core::consts::G0`])
use mulabit_core::consts::MM2_PER_CM2;

pub fn unit_def(quantity: Quantity) -> UnitDef {
    let (original_label, si_label, si_per_original) = match quantity {
        Quantity::Length => ("m", "m", 1.0),
        Quantity::Force => ("N", "N", 1.0),
        Quantity::Moment => ("N·m", "N·m", 1.0),
        Quantity::Velocity => ("km/h", "m/s", 1.0 / mulabit_core::consts::KMH_PER_MS),
        Quantity::Mass => ("kg", "kg", 1.0),
        Quantity::Pressure => ("N/m²", "Pa", 1.0),
        Quantity::WeightForce => ("kp", "N", G0),
        // 1 kgf/cm² = 9.80665 N / 100 mm² = 0.0980665 N/mm²
        Quantity::Modulus => ("kgf/cm²", "N/mm²", G0 / MM2_PER_CM2),
        Quantity::Dimensionless => ("", "", 1.0),
    };
    UnitDef {
        original_label,
        si_label,
        si_per_original,
    }
}

/// Value in original units -> display system.
pub fn to_display(system: UnitSystem, quantity: Quantity, value: f64) -> f64 {
    match system {
        UnitSystem::Original => value,
        UnitSystem::Si => value * unit_def(quantity).si_per_original,
    }
}

/// Display system -> original units (for future input forms).
pub fn from_display(system: UnitSystem, quantity: Quantity, value: f64) -> f64 {
    match system {
        UnitSystem::Original => value,
        UnitSystem::Si => value / unit_def(quantity).si_per_original,
    }
}

/// Unit label of `quantity` in the display system ("" if dimensionless).
pub fn label(system: UnitSystem, quantity: Quantity) -> &'static str {
    let def = unit_def(quantity);
    match system {
        UnitSystem::Original => def.original_label,
        UnitSystem::Si => def.si_label,
    }
}

/// Axis title like "Q [N]" (just the name if dimensionless).
pub fn axis(system: UnitSystem, name: &str, quantity: Quantity) -> String {
    let unit = label(system, quantity);
    if unit.is_empty() {
        name.to_owned()
    } else {
        format!("{name} [{unit}]")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mulabit_core::tolerance::{FLOAT_EXACT, ROUNDING_NOISE};

    #[test]
    fn velocity() {
        assert_eq!(
            to_display(UnitSystem::Original, Quantity::Velocity, 360.0),
            360.0
        );
        assert!(
            (to_display(UnitSystem::Si, Quantity::Velocity, 360.0) - 100.0).abs() < FLOAT_EXACT
        );
        assert_eq!(label(UnitSystem::Si, Quantity::Velocity), "m/s");
        assert_eq!(
            axis(UnitSystem::Original, "V", Quantity::Velocity),
            "V [km/h]"
        );
    }

    #[test]
    fn modulus_and_weight() {
        assert!(
            (to_display(UnitSystem::Si, Quantity::Modulus, 1000.0) - 98.0665).abs()
                < ROUNDING_NOISE
        );
        assert!(
            (to_display(UnitSystem::Si, Quantity::WeightForce, 1.0) - 9.80665).abs() < FLOAT_EXACT
        );
    }

    #[test]
    fn already_si_unchanged() {
        for quantity in [
            Quantity::Length,
            Quantity::Force,
            Quantity::Moment,
            Quantity::Mass,
        ] {
            assert_eq!(to_display(UnitSystem::Si, quantity, 12.5), 12.5);
        }
    }

    #[test]
    fn roundtrip() {
        let speed_kmh = 283.4;
        let displayed = to_display(UnitSystem::Si, Quantity::Velocity, speed_kmh);
        assert!(
            (from_display(UnitSystem::Si, Quantity::Velocity, displayed) - speed_kmh).abs()
                < FLOAT_EXACT
        );
    }
}
