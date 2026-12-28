//! The Starship example with the cabin as own numbers of its two stations.

use mulabit_core::input::json::HalfWidthPoint;
use mulabit_core::project::Project;

/// The outline of the example written out by hand, as it was before the
/// cross section "cabin": both ends of the cabin with sizes of their own and
/// a point of the top view, no definition.
pub fn cabin_as_own_numbers(p: &mut Project) {
    /// Stations of both ends of the cabin [m].
    const CABIN_X_M: [f64; 2] = [3.988, 8.23];
    /// Radius of the cabin [m].
    const RADIUS_M: f64 = 0.889;
    let fuselage = p.components.fuselage.as_mut().unwrap();
    assert_eq!(fuselage.cross_sections.len(), 1);
    fuselage.cross_sections.clear();
    for x_m in CABIN_X_M {
        let point = fuselage.height.iter_mut().find(|h| h.x_m == x_m).unwrap();
        assert_eq!(point.cross_section.take().as_deref(), Some("cabin"));
        (point.upper_m, point.lower_m) = (Some(RADIUS_M), Some(RADIUS_M));
        let at = fuselage.half_width.partition_point(|w| w.x_m < x_m);
        let width = HalfWidthPoint {
            x_m,
            half_width_m: RADIUS_M,
        };
        fuselage.half_width.insert(at, width);
    }
}
