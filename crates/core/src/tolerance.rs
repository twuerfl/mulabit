//! Central numerical-noise tolerances, shared by core, GUI and tests.
//!
//! Every value here is chosen by the port (none comes from the original or a
//! regulation): it only separates "equal up to floating-point rounding"
//! from "really different". Tolerances with another purpose (card
//! rounding of the original, regulation limits, comparison with reference
//! listings) live next to their use; the latter in [`crate::listing`].

/// Two positions [m] that come from the same card or input value count as
/// the same (station matching, same span range, RUMP cut = selected
/// position, grid end, y >= 0 checks). Card values carry at most a few
/// decimals and positions are at most tens of metres, so f64 noise is
/// below 1e-12 m; 1e-9 m leaves a wide margin and is still six orders of
/// magnitude below any real station spacing. Larger values could match a
/// neighbouring station, smaller ones would separate equal positions after
/// a single unit conversion.
pub const SAME_POSITION_M: f64 = 1e-9;

/// Two drawing or contour points [cm] count as the same point (duplicate
/// removal, closing a contour). Same reasoning as [`SAME_POSITION_M`] for
/// cross-section coordinates of at most a few hundred cm: pure
/// floating-point coincidence, far below the drawing resolution.
pub const SAME_POINT_CM: f64 = 1e-9;

/// A position [m] derived by arithmetic (b/2 from the UMR geometry,
/// accumulated `start + k * step`, table ends) counts as equal to a card
/// value written to a few decimals. Absorbs accumulated rounding of
/// several operations, still three orders of magnitude below the 1 mm
/// card resolution; larger values would hide stations really beyond a
/// limit, smaller ones would add or drop a station at an interval end.
pub const DERIVED_POSITION_M: f64 = 1e-6;

/// A computed value counts as equal to an entered or limit value (CG at a
/// limit, speed at VD, load factor at the regulation minimum, cancelling
/// forces, cut moments) [unit of the compared quantity; values of order
/// 1..1e4]. Covers the rounding of a short formula chain (~1e-12) with a
/// wide margin, far below any physical meaning; larger values would accept
/// values really outside a limit, 0 would reject exact entries by noise.
pub const ROUNDING_NOISE: f64 = 1e-9;

/// Values that are exact up to one or a few f64 roundings (relative to
/// values of order 1, or absolute for such values): geometry relations,
/// MoS = RF - 1, linear scaling, bit-identical solver results. About 4500
/// ulp of 1.0 -- room for a reordered but equivalent evaluation, while any
/// change of method or constants shows up orders of magnitude larger.
pub const FLOAT_EXACT: f64 = 1e-12;
