//! Window rows of the fuselage (docs/PROJECT.md "Side openings with a
//! carrying roof"): cutouts with an upper edge (`z_below_m`) on one or both
//! sides leave the roof above them; neighbouring openings of a side form a
//! row, the strips between them are its posts.
//!
//! The section solver treats both sides alike. Where the sides differ (a
//! door on one side), both get the larger opening, the longer post bay and
//! the weaker posts (conservative; reported by [`checks`]).

use super::layup::{stack, stack_laminas};
use super::model::{CutoutSide, Fuselage, FuselageCutout, Laminates};
use crate::consts::{CM_PER_M, MM_PER_CM};
use crate::laminate::{abd, invert3};
use crate::section::window_bay::WindowBay;

/// Widest strip between two openings that counts as a post, as a multiple
/// of the height of the openings beside it [-]. Generic: a strip wider than
/// high is a piece of closed shell; narrower ones bend as a member guided
/// at both ends.
pub const POST_MAX_WIDTH_PER_HEIGHT: f64 = 1.0;
/// Distance of the generated stations from a post centre [m]: the local
/// bending moment of roof and lower shell jumps there, both sides are
/// computed.
pub const POST_STATION_OFFSET_M: f64 = 0.01;
/// Shear coefficient of a rectangular cross-section (parabolic shear
/// stress): deflection by shear 6/5 Q h / (G A) [-].
const SHEAR_DEFLECTION_FACTOR: f64 = 1.2;

/// In-plane stiffness of the post stack per width (E t and G t of the
/// laminate, 0 degrees along the post) [N/m].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PostWall {
    pub axial_n_per_m: f64,
    pub shear_n_per_m: f64,
}

/// A post: a strip of the side wall between two openings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Post {
    /// Centre [m], width along x [m] and height (of the taller opening
    /// beside it) [m].
    pub x_m: f64,
    pub width_m: f64,
    pub height_m: f64,
}

impl Post {
    /// Force per relative x displacement of its ends, guided at both
    /// (no rotation): 1 / (H^3/(12 EI) + 1.2 H/(G t w)), EI = E t w^3/12
    /// [N/m].
    pub fn stiffness_n_per_m(&self, wall: &PostWall) -> f64 {
        let bending = wall.axial_n_per_m * self.width_m.powi(3) / 12.0;
        let shear = wall.shear_n_per_m * self.width_m;
        1.0 / (self.height_m.powi(3) / (12.0 * bending)
            + SHEAR_DEFLECTION_FACTOR * self.height_m / shear)
    }
}

/// The openings of one side that form a row.
#[derive(Clone, Debug, PartialEq)]
struct SideRow {
    start_m: f64,
    end_m: f64,
    /// The roof joins the closed shell at the forward and the aft end.
    closed: [bool; 2],
    posts: Vec<Post>,
    /// Opening edges (z_above, z_below) of the station.
    edges_m: [f64; 2],
}

/// The window row at a fuselage station.
#[derive(Clone, Debug, PartialEq)]
pub struct WindowRow {
    /// Range of the row [m].
    pub start_m: f64,
    pub end_m: f64,
    /// Lower and upper edge of the openings at the station, global z [m].
    pub edges_m: [f64; 2],
    pub closed_ends: [bool; 2],
    /// Posts of the decisive side (the weaker ones).
    pub posts: Vec<Post>,
    /// Post bay of the station: start and end [m].
    pub post_bay_m: (f64, f64),
    /// Stiffness of the posts of both sides per length of the row [N/m^2].
    pub post_stiffness_n_per_m2: f64,
}

impl WindowRow {
    /// Position of a station for the section solver.
    pub fn bay_at(&self, x: f64) -> WindowBay {
        let (a, b) = self.post_bay_m;
        WindowBay {
            post_arm_m: (x - 0.5 * (a + b)).clamp(-0.5 * (b - a), 0.5 * (b - a)),
            post_bay_length_m: b - a,
            row_position_m: 0.5 * (a + b) - self.start_m,
            row_length_m: self.end_m - self.start_m,
            closed_ends: self.closed_ends,
            post_stiffness_n_per_m2: self.post_stiffness_n_per_m2,
        }
    }
}

/// E t and G t of the post stack; None without `window_posts` or with an
/// unknown or singular stack.
pub fn post_wall(fuselage: &Fuselage, laminates: Option<&Laminates>) -> Option<PostWall> {
    let laminates = laminates?;
    let name = &fuselage.window_posts.as_ref()?.stack;
    let layers: Vec<_> = stack_laminas(laminates, stack(laminates, name)?, &[], 0.0)?
        .into_iter()
        .map(|(lamina, _)| lamina)
        .collect();
    let inverse = invert3(&abd(&layers).a)?;
    // N/mm -> N/m
    let mm_per_m = MM_PER_CM * CM_PER_M;
    let wall = PostWall {
        axial_n_per_m: mm_per_m / inverse[0][0],
        shear_n_per_m: mm_per_m / inverse[2][2],
    };
    (wall.axial_n_per_m > 0.0 && wall.shear_n_per_m > 0.0).then_some(wall)
}

fn on_side(cutout: &FuselageCutout, side: CutoutSide) -> bool {
    let own = cutout.side.unwrap_or_default();
    own == CutoutSide::Both || own == side
}

/// The row of one side that covers x (with the strips between openings),
/// and the edges of the openings at x.
fn side_row(fuselage: &Fuselage, side: CutoutSide, x: f64) -> Option<SideRow> {
    let tolerance = crate::tolerance::DERIVED_POSITION_M;
    let mut openings: Vec<(&FuselageCutout, f64)> = fuselage
        .cutouts
        .iter()
        .filter(|c| on_side(c, side))
        .filter_map(|c| c.z_below_m.map(|top| (c, top)))
        .collect();
    openings.sort_by(|a, b| a.0.x_start_m.total_cmp(&b.0.x_start_m));
    let height = |(c, top): &(&FuselageCutout, f64)| top - c.z_above_m;
    // group neighbours whose gap is a post
    let mut rows: Vec<Vec<(&FuselageCutout, f64)>> = Vec::new();
    for opening in openings {
        if let Some(row) = rows.last_mut() {
            let end = row.iter().map(|o| o.0.x_end_m).fold(f64::MIN, f64::max);
            let reach = row.iter().chain([&opening]).map(height).fold(0.0, f64::max)
                * POST_MAX_WIDTH_PER_HEIGHT;
            if opening.0.x_start_m - end <= reach + tolerance {
                row.push(opening);
                continue;
            }
        }
        rows.push(vec![opening]);
    }
    rows.into_iter().find_map(|row| {
        let tallest = row.iter().map(height).fold(0.0, f64::max);
        let first = row[0].0.x_start_m;
        let last = row.iter().map(|o| o.0.x_end_m).fold(f64::MIN, f64::max);
        let mut posts = Vec::new();
        let mut end = row[0].0.x_end_m;
        for pair in row.windows(2) {
            let gap = pair[1].0.x_start_m - end;
            if gap > tolerance {
                posts.push(Post {
                    x_m: end + 0.5 * gap,
                    width_m: gap,
                    height_m: height(&pair[0]).max(height(&pair[1])),
                });
            }
            end = end.max(pair[1].0.x_end_m);
        }
        // an open cockpit beside the row: the roof ends there, the strip
        // in between is a post
        let open_end = |x_end: f64, forward: bool| -> Option<f64> {
            fuselage
                .cutouts
                .iter()
                .filter(|c| c.z_below_m.is_none())
                .map(|c| if forward { c.x_end_m } else { c.x_start_m })
                .filter(|c| {
                    let gap = if forward { x_end - c } else { c - x_end };
                    gap >= -tolerance && gap <= tallest * POST_MAX_WIDTH_PER_HEIGHT + tolerance
                })
                .min_by(|a, b| (a - x_end).abs().total_cmp(&(b - x_end).abs()))
        };
        let (open_start, open_aft) = (open_end(first, true), open_end(last, false));
        for (edge, open) in [(first, open_start), (last, open_aft)] {
            if let Some(open) = open.filter(|o| (o - edge).abs() > tolerance) {
                posts.push(Post {
                    x_m: 0.5 * (edge + open),
                    width_m: (edge - open).abs(),
                    height_m: tallest,
                });
            }
        }
        posts.sort_by(|a, b| a.x_m.total_cmp(&b.x_m));
        let (start_m, end_m) = (open_start.unwrap_or(first), open_aft.unwrap_or(last));
        if x < start_m - tolerance || x > end_m + tolerance {
            return None;
        }
        // openings at x; on a post its neighbours
        let nearest = row
            .iter()
            .map(|(c, _)| (c.x_start_m - x).max(x - c.x_end_m).max(0.0))
            .collect::<Vec<_>>();
        let on_post = nearest.iter().all(|&d| d > tolerance);
        let at_x = row.iter().zip(&nearest).filter(|((c, _), &d)| {
            if !on_post {
                return d <= tolerance;
            }
            // the next opening ahead of and behind the post
            let ahead = c.x_end_m < x;
            row.iter()
                .zip(&nearest)
                .all(|((o, _), &other)| (o.x_end_m < x) != ahead || other >= d - tolerance)
        });
        let edges_m = at_x.fold([f64::MAX, f64::MIN], |[low, high], ((c, top), _)| {
            [low.min(c.z_above_m), high.max(*top)]
        });
        Some(SideRow {
            start_m,
            end_m,
            closed: [open_start.is_none(), open_aft.is_none()],
            posts,
            edges_m,
        })
    })
}

/// The window row at the station x; None where no side opening with a roof
/// lies (or the station is in an open cutout, which governs).
pub fn window_row(fuselage: &Fuselage, laminates: Option<&Laminates>, x: f64) -> Option<WindowRow> {
    let open_cockpit = fuselage
        .cutouts
        .iter()
        .any(|c| c.z_below_m.is_none() && c.x_start_m <= x && x <= c.x_end_m);
    if open_cockpit {
        return None;
    }
    let sides: Vec<SideRow> = [CutoutSide::Left, CutoutSide::Right]
        .into_iter()
        .filter_map(|side| side_row(fuselage, side, x))
        .collect();
    let first = sides.first()?;
    let wall = post_wall(fuselage, laminates);
    let stiffness = |row: &SideRow| -> f64 {
        wall.as_ref().map_or(0.0, |w| {
            2.0 * row
                .posts
                .iter()
                .map(|p| p.stiffness_n_per_m(w))
                .sum::<f64>()
                / (row.end_m - row.start_m)
        })
    };
    let weaker = sides
        .iter()
        .min_by(|a, b| stiffness(a).total_cmp(&stiffness(b)))
        .unwrap_or(first);
    let start_m = sides.iter().map(|s| s.start_m).fold(f64::MAX, f64::min);
    let end_m = sides.iter().map(|s| s.end_m).fold(f64::MIN, f64::max);
    let bay = |row: &SideRow| -> (f64, f64) {
        // posts without stiffness do not bound a bay
        let mut bounds = vec![row.start_m, row.end_m];
        if wall.is_some() {
            bounds.extend(row.posts.iter().map(|p| p.x_m));
        }
        bounds.sort_by(f64::total_cmp);
        bounds
            .windows(2)
            .map(|w| (w[0], w[1]))
            .find(|(_, b)| x <= *b)
            .unwrap_or((bounds[bounds.len() - 2], bounds[bounds.len() - 1]))
    };
    let post_bay_m = sides
        .iter()
        .map(bay)
        .max_by(|a, b| (a.1 - a.0).total_cmp(&(b.1 - b.0)))
        .expect("a side");
    Some(WindowRow {
        start_m,
        end_m,
        edges_m: sides.iter().fold([f64::MAX, f64::MIN], |[low, high], s| {
            [low.min(s.edges_m[0]), high.max(s.edges_m[1])]
        }),
        closed_ends: [
            sides.iter().all(|s| s.closed[0]),
            sides.iter().all(|s| s.closed[1]),
        ],
        posts: weaker.posts.clone(),
        post_bay_m,
        post_stiffness_n_per_m2: stiffness(weaker),
    })
}

/// Stations beside the posts and at the ends of the rows [m]: there the
/// local bending moment of roof and lower shell is largest.
pub fn post_stations(fuselage: &Fuselage) -> Vec<f64> {
    let mut xs = Vec::new();
    for cutout in fuselage.cutouts.iter().filter(|c| c.z_below_m.is_some()) {
        let middle = 0.5 * (cutout.x_start_m + cutout.x_end_m);
        for side in [CutoutSide::Left, CutoutSide::Right] {
            let Some(row) = side_row(fuselage, side, middle) else {
                continue;
            };
            // an end at an open cockpit: just inside the row
            let inner = |x: f64, closed: bool, sign: f64| {
                if closed {
                    x
                } else {
                    x + sign * POST_STATION_OFFSET_M
                }
            };
            xs.push(inner(row.start_m, row.closed[0], 1.0));
            xs.push(inner(row.end_m, row.closed[1], -1.0));
            for post in &row.posts {
                xs.push(post.x_m - POST_STATION_OFFSET_M);
                xs.push(post.x_m + POST_STATION_OFFSET_M);
            }
        }
    }
    xs.sort_by(f64::total_cmp);
    xs.dedup_by(|a, b| (*a - *b).abs() < 0.5 * POST_STATION_OFFSET_M);
    xs
}

/// Whether the opening edges at x or the posts of the row differ between
/// the sides (both are treated alike).
pub fn asymmetric(fuselage: &Fuselage, x: f64) -> bool {
    let key = |side| {
        side_row(fuselage, side, x).map(|row| {
            let posts: Vec<_> = row.posts.iter().map(|p| (p.x_m, p.width_m)).collect();
            (row.edges_m, posts)
        })
    };
    key(CutoutSide::Left) != key(CutoutSide::Right)
}
