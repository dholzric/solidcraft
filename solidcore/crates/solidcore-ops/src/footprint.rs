//! Whether a path seen in a sketch plane runs through the inside of a profile, not only along its
//! outline or through one of its corners.

/// Whether the polyline `path` runs through the inside of one of `regions` (each its outer loop
/// and then its holes, each loop a list of corners that closes back to its first), not only along
/// their outline or through one of its corners: a piece of it lies in a region farther than
/// `margin` from every loop, or it crosses a profile thinner than that from one side to the other.
/// With a `growth` above `margin` the regions are taken grown by it (the footprint of a profile
/// whose sides have leaned out that far): the path also runs inside where it comes nearer than
/// `growth` less `margin` to a loop.
#[must_use]
pub fn path_runs_inside(
    path: &[[f64; 2]],
    regions: &[Vec<Vec<[f64; 2]>>],
    margin: f64,
    growth: f64,
) -> bool {
    solidcore::geom::footprint::path_runs_inside(path, regions, margin, growth)
}
