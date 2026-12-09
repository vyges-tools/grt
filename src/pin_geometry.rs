// SPDX-License-Identifier: Apache-2.0
//! `PinGeometry` (OpenROAD #12254, in the b6cfa691 pin): which edge of its cell (or of the die) a
//! pin faces, how far a point lies toward that edge, and which same-net instance terminal's metal
//! covers a port. Shared by FastRoute's pins ([`crate::pins`]) and CUGR's access points
//! ([`crate::cugr`]).
//!
//! Pure: the database walk hands over the boxes; the rules are here, in the reference's order.

use crate::pins::PinEdge;
use crate::Rect;

/// `distanceToEdge`: how far a box lies inside the bounds from one edge (`none`: `i32::MAX`).
fn distance_to_edge(bounds: Rect, b: Rect, edge: PinEdge) -> i32 {
    match edge {
        PinEdge::North => bounds.y_max - b.y_max,
        PinEdge::South => b.y_min - bounds.y_min,
        PinEdge::East => bounds.x_max - b.x_max,
        PinEdge::West => b.x_min - bounds.x_min,
        PinEdge::None => i32::MAX,
    }
}

/// `isClosestEdge`: the box is at least as near `edge` as any other edge — a TIE counts, so a box
/// can be closest to two edges at once.
pub fn is_closest_edge(bounds: Rect, b: Rect, edge: PinEdge) -> bool {
    let min = [PinEdge::North, PinEdge::South, PinEdge::East, PinEdge::West].into_iter().map(|e| distance_to_edge(bounds, b, e)).min().expect("four edges");
    distance_to_edge(bounds, b, edge) == min
}

/// `findClosestEdge`: the first closest edge in the order north, south, east, west.
fn find_closest_edge(bounds: Rect, b: Rect) -> PinEdge {
    [PinEdge::North, PinEdge::South, PinEdge::East].into_iter().find(|&e| is_closest_edge(bounds, b, e)).unwrap_or(PinEdge::West)
}

/// `findPinEdge`: each box votes for its closest edge; the most votes wins, ties in the order
/// north, south, east, west (no box: north).
pub fn find_pin_edge(bounds: Rect, boxes: &[Rect]) -> PinEdge {
    let (mut n, mut s, mut e, mut w) = (0, 0, 0, 0);
    for &b in boxes {
        match find_closest_edge(bounds, b) {
            PinEdge::North => n += 1,
            PinEdge::South => s += 1,
            PinEdge::East => e += 1,
            _ => w += 1,
        }
    }
    let most = n.max(s).max(e).max(w);
    if most == n {
        PinEdge::North
    } else if most == s {
        PinEdge::South
    } else if most == e {
        PinEdge::East
    } else {
        PinEdge::West
    }
}

/// `coordinateTowardEdge`: larger is nearer the edge (y for north, −y for south, x for east, −x
/// for west; 0 for none).
pub fn coordinate_toward_edge(edge: PinEdge, (x, y): (i32, i32)) -> i32 {
    match edge {
        PinEdge::North => y,
        PinEdge::South => -y,
        PinEdge::East => x,
        PinEdge::West => -x,
        PinEdge::None => 0,
    }
}

/// `findCoveringITerm`, the rule: the FIRST candidate (the net's instance terminals in
/// `getITerms()` order) on a placed instance whose shapes contain EVERY port shape, each by a
/// shape on the same layer (`Rect::contains`, inclusive). A port with no shape has none.
///
/// `port_shapes`: the port's routing-layer boxes over its PLACED pins, as `(layer, rect)`;
/// `candidates`: per instance terminal, whether its instance is placed and its master pin boxes
/// transformed, as `(layer, rect)`.
pub fn covering_iterm(port_shapes: &[(i64, Rect)], candidates: &[(bool, Vec<(i64, Rect)>)]) -> Option<usize> {
    if port_shapes.is_empty() {
        return None;
    }
    let contains = |o: Rect, r: Rect| o.x_min <= r.x_min && o.y_min <= r.y_min && o.x_max >= r.x_max && o.y_max >= r.y_max;
    candidates.iter().position(|(placed, pin_shapes)| *placed && port_shapes.iter().all(|&(pl, pr)| pin_shapes.iter().any(|&(l, r)| l == pl && contains(r, pr))))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn r(x0: i32, y0: i32, x1: i32, y1: i32) -> Rect {
        Rect::new(x0, y0, x1, y1)
    }

    /// Rule (`isClosestEdge`, OpenROAD #12254): a tie counts for both edges.
    #[test]
    fn a_corner_box_is_closest_to_two_edges() {
        let bounds = r(0, 0, 100, 100);
        let corner = r(90, 90, 100, 100);
        assert!(is_closest_edge(bounds, corner, PinEdge::North));
        assert!(is_closest_edge(bounds, corner, PinEdge::East));
        assert!(!is_closest_edge(bounds, corner, PinEdge::South));
    }

    /// Rule (`findPinEdge`): most votes; ties north, south, east, west; a box's own tie votes
    /// for the first of its edges in that order.
    #[test]
    fn the_edge_is_voted_with_ties_in_order() {
        let bounds = r(0, 0, 100, 100);
        assert_eq!(find_pin_edge(bounds, &[r(0, 40, 5, 60), r(0, 10, 5, 20), r(95, 40, 100, 60)]), PinEdge::West);
        assert_eq!(find_pin_edge(bounds, &[r(0, 40, 5, 60), r(95, 40, 100, 60)]), PinEdge::East);
        assert_eq!(find_pin_edge(bounds, &[r(90, 90, 100, 100)]), PinEdge::North);
        assert_eq!(find_pin_edge(bounds, &[]), PinEdge::North);
    }

    #[test]
    fn toward_the_edge_is_larger() {
        assert_eq!(coordinate_toward_edge(PinEdge::South, (3, 7)), -7);
        assert_eq!(coordinate_toward_edge(PinEdge::West, (3, 7)), -3);
        assert_eq!(coordinate_toward_edge(PinEdge::None, (3, 7)), 0);
    }

    /// Rule (`findCoveringITerm`): every port shape inside one same-layer shape of the terminal,
    /// placed instances only, the first such terminal.
    #[test]
    fn a_port_on_an_iterms_metal_is_covered_by_it() {
        let port = [(3, r(10, 10, 20, 20))];
        let other_layer = (true, vec![(2, r(0, 0, 50, 50))]);
        let unplaced = (false, vec![(3, r(0, 0, 50, 50))]);
        let covers = (true, vec![(2, r(0, 0, 5, 5)), (3, r(10, 10, 20, 20))]);
        assert_eq!(covering_iterm(&port, &[other_layer.clone(), unplaced, covers.clone(), covers]), Some(2));
        assert_eq!(covering_iterm(&port, &[other_layer]), None);
        assert_eq!(covering_iterm(&[], &[(true, vec![(3, r(0, 0, 50, 50))])]), None);
        // Two port shapes: each must be covered.
        let two = [(3, r(10, 10, 20, 20)), (3, r(60, 60, 70, 70))];
        assert_eq!(covering_iterm(&two, &[(true, vec![(3, r(0, 0, 50, 50))])]), None);
    }
}
