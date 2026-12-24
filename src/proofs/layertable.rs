//! Kani proof for the layers a route may use: four layers and two steps, every direction, resource, cost and starting range. Run: `cargo kani`.
use super::*;

/// From -2 to 3.
fn small() -> i32 {
    let v: i32 = kani::any();
    kani::assume((-2..=3).contains(&v));
    v
}

/// The range only grows, only to a layer whose resource meets the net's cost at some step; a cell is barred or holds its layer's
/// resource.
#[kani::proof]
#[kani::unwind(6)]
fn the_range_grows_only_to_a_layer_that_meets_the_cost() {
    let dirs = [0; 4].map(|_: i32| match kani::any::<u8>() % 3 {
        0 => LayerDir::Vertical,
        1 => LayerDir::Horizontal,
        _ => LayerDir::Other,
    });
    let res: Vec<Vec<i32>> = vec![vec![small(), small()], vec![small(), small()], vec![small(), small()], vec![small(), small()]];
    let costs = [small(), small(), small(), small()];
    let vertical: [bool; 2] = kani::any();
    let (lo, hi): (usize, usize) = (kani::any(), kani::any());
    kani::assume(lo <= hi && hi < 4);
    let mut range = LayerRange { min_layer: lo, max_layer: hi };
    let inp = TableInputs { num_layers: 4, routelen: 2, step_is_vertical: &vertical, layer_dir: &dirs, resources: &res, layer_edge_cost: &costs, net_cost: small(), has_2d_overflow: kani::any() };
    let grid = build_layer_grid(&inp, &mut range);
    assert!(range.min_layer <= lo && range.max_layer >= hi && range.max_layer < 4);
    for l in 0..4 {
        for k in 0..2 {
            assert!(grid[l][k] == BARRED || grid[l][k] == res[l][k]);
        }
    }
    let met = |l: usize| res[l][0] >= inp.net_cost || res[l][1] >= inp.net_cost;
    assert!(range.min_layer == lo || met(range.min_layer));
    assert!(range.max_layer == hi || met(range.max_layer));
}
