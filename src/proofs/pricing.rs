//! Kani proofs for wire and via prices. Run: `cargo kani`.
use super::*;

/// The width of the layer that is priced, and none for a layer the rule does not list. Tables of up to four layers.
#[kani::proof]
#[kani::unwind(6)]
fn a_wire_takes_the_width_of_its_layer() {
    let (n, layer): (usize, i32) = (kani::any(), kani::any());
    kani::assume(n <= 4 && (-2..=6).contains(&layer));
    let widths: [Option<i32>; 4] = kani::any();
    let net = WireNet { ndr_width: kani::any(), min_layer: kani::any(), max_layer: kani::any() };
    let want = if layer >= 0 && (layer as usize) < n { widths[layer as usize] } else { None };
    assert!(net.on_layer(&widths[..n], layer) == WireNet { ndr_width: want, ..net });
}

/// The same both ways, 0 for no move, and from 1 to `BIG_INT` for a real one. A six-layer stack, every pair.
#[kani::proof]
#[kani::unwind(8)]
fn a_via_stack_costs_the_same_both_ways() {
    let t = TechLayers {
        dbu_per_micron: 1000,
        width: vec![170, 140, 140, 300, 300, 1600],
        resistance: vec![12.8, 0.125, 0.125, 0.047, 0.047, 0.0285],
        via_resistance: vec![Some(4.5), Some(3.41), Some(3.41), Some(0.38), Some(0.38), None],
    };
    let (a, b): (i32, i32) = (kani::any(), kani::any());
    kani::assume((0..6).contains(&a) && (0..6).contains(&b));
    let c = get_via_cost(&t, true, a, b);
    assert!(c == get_via_cost(&t, true, b, a));
    assert!(if a == b { c == 0 } else { (1..=BIG_INT).contains(&c) });
}
