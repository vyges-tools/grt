//! Kani proof for the demand on an edge. Run: `cargo kani`.
use super::*;

/// Every usage and every cost: what is charged and given back leaves the usage as it was, through the wrap at both ends too.
#[kani::proof]
fn a_charge_given_back_restores_the_usage() {
    let (u, c): (u16, i8) = (kani::any(), kani::any());
    let cost = f64::from(c);
    assert!(charge_u16(charge_u16(u, cost), -cost) == u);
}
