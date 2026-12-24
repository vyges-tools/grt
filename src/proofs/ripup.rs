//! Kani proof for the congestion schedule. Run: `cargo kani`.
use super::*;

/// The threshold falls at every step, by at most 10, and stops at 0; each overflow is in one band.
#[kani::proof]
fn the_threshold_falls_to_zero_and_stays() {
    let (t, o): (i32, i32) = (kani::any(), kani::any());
    kani::assume((0..=1 << 16).contains(&t));
    let s = step_threshold_m(t);
    assert!(s >= 0 && t - s <= 10 && (s < t || t == 0));
    let band = if o > 2000 { (2, 10, None) } else if o < 500 { (5, 5, Some(-1)) } else { (2, 5, None) };
    assert!(cost_and_enlarge_step(o) == band);
}
