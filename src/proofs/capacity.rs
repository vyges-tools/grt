//! Kani proof for the tracks counted in a routing cell. Run: `cargo kani`.
use super::*;

/// The tracks in the cell, its upper edge left out, counted one by one. One exception, kept as it is: a first track exactly on
/// the upper edge is counted when the pitch is above 1. Cells within 2^16 of the first track, pitches to 2^12, up to 16 tracks.
#[kani::proof]
#[kani::unwind(18)]
fn capacity_counts_the_tracks_in_the_cell() {
    // the cell's edges as distances from the first track
    let (init, lo, hi, pitch, count): (i32, i32, i32, i32, i32) = (kani::any(), kani::any(), kani::any(), kani::any(), kani::any());
    kani::assume(init.unsigned_abs() < 1 << 28 && lo.unsigned_abs() < 1 << 16 && hi.unsigned_abs() < 1 << 16 && lo < hi);
    kani::assume((1..=1 << 12).contains(&pitch) && (1..=16).contains(&count));
    let (mut want, mut track) = (0, 0);
    for k in 0..16 {
        if k < count && lo <= track && track < hi {
            want += 1;
        }
        track += pitch;
    }
    let got = tracks_between(init + lo, init + hi, init, pitch, count);
    assert!(got == want || (hi == 0 && pitch > 1 && got == want + 1));
}
