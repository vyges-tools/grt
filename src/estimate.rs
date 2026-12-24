// SPDX-License-Identifier: Apache-2.0
//! Stage R6 — laying down the first usage estimate, before anything is routed.
//!
//! Every segment contributes to a 2D usage grid, and only then does L-routing look at it. The
//! two passes are separate on purpose: a fused loop would route the first net against an
//! incomplete picture of everyone else's demand.

use crate::rsmt::Segment;

/// The estimated-demand grid: one accumulator per horizontal and per vertical edge.
///
/// ⚠️ **The accumulator is floating point, not integral**, because a diagonal segment contributes
/// *half* its cost to each of four runs.
///
/// ⛔ **The two arrays have DIFFERENT shapes, and neither is the cell grid.** Edges live between
/// cells, so on an `x × y` grid there are `(x-1) × y` horizontal edges and `x × (y-1)` vertical
/// ones. The reference's accessors do **no bounds checking**, so reading the missing last column
/// or row returns whatever is in memory — which is how this was found: a first capture dumped
/// `h` at `x = x_grids - 1` and got `4.7e170`.
#[derive(Debug, Clone, PartialEq)]
pub struct EstimateGrid {
    pub x_grids: usize,
    pub y_grids: usize,
    h: Vec<f64>,
    v: Vec<f64>,
    /// Committed demand, as distinct from the estimate above.
    ///
    /// ⚠️ The two are separate all the way through the estimating stages; the estimate is folded
    /// into this one only when the router switches to maze routing, and it is **added**, not
    /// moved — the estimate is left in place.
    ///
    /// ⛔ **`uint16_t`, as the reference's `Edge::usage`.** Every charge is `usage += double`: the sum
    /// is formed in double and converted back, truncating toward zero — see [`charge_u16`].
    usage_h: Vec<u16>,
    usage_v: Vec<u16>,
    /// Demand carried over from the previous round, and how many rounds an edge has been
    /// congested. Both feed the congestion history the maze router consults.
    ///
    /// ⛔ `last_usage` is `int16_t` in the reference, not a float.
    last_usage_h: Vec<i16>,
    last_usage_v: Vec<i16>,
    /// ⛔ `int16_t`, as the reference's `Edge::congCNT`.
    cong_cnt_h: Vec<i16>,
    cong_cnt_v: Vec<i16>,
}

impl EstimateGrid {
    pub fn new(x_grids: usize, y_grids: usize) -> Self {
        EstimateGrid {
            x_grids,
            y_grids,
            h: vec![0.0; x_grids.saturating_sub(1) * y_grids],
            v: vec![0.0; x_grids * y_grids.saturating_sub(1)],
            usage_h: vec![0; x_grids.saturating_sub(1) * y_grids],
            usage_v: vec![0; x_grids * y_grids.saturating_sub(1)],
            last_usage_h: vec![0; x_grids.saturating_sub(1) * y_grids],
            last_usage_v: vec![0; x_grids * y_grids.saturating_sub(1)],
            cong_cnt_h: vec![0; x_grids.saturating_sub(1) * y_grids],
            cong_cnt_v: vec![0; x_grids * y_grids.saturating_sub(1)],
        }
    }

    /// Demand carried over from the previous round on the edge leaving `(x, y)`.
    pub fn last_usage_h(&self, x: usize, y: usize) -> i16 {
        self.last_usage_h[y * self.h_columns() + x]
    }
    pub fn last_usage_v(&self, x: usize, y: usize) -> i16 {
        self.last_usage_v[y * self.x_grids + x]
    }
    /// How many rounds the edge leaving `(x, y)` has been counted congested.
    pub fn cong_cnt_h(&self, x: usize, y: usize) -> i16 {
        self.cong_cnt_h[y * self.h_columns() + x]
    }
    pub fn cong_cnt_v(&self, x: usize, y: usize) -> i16 {
        self.cong_cnt_v[y * self.x_grids + x]
    }
    /// The congestion history of one edge, `(last_usage, congCNT)`, for the stages that update it.
    pub fn history_mut(&mut self, horizontal: bool, x: usize, y: usize) -> (&mut i16, &mut i16) {
        if horizontal {
            let i = y * self.h_columns() + x;
            (&mut self.last_usage_h[i], &mut self.cong_cnt_h[i])
        } else {
            let i = y * self.x_grids + x;
            (&mut self.last_usage_v[i], &mut self.cong_cnt_v[i])
        }
    }

    /// Clear the estimate on every edge — the reference's `InitEstUsage`.
    ///
    /// ⚠️ **Every edge, including ones no net ever reached.** The committed demand is untouched.
    pub fn init_est_usage(&mut self) {
        self.h.fill(0.0);
        self.v.fill(0.0);
    }

    /// Clear the carried-over demand, and the congestion counts on the first pass — the
    /// reference's `InitLastUsage`.
    ///
    /// ⛔ **The `2` arm is dead arithmetic, and it is destroying real data to get there.** The
    /// reference zeroes `last_usage` on every edge and then, for that arm alone, multiplies it by
    /// `0.2` — a value the line above has already set to zero. Measured on the design that
    /// reaches it: **647 of 2,380 edges carry a non-zero carried-over demand on entry, and every
    /// one is zero by the time the multiply runs.**
    ///
    /// ⟹ The arm reads as an intent to **retain a fifth** of the previous round's demand, which
    /// the unconditional zeroing defeats. Transcribed as the no-op it actually is; the divergence
    /// is recorded rather than silently "fixed", because guessing the intent would change results.
    pub fn init_last_usage(&mut self, up_type: i32) {
        self.last_usage_h.fill(0);
        self.last_usage_v.fill(0);
        match up_type {
            1 => {
                self.cong_cnt_h.fill(0);
                self.cong_cnt_v.fill(0);
            }
            2 => { /* `last_usage * 0.2` on a field just zeroed */ }
            _ => {}
        }
    }

    /// Committed horizontal demand on the edge leaving cell `(x, y)` — `getUsageH`, a `uint16_t`.
    pub fn usage_h(&self, x: usize, y: usize) -> u16 {
        self.usage_h[y * self.h_columns() + x]
    }
    /// Committed vertical demand on the edge leaving cell `(x, y)` — `getUsageV`.
    pub fn usage_v(&self, x: usize, y: usize) -> u16 {
        self.usage_v[y * self.x_grids + x]
    }

    /// Charge one horizontal edge's committed demand — the reference's `updateUsageH`.
    ///
    /// ⚠️ A single edge, not a run: the walk that uses this charges each step as it takes it.
    pub fn update_usage_h(&mut self, x: i32, y: i32, amount: f64) {
        let i = y as usize * self.h_columns() + x as usize;
        self.usage_h[i] = charge_u16(self.usage_h[i], amount);
    }
    /// Charge one vertical edge's committed demand — the reference's `updateUsageV`.
    pub fn update_usage_v(&mut self, x: i32, y: i32, amount: f64) {
        let i = y as usize * self.x_grids + x as usize;
        self.usage_v[i] = charge_u16(self.usage_v[i], amount);
    }

    /// Fold the estimate into the committed demand — the reference's `addEstUsageToUsage`.
    ///
    /// ⛔ **Adds rather than replaces, and leaves the estimate untouched.** Every edge is visited,
    /// including ones no net ever reached.
    pub fn add_est_usage_to_usage(&mut self) {
        for (u, e) in self.usage_h.iter_mut().zip(self.h.iter()) {
            *u = charge_u16(*u, *e);
        }
        for (u, e) in self.usage_v.iter_mut().zip(self.v.iter()) {
            *u = charge_u16(*u, *e);
        }
    }
    /// Number of horizontal edges across: one fewer than the cell columns.
    pub fn h_columns(&self) -> usize {
        self.x_grids.saturating_sub(1)
    }
    /// Number of vertical edges down: one fewer than the cell rows.
    pub fn v_rows(&self) -> usize {
        self.y_grids.saturating_sub(1)
    }
    /// Demand on the horizontal edge leaving cell `(x, y)`. Panics past the last edge, where the
    /// reference would read out of bounds silently.
    pub fn h(&self, x: usize, y: usize) -> f64 {
        assert!(x < self.h_columns(), "no horizontal edge at x={x}; there are {}", self.h_columns());
        self.h[y * self.h_columns() + x]
    }
    /// Demand on the vertical edge leaving cell `(x, y)`.
    pub fn v(&self, x: usize, y: usize) -> f64 {
        assert!(y < self.v_rows(), "no vertical edge at y={y}; there are {}", self.v_rows());
        self.v[y * self.x_grids + x]
    }
    fn add_h(&mut self, x: usize, y: usize, amount: f64) {
        let i = y * self.h_columns() + x;
        self.h[i] += amount;
    }
    fn add_v(&mut self, x: usize, y: usize, amount: f64) {
        let i = y * self.x_grids + x;
        self.v[i] += amount;
    }

    /// Add demand along a horizontal run, from `x1` to `x2` on row `y`.
    ///
    /// ⚠️ **Half-open**: the edge leaving the last cell is not charged, because the run ends
    /// there. `x1 <= x2` is guaranteed by the segment ordering upstream.
    pub fn update_h(&mut self, x1: i32, x2: i32, y: i32, amount: f64) {
        for x in x1..x2 {
            self.add_h(x as usize, y as usize, amount);
        }
    }
    /// Add demand along a vertical run, from `y1` to `y2` in column `x`.
    pub fn update_v(&mut self, x: i32, y1: i32, y2: i32, amount: f64) {
        for y in y1..y2 {
            self.add_v(x as usize, y as usize, amount);
        }
    }
}

/// The 2D usage surface a routing step reads and writes — `graph2d_`'s `getEstUsage*`,
/// `updateEstUsage*` and the committed `updateUsageH/V`.
///
/// ⛔ **The reference's updaters charge through the NDR-aware cost**, per edge. The plain
/// [`EstimateGrid`] charges the amount as given, which is what the cost does for a net of edge
/// cost 1; [`crate::graph2d::NetUsage`] charges an NDR net the way the reference does. A step
/// written against this trait takes either.
pub trait Usage2d {
    /// Demand on the horizontal edge leaving cell `(x, y)`.
    fn h(&self, x: usize, y: usize) -> f64;
    /// Demand on the vertical edge leaving cell `(x, y)`.
    fn v(&self, x: usize, y: usize) -> f64;
    /// Charge `x1..x2` on row `y`, one edge at a time in increasing `x`.
    fn update_h(&mut self, x1: i32, x2: i32, y: i32, amount: f64);
    /// Charge `y1..y2` in column `x`, one edge at a time in increasing `y`.
    fn update_v(&mut self, x: i32, y1: i32, y2: i32, amount: f64);
    /// Charge ONE horizontal edge's committed usage — `updateUsageH(x, y, net, usage)`.
    fn update_usage_h(&mut self, x: i32, y: i32, amount: f64);
    /// Charge ONE vertical edge's committed usage — `updateUsageV(x, y, net, usage)`.
    fn update_usage_v(&mut self, x: i32, y: i32, amount: f64);

    /// `getUsageNDRAware(net, x, y, direction, usage)` — the usage of an edge as the routing net
    /// sees it when it prices a route (OpenROAD #11963).
    ///
    /// ⛔ A net that would leave the edge short of NDR tracks (`getNDRDeficitIfRouted > 0`) sees
    /// it as at least `capacity − 1 + 100 × deficit`; every other net, and every grid that has no
    /// NDR ledger, sees `usage` unchanged.
    fn ndr_aware(&self, _x: usize, _y: usize, _horizontal: bool, usage: f64) -> f64 {
        usage
    }
    /// `hasNDRDeficit(x, y, direction)` — whether some NDR net on the edge fits no layer there.
    /// A grid without an NDR ledger has none.
    fn has_ndr_deficit(&self, _x: usize, _y: usize, _horizontal: bool) -> bool {
        false
    }
    /// `getEstUsageRedH(net, x, y)` — estimate plus reduction, through [`Usage2d::ndr_aware`].
    fn est_red_h(&self, x: usize, y: usize, red: u16) -> f64 {
        self.ndr_aware(x, y, true, self.h(x, y) + f64::from(red))
    }
    /// `getEstUsageRedV(net, x, y)`.
    fn est_red_v(&self, x: usize, y: usize, red: u16) -> f64 {
        self.ndr_aware(x, y, false, self.v(x, y) + f64::from(red))
    }
}

/// `uint16_t usage += double amount` — the sum formed in double, then converted back.
///
/// ⛔ The conversion truncates toward zero. Outside `0..65536` it is undefined in C++; x86-64 compiles
/// it as a 32-bit truncating convert whose low 16 bits are kept, so a sum that goes negative WRAPS.
/// That is what this does (Rust's own `as u16` on a float would saturate instead).
pub fn charge_u16(usage: u16, amount: f64) -> u16 {
    (f64::from(usage) + amount) as i32 as u16
}

impl Usage2d for EstimateGrid {
    fn h(&self, x: usize, y: usize) -> f64 {
        EstimateGrid::h(self, x, y)
    }
    fn v(&self, x: usize, y: usize) -> f64 {
        EstimateGrid::v(self, x, y)
    }
    fn update_h(&mut self, x1: i32, x2: i32, y: i32, amount: f64) {
        EstimateGrid::update_h(self, x1, x2, y, amount)
    }
    fn update_v(&mut self, x: i32, y1: i32, y2: i32, amount: f64) {
        EstimateGrid::update_v(self, x, y1, y2, amount)
    }
    fn update_usage_h(&mut self, x: i32, y: i32, amount: f64) {
        EstimateGrid::update_usage_h(self, x, y, amount)
    }
    fn update_usage_v(&mut self, x: i32, y: i32, amount: f64) {
        EstimateGrid::update_usage_v(self, x, y, amount)
    }
}

/// Charge one segment's demand onto the grid.
///
/// Three cases, and the third is the one with a rule in it:
///
/// | segment | charged |
/// | --- | --- |
/// | vertical (`x1 == x2`) | the full cost, down one column |
/// | horizontal (`y1 == y2`) | the full cost, along one row |
/// | diagonal | ⛔ **HALF the cost, four times** — down *both* columns and along *both* rows |
///
/// ⛔ **The diagonal case is the whole point of estimating.** The segment will eventually be
/// routed as an L, one way or the other, and which way is not known yet — so both possible paths
/// are charged at half weight. Charging the full cost to one of them would bias every later
/// decision toward the other.
///
/// ⚠️ **Only `y` is normalised, never `x`.** That is not an oversight: segments arrive ordered by
/// x alone, so `x1 <= x2` already holds while `y` may run either way. An upstream change to
/// lexicographic ordering would silently break this.
///
/// ⚠️ The halving is a **float** division of an `i8` cost. Both `f32` and `f64` represent
/// `i8 / 2` exactly, so the width does not change the answer here — stated rather than assumed.
pub fn estimate_one_seg<G: Usage2d + ?Sized>(grid: &mut G, seg: &Segment) {
    let cost = seg.edge_cost as f64;
    let (ymin, ymax) = (seg.y1.min(seg.y2), seg.y1.max(seg.y2));

    if seg.x1 == seg.x2 {
        grid.update_v(seg.x1, ymin, ymax, cost);
    } else if seg.y1 == seg.y2 {
        grid.update_h(seg.x1, seg.x2, seg.y1, cost);
    } else {
        let half = cost / 2.0;
        grid.update_v(seg.x1, ymin, ymax, half);
        grid.update_v(seg.x2, ymin, ymax, half);
        grid.update_h(seg.x1, seg.x2, seg.y1, half);
        grid.update_h(seg.x1, seg.x2, seg.y2, half);
    }
}

/// Whether a segment needs L-routing at all.
///
/// ⚠️ **Only diagonal segments are L-routed.** A straight one is already its own route, and the
/// estimate pass has charged it in full.
pub fn needs_l_route(seg: &Segment) -> bool {
    seg.x1 != seg.x2 && seg.y1 != seg.y2
}

/// The first-time estimate pass over every net's segments.
///
/// ⛔ **This is pass ONE of TWO, and they are separate for a reason.** Every segment of every net
/// is estimated before any segment is L-routed, so the first net routes against the complete
/// picture of demand rather than against a grid that only its predecessors have filled in. Fusing
/// the loops changes every routing decision after the first net.
pub fn estimate_all(grid: &mut EstimateGrid, nets: &[Vec<Segment>]) {
    for segments in nets {
        for seg in segments {
            estimate_one_seg(grid, seg);
        }
    }
}

/// The fraction of an edge's capacity below which congestion costs nothing.
///
/// ⛔ **`f32`, and that is load-bearing.** The reference computes the bound as
/// `float LB = 0.9; lb = LB * capacity`, in single precision, and only then compares it against a
/// `double` demand. `0.9f32` is `0.899999976…`, and the product is rounded to `f32` too — so the
/// gap depends on the capacity: at 13 the bounds are `11.6999998` (f32) and `11.7` (f64), while at
/// 10, 20 or 30 the f32 product rounds to exactly `9`, `18`, `27` and there is no gap at all. A
/// demand landing in a gap overflows under one and not the other. (Corrected 2026-09-21: an earlier
/// version of this comment claimed `8.99999976` at capacity 10.)
///
/// ⬜ **Kept in `f32` because that is what the reference does, NOT because a difference has been
/// observed.** Recomputing the bound in `f64` passes every reference check on the designs scored
/// so far — no demand lands in the gap. The threshold genuinely differs; the *behaviour*
/// difference is unwitnessed, and saying so beats implying it was caught.
pub const CAPACITY_LOWER_BOUND_FRACTION: f32 = 0.9;

/// The congestion-free allowance for an edge of the given capacity.
pub fn capacity_lower_bound(capacity: i32) -> f32 {
    CAPACITY_LOWER_BOUND_FRACTION * capacity as f32
}

/// Which way a diagonal segment bends.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LShape {
    /// Up the first column, then across the far row — the reference's `xFirst == false`.
    YFirst,
    /// Across the near row, then up the far column — the reference's `xFirst == true`.
    XFirst,
}

/// Congestion cost of one edge: demand above the allowance, and nothing below it.
///
/// ⚠️ **Demand includes the edge's blockage**, not just routing demand — the reference adds the
/// reduction term before comparing. ⚠️ The bound is `f32` and widens here; see
/// [`CAPACITY_LOWER_BOUND_FRACTION`].
pub fn congestion_cost(demand: f64, blockage: u16, lower_bound: f32) -> f64 {
    (demand + blockage as f64 - lower_bound as f64).max(0.0)
}

/// Choose which way a diagonal segment bends, by comparing the congestion on the two L paths.
///
/// The two candidates share their endpoints and differ in where they turn:
///
/// | shape | path | cost is |
/// | --- | --- | --- |
/// | [`LShape::YFirst`] | up column `x1`, then along row `y2` | column `x1` + row `y2` |
/// | [`LShape::XFirst`] | along row `y1`, then up column `x2` | column `x2` + row `y1` |
///
/// ⛔ **A TIE picks `XFirst`.** The comparison is a strict `costL1 < costL2`, so equal costs fall
/// to the else. Writing it as `<=` flips every tied segment, and ties are common because most
/// edges carry no congestion at all and contribute zero to both sides.
pub fn choose_l_shape(cost_y_first: f64, cost_x_first: f64) -> LShape {
    if cost_y_first < cost_x_first {
        LShape::YFirst
    } else {
        LShape::XFirst
    }
}

/// Commit a bend: give the chosen path the other half of the cost and take it back from the one
/// not taken.
///
/// ⚠️ The estimate pass charged **half** to each candidate. Committing adds another half to the
/// winner and subtracts a half from the loser, which leaves the winner at full cost and the loser
/// at zero — without either ever being recomputed from scratch.
pub fn commit_l_shape<G: Usage2d + ?Sized>(grid: &mut G, seg: &Segment, shape: LShape) {
    let half = seg.edge_cost as f64 / 2.0;
    let (ymin, ymax) = (seg.y1.min(seg.y2), seg.y1.max(seg.y2));
    match shape {
        LShape::YFirst => {
            grid.update_v(seg.x1, ymin, ymax, half);
            grid.update_v(seg.x2, ymin, ymax, -half);
            grid.update_h(seg.x1, seg.x2, seg.y2, half);
            grid.update_h(seg.x1, seg.x2, seg.y1, -half);
        }
        LShape::XFirst => {
            grid.update_h(seg.x1, seg.x2, seg.y1, half);
            grid.update_h(seg.x1, seg.x2, seg.y2, -half);
            grid.update_v(seg.x2, ymin, ymax, half);
            grid.update_v(seg.x1, ymin, ymax, -half);
        }
    }
}

/// One edge whose committed demand has run past what the check allows.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UsageViolation {
    pub x: usize,
    pub y: usize,
    pub horizontal: bool,
    pub usage: f64,
    pub limit: i32,
}

/// How many times a layer's capacity an edge may carry before the check fires.
const MAX_USAGE_MULTIPLIER: i32 = 100;

/// Check no edge's committed demand has run away — the reference's `check2DEdgesUsage`.
///
/// ⚠️ **Strictly greater than the limit**, and the limit is a whole multiple of the capacity, so
/// an edge sitting exactly on it passes.
///
/// The reference raises an error at the FIRST offending edge (GRT-228 horizontal, GRT-229
/// vertical) and stops. Violations are returned here instead, IN THE REFERENCE'S ORDER: every
/// horizontal edge before any vertical one, each direction in (x, y) order — its used-grid sets are
/// `std::set<std::pair<int,int>>` of `{x, y}`. So the first element is the one it reports.
pub fn check_2d_edges_usage(
    grid: &EstimateGrid,
    h_capacity: i32,
    v_capacity: i32,
) -> Vec<UsageViolation> {
    let mut out = Vec::new();
    let (h_limit, v_limit) = (MAX_USAGE_MULTIPLIER * h_capacity, MAX_USAGE_MULTIPLIER * v_capacity);
    for x in 0..grid.h_columns() {
        for y in 0..grid.y_grids {
            let usage = f64::from(grid.usage_h(x, y));
            if usage > f64::from(h_limit) {
                out.push(UsageViolation { x, y, horizontal: true, usage, limit: h_limit });
            }
        }
    }
    for x in 0..grid.x_grids {
        for y in 0..grid.v_rows() {
            let usage = f64::from(grid.usage_v(x, y));
            if usage > f64::from(v_limit) {
                out.push(UsageViolation { x, y, horizontal: false, usage, limit: v_limit });
            }
        }
    }
    out
}

/// What `-allow_congestion` makes of the edge-usage guard's findings (`setAllowCongestion`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CongestionPolicy {
    /// No `-allow_congestion`: the first offending edge is an error and the route stops.
    Stop,
    /// `-allow_congestion`: every offending edge is a warning and the route goes on.
    Allow,
}

/// One call's outcome — the branch inside the reference's `check2DEdgesUsage`.
#[derive(Debug, PartialEq)]
pub enum EdgeUsageVerdict<'a> {
    Clean,
    /// Every offending edge, in the guard's order, each one warning line.
    Warn(&'a [UsageViolation]),
    /// The first offending edge's error line; the route stops there.
    Stop(String),
}

/// The message code (tool, id) and text of one offending edge under `policy`.
///
/// ⛔ Upstream 3ab8fb9dc7 / b39453a7ac: the WARNING ids are 251 (horizontal) and 299 (vertical),
/// the ERROR ids 228 and 229 — separate ids because each id has one call site. The text is the
/// same for all four, and `usage` prints as the integer the reference reads (`getUsageH/V`).
pub fn edge_usage_message(v: &UsageViolation, policy: CongestionPolicy) -> (&'static str, u16, String) {
    let (tool, id) = match (policy, v.horizontal) {
        (CongestionPolicy::Allow, true) => ("GRT", 251),
        (CongestionPolicy::Allow, false) => ("GRT", 299),
        (CongestionPolicy::Stop, true) => ("GRT", 228),
        (CongestionPolicy::Stop, false) => ("GRT", 229),
    };
    let dir = if v.horizontal { "Horizontal" } else { "Vertical" };
    (tool, id, format!("{dir} edge usage exceeds the maximum allowed. ({}, {}) usage={} limit={}", v.x, v.y, v.usage as i64, v.limit))
}

/// Decide one guard call from its violations (in [`check_2d_edges_usage`]'s order).
///
/// ⛔ Without `-allow_congestion` the reference's `logger_->error` throws at the FIRST offending
/// edge; with it, it warns at every one and returns.
pub fn edge_usage_verdict(viol: &[UsageViolation], policy: CongestionPolicy) -> EdgeUsageVerdict<'_> {
    match (viol.first(), policy) {
        (None, _) => EdgeUsageVerdict::Clean,
        (Some(_), CongestionPolicy::Allow) => EdgeUsageVerdict::Warn(viol),
        (Some(v), CongestionPolicy::Stop) => {
            let (tool, id, text) = edge_usage_message(v, policy);
            EdgeUsageVerdict::Stop(format!("{tool}-{id:04}: {text}"))
        }
    }
}

/// The edge-usage guard across one run: it decides each call and holds the warnings until the
/// sequencer writes them, so they land between the log lines in the reference's place.
///
/// ⛔ `check2DEdgesUsage` runs at EVERY overflow scan — `convertToMazeroute`, `getOverflow2D`,
/// `getOverflow2Dmaze` — not only after R11: the reference's congestion4 probe with
/// `-allow_congestion` repeats 83 of its 918 vertical edges before the 1000-message limit.
/// ⚠️ `getOverflow2D` checks a second time when `needsEstimatedUsageScan` sends it to
/// `scanOverflow2D`; not modelled — committed usage is zero before R11 on a full route, and an
/// incremental route refuses on any warning.
#[derive(Debug)]
pub struct EdgeUsageGuard {
    pub h_capacity: i32,
    pub v_capacity: i32,
    pub policy: CongestionPolicy,
    pending: std::cell::RefCell<Vec<UsageViolation>>,
}

impl EdgeUsageGuard {
    pub fn new(h_capacity: i32, v_capacity: i32, policy: CongestionPolicy) -> Self {
        EdgeUsageGuard { h_capacity, v_capacity, policy, pending: std::cell::RefCell::new(Vec::new()) }
    }

    /// One `check2DEdgesUsage` call on the grid's committed usage.
    pub fn check(&self, grid: &EstimateGrid) -> Result<(), String> {
        self.record(&check_2d_edges_usage(grid, self.h_capacity, self.v_capacity))
    }

    /// Decide one call whose violations are already in hand (R11 has them from the conversion).
    pub fn record(&self, viol: &[UsageViolation]) -> Result<(), String> {
        match edge_usage_verdict(viol, self.policy) {
            EdgeUsageVerdict::Clean => Ok(()),
            EdgeUsageVerdict::Warn(w) => {
                self.pending.borrow_mut().extend_from_slice(w);
                Ok(())
            }
            EdgeUsageVerdict::Stop(e) => Err(e),
        }
    }

    /// The warnings since the last take, in call order.
    pub fn take(&self) -> Vec<UsageViolation> {
        std::mem::take(&mut *self.pending.borrow_mut())
    }
}

/// Remember each edge's routed length for the next round — the reference's `SaveLastRouteLen`.
///
/// ⚠️ This is the value the critical-net rip-up arm divides by. An edge whose length was never
/// saved reads back as zero, which is exactly why that arm treats a zero previous length as
/// "not configured" rather than dividing by it.
pub fn save_last_route_len(routelens: &[i32], last_routelens: &mut [i32]) {
    last_routelens.copy_from_slice(routelens);
}

#[cfg(kani)]
#[path = "proofs/estimate.rs"]
mod proofs;
