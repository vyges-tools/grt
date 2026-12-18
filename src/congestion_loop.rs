// SPDX-License-Identifier: Apache-2.0
//! Stage R14 — run()'s congestion loop: the schedule around [`maze_route_msmd_sequential`].
//!
//! ⛔ The constants ARE the algorithm (flowchart §R14): every threshold, step and switch below is a
//! transcription of run(), in its order. The loop reports each maze pass it makes — the parameters
//! it computed and the state after — so a replay can check the schedule itself.
//!
//! ⚠️ Not transcribed, refused rather than guessed: the snapshot-batched convergence (the sequential
//! kernel keeps `snapshot_cleanup_active_` false).
//!
//! Soft-NDR demotion IS transcribed ([`soft_ndr_demotion`]): witnessed at the 4155ac31 pin by
//! `soft_ndr_4w_6s` (2 nets demoted at iteration 16) and `soft_ndr_escalation` (6 at iteration 12),
//! each firing once. Since OpenROAD #12039 (f11b4276 pin) the FIRST demotion restarts the loop from
//! the routing saved before iteration 1 ([`restore_initial_routes`]); those goldens moved upstream
//! and are re-captured in the heavy window.

use crate::brk_rsmt::{BrkGrid, NetState, RouteKind, RsmtNet, StTree};
use crate::estimate::Usage2d;
use crate::maze_msmd::{maze_route_msmd_sequential, MsmdParams};
use crate::mazecost::CostParams;
use crate::overflow2d::Overflow2DScan;

/// The reference's `BIG_INT`.
const BIG_INT: i32 = 1_000_000_000;

/// Which timer read a slack request is: a partial-slack call (`CalculatePartialSlack`), or an
/// `updateSlacks` call — before layer assignment, or in a 3D pass.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SlackRead {
    Partial,
    Update { is_3d_step: bool },
}

/// Computes the timer's slacks at one read (its kind and its index among reads of that kind), per
/// net id, from the routes as they stand.
pub type SlackFn<'a> = dyn Fn(SlackRead, usize, &[crate::brk_rsmt::NetState]) -> Result<Vec<f32>, String> + 'a;

/// The timer's answer to `getNetSlack`, per net id, as the partial-slack pass reads it.
#[derive(Clone, Copy)]
pub enum TimerSlack<'a> {
    /// No liberty library, or slacks not bound: a pass that reads them is refused.
    None,
    /// The same slacks at every call — no clock defined, so every net is unconstrained.
    Every(&'a [f32]),
    /// The timer's slacks captured at each `CalculatePartialSlack` call, in call order. ⛔ A call
    /// beyond the captured ones is refused, never answered with a stale capture.
    PerCall(&'a [Vec<f32>]),
    /// The timer itself, run at each read on the routes as they stand.
    Compute(&'a SlackFn<'a>),
}

impl std::fmt::Debug for TimerSlack<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            TimerSlack::None => write!(f, "None"),
            TimerSlack::Every(s) => write!(f, "Every({} nets)", s.len()),
            TimerSlack::PerCall(v) => write!(f, "PerCall({} calls)", v.len()),
            TimerSlack::Compute(_) => write!(f, "Compute"),
        }
    }
}

impl<'a> TimerSlack<'a> {
    /// The slacks for the `k`-th read of kind `read` (from 0), with the router's state as it is.
    pub fn for_call(&self, k: usize, read: SlackRead, state: &[crate::brk_rsmt::NetState]) -> Result<Option<std::borrow::Cow<'a, [f32]>>, String> {
        Ok(match *self {
            TimerSlack::None => None,
            TimerSlack::Every(s) => Some(std::borrow::Cow::Borrowed(s)),
            TimerSlack::PerCall(v) => v.get(k).map(|s| std::borrow::Cow::Borrowed(s.as_slice())),
            TimerSlack::Compute(f) => Some(std::borrow::Cow::Owned(f(read, k, state)?)),
        })
    }
}

/// What run() carries into the loop from the pattern and monotonic phases.
#[derive(Debug, Clone)]
pub struct LoopStart {
    /// `maxOverflow` after R10 — the `> 700` switch in the LV prologue reads it.
    pub pattern_max_overflow: i32,
    /// The last LV round: its logistic coefficient and its maze-overflow scan.
    pub logistic_coef: f32,
    pub scan: Overflow2DScan,
    /// `overflow_iterations_` (`-congestion_iterations`, 50 by default).
    pub overflow_iterations: i32,
    /// `critical_nets_percentage_` — a `float` in the reference.
    pub critical_nets_percentage: f32,
    /// Per net id, `getDbNet()->getNonDefaultRule() != nullptr` — the RULE, which the soft-NDR scan
    /// filters on (a net demoted keeps it; `NetState::soft_ndr` says it was demoted).
    pub has_ndr: Vec<bool>,
}

/// The schedule's values at one maze pass, beside the parameters it passed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LoopSchedule {
    pub up_type: i32,
    pub stop_dec: bool,
    pub thresh_m: i32,
    pub cost_step: i32,
    pub max_adj: i32,
    /// `updateCongestionHistory`'s inputs this iteration: `(up_type, ahth, stop_dec)`.
    pub history_args: (i32, i32, bool),
}

/// Which maze pass an event reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PassKind {
    /// The iteration's own pass.
    Main,
    /// The extra pass at `i == 20` (`maxOverflow < 150`, `past_cong > 200`).
    Extra20,
    /// The extra pass after `copyRS` (`i > 140`, or `i > 80` with `past_cong < 20`).
    ExtraCopyRs,
}

/// One maze pass as the loop makes it.
#[derive(Debug, Clone, Copy)]
pub enum LoopEvent {
    /// Before the iteration's own pass: the parameters, and the schedule that produced them.
    Before { params: MsmdParams, schedule: LoopSchedule },
    /// After any pass and its `getOverflow2Dmaze`.
    After { kind: PassKind, iter: i32, scan: Overflow2DScan },
    /// `applySoftNDR` demoted this net (by id), in demotion order.
    SoftNdr { net: usize },
}

/// What the loop leaves for the finalisation.
#[derive(Debug, Clone, PartialEq)]
pub struct LoopEnd {
    pub iterations: i32,
    pub scan: Overflow2DScan,
    pub minofl: i32,
    pub minoflrnd: i32,
    pub has_2d_overflow: bool,
    pub enlarge: i32,
    /// How often each branch no corpus loop reaches actually fired — so a replay can ASSERT the
    /// limitation instead of noting it.
    pub rare: RareBranches,
    /// The nets soft-NDR demotion demoted, in its order. ⚠️ Non-empty also means run()'s local
    /// `long_edge_len` became `BIG_INT` — the first 3D maze pass after layer assignment reads it.
    pub soft_ndr: Vec<usize>,
}

/// The loop's branches the corpus never exercises.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RareBranches {
    /// `total_overflow > 15000 && maxOverflow > 400`.
    pub escape_hatch: u32,
    /// Iterations that START in `upType` 4 or with `stopDEC` set — the late / low-congestion modes.
    /// ⚠️ Counted where they are CONSUMED: a 50-iteration loop sets `upType = 4` after its last pass
    /// (`i` reaches 51), which nothing reads.
    pub up_type4: u32,
    /// `copyRS` (`i > 140`, or `i > 80` with `past_cong < 20`).
    pub copy_rs: u32,
    /// `str_accu(25)` / `str_accu(40)` at `i == 35` / `50` on a heavily used grid.
    pub late_accu: u32,
    /// The `mazeRound` (500) cap.
    pub maze_round: u32,
    /// The first soft-NDR demotion's restart from the initial routing.
    pub soft_ndr_restart: u32,
}

/// run()'s congestion loop, from `i = 1` to its break, then `copyBR` when any round beat nothing.
#[allow(clippy::too_many_arguments)]
pub fn congestion_loop(
    start: &LoopStart,
    net_ids: &[usize],
    nets: &mut [RsmtNet<'_>],
    state: &mut [NetState],
    grid: &mut BrkGrid<'_>,
    timer_slack: TimerSlack<'_>,
    guard: &crate::estimate::EdgeUsageGuard,
    flutes: crate::brk_rsmt::Flutes<'_>,
    on: &mut dyn FnMut(&LoopEvent, &crate::graph2d::Graph2d, &[NetState]),
) -> Result<LoopEnd, String> {
    const ENLARGE: i32 = 15;
    const ESTEP1: i32 = 10;
    const ESTEP2: i32 = 5;
    const ESTEP3: i32 = 5;
    const CSTEP2: i32 = 2;
    const CSTEP3: i32 = 5;
    const COSHEIGHT: i32 = 4;
    const RIPVALUE: i32 = -1;
    const TH_STEP1: i32 = 10;
    const TH_STEP2: i32 = 4;
    const MAZE_ROUND: i32 = 500;
    const MAX_OVERFLOW_INCREASES: i32 = 25;
    const SOFT_NDR_STAGNANT_TH: i32 = 10;
    const SOFT_NDR_MAX_ITER: i32 = 15;

    // The LV prologue's `maxOverflow > 700` switch, carried into the loop.
    let big = start.pattern_max_overflow > 700;
    let mut thresh_m: i32 = if big { 0 } else { 20 };
    let cstep1: i32 = if big { 30 } else { 2 };
    let mut via: i32 = if big { 0 } else { 2 };
    let mut logistic_coef = start.logistic_coef;

    let mut scan = start.scan;
    let (mut max_overflow, mut past_cong, mut total_overflow) = (scan.max_overflow, scan.total_overflow, scan.total_overflow);
    let mut i = 1;
    let mut costheight = COSHEIGHT;
    let mut enlarge = ENLARGE;
    let mut ripup_threshold = RIPVALUE;
    let mut minofl = total_overflow;
    let mut minoflrnd = 0;
    let mut stop_dec = false;
    let mut slope = 20;
    let mut l = 1;
    let mut up_type = 1;
    let mut max_adj = 0;
    let (mut bmfl, mut bwcnt) = (BIG_INT, 0);
    // ⛔ Passed BY REFERENCE (`float& slack_th`) to every pass: an ordering pass's partial slack
    // rewrites it, and the passes after it — ordering or not — gate on the new value.
    let slack_th = std::cell::Cell::new(f32::MIN);
    let mut overflow_increases = -1;
    let mut last_total_overflow = 0;
    let mut minofl_stagnant = 0;
    let ndr_passes = crate::dbg::on(crate::dbg::NDR_PASSES);
    let mut backup: Option<Vec<Option<StTree>>> = None;
    let (xg, yg) = (grid.g.est.x_grids as i32, grid.g.est.y_grids as i32);
    let mut rare = RareBranches::default();
    // The loop parameters the first soft-NDR demotion puts back (OpenROAD #12039).
    let (initial_thresh_m, initial_via, initial_logistic_coef) = (thresh_m, via, logistic_coef);
    // The routes the first soft-NDR demotion restores, saved only when an NDR net can be demoted.
    let mut initial_trees = if has_non_soft_ndr_nets(net_ids, &start.has_ndr, state) && total_overflow > 0 && start.overflow_iterations > 0 {
        save_initial_routes(net_ids, state)
    } else {
        Vec::new()
    };

    // ⛔ The pass computes an `enlarge_` per edge, but into the router's MEMBER; run()'s loop uses a
    // LOCAL `int enlarge_` that shadows it, so the pass never changes the schedule's value.
    // The partial-slack calls so far: each reads the timer afresh.
    let partial_calls = std::cell::Cell::new(0usize);
    let mut soft_ndr = Vec::new();
    let pass = |grid: &mut BrkGrid<'_>, nets: &[RsmtNet<'_>], state: &mut [NetState], p: &MsmdParams| -> Result<(), String> {
        let k = partial_calls.get();
        let reads = p.ordering && p.critical_nets_percentage != 0.0;
        if reads {
            partial_calls.set(k + 1);
        }
        // The timer runs only where the pass reads it (a computed read costs a full timing).
        let slacks = if reads { timer_slack.for_call(k, SlackRead::Partial, state)? } else { None };
        slack_th.set(maze_route_msmd_sequential(p, net_ids, nets, state, grid, slacks.as_deref(), flutes)?.slack_th);
        Ok(())
    };

    while total_overflow > 0 && i <= start.overflow_iterations && overflow_increases <= MAX_OVERFLOW_INCREASES {
        if up_type == 4 || stop_dec {
            rare.up_type4 += 1;
        }
        thresh_m = if thresh_m > 15 { thresh_m - TH_STEP1 } else if thresh_m >= 2 { thresh_m - TH_STEP2 } else { 0 };
        thresh_m = thresh_m.max(0);

        let cost_step;
        if total_overflow > 2000 {
            enlarge += ESTEP1;
            cost_step = cstep1;
        } else if total_overflow < 500 {
            cost_step = CSTEP3;
            enlarge += ESTEP3;
            ripup_threshold = -1;
        } else {
            cost_step = CSTEP2;
            enlarge += ESTEP2;
        }
        let history_args = (up_type, scan.ahth, stop_dec);
        max_adj = grid.g.update_congestion_history(up_type, scan.ahth, stop_dec, max_adj);

        if total_overflow > 15000 && max_overflow > 400 {
            rare.escape_hatch += 1;
            enlarge = xg.max(yg) / 30;
            slope = BIG_INT;
            if i == 5 {
                via = 0;
                logistic_coef = 1.33;
                ripup_threshold = -1;
            } else if i > 6 && i % 2 == 0 {
                logistic_coef += 0.5;
            }
            if i > 10 {
                ripup_threshold = 0;
            }
        }

        enlarge = enlarge.min(xg / 2);
        costheight += cost_step;
        let maze_edge_threshold = thresh_m;
        // ⛔ `std::max<float>(2.0 / (1 + log(maxOverflow)), logistic_coef)`: the double narrowed to
        // float first; `log(0)` is -inf, so an empty round contributes -0.0. (`upType == 3` never
        // occurs in run(); its arm is not transcribed.)
        logistic_coef = ((2.0 / (1.0 + f64::from(max_overflow).ln())) as f32).max(logistic_coef);

        if i == 8 {
            l = 0;
            up_type = 2;
            grid.g.est.init_last_usage(up_type);
        }
        if max_overflow == 1 {
            ripup_threshold = -1;
            slope = 5;
        }
        if max_overflow > 300 && past_cong > 15000 {
            l = 0;
        }

        let cnp = start.critical_nets_percentage;
        let params = |i: i32, enlarge: i32, ripup_threshold: i32, via: i32, l: i32, logistic_coef: f32, costheight: i32, slope: i32| MsmdParams {
            iter: i,
            expand: enlarge,
            ripup_threshold,
            maze_edge_threshold,
            ordering: i % 3 == 0,
            via,
            l,
            cost: CostParams { slope, logistic_coef: f64::from(logistic_coef), cost_height: f64::from(costheight) },
            slack_th: slack_th.get(),
            critical_nets_percentage: cnp,
        };
        let p = params(i, enlarge, ripup_threshold, via, l, logistic_coef, costheight, slope);
        on(&LoopEvent::Before { params: p, schedule: LoopSchedule { up_type, stop_dec, thresh_m, cost_step, max_adj, history_args } }, grid.g, state);
        pass(grid, nets, state, &p)?;
        let mut last_cong = past_cong;
        guard.check(&grid.g.est)?; // `getOverflow2Dmaze` → `check2DEdgesUsage`
        scan = grid.g.get_overflow_2d_maze();
        (past_cong, max_overflow, total_overflow) = (scan.total_overflow, scan.max_overflow, scan.total_overflow);
        on(&LoopEvent::After { kind: PassKind::Main, iter: i, scan }, grid.g, state);

        if minofl > past_cong {
            minofl = past_cong;
            minoflrnd = i;
            minofl_stagnant = 0;
        } else {
            minofl_stagnant += 1;
        }
        if i == 8 {
            l = 1;
        }
        i += 1;

        if past_cong < 200 && i > 30 && up_type == 2 && max_adj <= 20 {
            up_type = 4;
            stop_dec = true;
        }

        if max_overflow < 150 {
            if i == 20 && past_cong > 200 {
                l = 0;
                slope = 5;
                let p = params(i, enlarge, ripup_threshold, via, l, logistic_coef, costheight, slope);
                pass(grid, nets, state, &p)?;
                last_cong = past_cong;
                guard.check(&grid.g.est)?; // `getOverflow2Dmaze` → `check2DEdgesUsage`
                scan = grid.g.get_overflow_2d_maze();
                (past_cong, max_overflow, total_overflow) = (scan.total_overflow, scan.max_overflow, scan.total_overflow);
                on(&LoopEvent::After { kind: PassKind::Extra20, iter: i, scan }, grid.g, state);
                grid.g.str_accu(12);
                l = 1;
                stop_dec = false;
                slope = 3;
                up_type = 2;
            }
            if i == 35 && scan.total_usage > 800_000 {
                rare.late_accu += 1;
                grid.g.str_accu(25);
            }
            if i == 50 && scan.total_usage > 800_000 {
                rare.late_accu += 1;
                grid.g.str_accu(40);
            }
        }

        if i > 50 {
            up_type = 4;
            if i > 70 {
                stop_dec = true;
            }
        }
        if f64::from(past_cong) > 0.7 * f64::from(last_cong) {
            costheight += CSTEP3;
        }
        if past_cong >= last_cong {
            via = 0;
        }

        // `checkSnapshotConvergence` is false on the sequential kernel; the cleanup branch runs.
        if past_cong < bmfl {
            bwcnt = 0;
            if i > 140 || (i > 80 && past_cong < 20) {
                rare.copy_rs += 1;
                backup = Some(copy_rs(net_ids, state));
                bmfl = past_cong;
                l = 0;
                let p = params(i, enlarge, ripup_threshold, via, l, logistic_coef, costheight, slope);
                pass(grid, nets, state, &p)?;
                last_cong = past_cong;
                guard.check(&grid.g.est)?; // `getOverflow2Dmaze` → `check2DEdgesUsage`
                scan = grid.g.get_overflow_2d_maze();
                (past_cong, max_overflow, total_overflow) = (scan.total_overflow, scan.max_overflow, scan.total_overflow);
                on(&LoopEvent::After { kind: PassKind::ExtraCopyRs, iter: i, scan }, grid.g, state);
                if past_cong < last_cong {
                    backup = Some(copy_rs(net_ids, state));
                    bmfl = past_cong;
                }
                l = 1;
                if minofl > past_cong {
                    minofl = past_cong;
                    minoflrnd = i;
                    minofl_stagnant = 0;
                }
            }
        } else {
            bwcnt += 1;
        }
        if bmfl > 10 && ((bmfl > 30 && bmfl < 72 && bwcnt > 50) || (bmfl < 30 && bwcnt > 50)) {
            break;
        }
        if i >= MAZE_ROUND {
            rare.maze_round += 1;
            guard.check(&grid.g.est)?; // `getOverflow2Dmaze` → `check2DEdgesUsage`
            scan = grid.g.get_overflow_2d_maze();
            total_overflow = scan.total_overflow;
            break;
        }
        if total_overflow > last_total_overflow {
            overflow_increases += 1;
        }
        last_total_overflow = total_overflow;
        if ndr_passes {
            // where the reference prints its `congestionIterations` line
            crate::dbg::line(crate::dbg::NDR_PASSES, format!("VYGN|pass|i={i}|ofl={total_overflow}|deficit={}", grid.g.ndr.total_ndr_deficit()));
        }

        // Soft-NDR demotion when the loop stops making progress: every congested NDR net, then the
        // loop restarts. Only NDR nets can be demoted, so a design without them computes an empty
        // list and nothing happens.
        if total_overflow > 0 && (minofl_stagnant > SOFT_NDR_STAGNANT_TH || i > SOFT_NDR_MAX_ITER) {
            let demoted = soft_ndr_demotion(net_ids, nets, &start.has_ndr, state, grid)?;
            for &net in &demoted {
                on(&LoopEvent::SoftNdr { net }, grid.g, state);
            }
            if !demoted.is_empty() {
                soft_ndr.extend(demoted);
                minofl_stagnant = 0;
                i = 1;
                costheight = COSHEIGHT;
                enlarge = ENLARGE;
                ripup_threshold = RIPVALUE;
                stop_dec = false;
                slope = 20;
                l = 1;
                // Upstream rule (run(), OpenROAD #12039): ONLY the first demotion restarts from the
                // routing saved before the first iteration — the moved-from save is empty after —
                // and puts every loop parameter back; later ones keep the routing in place.
                if !initial_trees.is_empty() {
                    restore_initial_routes(net_ids, nets, state, grid.g, std::mem::take(&mut initial_trees));
                    guard.check(&grid.g.est)?; // `getOverflow2Dmaze` → `check2DEdgesUsage`
                    scan = grid.g.get_overflow_2d_maze();
                    (past_cong, max_overflow, total_overflow) = (scan.total_overflow, scan.max_overflow, scan.total_overflow);
                    rare.soft_ndr_restart += 1;
                    // freeRR: the best routing copyRS saved predates the restart.
                    backup = None;
                    thresh_m = initial_thresh_m;
                    via = initial_via;
                    logistic_coef = initial_logistic_coef;
                    up_type = 1;
                    minofl = total_overflow;
                    minoflrnd = 0;
                    bmfl = BIG_INT;
                    bwcnt = 0;
                    slack_th.set(f32::MIN);
                    overflow_increases = -1;
                    last_total_overflow = 0;
                } else {
                    overflow_increases = 0;
                    minofl = total_overflow;
                    bmfl = minofl;
                }
            }
        }
    }

    let has_2d_overflow = total_overflow > 0;
    if minofl > 0 {
        copy_br(net_ids, nets, state, grid, backup.as_deref());
    }
    Ok(LoopEnd { iterations: i - 1, scan, minofl, minoflrnd, has_2d_overflow, enlarge, rare, soft_ndr })
}

/// `getLayerEdgeCost` of a soft-NDR net: 1 on every layer (the per-layer table is bypassed).
static SOFT_LAYER_EDGE_COST: [i8; 256] = [1; 256];

/// The congestion loop's soft-NDR step, in the reference's order: `computeCongestedNDRnets`,
/// `getCongestedNDRnetsByFraction(1.0)`, then `applySoftNDR` on each — refund the net's planar
/// usage at its edge cost, `setSoftNDR` (edge cost 1, per-layer cost 1), charge it again at 1.
/// Returns the demoted ids, in order; empty when no NDR net is congested.
///
/// ⛔ Both usage passes go through the NDR-aware charge (`Graph2D::updateUsageV/H` →
/// `getCostNDRAware`): the refund removes the net from each edge's NDR set and gives back its cost
/// — ×100 while the edge is in NDR overflow — and the re-charge at cost 1 passes straight through.
///
/// ⛔ `sortCongestedNDRnets` is an UNSTABLE `std::ranges::sort` on the congested-edge count alone:
/// two nets with the same count are ordered by libc++'s algorithm, transcribed (see
/// [`crate::softndr::sort_congested_ndr_nets`]).
pub fn soft_ndr_demotion(
    net_ids: &[usize],
    nets: &mut [RsmtNet<'_>],
    has_ndr: &[bool],
    state: &mut [NetState],
    grid: &mut BrkGrid<'_>,
) -> Result<Vec<usize>, String> {
    use crate::full3d::Point3D;
    use crate::softndr::{compute_congested_ndr_nets, congested_ndr_nets_by_fraction, sort_congested_ndr_nets, NdrEdge, NdrNet, Overflow2D};
    struct View<'a>(&'a crate::graph2d::Graph2d);
    impl Overflow2D for View<'_> {
        fn overflow_v(&self, x: i16, y: i16) -> i32 {
            let (x, y) = (x as usize, y as usize);
            i32::from(self.0.est.usage_v(x, y)) - i32::from(self.0.cap_v[y * self.0.est.x_grids + x])
        }
        fn overflow_h(&self, x: i16, y: i16) -> i32 {
            let (x, y) = (x as usize, y as usize);
            i32::from(self.0.est.usage_h(x, y)) - i32::from(self.0.cap_h[y * self.0.est.x_grids + x])
        }
        fn ndr_deficit(&self, net: &NdrNet, x: i16, y: i16, horizontal: bool) -> i32 {
            if net.edge_cost == 1 {
                return 0;
            }
            self.0.ndr.usage(horizontal, x as usize, y as usize, net.net_id).map_or(0, |u| i32::from(u.deficit))
        }
    }
    // computeCongestedNDRnets over net_ids_, in order: the 2D trees as they stand.
    let scan_nets: Vec<NdrNet> = net_ids
        .iter()
        .map(|&id| NdrNet {
            net_id: id,
            has_ndr: has_ndr.get(id).copied().unwrap_or(false),
            is_soft_ndr: state[id].soft_ndr,
            edge_cost: nets[id].edge_cost,
            layer_edge_cost: None,
            edges: state[id].tree.as_ref().map_or_else(Vec::new, |t| {
                t.edges
                    .iter()
                    .zip(&t.routes)
                    .map(|(e, r)| NdrEdge {
                        len: e.len,
                        routelen: r.routelen,
                        grids: r.grids.iter().map(|&(x, y)| Point3D { x: x as i16, y: y as i16, layer: 0 }).collect(),
                    })
                    .collect()
            }),
        })
        .collect();
    let mut congested = compute_congested_ndr_nets(&scan_nets, &View(grid.g));
    sort_congested_ndr_nets(&mut congested)?;
    let ids = congested_ndr_nets_by_fraction(&congested, 1.0);
    for &id in &ids {
        apply_soft_ndr(grid.g, nets, state, id)?;
    }
    Ok(ids)
}

/// `applySoftNDR` on the router's own state: `updateSoftNDRNetUsage(-edge cost)`, `setSoftNDR`
/// (edge cost 1, every per-layer cost 1), `updateSoftNDRNetUsage(+edge cost)` — the congestion
/// loop's demotion and R17's (`disableNDRForCongestedNets`) both.
///
/// ⛔ Both usage passes go through the NDR-aware charge (`updatePlanarNetUsage` →
/// `Graph2D::updateUsageV/H`), and the cost is read on each side of the demotion.
pub fn apply_soft_ndr(g: &mut crate::graph2d::Graph2d, nets: &mut [RsmtNet<'_>], state: &mut [NetState], id: usize) -> Result<(), String> {
    let t = state[id].tree.clone().ok_or_else(|| format!("soft-NDR: net {id} has no 2D tree"))?;
    update_planar_net_usage(g, &nets[id], id, &t, -f64::from(nets[id].edge_cost));
    nets[id].edge_cost = 1;
    nets[id].layer_edge_cost = &SOFT_LAYER_EDGE_COST[..nets[id].layer_edge_cost.len()];
    state[id].soft_ndr = true;
    update_planar_net_usage(g, &nets[id], id, &t, f64::from(nets[id].edge_cost));
    Ok(())
}

/// `updatePlanarNetUsage`: every step of every routed edge charged `amount` on its 2D edge — a
/// step whose x and y both repeat (a via) skipped.
fn update_planar_net_usage(g: &mut crate::graph2d::Graph2d, net: &RsmtNet<'_>, id: usize, t: &StTree, amount: f64) {
    let nn = net.ndr_net(id);
    let mut g = g.for_net(&nn);
    for r in &t.routes {
        if r.routelen <= 0 || r.grids.is_empty() {
            continue;
        }
        for k in 0..r.routelen as usize {
            let ((ax, ay), (bx, by)) = (r.grids[k], r.grids[k + 1]);
            if (ax, ay) == (bx, by) {
                continue;
            }
            if ax == bx {
                g.update_usage_v(ax, ay.min(by), amount);
            } else if ay == by {
                g.update_usage_h(ax.min(bx), ay, amount);
            }
        }
    }
}

/// `hasNonSoftNdrNets` (run()'s `has_non_soft_ndr_nets_`): some net in `net_ids_` has a
/// non-default rule and is not yet demoted to soft-NDR.
pub fn has_non_soft_ndr_nets(net_ids: &[usize], has_ndr: &[bool], state: &[NetState]) -> bool {
    net_ids.iter().any(|&id| has_ndr.get(id).copied().unwrap_or(false) && !state[id].soft_ndr)
}

/// `saveInitialRoutes`: every net's tree, in `net_ids_` order.
pub fn save_initial_routes(net_ids: &[usize], state: &[NetState]) -> Vec<Option<StTree>> {
    net_ids.iter().map(|&id| state[id].tree.clone()).collect()
}

/// `restoreInitialRoutes` (OpenROAD #12039): the usage of EVERY net given back first, so the NDR
/// nets reserve capacity against the restored routes only; then, net by net, the saved tree put
/// back and charged at the net's CURRENT edge cost (a net demoted since is charged at 1) and its
/// critical flag cleared; then `InitLastUsage(1)` clears the congestion history.
pub fn restore_initial_routes(net_ids: &[usize], nets: &[RsmtNet<'_>], state: &mut [NetState], g: &mut crate::graph2d::Graph2d, saved: Vec<Option<StTree>>) {
    for &id in net_ids {
        if let Some(t) = &state[id].tree {
            update_planar_net_usage(g, &nets[id], id, t, -f64::from(nets[id].edge_cost));
        }
    }
    for (&id, tree) in net_ids.iter().zip(saved) {
        state[id].tree = tree;
        if let Some(t) = &state[id].tree {
            update_planar_net_usage(g, &nets[id], id, t, f64::from(nets[id].edge_cost));
        }
        state[id].critical = false;
    }
    g.est.init_last_usage(1);
}

/// `copyRS` — save every net's tree (topology and routes) as the best so far.
pub fn copy_rs(net_ids: &[usize], state: &[NetState]) -> Vec<Option<StTree>> {
    let mut bk = vec![None; state.len()];
    for &id in net_ids {
        bk[id] = state[id].tree.clone();
    }
    bk
}

/// `copyBR` — restore the saved trees, moving the committed usage with them: the current routes are
/// given back, the saved ones charged. ⚠️ A no-op when nothing was saved.
pub fn copy_br(net_ids: &[usize], nets: &[RsmtNet<'_>], state: &mut [NetState], grid: &mut BrkGrid<'_>, backup: Option<&[Option<StTree>]>) {
    let Some(bk) = backup else { return };
    let charge = |grid: &mut BrkGrid<'_>, id: usize, t: &StTree, sign: f64| {
        let nn = nets[id].ndr_net(id);
        let mut g = grid.g.for_net(&nn);
        for (e, r) in t.edges.iter().zip(&t.routes) {
            if e.len <= 0 {
                continue;
            }
            for k in 0..r.routelen.max(0) as usize {
                let ((ax, ay), (bx, by)) = (r.grids[k], r.grids[k + 1]);
                if (ax, ay) == (bx, by) {
                    continue;
                }
                if ax == bx {
                    g.update_usage_v(ax, ay.min(by), sign * f64::from(nn.edge_cost));
                } else {
                    g.update_usage_h(ax.min(bx), ay, sign * f64::from(nn.edge_cost));
                }
            }
        }
    };
    for &id in net_ids {
        if let Some(t) = state[id].tree.clone() {
            charge(grid, id, &t, -1.0);
        }
    }
    for &id in net_ids {
        if let Some(saved) = bk.get(id).cloned().flatten() {
            let mut t = saved;
            for r in t.routes.iter_mut() {
                r.kind = RouteKind::MazeRoute;
            }
            state[id].tree = Some(t);
        }
    }
    for &id in net_ids {
        if let Some(t) = state[id].tree.clone() {
            charge(grid, id, &t, 1.0);
        }
    }
}
