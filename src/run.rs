// SPDX-License-Identifier: Apache-2.0
//! `FastRouteCore::run()` — the router, R5 to R20, as ONE thin sequencer over the shared state.
//!
//! Nothing here decides anything: each line is one reference stage, in the reference's order, and
//! the stages live in their own modules. An observer sees the state at every boundary the
//! correlation captures (and may stop the run there, where a capture was trimmed), so the replay
//! checks THIS sequence rather than a copy of it.
//!
//! What the stages before `gen_brk_RSMT` do is not modelled: `clearUsed` (the used sets start
//! empty here), `preProcessTechLayers` (resistance-aware only) and run()'s constants.

use std::collections::BTreeMap;

use crate::brk_rsmt::{gen_brk_rsmt, BrkFlags, BrkGrid, BrkSummary, Caps3D, Flutes, NetState, RsmtNet, RsmtTree, StTree};
use crate::checks3d::Overflow3D;
use crate::congestion_loop::{congestion_loop, LoopEnd, LoopEvent, LoopStart};
use crate::estimate::{CongestionPolicy, EdgeUsageGuard, EstimateGrid};
use crate::finalize::{
    finish_3d, get_overflow_3d_all, get_routes_all, layer_assignment, maze_route_msmd_order_3d_all, remove_loops_all, Finish3d, Graph3d,
    LayerParams, Maze3dParams, NetLayerAttrs,
};
use crate::graph2d::Graph2d;
use crate::layertable::LayerDir;
use crate::maze_phase::{convert_to_mazeroute_all, init_for_congestion_loop, lv_rounds, LvRound};
use crate::ndr_cost::NdrLedger;
use crate::overflow2d::Overflow2DScan;
use crate::route_l::{initial_route_l_all, newroute_l_all, newroute_z_all, spiral_route_all};
use crate::routes::GridOrigin;
use crate::GSegment;

/// The reference's `BIG_INT`.
const BIG_INT: i32 = 1_000_000_000;

/// Everything run() reads that setup (I) produced.
pub struct RunInputs<'a> {
    pub x_grid: usize,
    pub y_grid: usize,
    /// `h_capacity_` / `v_capacity_`.
    pub h_capacity: i32,
    pub v_capacity: i32,
    /// Per 2D edge, `[y * x_grid + x]`: the capacity reduction, the capacity, and the estimated
    /// usage at entry (zero outside an incremental run).
    pub red_h: &'a [u16],
    pub red_v: &'a [u16],
    pub cap_h: &'a [u16],
    pub cap_v: &'a [u16],
    pub entry: EstimateGrid,
    /// The 3D capacities (`h_edges_3D_` / `v_edges_3D_`).
    pub caps: &'a Caps3D,
    pub net_ids: &'a [usize],
    /// Indexed by net id.
    pub nets: &'a [RsmtNet<'a>],
    pub attrs: &'a [NetLayerAttrs],
    /// Each net's slack and critical flag as setup left them (`FrNet::getSlack`, `isCritical`).
    pub slack: &'a [(f32, bool)],
    /// The Steiner-tree engine's tree for a net (R5's `stt` builder) and FLUTE (R5/R7).
    pub stt: &'a dyn Fn(usize) -> RsmtTree,
    pub flutes: Flutes<'a>,
    /// `overflow_iterations_` and `critical_nets_percentage_`.
    pub overflow_iterations: i32,
    pub critical_nets_percentage: f32,
    pub layer_dir: &'a [LayerDir],
    pub resistance_aware: bool,
    pub liberty: bool,
    /// The timer's slack per net id (`getNetSlack`, `sta::INF` = `1E+30F` when unconstrained), read
    /// by the loop's partial-slack pass.
    pub timer_slack: crate::congestion_loop::TimerSlack<'a>,
    /// The resistance-aware router's inputs — `None` when `resistance_aware` is off.
    pub res_aware: Option<ResAwareInputs<'a>>,
    /// For R20's database units.
    pub origin: GridOrigin,
    /// Each net's database id, indexed by net id (R20's key).
    pub db_id: &'a [u32],
    /// `getDbNet()->getId()` per net id — the order `refitNDRDeficitNets` re-reserves in. Empty:
    /// each net orders by its net id.
    pub net_db_ids: &'a [u32],
    /// An incremental run (`is_incremental_grt_`): the 2D and 3D graphs the last run, the jumpers
    /// and the rip-ups left. ⛔ The only incremental branch outside resistance-aware routing is
    /// `rebuildUsedGrids`: the used sets are cleared and refilled from COMMITTED usage (`> 0`), not
    /// left as the last run's.
    pub resume: Option<(&'a Graph2d, &'a Graph3d)>,
    /// `setAllowCongestion(allow_congestion_)` before each run (`findRouting`): the edge-usage
    /// guard warns instead of stopping.
    pub allow_congestion: bool,
}

/// One boundary of the run, as the observer sees it.
pub enum Stage<'a> {
    /// After R5 (`gen_brk_RSMT(false, …)`).
    R5(&'a BrkSummary),
    /// After R6 (`initialRouteLAll`) — R7's entry.
    R6,
    /// After R7 (`gen_brk_RSMT(true, true, true, …)`).
    R7(&'a BrkSummary),
    /// A boundary with a 2D overflow scan: B7 (after R7 + `getOverflow2D`), B8, B9 (no new scan —
    /// R8's), B10, B11, B13, B15.
    Scan { tag: &'static str, scan: &'a Overflow2DScan },
    /// One monotonic round of R12 (B12_k). Cannot stop the run.
    Lv { k: usize, round: &'a LvRound },
    /// A congestion-loop boundary (B14pre / B14 / B14b / B14c). Cannot stop the run.
    Loop(&'a LoopEvent),
    /// The loop's end.
    LoopEnd(&'a LoopEnd),
    /// After R16 + `getOverflow3D`.
    B16 { past_cong: i32, overflow: &'a Overflow3D },
    /// After one R18 pass: `B18a` / `B18b`, its `enlarge_` and rip-up bound.
    B18 { tag: &'static str, expand: i32, ripup_ub: i32 },
    /// After R19.
    B19(&'a Finish3d),
    /// The edge-usage guard's warnings under `-allow_congestion` since the last stage (every
    /// overflow scan checks): the offending edges, in call order, each a warning (GRT-0251 /
    /// GRT-0299). Sent just before the stage it precedes; cannot stop the run.
    EdgeUsage(&'a [crate::estimate::UsageViolation]),
    /// R17's demotions (`disableNDRForCongestedNets`), by net id in demotion order; sent only
    /// when it demoted some. Cannot stop the run.
    NdrDisabled(&'a [usize]),
}

/// Watches the run. `false` from a stoppable stage ends the run there.
pub trait RunObserver {
    fn stage(&mut self, s: Stage<'_>, g2d: &Graph2d, g3: Option<&Graph3d>, state: &[NetState]) -> bool;
}

/// What a resistance-aware run reads beyond the rest: the technology's resistances
/// (`preProcessTechLayers`), the tile size, `-res_aware_nets_percentage`, and the timer's slacks at
/// each `updateSlacks` call.
pub struct ResAwareInputs<'a> {
    pub tech: crate::pricing::TechLayers,
    pub tile_size: i32,
    pub fixed_percentage: Option<f32>,
    pub update_slacks: crate::congestion_loop::TimerSlack<'a>,
}

/// How a run ended.
#[derive(Debug)]
pub enum RunEnd {
    /// The observer stopped it.
    Stopped,
    /// R20's routes, keyed by database id.
    Routed(BTreeMap<u32, Vec<GSegment>>),
}

/// `FastRouteCore::run()`. `state` is indexed by net id and starts at its default.
///
/// ⛔ Refused (`Err`), where the reference goes on: `check2DEdgesUsage` finding violations (the
/// reference raises GRT-0228/0229 and stops too — returned so the caller can tell), the congestion
/// loop's partial slack, a resistance-aware net layer assignment would price, and R17.
pub fn fastroute_run(inp: &RunInputs<'_>, state: &mut [NetState], obs: &mut dyn RunObserver) -> Result<RunEnd, String> {
    let (xg, yg) = (inp.x_grid, inp.y_grid);
    // ⛔ The run's OWN copy of the nets: soft-NDR demotion (R14) rewrites a net's edge cost and
    // per-layer costs, as `setSoftNDR` rewrites the `FrNet`, and every stage after it reads them.
    let ids = inp.net_ids;
    let mut nets_own: Vec<RsmtNet<'_>> = inp.nets.to_vec();
    let max_layer = ids.iter().map(|&id| nets_own[id].max_layer).max().unwrap_or(0);
    let num_layers = inp.caps.layers.len().max(max_layer + 1);
    let mut g2d = match inp.resume {
        Some((g, _)) => resumed_graph_2d(g),
        None => graph_2d(inp, num_layers),
    };
    g2d.ndr.set_db_ids(inp.net_db_ids.to_vec());
    for &id in ids {
        (state[id].slack, state[id].critical) = inp.slack[id];
    }
    let (rh, rv) = (inp.red_h, inp.red_v);
    let red_h = move |x: usize, y: usize| rh[y * xg + x];
    let red_v = move |x: usize, y: usize| rv[y * xg + x];
    macro_rules! grid {
        () => {
            BrkGrid { g: &mut g2d, red_h: &red_h, red_v: &red_v, caps: inp.caps, h_capacity: inp.h_capacity, v_capacity: inp.v_capacity, via_cost: 0.0 }
        };
    }
    let policy = if inp.allow_congestion { CongestionPolicy::Allow } else { CongestionPolicy::Stop };
    let guard = EdgeUsageGuard::new(inp.h_capacity, inp.v_capacity, policy);
    // The guard's warnings since the last stage go out first: the reference writes them inside the
    // scan, before whatever the stage after it logs.
    macro_rules! flush_edge_usage {
        ($g:expr, $st:expr) => {{
            let w = guard.take();
            if !w.is_empty() {
                let _ = obs.stage(Stage::EdgeUsage(&w), $g, None, $st);
            }
        }};
    }
    macro_rules! stop_unless {
        ($s:expr, $g3:expr) => {
            flush_edge_usage!(&g2d, &*state);
            if !obs.stage($s, &g2d, $g3, &*state) {
                return Ok(RunEnd::Stopped);
            }
        };
    }
    let no_adj = false;
    // R5
    let timed = crate::dbg::stage("gen_brk_RSMT");
    let sum = gen_brk_rsmt(BrkFlags { congestion_driven: false, re_route: false, no_adj }, ids, &nets_own, state, &mut grid!(), inp.stt, inp.flutes)
        .map_err(|e| format!("R5: {e:?}"))?;
    drop(timed);
    stop_unless!(Stage::R5(&sum), None);
    // R6
    let timed = crate::dbg::stage("initialRouteLAll");
    initial_route_l_all(ids, &nets_own, state, &mut grid!());
    drop(timed);
    stop_unless!(Stage::R6, None);
    // R7
    let timed = crate::dbg::stage("gen_brk_RSMT (congestion-driven)");
    let sum = gen_brk_rsmt(BrkFlags { congestion_driven: true, re_route: true, no_adj }, ids, &nets_own, state, &mut grid!(), inp.stt, inp.flutes)
        .map_err(|e| format!("R7: {e:?}"))?;
    drop(timed);
    stop_unless!(Stage::R7(&sum), None);
    guard.check(&g2d.est)?; // `getOverflow2D` → `check2DEdgesUsage`
    let scan = g2d.get_overflow_2d();
    stop_unless!(Stage::Scan { tag: "B7", scan: &scan }, None);
    // R8
    let timed = crate::dbg::stage("newrouteLAll");
    newroute_l_all(false, true, ids, &nets_own, state, &mut grid!());
    drop(timed);
    guard.check(&g2d.est)?; // `getOverflow2D` → `check2DEdgesUsage`
    let scan = g2d.get_overflow_2d();
    stop_unless!(Stage::Scan { tag: "B8", scan: &scan }, None);
    // R9 — no overflow scan follows it.
    let pin_layer = |id: usize, pin: usize| inp.attrs[id].pin_layers.get(pin).copied().unwrap_or(0);
    let timed = crate::dbg::stage("spiralRouteAll");
    spiral_route_all(ids, &nets_own, state, &mut grid!(), num_layers as i16, &pin_layer);
    drop(timed);
    stop_unless!(Stage::Scan { tag: "B9", scan: &scan }, None);
    // R10
    let timed = crate::dbg::stage("newrouteZAll");
    newroute_z_all(10, ids, &nets_own, state, &mut grid!());
    drop(timed);
    guard.check(&g2d.est)?; // `getOverflow2D` → `check2DEdgesUsage`
    let scan = g2d.get_overflow_2d();
    stop_unless!(Stage::Scan { tag: "B10", scan: &scan }, None);
    // R11
    // `convertToMazeroute` ends in `check2DEdgesUsage`; the conversion hands back its findings.
    let timed = crate::dbg::stage("convertToMazeroute");
    let viol = convert_to_mazeroute_all(ids, state, &mut g2d, inp.h_capacity, inp.v_capacity);
    drop(timed);
    guard.record(&viol)?;
    stop_unless!(Stage::Scan { tag: "B11", scan: &scan }, None);
    // R12
    let pattern_scan = scan;
    let (mut last, mut last_lc) = (scan, 0.0f32);
    let timed = crate::dbg::stage("routeLVAll rounds");
    lv_rounds(scan.max_overflow, ids, &nets_own, state, &mut grid!(), &guard, &mut |k, round, g, st| {
        flush_edge_usage!(g, st);
        let _ = obs.stage(Stage::Lv { k, round }, g, None, st);
        (last, last_lc) = (round.scan, round.logistic_coef);
    })?;
    drop(timed);
    // R13
    init_for_congestion_loop(ids, state, &mut g2d);
    stop_unless!(Stage::Scan { tag: "B13", scan: &last }, None);
    // R14
    let start = LoopStart {
        pattern_max_overflow: pattern_scan.max_overflow,
        logistic_coef: last_lc,
        scan: last,
        overflow_iterations: inp.overflow_iterations,
        critical_nets_percentage: inp.critical_nets_percentage,
        has_ndr: inp.attrs.iter().map(|a| a.has_ndr).collect(),
    };
    let timed = crate::dbg::stage("mazeRouteMSMD loop");
    let end = congestion_loop(&start, ids, &mut nets_own, state, &mut grid!(), inp.timer_slack, &guard, inp.flutes, &mut |ev, g, st| {
        flush_edge_usage!(g, st);
        let _ = obs.stage(Stage::Loop(ev), g, None, st);
    })?;
    drop(timed);
    let nets = &nets_own[..];
    // A demoted net's `getLayerEdgeCost` is 1 on every layer from here on (`has_ndr`, the rule, stays).
    let attrs_own: Vec<NetLayerAttrs>;
    let attrs: &[NetLayerAttrs] = if end.soft_ndr.is_empty() {
        inp.attrs
    } else {
        attrs_own = inp.attrs.iter().enumerate().map(|(id, a)| {
            let mut a = a.clone();
            if state[id].soft_ndr {
                a.layer_edge_cost = vec![1; a.layer_edge_cost.len()];
            }
            a
        }).collect();
        &attrs_own
    };
    stop_unless!(Stage::LoopEnd(&end), None);
    // R15 — freeRR drops the loop's own backup; nothing is left here to free.
    let timed = crate::dbg::stage("removeLoops");
    remove_loops_all(ids, nets, state, &mut g2d);
    drop(timed);
    guard.check(&g2d.est)?; // `getOverflow2Dmaze` → `check2DEdgesUsage`
    let scan = g2d.get_overflow_2d_maze();
    stop_unless!(Stage::Scan { tag: "B15", scan: &scan }, None);
    // R16
    let mut g3 = match inp.resume {
        Some((_, g)) => g.clone(),
        None => graph_3d(inp.caps, xg, yg),
    };
    let ra = inp.res_aware.as_ref().map(|r| {
        std::cell::RefCell::new(crate::finalize::ResAware {
            tech: r.tech.clone(),
            tile_size: r.tile_size,
            fixed: r.fixed_percentage.is_some(),
            percentage: r.fixed_percentage.unwrap_or(0.0),
            worst: crate::slacks::WorstMetrics::reset(1e30),
            member: false,
            slacks: r.update_slacks,
            calls: 0,
        })
    });
    let layer = LayerParams { layer_dir: inp.layer_dir, resistance_aware: inp.resistance_aware, liberty: inp.liberty, has_2d_overflow: end.has_2d_overflow, ra: ra.as_ref(), incremental: inp.resume.is_some() };
    let timed = crate::dbg::stage("layerAssignment");
    let mut order = layer_assignment(ids, nets, attrs, state, &mut g3, &layer)?;
    drop(timed);
    let overflow = get_overflow_3d_all(&g2d, &g3);
    let mut past_cong = scan.total_overflow;
    stop_unless!(Stage::B16 { past_cong, overflow: &overflow }, Some(&g3));
    // R17 — 2D and 3D overflow disagree, or an NDR deficit is left in 2D:
    // `disableNDRForCongestedNets(net_ids_)`, then `long_edge_len = BIG_INT` and both overflows
    // read again.
    let r17 = ndr_mismatch(past_cong, overflow.total, g2d.ndr.total_ndr_deficit());
    let ndr_passes = crate::dbg::on(crate::dbg::NDR_PASSES);
    if ndr_passes {
        crate::dbg::line(crate::dbg::NDR_PASSES, format!("VYGN|r17|past={past_cong}|ofl3d={}|deficit={}|fired={}", overflow.total, g2d.ndr.total_ndr_deficit(), u8::from(r17)));
    }
    let mut r17_demoted = Vec::new();
    if r17 {
        // The scan skips a net with no rule and a net already soft. With none left it returns
        // before warning (GRT-0297) — ascon_core, where the loop had demoted all nine clock nets.
        // A pending net is demoted only when a step of its layered route sits on a 2D overflow or
        // an oversubscribed 3D edge (`congested_ndr_nets`).
        let pending: Vec<crate::softndr::NdrNet> = ids
            .iter()
            .filter(|&&id| start.has_ndr.get(id).copied().unwrap_or(false) && !state[id].soft_ndr)
            .map(|&id| r17_ndr_net(id, nets[id].edge_cost, state[id].tree.as_ref(), &attrs[id].layer_edge_cost))
            .collect();
        let congested = crate::softndr::congested_ndr_nets(&pending, &R17View { g2d: &g2d, g3: &g3 });
        // The demotion, per congested net in `net_ids_` order (GRT-0297, then GRT-0273 per net):
        // `is_3d_step_` is always set here (layerAssignment raised it), so the layered usage is
        // refunded at the old per-layer cost, the net demoted (`applySoftNDR`: planar refund,
        // soft, planar charge at 1), and the layered usage charged again — at 1 on every layer.
        // Witnessed by the reference's ibex_sky130hs flow (without pin_access), in the incremental
        // reroute after the first antenna pass's diodes: 7 nets over 2 calls, guides byte-identical
        // on the reference's slacks; dropping the layered refund leaves overflow (2026-10-23).
        for net in pending.into_iter().filter(|n| congested.contains(&n.net_id)) {
            let id = net.net_id;
            crate::softndr::update_net_3d_usage(&net, -1, &mut Usage3d(&mut g3));
            crate::congestion_loop::apply_soft_ndr(&mut g2d, &mut nets_own, state, id)?;
            let soft = crate::softndr::NdrNet { is_soft_ndr: true, ..net };
            crate::softndr::update_net_3d_usage(&soft, 1, &mut Usage3d(&mut g3));
            r17_demoted.push(id);
        }
        if !r17_demoted.is_empty() {
            let _ = obs.stage(Stage::NdrDisabled(&r17_demoted), &g2d, Some(&g3), &*state);
        }
        guard.check(&g2d.est)?; // `getOverflow2Dmaze` → `check2DEdgesUsage`
        past_cong = g2d.get_overflow_2d_maze().total_overflow;
    }
    // A net R17 demoted reads 1 on every layer from here on, as the loop's demotions do.
    let nets = &nets_own[..];
    let attrs_r17: Vec<NetLayerAttrs>;
    let attrs: &[NetLayerAttrs] = if r17_demoted.is_empty() {
        attrs
    } else {
        attrs_r17 = attrs.iter().enumerate().map(|(id, a)| {
            let mut a = a.clone();
            if r17_demoted.contains(&id) {
                a.layer_edge_cost = vec![1; a.layer_edge_cost.len()];
            }
            a
        }).collect();
        &attrs_r17
    };
    // R18 — costheight_ 3, via_cost_ 1; run()'s local enlarge_ as the loop left it.
    let maze3d = can_run_maze_3d(past_cong, g2d.ndr.total_ndr_deficit());
    if ndr_passes {
        crate::dbg::line(crate::dbg::NDR_PASSES, format!("VYGN|maze3d|past={past_cong}|deficit={}|run={}", g2d.ndr.total_ndr_deficit(), u8::from(maze3d)));
    }
    if maze3d {
        // long_edge_len: 40, raised to BIG_INT by a soft-NDR demotion in R14 (and, with short_edge_len,
        // by resistance awareness).
        // ⚠️ The soft-NDR half is UNWITNESSED: both scripts that demote end congested, so this pass
        // (`canRunMaze3D`) never runs after a demotion — a mutant leaving 40 survives them.
        let long = if inp.resistance_aware || !end.soft_ndr.is_empty() || r17 { BIG_INT } else { 40 };
        let short = if inp.resistance_aware { BIG_INT } else { 12 };
        for (tag, ub) in [("B18a", long), ("B18b", short)] {
            let mp = Maze3dParams { layer: &layer, expand: end.enlarge, ripup_lb: 0, ripup_ub: ub, via_cost: 1 };
            let timed = crate::dbg::stage("mazeRouteMSMDOrder3D");
            order = maze_route_msmd_order_3d_all(&order, nets, attrs, state, &mut g2d, &mut g3, &mp)?.0;
            drop(timed);
            stop_unless!(Stage::B18 { tag, expand: end.enlarge, ripup_ub: ub }, Some(&g3));
        }
    }
    // R19
    let timed = crate::dbg::stage("fillVIA..checkRoute3D");
    let fin = finish_3d(ids, nets, attrs, state, &g2d, &g3)?;
    drop(timed);
    stop_unless!(Stage::B19(&fin), Some(&g3));
    // R20
    let _timed = crate::dbg::stage("getRoutes");
    Ok(RunEnd::Routed(get_routes_all(ids, state, inp.db_id, inp.origin)))
}

/// R17's view of a net: its tree's routes as layer assignment left them (each grid point with its
/// layer).
fn r17_ndr_net(id: usize, edge_cost: i8, tree: Option<&StTree>, layer_edge_cost: &[i8]) -> crate::softndr::NdrNet {
    use crate::full3d::Point3D;
    crate::softndr::NdrNet {
        net_id: id,
        has_ndr: true,
        is_soft_ndr: false,
        edge_cost,
        layer_edge_cost: Some(layer_edge_cost.to_vec()),
        edges: tree.map_or_else(Vec::new, |t| {
            t.edges
                .iter()
                .zip(&t.routes)
                .map(|(e, r)| crate::softndr::NdrEdge {
                    len: e.len,
                    routelen: r.routelen,
                    grids: r.grids.iter().zip(&r.layers).map(|(&(x, y), &layer)| Point3D { x: x as i16, y: y as i16, layer }).collect(),
                })
                .collect()
        }),
    }
}

/// `updateEdge3DUsage` on the layered graph: `edge.usage += delta`, a `uint16_t` (wrapping).
/// Only the layered half of [`crate::softndr::UsageGrid`] is ever called on it.
struct Usage3d<'a>(&'a mut Graph3d);

impl crate::softndr::UsageGrid for Usage3d<'_> {
    fn add_usage_v_2d(&mut self, _: i16, _: i16, _: i32) {
        unreachable!("R17's layered update charges no planar edge")
    }
    fn add_usage_h_2d(&mut self, _: i16, _: i16, _: i32) {
        unreachable!("R17's layered update charges no planar edge")
    }
    fn add_usage_v_3d(&mut self, layer: i16, x: i16, y: i16, delta: i32) {
        let i = self.0.at(i32::from(x), i32::from(y));
        let u = &mut self.0.v_usage[layer as usize][i];
        *u = (i32::from(*u) + delta) as u16;
    }
    fn add_usage_h_3d(&mut self, layer: i16, x: i16, y: i16, delta: i32) {
        let i = self.0.at(i32::from(x), i32::from(y));
        let u = &mut self.0.h_usage[layer as usize][i];
        *u = (i32::from(*u) + delta) as u16;
    }
}

/// What R17's scan reads: the 2D overflow (`graph2d_.getOverflowV/H`) and each layer's capacity
/// less usage (`v_edges_3D_` / `h_edges_3D_`).
struct R17View<'a> {
    g2d: &'a Graph2d,
    g3: &'a Graph3d,
}

impl crate::softndr::CongestionView for R17View<'_> {
    fn overflow_v(&self, x: i16, y: i16) -> i32 {
        let (x, y) = (x as usize, y as usize);
        i32::from(self.g2d.est.usage_v(x, y)) - i32::from(self.g2d.cap_v[y * self.g2d.est.x_grids + x])
    }
    fn overflow_h(&self, x: i16, y: i16) -> i32 {
        let (x, y) = (x as usize, y as usize);
        i32::from(self.g2d.est.usage_h(x, y)) - i32::from(self.g2d.cap_h[y * self.g2d.est.x_grids + x])
    }
    fn available_v(&self, layer: i16, x: i16, y: i16) -> i32 {
        let i = self.g3.at(i32::from(x), i32::from(y));
        i32::from(self.g3.v_cap[layer as usize][i]) - i32::from(self.g3.v_usage[layer as usize][i])
    }
    fn available_h(&self, layer: i16, x: i16, y: i16) -> i32 {
        let i = self.g3.at(i32::from(x), i32::from(y));
        i32::from(self.g3.h_cap[layer as usize][i]) - i32::from(self.g3.h_usage[layer as usize][i])
    }
}

/// The 2D graph at entry: the estimated usage, the capacities, and the NDR ledger's per-layer
/// capacities as `initEdgesCapacityPerLayer` leaves them (horizontal edges to `x < xg-1`, vertical
/// to `y < yg-1`, no NDR net anywhere).
/// run()'s R17 test — the 2D and 3D congestion disagree.
///
/// ⛔ OpenROAD #11963: an NDR deficit left in 2D triggers it even when the totals match, since layer
/// assignment may or may not fit the nets the first-fit 2D reservations could not.
pub fn ndr_mismatch(past_cong: i32, overflow_3d: i32, ndr_deficit_total: i32) -> bool {
    past_cong != overflow_3d || ndr_deficit_total > 0
}

/// `canRunMaze3D(overflow_2d)` — the 3D maze passes run on a 2D routing with no USAGE overflow.
///
/// ⛔ OpenROAD #11963 (74d34bd075): the 2D overflow now includes the NDR deficit, which does not
/// count here — it comes from first-fit layer reservations, and the NDR nets it leaves
/// overflowing in 3D are demoted. So the gate is `overflow_2d == getTotalNDRDeficit()`, not `== 0`.
pub fn can_run_maze_3d(overflow_2d: i32, ndr_deficit_total: i32) -> bool {
    overflow_2d == ndr_deficit_total
}

fn graph_2d(inp: &RunInputs<'_>, num_layers: usize) -> Graph2d {
    let mut g = initial_graph_2d(inp.x_grid, inp.y_grid, inp.caps, inp.cap_h, inp.cap_v, num_layers);
    g.est = inp.entry.clone();
    g
}

/// The 2D graph as `initFastRoute` leaves it: capacities, the NDR ledger's per-layer capacities,
/// no usage. (`run()` starts from it; so does a repair that restores routes from guides.)
pub fn initial_graph_2d(xg: usize, yg: usize, caps: &Caps3D, cap_h: &[u16], cap_v: &[u16], num_layers: usize) -> Graph2d {
    let mut ledger = NdrLedger::new(xg, yg, num_layers);
    for (l, cl) in caps.layers.iter().enumerate() {
        for y in 0..yg {
            for x in 0..xg {
                if x + 1 < xg {
                    ledger.update_cap_3d(x, y, l, true, f64::from(cl.h[y * xg + x]));
                }
                if y + 1 < yg {
                    ledger.update_cap_3d(x, y, l, false, f64::from(cl.v[y * xg + x]));
                }
            }
        }
    }
    let mut g = Graph2d::new(xg, yg, 1);
    g.est = crate::estimate::EstimateGrid::new(xg, yg);
    g.ndr = ledger;
    g.cap_h = cap_h.to_vec();
    g.cap_v = cap_v.to_vec();
    g
}

/// The 2D graph an incremental run starts from: `clearUsed`, then `rebuildUsedGrids` — every
/// horizontal edge `x < xg-1` and vertical edge `y < yg-1` with committed usage above zero.
pub fn resumed_graph_2d(g: &Graph2d) -> Graph2d {
    let mut g = g.clone();
    g.clear_used();
    let (xg, yg) = (g.est.x_grids, g.est.y_grids);
    for x in 0..xg.saturating_sub(1) {
        for y in 0..yg {
            if g.est.usage_h(x, y) > 0 {
                g.used_h.insert((x as i32, y as i32));
            }
        }
    }
    for x in 0..xg {
        for y in 0..yg.saturating_sub(1) {
            if g.est.usage_v(x, y) > 0 {
                g.used_v.insert((x as i32, y as i32));
            }
        }
    }
    g
}

/// The 3D edges at layer assignment: the setup's capacities, no usage.
pub fn graph_3d(caps: &Caps3D, xg: usize, yg: usize) -> Graph3d {
    let layer = |v: &[i32]| -> Vec<u16> { v.iter().map(|&c| c as u16).collect() };
    Graph3d {
        x_grid: xg,
        num_layers: caps.layers.len(),
        h_cap: caps.layers.iter().map(|l| layer(&l.h)).collect(),
        v_cap: caps.layers.iter().map(|l| layer(&l.v)).collect(),
        h_usage: vec![vec![0; xg * yg]; caps.layers.len()],
        v_usage: vec![vec![0; xg * yg]; caps.layers.len()],
    }
}
