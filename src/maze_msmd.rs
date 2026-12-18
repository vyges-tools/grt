// SPDX-License-Identifier: Apache-2.0
//! Stage R14's router — `mazeRouteMSMDSequential`: one pass of 2D maze rip-up-and-reroute over every
//! net, on the shared router state.
//!
//! The rules are elsewhere and gated on their own: the rip-up gate ([`needs_ripup_check`]), the
//! congestion ordering ([`order_trees_for_ripup`]), the per-edge search ([`route_one_edge`]: region,
//! seeding, search, backtrace), and the tree surgery ([`split_edge`], [`update_route_type1`],
//! [`update_route_type2`], [`rewire_after_type2`]). This module is the call sequence over them, and
//! the adapter between the router's tree and the surgery's node/edge lists.
//!
//! A failed type-2 surgery rebuilds the net from its pins ([`reinit_tree`]) and starts it again.
//! ⚠️ A failed type-1 surgery is an error, as the reference's is with `-verbose` (GRT-169); without
//! it the reference rebuilds there too. The snapshot-batched variant is a separate mode.
//! The partial-slack pass needs the timer's per-net slack, and is refused without one.

use crate::graph2d::NDR_DEFICIT_COST;
use crate::brk_rsmt::{BrkGrid, Flutes, NetState, RouteKind, RsmtNet, StTree};
use crate::lroute::TreeNode;
use crate::maze::{
    netedge_order_dec, rewire_after_type2, route_one_edge_on, split_edge, update_route_type1, update_route_type2, EdgeContext, EdgeOutcome,
    MazeEdge, MazeNode, MazeSearch, RelaxInputs, SurgeryEdge,
};
use crate::mazecost::CostParams;
use crate::reinit_tree::reinit_tree;
use crate::ripup::{order_trees_for_ripup, OrderTree};
use crate::ripup_route::{give_back_committed, needs_ripup_check, CriticalCheck, RipupReason};
use crate::spiral::{EdgeReg, SpiralNode};

/// The arguments of one `mazeRouteMSMD(iter, expand, ripup_threshold, maze_edge_threshold,
/// ordering, via, L, cost_params, slack_th)` call.
#[derive(Debug, Clone, Copy)]
pub struct MsmdParams {
    pub iter: i32,
    pub expand: i32,
    pub ripup_threshold: i32,
    pub maze_edge_threshold: i32,
    pub ordering: bool,
    pub via: i32,
    pub l: i32,
    pub cost: CostParams,
    pub slack_th: f32,
    /// `critical_nets_percentage_` — non-zero turns on the partial-slack pass and the gate's
    /// critical arm. ⛔ A `float` in the reference: the threshold index is computed in f32.
    pub critical_nets_percentage: f32,
}

/// What a pass leaves for the run loop.
///
/// ⚠️ Not the `enlarge_` it computes per edge: that is the router's MEMBER, and run() routes with a
/// LOCAL `int enlarge_` that shadows it — nothing outside the pass reads the member.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MsmdResult {
    pub slack_th: f32,
}

/// `StNetOrder` — order the nets by their routes' congestion, then by slack, and write the stamped
/// slacks back onto the nets.
///
/// ⛔ OpenROAD #11963: per route edge the congestion is `max(0, usage − capacity)` PLUS
/// `100 × getNDRDeficit(net, edge)` — the tracks an NDR net misses there count as its overflow.
/// The sum is formed in `int` and stored clamped to `int16_t`'s maximum (the order key is that
/// narrow); a net's own deficit only, not the edge's.
pub fn st_net_order(net_ids: &[usize], nets: &[RsmtNet<'_>], state: &mut [NetState], grid: &BrkGrid<'_>) -> Vec<usize> {
    let g = &*grid.g;
    let trees: Vec<OrderTree> = net_ids
        .iter()
        .map(|&id| {
            let net = &nets[id];
            let cap = |x: i32, y: i32, h: bool| grid.caps.edge_capacity(net.min_layer, net.max_layer, x, y, h);
            let nn = net.ndr_net(id);
            let deficit = |x: i32, y: i32, h: bool| NDR_DEFICIT_COST * g.ndr.ndr_deficit(&nn, x as usize, y as usize, h);
            let mut overflow = 0i32;
            if let Some(t) = state[id].tree.as_ref() {
                for r in &t.routes {
                    for k in 0..r.routelen.max(0) as usize {
                        let ((ax, ay), (bx, by)) = (r.grids[k], r.grids[k + 1]);
                        if ax == bx {
                            let y = ay.min(by);
                            overflow += (i32::from(g.est.usage_v(ax as usize, y as usize)) - cap(ax, y, false)).max(0) + deficit(ax, y, false);
                        } else {
                            let x = ax.min(bx);
                            overflow += (i32::from(g.est.usage_h(x as usize, ay as usize)) - cap(x, ay, true)).max(0) + deficit(x, ay, true);
                        }
                    }
                }
            }
            let xmin = overflow.min(i32::from(i16::MAX));
            OrderTree { net: id.to_string(), xmin, slack: state[id].slack }
        })
        .collect();
    let ordered = order_trees_for_ripup(&trees);
    ordered
        .iter()
        .map(|t| {
            let id: usize = t.net.parse().expect("id");
            state[id].slack = t.slack;
            id
        })
        .collect()
}

/// `CalculatePartialSlack` — every routed net takes the timer's slack; the slack at index
/// `ceil(n * percentage / 100)` (clamped to the last) is the threshold, and every net ABOVE it is
/// stamped with the sentinel so the congestion sort, not slack, orders it. Returns the threshold.
///
/// ⛔ The index is `std::ceil(slacks.size() * critical_nets_percentage_ / 100)` with a `float`
/// percentage: computed in f32, then truncated into an `int`. An empty net list gives 0.0.
/// ⛔ With no timing constraints every slack is the timer's INF (`1E+30F`): the threshold is INF,
/// nothing is demoted, and the rip-up gate's critical arm (`slack <= INF`) is live for every net.
pub fn calculate_partial_slack(net_ids: &[usize], state: &mut [NetState], timer_slack: &[f32], critical_nets_percentage: f32) -> f32 {
    let mut slacks = Vec::with_capacity(net_ids.len());
    for &id in net_ids {
        let slack = timer_slack[id];
        slacks.push(slack);
        state[id].slack = slack;
    }
    slacks.sort_by(|a, b| a.partial_cmp(b).expect("a slack is never NaN"));
    let threshold_index = (slacks.len() as f32 * critical_nets_percentage / 100.0).ceil() as i32;
    let slack_th = if slacks.is_empty() { 0.0 } else { slacks[(threshold_index as usize).min(slacks.len() - 1)] };
    for &id in net_ids {
        if state[id].slack > slack_th {
            state[id].slack = crate::ripup::SLACK_SENTINEL;
        }
    }
    slack_th
}

/// `mazeRouteMSMDSequential` — the call sequence, and nothing else.
///
/// Per net (congestion order when `ordering`, else `net_ids`), per edge by descending route length:
/// recompute the length, skip if not over `maze_edge_threshold`, ask the gate (which gives the old
/// route back), search, move the path's ends onto the tree ([`attach_path_end`] for each side),
/// write the route and charge it.
///
/// `timer_slack` is the timer's slack per net id (`getNetSlack`), `None` without a liberty library.
pub fn maze_route_msmd_sequential(
    p: &MsmdParams,
    net_ids: &[usize],
    nets: &[RsmtNet<'_>],
    state: &mut [NetState],
    grid: &mut BrkGrid<'_>,
    timer_slack: Option<&[f32]>,
    flutes: Flutes<'_>,
) -> Result<MsmdResult, String> {
    let mut slack_th = p.slack_th;
    let order: Vec<usize> = if p.ordering {
        if p.critical_nets_percentage != 0.0 {
            let timer = timer_slack.ok_or("CalculatePartialSlack needs the timer's slacks; none bound")?;
            slack_th = calculate_partial_slack(net_ids, state, timer, p.critical_nets_percentage);
        }
        st_net_order(net_ids, nets, state, grid)
    } else {
        net_ids.to_vec()
    };
    let dims = (grid.g.est.x_grids as i32, grid.g.est.y_grids as i32);
    let mut search = MazeSearch::new(dims.0 as usize + 1, dims.1 as usize + 1);
    let mut order = order.into_iter();
    let mut again: Option<usize> = None;
    let mut rebuilds = 0;
    while let Some(id) = again.take().or_else(|| order.next()) {
        let net = &nets[id];
        let nn = net.ndr_net(id);
        let routelens: Vec<i32> = state[id].tree.as_ref().expect("tree").routes.iter().map(|r| r.routelen).collect();
        // The tree as the search and the surgery read it: built at the net's first rerouted edge and
        // kept in step after each one. Built per edge, it made a net of n edges cost n copies of it.
        let mut lists: Option<TreeLists> = None;
        for oe in netedge_order_dec(&routelens) {
            let eid = oe.edge_id;
            let st = &mut state[id];
            let t = st.tree.as_mut().expect("tree");
            let e = t.edges[eid];
            let (p1, p2) = ((t.nodes[e.n1].x as i32, t.nodes[e.n1].y as i32), (t.nodes[e.n2].x as i32, t.nodes[e.n2].y as i32));
            t.edges[eid].len = (p2.0 - p1.0).abs() + (p2.1 - p1.1).abs();
            if let Some(l) = lists.as_mut() {
                l.sedges[eid].len = t.edges[eid].len;
            }
            if t.edges[eid].len <= p.maze_edge_threshold {
                continue;
            }
            // The gate (`newRipupCheck` with the loop's threshold and critical slack).
            let (red_h, red_v) = (grid.red_h, grid.red_v);
            let reason = {
                let g = &*grid.g;
                let used_h = |x: i32, y: i32| f64::from(g.usage_red_h(x, y, red_h(x as usize, y as usize)));
                let used_v = |x: i32, y: i32| f64::from(g.usage_red_v(x, y, red_v(x as usize, y as usize)));
                let r = &t.routes[eid];
                let critical = Some(CriticalCheck {
                    enabled: p.critical_nets_percentage != 0.0,
                    last_routelen: r.last_routelen.max(0) as usize,
                    critical_slack: slack_th,
                    slack: st.slack,
                });
                let deficit = |x: i32, y: i32, horizontal: bool| g.ndr.has_ndr_deficit(horizontal, x as usize, y as usize);
                needs_ripup_check(&r.grids, r.routelen as usize, p.ripup_threshold, (grid.h_capacity, grid.v_capacity), critical, &used_h, &used_v, (nn.edge_cost > 1).then_some(&deficit))
            };
            let Some(reason) = reason else { continue };
            if reason == RipupReason::CriticalDetour {
                st.critical = true;
            }
            {
                let r = &t.routes[eid];
                give_back_committed(&mut grid.g.for_net(&nn), &r.grids, r.routelen as usize, nn.edge_cost);
            }
            // The search.
            let lists = lists.get_or_insert_with(|| TreeLists::of(t));
            debug_assert!(*lists == TreeLists::of(t), "net {id} edge {eid}: the kept lists left the tree");
            let outcome = {
                let g = &*grid.g;
                // `pos = (int) getUsageNDRAware(net, …, getUsageRedH/V) + L × last` (#11963).
                let used_h = |x: i32, y: i32| g.usage_ndr_aware(&nn, x as usize, y as usize, true, f64::from(g.usage_red_h(x, y, red_h(x as usize, y as usize)))) as i32;
                let used_v = |x: i32, y: i32| g.usage_ndr_aware(&nn, x as usize, y as usize, false, f64::from(g.usage_red_v(x, y, red_v(x as usize, y as usize)))) as i32;
                let last_h = |x: i32, y: i32| i32::from(g.est.last_usage_h(x as usize, y as usize));
                let last_v = |x: i32, y: i32| i32::from(g.est.last_usage_v(x as usize, y as usize));
                let relax = RelaxInputs {
                    l: p.l,
                    via: f64::from(p.via),
                    h_capacity: grid.h_capacity,
                    v_capacity: grid.v_capacity,
                    params: &p.cost,
                    used_h: &used_h,
                    used_v: &used_v,
                    last_h: &last_h,
                    last_v: &last_v,
                };
                let ctx = EdgeContext {
                    maze_edge_threshold: p.maze_edge_threshold,
                    expand: p.expand,
                    iter: p.iter,
                    is_critical: st.critical,
                    grid_size: dims,
                    num_terminals: t.num_terminals,
                    edge_cost: nn.edge_cost,
                    relax: &relax,
                    rip_up_says_reroute: true,
                };
                route_one_edge_on(&mut search, &lists.nodes, &lists.maze_edges, eid, &ctx)?
            };
            let EdgeOutcome::Routed { path, corr_edge, .. } = outcome else {
                return Err(format!("net {id} edge {eid}: the search did not route"));
            };
            let corr = |pt: (i32, i32)| corr_edge_at(&corr_edge, pt).expect("a path end is a seed");

            // The surgery, on the surgery's lists, then written back.
            let TreeLists { nodes, sedges, .. } = &mut *lists;
            let (e1, e2) = (path[0], *path.last().expect("a path has points"));
            let nt = t.num_terminals;
            let n2 = e.n2;
            let attached = attach_path_end(nodes, sedges, nt, e.n1, n2, p1, e1, eid, &corr)
                .and_then(|n1| attach_path_end(nodes, sedges, nt, e.n2, n1, p2, e2, eid, &corr));
            match attached {
                Ok(_) => {}
                // The rest of the net's edges are left, and the SAME net is entered again with its
                // new tree (`nidRPC--; break;`).
                Err(AttachError::NotOnOtherEdge) => {
                    rebuilds += 1;
                    if rebuilds > MAX_REBUILDS {
                        return Err(format!("net {id}: its tree was rebuilt {MAX_REBUILDS} times in one pass"));
                    }
                    reinit_tree(id, net, st, grid, flutes)?;
                    again = Some(id);
                    break;
                }
                Err(AttachError::NotOnOwnEdge(e)) => return Err(format!("GRT-169 net {id}: {e}")),
            }
            lists.write_back(t);

            let r = &mut t.routes[eid];
            (r.grids, r.routelen, r.kind) = (path.clone(), path.len() as i32 - 1, RouteKind::MazeRoute);
            t.edges[eid].len = (e1.0 - e2.0).abs() + (e1.1 - e2.1).abs();
            lists.take_edge(t, eid);
            let mut g = grid.g.for_net(&nn);
            use crate::estimate::Usage2d;
            for w in path.windows(2) {
                let ((ax, ay), (bx, by)) = (w[0], w[1]);
                if ax == bx {
                    g.update_usage_v(ax, ay.min(by), f64::from(nn.edge_cost));
                } else {
                    g.update_usage_h(ax.min(bx), ay, f64::from(nn.edge_cost));
                }
            }
        }
    }
    Ok(MsmdResult { slack_th })
}

/// The reference retries a rebuilt net without a bound; this stops a pass that would never end.
const MAX_REBUILDS: usize = 10_000;

/// The surgery could not place a path's end.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum AttachError {
    /// `updateRouteType1`: the point is not on the node's own edge.
    NotOnOwnEdge(String),
    /// `updateRouteType2`: the point is not on the edge the seeding recorded there.
    NotOnOtherEdge,
}

/// The tree edge the seeding recorded at `pt` — the reference's `corr_edge_[y][x]`, an array each
/// seeded point is WRITTEN into, so ⛔ a point seeded from two edges (a node they share) names the
/// LAST one written.
pub fn corr_edge_at(writes: &[((i32, i32), usize)], pt: (i32, i32)) -> Option<usize> {
    writes.iter().rev().find(|(q, _)| *q == pt).map(|&(_, e)| e)
}

/// Move one end of the re-routed edge (`n`, whose far end is `other`) onto the point the path
/// reached (`end`), when it differs from where the node stood (`at`) — the reference's
/// "consider subtree 1 / subtree 2" blocks.
///
/// ⛔ A PIN cannot move: it is first split ([`split_edge`]) and its stand-in moves instead. ⛔ If the
/// path's end sits on one of the node's own other edges it is a type-1 move; on any other edge of
/// the tree (`corr_edge` names it) it is type 2, and five nodes are rewired.
/// Returns the node now at this end (the stand-in, after a split).
#[allow(clippy::too_many_arguments)]
pub fn attach_path_end(
    nodes: &mut Vec<MazeNode>,
    edges: &mut Vec<SurgeryEdge>,
    num_terminals: usize,
    mut n: usize,
    other: usize,
    at: (i32, i32),
    end: (i32, i32),
    edge_id: usize,
    corr: &dyn Fn((i32, i32)) -> usize,
) -> Result<usize, AttachError> {
    if end == at {
        return Ok(n);
    }
    if n < num_terminals {
        n = split_edge(nodes, edges, other, n, edge_id);
    }
    if n < num_terminals {
        return Ok(n);
    }
    let ce = corr(end);
    let (endpt1, endpt2) = (edges[ce].n1, edges[ce].n2);
    let nb = &nodes[n].neighbours;
    let (mut a1, mut a2, mut ea1, mut ea2) = if nb[0].0 == other {
        (nb[1].0, nb[2].0, nb[1].1, nb[2].1)
    } else if nb[1].0 == other {
        (nb[0].0, nb[2].0, nb[0].1, nb[2].1)
    } else {
        (nb[0].0, nb[1].0, nb[0].1, nb[1].1)
    };
    if endpt1 == n || endpt2 == n {
        if endpt1 == a2 || endpt2 == a2 {
            std::mem::swap(&mut a1, &mut a2);
            std::mem::swap(&mut ea1, &mut ea2);
        }
        update_route_type1(nodes, n, a1, a2, end, edges, ea1, ea2).map_err(AttachError::NotOnOwnEdge)?;
        (nodes[n].x, nodes[n].y) = end;
    } else {
        let (c1, c2) = (endpt1, endpt2);
        update_route_type2(nodes, n, a1, a2, c1, c2, end, edges, ea1, ea2, ce).map_err(|_| AttachError::NotOnOtherEdge)?;
        (nodes[n].x, nodes[n].y) = end;
        rewire_after_type2(nodes, edges, n, other, a1, a2, c1, c2, edge_id, ea1, ea2, ce);
    }
    Ok(n)
}

/// One net's tree in the forms the search ([`MazeNode`], [`MazeEdge`]) and the surgery
/// ([`SurgeryEdge`]) read. Between two rerouted edges it equals [`TreeLists::of`] the tree.
#[derive(Debug, PartialEq)]
struct TreeLists {
    nodes: Vec<MazeNode>,
    maze_edges: Vec<MazeEdge>,
    sedges: Vec<SurgeryEdge>,
}

impl TreeLists {
    fn of(t: &StTree) -> TreeLists {
        TreeLists { nodes: maze_nodes_of(t), maze_edges: maze_edges_of(t), sedges: surgery_edges_of(t) }
    }

    /// Edge `j` as the tree now has it.
    fn take_edge(&mut self, t: &StTree, j: usize) {
        let (e, r) = (&t.edges[j], &t.routes[j]);
        let (m, s) = (&mut self.maze_edges[j], &mut self.sedges[j]);
        let len = r.routelen.max(0) as usize;
        (m.n1, m.n2, m.routelen) = (e.n1, e.n2, len);
        (s.n1, s.n2, s.routelen, s.len) = (e.n1, e.n2, len, e.len);
        s.is_maze_route = r.kind == RouteKind::MazeRoute;
        (s.n1a, s.n2a) = t.edge_reg.get(j).and_then(|g| g.alias).unwrap_or((0, 0));
        if m.grids != r.grids {
            m.grids.clone_from(&r.grids);
        }
        if s.grids != r.grids {
            s.grids.clone_from(&r.grids);
        }
    }

    /// The surgery's result onto the tree, and the lists back in step with it.
    fn write_back(&mut self, t: &mut StTree) {
        write_back(t, &self.nodes, &self.sedges);
        while self.maze_edges.len() < self.sedges.len() {
            self.maze_edges.push(MazeEdge { n1: 0, n2: 0, routelen: 0, grids: Vec::new() });
        }
        for j in 0..self.sedges.len() {
            self.take_edge(t, j);
        }
        // A tree without the registers: what the surgery set there was not kept.
        for (i, n) in self.nodes.iter_mut().enumerate().skip(t.walk.len()) {
            n.stack_alias = i;
        }
    }
}

fn maze_nodes_of(t: &StTree) -> Vec<MazeNode> {
    (0..t.nodes.len())
        .map(|i| MazeNode {
            x: t.nodes[i].x as i32,
            y: t.nodes[i].y as i32,
            neighbours: (0..t.nbr_count[i]).map(|k| (t.nbr[i][k], t.edge[i][k])).collect(),
            stack_alias: t.walk.get(i).map_or(i, |w| w.stack_alias),
        })
        .collect()
}

fn maze_edges_of(t: &StTree) -> Vec<MazeEdge> {
    t.edges
        .iter()
        .zip(&t.routes)
        .map(|(e, r)| MazeEdge { n1: e.n1, n2: e.n2, routelen: r.routelen.max(0) as usize, grids: r.grids.clone() })
        .collect()
}

fn surgery_edges_of(t: &StTree) -> Vec<SurgeryEdge> {
    t.edges
        .iter()
        .enumerate()
        .map(|(j, e)| {
            let r = &t.routes[j];
            let (n1a, n2a) = t.edge_reg.get(j).and_then(|g| g.alias).unwrap_or((0, 0));
            SurgeryEdge { n1: e.n1, n2: e.n2, n1a, n2a, routelen: r.routelen.max(0) as usize, grids: r.grids.clone(), is_maze_route: r.kind == RouteKind::MazeRoute, len: e.len }
        })
        .collect()
}

/// Write the surgery's lists back onto the tree. ⚠️ A node the split created starts as the
/// reference's `TreeNode` default: status 0, `hID`/`lID` -1, `topL`/`botL` -1, unassigned.
fn write_back(t: &mut StTree, nodes: &[MazeNode], edges: &[SurgeryEdge]) {
    for (i, n) in nodes.iter().enumerate() {
        if i == t.nodes.len() {
            t.nodes.push(TreeNode { x: n.x as i16, y: n.y as i16, status: 0 });
            t.nbr.push([0; 3]);
            t.edge.push([0; 3]);
            t.nbr_count.push(0);
            t.walk.push(SpiralNode { x: n.x as i16, y: n.y as i16, top_layer: -1, bot_layer: -1, assigned: false, stack_alias: n.stack_alias, status: 0, h_id: -1, l_id: -1, edges: Vec::new() });
        }
        (t.nodes[i].x, t.nodes[i].y) = (n.x as i16, n.y as i16);
        if let Some(w) = t.walk.get_mut(i) {
            (w.x, w.y, w.stack_alias) = (n.x as i16, n.y as i16, n.stack_alias);
        }
        t.nbr_count[i] = n.neighbours.len();
        for (k, &(v, e)) in n.neighbours.iter().enumerate() {
            t.nbr[i][k] = v;
            t.edge[i][k] = e;
        }
    }
    for (j, e) in edges.iter().enumerate() {
        if j == t.edges.len() {
            t.edges.push(crate::lroute::TreeEdge { n1: e.n1, n2: e.n2, len: e.len });
            t.routes.push(crate::brk_rsmt::TreeRoute::default());
            t.edge_reg.push(EdgeReg { alias: None, assigned: false });
        }
        t.edges[j] = crate::lroute::TreeEdge { n1: e.n1, n2: e.n2, len: e.len };
        let r = &mut t.routes[j];
        if r.grids != e.grids {
            r.grids.clone_from(&e.grids);
        }
        r.routelen = e.routelen as i32;
        if e.is_maze_route {
            r.kind = RouteKind::MazeRoute;
        }
        if let Some(g) = t.edge_reg.get_mut(j) {
            g.alias = Some((e.n1a, e.n2a));
        }
    }
}
