// SPDX-License-Identifier: Apache-2.0
//! `reInitTree(net)` — throw a net's tree away and build it again from its pins, when the 2D maze
//! pass routed an edge onto a tree edge that does not hold the point it reached.
//!
//! ⛔ **The old tree's demand stays charged.** The reference clears the nodes and edges without
//! giving their usage back (only the edge being re-routed was ripped up before), then charges the
//! new tree on top. The net is counted twice from here on, and the passes after it see that.

use crate::brk_rsmt::{copy_st_tree, edge_shift_new, flute_congest, flute_normal, BrkGrid, Flutes, NetState, RouteKind, RsmtNet, StTree};
use crate::estimate::{capacity_lower_bound, LShape, Usage2d};
use crate::ndr_cost::NdrCostNet;
use crate::rsmt::ROUTER_FLUTE_ACCURACY;
use crate::mazeconv::{convert_to_mazeroute, SymbolicRoute};
use crate::spiral::{EdgeReg, SpiralNode};

/// The coefficient of both flute calls: the reference writes 1.2 here whatever the net.
const REINIT_COEFF_V: f32 = 1.2;

/// `reInitTree` — the call sequence, and nothing else.
///
/// ⚠️ The reference ends with `checkAndFixEmbeddedTree`, which cannot change a tree built here: it
/// moves an edge only when no edge crossing it shares an alias (`n1a`, `n2a`) with it, and the
/// edges are new, so every alias is 0. This is its only caller.
pub fn reinit_tree(id: usize, net: &RsmtNet<'_>, st: &mut NetState, grid: &mut BrkGrid<'_>, flutes: Flutes<'_>) -> Result<(), String> {
    let (x, y) = (net.pins_x, net.pins_y);
    // A net whose tree came from the other builder has no sorted pins yet: the normal call fills
    // them, and its tree is not used.
    if net.alpha > 0.0 {
        if let (_, Some(sorted)) = flute_normal(x, y, ROUTER_FLUTE_ACCURACY, REINIT_COEFF_V, flutes) {
            st.sorted = Some(sorted);
        }
    }
    let none = crate::brk_rsmt::SortedPins { xs: Vec::new(), ys: Vec::new(), s: Vec::new() };
    let mut rsmt = flute_congest(x, y, st.sorted.as_ref().unwrap_or(&none), ROUTER_FLUTE_ACCURACY, REINIT_COEFF_V, grid, flutes);
    if x.len() > 3 {
        edge_shift_new(&mut rsmt, x.len(), &grid.g.est);
    }
    let mut t = copy_st_tree(&rsmt, net).map_err(|e| format!("net {id}: {e:?}"))?;
    newroute_l_in_maze(&mut t, &net.ndr_net(id), grid);
    convert_to_mazeroute_net(&mut t);
    default_registers(&mut t);
    st.tree = Some(t);
    Ok(())
}

/// `newrouteLInMaze` — every edge of positive length as a straight line or the cheaper L.
///
/// ⛔ **A straight edge charges the COMMITTED usage, an L the ESTIMATE**, which nothing folds into
/// the committed usage any more: the demand of the new tree's L edges is not seen by the maze. The
/// costs are of the committed usage. Node statuses are left alone, unlike in `newrouteL`.
fn newroute_l_in_maze(t: &mut StTree, nn: &NdrCostNet, grid: &mut BrkGrid<'_>) {
    let (v_lb, h_lb) = (f64::from(capacity_lower_bound(grid.v_capacity)), f64::from(capacity_lower_bound(grid.h_capacity)));
    let (red_h, red_v) = (grid.red_h, grid.red_v);
    let cost = f64::from(nn.edge_cost);
    for (e, r) in t.edges.iter().zip(&mut t.routes) {
        if e.len <= 0 {
            r.kind = RouteKind::NoRoute;
            continue;
        }
        let (a, b) = (&t.nodes[e.n1], &t.nodes[e.n2]);
        let (x1, y1, x2, y2) = (i32::from(a.x), i32::from(a.y), i32::from(b.x), i32::from(b.y));
        let (ymin, ymax) = (y1.min(y2), y1.max(y2));
        r.kind = RouteKind::LRoute;
        if x1 == x2 {
            let mut g = grid.g.for_net(nn);
            (ymin..ymax).for_each(|y| g.update_usage_v(x1, y, cost));
            r.x_first = false;
            continue;
        }
        if y1 == y2 {
            let mut g = grid.g.for_net(nn);
            (x1..x2).for_each(|x| g.update_usage_h(x, y1, cost));
            r.x_first = true;
            continue;
        }
        let g = &*grid.g;
        let over_v = |x: i32, y: i32| {
            let (i, j) = (x as usize, y as usize);
            (g.usage_ndr_aware(nn, i, j, false, f64::from(g.usage_red_v(x, y, red_v(i, j)))) - v_lb).max(0.0)
        };
        let over_h = |x: i32, y: i32| {
            let (i, j) = (x as usize, y as usize);
            (g.usage_ndr_aware(nn, i, j, true, f64::from(g.usage_red_h(x, y, red_h(i, j)))) - h_lb).max(0.0)
        };
        let (mut l1, mut l2) = (0.0f64, 0.0f64);
        for j in ymin..ymax {
            l1 += over_v(x1, j);
            l2 += over_v(x2, j);
        }
        for j in x1..x2 {
            l1 += over_h(j, y2);
            l2 += over_h(j, y1);
        }
        let mut g = grid.g.for_net(nn);
        // ⛔ A tie goes to the second L.
        if l1 < l2 {
            g.update_v(x1, ymin, ymax, cost);
            g.update_h(x1, x2, y2, cost);
            r.x_first = false;
        } else {
            g.update_h(x1, x2, y1, cost);
            g.update_v(x2, ymin, ymax, cost);
            r.x_first = true;
        }
    }
}

/// `convertToMazerouteNet` — every edge's shape walked out into grid points.
fn convert_to_mazeroute_net(t: &mut StTree) {
    for (e, r) in t.edges.iter_mut().zip(&mut t.routes) {
        let (a, b) = (&t.nodes[e.n1], &t.nodes[e.n2]);
        let shape = match r.kind {
            RouteKind::LRoute => SymbolicRoute::L(if r.x_first { LShape::XFirst } else { LShape::YFirst }),
            _ => SymbolicRoute::NoRoute,
        };
        let m = convert_to_mazeroute((i32::from(a.x), i32::from(a.y)), (i32::from(b.x), i32::from(b.y)), e.len, shape);
        e.len = m.len;
        r.kind = RouteKind::MazeRoute;
        r.grids = m.grids.iter().map(|p| (p.x, p.y)).collect();
        r.routelen = m.routelen;
    }
}

/// The walk's registers of a node and an edge the reference has just created: its members' defaults,
/// the uninitialised ones zero (`resize` value-initialises).
fn default_registers(t: &mut StTree) {
    t.walk = t
        .nodes
        .iter()
        .map(|n| SpiralNode { x: n.x, y: n.y, top_layer: -1, bot_layer: -1, assigned: false, stack_alias: 0, status: n.status, h_id: -1, l_id: -1, edges: Vec::new() })
        .collect();
    t.edge_reg = vec![EdgeReg { alias: Some((0, 0)), assigned: false }; t.edges.len()];
}
