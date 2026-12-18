// SPDX-License-Identifier: Apache-2.0
//! R5 / R7 — `gen_brk_RSMT`, replayed call by call against the reference.
//!
//! Golden `brk_rsmt.json`: whole runs, every call in order. Per net the replay checks the builder
//! and its coefficient, the tree after edge shifting, the copied tree, the whole segment list and
//! each tree edge's route; per call, on small grids, the estimated usage at exit.
//!
//! The Steiner-tree engine's trees (alpha > 0) are INPUTS here — that engine is scored on its own.
//! The router's flute path calls the engine's pre-sorted FLUTE for real.
//!
//! ⛔ **Known divergence: the NDR OVERFLOW charge.** The reference's `updateEstUsage` goes through
//! `getCostNDRAware`, which grt does not implement yet. For an NDR net (edge cost > 1) with room on
//! its layers that cost is plain `±edgeCost` on R7's rip-up and re-route — so ordinary NDR runs
//! replay exactly. On an edge in NDR overflow it is `100 × edgeCost` (measured: usage 900 under a
//! cost-9 `clk`), and the plain rip-up leaves 891 behind. [`NDR_OVERFLOW`] names the runs that
//! reach it; they must diverge and every other run must match, so the list fails the day the NDR
//! cost lands.

use serde_json::Value;
use vyges_grt::*;

fn read(path: &str) -> Value {
    let text = std::fs::read_to_string(path).unwrap_or_else(|e| panic!("{path}: {e}"));
    serde_json::from_str(&text).expect("golden parses")
}

/// A golden split into parts (it is over the repo's file-size limit whole): `name` is the manifest —
/// the part files IN ORDER and the run count — and each part carries its `part` / `of`. The runs are
/// joined in manifest order; a missing, extra or reordered part, or a lost run, is a panic.
fn read_parts(dir: &str, name: &str) -> Value {
    let mut m = read(&format!("{dir}/{name}"));
    let names: Vec<String> = m["parts"].as_array().expect("manifest lists its parts").iter().map(|n| n.as_str().expect("part name").to_string()).collect();
    assert!(!names.is_empty(), "{name}: a manifest with no parts");
    let mut runs = Vec::new();
    for (i, part) in names.iter().enumerate() {
        let p = read(&format!("{dir}/{part}"));
        assert_eq!((p["part"].as_u64(), p["of"].as_u64()), (Some(i as u64 + 1), Some(names.len() as u64)), "{part}: out of order or from another split");
        runs.extend(p["runs"].as_array().expect("part runs").iter().cloned());
    }
    assert_eq!(Some(runs.len() as u64), m["run_count"].as_u64(), "{name}: the parts do not hold every run");
    m["runs"] = Value::Array(runs);
    m
}

fn int(v: &Value) -> i32 {
    v.as_i64().expect("integer") as i32
}

fn arr(v: &Value) -> &Vec<Value> {
    v.as_array().expect("array")
}

/// RLE rows of `[value..., count]` → one flat row of value tuples.
fn unrle(row: &Value) -> Vec<Vec<f64>> {
    arr(row)
        .iter()
        .flat_map(|p| {
            let p = arr(p);
            let vals: Vec<f64> = p[..p.len() - 1].iter().map(|v| v.as_f64().expect("number")).collect();
            std::iter::repeat_n(vals, int(&p[p.len() - 1]) as usize)
        })
        .collect()
}

/// A usage dump as `(est, red)` per edge, `[y][x]`.
fn usage(u: &Value, dir: &str) -> Vec<Vec<(f64, u16)>> {
    arr(&u[dir]).iter().map(|r| unrle(r).into_iter().map(|v| (v[0], v[1] as u16)).collect()).collect()
}

thread_local! {
    // ⚠️ Per thread: the tables hold `Rc`, so they cannot be shared across test threads.
    static LUT: vyges_stt::flute::lut::Lut =
        vyges_stt::flute::lut::load_tables(vyges_stt::flute::lut::MAX_LUT_DEGREE).expect("flute tables");
}

fn flutes(xs: &[i32], ys: &[i32], s: &[usize], acc: i32) -> RsmtTree {
    let t = LUT.with(|lut| vyges_stt::flute::medium_degree::flutes_all_degree_acc(lut, xs.len(), xs, ys, s, acc)).expect("flute builds a tree");
    RsmtTree { deg: t.deg, length: t.length, branch: t.branch.iter().map(|b| Branch { x: b.x, y: b.y, n: b.n }).collect() }
}

fn tree_of(v: &Value) -> RsmtTree {
    RsmtTree {
        deg: int(&v["deg"]) as usize,
        length: v["length"].as_i64().expect("length"),
        branch: arr(&v["branch"]).iter().map(|b| Branch { x: int(&b[0]), y: int(&b[1]), n: int(&b[2]) as usize }).collect(),
    }
}

fn seg(v: &Value, cost: i8) -> Segment {
    Segment { x1: int(&v[0]), y1: int(&v[1]), x2: int(&v[2]), y2: int(&v[3]), edge_cost: cost }
}

#[derive(Default, Debug)]
struct Seen {
    runs: usize,
    calls: usize,
    nets: usize,
    flute_nets: usize,
    shifted: usize,
    shifts: i32,
    copied: usize,
    routed_edges: usize,
    usage_checked: usize,
    ndr_checked: usize,
    r6_checked: usize,
    r6_segs: usize,
    boundaries: usize,
    boundary_nets: usize,
    incremental: usize,
    gate_hvh: usize,
    gate_vhv: usize,
    maze_routes: usize,
    maze_passes: usize,
    usage_errors: usize,
    loop_iterations: usize,
    snapshot_batched: usize,
    loops_removed: usize,
    r15_checked: usize,
    r16_checked: usize,
    r16_widened: usize,
    r16_res_aware: usize,
    r18_passes: usize,
    r18_ra_skipped: usize,
    emptied_routes: usize,
    r19_checked: usize,
    r19_defects: usize,
    r19_pin_stacks: usize,
    r20_checked: usize,
    r20_segments: usize,
    thinned: usize,
    loop_partial_slack: usize,
    loop_extra_stops: usize,
    stacked_pins: usize,
    htree: usize,
}

/// ⛔ Known limitation — INCREMENTAL passes. A pass that keeps other nets' routes
/// (`is_incremental_grt_`) rebuilds the used-grid sets from the COMMITTED usage at run() entry
/// (`rebuildUsedGrids`), which this replay does not carry: those runs match on the overflow outputs
/// and estimated usage at B7 and diverge on the COMMITTED usage — the other nets' routes — which is
/// what the used grids are rebuilt from. They must diverge exactly there, and every
/// other run must match — so this list fails the day the incremental setup lands.
/// `remove_buffers8` / `remove_buffers9` (NDR nets merged by `remove_buffers` between
/// `-start_incremental` and `-end_incremental`) entered the corpus at the f11b4276 capture as its
/// smallest NDR runs.
const INCREMENTAL: [&str; 6] = [
    "repair_antennas_adjacent_jumpers-",
    "repair_antennas_allow_congestion-",
    "repair_antennas_from_odb-",
    "repair_antennas_only_diodes-",
    "remove_buffers8-",
    "remove_buffers9-",
];

/// ⛔ Known limitation — the SNAPSHOT-BATCHED maze router. With a batch width configured and enough
/// nets, `mazeRouteMSMD` routes early iterations in parallel snapshot batches ("intentionally not
/// exact-preserving", per its own comment) instead of the sequential kernel this engine transcribes.
/// Those runs must diverge at their first loop iteration's result, and every other run must match.
const SNAPSHOT_BATCHED: [&str; 2] = ["snapshot_batched_smoke-", "snapshot_batched_single_thread_smoke-"];

/// Replay every run; list every run that diverges rather than stopping at the first. `bounds` is
/// the boundary golden: each run's router state after R7, R8, R9, R10, per `global_route`.
fn replay(g: &Value, bounds: &Value) -> Seen {
    let mut seen = Seen::default();
    let mut failed = Vec::new();
    let by_design: std::collections::HashMap<&str, &Value> =
        arr(&bounds["runs"]).iter().map(|r| (r["design"].as_str().expect("design"), r)).collect();
    for r in arr(&g["runs"]) {
        let who = r["design"].as_str().expect("design");
        let mut one = Seen::default();
        let b = by_design.get(who).copied();
        let (known, expect) = if INCREMENTAL.iter().any(|p| who.starts_with(p)) {
            (true, "B7: committed usage")
        } else if SNAPSHOT_BATCHED.iter().any(|p| who.starts_with(p)) {
            (true, "B14_1: getOverflow2D")
        } else {
            (false, "")
        };
        match (std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| replay_run(r, b, &mut one))), known) {
            (Ok(()), false) => seen = add(seen, one),
            (Err(e), true) => {
                let msg = e.downcast_ref::<String>().cloned().unwrap_or_default();
                if msg.contains(expect) {
                    if expect.starts_with("B7") {
                        seen.incremental += 1
                    } else {
                        seen.snapshot_batched += 1
                    }
                } else {
                    failed.push(format!("{who}: diverges, but not where expected ({expect}): {msg}"));
                }
            }
            (Ok(()), true) => failed.push(format!("{who}: now MATCHES where it was expected to diverge at {expect} — update the known list")),
            (Err(e), false) => failed.push(format!("{who}: {}", e.downcast_ref::<String>().cloned().unwrap_or_default())),
        }
    }
    assert!(failed.is_empty(), "{} runs diverge:\n{}", failed.len(), failed.join("\n"));
    seen
}

/// Compare our router state with one boundary: the overflow outputs, estimated usage, the
/// used-grid sets, and every routed net's node statuses and edge routes.
fn check_boundary(at: &str, b: &Value, scan: &Overflow2DScan, g2d: &Graph2d, state: &[NetState], seen: &mut Seen) {
    let tag = b["tag"].as_str().expect("tag");
    if !check_grid(at, b, scan, g2d, seen) {
        return;
    }
    let at = format!("{at} {tag}");
    for (id, n) in b["nets"].as_object().expect("nets") {
        check_net_2d(&at, tag, id, n, b, state, seen);
    }
    seen.boundaries += 1;
}

/// The router-wide half of a boundary: the scalars, both 2D usages, the history and the used-grid
/// sets. False for a THINNED loop boundary, which carries nothing more.
fn check_grid(at: &str, b: &Value, scan: &Overflow2DScan, g2d: &Graph2d, seen: &mut Seen) -> bool {
    let tag = b["tag"].as_str().expect("tag");
    let at = format!("{at} {tag}");
    assert_eq!((scan.total_overflow, scan.max_overflow, scan.ahth), (int(&b["total_overflow"]), int(&b["max_overflow"]), int(&b["ahth"])),
               "{at}: getOverflow2D (total, max, ahth)");
    if tag.starts_with("B12_") || tag.starts_with("B14_") || tag == "B15" {
        assert_eq!(scan.total_usage, int(&b["t_usage"]), "{at}: getOverflow2Dmaze tUsage");
    }
    // ⚠️ A THINNED loop boundary carries only its parameters and the scalars above.
    if b["thinned"].as_bool() == Some(true) {
        seen.thinned += 1;
        return false;
    }
    for (dir, rows) in [("H", &b["est"]["H"]), ("V", &b["est"]["V"])] {
        for (y, row) in arr(rows).iter().enumerate() {
            let flat: Vec<f64> = arr(row).iter().flat_map(|p| std::iter::repeat_n(p[0].as_f64().expect("f"), int(&p[1]) as usize)).collect();
            for (x, &want) in flat.iter().enumerate() {
                let ours = if dir == "H" { g2d.est.h(x, y) } else { g2d.est.v(x, y) };
                assert_eq!(ours, want, "{at}: estimated usage {dir} ({x}, {y})");
            }
        }
    }
    for (dir, rows) in [("H", &b["usage"]["H"]), ("V", &b["usage"]["V"])] {
        for (y, row) in arr(rows).iter().enumerate() {
            let flat: Vec<i32> = arr(row).iter().flat_map(|p| std::iter::repeat_n(int(&p[0]), int(&p[1]) as usize)).collect();
            for (x, &want) in flat.iter().enumerate() {
                let ours = if dir == "H" { g2d.est.usage_h(x, y) } else { g2d.est.usage_v(x, y) };
                assert_eq!(ours as i32, want, "{at}: committed usage {dir} ({x}, {y})");
            }
        }
    }
    // The congestion history, present from B13 on.
    for (key, what) in [("last", "last_usage"), ("cong", "congCNT")] {
        let Some(rows) = b.get(key) else { continue };
        for (dir, rows) in [("H", &rows["H"]), ("V", &rows["V"])] {
            for (y, row) in arr(rows).iter().enumerate() {
                let flat: Vec<i32> = arr(row).iter().flat_map(|p| std::iter::repeat_n(int(&p[0]), int(&p[1]) as usize)).collect();
                for (x, &want) in flat.iter().enumerate() {
                    let ours = match (key, dir) {
                        ("last", "H") => g2d.est.last_usage_h(x, y) as i32,
                        ("last", _) => g2d.est.last_usage_v(x, y) as i32,
                        (_, "H") => g2d.est.cong_cnt_h(x, y) as i32,
                        _ => g2d.est.cong_cnt_v(x, y) as i32,
                    };
                    assert_eq!(ours, want, "{at}: {what} {dir} ({x}, {y})");
                }
            }
        }
    }
    for (dir, ours) in [("H", &g2d.used_h), ("V", &g2d.used_v)] {
        let want: Vec<(i32, i32)> = arr(&b["used"][dir]).iter().map(|p| (int(&p[0]), int(&p[1]))).collect();
        assert_eq!(ours.iter().copied().collect::<Vec<_>>(), want, "{at}: used grids {dir}");
    }
    true
}

/// One net's 2D state at a boundary: its tree, topology, slack and maze routes.
fn check_net_2d(at: &str, tag: &str, id: &str, n: &Value, b: &Value, state: &[NetState], seen: &mut Seen) {
    {
        let id: usize = id.parse().expect("net id");
        let t = state[id].tree.as_ref().unwrap_or_else(|| panic!("{at}: net {id} has no tree"));
        let nodes: Vec<(i32, i32, i32)> = arr(&n["nodes"]).iter().map(|v| (int(&v[0]), int(&v[1]), int(&v[2]))).collect();
        let ours: Vec<(i32, i32, i32)> = t.nodes.iter().map(|v| (v.x as i32, v.y as i32, v.status as i32)).collect();
        assert_eq!(ours, nodes, "{at}: net {id} nodes (x, y, status)");
        let edges: Vec<[i32; 7]> = arr(&n["edges"]).iter().map(|e| std::array::from_fn(|k| int(&e[k]))).collect();
        let ours: Vec<[i32; 7]> = t.edges.iter().zip(&t.routes).map(|(e, r)| {
            [e.n1 as i32, e.n2 as i32, e.len, r.kind as i32, r.x_first as i32, r.hvh as i32, r.z_point as i32]
        }).collect();
        assert_eq!(ours, edges, "{at}: net {id} edges (n1, n2, len, type, xFirst, HVH, Zpoint)");
        seen.boundary_nets += 1;
        if let Some(topo) = b.get("topo").and_then(|t| t.get(id.to_string())) {
            for (i, v) in arr(topo).iter().enumerate() {
                let cnt = int(&v[0]) as usize;
                let want: Vec<(usize, usize)> = (0..cnt).map(|k| (int(&v[1 + k]) as usize, int(&v[4 + k]) as usize)).collect();
                let ours: Vec<(usize, usize)> = (0..t.nbr_count[i]).map(|k| (t.nbr[i][k], t.edge[i][k])).collect();
                assert_eq!(ours, want, "{at}: net {id} node {i} neighbours (count {cnt})");
            }
        }
        if let Some(ns) = b.get("netstate").and_then(|t| t.get(id.to_string())) {
            assert_eq!((state[id].slack.to_bits(), state[id].critical), (int(&ns["slack_bits"]) as u32, ns["critical"].as_bool().expect("critical")),
                       "{at}: net {id} (slack bits, critical)");
        }
        for (eid, r) in t.routes.iter().enumerate().filter(|(_, r)| r.kind == RouteKind::MazeRoute) {
            let g = &b["grids"][format!("{id},{eid}")];
            assert!(!g.is_null(), "{at}: net {id} edge {eid}: a maze route the reference does not have");
            let pts: Vec<(i32, i32)> = arr(&g["points"]).iter().map(|p| (int(&p[0]), int(&p[1]))).collect();
            assert_eq!((r.routelen, r.last_routelen, &r.grids[..=r.routelen as usize]), (int(&g["routelen"]), int(&g["last"]), &pts[..]),
                       "{at}: net {id} edge {eid} maze route (routelen, last_routelen, grids)");
            seen.maze_routes += 1;
        }
        if tag == "B10" && t.num_terminals > 2 {
            // A Z route on a net of more than two terminals came through the congestion gate.
            for r in t.routes.iter().filter(|r| r.kind == RouteKind::ZRoute) {
                if r.hvh { seen.gate_hvh += 1 } else { seen.gate_vhv += 1 }
            }
        }
    }
}

/// A boundary from B18 on, where the 3D tree is canonical: the grid half, then each net's 3D tree —
/// nodes (x, y, status), edges (n1, n2, len, type), neighbours, slack, every maze route's
/// (routelen, x, y, layer) and every node's layer bookkeeping — and the 3D usage.
///
/// ⚠️ Not compared: an edge's xFirst / HVH / Zpoint and `last_routelen` — 2D-stage fields nothing
/// reads after R16, which the 3D tree does not carry.
#[allow(clippy::too_many_arguments)]
fn check_boundary_3d(at: &str, b: &Value, scan: &Overflow2DScan, g2d: &Graph2d, g3: &Graph3d, state: &[NetState], nets: &[RsmtNet<'_>], seen: &mut Seen) {
    assert!(check_grid(at, b, scan, g2d, seen), "{at}: a 3D boundary is never thinned");
    let at = format!("{at} {}", b["tag"].as_str().expect("tag"));
    let (xg, yg) = (int(&b["xg"]) as usize, int(&b["yg"]) as usize);
    let want = graph3d_from(&serde_json::json!({ "c3": b["u3"], "u3": b["u3"] }), xg, yg);
    assert_eq!((&g3.h_usage, &g3.v_usage), (&want.h_usage, &want.v_usage), "{at}: 3D usage");
    for (id, n) in b["nets"].as_object().expect("nets") {
        let id: usize = id.parse().expect("net id");
        let t = state[id].tree3d.as_ref().unwrap_or_else(|| panic!("{at}: net {id} has no 3D tree"));
        let nodes: Vec<(i32, i32, i32)> = arr(&n["nodes"]).iter().map(|v| (int(&v[0]), int(&v[1]), int(&v[2]))).collect();
        let ours: Vec<(i32, i32, i32)> = t.nodes.iter().map(|v| (i32::from(v.x), i32::from(v.y), i32::from(v.status))).collect();
        assert_eq!(ours, nodes, "{at}: net {id} nodes (x, y, status)");
        let edges: Vec<[i32; 4]> = arr(&n["edges"]).iter().map(|e| std::array::from_fn(|k| int(&e[k]))).collect();
        let ours: Vec<[i32; 4]> = t.edges.iter().map(|e| [e.n1 as i32, e.n2 as i32, e.len, e.route_type as i32]).collect();
        assert_eq!(ours, edges, "{at}: net {id} edges (n1, n2, len, type)");
        if let Some(topo) = b.get("topo").and_then(|t| t.get(id.to_string())) {
            for (i, v) in arr(topo).iter().enumerate() {
                let cnt = int(&v[0]) as usize;
                let want: Vec<(usize, usize)> = (0..cnt).map(|k| (int(&v[1 + k]) as usize, int(&v[4 + k]) as usize)).collect();
                assert_eq!(t.nodes[i].nbr, want, "{at}: net {id} node {i} neighbours");
            }
        }
        if let Some(ns) = b.get("netstate").and_then(|t| t.get(id.to_string())) {
            assert_eq!((state[id].slack.to_bits(), state[id].critical), (int(&ns["slack_bits"]) as u32, ns["critical"].as_bool().expect("critical")), "{at}: net {id} (slack bits, critical)");
        }
        for (eid, e) in t.edges.iter().enumerate().filter(|(_, e)| e.route_type == vyges_grt::RouteType::MazeRoute) {
            let g = &b["grids"][format!("{id},{eid}")];
            assert!(!g.is_null(), "{at}: net {id} edge {eid}: a maze route the reference does not have");
            let pts: Vec<(i16, i16, i16)> = arr(&g["points"]).iter().map(|p| (int(&p[0]) as i16, int(&p[1]) as i16, int(&p[2]) as i16)).collect();
            // ⚠️ `updateRouteType2` with `len_A1A2 == 1` CLEARS the grids and never resizes them: the
            // reference's vector is EMPTY with `routelen` 0 (its captured size says so). Ours too.
            let size = int(&g["size"]) as usize;
            assert_eq!(e.grids.len().min(e.routelen as usize + 1), size.min(int(&g["routelen"]) as usize + 1), "{at}: net {id} edge {eid}: points held (reference size {size})");
            if size == 0 {
                seen.emptied_routes += 1;
                continue;
            }
            let ours: Vec<(i16, i16, i16)> = e.grids.iter().take(e.routelen as usize + 1).map(|q| (q.x, q.y, q.layer)).collect();
            assert_eq!((e.routelen, ours), (int(&g["routelen"]), pts), "{at}: net {id} edge {eid} (routelen, grids)");
            seen.maze_routes += 1;
        }
        let ours: Vec<[i32; 6]> = t.nodes.iter().map(|w| [i32::from(w.conn.top_layer), i32::from(w.conn.bot_layer), w.conn.h_id, w.conn.l_id, i32::from(w.conn.con_cnt), i32::from(w.assigned)]).collect();
        let want: Vec<[i32; 6]> = arr(&b["layers"][id.to_string()]).iter().map(|v| std::array::from_fn(|k| int(&v[k]))).collect();
        assert_eq!(ours, want, "{at}: net {id} nodes (topL, botL, hID, lID, conCNT, assigned)");
        let a = arr(&b["attrs"][id.to_string()]);
        let range = state[id].layer_range.unwrap_or((nets[id].min_layer, nets[id].max_layer));
        assert_eq!((range.0 as i32, range.1 as i32), (int(&a[3]), int(&a[4])), "{at}: net {id} layer range");
        seen.boundary_nets += 1;
    }
    seen.boundaries += 1;
}

/// The first edge where a grid differs from a usage dump, if any.
fn usage_diff(est: &EstimateGrid, u: &Value) -> Option<String> {
    for (dir, rows) in [("H", usage(u, "H")), ("V", usage(u, "V"))] {
        for (y, row) in rows.iter().enumerate() {
            for (x, &(e, _)) in row.iter().enumerate() {
                let ours = if dir == "H" { est.h(x, y) } else { est.v(x, y) };
                if ours != e {
                    return Some(format!("{dir} ({x}, {y}): engine {ours}, reference {e}"));
                }
            }
        }
    }
    None
}

/// One captured `gen_brk_RSMT` call's nets, owned so the call's `RsmtNet`s can borrow them.
struct CallNets {
    pins: Vec<(Vec<i32>, Vec<i32>)>,
    lecs: Vec<Vec<i8>>,
    by_id: Vec<Option<usize>>,
    ids: Vec<usize>,
}

impl CallNets {
    fn of(c: &Value, max_id: usize) -> CallNets {
        let tnets = arr(&c["nets"]);
        let mut by_id: Vec<Option<usize>> = vec![None; max_id + 1];
        for (i, n) in tnets.iter().enumerate() {
            by_id[int(&n["id"]) as usize] = Some(i);
        }
        CallNets {
            pins: tnets.iter().map(|n| arr(&n["pins"]).iter().map(|p| (int(&p[0]), int(&p[1]))).unzip()).collect(),
            lecs: tnets.iter().map(|n| arr(&n["lec"]).iter().map(|v| int(v) as i8).collect()).collect(),
            by_id,
            ids: tnets.iter().map(|n| int(&n["id"]) as usize).collect(),
        }
    }

    /// Indexed by net id; absent ids stay empty.
    fn nets<'a>(&'a self, c: &Value) -> Vec<RsmtNet<'a>> {
        let tnets = arr(&c["nets"]);
        self.by_id
            .iter()
            .map(|slot| match slot {
                Some(i) => {
                    let n = &tnets[*i];
                    RsmtNet {
                        pins_x: &self.pins[*i].0,
                        pins_y: &self.pins[*i].1,
                        alpha: n["alpha"].as_f64().expect("alpha") as f32,
                        edge_cost: int(&n["cost"]) as i8,
                        min_layer: int(&n["min"]) as usize,
                        max_layer: int(&n["max"]) as usize,
                        layer_edge_cost: &self.lecs[*i],
                    }
                }
                None => RsmtNet { pins_x: &[], pins_y: &[], alpha: 0.0, edge_cost: 1, min_layer: 0, max_layer: 0, layer_edge_cost: &[] },
            })
            .collect()
    }
}

/// The grid a captured call entered with: estimated usage and reductions on small grids, zero
/// otherwise; the 3D capacities on small grids.
fn call_entry(c: &Value, xg: usize, yg: usize) -> (EstimateGrid, Vec<u16>, Vec<u16>, Caps3D) {
    let mut est = EstimateGrid::new(xg, yg);
    let (mut red_h, mut red_v) = (vec![0u16; xg * yg], vec![0u16; xg * yg]);
    let mut caps = Caps3D { x_grid: xg, layers: Vec::new() };
    if c["small"].as_bool().expect("small") {
        for (y, row) in usage(&c["entry"], "H").iter().enumerate() {
            for (x, &(e, red)) in row.iter().enumerate() {
                est.update_h(x as i32, x as i32 + 1, y as i32, e);
                red_h[y * xg + x] = red;
            }
        }
        for (y, row) in usage(&c["entry"], "V").iter().enumerate() {
            for (x, &(e, red)) in row.iter().enumerate() {
                est.update_v(x as i32, y as i32, y as i32 + 1, e);
                red_v[y * xg + x] = red;
            }
        }
        let layer_rows = |d: &str| -> Vec<Vec<i32>> {
            arr(&c["caps"][d]).iter().map(|l| arr(l).iter().flat_map(|row| unrle(row).into_iter().map(|v| v[0] as i32)).collect()).collect()
        };
        caps.layers = layer_rows("H").into_iter().zip(layer_rows("V")).map(|(h, v)| CapLayer { h, v }).collect();
    }
    (est, red_h, red_v, caps)
}

/// The positive-length edges of `tree`, n1 to n2, in edge order — what the reference's segment
/// list held before OpenROAD #12172.
fn tree_segments(tree: &StTree, cost: i8) -> Vec<Segment> {
    (0..tree.edges.len()).filter(|&k| tree.edges[k].len > 0).map(|k| edge_segment(tree, k, cost)).collect()
}

/// Each positive-length edge's segment and L bend (`route.xFirst`), in edge order.
fn tree_bends(tree: &StTree, cost: i8) -> Vec<(Segment, bool)> {
    (0..tree.edges.len()).filter(|&k| tree.edges[k].len > 0).map(|k| (edge_segment(tree, k, cost), tree.routes[k].x_first)).collect()
}

/// One `gen_brk_RSMT` call's result against its capture: every net's builder, tree, copy and segment
/// list, its L routes and — on a small grid — the exit usage.
#[allow(clippy::too_many_arguments)]
fn check_call(at: &str, c: &Value, cn: &CallNets, flags: BrkFlags, sum: &BrkSummary, state: &[NetState], g2d: &Graph2d, red: (&[u16], &[u16]), ndr: bool, seen: &mut Seen) {
    let tnets = arr(&c["nets"]);
    let small = c["small"].as_bool().expect("small");
    let xg = int(&c["xg"]) as usize;
    for (rec, n) in sum.nets.iter().zip(tnets) {
        let id = int(&n["id"]) as usize;
        let at = format!("{at}: net {id} {}", n["name"].as_str().unwrap_or(""));
        let rp = &n["rp"];
        let kind = match rp["kind"].as_str() {
            Some("stt") => TreeKind::Stt,
            Some("normal") => TreeKind::Normal,
            Some("congest") => TreeKind::Congest,
            k => panic!("{at}: kind {k:?}"),
        };
        assert_eq!(rec.kind, kind, "{at}: builder");
        assert_eq!(rec.coeff_v.map(f32::to_bits), rp["coeff_bits"].as_u64().map(|b| b as u32), "{at}: coeffV");
        let tri = |v: &Value| match int(v) { -1 => None, b => Some(b == 1) };
        assert_eq!(rec.htree, if flags.no_adj { None } else { tri(&rp["htree"]) }, "{at}: HTreeSuite");
        assert_eq!(rec.congested, tri(&rp["cong"]), "{at}: netCongestion");
        assert_eq!(rec.shifts, n.get("rx").map(int), "{at}: edgeShiftNew's count");
        assert_eq!(rec.tree, tree_of(&n["rt"]), "{at}: the tree");
        seen.htree += (rec.htree == Some(true)) as usize;
        if kind != TreeKind::Stt {
            seen.flute_nets += 1;
        }
        if let Some(s) = rec.shifts {
            seen.shifted += 1;
            seen.shifts += s;
        }
        if let Some(rc) = n.get("rc") {
            let t = rec.copied.as_ref().expect("copied");
            for (i, node) in arr(&rc["nodes"]).iter().enumerate() {
                let nb: Vec<(usize, usize)> = arr(&node[4]).iter().map(|p| (int(&p[0]) as usize, int(&p[1]) as usize)).collect();
                let ours: Vec<(usize, usize)> = (0..t.nbr_count[i]).map(|k| (t.nbr[i][k], t.edge[i][k])).collect();
                assert_eq!(
                    (t.nodes[i].x as i32, t.nodes[i].y as i32, t.nodes[i].status as i32, t.nbr_count[i] as i32, ours),
                    (int(&node[0]), int(&node[1]), int(&node[2]), int(&node[3]), nb),
                    "{at}: copied node {i}"
                );
            }
            let edges: Vec<(usize, usize, i32)> = arr(&rc["edges"]).iter().map(|e| (int(&e[0]) as usize, int(&e[1]) as usize, int(&e[2]))).collect();
            assert_eq!(t.edges.iter().map(|e| (e.n1, e.n2, e.len)).collect::<Vec<_>>(), edges, "{at}: copied edges");
            let want: Vec<i32> = arr(&rc["pins"]).iter().map(int).collect();
            assert_eq!(t.node_to_pin_idx, want, "{at}: node_to_pin_idx");
            let i = cn.by_id[id].expect("net");
            let mut pos: Vec<(i32, i32)> = cn.pins[i].0.iter().copied().zip(cn.pins[i].1.iter().copied()).collect();
            pos.sort();
            seen.stacked_pins += pos.windows(2).any(|w| w[0] == w[1]) as usize;
            seen.copied += 1;
        }
        let cost = int(&n["cost"]) as i8;
        let rs: Vec<Segment> = arr(&n["rs"]).iter().map(|s| seg(s, cost)).collect();
        // OpenROAD #12172 (b6cfa691 pin) dropped the segment list for the tree's edges. The
        // capture is the OLD reference's list, which R7 APPENDED to: its tail is this call's
        // segments, and they are the copied tree's positive-length edges, n1 to n2, in edge order.
        let ours = tree_segments(state[id].tree.as_ref().expect("every call copies its tree"), cost);
        if !flags.re_route {
            assert_eq!(ours.len(), rs.len(), "{at}: R5's list is its tree's edges");
        }
        assert_eq!(ours[..], rs[rs.len() - ours.len()..], "{at}: the tree edges are the segment list");
        if let Some(rr) = n.get("rr") {
            let want: Vec<TreeRoute> = arr(rr).iter().map(|e| TreeRoute {
                kind: match int(&e[0]) { 0 => RouteKind::NoRoute, 1 => RouteKind::LRoute, t => panic!("{at}: route type {t}") },
                x_first: int(&e[1]) == 1,
                ..TreeRoute::default()
            }).collect();
            let t = state[id].tree.as_ref().expect("routed");
            // ⚠️ Large grids carry no usage in the dump, so their L decisions cannot be
            // replayed; their trees, copies and segment lists still are.
            if small {
                assert_eq!(t.routes, want, "{at}: newrouteL");
                seen.routed_edges += want.len();
            }
        }
        seen.nets += 1;
    }
    assert_eq!(sum.nets.len(), tnets.len(), "{at}: nets visited");
    if small {
        let exit = (usage(&c["exit"], "H"), usage(&c["exit"], "V"));
        for (dir, rows) in [("H", &exit.0), ("V", &exit.1)] {
            for (y, row) in rows.iter().enumerate() {
                for (x, &(e, r)) in row.iter().enumerate() {
                    let (ours, our_red) = if dir == "H" { (g2d.est.h(x, y), red.0[y * xg + x]) } else { (g2d.est.v(x, y), red.1[y * xg + x]) };
                    assert!(ours == e && our_red == r, "{at}: exit usage {dir} ({x}, {y}): engine {ours}/{our_red}, reference {e}/{r}");
                }
            }
        }
        seen.usage_checked += 1;
        seen.ndr_checked += (ndr && flags.re_route) as usize;
    }
}

const R5_FLAGS: BrkFlags = BrkFlags { congestion_driven: false, re_route: false, no_adj: false };
const R7_FLAGS: BrkFlags = BrkFlags { congestion_driven: true, re_route: true, no_adj: false };

fn replay_run(r: &Value, bounds: Option<&Value>, seen: &mut Seen) {
    let who = r["design"].as_str().expect("design");
    let calls = arr(&r["calls"]);
    let ndr = calls.iter().flat_map(|c| arr(&c["nets"])).any(|n| int(&n["cost"]) != 1);
    let max_id = calls.iter().flat_map(|c| arr(&c["nets"])).map(|n| int(&n["id"]) as usize).max().unwrap_or(0);
    assert!(calls.len().is_multiple_of(2), "{who}: gen_brk_RSMT calls come in pairs (R5, R7)");
    let group: Vec<&Value> = bounds.map(|b| arr(&b["boundaries"]).iter().collect()).unwrap_or_default();
    // Each `global_route` is one (R5, R7) pair and one group of boundaries.
    for (pass, pair) in calls.chunks(2).enumerate() {
        let (c5, c7) = (&pair[0], &pair[1]);
        for (c, want) in [(c5, R5_FLAGS), (c7, R7_FLAGS)] {
            let f = arr(&c["flags"]);
            // The old reference's genTree (f[2]) was R7's re-route flag; newType (f[3]) was 0.
            let flags = BrkFlags { congestion_driven: int(&f[0]) == 1, re_route: int(&f[1]) == 1, no_adj: int(&f[4]) == 1 };
            assert_eq!((flags, int(&f[2]) == 1, int(&f[3])), (want, want.re_route, 0), "{who}: run()'s two gen_brk_RSMT calls");
        }
        let (xg, yg) = (int(&c5["xg"]) as usize, int(&c5["yg"]) as usize);
        // A fresh router per global_route: the reference rebuilds its nets each call.
        let mut state: Vec<NetState> = vec![NetState::default(); max_id + 1];
        let at5 = format!("{who} call {}", 2 * pass);
        if c5["small"].as_bool().expect("small") {
            replay_chain(who, pass, c5, c7, &group, bounds, max_id, ndr, &mut state, seen);
        } else {
            // A large grid carries no usage: R5 and R7 each from their captured inputs.
            for (k, (c, flags)) in [(c5, R5_FLAGS), (c7, R7_FLAGS)].into_iter().enumerate() {
                let at = format!("{who} call {}", 2 * pass + k);
                let cn = CallNets::of(c, max_id);
                let nets = cn.nets(c);
                let (est, red_h, red_v, caps) = call_entry(c, xg, yg);
                for n in arr(&c["nets"]) {
                    let id = int(&n["id"]) as usize;
                    let cost = int(&n["cost"]) as i8;
                    if flags.re_route {
                        // R6's bends, as captured, onto the tree R5 copied: its positive-length
                        // edges are the captured segments, in order, and each becomes an L route.
                        let rl: Vec<(Segment, bool)> = arr(&n["rl"]).iter().map(|s| (seg(s, cost), int(&s[4]) == 1)).collect();
                        let tree = state[id].tree.as_mut().expect("R5 copied the tree");
                        assert_eq!(tree_segments(tree, cost), rl.iter().map(|s| s.0).collect::<Vec<_>>(), "{at}: net {id}: R7's incoming edges are not R5's");
                        let ks: Vec<usize> = (0..tree.edges.len()).filter(|&k| tree.edges[k].len > 0).collect();
                        for (k, (_, x_first)) in ks.into_iter().zip(rl) {
                            tree.routes[k] = TreeRoute { kind: RouteKind::LRoute, x_first, ..TreeRoute::default() };
                        }
                    }
                }
                let mut g2d = Graph2d::new(xg, yg, 1);
                g2d.est = est;
                let (rh, rv) = (red_h.clone(), red_v.clone());
                let red_h_f = move |x: usize, y: usize| rh[y * xg + x];
                let red_v_f = move |x: usize, y: usize| rv[y * xg + x];
                let stt: std::collections::HashMap<usize, RsmtTree> = arr(&c["nets"]).iter().map(|n| (int(&n["id"]) as usize, tree_of(&n["rt"]))).collect();
                let mut grid = BrkGrid { g: &mut g2d, red_h: &red_h_f, red_v: &red_v_f, caps: &caps, h_capacity: int(&c["hcap"]), v_capacity: int(&c["vcap"]), via_cost: 0.0 };
                let sum = gen_brk_rsmt(flags, &cn.ids, &nets, &mut state, &mut grid, &|id| stt[&id].clone(), &flutes).unwrap_or_else(|e| panic!("{at}: {e:?}"));
                check_call(&at, c, &cn, flags, &sum, &state, &g2d, (&red_h, &red_v), ndr, seen);
            }
            let _ = at5;
        }
        seen.calls += 2;
    }
    seen.runs += 1;
}

/// A small grid's whole run through the library's sequencer, checked at every boundary.
#[allow(clippy::too_many_arguments)]
fn replay_chain(who: &str, pass: usize, c5: &Value, c7: &Value, group: &[&Value], bounds: Option<&Value>, max_id: usize, ndr: bool, state: &mut [NetState], seen: &mut Seen) {
    let (xg, yg) = (int(&c5["xg"]) as usize, int(&c5["yg"]) as usize);
    let at = format!("{who} call {}", 2 * pass + 1);
    let at_b = |tag: &str| group.iter().filter(|x| x["tag"] == tag).nth(pass).copied();
    let cn = CallNets::of(c5, max_id);
    let nets = cn.nets(c5);
    let cn7 = CallNets::of(c7, max_id);
    assert_eq!(cn7.ids, cn.ids, "{at}: R7 routes R5's nets");
    let (entry, red_h, red_v, caps) = call_entry(c5, xg, yg);
    // The 2D capacity is setup's; the capture holds it at B7 (an INPUT — zero when B7 is absent,
    // where the run stops before anything reads it).
    let (mut cap_h, mut cap_v) = (vec![0u16; xg * yg], vec![0u16; xg * yg]);
    if let Some(b7) = at_b("B7") {
        for (d, cap) in [("H", &mut cap_h), ("V", &mut cap_v)] {
            for (y, row) in arr(&b7["cap"][d]).iter().enumerate() {
                let flat: Vec<u16> = arr(row).iter().flat_map(|p| std::iter::repeat_n(int(&p[0]) as u16, int(&p[1]) as usize)).collect();
                for (x, c) in flat.into_iter().enumerate() {
                    cap[y * xg + x] = c;
                }
            }
        }
    }
    // Per-net inputs setup produced: the slack (seeded from B13 — the timing setup's), and the
    // layer-assignment attributes (from B15/B16); defaults where the run stops before reading them.
    let mut slack = vec![(0.0f32, false); max_id + 1];
    if let Some(b13) = at_b("B13") {
        for (id, ns) in b13["netstate"].as_object().expect("netstate") {
            slack[id.parse::<usize>().expect("id")] = (f32::from_bits(int(&ns["slack_bits"]) as u32), ns["critical"].as_bool().expect("critical"));
        }
    }
    let (b15, b16) = (at_b("B15"), at_b("B16"));
    let attrs = match (b15, b16) {
        (Some(b15), Some(b16)) => layer_attrs(b15, b16, max_id + 1),
        _ => vec![NetLayerAttrs { pin_layers: Vec::new(), has_ndr: false, is_clock: false, is_res_aware: false, layer_edge_cost: Vec::new(), ndr_width: Vec::new(), sta_slack: 0.0 }; max_id + 1],
    };
    let dims = b15.map(|b| b["dims"].clone()).unwrap_or(Value::Null);
    let dirs: Vec<LayerDir> = if dims.is_null() { Vec::new() } else { arr(&dims["dirs"]).iter().map(|d| match d.as_str() { Some("H") => LayerDir::Horizontal, Some("V") => LayerDir::Vertical, _ => LayerDir::Other }).collect() };
    let flag = |k: &str| !dims.is_null() && int(&dims[k]) == 1;
    let origin = if dims.is_null() { GridOrigin { tile_size: 1, x_corner: 0, y_corner: 0 } } else { GridOrigin { tile_size: int(&dims["tile"]), x_corner: int(&dims["corner"][0]), y_corner: int(&dims["corner"][1]) } };
    let db_id: Vec<u32> = (0..=max_id as u32).collect();
    let pass_pres: Vec<&Value> = {
        // This pass's iterations: those between this B13 and the next B7 (if any).
        let tags: Vec<&str> = group.iter().map(|b| b["tag"].as_str().unwrap_or("")).collect();
        let starts: Vec<usize> = tags.iter().enumerate().filter(|(_, t)| **t == "B13").map(|(k, _)| k).collect();
        starts.get(pass).map(|&from| {
            let to = tags.iter().enumerate().skip(from + 1).find(|(_, t)| **t == "B7").map_or(tags.len(), |(k, _)| k);
            group[from..to].iter().filter(|b| b["tag"].as_str().is_some_and(|t| t.starts_with("B14pre_"))).copied().collect()
        }).unwrap_or_default()
    };
    let cnp = pass_pres.first().map_or(0, |b| int(&b["params"]["cnp"])) as f32;
    let stt: std::collections::HashMap<usize, RsmtTree> = arr(&c5["nets"]).iter().map(|n| (int(&n["id"]) as usize, tree_of(&n["rt"]))).collect();
    let stt_f = |id: usize| stt[&id].clone();
    let inp = RunInputs {
        x_grid: xg,
        y_grid: yg,
        h_capacity: int(&c5["hcap"]),
        v_capacity: int(&c5["vcap"]),
        red_h: &red_h,
        red_v: &red_v,
        cap_h: &cap_h,
        cap_v: &cap_v,
        entry,
        caps: &caps,
        net_ids: &cn.ids,
        nets: &nets,
        attrs: &attrs,
        slack: &slack,
        stt: &stt_f,
        flutes: &flutes,
        overflow_iterations: 50,
        critical_nets_percentage: cnp,
        layer_dir: &dirs,
        resistance_aware: flag("resaware"),
        liberty: flag("liberty"),
        timer_slack: vyges_grt::congestion_loop::TimerSlack::None,
        res_aware: None,
        origin,
        db_id: &db_id,
        net_db_ids: &[],
        resume: None,
        allow_congestion: false,
    };
    let maze_stripped = bounds.and_then(|b| b["maze_stripped"].as_bool()).unwrap_or(false);
    let mut obs = ChainCheck { at: &at, c5, c7, cn: &cn, nets: &nets, red: (&red_h, &red_v), ndr, at_b: &at_b, b15, maze_stripped, pass_pres: &pass_pres, prev_scan: None, befores: 0, resistance_aware: flag("resaware"), seen };
    match fastroute_run(&inp, state, &mut obs) {
        Ok(RunEnd::Stopped) => {}
        Ok(RunEnd::Routed(routes)) => {
            // R20 — getRoutes, keyed here by net id (the database id in a real run).
            if let Some(b20) = at_b("B20") {
                let none = serde_json::Map::new();
                for (id, segs) in b20["routes"].as_object().unwrap_or(&none) {
                    let want: Vec<[i32; 6]> = arr(segs).iter().map(|v| std::array::from_fn(|k| int(&v[k]))).collect();
                    let ours: Vec<[i32; 6]> = routes.get(&id.parse::<u32>().expect("id")).map(|r| r.iter().map(|g| [g.init_x, g.init_y, g.init_layer, g.final_x, g.final_y, g.final_layer]).collect()).unwrap_or_default();
                    assert_eq!(ours, want, "{at} B20: net {id} segments");
                    obs.seen.r20_segments += want.len();
                }
                obs.seen.r20_checked += 1;
            }
        }
        // ⛔ The reference raised GRT-0228/0229 in check2DEdgesUsage and stopped there.
        Err(e) if e.contains("check2DEdgesUsage") => {
            assert!(at_b("B11").is_none() && !maze_stripped, "{at}: {e}, but the reference went on");
            obs.seen.usage_errors += 1;
        }
        Err(e) if e.contains("CalculatePartialSlack") => {
            assert!(cnp != 0.0, "{at}: partial slack refused with cnp 0");
            obs.seen.loop_partial_slack += 1;
        }
        // ⛔ Resistance-aware with a liberty library: updateSlacks keeps a net (an unconstrained
        // CLOCK net is not skipped) and reads its resistance from the database — not wired.
        Err(e) if e.contains("needs its resistance") => {
            assert!(flag("liberty") && flag("resaware"), "{at}: {e} without liberty + resistance-aware");
            obs.seen.r16_res_aware += 1;
        }
        Err(e) => panic!("{at}: {e}"),
    }
}

/// The replay's observer: each boundary of the library's run against the capture.
struct ChainCheck<'a, 's> {
    at: &'a str,
    c5: &'a Value,
    c7: &'a Value,
    cn: &'a CallNets,
    nets: &'a [RsmtNet<'a>],
    red: (&'a [u16], &'a [u16]),
    ndr: bool,
    at_b: &'a dyn Fn(&str) -> Option<&'a Value>,
    b15: Option<&'a Value>,
    maze_stripped: bool,
    pass_pres: &'a [&'a Value],
    prev_scan: Option<Overflow2DScan>,
    befores: usize,
    resistance_aware: bool,
    seen: &'s mut Seen,
}

impl RunObserver for ChainCheck<'_, '_> {
    fn stage(&mut self, s: Stage<'_>, g2d: &Graph2d, g3: Option<&Graph3d>, state: &[NetState]) -> bool {
        let at = self.at;
        let at_b = self.at_b;
        match s {
            // The guard's warnings carry no captured state; they never stop a run.
            Stage::EdgeUsage(_) | Stage::NdrDisabled(_) => true,
            Stage::R5(sum) => {
                check_call(&format!("{at} (R5)"), self.c5, self.cn, R5_FLAGS, sum, state, g2d, self.red, self.ndr, self.seen);
                true
            }
            Stage::R6 => {
                // R7 continues from OUR R6: its entry must be the reference's R6 exit, and its
                // incoming segments R5's with the bends R6 chose.
                if let Some(d) = usage_diff(&g2d.est, &self.c7["entry"]) {
                    panic!("{at}: R6 exit usage {d}");
                }
                for n in arr(&self.c7["nets"]) {
                    let id = int(&n["id"]) as usize;
                    let cost = int(&n["cost"]) as i8;
                    let rl: Vec<(Segment, bool)> = arr(&n["rl"]).iter().map(|s| (seg(s, cost), int(&s[4]) == 1)).collect();
                    let tree = state[id].tree.as_ref().expect("R5 copied the tree");
                    assert_eq!(tree_bends(tree, cost), rl, "{at}: net {id}: R6's bends (xFirst) on the tree's edges");
                    assert!(tree.edges.iter().zip(&tree.routes).all(|(e, r)| (e.len > 0) == (r.kind == RouteKind::LRoute)), "{at}: net {id}: R6 marks every positive-length edge an L route");
                    self.seen.r6_segs += rl.len();
                }
                self.seen.r6_checked += 1;
                true
            }
            Stage::R7(sum) => {
                check_call(at, self.c7, self.cn, R7_FLAGS, sum, state, g2d, self.red, self.ndr, self.seen);
                at_b("B7").is_some()
            }
            Stage::Scan { tag, scan } => {
                let b = match tag {
                    "B11" => match at_b("B11") {
                        Some(b) => b,
                        None => return false,
                    },
                    "B15" => match at_b("B15") {
                        Some(b) => b,
                        None => return false,
                    },
                    t => at_b(t).unwrap_or_else(|| panic!("{at}: {t} missing")),
                };
                match tag {
                    "B15" => {
                        check_boundary(at, b, scan, g2d, state, self.seen);
                        self.seen.r15_checked += 1;
                        self.prev_scan = Some(*scan);
                        at_b("B16").is_some()
                    }
                    "B13" => {
                        check_boundary(at, b, scan, g2d, state, self.seen);
                        self.seen.maze_passes += 1;
                        self.prev_scan = Some(*scan);
                        true
                    }
                    // Before the maze phase: stop there where the budget stripped it.
                    "B10" => {
                        check_boundary(at, b, scan, g2d, state, self.seen);
                        !self.maze_stripped
                    }
                    _ => {
                        check_boundary(at, b, scan, g2d, state, self.seen);
                        true
                    }
                }
            }
            Stage::Lv { k, round } => {
                let b = at_b(&format!("B12_{k}")).unwrap_or_else(|| panic!("B12_{k} follows B11"));
                assert_eq!(round.logistic_coef as f64, b["logistic_coef"].as_f64().expect("f"), "{at} B12_{k}: logistic_coef");
                check_boundary(at, b, &round.scan, g2d, state, self.seen);
                true
            }
            Stage::Loop(ev) => {
                match ev {
                    LoopEvent::Before { params: p, schedule: sc } => {
                        let i = p.iter;
                        let pre = at_b(&format!("B14pre_{i}")).unwrap_or_else(|| panic!("{at}: iteration {i} the reference did not run"));
                        let (q, h) = (&pre["params"], &pre["history"]);
                        let ours = [
                            ("enlarge", p.expand), ("ripup_threshold", p.ripup_threshold), ("maze_edge_threshold", p.maze_edge_threshold),
                            ("ordering", p.ordering as i32), ("via", p.via), ("L", p.l), ("costheight", p.cost.cost_height as i32),
                            ("slope", p.cost.slope), ("upType", sc.up_type), ("stopDEC", sc.stop_dec as i32), ("THRESH_M", sc.thresh_m),
                            ("cost_step", sc.cost_step), ("max_adj", sc.max_adj),
                        ];
                        for (k, v) in ours {
                            assert_eq!(v, int(&q[k]), "{at} iteration {i}: schedule {k}");
                        }
                        assert_eq!(p.cost.logistic_coef.to_bits(), q["logistic"].as_f64().expect("f").to_bits(), "{at} iteration {i}: logistic_coef");
                        assert_eq!(p.slack_th.to_bits(), int(&q["slack_th_bits"]) as u32, "{at} iteration {i}: slack_th");
                        let (ut, ah, sd) = sc.history_args;
                        assert_eq!((ut, ah, sd as i32, sc.max_adj), (int(&h["up_type"]), int(&h["ahth"]), int(&h["stop_dec"]), int(&h["max_adj"])),
                                   "{at} iteration {i}: updateCongestionHistory (upType, ahth, stopDEC, max_adj)");
                        let prev = self.prev_scan.expect("B13 came first");
                        check_boundary(at, pre, &prev, g2d, state, self.seen);
                        self.befores += 1;
                    }
                    LoopEvent::After { kind, iter, scan } => {
                        let tag = match kind { PassKind::Main => "B14", PassKind::Extra20 => "B14b", PassKind::ExtraCopyRs => "B14c" };
                        let b = at_b(&format!("{tag}_{iter}")).unwrap_or_else(|| panic!("{at}: {tag}_{iter} missing"));
                        check_boundary(at, b, scan, g2d, state, self.seen);
                        self.prev_scan = Some(*scan);
                        if kind == &PassKind::Main { self.seen.loop_iterations += 1 } else { self.seen.loop_extra_stops += 1 }
                    }
                    LoopEvent::SoftNdr { .. } => {}
                }
                true
            }
            Stage::LoopEnd(end) => {
                assert_eq!(end.iterations as usize, self.pass_pres.len(), "{at}: the loop ran {} iterations; the reference {}", end.iterations, self.pass_pres.len());
                // ⛔ Asserted, not noted: no corpus loop reaches these branches. A recapture that
                // does fails here and points at the constructed-only coverage.
                assert_eq!(end.rare, RareBranches::default(), "{at}: a loop branch the corpus never reached fired: {:?}", end.rare);
                self.b15.is_some()
            }
            Stage::B16 { past_cong, overflow } => {
                let b16 = at_b("B16").expect("B16");
                let g3 = g3.expect("3D state");
                // The 3D capacity run() starts R16 from is setup's: it must be B15's.
                let (xg, yg) = (int(&b16["xg"]) as usize, int(&b16["yg"]) as usize);
                let want = graph3d_from(self.b15.expect("B15"), xg, yg);
                assert_eq!((&g3.h_cap, &g3.v_cap), (&want.h_cap, &want.v_cap), "{at} B16: the 3D capacity is B15's");
                let scan = self.prev_scan.expect("B15 came first");
                assert_eq!((b16["logistic_coef"].as_f64().expect("past_cong") as i32, int(&b16["total_overflow"]), int(&b16["t_usage"])), (past_cong, overflow.total, overflow.total_usage),
                           "{at} B16: (past_cong, getOverflow3D overflow, 3D usage)");
                check_boundary(at, b16, &Overflow2DScan { total_overflow: overflow.total, ..scan }, g2d, state, self.seen);
                check_3d(at, b16, g3, state, self.nets, self.seen);
                // R17 — `past_cong != total_overflow_` runs disableNDRForCongestedNets. ⛔ Asserted,
                // not noted: no corpus call takes it (no B17 anywhere in the full dump).
                assert_eq!(past_cong, overflow.total, "{at}: 2D and 3D overflow differ — the NDR-disable branch (R17) runs; the corpus never did");
                assert!(at_b("B17").is_none(), "{at}: B17 captured");
                assert_eq!(at_b("B18a").is_some(), past_cong == 0, "{at}: the 3D passes run exactly when past_cong is 0");
                self.prev_scan = Some(Overflow2DScan { total_overflow: overflow.total, ..scan });
                self.seen.r16_checked += 1;
                // ⛔ Asserted, not noted: in a resistance-aware call every net has slack >= 0 (a
                // constrained net stops at R16), so the 3D passes skip them ALL.
                if self.resistance_aware && past_cong == 0 {
                    assert!(self.cn.ids.iter().all(|&id| state[id].slack >= 0.0), "{at}: a resistance-aware 3D pass with a negative-slack net");
                    self.seen.r18_ra_skipped += 2;
                }
                true
            }
            Stage::B18 { tag, expand, ripup_ub } => {
                let b = at_b(tag).unwrap_or_else(|| panic!("{at}: {tag} missing"));
                assert_eq!((b["logistic_coef"].as_f64().expect("enlarge") as i32, int(&b["t_usage"])), (expand, ripup_ub), "{at} {tag}: (enlarge_, rip-up bound)");
                check_boundary_3d(at, b, &self.prev_scan.expect("B16 came first"), g2d, g3.expect("3D"), state, self.nets, self.seen);
                self.seen.r18_passes += 1;
                true
            }
            Stage::B19(fin) => {
                let b19 = at_b("B19").unwrap_or_else(|| panic!("{at}: B19 follows B16"));
                assert_eq!((b19["logistic_coef"].as_f64().expect("numVia") as i32, int(&b19["t_usage"])), (fin.num_via, fin.overflow.total_usage), "{at} B19: (numVia, finallength)");
                check_boundary_3d(at, b19, &Overflow2DScan { total_overflow: fin.overflow.total, ..self.prev_scan.expect("B16 came first") }, g2d, g3.expect("3D"), state, self.nets, self.seen);
                self.seen.r19_checked += 1;
                self.seen.r19_defects += fin.defects.len();
                self.seen.r19_pin_stacks += fin.pin_stacks;
                // ⛔ Asserted, not noted: no corpus route leaves a pin unreached, and the checker
                // finds nothing — witnessed by `tests/checks3d.rs` and a constructed case alone.
                assert_eq!(fin.pin_stacks, 0, "{at} B19: ensurePinCoverage appended a via stack; the corpus never did");
                assert!(fin.defects.is_empty(), "{at} B19: checkRoute3D found {:?}; the corpus never did", fin.defects);
                true
            }
        }
    }
}

/// The boundary golden is a manifest and ordered parts: every part is there, in order, and together
/// they hold every run the manifest counts — including the NDR runs the deficit port replays.
#[test]
fn the_boundary_golden_has_every_part() {
    let dir = format!("{}/examples/grt_gate", env!("CARGO_MANIFEST_DIR"));
    let b = read_parts(&dir, "boundaries.json");
    let runs = b["runs"].as_array().expect("runs");
    assert!(b["parts"].as_array().expect("parts").len() >= 2, "a split golden");
    for d in ["ndr_1w_3s-plain", "ndr_2w_3s-plain"] {
        assert!(runs.iter().any(|r| r["design"] == d), "{d} is in the boundary golden");
    }
}

#[test]
fn gen_brk_rsmt_matches_the_reference() {
    let dir = format!("{}/examples/grt_gate", env!("CARGO_MANIFEST_DIR"));
    let s = replay(&read(&format!("{dir}/brk_rsmt.json")), &read_parts(&dir, "boundaries.json"));
    eprintln!("{s:?}");
    assert!(s.runs >= 40 && s.flute_nets >= 990 && s.shifted >= 70 && s.shifts > 0 && s.copied >= 900
            && s.routed_edges >= 1000 && s.usage_checked >= 60 && s.r6_checked >= 40 && s.boundaries >= 160 && s.gate_hvh > 0 && s.gate_vhv > 0 && s.maze_passes >= 18 && s.loop_iterations >= 50 && s.htree > 0,
            "{s:?}");
}

/// GRT_BRK_RSMT_FULL=/path/to/r7-all.json GRT_BOUNDARIES_FULL=/path/to/rb-all.json cargo test --release --test brk_rsmt -- --ignored
#[test]
#[ignore = "needs the uncapped dump; the committed sample is what CI runs"]
fn gen_brk_rsmt_matches_the_reference_exhaustively() {
    let path = std::env::var("GRT_BRK_RSMT_FULL").expect("set GRT_BRK_RSMT_FULL");
    let bpath = std::env::var("GRT_BOUNDARIES_FULL").expect("set GRT_BOUNDARIES_FULL");
    eprintln!("exhaustive: {:?}", replay(&read(&path), &read(&bpath)));
}

fn add(a: Seen, b: Seen) -> Seen {
    Seen {
        runs: a.runs + b.runs, calls: a.calls + b.calls, nets: a.nets + b.nets, flute_nets: a.flute_nets + b.flute_nets,
        shifted: a.shifted + b.shifted, shifts: a.shifts + b.shifts, copied: a.copied + b.copied,
        routed_edges: a.routed_edges + b.routed_edges, usage_checked: a.usage_checked + b.usage_checked,
        ndr_checked: a.ndr_checked + b.ndr_checked, r6_checked: a.r6_checked + b.r6_checked, r6_segs: a.r6_segs + b.r6_segs, boundaries: a.boundaries + b.boundaries, boundary_nets: a.boundary_nets + b.boundary_nets, incremental: a.incremental + b.incremental, gate_hvh: a.gate_hvh + b.gate_hvh, gate_vhv: a.gate_vhv + b.gate_vhv, maze_routes: a.maze_routes + b.maze_routes, maze_passes: a.maze_passes + b.maze_passes, usage_errors: a.usage_errors + b.usage_errors, loop_iterations: a.loop_iterations + b.loop_iterations, snapshot_batched: a.snapshot_batched + b.snapshot_batched, loops_removed: a.loops_removed + b.loops_removed, r15_checked: a.r15_checked + b.r15_checked, r16_checked: a.r16_checked + b.r16_checked, r16_widened: a.r16_widened + b.r16_widened, r16_res_aware: a.r16_res_aware + b.r16_res_aware, r18_passes: a.r18_passes + b.r18_passes, r18_ra_skipped: a.r18_ra_skipped + b.r18_ra_skipped, emptied_routes: a.emptied_routes + b.emptied_routes, r19_checked: a.r19_checked + b.r19_checked, r19_defects: a.r19_defects + b.r19_defects, r19_pin_stacks: a.r19_pin_stacks + b.r19_pin_stacks, r20_checked: a.r20_checked + b.r20_checked, r20_segments: a.r20_segments + b.r20_segments, thinned: a.thinned + b.thinned, loop_partial_slack: a.loop_partial_slack + b.loop_partial_slack, loop_extra_stops: a.loop_extra_stops + b.loop_extra_stops, stacked_pins: a.stacked_pins + b.stacked_pins, htree: a.htree + b.htree,
    }
}

// ─── Constructed cases: branches the corpus never reaches ───────────────────────────────────

use std::cell::RefCell;

/// The 3D capacity (B15's `c3`) and usage (`u3`) as the router holds them: H rows over `x < xg-1`,
/// V rows over `y < yg-1`, both indexed `y * xg + x`.
fn graph3d_from(b: &Value, xg: usize, yg: usize) -> Graph3d {
    // ⚠️ A single-row grid has no vertical edges, so its V rows are absent, not empty.
    let nl = arr(&b["c3"]["H"]).len();
    let layers = |key: &str, d: &str| -> Vec<Vec<u16>> {
        if b[key][d].is_null() {
            return vec![vec![0u16; xg * yg]; nl];
        }
        arr(&b[key][d]).iter().map(|l| {
            let mut v = vec![0u16; xg * yg];
            for (y, row) in arr(l).iter().enumerate() {
                for (x, val) in unrle(row).into_iter().enumerate() {
                    v[y * xg + x] = val[0] as u16;
                }
            }
            v
        }).collect()
    };
    let h_cap = layers("c3", "H");
    Graph3d { x_grid: xg, num_layers: h_cap.len(), v_cap: layers("c3", "V"), h_usage: layers("u3", "H"), v_usage: layers("u3", "V"), h_cap }
}

/// Per net: pin layers (B15's `pin_layers`) and B15's `BA` — the NDR rule, the clock flag,
/// `isResAware` on entry, `getLayerEdgeCost` over every layer — and the timer's slack, which
/// `updateSlacks` writes when it runs: an INPUT, read from B16 after it ran.
fn layer_attrs(b15: &Value, b16: &Value, n: usize) -> Vec<NetLayerAttrs> {
    let mut out = vec![NetLayerAttrs { pin_layers: Vec::new(), has_ndr: false, is_clock: false, is_res_aware: false, layer_edge_cost: Vec::new(), ndr_width: Vec::new(), sta_slack: 0.0 }; n];
    // A call with no routed nets writes no pin layers at all.
    let none = serde_json::Map::new();
    for (id, pl) in b15["pin_layers"].as_object().unwrap_or(&none) {
        let id: usize = id.parse().expect("id");
        let a = arr(&b15["attrs"][id.to_string()]);
        let sta_slack = f32::from_bits(int(&b16["netstate"][id.to_string()]["slack_bits"]) as u32);
        out[id] = NetLayerAttrs {
            pin_layers: arr(pl).iter().map(|v| int(v) as i16).collect(),
            has_ndr: int(&a[0]) == 1,
            is_clock: int(&a[1]) == 1,
            is_res_aware: int(&a[2]) == 1,
            layer_edge_cost: arr(&a[6]).iter().map(|v| int(v) as i8).collect(),
            ndr_width: Vec::new(),
            sta_slack,
        };
    }
    out
}

/// The 3D half of a boundary from B16 on: per-layer usage, each node's layer extremes, each net's
/// (possibly widened) layer range, and each maze route's layers.
fn check_3d(at: &str, b: &Value, g3: &Graph3d, state: &[NetState], nets: &[RsmtNet<'_>], seen: &mut Seen) {
    let at = format!("{at} {}", b["tag"].as_str().expect("tag"));
    let (xg, yg) = (int(&b["xg"]) as usize, int(&b["yg"]) as usize);
    let want = graph3d_from(&serde_json::json!({ "c3": b["u3"], "u3": b["u3"] }), xg, yg);
    for l in 0..g3.num_layers {
        assert_eq!(g3.h_usage[l], want.h_usage[l], "{at}: 3D usage H layer {l}");
        assert_eq!(g3.v_usage[l], want.v_usage[l], "{at}: 3D usage V layer {l}");
    }
    for (id, nodes) in b["layers"].as_object().unwrap_or(&serde_json::Map::new()) {
        let id: usize = id.parse().expect("id");
        let t = state[id].tree.as_ref().expect("tree");
        let ours: Vec<[i32; 6]> = t.walk.iter().map(|w| [i32::from(w.top_layer), i32::from(w.bot_layer), w.h_id, w.l_id, w.edges.len() as i32, i32::from(w.assigned)]).collect();
        let want: Vec<[i32; 6]> = arr(nodes).iter().map(|v| std::array::from_fn(|k| int(&v[k]))).collect();
        assert_eq!(ours, want, "{at}: net {id} nodes (topL, botL, hID, lID, conCNT, assigned)");
        let a = arr(&b["attrs"][id.to_string()]);
        let range = state[id].layer_range.unwrap_or((nets[id].min_layer, nets[id].max_layer));
        assert_eq!((range.0 as i32, range.1 as i32), (int(&a[3]), int(&a[4])), "{at}: net {id} layer range");
        // ⛔ Asserted, not noted: no corpus net widens its layer range (every such run either has
        // room in range or 2D overflow). The widening rules are witnessed by `tests/layertable.rs`;
        // its persistence across edges by a constructed case alone.
        assert!(state[id].layer_range.is_none(), "{at}: net {id} widened its layer range; the corpus never did");
        seen.r16_widened += usize::from(state[id].layer_range.is_some());
        for (eid, r) in t.routes.iter().enumerate().filter(|(_, r)| r.kind == RouteKind::MazeRoute) {
            let pts: Vec<i16> = arr(&b["grids"][format!("{id},{eid}")]["points"]).iter().map(|p| int(&p[2]) as i16).collect();
            // ⚠️ A zero-length edge is never assigned: its points keep `GPoint3D`'s default layer, 0.
            let ours = if r.layers.is_empty() { vec![0; r.routelen as usize + 1] } else { r.layers[..=r.routelen as usize].to_vec() };
            assert_eq!(ours, pts, "{at}: net {id} edge {eid} layers");
        }
    }
}

fn no_red(_: usize, _: usize) -> u16 {
    0
}

fn grid_caps(xg: usize, yg: usize, cap: i32) -> Caps3D {
    Caps3D { x_grid: xg, layers: vec![CapLayer { h: vec![cap; xg * yg], v: vec![cap; xg * yg] }] }
}

fn net<'a>(x: &'a [i32], y: &'a [i32]) -> RsmtNet<'a> {
    RsmtNet { pins_x: x, pins_y: y, alpha: 0.0, edge_cost: 1, min_layer: 0, max_layer: 0, layer_edge_cost: &[1] }
}

/// ⛔ `fluteCongest` stretches each gap between consecutive SORTED pins by the usage across the
/// net's span, and maps flute's answer back through `mapxy`. The usage sum is `int += double`
/// (0.6 added twice is 0, not 1.2), usage includes the reduction, a stretched gap is at least 1,
/// and y's factor carries coeffV.
#[test]
fn flute_congest_stretches_each_gap_by_its_usage() {
    let (xg, yg) = (8, 5);
    let mut g2d = Graph2d::new(xg, yg, 1);
    for y in 0..=3 {
        g2d.est.update_h(0, 2, y, 500.0); // gap 0: 8 edges × 500 = 4000 → factor 4000/(2·4·1000) = 0.5
        g2d.est.update_h(4, 6, y, 0.6); // gap 2: every add truncates to 0 (rounding would not) → unchanged
    }
    let red_h = |x: usize, y: usize| (x == 2 && y == 0) as u16; // gap 1: reduction 1 → 1/8000 of 200 is 0 → floored to 1
    g2d.est.update_v(0, 0, 1, 1.0); // y gap 0: one edge of 1…
    let red_v = |x: usize, y: usize| if y == 0 && x < 7 && x > 0 { 1u16 } else { 0 }; // …plus red 1 on six more = 7
    let caps = grid_caps(xg, yg, 0);
    let grid = BrkGrid { g: &mut g2d, red_h: &red_h, red_v: &red_v, caps: &caps, h_capacity: 1000, v_capacity: 10, via_cost: 0.0 };
    let sorted = SortedPins { xs: vec![0, 2, 4, 6], ys: vec![0, 1, 2, 3], s: vec![0, 1, 2, 3] };
    let seen = RefCell::new((Vec::new(), Vec::new()));
    let fake = |xs: &[i32], ys: &[i32], _: &[usize], _: i32| {
        *seen.borrow_mut() = (xs.to_vec(), ys.to_vec());
        RsmtTree { deg: 4, length: 0, branch: vec![Branch { x: 101, y: 20, n: 0 }, Branch { x: 150, y: 220, n: 0 }] }
    };
    // The raw pins are deliberately NOT the sorted ones: fluteCongest reads the stored order.
    let t = flute_congest(&[6, 4, 2, 0], &[3, 2, 1, 0], &sorted, 2, 2.0, &grid, &fake);
    // y gap 0: 7 × coeffV 2 / (1 · 7 · 10) = 0.2 → 20.
    assert_eq!(*seen.borrow(), (vec![0, 100, 101, 301], vec![0, 20, 120, 220]));
    assert_eq!((t.branch[0].x, t.branch[0].y), (4, 1), "mapped back through the stretched coordinates");
    assert_eq!((t.branch[1].x, t.branch[1].y), (-1, 3), "a coordinate flute invented maps to -1");
}

/// `mapxy` is a binary search: a hit returns the original coordinate, a miss `-1`.
#[test]
fn mapxy_maps_back_or_gives_minus_one() {
    let (xs, nxs) = ([1, 2, 3, 4, 5], [0, 10, 20, 30, 40]);
    for (i, &n) in nxs.iter().enumerate() {
        assert_eq!(mapxy(n, &xs, &nxs, 5), xs[i]);
    }
    assert_eq!(mapxy(15, &xs, &nxs, 5), -1);
}

/// ⛔ At or OVER the net's summed capacity counts (`>=`), and the walk follows the bend the segment
/// took: x-first checks row y1 then column x2.
#[test]
fn net_congestion_is_at_or_over_capacity() {
    let mut g2d = Graph2d::new(4, 4, 1);
    g2d.est.update_h(0, 1, 0, 3.0);
    let caps = grid_caps(4, 4, 3);
    let grid = BrkGrid { g: &mut g2d, red_h: &no_red, red_v: &no_red, caps: &caps, h_capacity: 3, v_capacity: 3, via_cost: 0.0 };
    let (x, y) = ([0, 2], [0, 2]);
    let tree = one_edge_tree(&x, &y, true);
    assert!(net_congestion(&net(&x, &y), &tree, &grid), "usage 3 on capacity 3 is congested");
}

#[test]
fn net_congestion_walks_the_bend_taken() {
    let mut g2d = Graph2d::new(4, 4, 1);
    g2d.est.update_v(0, 0, 1, 5.0); // column x1 — on the y-first path only
    let caps = grid_caps(4, 4, 3);
    let grid = BrkGrid { g: &mut g2d, red_h: &no_red, red_v: &no_red, caps: &caps, h_capacity: 3, v_capacity: 3, via_cost: 0.0 };
    let (x, y) = ([0, 2], [0, 2]);
    assert!(!net_congestion(&net(&x, &y), &one_edge_tree(&x, &y, true), &grid));
    assert!(net_congestion(&net(&x, &y), &one_edge_tree(&x, &y, false), &grid));
}

/// The copied two-pin tree (0,0)–(2,2), its one edge routed as an L with the given bend.
fn one_edge_tree(x: &[i32], y: &[i32], x_first: bool) -> StTree {
    let rsmt = RsmtTree { deg: 2, length: 4, branch: vec![Branch { x: x[0], y: y[0], n: 1 }, Branch { x: x[1], y: y[1], n: 1 }] };
    let mut t = copy_st_tree(&rsmt, &net(x, y)).expect("copy");
    t.routes[0] = TreeRoute { kind: RouteKind::LRoute, x_first, ..TreeRoute::default() };
    t
}

// Upstream rules (`copyStTree`, `initialRouteLAll`, `gen_brk_RSMT`; OpenROAD #12172 in the
// b6cfa691 pin, which replaced the segment list by the tree): the tree's edges keep the old list's
// order (branch order) and orientation (n1 is the branch's own node when it lies left of its
// parent, else the parent — so a vertical edge runs parent to node); R6 marks every
// positive-length edge an L route, routes only the diagonal ones (a straight edge keeps xFirst
// false); and R7's rip-up (`newRipup` per edge) takes back exactly what R6 charged.
#[test]
fn the_tree_edges_are_the_old_segment_list_and_r7_rips_up_what_r6_charged() {
    let (x, y) = ([0, 3, 3, 1], [0, 0, 2, 4]);
    // The Steiner-tree engine's tree (alpha > 0: taken as given, no flute, no edge shifting).
    // Root 4 at (3, 0): pin 0 west of it, pin 1 on it (degenerate), pin 2 above it (vertical),
    // pin 3 up and left of pin 2 (diagonal, from 3 to 2).
    let nets = [RsmtNet { alpha: 0.5, ..net(&x, &y) }];
    let given = RsmtTree {
        deg: 4,
        length: 9,
        branch: vec![
            Branch { x: 0, y: 0, n: 4 },
            Branch { x: 3, y: 0, n: 4 },
            Branch { x: 3, y: 2, n: 4 },
            Branch { x: 1, y: 4, n: 2 },
            Branch { x: 3, y: 0, n: 4 },
        ],
    };
    let stt = |_: usize| given.clone();
    let fake = |_: &[i32], _: &[i32], _: &[usize], _: i32| -> RsmtTree { unreachable!("alpha > 0") };
    let mut g2d = Graph2d::new(6, 6, 1);
    let caps = grid_caps(6, 6, 4);
    let mut state = vec![NetState::default()];
    let r5 = BrkFlags { congestion_driven: false, re_route: false, no_adj: true };
    let mut grid = BrkGrid { g: &mut g2d, red_h: &no_red, red_v: &no_red, caps: &caps, h_capacity: 4, v_capacity: 4, via_cost: 0.0 };
    let sum = gen_brk_rsmt(r5, &[0], &nets, &mut state, &mut grid, &stt, &fake).expect("R5");
    let tree = state[0].tree.as_ref().expect("R5 copies its tree");
    let segs = tree_segments(tree, 1);
    // The old list, from the same branches: x-ordered, a vertical one swapped (parent first).
    let old = segments_from_tree(&sum.nets[0].tree.branch, 1);
    assert_eq!(segs, old.segments, "the tree's edges are the old segment list");
    assert!(segs.iter().all(|g| g.x1 <= g.x2) && segs.iter().any(|g| g.x1 == g.x2), "x-ordered, with a vertical edge to witness the swap");
    assert!(tree.edges.iter().any(|e| e.len == 0), "a degenerate edge, left out of the list");
    assert_eq!((sum.wirelength, sum.total_num_seg), (old.wirelength, segs.len()));
    let empty = grid.g.est.clone();
    initial_route_l_all(&[0], &nets, &mut state, &mut grid);
    let tree = state[0].tree.as_ref().expect("tree");
    // A degenerate edge stays unrouted; a straight one is an L that keeps xFirst false; a
    // diagonal one on this near-empty grid ties to x first.
    for (k, e) in tree.edges.iter().enumerate() {
        let g = edge_segment(tree, k, 1);
        let want = if e.len == 0 { (RouteKind::NoRoute, false) } else { (RouteKind::LRoute, g.x1 != g.x2 && g.y1 != g.y2) };
        assert_eq!((tree.routes[k].kind, tree.routes[k].x_first), want, "edge {k}");
    }
    assert!(segs.iter().any(|g| g.x1 != g.x2 && g.y1 != g.y2), "a diagonal edge to route");
    assert_ne!(grid.g.est, empty, "R6 charged the edges");
    let r7 = BrkFlags { congestion_driven: true, re_route: true, no_adj: true };
    // R7 rips the old tree up before it builds the new one: with the new tree's own charge taken
    // back off again, the grid is empty.
    gen_brk_rsmt(r7, &[0], &nets, &mut state, &mut grid, &stt, &fake).expect("R7");
    let nn = nets[0].ndr_net(0);
    let tree = state[0].tree.clone().expect("tree");
    for k in 0..tree.edges.len() {
        if tree.edges[k].len > 0 {
            let e = edge_segment(&tree, k, 1);
            vyges_grt::ripup_route::new_ripup(&mut grid.g.for_net(&nn), (e.x1, e.y1), (e.x2, e.y2), &tree.routes[k].shape(), 1);
        }
    }
    assert_eq!(grid.g.est, empty, "R7's rip-up took back exactly R6's charge");
}

/// A net whose old route is congested is rebuilt by `fluteCongest`, from the pins R5 sorted.
#[test]
fn a_congested_net_takes_the_congestion_flute() {
    let mut g2d = Graph2d::new(8, 8, 1);
    let caps = grid_caps(8, 8, 1);
    let (x, y) = ([0, 3, 5, 7], [0, 4, 2, 6]);
    let nets = [net(&x, &y)];
    let mut state = vec![NetState::default()];
    // Pins 0, 1 on Steiner node 4; pins 2, 3 and node 4 on the root, node 5.
    let fake = |xs: &[i32], ys: &[i32], _: &[usize], _: i32| RsmtTree {
        deg: 4,
        length: 0,
        branch: [4, 4, 5, 5].iter().enumerate().map(|(i, &n)| Branch { x: xs[i], y: ys[i], n })
            .chain([Branch { x: xs[1], y: ys[1], n: 5 }, Branch { x: xs[2], y: ys[2], n: 5 }]).collect(),
    };
    let r5 = BrkFlags { congestion_driven: false, re_route: false, no_adj: false };
    let r7 = BrkFlags { congestion_driven: true, re_route: true, no_adj: false };
    let no_stt = |_: usize| -> RsmtTree { unreachable!("alpha 0") };
    {
        let mut grid = BrkGrid { g: &mut g2d, red_h: &no_red, red_v: &no_red, caps: &caps, h_capacity: 1, v_capacity: 1, via_cost: 0.0 };
        gen_brk_rsmt(r5, &[0], &nets, &mut state, &mut grid, &no_stt, &fake).expect("R5");
    }
    // Another net's usage fills the first segment's path — y-first, the bend an unrouted segment
    // carries — so it is congested once this net is ripped up.
    let first = edge_segment(state[0].tree.as_ref().expect("R5 copied the tree"), 0, 1);
    g2d.est.update_v(first.x1, first.y1.min(first.y2), first.y1.max(first.y2), 5.0);
    g2d.est.update_h(first.x1, first.x2, first.y2, 5.0);
    let mut grid = BrkGrid { g: &mut g2d, red_h: &no_red, red_v: &no_red, caps: &caps, h_capacity: 1, v_capacity: 1, via_cost: 0.0 };
    let sum = gen_brk_rsmt(r7, &[0], &nets, &mut state, &mut grid, &no_stt, &fake).expect("R7");
    assert_eq!((sum.nets[0].kind, sum.nets[0].congested), (TreeKind::Congest, Some(true)));
}

/// ⛔ From degree 1000 both sorts are `stable_sort`: ties keep their input order. The selection
/// sorts below that do not — so a tie-heavy net tells them apart.
#[test]
fn degree_1000_switches_both_sorts_to_stable() {
    let d = 1000;
    let x: Vec<i32> = (0..d).map(|i| (i % 7) as i32).collect();
    let y: Vec<i32> = (0..d).map(|i| ((i * 13) % 5) as i32).collect();
    let got = RefCell::new(Vec::new());
    let fake = |_: &[i32], _: &[i32], s: &[usize], _: i32| {
        *got.borrow_mut() = s.to_vec();
        RsmtTree { deg: d, length: 0, branch: Vec::new() }
    };
    let (_, sorted) = flute_normal(&x, &y, 2, 1.36, &fake);
    let mut by_x: Vec<usize> = (0..d).collect();
    by_x.sort_by_key(|&p| x[p]);
    let mut rank = vec![0; d];
    for (i, &p) in by_x.iter().enumerate() {
        rank[p] = i;
    }
    let mut by_y = by_x.clone();
    by_y.sort_by_key(|&p| y[p]);
    let want: Vec<usize> = by_y.iter().map(|&p| rank[p]).collect();
    assert_eq!(*got.borrow(), want);
    assert_eq!(sorted.expect("degree > 3 keeps its sort").s, want);
}

/// GRT-188: a node with a fourth neighbour.
#[test]
fn copy_st_tree_refuses_a_fourth_neighbour() {
    let (x, y) = ([0, 2, 0, 2], [0, 0, 2, 2]);
    let t = RsmtTree { deg: 4, length: 0, branch: (0..4).map(|i| Branch { x: x[i], y: y[i], n: 4 }).chain([Branch { x: 1, y: 1, n: 4 }]).collect() };
    assert_eq!(copy_st_tree(&t, &net(&x, &y)), Err(CopyTreeError::InvalidNeighbors));
}

/// GRT-189: two roots leave one edge short.
#[test]
fn copy_st_tree_refuses_a_second_root() {
    let (x, y) = ([0, 2], [0, 0]);
    let t = RsmtTree { deg: 2, length: 0, branch: vec![Branch { x: 0, y: 0, n: 0 }, Branch { x: 2, y: 0, n: 1 }] };
    assert_eq!(copy_st_tree(&t, &net(&x, &y)), Err(CopyTreeError::EdgeCount { edges: 0, nodes: 2 }));
}

fn tree(deg: usize, b: &[(i32, i32, usize)]) -> RsmtTree {
    RsmtTree { deg, length: 0, branch: b.iter().map(|&(x, y, n)| Branch { x, y, n }).collect() }
}

fn at(t: &RsmtTree) -> Vec<(i32, i32, usize)> {
    t.branch.iter().map(|b| (b.x, b.y, b.n)).collect()
}

/// ⛔ `edgeShift`'s two ties. Two horizontal Steiner edges on row 2, which costs 5 per edge; rows
/// 3 and 4 are free. Each edge's best rows are 3 and 4 (cost 0, a TIE → the LOWER row, 3), and
/// both edges gain 40 (a TIE → the FIRST pair, S5–S6). Worked by hand from the reference's rules.
#[test]
fn edge_shift_ties_keep_the_lowest_row_and_the_first_pair() {
    let mut est = EstimateGrid::new(12, 6);
    est.update_h(2, 10, 2, 5.0);
    let mut t = tree(5, &[(2, 0, 5), (2, 4, 5), (6, 4, 6), (10, 0, 7), (10, 4, 7), (2, 2, 6), (6, 2, 7), (10, 2, 7)]);
    assert_eq!(edge_shift(&mut t, 5, &est), 1);
    assert_eq!((t.branch[5].y, t.branch[6].y, t.branch[7].y), (3, 3, 2), "S5–S6 moved to row 3; S7 stayed");
}

/// ⛔ The costs are `int += double`, truncated at every add: 0.6 on each of four edges sums to 0,
/// so the loaded row costs nothing and nothing moves. Rounding would sum to 4 and shift.
#[test]
fn edge_shift_costs_truncate_at_every_add() {
    let mut est = EstimateGrid::new(8, 6);
    est.update_h(2, 6, 2, 0.6);
    let mut t = tree(4, &[(2, 0, 4), (2, 4, 4), (6, 0, 5), (6, 4, 5), (2, 2, 5), (6, 2, 5)]);
    assert_eq!(edge_shift(&mut t, 4, &est), 0);
}

/// ⛔ The shift range reads each end's neighbour table THREE wide whatever its count. S4 has two
/// neighbours, so its third slot is the zero-initialised 0 — pin 0, on row 4 — which widens the
/// range to 1..=4 and lets the edge reach the free row 4. (S5's fourth neighbour spills into the
/// next row of the flat table, as in the reference's `multi_array`.)
#[test]
fn edge_shift_reads_an_unfilled_neighbour_slot_as_node_0() {
    let mut est = EstimateGrid::new(8, 6);
    for y in 1..=3 {
        est.update_h(2, 6, y, 10.0);
    }
    let mut t = tree(4, &[(6, 4, 5), (2, 1, 4), (6, 0, 5), (6, 3, 5), (2, 2, 5), (6, 2, 5)]);
    assert_eq!(edge_shift(&mut t, 4, &est), 1);
    assert_eq!((t.branch[4].y, t.branch[5].y), (4, 4));
}

/// ⛔ `edgeShiftNew`'s rounds. Two coincident Steiner pairs, A (S7 on S8) and B (S9 on S10), each
/// with a horizontal child on both ends. Round 1 swaps A's children; round 2 finds A first again —
/// the pair just tried — so takes the SECOND pair and swaps B; round 3 finds A first, no longer the
/// last tried, and swaps it back. Net: B swapped, A as it was. Worked by hand.
#[test]
fn edge_shift_new_takes_the_second_pair_and_runs_three_rounds() {
    let est = EstimateGrid::new(20, 20);
    let mut t = tree(7, &[
        (1, 4, 7), (4, 1, 7), (7, 4, 8), (1, 16, 9), (4, 19, 9), (7, 16, 10), (10, 12, 11),
        (4, 4, 8), (4, 4, 11), (4, 16, 10), (4, 16, 11), (10, 10, 11),
    ]);
    assert_eq!(edge_shift_new(&mut t, 7, &est), 0);
    let parents: Vec<usize> = at(&t).iter().map(|b| b.2).collect();
    assert_eq!(parents, vec![7, 7, 8, 10, 9, 9, 11, 8, 11, 10, 11, 11]);
}

/// A tree for the driver-level cases: `(x, y, parent)` per branch, pins first.
fn st_tree(deg: usize, b: &[(i32, i32, usize)], pins: &[(i32, i32)]) -> NetState {
    let (px, py): (Vec<i32>, Vec<i32>) = pins.iter().copied().unzip();
    let t = copy_st_tree(&tree(deg, b), &RsmtNet { layer_edge_cost: &[1], ..net(&px, &py) }).expect("valid tree");
    NetState { tree: Some(t), ..NetState::default() }
}

/// ⛔ `spiralRouteAll` routes a net's edges in the order the walk reaches them from the pins, not by
/// edge index. Here the walk reaches S6–S7 (edge 6) before S5–S6 (edge 5), and edge 6's route loads
/// column 5, which edge 5's x-first L needs: in the walk's order edge 5 turns y-first; by index it
/// would tie and go x-first. Worked by hand from the reference's rules.
#[test]
fn spiral_route_all_walks_outward_from_the_pins() {
    let pins = [(12, 0), (0, 2), (2, 0), (5, 7), (10, 2)];
    let mut state = vec![st_tree(5, &[(12, 0, 7), (0, 2, 5), (2, 0, 5), (5, 7, 6), (10, 2, 7), (0, 0, 6), (5, 5, 7), (10, 0, 7)], &pins)];
    let (px, py): (Vec<i32>, Vec<i32>) = pins.iter().copied().unzip();
    let nets = [RsmtNet { layer_edge_cost: &[1], ..net(&px, &py) }];
    let mut g2d = Graph2d::new(14, 10, 1);
    // ⚠️ Capacity 10 puts the f32 bound at exactly 9.0: AT the bound is free, above it is not.
    g2d.est.update_v(5, 0, 5, 9.0); // at the bound: free until one more route lands on it
    g2d.est.update_h(5, 10, 5, 10.0); // over the bound: edge 6 avoids its x-first L
    let caps = grid_caps(14, 10, 10);
    let mut grid = BrkGrid { g: &mut g2d, red_h: &no_red, red_v: &no_red, caps: &caps, h_capacity: 10, v_capacity: 10, via_cost: 0.0 };
    spiral_route_all(&[0], &nets, &mut state, &mut grid, 1, &|_, _| 0);
    let r = &state[0].tree.as_ref().expect("tree").routes;
    assert_eq!((r[6].x_first, r[5].x_first), (false, false), "edge 6 y-first, then edge 5 y-first around the loaded column");
}

/// ⛔ The Z route reads and marks the ALIAS nodes. S3 sits on pin 0, so it is aliased to node 0: the
/// Z of edge S3–p1 must count on node 0 and leave node 3's counters alone.
#[test]
fn the_z_route_marks_the_alias_nodes() {
    let pins = [(0, 0), (20, 15), (0, 5)];
    let mut state = vec![st_tree(3, &[(0, 0, 3), (20, 15, 3), (0, 5, 3), (0, 0, 3)], &pins)];
    let (px, py): (Vec<i32>, Vec<i32>) = pins.iter().copied().unzip();
    let nets = [RsmtNet { layer_edge_cost: &[1], ..net(&px, &py) }];
    let mut g2d = Graph2d::new(22, 17, 1);
    let caps = grid_caps(22, 17, 0); // no capacity anywhere: the gate rips up every long L
    let mut grid = BrkGrid { g: &mut g2d, red_h: &no_red, red_v: &no_red, caps: &caps, h_capacity: 10, v_capacity: 10, via_cost: 0.0 };
    spiral_route_all(&[0], &nets, &mut state, &mut grid, 1, &|_, _| 0);
    let before: Vec<(i32, i32)> = state[0].tree.as_ref().expect("tree").walk.iter().map(|w| (w.h_id, w.l_id)).collect();
    newroute_z_all(10, &[0], &nets, &mut state, &mut grid);
    let t = state[0].tree.as_ref().expect("tree");
    assert_eq!(t.walk[3].stack_alias, 0, "S3 is aliased to pin 0");
    assert_eq!(t.routes[1].kind, RouteKind::ZRoute, "edge S3-p1 was Z-routed");
    let bump = |i: usize| (t.walk[i].h_id - before[i].0) + (t.walk[i].l_id - before[i].1);
    assert_eq!((bump(0), bump(3)), (1, 0), "the Z counts on the alias, not on S3");
}

/// ⛔ The monotonic cost table's HEIGHT (`costheight_`) weighs congestion against length. Edge
/// (0,0)–(4,0) on row 0 (usage 8 after its rip-up) against a detour through row 1 (usage 4), columns
/// free, logistic coefficient 0.2: at height 4 the straight route stays; at height 8 the congestion
/// term outweighs two extra edges and it detours. The expected routes come from an independent model
/// of the reference's search, not from this engine. The corpus never raises the height (it takes
/// `maxOverflow > 700`).
#[test]
fn the_monotonic_cost_height_trades_congestion_for_length() {
    let route_with = |height: i32| -> Vec<(i32, i32)> {
        let pins = [(0, 0), (4, 0)];
        let mut state = vec![st_tree(2, &[(0, 0, 1), (4, 0, 1)], &pins)];
        {
            let r = &mut state[0].tree.as_mut().expect("tree").routes[0];
            (r.kind, r.grids, r.routelen) = (RouteKind::MazeRoute, (0..=4).map(|x| (x, 0)).collect(), 4);
        }
        let (px, py): (Vec<i32>, Vec<i32>) = pins.iter().copied().unzip();
        let nets = [RsmtNet { layer_edge_cost: &[1], ..net(&px, &py) }];
        let mut g2d = Graph2d::new(7, 3, 1);
        for x in 0..6 {
            // Row 0 carries the net's own route (+1) on x < 4; rows 1 and 2 are fixed load.
            g2d.est.update_usage_h(x, 0, if x < 4 { 9.0 } else { 8.0 });
            g2d.est.update_usage_h(x, 1, 4.0);
            g2d.est.update_usage_h(x, 2, 30.0);
        }
        let caps = grid_caps(7, 3, 10);
        let mut grid = BrkGrid { g: &mut g2d, red_h: &no_red, red_v: &no_red, caps: &caps, h_capacity: 10, v_capacity: 10, via_cost: 0.0 };
        route_monotonic_all(1, 2, 0.2, height, &[0], &nets, &mut state, &mut grid).expect("invariant: capacity 10 builds a table");
        state[0].tree.as_ref().expect("tree").routes[0].grids.clone()
    };
    assert_eq!(route_with(4), (0..=4).map(|x| (x, 0)).collect::<Vec<_>>(), "height 4: straight along row 0");
    assert_eq!(route_with(8), vec![(0, 0), (0, 1), (1, 1), (2, 1), (3, 1), (4, 1), (4, 0)], "height 8: through row 1");
}

/// ⛔ The reference's monotonic table is `10 × h_capacity_` long and its lookup is
/// `h_cost_table_[min(usage, size() - 1)]`: with no horizontal capacity (a vertical-only routing
/// layer, congestion3 under -allow_congestion) the table is empty, `size() - 1` wraps, and the
/// reference reads out of bounds and crashes. We refuse with an error instead of panicking.
#[test]
fn monotonic_routing_refuses_an_empty_cost_table() {
    let pins = [(0, 0), (4, 0)];
    let mut state = vec![st_tree(2, &[(0, 0, 1), (4, 0, 1)], &pins)];
    {
        let r = &mut state[0].tree.as_mut().expect("tree").routes[0];
        (r.kind, r.grids, r.routelen) = (RouteKind::MazeRoute, (0..=4).map(|x| (x, 0)).collect(), 4);
    }
    let (px, py): (Vec<i32>, Vec<i32>) = pins.iter().copied().unzip();
    let nets = [RsmtNet { layer_edge_cost: &[1], ..net(&px, &py) }];
    let mut g2d = Graph2d::new(7, 3, 1);
    for x in 0..4 {
        g2d.est.update_usage_h(x, 0, 2.0); // over a capacity of 0: the edge is ripped up and searched
    }
    let caps = grid_caps(7, 3, 10);
    let mut grid = BrkGrid { g: &mut g2d, red_h: &no_red, red_v: &no_red, caps: &caps, h_capacity: 0, v_capacity: 10, via_cost: 0.0 };
    let e = route_monotonic_all(1, 2, 0.2, 4, &[0], &nets, &mut state, &mut grid).expect_err("an empty table is refused");
    assert!(e.starts_with("monotonic routing with an empty cost table"), "{e}");
}

/// ⛔ The LV rounds' schedule: `newTH` 10, 5, then floored at 1; `enlarge_` 10, 15, 20; and the
/// logistic coefficient from the PREVIOUS scan's max overflow (`2 / (1 + ln 0)` is -0 on an empty grid).
#[test]
fn the_lv_rounds_follow_the_reference_schedule() {
    let mut g2d = Graph2d::new(4, 4, 1);
    let caps = grid_caps(4, 4, 10);
    let mut grid = BrkGrid { g: &mut g2d, red_h: &no_red, red_v: &no_red, caps: &caps, h_capacity: 10, v_capacity: 10, via_cost: 0.0 };
    let guard = vyges_grt::EdgeUsageGuard::new(10, 10, vyges_grt::CongestionPolicy::Stop);
    let (height, rounds) = lv_rounds(701, &[], &[], &mut [], &mut grid, &guard, &mut |_, _, _, _| {}).expect("invariant: an empty grid is under every limit");
    assert_eq!(height, 8, "maxOverflow > 700 raises the cost height");
    let schedule: Vec<(i32, i32)> = rounds.iter().map(|r| (r.threshold, r.enlarge)).collect();
    assert_eq!(schedule, vec![(10, 10), (5, 15), (1, 20)]);
    assert_eq!(rounds[0].logistic_coef, (2.0 / (1.0 + 701f64.ln())) as f32, "round 0 reads the pattern phase's max overflow");
    assert_eq!(rounds[1].logistic_coef.to_bits(), (-0.0f32).to_bits(), "round 1 reads round 0's scan: nothing routed, ln 0");
}

/// ⛔ The seeding WRITES each point's edge into an array, so a point two edges share keeps the LAST
/// write. No corpus search ends on such a point.
#[test]
fn corr_edge_keeps_the_last_write() {
    let writes = [((3, 4), 7), ((5, 5), 2), ((3, 4), 9)];
    assert_eq!(corr_edge_at(&writes, (3, 4)), Some(9));
    assert_eq!(corr_edge_at(&writes, (5, 5)), Some(2));
    assert_eq!(corr_edge_at(&writes, (0, 0)), None);
}

/// ⛔ `StNetOrder` stamps an uncongested net still carrying the sentinel slack, past the first 30% of
/// the congestion order, with `f32::MAX` — and WRITES it back onto the net, so it persists into later
/// rounds. Only a run with the partial-slack pass has sentinel slacks, and no such run is replayable.
#[test]
fn st_net_order_stamps_and_keeps_the_deprioritised_slack() {
    let pins = [(0, 0), (4, 0)];
    let (px, py): (Vec<i32>, Vec<i32>) = pins.iter().copied().unzip();
    let nets: Vec<RsmtNet<'_>> = (0..4).map(|_| RsmtNet { layer_edge_cost: &[1], ..net(&px, &py) }).collect();
    let mut state: Vec<NetState> = (0..4).map(|_| st_tree(2, &[(0, 0, 1), (4, 0, 1)], &pins)).collect();
    let mut g2d = Graph2d::new(6, 2, 1);
    let caps = grid_caps(6, 2, 10);
    let grid = BrkGrid { g: &mut g2d, red_h: &no_red, red_v: &no_red, caps: &caps, h_capacity: 10, v_capacity: 10, via_cost: 0.0 };
    // Four uncongested nets, all at the sentinel: 30% of 4 is 1, so positions 1..3 are stamped.
    let order = st_net_order(&[0, 1, 2, 3], &nets, &mut state, &grid);
    assert_eq!(order, vec![0, 1, 2, 3], "stable: the stamped nets keep their order, after the unstamped one");
    let slacks: Vec<f32> = state.iter().map(|s| s.slack).collect();
    assert_eq!(slacks, vec![vyges_grt::ripup::SLACK_SENTINEL, f32::MAX, f32::MAX, f32::MAX]);
}

/// ⛔ The loop's `enlarge_` steps by 5 (`ESTEP3`) while the overflow is under 500, clamped at half the
/// grid width. A wide grid with one permanently overflowing edge keeps the loop running unclamped
/// for a few rounds: 20, 25, 30, 35. (Every corpus run that replays the loop is clamped at 17.)
#[test]
fn the_congestion_loop_steps_enlarge_until_the_clamp() {
    let pins = [(0, 0), (4, 0)];
    let mut state = vec![st_tree(2, &[(0, 0, 1), (4, 0, 1)], &pins)];
    {
        let r = &mut state[0].tree.as_mut().expect("tree").routes[0];
        (r.kind, r.grids, r.routelen) = (RouteKind::MazeRoute, (0..=4).map(|x| (x, 0)).collect(), 4);
    }
    let (px, py): (Vec<i32>, Vec<i32>) = pins.iter().copied().unzip();
    let nets = [RsmtNet { layer_edge_cost: &[1], ..net(&px, &py) }];
    let mut g2d = Graph2d::new(80, 3, 1);
    for x in 0..4 {
        g2d.est.update_usage_h(x, 0, 1.0); // the net's own route
        g2d.used_h.insert((x, 0));
    }
    // Capacity 0 on row 0 everywhere, 10 elsewhere: the route overflows wherever it runs on row 0.
    for y in 0..3usize {
        for x in 0..80usize {
            g2d.cap_h[y * 80 + x] = if y == 0 { 0 } else { 10 };
            g2d.cap_v[y * 80 + x] = 10;
        }
    }
    let caps = grid_caps(80, 3, 10);
    let mut grid = BrkGrid { g: &mut g2d, red_h: &no_red, red_v: &no_red, caps: &caps, h_capacity: 10, v_capacity: 10, via_cost: 0.0 };
    let scan = grid.g.get_overflow_2d_maze();
    assert!(scan.total_overflow > 0 && scan.total_overflow < 500);
    let start = LoopStart { pattern_max_overflow: 0, logistic_coef: 0.0, scan, overflow_iterations: 4, critical_nets_percentage: 0.0, has_ndr: vec![false] };
    let mut expands = Vec::new();
    let mut nets = nets;
    let guard = vyges_grt::EdgeUsageGuard::new(10, 10, vyges_grt::CongestionPolicy::Stop);
    let _ = congestion_loop(&start, &[0], &mut nets, &mut state, &mut grid, vyges_grt::congestion_loop::TimerSlack::None, &guard, &no_flute, &mut |ev, _, _| {
        if let LoopEvent::Before { params, .. } = ev {
            expands.push(params.expand);
        }
    });
    assert_eq!(expands, vec![20, 25, 30, 35], "ESTEP3 per round, under the clamp of 40");
}

/// ⛔ Upstream 3ab8fb9dc7 / b39453a7ac: `getOverflow2Dmaze` runs `check2DEdgesUsage` first, so under
/// `-allow_congestion` an edge over its limit is warned about at EVERY loop scan, not once. One far
/// edge carries 1001 against a limit of 100 × 10 and no route ever reaches it: each pass's scan
/// reports it exactly once, before that pass's `After`. (The congestion4 probe cannot show this —
/// the 1000-message limit is spent before the loop.)
#[test]
fn the_congestion_loop_checks_edge_usage_at_every_scan() {
    let pins = [(0, 0), (4, 0)];
    let mut state = vec![st_tree(2, &[(0, 0, 1), (4, 0, 1)], &pins)];
    {
        let r = &mut state[0].tree.as_mut().expect("tree").routes[0];
        (r.kind, r.grids, r.routelen) = (RouteKind::MazeRoute, (0..=4).map(|x| (x, 0)).collect(), 4);
    }
    let (px, py): (Vec<i32>, Vec<i32>) = pins.iter().copied().unzip();
    let mut nets = [RsmtNet { layer_edge_cost: &[1], ..net(&px, &py) }];
    let mut g2d = Graph2d::new(80, 3, 1);
    for x in 0..4 {
        g2d.est.update_usage_h(x, 0, 1.0);
        g2d.used_h.insert((x, 0));
    }
    g2d.est.update_usage_h(70, 2, 1001.0); // far outside every search box
    for y in 0..3usize {
        for x in 0..80usize {
            g2d.cap_h[y * 80 + x] = if y == 0 { 0 } else { 10 };
            g2d.cap_v[y * 80 + x] = 10;
        }
    }
    let caps = grid_caps(80, 3, 10);
    let mut grid = BrkGrid { g: &mut g2d, red_h: &no_red, red_v: &no_red, caps: &caps, h_capacity: 10, v_capacity: 10, via_cost: 0.0 };
    let scan = grid.g.get_overflow_2d_maze();
    let start = LoopStart { pattern_max_overflow: 0, logistic_coef: 0.0, scan, overflow_iterations: 4, critical_nets_percentage: 0.0, has_ndr: vec![false] };
    let guard = vyges_grt::EdgeUsageGuard::new(10, 10, vyges_grt::CongestionPolicy::Allow);
    let mut per_after = Vec::new();
    congestion_loop(&start, &[0], &mut nets, &mut state, &mut grid, vyges_grt::congestion_loop::TimerSlack::None, &guard, &no_flute, &mut |ev, _, _| {
        if let LoopEvent::After { .. } = ev {
            per_after.push(guard.take().iter().map(|v| (v.x, v.y, v.horizontal)).collect::<Vec<_>>());
        }
    })
    .expect("allowed congestion never stops the loop");
    assert!(!per_after.is_empty(), "the loop scanned");
    assert!(per_after.iter().all(|w| w == &[(70, 2, true)]), "each scan reports the edge once: {per_after:?}");

    // Without -allow_congestion the first scan stops the loop with the error.
    let stop = vyges_grt::EdgeUsageGuard::new(10, 10, vyges_grt::CongestionPolicy::Stop);
    let e = congestion_loop(&start, &[0], &mut nets, &mut state, &mut grid, vyges_grt::congestion_loop::TimerSlack::None, &stop, &no_flute, &mut |_, _, _| {})
        .expect_err("over the limit stops");
    assert!(e.starts_with("GRT-0228: Horizontal edge usage exceeds the maximum allowed. (70, 2) usage=1001"), "{e}");
}

/// ⛔ `copyBR` restores the trees `copyRS` saved AND moves the committed usage with them: the current
/// routes are given back, the saved ones charged. No corpus loop reaches it (`i > 80`).
#[test]
fn copy_br_restores_the_saved_routes_and_their_usage() {
    let pins = [(0, 0), (4, 0)];
    let mut state = vec![st_tree(2, &[(0, 0, 1), (4, 0, 1)], &pins)];
    let row = |y: i32| -> Vec<(i32, i32)> { let mut v = vec![(0, 0)]; if y > 0 { v.push((0, y)); } v.extend((1..=4).map(|x| (x, y))); if y > 0 { v.push((4, 0)); } v };
    {
        let r = &mut state[0].tree.as_mut().expect("tree").routes[0];
        (r.kind, r.grids, r.routelen) = (RouteKind::MazeRoute, row(0), 4);
    }
    let (px, py): (Vec<i32>, Vec<i32>) = pins.iter().copied().unzip();
    let nets = [RsmtNet { layer_edge_cost: &[1], ..net(&px, &py) }];
    let mut g2d = Graph2d::new(6, 3, 1);
    for x in 0..4 {
        g2d.est.update_usage_h(x, 0, 1.0);
    }
    let caps = grid_caps(6, 3, 10);
    let mut grid = BrkGrid { g: &mut g2d, red_h: &no_red, red_v: &no_red, caps: &caps, h_capacity: 10, v_capacity: 10, via_cost: 0.0 };
    let saved = copy_rs(&[0], &state);
    // Move the net onto row 1 by hand, usage and all.
    for x in 0..4 {
        grid.g.est.update_usage_h(x, 0, -1.0);
        grid.g.est.update_usage_h(x, 1, 1.0);
    }
    grid.g.est.update_usage_v(0, 0, 1.0);
    grid.g.est.update_usage_v(4, 0, 1.0);
    {
        let r = &mut state[0].tree.as_mut().expect("tree").routes[0];
        (r.grids, r.routelen) = (row(1), 6);
    }
    copy_br(&[0], &nets, &mut state, &mut grid, Some(&saved));
    assert_eq!(state[0].tree.as_ref().expect("tree").routes[0].grids, row(0), "the saved route is back");
    let usage: Vec<(u16, u16)> = (0..4).map(|x| (g2d.est.usage_h(x, 0), g2d.est.usage_h(x, 1))).collect();
    assert_eq!(usage, vec![(1, 0); 4], "row 0 charged again, row 1 given back");
    assert_eq!((g2d.est.usage_v(0, 0), g2d.est.usage_v(4, 0)), (0, 0), "the detour's columns given back");
}

/// ⛔ Upstream #12039 (`restoreInitialRoutes`): the first soft-NDR demotion puts back the routes
/// saved before the first iteration — the current route given back, the saved one charged at the
/// net's CURRENT edge cost — clears the net's critical flag and resets the congestion history
/// (`InitLastUsage(1)`: last usage and congestion counts). No corpus loop is captured at the pin.
#[test]
fn restore_initial_routes_puts_back_the_saved_routes_and_clears_the_history() {
    use vyges_grt::congestion_loop::{has_non_soft_ndr_nets, restore_initial_routes, save_initial_routes};
    let pins = [(0, 0), (4, 0)];
    let mut state = vec![st_tree(2, &[(0, 0, 1), (4, 0, 1)], &pins)];
    let row = |y: i32| -> Vec<(i32, i32)> { let mut v = vec![(0, 0)]; if y > 0 { v.push((0, y)); } v.extend((1..=4).map(|x| (x, y))); if y > 0 { v.push((4, 0)); } v };
    {
        let r = &mut state[0].tree.as_mut().expect("tree").routes[0];
        (r.kind, r.grids, r.routelen) = (RouteKind::MazeRoute, row(0), 4);
    }
    let (px, py): (Vec<i32>, Vec<i32>) = pins.iter().copied().unzip();
    let nets = [RsmtNet { layer_edge_cost: &[1], ..net(&px, &py) }];
    let mut g2d = Graph2d::new(6, 3, 1);
    for x in 0..4 {
        g2d.est.update_usage_h(x, 0, 1.0);
    }
    let saved = save_initial_routes(&[0], &state);
    for x in 0..4 {
        g2d.est.update_usage_h(x, 0, -1.0);
        g2d.est.update_usage_h(x, 1, 1.0);
    }
    g2d.est.update_usage_v(0, 0, 1.0);
    g2d.est.update_usage_v(4, 0, 1.0);
    {
        let r = &mut state[0].tree.as_mut().expect("tree").routes[0];
        (r.grids, r.routelen) = (row(1), 6);
    }
    state[0].critical = true;
    {
        let (last, cnt) = g2d.est.history_mut(true, 1, 0);
        (*last, *cnt) = (2, 3);
    }
    restore_initial_routes(&[0], &nets, &mut state, &mut g2d, saved);
    assert_eq!(state[0].tree.as_ref().expect("tree").routes[0].grids, row(0), "the saved route is back");
    let usage: Vec<(u16, u16)> = (0..4).map(|x| (g2d.est.usage_h(x, 0), g2d.est.usage_h(x, 1))).collect();
    assert_eq!(usage, vec![(1, 0); 4], "row 0 charged again, row 1 given back");
    assert_eq!((g2d.est.usage_v(0, 0), g2d.est.usage_v(4, 0)), (0, 0), "the detour's columns given back");
    assert!(!state[0].critical, "the critical flag is cleared");
    assert_eq!((g2d.est.last_usage_h(1, 0), g2d.est.cong_cnt_h(1, 0)), (0, 0), "InitLastUsage(1)");

    // `hasNonSoftNdrNets`: an NDR net not yet demoted — the save is made only then.
    assert!(!has_non_soft_ndr_nets(&[0], &[false], &state));
    assert!(has_non_soft_ndr_nets(&[0], &[true], &state));
    state[0].soft_ndr = true;
    assert!(!has_non_soft_ndr_nets(&[0], &[true], &state));
}

/// ⛔ Upstream #12039 (run()): when an NDR net can be demoted the routes are saved before the first
/// iteration, and the FIRST demotion restarts from them with every loop parameter put back —
/// `THRESH_M` among them, so the restarted first pass steps it from its initial 20 again (to 10),
/// where without the restart it stays 0. A net that never leaves an all-zero-capacity grid keeps
/// overflowing, so the loop stalls and demotes it after iteration 15; the second stall finds no NDR
/// net left and nothing restarts.
#[test]
fn the_first_soft_ndr_demotion_restarts_the_loop_from_the_initial_routing() {
    let pins = [(0, 0), (4, 0)];
    let mut state = vec![st_tree(2, &[(0, 0, 1), (4, 0, 1)], &pins)];
    {
        let r = &mut state[0].tree.as_mut().expect("tree").routes[0];
        (r.kind, r.grids, r.routelen) = (RouteKind::MazeRoute, (0..=4).map(|x| (x, 0)).collect(), 4);
    }
    let (px, py): (Vec<i32>, Vec<i32>) = pins.iter().copied().unzip();
    let mut nets = [RsmtNet { edge_cost: 2, layer_edge_cost: &[2], ..net(&px, &py) }];
    let mut g2d = Graph2d::new(80, 3, 1);
    {
        use vyges_grt::estimate::Usage2d as _;
        let nn = nets[0].ndr_net(0);
        let mut g = g2d.for_net(&nn);
        for x in 0..4 {
            g.update_usage_h(x, 0, 2.0);
        }
    }
    for x in 0..4 {
        g2d.used_h.insert((x, 0));
    }
    g2d.cap_h.iter_mut().for_each(|c| *c = 0);
    g2d.cap_v.iter_mut().for_each(|c| *c = 0);
    let caps = grid_caps(80, 3, 0);
    let mut grid = BrkGrid { g: &mut g2d, red_h: &no_red, red_v: &no_red, caps: &caps, h_capacity: 10, v_capacity: 10, via_cost: 0.0 };
    let scan = grid.g.get_overflow_2d_maze();
    assert!(scan.total_overflow > 0);
    let start = LoopStart { pattern_max_overflow: 0, logistic_coef: 0.0, scan, overflow_iterations: 20, critical_nets_percentage: 0.0, has_ndr: vec![true] };
    let guard = vyges_grt::EdgeUsageGuard::new(10, 10, vyges_grt::CongestionPolicy::Allow);
    let mut before = Vec::new();
    let end = congestion_loop(&start, &[0], &mut nets, &mut state, &mut grid, vyges_grt::congestion_loop::TimerSlack::None, &guard, &no_flute, &mut |ev, _, _| {
        if let LoopEvent::Before { params, schedule } = ev {
            before.push((params.iter, schedule.thresh_m, schedule.up_type));
        }
    })
    .expect("the loop runs");
    assert_eq!(end.soft_ndr, vec![0], "the net is demoted once");
    assert_eq!(end.rare.soft_ndr_restart, 1, "the first demotion restarts");
    let restart = before.iter().skip(1).position(|b| b.0 == 1).expect("the loop restarts at i = 1") + 1;
    assert_eq!(before[0], (1, 10, 1), "the first pass: THRESH_M 20 stepped to 10");
    assert_eq!(before[restart], (1, 10, 1), "the restarted first pass steps THRESH_M from 20 again, upType 1");
}

/// R15, constructed — no corpus run leaves a loop (asserted in the replay), so this is the driver's
/// only witness. `removeLoops` walks every positive-length edge of every net, cuts the stretch
/// between two visits of one point, gives back what that stretch was charged through the net's
/// `updateUsageH/V`, and shortens `routelen` by the points cut.
///
/// ⛔ For an NDR net (edge cost > 1) the give-back goes through `getCostNDRAware`, which charges an
/// edge ONCE per net and gives it back WHOLE: an edge the loop crosses and the kept path also
/// crosses is left uncharged. Transcribed, not levelled — pinned by the second half.
#[test]
#[allow(clippy::needless_range_loop)]
fn remove_loops_all_cuts_the_detour_and_gives_back_its_usage() {
    use vyges_grt::estimate::Usage2d as _;
    let pins = [(0, 0), (4, 0)];
    // Out along row 0, up and back over row 1, down onto (1,0) again, then on to (4,0).
    let looped = vec![(0, 0), (1, 0), (1, 1), (2, 1), (2, 0), (1, 0), (2, 0), (3, 0), (4, 0)];
    let (px, py): (Vec<i32>, Vec<i32>) = pins.iter().copied().unzip();
    let run = |edge_cost: i8| {
        // Two nets on the same looped route; net 1 only so the count is summed over nets.
        let mut state = vec![st_tree(2, &[(0, 0, 1), (4, 0, 1)], &pins), st_tree(2, &[(0, 0, 1), (4, 0, 1)], &pins)];
        for st in &mut state {
            let r = &mut st.tree.as_mut().expect("tree").routes[0];
            (r.kind, r.grids, r.routelen) = (RouteKind::MazeRoute, looped.clone(), 8);
        }
        let lec = [edge_cost];
        let nets = [RsmtNet { edge_cost, layer_edge_cost: &lec, ..net(&px, &py) }, RsmtNet { edge_cost, layer_edge_cost: &lec, ..net(&px, &py) }];
        let mut g2d = Graph2d::new(6, 3, 1);
        // Charged as the route stands, through each net's own ledger as a route is.
        for id in 0..2 {
            let nn = nets[id].ndr_net(id);
            let mut u = g2d.for_net(&nn);
            for w in looped.windows(2) {
                let ((x1, y1), (x2, y2)) = (w[0], w[1]);
                if y1 == y2 { u.update_usage_h(x1.min(x2), y1, f64::from(edge_cost)) } else { u.update_usage_v(x1, y1.min(y2), f64::from(edge_cost)) }
            }
        }
        let removed = remove_loops_all(&[0, 1], &nets, &mut state, &mut g2d);
        let r = &state[0].tree.as_ref().expect("tree").routes[0];
        let row0: Vec<u16> = (0..4).map(|x| g2d.est.usage_h(x, 0)).collect();
        let detour = (g2d.est.usage_h(1, 1), g2d.est.usage_v(1, 0), g2d.est.usage_v(2, 0));
        (removed, r.routelen, r.grids[..=4].to_vec(), row0, detour)
    };
    let straight = vec![(0, 0), (1, 0), (2, 0), (3, 0), (4, 0)];
    let (removed, routelen, grids, row0, detour) = run(1);
    assert_eq!((removed, routelen), (2, 4), "one loop per net, four points cut");
    assert_eq!(grids, straight, "the straight path is left");
    assert_eq!(row0, vec![2; 4], "row 0 keeps one step each per net; (1,0) was crossed twice and loses one");
    assert_eq!(detour, (0, 0, 0), "the detour given back");
    // NDR: no capacity here, so every charge leaves a deficit — the usage still takes the edge cost.
    let (removed, routelen, grids, row0, detour) = run(2);
    assert_eq!((removed, routelen, grids), (2, 4, straight), "the same cut");
    // Since OpenROAD #11963 the shared usage gets the true edge cost (no 100× overflow charge).
    assert_eq!(row0, vec![4, 0, 4, 4], "(1,0) charged once per net, given back whole though the path still crosses it");
    assert_eq!(detour, (0, 0, 0), "the detour given back");
}

/// One net of a constructed layer-assignment case: its pins, flute branches, layer range and
/// `getLayerEdgeCost` over every layer.
struct LaNet {
    pins: Vec<(i32, i32)>,
    branches: Vec<(i32, i32, usize)>,
    range: (usize, usize),
    lec: Vec<i8>,
    ndr: bool,
    clock: bool,
}

impl LaNet {
    fn two_pin(a: (i32, i32), b: (i32, i32), nl: usize) -> LaNet {
        LaNet { pins: vec![a, b], branches: vec![(a.0, a.1, 1), (b.0, b.1, 1)], range: (0, nl - 1), lec: vec![1; nl], ndr: false, clock: false }
    }
}

/// Run R16 on constructed nets: each edge routed straight from its `n1` to its `n2`, every pin on
/// layer 0, the 3D capacity from `cap(horizontal, layer, x, y)` and no usage.
#[allow(clippy::too_many_arguments)]
fn la_case(dirs: &[LayerDir], xg: usize, yg: usize, spec: &[LaNet], cap: impl Fn(bool, usize, usize, usize) -> u16, ids: &[usize], resistance_aware: bool, has_2d_overflow: bool) -> (Vec<NetState>, Graph3d) {
    let nl = dirs.len();
    let mut state: Vec<NetState> = spec.iter().map(|n| st_tree(n.pins.len(), &n.branches, &n.pins)).collect();
    for ns in &mut state {
        let t = ns.tree.as_mut().expect("tree");
        for e in 0..t.edges.len() {
            let (a, b) = (t.nodes[t.edges[e].n1], t.nodes[t.edges[e].n2]);
            let (a, b) = ((i32::from(a.x), i32::from(a.y)), (i32::from(b.x), i32::from(b.y)));
            assert!(a.0 == b.0 || a.1 == b.1, "constructed edges are straight");
            let n = (b.0 - a.0).abs() + (b.1 - a.1).abs();
            let r = &mut t.routes[e];
            r.kind = RouteKind::MazeRoute;
            r.routelen = n;
            r.grids = (0..=n).map(|k| (a.0 + (b.0 - a.0).signum() * k, a.1 + (b.1 - a.1).signum() * k)).collect();
        }
    }
    let pins: Vec<(Vec<i32>, Vec<i32>)> = spec.iter().map(|n| n.pins.iter().copied().unzip()).collect();
    let nets: Vec<RsmtNet<'_>> = spec.iter().zip(&pins).map(|(n, p)| RsmtNet {
        edge_cost: *n.lec.iter().max().expect("lec"),
        min_layer: n.range.0,
        max_layer: n.range.1,
        layer_edge_cost: &n.lec[n.range.0..=n.range.1],
        ..net(&p.0, &p.1)
    }).collect();
    let attrs: Vec<NetLayerAttrs> = spec.iter().map(|n| NetLayerAttrs { pin_layers: vec![0; n.pins.len()], has_ndr: n.ndr, is_clock: n.clock, is_res_aware: false, layer_edge_cost: n.lec.clone(), ndr_width: Vec::new(), sta_slack: 0.0 }).collect();
    let layers = |h: bool| -> Vec<Vec<u16>> { (0..nl).map(|l| (0..xg * yg).map(|i| cap(h, l, i % xg, i / xg)).collect()).collect() };
    let mut g3 = Graph3d { x_grid: xg, num_layers: nl, h_cap: layers(true), v_cap: layers(false), h_usage: vec![vec![0; xg * yg]; nl], v_usage: vec![vec![0; xg * yg]; nl] };
    let p = LayerParams { layer_dir: dirs, resistance_aware, liberty: false, has_2d_overflow, ra: None, incremental: false };
    layer_assignment(ids, &nets, &attrs, &mut state, &mut g3, &p).expect("layer assignment");
    (state, g3)
}

/// The layers of net `id`'s edge running between the nodes at `a` and `b`, after R16.
fn la_layers(state: &[NetState], id: usize, a: (i16, i16), b: (i16, i16)) -> Vec<i16> {
    let t = state[id].tree.as_ref().expect("tree");
    let e = (0..t.edges.len()).find(|&e| {
        let (p, q) = (t.nodes[t.edges[e].n1], t.nodes[t.edges[e].n2]);
        ((p.x, p.y) == a && (q.x, q.y) == b) || ((p.x, p.y) == b && (q.x, q.y) == a)
    }).expect("edge");
    t.routes[e].layers.clone()
}

const HVH: [LayerDir; 3] = [LayerDir::Horizontal, LayerDir::Vertical, LayerDir::Horizontal];

/// ⛔ `netpinOrderInc` decides who is assigned first, and the first net takes the scarce layer. Two
/// identical nets on row 0, room for ONE on layer 0: the winner stays on its pins' layer, the
/// loser climbs to layer 2. Keys in order: NDR first, then (resistance-aware only) clocks first,
/// then … the net id — NOT the order the nets are listed in.
#[test]
fn layer_assignment_gives_the_scarce_layer_to_the_first_net_in_order() {
    let cap = |h: bool, l: usize, _x: usize, _y: usize| if h && l == 0 { 1 } else { 5 };
    let winner = |ndr1: bool, clock1: bool, ra: bool| {
        let mut b = LaNet::two_pin((0, 0), (3, 0), 3);
        (b.ndr, b.clock) = (ndr1, clock1);
        let spec = [LaNet::two_pin((0, 0), (3, 0), 3), b];
        let (st, _) = la_case(&HVH, 4, 3, &spec, cap, &[1, 0], ra, false);
        let on0 = |id: usize| la_layers(&st, id, (0, 0), (3, 0)).iter().all(|&l| l == 0);
        assert_ne!(on0(0), on0(1), "exactly one net stays on layer 0");
        if on0(0) { 0 } else { 1 }
    };
    assert_eq!(winner(false, false, false), 0, "a tie falls to the lower net id, whatever the listing order");
    assert_eq!(winner(true, false, false), 1, "an NDR net goes first");
    assert_eq!(winner(false, true, true), 1, "a clock net goes first when resistance-aware");
    assert_eq!(winner(false, true, false), 0, "the clock key does not exist otherwise");
}

/// ⛔ `assignEdge` charges each step `getLayerEdgeCost(layer)`, not 1: a cost-2 net fills a
/// capacity-2 layer on its own, and the next net must climb.
#[test]
fn layer_assignment_charges_each_step_its_layer_edge_cost() {
    let cap = |h: bool, l: usize, _x: usize, _y: usize| if h && l == 0 { 2 } else { 5 };
    let mut wide = LaNet::two_pin((0, 0), (3, 0), 3);
    wide.lec = vec![2; 3];
    let spec = [wide, LaNet::two_pin((0, 0), (3, 0), 3)];
    let (st, g3) = la_case(&HVH, 4, 3, &spec, cap, &[0, 1], false, false);
    assert!(la_layers(&st, 0, (0, 0), (3, 0)).iter().all(|&l| l == 0), "the wide net takes layer 0");
    assert!(la_layers(&st, 1, (0, 0), (3, 0)).contains(&2), "and leaves the narrow one no room there");
    assert_eq!((0..3).map(|x| (g3.h_usage[0][x], g3.h_usage[2][x])).collect::<Vec<_>>(), vec![(2, 1); 3], "usage charged at each net's cost");
}

/// ⛔ A vertical step reads the edge at the LOWER of its two rows, whichever way the route runs.
/// Downward from row 2: layer 1 has room on rows 0–1 only, layer 3 on every row; read correctly
/// the net stays on layer 1, the nearer.
#[test]
fn layer_assignment_reads_a_downward_step_at_its_lower_row() {
    let dirs = [LayerDir::Horizontal, LayerDir::Vertical, LayerDir::Horizontal, LayerDir::Vertical];
    let cap = |h: bool, l: usize, _x: usize, y: usize| if h { 5 } else if l == 3 || (l == 1 && y < 2) { 1 } else { 0 };
    // The edge runs from the tree's root: root the tree at the top pin.
    let net = LaNet { branches: vec![(0, 2, 0), (0, 0, 0)], ..LaNet::two_pin((0, 2), (0, 0), 4) };
    let (st, _) = la_case(&dirs, 3, 4, &[net], cap, &[0], false, false);
    let t = st[0].tree.as_ref().expect("tree");
    assert_eq!(t.routes[0].grids.first(), Some(&(0, 2)), "the route runs downward");
    assert_eq!(la_layers(&st, 0, (0, 2), (0, 0)), vec![1, 1, 1]);
}

/// ⛔ The walk continues THROUGH Steiner nodes: an edge between two of them is reached only once
/// one of its ends has been expanded. An H-shaped net whose bar (row 1) has no room on layer 0.
#[test]
fn layer_assignment_reaches_an_edge_between_two_steiner_nodes() {
    let pins = vec![(1, 0), (1, 2), (3, 0), (3, 2)];
    let spec = [LaNet { pins, branches: vec![(1, 0, 4), (1, 2, 4), (3, 0, 5), (3, 2, 5), (1, 1, 5), (3, 1, 5)], range: (0, 2), lec: vec![1; 3], ndr: false, clock: false }];
    let cap = |h: bool, l: usize, _x: usize, y: usize| if h && l == 0 && y == 1 { 0 } else { 5 };
    let (st, g3) = la_case(&HVH, 5, 3, &spec, cap, &[0], false, false);
    assert!(la_layers(&st, 0, (1, 1), (3, 1)).contains(&2), "the bar is assigned, on layer 2");
    assert_eq!((g3.h_usage[2][5 + 1], g3.h_usage[2][5 + 2]), (1, 1), "and charged there");
}

/// ⛔ `assignEdge` WIDENS a net's layer range (`setMinLayer`) when no layer in it has room — unless
/// the design has 2D overflow — and the widening STAYS for the net's later edges. A net confined
/// to layers 1–2 whose first edge finds layer 2 full: it reaches down to layer 0, and its second
/// edge, which layer 2 could carry, then stays on layer 0 beside its pins as well.
#[test]
fn layer_assignment_keeps_a_widened_range_for_later_edges() {
    let spec = |_: ()| [LaNet { pins: vec![(0, 0), (4, 0), (2, 2)], branches: vec![(0, 0, 3), (4, 0, 3), (2, 2, 3), (2, 0, 3)], range: (1, 2), lec: vec![1; 3], ndr: false, clock: false }];
    let cap = |h: bool, l: usize, x: usize, _y: usize| if h && l == 2 && x < 2 { 0 } else { 5 };
    let (st, _) = la_case(&HVH, 5, 3, &spec(()), cap, &[0], false, false);
    assert_eq!(st[0].layer_range, Some((0, 2)), "widened down to layer 0");
    assert_eq!(la_layers(&st, 0, (0, 0), (2, 0)), vec![0, 0, 0], "the full edge on layer 0");
    assert_eq!(la_layers(&st, 0, (4, 0), (2, 0)), vec![0, 0, 0], "the next edge still may use it");
    // With 2D overflow the range is never widened, and layer 0 stays barred.
    let (st, _) = la_case(&HVH, 5, 3, &spec(()), cap, &[0], false, true);
    assert_eq!(st[0].layer_range, None, "no widening under 2D overflow");
    assert!(la_layers(&st, 0, (4, 0), (2, 0)).contains(&2), "so the next edge climbs to layer 2");
}

/// ⛔ `ensurePinCoverage` appends each missing via stack as a DEFAULT `TreeEdge` — both ends node 0,
/// length 0, a maze route — after the net's existing edges. No corpus route leaves a pin unreached
/// (asserted at B19), so this is the append's only witness. A two-pin net whose second pin sits on
/// layer 2 while its only edge arrives on layer 0: the stack 0 → 2 is appended at that pin.
#[test]
fn ensure_pin_coverage_appends_a_default_edge_per_unreached_pin() {
    let (st, _) = la_case(&HVH, 4, 3, &[LaNet::two_pin((0, 0), (3, 0), 3)], |_, _, _, _| 5, &[0], false, false);
    let mut st = st;
    let t = st[0].tree3d.as_mut().expect("3D tree");
    let far = (0..t.num_terminals).find(|&i| (t.nodes[i].x, t.nodes[i].y) == (3, 0)).expect("pin at (3, 0)");
    t.nodes[far].conn.bot_layer = 2;
    let before = t.edges.len();
    assert_eq!(ensure_pin_coverage_all(&[0], &mut st, 3), 1, "one stack");
    let t = st[0].tree3d.as_ref().expect("3D tree");
    assert_eq!(t.edges.len(), before + 1, "appended after the existing edges");
    let e = t.edges.last().expect("edge");
    assert_eq!((e.n1, e.n2, e.n1a, e.n2a, e.len, e.route_type, e.routelen), (0, 0, 0, 0, 0, RouteType::MazeRoute, 2));
    assert_eq!(e.grids.iter().map(|q| (q.x, q.y, q.layer)).collect::<Vec<_>>(), vec![(3, 0, 0), (3, 0, 1), (3, 0, 2)]);
}

/// ⛔ Upstream #11963 `StNetOrder`: an NDR net's congestion key adds `100 ×` its own NDR deficit per
/// route edge, and the key, summed in `int`, is stored clamped at `int16_t`'s maximum — two nets
/// past it tie, and the stable sort keeps them in net order.
#[test]
fn st_net_order_counts_the_ndr_deficit_and_clamps_the_key() {
    use vyges_grt::estimate::Usage2d as _;
    // Net k < 4 runs along row k from x 0 to 4; net 4 up column 5 from y 0 to 1.
    let mut pins: Vec<[(i32, i32); 2]> = (0..4).map(|k| [(0, k), (4, k)]).collect();
    pins.push([(5, 0), (5, 1)]);
    let xy: Vec<(Vec<i32>, Vec<i32>)> = pins.iter().map(|p| p.iter().copied().unzip()).collect();
    let mut state: Vec<NetState> = (0..5)
        .map(|k| {
            let p = pins[k];
            let mut st = st_tree(2, &[(p[0].0, p[0].1, 1), (p[1].0, p[1].1, 1)], &p);
            let r = &mut st.tree.as_mut().expect("tree").routes[0];
            let grids: Vec<(i32, i32)> = if k < 4 { (0..=4).map(|x| (x, k as i32)).collect() } else { vec![(5, 0), (5, 1)] };
            (r.kind, r.routelen) = (RouteKind::MazeRoute, grids.len() as i32 - 1);
            r.grids = grids;
            st
        })
        .collect();
    let (one, three, wide) = ([1i8], [3i8], [127i8]);
    let nets: Vec<RsmtNet<'_>> = vec![
        RsmtNet { layer_edge_cost: &one, ..net(&xy[0].0, &xy[0].1) },
        RsmtNet { edge_cost: 3, layer_edge_cost: &three, ..net(&xy[1].0, &xy[1].1) },
        RsmtNet { edge_cost: 127, layer_edge_cost: &wide, ..net(&xy[2].0, &xy[2].1) },
        RsmtNet { layer_edge_cost: &one, ..net(&xy[3].0, &xy[3].1) },
        RsmtNet { edge_cost: 3, layer_edge_cost: &three, ..net(&xy[4].0, &xy[4].1) },
    ];
    let mut g2d = Graph2d::new(6, 4, 1);
    for x in 0..6 {
        for y in 0..4 {
            g2d.ndr.update_cap_3d(x, y, 0, true, 2.0);
            g2d.ndr.update_cap_3d(x, y, 0, false, 2.0);
        }
    }
    // Net 0: one edge 1 over capacity 10. Net 1: 3 tracks on a 2-track layer, one edge — deficit
    // 1, key 100. Net 2: 127 tracks on four edges — 4 × (117 over + 100 × 125) past 32767.
    // Net 3: 20000 over on four edges — 80000, also past it. Net 4: net 1's deficit, vertical.
    g2d.est.update_usage_h(0, 0, 11.0);
    g2d.for_net(&nets[1].ndr_net(1)).update_usage_h(0, 1, 1.0);
    g2d.for_net(&nets[4].ndr_net(4)).update_usage_v(5, 0, 1.0);
    for x in 0..4 {
        g2d.for_net(&nets[2].ndr_net(2)).update_usage_h(x, 2, 1.0);
        g2d.est.update_usage_h(x, 3, 20_010.0);
    }
    assert_eq!(g2d.ndr.ndr_deficit(&nets[1].ndr_net(1), 0, 1, true), 1);
    let caps = grid_caps(6, 4, 10);
    let grid = BrkGrid { g: &mut g2d, red_h: &no_red, red_v: &no_red, caps: &caps, h_capacity: 10, v_capacity: 10, via_cost: 0.0 };
    assert_eq!(st_net_order(&[0, 1, 2, 3, 4], &nets, &mut state, &grid), vec![2, 3, 1, 4, 0]);
}

/// ⛔ Upstream #11963, through the loop's own view of the graph: an NDR net on edges well under
/// capacity is still demoted when it misses NDR tracks on them (its record's deficit); with room
/// for it on a layer, it is not.
#[test]
fn the_loop_demotes_an_ndr_net_that_misses_tracks_below_capacity() {
    use vyges_grt::estimate::Usage2d as _;
    let pins = [(0, 0), (4, 0)];
    let (px, py): (Vec<i32>, Vec<i32>) = pins.iter().copied().unzip();
    let demoted = |ndr_tracks: f64| {
        let mut state = vec![st_tree(2, &[(0, 0, 1), (4, 0, 1)], &pins)];
        {
            let r = &mut state[0].tree.as_mut().expect("tree").routes[0];
            (r.kind, r.grids, r.routelen) = (RouteKind::MazeRoute, (0..=4).map(|x| (x, 0)).collect(), 4);
        }
        let mut nets = [RsmtNet { edge_cost: 2, layer_edge_cost: &[2], ..net(&px, &py) }];
        let mut g2d = Graph2d::new(6, 2, 1);
        g2d.cap_h.iter_mut().for_each(|c| *c = 10);
        g2d.cap_v.iter_mut().for_each(|c| *c = 10);
        for x in 0..6 {
            g2d.ndr.update_cap_3d(x, 0, 0, true, ndr_tracks);
        }
        let nn = nets[0].ndr_net(0);
        for x in 0..4 {
            g2d.for_net(&nn).update_usage_h(x, 0, 2.0);
        }
        let caps = grid_caps(6, 2, 10);
        let mut grid = BrkGrid { g: &mut g2d, red_h: &no_red, red_v: &no_red, caps: &caps, h_capacity: 10, v_capacity: 10, via_cost: 0.0 };
        assert_eq!(grid.g.get_overflow_2d_maze().max_overflow, 0, "no edge over capacity");
        vyges_grt::congestion_loop::soft_ndr_demotion(&[0], &mut nets, &[true], &mut state, &mut grid).expect("demotion")
    };
    assert_eq!(demoted(1.0), vec![0], "1 NDR track for a 2-track net: deficit, demoted");
    assert_eq!(demoted(2.0), Vec::<usize>::new(), "room on the layer: kept");
}

fn no_flute(_: &[i32], _: &[i32], _: &[usize], _: i32) -> RsmtTree {
    unreachable!("nets of two or three pins never call flute")
}

/// `reInitTree`: the net is built again from its pins and routed at once. ⛔ The old tree's demand
/// stays charged; a straight edge charges the COMMITTED usage, an L the ESTIMATE only; the L is
/// chosen on the committed usage, and a tie takes x first.
#[test]
fn a_rebuilt_net_keeps_the_old_demand_and_charges_straight_and_bent_edges_differently() {
    // Pins (0,0), (4,0), (2,3): the Steiner point is the median, (2,0). Two straight edges along
    // row 0 and one up column 2.
    let (px, py) = ([0, 4, 2], [0, 0, 3]);
    let n = net(&px, &py);
    let mut g2d = Graph2d::new(8, 6, 1);
    g2d.est.update_usage_h(6, 5, 1.0); // the old tree's, somewhere else
    let caps = grid_caps(8, 6, 10);
    let mut state = NetState::default();
    let mut grid = BrkGrid { g: &mut g2d, red_h: &no_red, red_v: &no_red, caps: &caps, h_capacity: 10, v_capacity: 10, via_cost: 0.0 };
    vyges_grt::reinit_tree::reinit_tree(0, &n, &mut state, &mut grid, &no_flute).expect("rebuilt");
    let t = state.tree.as_ref().expect("a tree");
    assert_eq!((t.nodes.len(), t.edges.len(), t.walk.len(), t.edge_reg.len()), (4, 3, 4, 3));
    assert!(t.routes.iter().all(|r| r.kind == RouteKind::MazeRoute && r.grids.len() == r.routelen as usize + 1));
    assert_eq!(t.routes.iter().map(|r| r.routelen).sum::<i32>(), 7);
    let e = &grid.g.est;
    assert_eq!((0..4).map(|x| e.usage_h(x, 0)).collect::<Vec<_>>(), [1; 4], "committed");
    assert_eq!((0..3).map(|y| e.usage_v(2, y)).collect::<Vec<_>>(), [1; 3]);
    assert_eq!(e.usage_h(6, 5), 1, "what the old tree charged is not given back");
    assert!((0..4).all(|x| e.h(x, 0) == 0.0), "nothing on the estimate");

    // Two pins on a diagonal: an L. Free grid: a tie, x first. With row 0 full: y first.
    let (px, py) = ([1, 4], [0, 3]);
    let n = net(&px, &py);
    for full in [false, true] {
        let mut g2d = Graph2d::new(8, 6, 1);
        if full {
            (0..7).for_each(|x| g2d.est.update_usage_h(x, 0, 20.0));
        }
        let mut state = NetState::default();
        let mut grid = BrkGrid { g: &mut g2d, red_h: &no_red, red_v: &no_red, caps: &caps, h_capacity: 10, v_capacity: 10, via_cost: 0.0 };
        vyges_grt::reinit_tree::reinit_tree(0, &n, &mut state, &mut grid, &no_flute).expect("rebuilt");
        let bend = if full { (1, 3) } else { (4, 0) };
        assert!(state.tree.as_ref().expect("tree").routes[0].grids.contains(&bend), "full row: {full}");
        let e = &grid.g.est;
        let row = if full { 3 } else { 0 };
        assert_eq!((1..4).map(|x| e.h(x, row)).collect::<Vec<_>>(), [1.0; 3], "an L is on the estimate");
        assert_eq!(e.usage_h(2, 3) + e.usage_v(4, 1) + e.usage_v(1, 1), 0, "and not on the committed usage");
    }
}
