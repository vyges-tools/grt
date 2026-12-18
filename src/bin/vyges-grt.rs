// SPDX-License-Identifier: Apache-2.0
//! `vyges-grt` — global routing over a LEF/DEF (or `.odb`) design: route guides out.
//!
//! One command, `route <job.json>`: the design's inputs and an ordered list of steps — the same
//! sequence a routing script runs (layer settings, adjustments, one or more `global_route`s,
//! `write_guides`). Order matters: a per-layer adjustment is judged against the max routing layer
//! AT THE TIME it is given, and a second `global_route` runs on the database the first left.
//!
//! Exit status: 0 routed, or up_to_date (every routable net already wired; report on stdout), 2 vacuous (no step produced anything — not a pass),
//! 2 usage or read error, 3 refused (a feature this engine does not model yet — named in the
//! report).

use std::collections::{BTreeMap, BTreeSet};
use std::process::ExitCode;

use serde_json::{json, Value};
use vyges_grt::global_route::{add_layer_adjustment, route_design_to, RouteOptions};
use vyges_opendb::Db;

const USAGE: &str = "\
vyges-grt — global routing: route guides from a placed design

USAGE:
  vyges-grt route <job.json> [-o REPORT.json]
  vyges-grt --describe
  vyges-grt --help
  vyges-grt --version

JOB (JSON):
  { \"lefs\": [..], \"liberty\": [..], \"def\": \"..\" | \"db\": \"..\", \"timer_slacks\": \"..\",
    \"steps\": [ STEP, .. ] }
  timer_slacks: slacks captured from a reference timer, `<call> <net> <f32 hex bits>` per line.
  With liberty and no clock every net is unconstrained; with a clock and a period the slacks are timed at each
  read (captured timer_slacks, when given, answer instead); with a clock and neither, a pass that reads slacks is refused.
  STEP is one of
    { \"cmd\": \"set_routing_layers\", \"signal\": [lo, hi], \"clock\": [lo, hi] }
    { \"cmd\": \"layer_adjustment\", \"layers\": [lo, hi], \"value\": f }      (one layer: lo == hi)
    { \"cmd\": \"global_adjustment\", \"value\": f }                         (the `*` form)
    { \"cmd\": \"region_adjustment\", \"rect_um\": [x0, y0, x1, y1], \"layer\": l, \"value\": f }
    { \"cmd\": \"macro_extension\", \"value\": n }                         (set_macro_extension: tiles)
    { \"cmd\": \"routing_alpha\", \"alpha\": f, \"nets\": [..] | \"min_fanout\": n | \"min_hpwl\": um | \"clock_nets\": true }
    { \"cmd\": \"nets_to_route\", \"patterns\": [..] }                        (Tcl globs)
    { \"cmd\": \"global_route\", \"verbose\": b, \"allow_congestion\": b, \"grid_origin\": [x, y],
      \"skip_large_fanout\": n, \"congestion_iterations\": n, \"critical_nets_percentage\": f,
      \"resistance_aware\": b, \"res_aware_nets_percentage\": f, \"use_cugr\": b,
      \"congestion_only\": b, \"congestion_report_file\": \"..\", \"route_report_file\": \"..\" }
      (congestion_only: GRT-0344 / GRT-0340 checked, the estimate refused;
       congestion_report_file: the congested places, in the reference's report format;
       route_report_file: JSON, with usage per layer, every congested place and its nets, each net's length)
      (use_cugr: CUGR — its model and every stage written to the file $VYGC_OUT names, or with
       VYGES_DEBUG=grt:vy_cugr_trace=1 to VYGES_DEBUG_DIR/grt/cugr.vygc)
    { \"cmd\": \"create_clock\", \"ports\": [..], \"name\": s, \"period\": f, \"waveform\": [r, f] }  (user units: the slacks are timed)
    { \"cmd\": \"set_input_delay\" | \"set_output_delay\", \"value\": f | \"period_times\": f,
      \"ports\": [..] | \"inputs_except_clocks\" | \"outputs\" }      (relative to the clock's rise edge)
    { \"cmd\": \"set_layer_rc\", \"layer\" | \"via\": name, \"resistance\": f } (user units)
    { \"cmd\": \"propagated_clock\" }
    { \"cmd\": \"estimate_parasitics\", \"placement\": b }            (what a timer read with no estimate of its own sees)
    { \"cmd\": \"write_parasitics\", \"path\": \"..\" }       (the networks the slacks are read from)
    { \"cmd\": \"write_spef\", \"path\": \"..\", \"source\": \"partial\" | \"routed\" }
    { \"cmd\": \"write_guides\", \"path\": \"..\" }
    { \"cmd\": \"write_db\", \"path\": \"..\" }            (the database as global_route leaves it: guides, gcell grid, what detailed routing reads)
    { \"cmd\": \"antenna_wires\", \"path\": \"..\" }      (the wires antenna checking synthesises from the guides)
    { \"cmd\": \"repair_antennas\", \"diode_cell\": s, \"iterations\": n, \"ratio_margin\": f, \"jumper_only\": b,
      \"diode_only\": b, \"allow_congestion\": b, \"violations\": \"..\", \"trace\": \"..\" }
      diode_cell: the master to repair with (its one signal terminal); without it, the first
      CORE ANTENNACELL with diffusion area. Jumpers, then diodes legalized in place, then the
      dirty nets rerouted. violations (optional): the reference checker's answers, captured
      (`VYGA|viol|…` lines), in place of this engine's own check.

OPTIONS:
  -o FILE      write the JSON report to FILE instead of stdout
  --json       accepted; the report is JSON either way
  --describe   print a machine-readable JSON description of the command

EXIT STATUS:
  0  routed    every step ran; the report lists each global_route and every file written
  0  up_to_date every global_route routed no net because every routable net already has
               wiring (each call's already_wired counts them); nothing needed routing
  2  vacuous   every step ran but none produced anything (no global_route, no file written),
               or every global_route found no routable net (GRT-0007). NOT a pass
  2  error     usage, unreadable input, a failed write, congestion without allow_congestion,
               or an input the reference rejects too (`reason` carries its code and text)
  3  refused   a step needs a feature not modelled yet (named in `reason`)
";

/// The pin, inherited from the database crate this binary links.
const CRATE_PIN: &str = vyges_opendb::OPENROAD_PIN;

/// ⛔ The `openroad_pin` FIELD is this token, substituted at print time — a hand-typed pin
/// reports what was typed, not what the binary links. A correlation claim in the prose names the
/// date it was MEASURED and stays a literal.
const PIN_TOKEN: &str = "@OPENROAD_PIN@";

fn describe() -> String {
    let text = DESCRIBE.replace(PIN_TOKEN, CRATE_PIN);
    // The debug groups (VYGES_DEBUG) and stage times, from the one table the engine reads.
    match serde_json::from_str::<Value>(&text) {
        Ok(mut d) => {
            d["debug"] = vyges_events::debug::describe_debug_groups(vyges_grt::dbg::TOOL, vyges_grt::dbg::DEBUG_GROUPS);
            d["debug"]["stage_times_env"] = json!("VYGES_STAGE_TIMES");
            serde_json::to_string_pretty(&d).unwrap_or(text)
        }
        Err(_) => text,
    }
}

/// ⚠️ **`maturity` is `structured`**: the correlation runs against the reference outside this
/// repository, so the `workflow-validated` rung is not claimed. What is not modelled, and the one
/// input that is an oracle, go in `provenance_limitations`.
const DESCRIBE: &str = r#"{
  "schema": "vyges-tool-descriptor/1.1",
  "openroad_pin": "@OPENROAD_PIN@",
  "name": "grt",
  "summary": "global routing from a placed design: route guides per net, from a job that replays a routing script's steps (layer settings, adjustments, global_route, antenna repair, write_guides)",
  "maturity": "structured",
  "provenance_limitations": [
    "status is one of routed, up_to_date, vacuous, refused or error. UP_TO_DATE: every global_route routed no net because every routable net already has wiring -- each call's already_wired counts them, the evidence the check ran. VACUOUS IS NOT ROUTED: every step ran but none produced anything -- no global_route and no file written -- or every global_route found no routable net (GRT-0007: no net with at least 2 terms), so nothing was routed. Exit status is 0 for routed and up_to_date, 2 for vacuous and for error, 3 for refused.",
    "input_hash covers the argument vector, not the content of the job file or of the design files it names.",
    "Correlated end to end on the guide files it writes, compared against a fresh reference run: 85 of 85 cases of the reference router's own global-routing regression suite, 2026-09-25 -- 80 exact from the scripts' inputs, and 5 exact on a database whose pin access points vyges-drt pin_access wrote. Both routers are covered (the default one and the CUGR one), with timing-driven routing timed by this engine's own timer and no captured slacks. The correlation harness is not part of this repository.",
    "write_db is correlated on the database it writes: on 84 of 84 comparable cases of the same suite it equals the reference's database right after global routing -- every net's guides in order, the gcell grid, the routing layers and the grt_use_cugr property -- 2026-09-26. Detailed-routing that database with vyges-drt gives a DEF byte-identical to the reference's global_route plus detailed_route on 67 of them, antenna-repair jumper routes included, and differs on none; of the rest the detailed router refuses 9 and the reference itself routes nothing on 8. Not written: the gcell grid's per-cell capacity and usage, which nothing downstream reads.",
    "repair_antennas checks the antennas itself and inserts jumpers and diodes; a captured `violations` file can stand in for its check, as an ORACLE. timer_slacks, when given, also answers the timer's reads from a captured file instead of computing them.",
    "REFUSED rather than approximated: reading pin access points during antenna checking or antenna-wire synthesis; incremental routing with no CUGR route in the session; database edits the incremental bracket does not model (named); RC commands before any liberty library; a clock period with no liberty library to time it; any step not listed in --help.",
    "Global routing that ends congested without allow_congestion is an error, as it is in the reference (after the guides are saved).",
    "The Steiner trees are built by vyges-stt and the placement parasitics by vyges-est, each correlated separately."
  ],
  "invocation": {
    "args_template": ["route", "{job}"],
    "optional": [ { "arg": "report", "flag": "-o" } ],
    "emits_json": true
  },
  "inputs": {
    "type": "object",
    "required": ["job"],
    "properties": {
      "job": { "type": ["string", "object"], "description": "the JSON job {lefs, liberty, def | db, steps: [{cmd, ...}]} -- see --help for the step list: a path to the file, or the job object itself (the server writes it to a content-addressed file)" },
      "report": { "type": "string", "description": "write the JSON report to FILE instead of stdout" }
    }
  },
  "consumes": ["job"],
  "artifacts": [ { "role": "route_guides", "field": "guides_written" } ],
  "assertion": {
    "id": "globally-routed",
    "field": "status",
    "pass_when": { "in": ["routed", "up_to_date"] }
  },
  "exit_codes": { "0": "routed or up_to_date", "2": "vacuous or error", "3": "refused" }
}"#;

/// The `vyges-events` causal trail: every event goes to STDERR, the report to stdout (or `-o`), so
/// a caller can parse one without the other. Codes name a situation, not a message:
///
/// | code | meaning |
/// |---|---|
/// | `GRT-DONE` | the run finished; a census of what it did (global_route calls, nets routed, files written). `warn` when the status is not a pass word (`routed`, `up_to_date`) |
/// | `GRT-REFUSED` | a step this engine does not model; the reason names it |
/// | `GRT-ERROR` | usage, unreadable input, a failed write, congestion, or an input the reference rejects |
/// | `GRT-NNNN`, `ODB-NNNN` | one of the run's message lines (the report's `log`), at its level |
/// The run's message lines, written by the suite's logger in the reference's format, with its
/// per-code print limits and counts. Each line is also an event on the trail, under its own code. The library's stages hand it their messages through
/// [`vyges_grt::log::Sink`].
struct Log(vyges_events::logger::Logger);

impl vyges_grt::log::Sink for Log {
    fn put(&mut self, m: vyges_grt::log::Msg) {
        use vyges_grt::log::{Level, Msg};
        match m {
            Msg::Coded { level: Level::Info, tool, id, text } => self.0.info(tool, id, text),
            Msg::Coded { level: Level::Warning, tool, id, text } => self.0.warn(tool, id, text),
            // The stage that logged it decides whether the run stops.
            Msg::Coded { level: Level::Error, tool, id, text } => {
                let _ = self.0.error::<()>(tool, id, text);
            }
            Msg::Report(text) => self.0.report(text),
        }
    }
}

mod events {
    use vyges_events::{emit, Event, Severity};

    const TOOL: &str = "vyges-grt";

    /// One event for the run's outcome, from its status word and the report's own fields.
    pub fn outcome(status: &str, pass: &str, reason: Option<&str>, census: &str) {
        let (code, severity) = match status {
            "refused" => ("GRT-REFUSED", Severity::Error),
            "error" => ("GRT-ERROR", Severity::Error),
            s if s == pass || s == "up_to_date" => ("GRT-DONE", Severity::Info),
            _ => ("GRT-DONE", Severity::Warn),
        };
        let text = match reason {
            Some(r) => format!("{status}: {r}"),
            None => format!("{status}: {census}"),
        };
        emit(&Event::new(TOOL, severity, text).with_code(code));
    }
}

/// The steps that PRODUCE something: a route, or a file. A job with none of them ran and made
/// nothing, and its status is `vacuous` — a pass word must never come from a run that did nothing.
const PRODUCING: &[&str] = &["global_route", "repair_antennas", "write_guides", "write_spef", "write_parasitics", "antenna_wires", "router_state", "write_db"];

/// The files a job that ran to the end wrote: each writing step's `path`, in step order. Read from
/// the job because a successful run executes every step — a step that failed would have ended it.
fn files_written(job: &Value, only: Option<&str>) -> Vec<String> {
    let steps = job["steps"].as_array().map(Vec::as_slice).unwrap_or(&[]);
    steps
        .iter()
        .filter(|st| {
            let c = st["cmd"].as_str().unwrap_or_default();
            PRODUCING.contains(&c) && only.is_none_or(|o| o == c)
        })
        .flat_map(|st| ["congestion_report_file", "route_report_file", "path"].into_iter().filter_map(|k| st[k].as_str().map(str::to_string)))
        .collect()
}

/// The fields a `global_route` step may carry. Any other is an error: a misspelt or unsupported
/// option that is dropped in silence reads as one that was honoured.
const GLOBAL_ROUTE_FIELDS: &[&str] = &[
    "cmd", "verbose", "allow_congestion", "grid_origin", "skip_large_fanout", "congestion_iterations", "critical_nets_percentage",
    "resistance_aware", "res_aware_nets_percentage", "use_cugr", "incremental", "incr_trace", "congestion_report_file", "route_report_file", "congestion_only",
];

/// What `global_route` reports on congestion: the summary for the report, and the two files a step
/// may ask for — the reference's marker report, and the same places with every layer and net as JSON.
fn route_report(db: &Db, res: &vyges_grt::global_route::RouteResult, step: &Value) -> Result<Value, Fail> {
    use vyges_grt::congestion as cg;
    let a = &res.after;
    let ((x0, xg, tile), (y0, yg, _)) = res.gcell_grid;
    let dbu = f64::from(db.dbu_per_micron());
    let um = |v: i32| f64::from(v) / dbu;
    let mut layers = Vec::new();
    if let Some(g) = &a.final_3d {
        let (xs, ys) = (xg as usize, yg as usize);
        for l in 0..g.num_layers {
            // (tracks, used, over, largest) over the edges that exist in each direction.
            let mut t = (0i64, 0i64, 0i64, 0i64);
            for y in 0..ys {
                for x in 0..xs {
                    let at = y * xs + x;
                    for (there, cap, used) in [(x + 1 < xs, g.h_cap[l][at], g.h_usage[l][at]), (y + 1 < ys, g.v_cap[l][at], g.v_usage[l][at])] {
                        if there {
                            let over = (i64::from(used) - i64::from(cap)).max(0);
                            t = (t.0 + i64::from(cap), t.1 + i64::from(used), t.2 + over, t.3.max(over));
                        }
                    }
                }
            }
            let name = res.layer_names.get(&(l as i32 + 1)).cloned().unwrap_or_else(|| format!("level {}", l + 1));
            layers.push(json!({ "layer": name, "resource": t.0, "demand": t.1, "overflow": t.2, "max_overflow": t.3 }));
        }
    }
    let (h, v) = a.final_2d.as_ref().map(|g| cg::congested_cells(g, xg as usize, yg as usize)).unwrap_or_default();
    let over: i64 = h.iter().chain(&v).map(|c| i64::from(c.3 - c.2)).sum();
    let lengths: Vec<(&str, i32)> = a
        .net_routes
        .iter()
        .map(|n| {
            let seg: Vec<i32> = n.segments.iter().map(|g| (g.final_x - g.init_x).abs() + (g.final_y - g.init_y).abs()).collect();
            (n.name.as_str(), vyges_grt::finish::compute_net_wirelength(&seg, tile))
        })
        .collect();
    let total: i64 = lengths.iter().map(|l| i64::from(l.1)).sum();
    let mut summary = json!({ "places": h.len() + v.len(), "overflow_2d": over, "layers": layers, "wirelength_um": (total as f64 / dbu).floor() });
    let (tr, full) = (step["congestion_report_file"].as_str(), step["route_report_file"].as_str());
    if tr.is_none() && full.is_none() {
        return Ok(summary);
    }
    let edges: Vec<Vec<Vec<(i32, i32)>>> = a
        .final_state
        .iter()
        .map(|s| s.tree3d.iter().flat_map(|t| &t.edges).filter(|e| e.len > 0).map(|e| e.grids.iter().take(e.routelen as usize + 1).map(|p| (i32::from(p.x), i32::from(p.y))).collect()).collect())
        .collect();
    let mut nets = Vec::new();
    for (k, n) in a.router_nets.iter().enumerate() {
        if let Some(e) = edges.get(k).filter(|e| !e.is_empty()) {
            nets.push(cg::CrossingNet { name: &n.name, id: db.net_id(&n.name).map_err(err)?, edges: e });
        }
    }
    let grid_max = (a.jumper_grid.grid.area.x_max, a.jumper_grid.grid.area.y_max);
    let (mh, mv) = cg::congestion_markers(&h, &v, &nets, tile, (x0, y0));
    if let Some(path) = tr {
        std::fs::write(path, cg::congestion_report(&mh, &mv, tile, grid_max, dbu)).map_err(at(path))?;
    }
    if let Some(path) = full {
        let mut places: Vec<(i32, Value)> = Vec::new();
        for (dir, list) in [("horizontal", &mh), ("vertical", &mv)] {
            for m in list {
                let b = cg::marker_box(m, tile, grid_max);
                let box_um = [um(b.x_min), um(b.y_min), um(b.x_max), um(b.y_max)];
                places.push((m.capacity - m.usage, json!({ "direction": dir, "box_um": box_um, "capacity": m.capacity, "usage": m.usage, "overflow": m.usage - m.capacity, "nets": m.sources })));
            }
        }
        // Worst first; equal ones keep the marker order.
        places.sort_by_key(|p| p.0);
        let list: Vec<Value> = places.into_iter().map(|p| p.1).collect();
        let nets: Vec<Value> = lengths.iter().map(|&(n, l)| json!({ "net": n, "length_um": um(l), "clock": res.clock_nets.iter().any(|c| c.as_str() == n) })).collect();
        let doc = json!({ "schema": "vyges-grt-route-report/1.0", "summary": summary, "places": list, "nets": nets });
        std::fs::write(path, serde_json::to_string(&doc).map_err(err)?).map_err(at(path))?;
        summary["route_report_file"] = json!(path);
    }
    Ok(summary)
}

fn produced_anything(job: &Value) -> bool {
    job["steps"].as_array().is_some_and(|v| v.iter().any(|st| PRODUCING.contains(&st["cmd"].as_str().unwrap_or_default())))
}

/// The status of a run whose every step succeeded, and its exit code. One function, so the three
/// cases cannot drift apart:
/// - `vacuous` (2): no step produced anything, so nothing can be vouched for;
/// - `up_to_date` (0): every `global_route` routed NO net, and at least one found routable nets
///   ALREADY WIRED — a checked answer (the reference's initNetlist skips such nets too), carried
///   with the count that proves the check ran;
/// - `vacuous` (2) too when every `global_route` found NO routable net (GRT-0007: no net with at
///   least two terms), so nothing was routed and nothing was checked: the files it wrote carry
///   nothing from routing;
/// - `routed` (0): anything else.
fn settle(produced: bool, calls: &[Value]) -> (&'static str, u8) {
    let n = |c: &Value, k: &str| c[k].as_u64().unwrap_or(0);
    if !produced || (!calls.is_empty() && calls.iter().all(|c| c["routable_nets"] == json!(0))) {
        ("vacuous", 2)
    } else if !calls.is_empty() && calls.iter().all(|c| n(c, "nets") == 0) && calls.iter().any(|c| n(c, "already_wired") > 0) {
        ("up_to_date", 0)
    } else {
        ("routed", 0)
    }
}

thread_local! {
    static LUT: vyges_stt::flute::lut::Lut = vyges_stt::flute::lut::load_tables(vyges_stt::flute::lut::MAX_LUT_DEGREE).expect("flute tables");
}

fn to_rsmt(t: &vyges_stt::Tree) -> vyges_grt::RsmtTree {
    vyges_grt::RsmtTree { deg: t.deg, length: t.length, branch: t.branch.iter().map(|b| vyges_grt::Branch { x: b.x, y: b.y, n: b.n }).collect() }
}

/// `SteinerTreeBuilder::makeSteinerTree(x, y, drvr, alpha)`.
fn stt(x: &[i32], y: &[i32], drvr: usize, alpha: f32) -> vyges_grt::RsmtTree {
    LUT.with(|lut| to_rsmt(&vyges_stt::make_steiner_tree(lut, x, y, drvr, alpha).0.expect("a Steiner tree")))
}

/// The Steiner tree the estimator's placement estimate builds (`SteinerTreeBuilder::makeSteinerTree`).
fn est_stt(x: &[i32], y: &[i32], drvr: usize, alpha: f32) -> vyges_est::placement::SttTree {
    LUT.with(|lut| {
        let t = vyges_stt::make_steiner_tree(lut, x, y, drvr, alpha).0.expect("a Steiner tree");
        vyges_est::placement::SttTree { deg: t.deg, branch: t.branch.iter().map(|b| vyges_est::placement::Branch { x: b.x, y: b.y, n: b.n }).collect() }
    })
}

/// FastRoute's pre-sorted FLUTE.
fn flutes(xs: &[i32], ys: &[i32], s: &[usize], acc: i32) -> vyges_grt::RsmtTree {
    LUT.with(|lut| to_rsmt(&vyges_stt::flute::medium_degree::flutes_all_degree_acc(lut, xs.len(), xs, ys, s, acc).expect("flute")))
}

/// A Tcl `string match` glob: `*` any run, `?` one character.
fn glob(pattern: &str, name: &str) -> bool {
    fn m(p: &[u8], n: &[u8]) -> bool {
        match (p.first(), n.first()) {
            (None, None) => true,
            (Some(b'*'), _) => m(&p[1..], n) || (!n.is_empty() && m(p, &n[1..])),
            (Some(b'?'), Some(_)) => m(&p[1..], &n[1..]),
            (Some(a), Some(b)) if a == b => m(&p[1..], &n[1..]),
            _ => false,
        }
    }
    m(pattern.as_bytes(), name.as_bytes())
}

enum Fail {
    Refused(String),
    Error(String),
}

fn err<E: std::fmt::Display>(e: E) -> Fail {
    Fail::Error(e.to_string())
}

/// `err`, naming the file it concerns: `x.def: ODB-0421: …`, `job.json: No such file or directory`.
/// ⚠️ A file error without its path is the one a user cannot act on — a job names several files.
fn at<E: std::fmt::Display>(path: impl std::fmt::Display) -> impl FnOnce(E) -> Fail {
    move |e| Fail::Error(format!("{path}: {e}"))
}

/// A message from the engine naming something it does not model yet.
fn classify(msg: String) -> Fail {
    if ["not wired", "not bound", "none bound", "not modelled"].iter().any(|k| msg.contains(k)) {
        Fail::Refused(msg)
    } else {
        Fail::Error(msg)
    }
}

fn level(db: &Db, v: &Value) -> Result<i32, Fail> {
    let name = v.as_str().ok_or_else(|| Fail::Error(format!("a layer name, got {v}")))?;
    // `parse_layer_name`: no such layer is GRT-5. A layer that exists but routes nothing gives the
    // reference level 0 and it goes on; that is refused here as an error of our own.
    if db.layer_get_type(name).map_err(err)?.is_empty() {
        return Err(Fail::Error(format!("GRT-0005: Layer {name} not found.")));
    }
    let l = db.layer_get_routing_level(name);
    if l <= 0 {
        return Err(Fail::Error(format!("{name} is not a routing layer")));
    }
    Ok(l)
}

/// `dbBlock::writeGuides`: nets with guides, sorted by name (byte order), each `net ( x0 y0 x1 y1
/// layer … )`.
fn write_guides(path: &str, store: &BTreeMap<String, Vec<(i32, i32, i32, i32, String)>>) -> Result<(), Fail> {
    let mut names: Vec<&String> = store.keys().filter(|n| !store[*n].is_empty()).collect();
    names.sort_by(|a, b| a.as_bytes().cmp(b.as_bytes()));
    let mut text = String::new();
    for n in names {
        text.push_str(n);
        text.push_str("\n(\n");
        for (x0, y0, x1, y1, l) in &store[n] {
            text.push_str(&format!("{x0} {y0} {x1} {y1} {l}\n"));
        }
        text.push_str(")\n");
    }
    std::fs::write(path, text).map_err(at(path))
}

/// The name of a routing level.
fn db_layer_name(db: &Db, level: i32) -> String {
    db.tech_get_layers().into_iter().find(|l| db.layer_get_type(l).is_ok_and(|t| t == "ROUTING") && db.layer_get_routing_level(l) == level).unwrap_or_default()
}

/// What the antenna wire builder reads from the database: every net in block order, with its
/// terminals as `makeWireFromGuides` / `makeWireToTerm` see them; the min routing layer; and
/// `dbBlock::getDefaultVias` by bottom routing level.
#[allow(clippy::type_complexity)]
fn ant_nets(db: &Db, db_guides: &BTreeMap<String, Vec<vyges_grt::Guide>>) -> Result<(Vec<vyges_grt::wire_builder::AntNet>, vyges_grt::wire_builder::WireTech, BTreeMap<i32, String>), Fail> {
    use vyges_grt::wire_builder::{AntNet, TermFacts, WireTech};
    let level_of = |n: i64| -> (i32, bool) {
        let name = db.layer_name_by_number(n);
        let routing = db.layer_get_type(&name).is_ok_and(|t| t == "ROUTING");
        (if routing { db.layer_get_routing_level(&name) } else { 0 }, routing)
    };
    // A terminal from its shapes: (level, is ROUTING, placed rect), in pin -> shape order.
    let facts = |name: String, shapes: &[(i32, bool, vyges_grt::Rect)]| -> TermFacts {
        let top_level = shapes.iter().filter(|s| s.1).map(|s| s.0).max().unwrap_or(0);
        let mut bbox: Option<vyges_grt::Rect> = None;
        for (_, _, r) in shapes {
            bbox = Some(match bbox {
                None => *r,
                Some(b) => vyges_grt::Rect::new(b.x_min.min(r.x_min), b.y_min.min(r.y_min), b.x_max.max(r.x_max), b.y_max.max(r.y_max)),
            });
        }
        let top_rects = shapes.iter().filter(|s| s.1 && s.0 == top_level).map(|s| s.2).collect();
        // An empty terminal's box is inverted in the reference and overlaps nothing.
        TermFacts { name, top_level, bbox: bbox.unwrap_or(vyges_grt::Rect { x_min: i32::MAX, y_min: i32::MAX, x_max: i32::MIN, y_max: i32::MIN }), top_rects }
    };
    let mut nets = Vec::new();
    for n in db.net_names() {
        let mut iterms = Vec::new();
        for it in db.net_iterms(&n) {
            let (inst, pin) = it.rsplit_once('/').ok_or_else(|| err(format!("iterm {it}")))?;
            let master = db.inst_master(inst);
            let origin = (db.inst_get_origin_x(inst), db.inst_get_origin_y(inst));
            let orient = db.inst_get_orient(inst);
            let shapes: Vec<(i32, bool, vyges_grt::Rect)> = db
                .mterm_pin_boxes(&master, pin)
                .map_err(err)?
                .into_iter()
                .map(|(l, x0, y0, x1, y1)| {
                    let (level, routing) = level_of(l);
                    (level, routing, vyges_grt::read::transform_rect(&orient, origin, vyges_grt::Rect::new(x0, y0, x1, y1)))
                })
                .collect();
            iterms.push(facts(it.clone(), &shapes));
        }
        let mut bterms = Vec::new();
        for bt in db.net_bterms(&n) {
            let (_, boxes) = vyges_grt::read::read_bterm(db, &bt).map_err(|e| err(format!("{e:?}")))?;
            bterms.push(facts(bt.clone(), &boxes));
        }
        nets.push(AntNet {
            is_special: db.net_is_special(&n),
            is_connected_by_abutment: db.net_is_connected_by_abutment(&n),
            term_count: db.net_get_term_count(&n),
            is_detailed_routed: db.net_get_wire_type(&n) == "ROUTED" && db.net_has_wire(&n),
            guides: db_guides.get(&n).cloned().unwrap_or_default(),
            iterms,
            bterms,
            name: n,
        });
    }
    let min = db.block_get_min_routing_layer();
    let dir = db.layers_with_direction().map_err(err)?.into_iter().find(|(l, _)| db.layer_get_routing_level(l) == min).map(|(_, d)| d).unwrap_or_default();
    // getDefaultVias: the OR_DEFAULT vias by bottom layer, the LAST in tech order winning; with
    // none at all, the FIRST via per bottom routing layer.
    let mut vias: BTreeMap<i32, String> = BTreeMap::new();
    let bottom = |v: &str| db.tech_via_layer(v, "bottom").map(|l| db.layer_get_routing_level(&l)).unwrap_or(0);
    for v in db.tech_get_vias() {
        if db.techvia_has_string_property(&v, "OR_DEFAULT") {
            vias.insert(bottom(&v), v);
        }
    }
    if vias.is_empty() {
        for v in db.tech_get_vias() {
            let b = bottom(&v);
            if b != 0 {
                vias.entry(b).or_insert(v);
            }
        }
    }
    Ok((nets, WireTech { min_routing_layer: min, min_layer_vertical: dir == "VERTICAL" }, vias))
}

/// The database as the wire codec reads it: routing layers by level, the default vias by bottom
/// level, and every tech layer's name by its position.
struct DbCodec {
    layers: BTreeMap<i32, vyges_grt::wire_codec::CodecLayer>,
    vias: BTreeMap<i32, vyges_grt::wire_codec::CodecVia>,
    tech_names: Vec<String>,
}

impl DbCodec {
    fn read(db: &Db, default_vias: &BTreeMap<i32, String>) -> Result<Self, Fail> {
        let tech_names = db.tech_get_layers();
        let mut layers = BTreeMap::new();
        for (name, dir) in db.layers_with_direction().map_err(err)? {
            let level = db.layer_get_routing_level(&name);
            if level > 0 {
                layers.insert(level, vyges_grt::wire_codec::CodecLayer {
                    width: db.layer_get_width(&name) as i32,
                    wrong_way_width: db.layer_get_wrong_way_width(&name) as i32,
                    vertical: dir == "VERTICAL",
                    horizontal: dir == "HORIZONTAL",
                });
            }
        }
        let mut vias = BTreeMap::new();
        for (&bottom, name) in default_vias {
            let top = db.tech_via_layer(name, "top").map(|l| db.layer_get_routing_level(&l)).map_err(err)?;
            let mut boxes = Vec::new();
            let mut bbox: Option<vyges_grt::Rect> = None;
            for (n, x0, y0, x1, y1) in db.tech_via_boxes(name).map_err(err)? {
                let layer = db.layer_name_by_number(n);
                let t = tech_names.iter().position(|m| *m == layer).ok_or_else(|| err(format!("via {name}: layer {layer}")))?;
                let r = vyges_grt::Rect::new(x0, y0, x1, y1);
                bbox = Some(match bbox {
                    None => r,
                    Some(b) => vyges_grt::Rect::new(b.x_min.min(r.x_min), b.y_min.min(r.y_min), b.x_max.max(r.x_max), b.y_max.max(r.y_max)),
                });
                boxes.push((t, r));
            }
            vias.insert(bottom, vyges_grt::wire_codec::CodecVia { name: name.clone(), bottom, top, bbox, boxes });
        }
        Ok(DbCodec { layers, vias, tech_names })
    }
}

impl vyges_grt::wire_codec::CodecTech for DbCodec {
    fn layer(&self, level: i32) -> &vyges_grt::wire_codec::CodecLayer {
        &self.layers[&level]
    }
    fn via(&self, bottom: i32) -> Option<&vyges_grt::wire_codec::CodecVia> {
        self.vias.get(&bottom)
    }
}

/// `checkAntennaViolations`' check over the whole block: a wire for every net from its guides, and
/// each wired net checked — its violations as `(net, routing level, gate names)`, nets in block
/// order (the violation map's order), each net's in the checker's order.
#[allow(clippy::type_complexity)]
fn check_design(db: &Db, db_guides: &BTreeMap<String, Vec<vyges_grt::Guide>>, diode: Option<&(String, String)>, ratio_margin: f32) -> Result<Vec<Viol>, Fail> {
    let (nets, wtech, vias) = ant_nets(db, db_guides)?;
    let wires = vyges_grt::wire_builder::make_net_wires_from_guides(&nets, db.block_get_g_cell_tile_size(), &wtech).map_err(|e| Fail::Refused(format!("{e:?}")))?;
    let codec = DbCodec::read(db, &vias)?;
    let tech = tech_layers(db)?;
    let mut checker = Checker::read(db, diode, ratio_margin)?;
    let mut out = Vec::new();
    for w in &wires {
        let ops = vyges_grt::wire_codec::encode(&w.ops, &codec).map_err(|e| Fail::Refused(format!("net {}: {e}", w.net)))?;
        let shapes = vyges_grt::wire_codec::decode(&ops, &codec);
        let pins = net_pin_facts(db, &w.net, &codec.tech_names)?;
        let boxes: Vec<(usize, vyges_grt::polygon90::R)> = pins.iter().flat_map(|p| p.boxes.iter().copied()).collect();
        let mut nodes = vyges_grt::antenna_check::build_layer_maps(&shapes, &boxes, &tech).map_err(Fail::Refused)?;
        vyges_grt::antenna_check::save_gates(&mut nodes, &pins, &tech);
        for (level, gates, diodes) in checker.check(db, &w.net, &nodes, &tech)? {
            out.push((w.net.clone(), level, gates, diodes));
        }
    }
    Ok(out)
}

/// The checker's side of a run: the layers' antenna rules, the diode repair would use, and the
/// lines written so far.
struct Checker {
    layers: Vec<vyges_grt::antenna_check::LayerAntenna>,
    dbu_per_micron: f64,
    diode_diff_area: Option<f64>,
    ratio_margin: f32,
    text: String,
}

impl Checker {
    fn read(db: &Db, diode: Option<&(String, String)>, ratio_margin: f32) -> Result<Self, Fail> {
        use vyges_grt::antenna_check::{AntennaRule, LayerAntenna};
        use vyges_opendb::DiffCurve;
        let layers = db
            .tech_get_layers()
            .iter()
            .map(|l| LayerAntenna {
                rule: db.layer_has_default_antenna_rule(l).then(|| AntennaRule {
                    area_factor: db.layerantenna_get_area_factor(l),
                    area_factor_diff_use_only: db.layerantenna_is_area_factor_diff_use_only(l),
                    side_area_factor: db.layerantenna_get_side_area_factor(l),
                    side_area_factor_diff_use_only: db.layerantenna_is_side_area_factor_diff_use_only(l),
                    area_minus_diff_factor: db.layerantenna_get_area_minus_diff_factor(l),
                    gate_plus_diff_factor: db.layerantenna_get_gate_plus_diff_factor(l),
                    gate_plus_diff_pwl: db.layerantenna_diff_pwl(l, DiffCurve::GatePlusDiff),
                    area_diff_reduce: db.layerantenna_diff_pwl(l, DiffCurve::AreaDiffReduce),
                    par: db.layerantenna_get_p_a_r(l),
                    psr: db.layerantenna_get_p_s_r(l),
                    car: db.layerantenna_get_c_a_r(l),
                    csr: db.layerantenna_get_c_s_r(l),
                    diff_par: db.layerantenna_diff_pwl(l, DiffCurve::Par),
                    diff_psr: db.layerantenna_diff_pwl(l, DiffCurve::Psr),
                    diff_car: db.layerantenna_diff_pwl(l, DiffCurve::Car),
                    diff_csr: db.layerantenna_diff_pwl(l, DiffCurve::Csr),
                }),
                thickness_dbu: db.layer_thickness(l).max(0) as u32,
            })
            .collect();
        // The diode the checker counts with: the one repair_antennas resolved.
        let diode_diff_area = diode.map(|(m, t)| db.mterm_antenna_diff_area(m, t));
        Ok(Checker { layers, dbu_per_micron: f64::from(db.tech_get_db_units_per_micron()), diode_diff_area, ratio_margin, text: String::new() })
    }

    /// `checkNet` after the layer maps: areas, PAR, CAR, then the gates.
    fn check(&mut self, db: &Db, net: &str, nodes: &vyges_grt::antenna_check::LayerNodes, tech: &vyges_grt::repair_antennas::TechLayers) -> Result<Vec<(i32, Vec<String>, i32)>, Fail> {
        use vyges_grt::antenna_check::{calculate_areas, calculate_car, calculate_par, check_gates, fmt_g17, GateFacts};
        let mut gates = Vec::new();
        for it in db.net_iterms(net) {
            let (inst, pin) = it.rsplit_once('/').ok_or_else(|| err(format!("iterm {it}")))?;
            let master = db.inst_master(inst);
            let gate_area = db.mterm_antenna_gate_area(&master, pin);
            gates.push(GateFacts {
                name: it.clone(),
                pin_name: format!("  {inst}/{pin} ({master})"),
                id: db.iterm_id(inst, pin).map_err(err)?,
                is_valid: db.mterm_get_io_type(&master, pin) == "INPUT" && gate_area > 0.0,
                gate_area,
                diff_area: db.mterm_antenna_diff_area(&master, pin),
                is_antenna_cell: db.master_get_type(&master).map_err(err)? == "CORE ANTENNACELL",
            });
        }
        let mut info = calculate_areas(nodes, &gates, &self.layers, tech, self.dbu_per_micron);
        calculate_par(&mut info, &self.layers, tech);
        calculate_car(&mut info, tech);
        let by_id: BTreeMap<u32, usize> = gates.iter().enumerate().map(|(i, g)| (g.id, i)).collect();
        for (id, per_layer) in &info {
            for (t, i) in per_layer {
                let iterms: String = i.iterms.iter().map(|&g| format!("{},", gates[g].name)).collect();
                let f = fmt_g17;
                self.text.push_str(&format!(
                    "VYGC|{net}|info|{}|{}|area={}|side={}|ga={}|da={}|par={}|psr={}|dpar={}|dpsr={}|car={}|csr={}|dcar={}|dcsr={}|iterms={iterms}\n",
                    gates[by_id[id]].name, tech.0[*t].name, f(i.area), f(i.side_area), f(i.iterm_gate_area), f(i.iterm_diff_area),
                    f(i.par), f(i.psr), f(i.diff_par), f(i.diff_psr), f(i.car), f(i.csr), f(i.diff_car), f(i.diff_csr)
                ));
            }
        }
        let (_, violations) = check_gates(&mut info, &gates, &self.layers, tech, self.diode_diff_area, self.ratio_margin);
        let mut out = Vec::new();
        for v in violations {
            let g: String = v.gates.iter().map(|&g| format!("{},", gates[g].name)).collect();
            self.text.push_str(&format!("VYGC|{net}|viol|level={}|excess={}|diodes={}|gates={g}\n", v.routing_level, fmt_g17(v.excess_ratio), v.diode_count_per_gate));
            out.push((v.routing_level, v.gates.iter().map(|&g| gates[g].name.clone()).collect(), v.diode_count_per_gate));
        }
        Ok(out)
    }
}

/// The net's instance terminals as the checker reads them (`avoidPinIntersection`, `saveGates`):
/// each named as `PinType` names it, with its ROUTING-layer boxes, placed, by tech layer index —
/// `getITerms()` → MPin → geometry order.
fn net_pin_facts(db: &Db, net: &str, tech_names: &[String]) -> Result<Vec<vyges_grt::antenna_check::PinFacts>, Fail> {
    let mut out = Vec::new();
    for it in db.net_iterms(net) {
        let (inst, pin) = it.rsplit_once('/').ok_or_else(|| err(format!("iterm {it}")))?;
        let mut boxes = Vec::new();
        for w in db.iterm_pin_boxes(inst, pin) {
            let layer = db.layer_name_by_number(w.layer);
            let t = tech_names.iter().position(|m| *m == layer).ok_or_else(|| err(format!("layer {layer}")))?;
            boxes.push((t, (w.x0, w.y0, w.x1, w.y1)));
        }
        out.push(vyges_grt::antenna_check::PinFacts { name: format!("  {inst}/{pin} ({})", db.inst_master(inst)), boxes });
    }
    Ok(out)
}

/// `dbTech`'s layer stack as the jumper graph walks it: every layer, cut layers included, with
/// `getUpperLayer` / `getLowerLayer` resolved to positions.
fn tech_layers(db: &Db) -> Result<vyges_grt::repair_antennas::TechLayers, Fail> {
    let names = db.tech_get_layers();
    let at = |n: String| names.iter().position(|m| *m == n);
    let mut layers = Vec::with_capacity(names.len());
    for n in &names {
        let is_routing = db.layer_get_type(n).map_err(err)? == "ROUTING";
        layers.push(vyges_grt::repair_antennas::TechLayer {
            name: n.clone(),
            routing_level: if is_routing { db.layer_get_routing_level(n) } else { 0 },
            is_routing,
            upper: at(db.layer_get_upper_layer(n)),
            lower: at(db.layer_get_lower_layer(n)),
        });
    }
    Ok(vyges_grt::repair_antennas::TechLayers(layers))
}

/// Captured violations: `VYGA|viol|<net>|level=<n>|excess=<r>|diodes=<n>|gates=<inst>/<pin>,…`, in
/// blocks — one per checker call, each ended by any other line except another antenna tracer's
/// (`VYGW|`, `VYGC|`, `VYGD|`, `VYGI|`): with every tracer in one build the checker's per-net
/// state prints between the violation lines of the SAME call.
/// One violation as the repair reads it: `(net, routing level, gate names, diodes per gate)`.
type Viol = (String, i32, Vec<String>, i32);

fn read_violation_blocks(path: &str) -> Result<Vec<Vec<Viol>>, Fail> {
    let mut blocks: Vec<Vec<Viol>> = Vec::new();
    let mut open = false;
    for line in std::fs::read_to_string(path).map_err(at(path))?.lines() {
        if ["VYGW|", "VYGC|", "VYGD|", "VYGI|"].iter().any(|p| line.starts_with(p)) {
            continue;
        }
        let Some(rest) = line.strip_prefix("VYGA|viol|") else {
            open = false;
            continue;
        };
        let f: Vec<&str> = rest.split('|').collect();
        let bad = || err(format!("{path}: bad violation line {line:?}"));
        let level = f.get(1).and_then(|v| v.strip_prefix("level=")).and_then(|v| v.parse().ok()).ok_or_else(bad)?;
        let gates = f.get(4).and_then(|v| v.strip_prefix("gates=")).ok_or_else(bad)?.split(',').filter(|g| !g.is_empty()).map(str::to_string).collect();
        if !open {
            blocks.push(Vec::new());
            open = true;
        }
        let diodes = f.get(3).and_then(|v| v.strip_prefix("diodes=")).and_then(|v| v.parse().ok()).ok_or_else(bad)?;
        blocks.last_mut().expect("a block").push((f[0].to_string(), level, gates, diodes));
    }
    Ok(blocks)
}

/// `RepairAntennas::findDiodeMTerm`: the first CORE ANTENNACELL master, in library order, and its
/// first terminal with diffusion area (`diffArea` > 0).
fn find_diode_mterm(db: &Db) -> Result<Option<(String, String)>, Fail> {
    for (m, t) in db.masters_with_types().map_err(err)? {
        // ⚠️ `dbMasterType::getString` spells it with a SPACE.
        if t == "CORE ANTENNACELL" {
            for (term, _) in db.master_mterms(&m).map_err(err)? {
                if db.mterm_antenna_diff_area(&m, &term) > 0.0 {
                    return Ok(Some((m, term)));
                }
            }
        }
    }
    Ok(None)
}

/// The diode `repair_antennas` repairs with, as its Tcl resolves it before the C++ runs: with a
/// `diode_cell` argument, that master (`findMaster`, GRT-69) and its one terminal that is neither
/// POWER nor GROUND (GRT-73 when there are more); without one, `findDiodeMTerm`. `None` is the
/// GRT-246 case: no argument and no CORE ANTENNACELL with diffusion area.
fn repair_diode_mterm(db: &Db, step: &Value) -> Result<Option<(String, String)>, Fail> {
    let Some(cell) = step["diode_cell"].as_str() else { return find_diode_mterm(db) };
    if !db.masters_with_types().map_err(err)?.iter().any(|(m, _)| m == cell) {
        return Err(Fail::Error(format!("[ERROR GRT-0069] Diode cell {cell} not found.")));
    }
    let signal: Vec<String> = db.master_mterms(cell).map_err(err)?.into_iter().filter(|(_, sig)| sig != "POWER" && sig != "GROUND").map(|(t, _)| t).collect();
    match signal.as_slice() {
        [term] => Ok(Some((cell.to_string(), term.clone()))),
        // The Tcl's loop leaves `diode_mterm` unset: a Tcl error, not a coded one.
        [] => Err(Fail::Refused(format!("diode cell {cell} has no signal terminal"))),
        _ => Err(Fail::Error("[ERROR GRT-0073] Diode cell has more than one non power/ground port.".into())),
    }
}

/// `repair_antennas` as `GlobalRouter::repairAntennas` runs it, with the CHECKER's answers captured.
///
/// Each iteration, as `while (violations && itr < iterations)`: the check → `jumperInsertion`
/// (unless `-diode_only`) → `saveGuides` over the nets that got jumpers → the check again → unless
/// `-jumper_only`, diodes and the incremental reroute of the dirty nets, which a later iteration
/// checks alone.
#[allow(clippy::too_many_arguments)]
/// The router `repair_antennas` asks and re-routes with: FastRoute's state after its run (and its
/// total overflow), or CUGR's after its route.
enum RepairRouter<'a> {
    FastRoute(&'a mut vyges_grt::global_route::AfterRoute, i32),
    Cugr(&'a mut vyges_grt::cugr::Cugr, &'a mut vyges_grt::cugr::route::CugrGuides),
}

/// `saved_guides` is set when a `saveGuides` ran (the jumper pass, or a diode iteration) — which is
/// what writes the block's `grt_use_cugr` property in the reference, even when no guide changed.
#[allow(clippy::too_many_arguments)]
fn repair_antennas(db: &mut Db, opts: &RouteOptions, step: &Value, diode: Option<&(String, String)>, router: RepairRouter<'_>, db_guides: &BTreeMap<String, Vec<vyges_grt::Guide>>, has_access_points: bool, padding: (i32, i32), log: &mut dyn vyges_grt::log::Sink, saved_guides: &mut bool) -> Result<Vec<vyges_grt::NetGuides>, Fail> {
    let (mut fast, mut cugr) = match router {
        RepairRouter::FastRoute(s, t) => (Some((s, t)), None),
        RepairRouter::Cugr(c, g) => (None, Some((c, g))),
    };
    let jumper_only = step["jumper_only"].as_bool().unwrap_or(false);
    let diode_only = step["diode_only"].as_bool().unwrap_or(false);
    let iterations = step["iterations"].as_i64().unwrap_or(1);
    // The Tcl sets the router's allow_congestion from THIS command's flag.
    let allow_congestion = step["allow_congestion"].as_bool().unwrap_or(false);
    // No diode found: the command warns and does nothing at all (after the router is set up).
    let Some(diode) = diode else {
        log.warn("GRT", 246, "No diode with LEF class CORE ANTENNACELL found.");
        return Ok(Vec::new());
    };
    if db.mterm_antenna_diff_area(&diode.0, &diode.1) == 0.0 {
        return Err(Fail::Error(format!("[ERROR GRT-0244] Diode {}/{} ANTENNADIFFAREA is zero.", diode.0, diode.1)));
    }
    let ratio_margin = step["ratio_margin"].as_f64().unwrap_or(0.0) as f32;
    // The checker's answers: ours, or — with "violations" — the reference's, captured.
    let oracle = step["violations"].as_str().map(read_violation_blocks).transpose()?;
    if oracle.is_none() && has_access_points {
        return Err(Fail::Refused("antenna checking a database whose terminals carry access points: not modelled".into()));
    }
    // antenna_violations_ is a PtrMap: by net ID, which is the block's net order.
    let order = db.net_names();
    let mut first = match &oracle {
        Some(blocks) => blocks.first().cloned().unwrap_or_default(),
        None => check_design(db, db_guides, Some(diode), ratio_margin)?,
    };
    first.sort_by_key(|(n, ..)| order.iter().position(|m| m == n).unwrap_or(usize::MAX));
    let tech = tech_layers(db)?;
    let number_to_index: BTreeMap<i64, usize> = tech.0.iter().enumerate().map(|(i, l)| (i64::from(db.layer_get_number(&l.name)), i)).collect();
    let by_net = net_violations(db, &first, &number_to_index)?;
    // The loop's opening line (verbose), before its first check is reported.
    if opts.verbose { log.info("GRT", 6, format!("Repairing antennas, iteration {}.", 1)); }
    log.info("GRT", 12, format!("Found {} antenna violations.", by_net.len()));
    let mut saved = Vec::new();
    // hasNewViolations: every net is new on the first iteration.
    if !diode_only && !by_net.is_empty() {
        if let Some((state, total_overflow)) = fast.as_mut() {
            saved.extend(fast_route_jumpers(db, state, *total_overflow, &by_net, &tech, step, allow_congestion, 1, log, saved_guides)?);
        } else if let Some((cugr, cg)) = cugr.as_mut() {
            saved.extend(cugr_jumpers(db, cugr, cg, &by_net, &tech, step, 1, log, saved_guides)?);
        }
    }
    // antenna_violations_ as the diodes see it: the first check's when no jumper pass ran, else the
    // second check's, on the guides the jumpers left.
    let jumpers_ran = !diode_only && !by_net.is_empty();
    let mut second: Vec<Viol> = match &oracle {
        Some(blocks) => if jumpers_ran { blocks.get(1) } else { blocks.first() }.cloned().unwrap_or_default(),
        None if !jumpers_ran => first,
        None => {
            // The second check, on the guides as the jumpers left them.
            let mut after = db_guides.clone();
            for ng in &saved {
                after.insert(ng.net.clone(), ng.guides.clone());
            }
            check_design(db, &after, Some(diode), ratio_margin)?
        }
    };
    second.sort_by_key(|(n, ..)| order.iter().position(|m| m == n).unwrap_or(usize::MAX));
    // Every checkAntennaViolations call logs its count — the one after the jumpers too.
    if jumpers_ran {
        log.info("GRT", 12, format!("Found {} antenna violations.", second.iter().map(|v| &v.0).collect::<BTreeSet<_>>().len()));
    }
    // The command's `while (violations && itr < iterations)`: each pass inserts diodes for the
    // violations it holds and reroutes the dirty nets; a later pass first re-checks ONLY those
    // nets (`nets_to_repair` = the dirty nets), on the guides the previous pass saved.
    let mut checks = if jumpers_ran { 2 } else { 1 };
    let mut itr = 1;
    let mut text = String::new();
    while !second.is_empty() && !jumper_only {
        // What the router's callbacks will see move: every instance's location and orientation.
        let placed_before: BTreeMap<String, ((i32, i32), String)> = db.inst_names().into_iter().map(|i| (i.clone(), (db.inst_location(&i), db.inst_get_orient(&i)))).collect();
        let diodes = insert_diodes(db, &second, diode, padding, &mut text, log)?;
        // "Diode insertion deletes the jumpers in guides": a net given diodes loses its jumpers
        // mark (`db_net->setJumpers(false)`), so the detailed router routes it at the ordinary
        // off-guide cost again.
        for net in second.iter().filter(|v| v.3 > 0).map(|v| v.0.clone()).collect::<BTreeSet<String>>() {
            db.net_set_jumpers(&net, false).map_err(err)?;
        }
        let gates: Vec<String> = second.iter().flat_map(|v| v.2.iter().map(|g| g.rsplit_once('/').map_or(g.clone(), |p| p.0.to_string()))).collect();
        let legalized = legalize_placed_cells(db, padding, &diodes, &gates, &mut text, log);
        if let Some(path) = step["diode_trace"].as_str() {
            std::fs::write(path, &text).map_err(at(path))?;
        }
        legalized?;
        log.info("GRT", 15, format!("Inserted {} diodes.", diodes.len()));
        // dirty_nets_ (a PtrSet: dbNet order) — the nets given diodes (addDirtyNet, and the diode's
        // inDbITermPostConnect), and every net on an instance the legalization moved or flipped
        // (inDbPostMoveInst; updateDbInstLocations writes only what changed). Special nets and
        // nets the router does not know are never added.
        let mut dirty: BTreeSet<String> = second.iter().filter(|v| v.3 > 0).map(|v| v.0.clone()).collect();
        for (inst, before) in &placed_before {
            if (db.inst_location(inst), db.inst_get_orient(inst)) != *before {
                for (term, _) in db.master_mterms(&db.inst_get_master(inst)).map_err(err)? {
                    let net = db.iterm_get_net(inst, &term);
                    if !net.is_empty() && !db.net_is_special(&net) {
                        dirty.insert(net);
                    }
                }
            }
        }
        // addDirtyNet ignores a net the global router does not hold.
        let known: BTreeSet<String> = match (&fast, &cugr) {
            (Some((state, _)), _) => state.router_nets.iter().map(|n| n.name.clone()).collect(),
            (None, Some((_, cg))) => cg.pins.keys().cloned().collect(),
            (None, None) => BTreeSet::new(),
        };
        let mut nets_to_repair: Vec<String> = order.iter().filter(|n| dirty.contains(*n) && known.contains(*n)).cloned().collect();
        if let Some((c, cg)) = cugr.as_mut() {
            // IncrementalGRoute::updateRoutes → updateDirtyRoutesCugr.
            let branches = |x: &[i32], y: &[i32], d: usize, a: f32| stt(x, y, d, a).branch.iter().map(|b| (b.x, b.y, b.n)).collect::<Vec<_>>();
            let mut trace = vyges_grt::dbg::cugr_out().ok_or(()).ok().map(|_| Vec::new());
            let res = vyges_grt::cugr::route::update_dirty_routes_cugr(db, opts, c, cg, &nets_to_repair, &|_: &str| None, &branches, log, trace.as_mut());
            if let (Ok(path), Some(t)) = (vyges_grt::dbg::cugr_out().ok_or(()), &trace) {
                let mut f = std::fs::OpenOptions::new().create(true).append(true).open(&path).map_err(at(&path))?;
                std::io::Write::write_all(&mut f, (t.join("\n") + "\n").as_bytes()).map_err(err)?;
            }
            let (rerouted_guides, moved) = res.map_err(|e| classify(e.to_string()))?;
            saved.extend(rerouted_guides);
            // The relief also moved clean nets: check them again too.
            vyges_grt::repair_antennas::add_moved_nets(&mut nets_to_repair, moved);
            // The IncrementalGRoute scope ends: reportIncrementalCongestion.
            vyges_grt::cugr::report_incremental_congestion(c, log);
            if let Some(path) = step["diode_trace"].as_str() {
                std::fs::write(path, &text).map_err(at(path))?;
            }
            if itr >= iterations {
                break;
            }
            itr += 1;
            if opts.verbose { log.info("GRT", 6, format!("Repairing antennas, iteration {}.", itr)); }
            second = match &oracle {
                Some(blocks) => blocks.get(checks).cloned().unwrap_or_default(),
                None => {
                    let mut after = db_guides.clone();
                    for ng in &saved {
                        after.insert(ng.net.clone(), ng.guides.clone());
                    }
                    check_design(db, &after, Some(diode), ratio_margin)?
                }
            };
            checks += 1;
            second = vyges_grt::repair_antennas::recheck_scope(second, |v| &v.0, &nets_to_repair, &order);
            log.info("GRT", 12, format!("Found {} antenna violations.", second.iter().map(|v| &v.0).collect::<BTreeSet<_>>().len()));
            // Violations left: the jumper pass again, as under FastRoute below — CUGR asked, each
            // jumpered route re-adopted, its guides saved, the dirty nets checked again.
            if !second.is_empty() && !diode_only {
                let by_net = net_violations(db, &second, &number_to_index)?;
                saved.extend(cugr_jumpers(db, c, cg, &by_net, &tech, step, itr as usize, log, saved_guides)?);
                second = match &oracle {
                    Some(blocks) => blocks.get(checks).cloned().unwrap_or_default(),
                    None => {
                        let mut after = db_guides.clone();
                        for ng in &saved {
                            after.insert(ng.net.clone(), ng.guides.clone());
                        }
                        check_design(db, &after, Some(diode), ratio_margin)?
                    }
                };
                checks += 1;
                second = vyges_grt::repair_antennas::recheck_scope(second, |v| &v.0, &nets_to_repair, &order);
                log.info("GRT", 12, format!("Found {} antenna violations.", second.iter().map(|v| &v.0).collect::<BTreeSet<_>>().len()));
            }
            continue;
        }
        let Some((state, total_overflow)) = fast.as_mut() else { return Err(Fail::Refused("no router state".into())) };
        let (state, total_overflow): (&mut vyges_grt::global_route::AfterRoute, i32) = (state, *total_overflow);
        // IncrementalGRoute::updateRoutes → updateDirtyRoutesFastRoute, with this command's
        // allow_congestion.
        let mut ropts = opts.clone();
        ropts.allow_congestion = allow_congestion;
        let mut incr_text = String::new();
        let mut obs = |tag: &str, a: &vyges_grt::global_route::AfterRoute| {
            if step["incr_trace"].is_string() {
                incr_text.push_str(&vyges_grt::global_route::router_state_text(tag, a).unwrap_or_default());
            }
        };
        let rerouted = vyges_grt::global_route::update_dirty_routes_fast_route_logged(db, &ropts, state, &nets_to_repair, &stt, &flutes, &mut obs, false, None, log);
        if let Some(path) = step["incr_trace"].as_str() {
            std::fs::write(path, &incr_text).map_err(at(path))?;
        }
        let rerouted = rerouted.map_err(|e| Fail::Refused(e.to_string()))?;
        for n in &rerouted {
            text.push_str(&format!("VYGD|dirty|{n}\n"));
        }
        for n in &rerouted {
            let r = state.net_routes.iter().find(|r| &r.name == n).ok_or_else(|| err(format!("net {n} has no route")))?;
            for (i, g) in r.segments.iter().enumerate() {
                text.push_str(&format!("VYGD|route|{n}|{i}|{},{},{}|{},{},{}\n", g.init_x, g.init_y, g.init_layer, g.final_x, g.final_y, g.final_layer));
            }
        }
        if let Some(path) = step["diode_trace"].as_str() {
            std::fs::write(path, &text).map_err(at(path))?;
        }
        // saveGuides(nets_to_repair): every dirty net, re-routed or not.
        let mut sopts = state.save_options;
        sopts.guide_is_congested = total_overflow > 0 && !allow_congestion;
        let modified: Vec<vyges_grt::NetRoute> = nets_to_repair.iter().filter_map(|n| state.net_routes.iter().find(|r| &r.name == n).cloned()).collect();
        *saved_guides = true;
        saved.extend(vyges_grt::save_guides(&modified, &state.jumper_grid.grid, &sopts).map_err(|e| err(format!("{e:?}")))?);
        if itr >= iterations {
            break;
        }
        // The next pass opens with its check — over the dirty nets only, on the guides just saved —
        // and the loop ends when it finds nothing: `while (violations && itr < iterations)`. Only a
        // violation left over is a second repair. ⛔ Refusing on `iterations > 1` alone refused the
        // open flow's `-iterations 3` on a design the reference finishes in one pass (rv_plic_lite:
        // 35 → 7 jumpers → 29 → 31 diodes → "Found 0 antenna violations.").
        itr += 1;
        if opts.verbose { log.info("GRT", 6, format!("Repairing antennas, iteration {}.", itr)); }
        second = match &oracle {
            Some(blocks) => blocks.get(checks).cloned().unwrap_or_default(),
            None => {
                let mut after = db_guides.clone();
                for ng in &saved {
                    after.insert(ng.net.clone(), ng.guides.clone());
                }
                check_design(db, &after, Some(diode), ratio_margin)?
            }
        };
        checks += 1;
        second = vyges_grt::repair_antennas::recheck_scope(second, |v| &v.0, &nets_to_repair, &order);
        log.info("GRT", 12, format!("Found {} antenna violations.", second.iter().map(|v| &v.0).collect::<BTreeSet<_>>().len()));
        // Violations left: this pass runs as the first did — jumpers on every violating net (the
        // loop clears the violations before each check, so `hasNewViolations` holds whenever any
        // are found), their guides saved, and the same nets checked again for the diodes.
        if !second.is_empty() && !diode_only {
            let by_net = net_violations(db, &second, &number_to_index)?;
            saved.extend(fast_route_jumpers(db, state, total_overflow, &by_net, &tech, step, allow_congestion, itr as usize, log, saved_guides)?);
            second = match &oracle {
                Some(blocks) => blocks.get(checks).cloned().unwrap_or_default(),
                None => {
                    let mut after = db_guides.clone();
                    for ng in &saved {
                        after.insert(ng.net.clone(), ng.guides.clone());
                    }
                    check_design(db, &after, Some(diode), ratio_margin)?
                }
            };
            checks += 1;
            second = vyges_grt::repair_antennas::recheck_scope(second, |v| &v.0, &nets_to_repair, &order);
            log.info("GRT", 12, format!("Found {} antenna violations.", second.iter().map(|v| &v.0).collect::<BTreeSet<_>>().len()));
        }
    }
    // -jumper_only: no diodes, so `nets_to_repair` is never narrowed to the dirty nets — each later
    // iteration checks EVERY net (on the guides saved so far) and, finding any violation, runs the
    // jumper pass again and checks again. Every net counts as new to it: the violations are cleared
    // after each jumper pass and at the end of each iteration, so the check that opens one has no
    // `last_nets` to compare with.
    if jumper_only {
        while !second.is_empty() && itr < iterations {
            itr += 1;
            if opts.verbose { log.info("GRT", 6, format!("Repairing antennas, iteration {}.", itr)); }
            for pass_check in 0..2 {
                second = match &oracle {
                    Some(blocks) => blocks.get(checks).cloned().unwrap_or_default(),
                    None => {
                        let mut after = db_guides.clone();
                        for ng in &saved {
                            after.insert(ng.net.clone(), ng.guides.clone());
                        }
                        check_design(db, &after, Some(diode), ratio_margin)?
                    }
                };
                checks += 1;
                second.sort_by_key(|(n, ..)| order.iter().position(|m| m == n).unwrap_or(usize::MAX));
                log.info("GRT", 12, format!("Found {} antenna violations.", second.iter().map(|v| &v.0).collect::<BTreeSet<_>>().len()));
                if pass_check == 1 || second.is_empty() || diode_only {
                    break;
                }
                let by_net = net_violations(db, &second, &number_to_index)?;
                match (fast.as_mut(), cugr.as_mut()) {
                    (Some((state, total_overflow)), _) => saved.extend(fast_route_jumpers(db, state, *total_overflow, &by_net, &tech, step, allow_congestion, itr as usize, log, saved_guides)?),
                    (None, Some((c, cg))) => saved.extend(cugr_jumpers(db, c, cg, &by_net, &tech, step, itr as usize, log, saved_guides)?),
                    (None, None) => return Err(Fail::Refused("no router state".into())),
                }
            }
        }
    }
    Ok(saved)
}

/// `antenna_violations_` as jumper insertion reads it: per net (in the order given), each violation's
/// routing level and its gates with their instance boxes and pin shapes.
fn net_violations(db: &Db, viols: &[Viol], number_to_index: &BTreeMap<i64, usize>) -> Result<Vec<vyges_grt::repair_antennas::NetViolations>, Fail> {
    use vyges_grt::repair_antennas::{AntViolation, GatePin, NetViolations};
    let mut by_net: Vec<NetViolations> = Vec::new();
    for (net, level, gates, _) in viols.iter().cloned() {
        let mut pins = Vec::new();
        for g in gates {
            let (inst, pin) = g.rsplit_once('/').ok_or_else(|| err(format!("gate {g}: expected <inst>/<pin>")))?;
            let master = db.inst_master(inst);
            if db.master_get_type(&master).map_err(err)?.starts_with("BLOCK") {
                return Err(Fail::Refused(format!("gate {g} is on a block: getInstRect's pin-box rule is not modelled")));
            }
            let b = db.inst_bbox(inst).map_err(err)?;
            let pin_boxes = db
                .iterm_pin_boxes(inst, pin)
                .into_iter()
                .map(|w| Ok((*number_to_index.get(&w.layer).ok_or_else(|| err(format!("layer number {}", w.layer)))?, vyges_grt::Rect::new(w.x0, w.y0, w.x1, w.y1))))
                .collect::<Result<Vec<_>, Fail>>()?;
            pins.push(GatePin { name: g.clone(), inst_rect: vyges_grt::Rect::new(b[0], b[1], b[2], b[3]), pin_boxes });
        }
        let v = AntViolation { routing_level: level, gates: pins };
        match by_net.last_mut() {
            Some(nv) if nv.net == net => nv.violations.push(v),
            _ => by_net.push(NetViolations { net, violations: vec![v] }),
        }
    }
    Ok(by_net)
}

/// `RepairAntennas::jumperInsertion` under FastRoute, then `saveGuides(nets_with_jumpers)`: the
/// jumpered nets' guides, with the congestion mark as the command left it. Pass `pass` of the
/// command's loop — every pass that finds violations runs it (`hasNewViolations` reads the nets of
/// the last check, and the loop clears them before each check: on every pass, every net is new).
#[allow(clippy::too_many_arguments)]
fn fast_route_jumpers(db: &mut Db, state: &mut vyges_grt::global_route::AfterRoute, total_overflow: i32, by_net: &[vyges_grt::repair_antennas::NetViolations], tech: &vyges_grt::repair_antennas::TechLayers, step: &Value, allow_congestion: bool, pass: usize, log: &mut dyn vyges_grt::log::Sink, saved_guides: &mut bool) -> Result<Vec<vyges_grt::NetGuides>, Fail> {
    use vyges_grt::repair_antennas::{jumper_insertion, FastRouteJumpers, JumperInputs};
    let g3 = state.final_3d.as_mut().ok_or_else(|| Fail::Refused("jumper insertion without the router's 3D edges".into()))?;
    let mut routes: BTreeMap<String, Vec<vyges_grt::GSegment>> = state.net_routes.iter().map(|n| (n.name.clone(), n.segments.clone())).collect();
    let inp = JumperInputs { tech, grid: state.jumper_grid, max_routing_layer: state.max_routing_layer };
    let ids: BTreeMap<String, usize> = state.router_nets.iter().enumerate().map(|(k, n)| (n.name.clone(), k)).collect();
    let mut router = FastRouteJumpers { g3, grid: state.jumper_grid, layer_edge_cost: &state.layer_edge_cost, trees: &mut state.final_state, ids: &ids };
    let mut trace = step["trace"].as_str().map(|_| Vec::new());
    let res = jumper_insertion(by_net, &mut routes, &inp, &mut router, trace.as_mut()).map_err(Fail::Refused)?;
    if let (Some(p), Some(t)) = (step["trace"].as_str(), &trace) {
        // A later pass's jumpers follow the first's in the same trace.
        let lines: String = t.iter().map(|l| format!("VYGJ|{l}\n")).collect();
        let mut f = std::fs::OpenOptions::new().create(true).write(true).append(pass > 1).truncate(pass == 1).open(p).map_err(at(p))?;
        std::io::Write::write_all(&mut f, lines.as_bytes()).map_err(at(p))?;
    }
    log.info("GRT", 302, format!("Inserted {} jumpers for {} nets.", res.total_jumpers, res.net_with_jumpers));
    // saveGuides(nets_with_jumpers), with the congestion mark as the command left it.
    let mut opts = state.save_options;
    opts.guide_is_congested = total_overflow > 0 && !allow_congestion;
    let mut modified = Vec::new();
    // addJumperOnSegments > 0 → `db_net->setJumpers(true)`: the detailed router reads it
    // (`hasJumpers`) and routes the net at ten times the off-guide cost.
    for name in &res.modified_nets {
        db.net_set_jumpers(name, true).map_err(err)?;
    }
    for name in &res.modified_nets {
        let nr = state.net_routes.iter_mut().find(|n| &n.name == name).ok_or_else(|| err(format!("net {name} has no route")))?;
        nr.segments = routes[name].clone();
        modified.push(nr.clone());
    }
    *saved_guides = true;
    vyges_grt::save_guides(&modified, &state.jumper_grid.grid, &opts).map_err(|e| err(format!("{e:?}")))
}

/// The jumper pass under CUGR: it asks CUGR (`hasAvailableResources`, `hasJumperResources`) and
/// re-adopts each jumpered route into it (`restoreNetRoute`); `routes_` persists. `pass` > 1 (a
/// later iteration's pass) appends to the jumper trace, as `fast_route_jumpers` does.
#[allow(clippy::too_many_arguments)]
fn cugr_jumpers(db: &mut Db, cugr: &mut vyges_grt::cugr::Cugr, cg: &mut vyges_grt::cugr::route::CugrGuides, by_net: &[vyges_grt::repair_antennas::NetViolations], tech: &vyges_grt::repair_antennas::TechLayers, step: &Value, pass: usize, log: &mut dyn vyges_grt::log::Sink, saved_guides: &mut bool) -> Result<Vec<vyges_grt::NetGuides>, Fail> {
    use vyges_grt::repair_antennas::{jumper_insertion, JumperInputs};
    let inp = JumperInputs { tech, grid: cg.jumper_grid, max_routing_layer: cg.max_routing_layer };
    let index = cugr.nets.iter().enumerate().map(|(k, n)| (n.name.clone(), k)).collect();
    let mut router = vyges_grt::cugr::jumpers::CugrJumpers { cugr, grid: cg.jumper_grid, index, restores: Vec::new(), commits: Vec::new(), unmodelled: None };
    let mut trace = step["trace"].as_str().map(|_| Vec::new());
    let res = jumper_insertion(by_net, &mut cg.routes, &inp, &mut router, trace.as_mut()).map_err(Fail::Refused)?;
    if let Some(u) = router.unmodelled.take() {
        return Err(Fail::Refused(u));
    }
    if let (Some(p), Some(t)) = (step["trace"].as_str(), &trace) {
        let lines: String = t.iter().map(|l| format!("VYGJ|{l}\n")).collect();
        let mut f = std::fs::OpenOptions::new().create(true).write(true).append(pass > 1).truncate(pass == 1).open(p).map_err(at(p))?;
        std::io::Write::write_all(&mut f, lines.as_bytes()).map_err(at(p))?;
    }
    if let Ok(path) = vyges_grt::dbg::cugr_out().ok_or(()) {
        let crit = |net: &str| router.index.get(net).map_or(0.0, |&k| router.cugr.nets[k].criticality);
        let lines: String = router
            .restores
            .iter()
            .map(|(net, r)| vyges_grt::cugr::trace::carry_restore(net, r, crit(net)).map_or_else(String::new, |l| l + "\n") + &vyges_grt::cugr::trace::restore(net, r) + "\n")
            .collect();
        let mut f = std::fs::OpenOptions::new().create(true).append(true).open(&path).map_err(at(&path))?;
        std::io::Write::write_all(&mut f, lines.as_bytes()).map_err(err)?;
    }
    log.info("GRT", 302, format!("Inserted {} jumpers for {} nets.", res.total_jumpers, res.net_with_jumpers));
    // saveGuides(nets_with_jumpers): a CUGR guide is never marked congested.
    let mut modified = Vec::new();
    // addJumperOnSegments > 0 → `db_net->setJumpers(true)`: the detailed router reads it
    // (`hasJumpers`) and routes the net at ten times the off-guide cost.
    for name in &res.modified_nets {
        db.net_set_jumpers(name, true).map_err(err)?;
    }
    for name in &res.modified_nets {
        let nr = cg.net_routes.iter_mut().find(|n| &n.name == name).ok_or_else(|| err(format!("net {name} has no route")))?;
        nr.segments = cg.routes[name].clone();
        modified.push(nr.clone());
    }
    *saved_guides = true;
    vyges_grt::save_guides(&modified, &cg.jumper_grid.grid, &cg.save).map_err(|e| err(format!("{e:?}")))
}

/// `RepairAntennas::repairAntennas` up to `legalizePlacedCells`: the violating gates made FIRM, the
/// fixed instances and hard blockages collected, then per violation, per gate, per diode needed, a
/// diode created beside the gate (`insertDiode`), placed, marked, connected — and itself added to
/// the fixed set the next one avoids.
fn insert_diodes(db: &mut Db, violations: &[Viol], diode: &(String, String), padding: (i32, i32), text: &mut String, log: &mut dyn vyges_grt::log::Sink) -> Result<Vec<String>, Fail> {
    use vyges_grt::repair_antennas::{place_diode, DiodeFloor, DiodeGate, DiodeRow};
    let r = |v: &[i32]| vyges_grt::Rect { x_min: v[0], y_min: v[1], x_max: v[2], y_max: v[3] };
    let (diode_master, diode_term) = (diode.0.clone(), diode.1.clone());
    let mut rows = Vec::new();
    let mut site_width = -1;
    for i in 0..db.num_rows().map_err(err)? {
        let Some((bbox, site, orient)) = db.nth_row(i).map_err(err)? else { continue };
        if db.site_get_class(&site).map_err(err)? != "PAD" {
            let w = db.site_get_width(&site);
            if site_width == -1 {
                site_width = w;
            } else if site_width != w {
                log.warn("GRT", 27, "Design has rows with different site widths.");
            }
        }
        rows.push(DiodeRow { bbox: r(&bbox), orient });
    }
    let floor = DiodeFloor {
        rows,
        core: vyges_grt::Rect { x_min: db.block_get_core_area_x_min(), y_min: db.block_get_core_area_y_min(), x_max: db.block_get_core_area_x_max(), y_max: db.block_get_core_area_y_max() },
        site_width,
        pad_left: padding.0,
        pad_right: padding.1,
        diode_width: db.master_get_width(&diode_master) as i32,
        diode_height: db.master_get_height(&diode_master) as i32,
    };
    let is_block = |db: &Db, inst: &str| -> Result<bool, Fail> { Ok(db.master_get_type(&db.inst_master(inst)).map_err(err)?.starts_with("BLOCK")) };
    // setDiodesAndGatesPlacementStatus(FIRM)
    for (_, _, gates, _) in violations {
        for g in gates {
            let inst = g.rsplit_once('/').map(|p| p.0).unwrap_or(g);
            if !is_block(db, inst)? {
                db.inst_set_placement_status(inst, "FIRM").map_err(err)?;
            }
        }
    }
    // getFixedInstances, getPlacementBlockages
    let mut fixed = Vec::new();
    for inst in db.inst_names() {
        let st = db.inst_get_placement_status(&inst);
        if st == "FIRM" || st == "LOCKED" {
            fixed.push(r(&db.inst_bbox(&inst).map_err(err)?));
        }
    }
    for (i, b) in db.blockage_boxes().map_err(err)?.into_iter().enumerate() {
        if !db.blockage_is_soft(i) {
            fixed.push(vyges_grt::Rect { x_min: b.0, y_min: b.1, x_max: b.2, y_max: b.3 });
        }
    }
    let mut diodes_made = Vec::new();
    for (i, f) in fixed.iter().enumerate() {
        text.push_str(&format!("VYGD|fixed|{i}|{},{},{},{}\n", f.x_min, f.y_min, f.x_max, f.y_max));
    }
    let mut index = 1;
    let names: std::collections::BTreeSet<String> = db.inst_names().into_iter().collect();
    while names.contains(&format!("ANTENNA_{index}")) {
        index += 1;
    }
    let mut failures = false;
    let tech = tech_layers(db)?;
    let dirs: BTreeMap<String, String> = db.layers_with_direction().map_err(err)?.into_iter().collect();
    for (net, level, gates, diodes) in violations {
        if *diodes <= 0 {
            failures = true;
            continue;
        }
        let layer = tech.find_routing_layer(*level).ok_or_else(|| Fail::Refused(format!("a violation on routing level {level}: the reference dereferences a null layer")))?;
        let place_vertically = dirs.get(&tech.0[layer].name).is_some_and(|d| d == "VERTICAL");
        for g in gates {
            let inst = g.rsplit_once('/').map(|p| p.0).unwrap_or(g);
            let master = db.inst_master(inst);
            let ty = db.master_get_type(&master).map_err(err)?;
            if ty.starts_with("BLOCK") {
                return Err(Fail::Refused(format!("gate {g} is on a block: getInstRect's pin-box rule is not modelled")));
            }
            let gate = DiodeGate { rect: r(&db.inst_bbox(inst).map_err(err)?), orient: db.inst_get_orient(inst), block_or_pad: ty.starts_with("PAD"), is_block: false };
            for _ in 0..*diodes {
                let name = format!("ANTENNA_{index}");
                index += 1;
                let p = place_diode(&gate, place_vertically, &floor, &fixed);
                db.create_inst(&diode_master, &name).map_err(err)?;
                db.set_inst_orient(&name, &p.orient).map_err(err)?;
                db.set_inst_location(&name, p.x, p.y).map_err(err)?;
                db.inst_set_placement_status(&name, p.status).map_err(err)?;
                db.connect(&name, &diode_term, net).map_err(err)?;
                fixed.push(r(&db.inst_bbox(&name).map_err(err)?));
                diodes_made.push(name.clone());
                for (k, (x, y, o, legal)) in p.tries.iter().enumerate() {
                    text.push_str(&format!("VYGD|try|{name}|{g}|{k}|{x},{y}|{o}|legal={}\n", i32::from(*legal)));
                }
                text.push_str(&format!("VYGD|pad|{name}|{}|{}\n", padding.0, padding.1));
                text.push_str(&format!(
                    "VYGD|diode|{name}|{diode_master}|{},{}|{}|legal={}|inrow={}|status={}|net={net}|gate={g}\n",
                    p.x, p.y, p.orient, i32::from(p.legal), i32::from(p.in_row), p.status
                ));
            }
        }
    }
    if failures {
        log.warn("GRT", 243, "Unable to repair antennas on net with diodes.");
    }
    Ok(diodes_made)
}

/// Every instance as the stage-4 trace prints it: `VYGD|inst|<tag>|<name>|<x>,<y>|<orient>|<status>`.
fn dump_insts(db: &Db, tag: &str, text: &mut String) {
    for inst in db.inst_names() {
        let (x, y) = db.inst_location(&inst);
        text.push_str(&format!("VYGD|inst|{tag}|{inst}|{x},{y}|{}|{}\n", db.inst_get_orient(&inst), db.inst_get_placement_status(&inst)));
    }
}

/// `legalizePlacedCells`: `opendp_->detailedPlacement(0, 0, "")` — the negotiation legalizer at its
/// default tunables, with the padding in force — written back as `updateDbInstLocations` does
/// (orientation, then location, each only where it changed; status untouched), and then the
/// diodes and the gates they protect back to PLACED.
///
/// The lines are `detailedPlacementQuiet`'s: DPL-37 when the design holds fillers, the
/// legalizer's lines that are NOT quiet-gated (a stall's DPL-700/702 and the recovery count),
/// then DPL-501 — the one-line summary standing in for the analysis — and DPL-500.
fn legalize_placed_cells(db: &mut Db, padding: (i32, i32), diodes: &[String], gates: &[String], text: &mut String, log: &mut dyn vyges_grt::log::Sink) -> Result<(), Fail> {
    let started = std::time::Instant::now();
    dump_insts(db, "pre", text);
    let network = vyges_dpl::network::network_insts(db);
    if vyges_dpl::report::has_fillers(db, &network) {
        log.warn("DPL", 37, "Use remove_fillers before detailed placement.");
    }
    let hpwl_before = vyges_dpl::report::odb_hpwl(db);
    let pad = vyges_dpl::negotiate::Padding { global: padding, ..Default::default() };
    let res = vyges_dpl::negotiate::legalize_padded(db, vyges_dpl::negotiate::Options::default(), &pad).map_err(|e| Fail::Error(format!("detailed placement: {e}")))?;
    for l in res.log.iter().filter(|l| !l.quiet) {
        match (l.code, l.level) {
            (0, _) => log.report(l.text.clone()),
            (c, "WARNING") => log.warn("DPL", c, l.text.clone()),
            (c, _) => log.info("DPL", c, l.text.clone()),
        }
    }
    if !res.failures.is_empty() {
        return Err(Fail::Error(format!("DPL-0036: Detailed placement failed on {} instances", res.failures.len())));
    }
    let mut disps = Vec::with_capacity(res.placed.len());
    for p in &res.placed {
        if let Some(orient) = &p.orient {
            if db.inst_get_orient(&p.name) != *orient {
                db.set_inst_orient(&p.name, orient).map_err(err)?;
            }
        }
        // findDisplacementStats reads the "initial" location AFTER the legalizer set the row's
        // orientation (setOrient keeps the origin: a flipped cell's box has moved by its height)
        // and before the location is written — as vyges-dpl's detailed-placement measures it.
        let (x0, y0) = db.inst_location(&p.name);
        disps.push((i64::from(p.x) - i64::from(x0)).abs() + (i64::from(p.y) - i64::from(y0)).abs());
        if db.inst_location(&p.name) != (p.x, p.y) {
            db.set_inst_location(&p.name, p.x, p.y).map_err(err)?;
        }
    }
    // A swept macro the write-back discards still counts: its node holds the negotiated spot.
    for (name, x, y) in &res.discarded {
        let (x0, y0) = db.inst_location(name);
        disps.push((i64::from(*x) - i64::from(x0)).abs() + (i64::from(*y) - i64::from(y0)).abs());
    }
    dump_insts(db, "post", text);
    let disp = vyges_dpl::report::displacement(disps, network.len());
    log.info("DPL", 501, vyges_dpl::report::legalization_summary(res.total_moves, disp, hpwl_before,
                                                                 vyges_dpl::report::odb_hpwl(db), i64::from(db.dbu_per_micron())));
    log.info("DPL", 500, format!("Runtime: {:.2}s", started.elapsed().as_secs_f64()));
    // setDiodesAndGatesPlacementStatus(PLACED)
    for g in gates {
        if !db.master_get_type(&db.inst_master(g)).map_err(err)?.starts_with("BLOCK") {
            db.inst_set_placement_status(g, "PLACED").map_err(err)?;
        }
    }
    for d in diodes {
        db.inst_set_placement_status(d, "PLACED").map_err(err)?;
    }
    Ok(())
}

/// `create_ndr` (odb.tcl): the block rule, then `set_ndr_rules` for `-spacing` and `-width` (in that
/// order), then every ROUTING layer whose rule has no width yet gets `*1` — the layer's own width
/// (ODB-1003). Values are a single value for every routing layer, or `layer value` pairs where a
/// layer may be a `first:last` range walked in the technology's layer order. A value is microns
/// (`microns_to_dbu`: `std::round`) or `*N`: N times the layer's own spacing or width.
/// ⬜ `-via` (`addUseVia`) is not modelled: the router never reads it.
fn create_ndr(db: &mut Db, name: &str, spacing: &[String], width: &[String], log: &mut dyn vyges_grt::log::Sink) -> Result<(), Fail> {
    if !db.ndr_create(name).map_err(err)? {
        return Err(Fail::Error(format!("[ERROR ODB-1005] NonDefaultRule {name} already exists")));
    }
    let routing: Vec<String> = db.tech_get_layers().into_iter().filter(|l| db.layer_get_type(l).is_ok_and(|t| t == "ROUTING")).collect();
    let dbu = f64::from(db.tech_get_db_units_per_micron());
    // set_ndr_layer_rule
    let set_one = |db: &mut Db, layer: &str, input: &str, is_spacing: bool, log: &mut dyn vyges_grt::log::Sink| -> Result<(), Fail> {
        if !db.tech_get_layers().iter().any(|l| l == layer) {
            log.warn("ODB", 1000, format!("Layer {layer} not found, skipping NDR for this layer"));
            return Ok(());
        }
        if db.layer_get_type(layer).map_err(err)? != "ROUTING" {
            return Ok(());
        }
        let input = input.trim();
        let value = if let Ok(um) = input.parse::<f64>() {
            (um * dbu).round() as i32
        } else if let Some(n) = input.strip_prefix('*') {
            // `expr N * [$layer getWidth]`: an integer N stays integer; a real one would reach
            // `setWidth(int)` as a double, which the binding rejects.
            let n: i32 = n.trim().parse().map_err(|_| Fail::Refused(format!("create_ndr: a non-integer multiplier {input}")))?;
            n * if is_spacing { db.layer_get_spacing(layer) } else { db.layer_get_width(layer) as i32 }
        } else {
            log.warn("ODB", 1009, "Invalid input in create_ndr cmd");
            return Ok(());
        };
        let ok = if is_spacing { db.ndr_set_layer_spacing(name, layer, value) } else { db.ndr_set_layer_width(name, layer, value) };
        ok.map_err(err)?;
        Ok(())
    };
    // set_ndr_rules
    let set_rules = |db: &mut Db, values: &[String], is_spacing: bool, log: &mut dyn vyges_grt::log::Sink| -> Result<(), Fail> {
        if values.len() == 1 {
            for l in &routing {
                set_one(db, l, &values[0], is_spacing, log)?;
            }
            return Ok(());
        }
        if values.len() % 2 == 1 {
            return Err(Fail::Error(format!("[ERROR ODB-{}] values are malformed", if is_spacing { 1006 } else { 1007 })));
        }
        for pair in values.chunks(2) {
            let (layers, value) = (&pair[0], &pair[1]);
            match layers.split_once(':') {
                None => set_one(db, layers, value, is_spacing, log)?,
                Some((first, last)) => {
                    let (mut found_first, mut found_last) = (false, false);
                    for l in &routing {
                        if !found_first {
                            if l == first {
                                found_first = true;
                            } else {
                                continue;
                            }
                        }
                        set_one(db, l, value, is_spacing, log)?;
                        if l == last {
                            found_last = true;
                            break;
                        }
                    }
                    if !found_first {
                        log.warn("ODB", 1001, format!("Layer {first} not found"));
                    }
                    if !found_last {
                        log.warn("ODB", 1002, format!("Layer {last} not found"));
                    }
                }
            }
        }
        Ok(())
    };
    if !spacing.is_empty() {
        set_rules(db, spacing, true, log)?;
    }
    if !width.is_empty() {
        set_rules(db, width, false, log)?;
    }
    // "inintialize layers": a routing layer with no rule, or a rule of width 0, gets `*1`.
    let rules = db.ndr_layer_rules(name).map_err(err)?;
    for l in &routing {
        if rules.iter().any(|(rl, w, _)| rl == l && *w != 0) {
            continue;
        }
        let w = db.layer_get_width(l);
        log.warn("ODB", 1003, format!("({l}) layer's width from ({name}) NDR is not defined. Using the default value {}", f64::from(w) / dbu));
        set_one(db, l, "*1", false, log)?;
    }
    Ok(())
}

fn run(job: &Value) -> Result<Value, Fail> {
    let mut db = Db::new();
    // A design from a database may carry pin access points; one from DEF carries none.
    let from_db = job["db"].is_string();
    for lef in job["lefs"].as_array().map(Vec::as_slice).unwrap_or(&[]) {
        let lef = lef.as_str().ok_or_else(|| err("a LEF path"))?;
        db.read_lef(lef).map_err(at(lef))?;
    }
    if let Some(def) = job["def"].as_str() {
        db.read_def(def, "default").map_err(at(def))?;
    } else if let Some(odb) = job["db"].as_str() {
        let _timed = vyges_grt::dbg::stage("read_db");
        db = Db::open(odb).map_err(at(odb))?;
    }
    // ⛔ A database may carry pin access points, which grt's pin positions and the antenna checker
    // read and which are not modelled — refused wherever they would be read, but only when present.
    let has_access_points = from_db && db.block_access_point_count().map_err(err)? > 0;
    let mut opts = RouteOptions::new();
    // The router's parasitics are read only by a write_parasitics or write_spef step; with none
    // in the job they are not estimated (the reference's global_route estimates nothing after
    // the run).
    opts.keep_parasitics = job["steps"].as_array().is_some_and(|s| s.iter().any(|st| matches!(st["cmd"].as_str(), Some("write_parasitics" | "write_spef"))));
    // The libraries' texts, for the timer — parsed only once a clock with a period is defined.
    let mut liberty_texts: Vec<(String, String, Option<usize>)> = Vec::new();
    // read_sdc — the file and the constraint commands applied after it, as read so far.
    let mut sdc_read: Option<(String, String)> = None;
    // define_corners — the timer's scenes, in order; none: one scene.
    let corners: Vec<String> = job["corners"].as_array().map(|a| a.iter().filter_map(Value::as_str).map(String::from).collect()).unwrap_or_default();
    // The estimator's RC (set_layer_rc / set_wire_rc as the script sets them), for a placement
    // estimate the timer reads.
    let mut est_rc = vyges_est::rc::Rc::new();
    // read_liberty — the libraries in read order; a cell in two resolves to the first. An entry
    // `{"path": .., "corner": c}` is `read_liberty -corner c`: that scene's library only.
    for lib in job["liberty"].as_array().map(Vec::as_slice).unwrap_or(&[]) {
        let (path, corner) = match (lib.as_str(), lib["path"].as_str()) {
            (Some(p), _) => (p, None),
            (None, Some(p)) => (p, lib["corner"].as_str()),
            _ => return Err(err("a liberty path")),
        };
        let corner = match corner {
            Some(c) => Some(corners.iter().position(|x| x == c).ok_or_else(|| Fail::Refused(format!("read_liberty -corner {c}: corner not defined")))?),
            // the reference's own error (`parse_scene`): with corners every library names one
            None if !corners.is_empty() => return Err(Fail::Refused(format!("{path}: STA-0103 -scene keyword required with multi-scene analysis"))),
            None => None,
        };
        let text = if path.ends_with(".gz") {
            let mut s = String::new();
            std::io::Read::read_to_string(&mut flate2::read::MultiGzDecoder::new(std::fs::File::open(path).map_err(at(path))?), &mut s).map_err(at(path))?;
            s
        } else {
            std::fs::read_to_string(path).map_err(at(path))?
        };
        opts.liberty.get_or_insert_with(Default::default).read(&text).map_err(|e| Fail::Refused(format!("{path}: {e}")))?;
        liberty_texts.push((path.to_string(), text, corner));
    }
    // timer_trace — where the router writes each slack read its own timer computed.
    opts.timer_trace = job["timer_trace"].as_str().map(str::to_string);
    // timer_slacks — the reference timer's slacks, captured per call: `P <call> <net> <bits>` for
    // a partial-slack call (`CalculatePartialSlack`), `U <call> <net> <bits>` for an `updateSlacks`
    // call (a bare `<call> <net> <bits>` is a P line). An ORACLE: no timing is computed here.
    if let Some(path) = job["timer_slacks"].as_str() {
        let (mut partial, mut update): (Vec<BTreeMap<String, f32>>, Vec<BTreeMap<String, f32>>) = (Vec::new(), Vec::new());
        for (n, line) in std::fs::read_to_string(path).map_err(at(path))?.lines().enumerate() {
            let f: Vec<&str> = line.split_whitespace().collect();
            let bad = || err(format!("{path}:{}: expected `[P|U] <call> <net> <bits>`", n + 1));
            let (calls, k, net, bits) = match f[..] {
                ["U", k, net, bits] => (&mut update, k, net, bits),
                ["P", k, net, bits] | [k, net, bits] => (&mut partial, k, net, bits),
                _ => return Err(bad()),
            };
            let k: usize = k.parse().map_err(|_| bad())?;
            let v = f32::from_bits(u32::from_str_radix(bits, 16).map_err(|_| bad())?);
            if k > calls.len() {
                return Err(bad());
            }
            if k == calls.len() {
                calls.push(BTreeMap::new());
            }
            calls[k].insert(net.to_string(), v);
        }
        opts.captured_slacks = Some(partial);
        opts.captured_update_slacks = Some(update);
    }
    // cugr_slacks — the reference's CUGR slacks per `-use_cugr` call and per net-order sort:
    // `<call> <sort> <net> <bits>` (`<call> <net> <bits>` is sort 0). An ORACLE, like timer_slacks.
    if let Some(path) = job["cugr_slacks"].as_str() {
        let mut calls: Vec<Vec<BTreeMap<String, f32>>> = Vec::new();
        for (n, line) in std::fs::read_to_string(path).map_err(at(path))?.lines().enumerate() {
            let bad = || err(format!("{path}:{}: expected `<call> [<sort>] <net> <bits>`", n + 1));
            let f: Vec<&str> = line.split_whitespace().collect();
            // `R <call> <n> <net> <bits>`: the timer's slack at the call's n-th updateNetSlacks.
            if let ["R", k, n, net, bits] = f[..] {
                let (k, n): (usize, usize) = (k.parse().map_err(|_| bad())?, n.parse().map_err(|_| bad())?);
                let v = f32::from_bits(u32::from_str_radix(bits, 16).map_err(|_| bad())?);
                let calls = opts.cugr_raw_slacks.get_or_insert_with(Vec::new);
                while calls.len() <= k {
                    calls.push(Vec::new());
                }
                while calls[k].len() <= n {
                    calls[k].push(BTreeMap::new());
                }
                calls[k][n].insert(net.to_string(), v);
                continue;
            }
            let (k, sort, net, bits) = match f[..] {
                [k, sort, net, bits] => (k, sort.parse::<usize>().map_err(|_| bad())?, net, bits),
                [k, net, bits] => (k, 0, net, bits),
                _ => return Err(bad()),
            };
            let k: usize = k.parse().map_err(|_| bad())?;
            let v = f32::from_bits(u32::from_str_radix(bits, 16).map_err(|_| bad())?);
            while calls.len() <= k {
                calls.push(Vec::new());
            }
            while calls[k].len() <= sort {
                calls[k].push(BTreeMap::new());
            }
            calls[k][sort].insert(net.to_string(), v);
        }
        opts.cugr_slacks = Some(calls);
    }
    let mut guides: BTreeMap<String, Vec<(i32, i32, i32, i32, String)>> = BTreeMap::new();
    // A database brings its guides with it: they are what `write_guides` writes and what the antenna
    // checker reads until a command in this session replaces a net's.
    let mut db_guides_seed: BTreeMap<String, Vec<vyges_grt::Guide>> = BTreeMap::new();
    if from_db {
        for net in db.net_names() {
            let n = db.num_net_get_guides(&net);
            if n == 0 {
                continue;
            }
            let mut v = Vec::with_capacity(n);
            for k in 0..n {
                let (layer, via) = (db.guide_get_layer(&net, k), db.guide_get_via_layer(&net, k));
                let box_ = vyges_grt::Rect { x_min: db.guide_get_box_x_min(&net, k), y_min: db.guide_get_box_y_min(&net, k), x_max: db.guide_get_box_x_max(&net, k), y_max: db.guide_get_box_y_max(&net, k) };
                guides.entry(net.clone()).or_default().push((box_.x_min, box_.y_min, box_.x_max, box_.y_max, layer.clone()));
                v.push(vyges_grt::Guide {
                    layer: db.layer_get_routing_level(&layer),
                    via_layer: db.layer_get_routing_level(&via),
                    box_,
                    is_congested: db.guide_is_congested(&net, k),
                    is_jumper: db.guide_is_jumper(&net, k),
                    is_connected_to_term: db.guide_is_connected_to_term(&net, k),
                });
            }
            db_guides_seed.insert(net, v);
        }
    }
    // The same guides whole — via layer and pin flags included — for antenna checking.
    let mut db_guides: BTreeMap<String, Vec<vyges_grt::Guide>> = db_guides_seed;
    // `dbDatabase::beginEco` … `undoEco`: the guides each open level journaled, the instances it
    // moved (the database journals the moves itself), and the first edit inside it whose undo is
    // not modelled.
    let mut guide_eco = GuideEco::default();
    let mut eco_moves: Vec<Vec<String>> = Vec::new();
    let mut eco_unmodelled: Option<String> = None;
    let mut parasitics: BTreeMap<String, vyges_grt::parasitics::Network> = BTreeMap::new();
    let mut parasitic_pins: BTreeMap<String, Vec<vyges_grt::parasitics::PinGridLocation>> = BTreeMap::new();
    let mut routed_parasitics: BTreeMap<String, vyges_grt::parasitics::Network> = BTreeMap::new();
    let mut planar_routes: BTreeMap<String, Vec<vyges_grt::parasitics::Segment>> = BTreeMap::new();
    let mut snapshot_edges: BTreeMap<String, Vec<vyges_grt::global_route::SnapshotEdge>> = BTreeMap::new();
    let mut calls = Vec::new();
    // Each line also on stderr as it is written: the report keeps them, a flow's log shows them.
    let mut log = Log(vyges_events::logger::Logger::new().events("vyges-grt").stderr(true));
    // The router as a later command finds it: the last global_route's state.
    let mut after: Option<(vyges_grt::global_route::AfterRoute, i32)> = None;
    // The last global_route was CUGR's: the router state a later command reads (repair,
    // incremental) is FastRoute's here, so those commands are refused after it.
    let mut routed_by_cugr = false;
    // Each router's critical-nets percentage, a member that persists across calls.
    let mut critical_nets = vyges_grt::CriticalNetsPercentages::default();
    // The router a later command reads after a CUGR route: CUGR itself and the global router's
    // routes, pins and grid (`repairAntennas` does not re-initialize after one).
    let mut cugr_state: Option<(vyges_grt::cugr::Cugr, vyges_grt::cugr::route::CugrGuides)> = None;
    // What `write_db` writes besides the guides, as the LAST global_route left it: the gcell grid
    // (`updateDbCongestion`, per router) and the block's `grt_use_cugr` property (`saveGuides`).
    let mut gcell_grid: Option<((i32, i32, i32), (i32, i32, i32))> = None;
    let mut used_cugr: Option<bool> = None;
    let mut cugr_calls = 0usize;
    // `global_route -start_incremental` … `-end_incremental`: GlobalRouter's database callbacks are
    // registered, and the nets they marked dirty (`dirty_nets_`, by name; ordered at the end).
    let mut incremental: Option<vyges_grt::callbacks::DirtyNets> = None;
    // set_placement_padding -global: opendp's padding, in sites, left and right.
    let mut padding = (0, 0);
    for step in job["steps"].as_array().ok_or_else(|| err("steps"))? {
        // One stage per script command (the reference's entry point), the router's own nested in it.
        let _timed = vyges_grt::dbg::stage(step["cmd"].as_str().unwrap_or(""));
        if !vyges_grt::timer::keeps_timer_netlist(step["cmd"].as_str().unwrap_or("")) {
            opts.timer_netlist = None;
        }
        match step["cmd"].as_str().unwrap_or("") {
            "set_routing_layers" => {
                if let Some([lo, hi]) = step["signal"].as_array().map(Vec::as_slice) {
                    let (lo, hi) = (level(&db, lo)?, level(&db, hi)?);
                    db.block_set_min_routing_layer(lo).map_err(err)?;
                    db.block_set_max_routing_layer(hi).map_err(err)?;
                }
                if let Some([lo, hi]) = step["clock"].as_array().map(Vec::as_slice) {
                    let (lo, hi) = (level(&db, lo)?, level(&db, hi)?);
                    db.block_set_min_layer_for_clock(lo).map_err(err)?;
                    db.block_set_max_layer_for_clock(hi).map_err(err)?;
                }
            }
            "layer_adjustment" => {
                let [lo, hi] = step["layers"].as_array().map(Vec::as_slice).ok_or_else(|| err("layers"))? else { return Err(err("layers: [lo, hi]")) };
                let v = step["value"].as_f64().ok_or_else(|| err("value"))? as f32;
                for l in level(&db, lo)?..=level(&db, hi)? {
                    add_layer_adjustment(&mut db, l, v, opts.verbose, &mut log).map_err(err)?;
                }
            }
            "global_adjustment" => opts.adjustment = step["value"].as_f64().ok_or_else(|| err("value"))? as f32,
            // set_macro_extension: each macro obstruction grows by this many tiles past its layer's
            // own extension. The flows that set it route no macro design in the corpus, so at 2 on
            // a macro-free design it is carried and changes nothing (the ibex flow scores exact).
            "macro_extension" => opts.macro_extension = step["value"].as_i64().ok_or_else(|| err("value"))? as i32,
            "region_adjustment" => {
                let r: Vec<f64> = step["rect_um"].as_array().ok_or_else(|| err("rect_um"))?.iter().filter_map(Value::as_f64).collect();
                let dbu = f64::from(db.dbu_per_micron());
                let u = |v: f64| (v * dbu) as i32;
                let layer = level(&db, &step["layer"])?;
                opts.region_adjustments.push((vyges_grt::Rect { x_min: u(r[0]), y_min: u(r[1]), x_max: u(r[2]), y_max: u(r[3]) }, layer, step["value"].as_f64().unwrap_or(0.0) as f32));
            }
            // stt's set_routing_alpha: -net, else -min_fanout, else -min_hpwl, else -clock_nets, else
            // the global alpha.
            "routing_alpha" => {
                // `set_routing_alpha` checks the value before anything else (STT-1): outside
                // [0.0, 1.0], or not a number, is an error.
                let a = match step["alpha"].as_f64() {
                    Some(a) if (0.0..=1.0).contains(&a) => a as f32,
                    _ => return Err(Fail::Error("STT-0001: The alpha value must be between 0.0 and 1.0.".into())),
                };
                if let Some(nets) = step["nets"].as_array() {
                    for n in nets {
                        let n = n.as_str().ok_or_else(|| err("a net name"))?;
                        if !db.net_names().iter().any(|m| m == n) {
                            return Err(err(format!("net {n} not found")));
                        }
                        opts.net_alpha.insert(n.to_string(), a);
                    }
                } else if let Some(n) = step["min_fanout"].as_i64() {
                    opts.min_fanout_alpha = Some((n as i32, a));
                } else if let Some(um) = step["min_hpwl"].as_f64() {
                    // microns_to_dbu: std::round, half away from zero.
                    let dbu = (um * f64::from(db.tech_get_db_units_per_micron())).round() as i32;
                    opts.min_hpwl_alpha = Some((dbu, a));
                } else if step["clock_nets"].as_bool() == Some(true) {
                    // filter_clk_nets: the nets typed CLOCK in the database right now.
                    let clk: Vec<String> = db.net_names().into_iter().filter(|n| db.net_sigtype(n) == "CLOCK").collect();
                    if clk.is_empty() {
                        return Err(Fail::Error("STT-0006: Clock nets for set_routing_alpha command were not found".into()));
                    }
                    for n in clk {
                        opts.net_alpha.insert(n, a);
                    }
                } else {
                    opts.alpha = a;
                }
            }
            "nets_to_route" => {
                let names = db.net_names();
                let pats: Vec<&str> = step["patterns"].as_array().ok_or_else(|| err("patterns"))?.iter().filter_map(Value::as_str).collect();
                opts.nets_to_route = Some(pats.iter().flat_map(|p| names.iter().filter(|n| glob(p, n)).cloned().collect::<Vec<_>>()).collect());
            }
            "global_route" => {
                if let Some(k) = step.as_object().and_then(|o| o.keys().find(|k| !GLOBAL_ROUTE_FIELDS.contains(&k.as_str()))) {
                    return Err(err(format!("global_route: unknown field {k}")));
                }
                let reports = ["congestion_report_file", "route_report_file"].iter().any(|k| step[*k].is_string());
                if reports && (step["use_cugr"].as_bool() == Some(true) || step["incremental"].is_string()) {
                    return Err(Fail::Refused("a congestion report of a CUGR or incremental run is not modelled".into()));
                }
                // The estimator's RC as the script left it (CUGR's initLayerRC reads it).
                opts.est_rc = Some(vyges_grt::global_route::EstRc(est_rc.clone()));
                if cugr_ignores_fastroute_flags(step) {
                    (&mut log as &mut dyn vyges_grt::log::Sink).warn("GRT", 717, "-critical_nets_percentage, -resistance_aware and -res_aware_nets_percentage apply to FastRoute only; CUGR is timing driven whenever timing is available.");
                }
                congestion_only_check(step)?;
                if guide_eco.is_open() && !step["incremental"].is_string() {
                    eco_unmodelled.get_or_insert_with(|| "a global_route outside an incremental bracket inside an ECO".into());
                }
                opts.verbose = step["verbose"].as_bool().unwrap_or(false);
                opts.allow_congestion = step["allow_congestion"].as_bool().unwrap_or(false);
                if let Some([x, y]) = step["grid_origin"].as_array().map(Vec::as_slice) {
                    opts.grid_origin = (x.as_i64().unwrap_or(0) as i32, y.as_i64().unwrap_or(0) as i32);
                }
                if let Some(n) = step["skip_large_fanout"].as_i64() {
                    opts.skip_large_fanout = n as i32;
                }
                // The Tcl proc sets the budget on EVERY call: the flag's value, else 5 with
                // `-use_cugr` (its RRR saturates around 5), else 50 — never the previous call's.
                opts.congestion_iterations = match step["congestion_iterations"].as_i64() {
                    Some(n) => n as i32,
                    None if step["use_cugr"].as_bool() == Some(true) => 5,
                    None => 50,
                };
                // setCriticalNetsPercentage: zeroed without a liberty library (GRT-301); it persists
                // into later calls like the router's member.
                // setResistanceAware; setResAwareNetsPercentage — zeroed (GRT-308) when not enabled,
                // and FIXED from then on either way.
                // The router this call configures: the Tcl calls set_use_cugr only outside the
                // incremental bracket. The percentages are FastRoute's members: under CUGR both
                // setters return first (OpenROAD #12450), so neither is set nor fixed.
                let cugr_call = if step["incremental"].is_string() { routed_by_cugr } else { step["use_cugr"].as_bool() == Some(true) };
                opts.resistance_aware = step["resistance_aware"].as_bool().unwrap_or(false);
                if let Some(p) = step["res_aware_nets_percentage"].as_f64() {
                    if !cugr_call {
                        opts.res_aware_nets_percentage = Some(if opts.resistance_aware { p as f32 } else { 0.0 });
                    }
                }
                if let Some(p) = step["critical_nets_percentage"].as_f64() {
                    critical_nets.set_critical_nets_percentage(cugr_call, p as f32, opts.liberty.is_some());
                }
                opts.critical_nets_percentage = critical_nets.get(cugr_call);
                // `-start_incremental` / `-end_incremental`: the engine is the one the session last
                // routed with (the Tcl keeps `use_cugr` across the bracket). CUGR's rip-up budget
                // is the one `initCUGR` gave it: this call's reset never reaches it.
                match step["incremental"].as_str() {
                    Some("start") => {
                        if !routed_by_cugr || cugr_state.is_none() {
                            return Err(Fail::Refused("incremental routing without a CUGR route in the session is not modelled".into()));
                        }
                        incremental = Some(vyges_grt::callbacks::DirtyNets::default());
                        continue;
                    }
                    Some("end") => {
                        let dirty = end_incremental_bracket(&mut incremental)?;
                        let (c, cg) = cugr_state.as_mut().ok_or_else(|| Fail::Refused("cugr: no router state".into()))?;
                        // updateDirtyRoutesCugr over dirty_nets_ (a PtrSet: block order).
                        let list = dirty.in_block_order(&db.net_names());
                        let branches = |x: &[i32], y: &[i32], d: usize, a: f32| stt(x, y, d, a).branch.iter().map(|b| (b.x, b.y, b.n)).collect::<Vec<_>>();
                        let mut trace = vyges_grt::dbg::cugr_out().ok_or(()).ok().map(|_| Vec::new());
                        // `restoreRouteFromGuides`: the nets an undone ECO asked back, with the guides it gave them.
                        let restore = |n: &str| dirty.restore_requested(n).then(|| db_guides.get(n).cloned().unwrap_or_default());
                        let res = vyges_grt::cugr::route::update_dirty_routes_cugr(&mut db, &opts, c, cg, &list, &restore, &branches, &mut log, trace.as_mut());
                        if let (Ok(path), Some(t)) = (vyges_grt::dbg::cugr_out().ok_or(()), &trace) {
                            let mut f = std::fs::OpenOptions::new().create(true).append(true).open(&path).map_err(at(&path))?;
                            std::io::Write::write_all(&mut f, (t.join("\n") + "\n").as_bytes()).map_err(err)?;
                        }
                        // updateRoutes' returned nets are not read on this path.
                        let (mut saved, _moved) = res.map_err(|e| classify(e.to_string()))?;
                        // endIncremental: reportIncrementalCongestion (GRT-0128), then
                        // finishGlobalRouting, whose saveCongestion makes the router congested on
                        // CUGR's overflow alone (GRT-0115 below, after saveGuides).
                        vyges_grt::cugr::report_incremental_congestion(c, &mut log);
                        // finishGlobalRouting with this call's -verbose: reportCongestion (GRT-0130),
                        // computeWirelength (GRT-0018) and GRT-0014 over every route held.
                        if opts.verbose {
                            c.report_congestion(&mut log);
                        }
                        let wl = vyges_grt::finish::report_route_map(&cg.routes, cg.jumper_grid.grid.tile_size, vyges_grt::global_route::db_units(&db), opts.verbose, &mut log);
                        vyges_grt::finish::emit_route_metrics("cugr", wl, None, f64::from(c.grid.total_overflow()), cg.routes.len());
                        // finishGlobalRouting → saveGuides(every net): a net with a route is
                        // rewritten, the others keep what they have. It also writes the router
                        // (`grt_use_cugr`) and, through updateDbCongestion, the gcell grid.
                        used_cugr = Some(true);
                        let step_g = c.design.gridline_spacing;
                        gcell_grid = Some(((c.design.die.x.low, c.grid.x_size as i32, step_g), (c.design.die.y.low, c.grid.y_size as i32, step_g)));
                        saved.extend(vyges_grt::save_guides(&cg.net_routes, &cg.jumper_grid.grid, &cg.save).map_err(|e| err(format!("{e:?}")))?);
                        for ng in saved {
                            let named = ng.guides.iter().map(|x| (x.box_.x_min, x.box_.y_min, x.box_.x_max, x.box_.y_max, cg.layer_names[&x.layer].clone())).collect();
                            put_guides(&mut db_guides, &mut guides, &mut guide_eco, &ng.net, ng.guides, named);
                        }
                        vyges_grt::finish::congestion_verdict(c.grid.total_overflow() > 0, opts.allow_congestion, true, &mut log);
                        continue;
                    }
                    _ => {}
                }
                // globalRoute's first act (G1): no net with at least two terms → GRT-0007, and return
                // BEFORE clear(), the layer range, the grid and finishGlobalRouting. So this call
                // leaves no gcell grid, no max routing layer and no grt_use_cugr in the database, and
                // saves no guide. Every net counts, special ones included, as the reference iterates.
                let names = db.net_names();
                if !vyges_grt::has_routable_nets(names.iter().map(|n| (db.net_iterms(n).len(), db.net_bterms(n).len()))) {
                    (&mut log as &mut dyn vyges_grt::log::Sink).warn("GRT", 7, vyges_grt::GRT_7);
                    calls.push(json!({ "nets": 0, "already_wired": 0, "routable_nets": 0 }));
                    continue;
                }
                if step["use_cugr"].as_bool() == Some(true) {
                    // `-use_cugr`: the model and stage 1 (pattern routing) are built and, when
                    // `VYGC_OUT` names a file, written to it; the guides are not modelled yet, so
                    // the command is refused after.
                    let branches = |x: &[i32], y: &[i32], d: usize, a: f32| stt(x, y, d, a).branch.iter().map(|b| (b.x, b.y, b.n)).collect::<Vec<_>>();
                    let mut stage = Vec::new();
                    let r = vyges_grt::cugr::route::route_cugr(&mut db, &opts, cugr_calls, &branches, Some(&mut stage)).map_err(|e| classify(e.to_string()))?;
                    cugr_calls += 1;
                    // initCUGR leaves CUGR's member at 0 without a liberty library.
                    critical_nets.after_call(true, opts.liberty.is_some());
                    if let Ok(path) = vyges_grt::dbg::cugr_out().ok_or(()) {
                        let lines = stage;
                        let mut f = std::fs::OpenOptions::new().create(true).append(true).open(&path).map_err(at(&path))?;
                        std::io::Write::write_all(&mut f, (lines.join("\n") + "\n").as_bytes()).map_err(err)?;
                    }
                    // initCUGR's and the stages' lines precede saveGuides'.
                    (&mut log as &mut dyn vyges_grt::log::Sink).replay(r.log.clone());
                    let g = vyges_grt::cugr::route::cugr_guides(&mut db, &opts, &r.init.cugr, &r.init.clock_nets, &r.alphas, r.slack).map_err(|e| classify(e.to_string()))?;
                    // finishGlobalRouting, before saveGuides: reportCongestion (GRT-0130), then
                    // computeWirelength (GRT-0018) and GRT-0014 over routes_ (CUGR's routes and
                    // addRemainingGuides'), when verbose.
                    if opts.verbose {
                        r.init.cugr.report_congestion(&mut log);
                    }
                    let wl = vyges_grt::finish::report_route_map(&g.routes, g.jumper_grid.grid.tile_size, vyges_grt::global_route::db_units(&db), opts.verbose, &mut log);
                    vyges_grt::finish::emit_route_metrics("cugr", wl, None, f64::from(r.init.cugr.grid.total_overflow()), g.routes.len());
                    // saveGuides replaces the guides of every net it routes; the others keep theirs.
                    for ng in &g.guides {
                        let named = ng.guides.iter().map(|x| (x.box_.x_min, x.box_.y_min, x.box_.x_max, x.box_.y_max, g.layer_names[&x.layer].clone())).collect();
                        put_guides(&mut db_guides, &mut guides, &mut guide_eco, &ng.net, ng.guides.clone(), named);
                    }
                    // finishGlobalRouting, after saveGuides: CUGR overflow is always the warning.
                    vyges_grt::finish::congestion_verdict(r.init.cugr.grid.total_overflow() > 0, opts.allow_congestion, true, &mut log);
                    calls.push(json!({ "nets": g.guides.len(), "already_wired": g.already_wired, "use_cugr": true }));
                    after = None;
                    routed_by_cugr = true;
                    // `CUGR::updateDbCongestion`: (die low edge, grid size, default gridline spacing).
                    let c = &r.init.cugr;
                    let step = c.design.gridline_spacing;
                    gcell_grid = Some(((c.design.die.x.low, c.grid.x_size as i32, step), (c.design.die.y.low, c.grid.y_size as i32, step)));
                    used_cugr = Some(true);
                    cugr_state = Some((r.init.cugr, g));
                    continue;
                }
                let res = route_design_to(&mut db, &opts, &stt, &flutes, &mut log).map_err(|e| classify(e.to_string()))?;
                // configFastRoute leaves FastRoute's member at 0 without a liberty library.
                critical_nets.after_call(false, opts.liberty.is_some());
                // The setup's lines (layers, tracks, blockages, pins, net degrees), where the command prints them.
                gcell_grid = Some(res.gcell_grid);
                used_cugr = Some(false);
                // saveGuides replaces the guides of every net it routes; the others keep theirs.
                parasitics = res.parasitics.clone();
                parasitic_pins = res.parasitic_pins.clone();
                routed_parasitics = res.routed_parasitics.clone();
                planar_routes = res.planar_routes.clone();
                snapshot_edges = res.snapshot_edges.clone();
                for ng in &res.guides {
                    let named = ng.guides.iter().map(|g| (g.box_.x_min, g.box_.y_min, g.box_.x_max, g.box_.y_max, res.layer_names[&g.layer].clone())).collect();
                    put_guides(&mut db_guides, &mut guides, &mut guide_eco, &ng.net, ng.guides.clone(), named);
                }
                calls.push(json!({ "nets": res.guides.len(), "already_wired": res.already_wired, "total_overflow": res.total_overflow, "congested": res.total_overflow > 0, "clock_nets": res.clock_nets, "congestion": route_report(&db, &res, step)? }));
                after = Some((res.after.clone(), res.total_overflow));
                routed_by_cugr = false;
                // finishGlobalRouting, after saveGuides: GRT-115 with -allow_congestion. (GRT-704's
                // suggestion needs computeSuggestedAdjustment, not modelled.)
                if res.total_overflow > 0 && opts.allow_congestion {
                    vyges_grt::finish::congestion_verdict(true, true, false, &mut log);
                }
                if res.total_overflow > 0 && !opts.allow_congestion {
                    // GRT-116: the reference ends the command in error after writing the guides.
                    return Err(Fail::Error("GRT-0116: Global routing finished with congestion. Check the congestion regions in the DRC Viewer.".into()));
                }
            }
            // set_layer_rc — ⛔ it WRITES the technology's resistance (set_dblayer_wire_rc /
            // set_dbvia_wire_r), which resistance-aware routing reads. Converted through the timer's
            // units (the first liberty's; float scales) in the Tcl's double arithmetic, in its order.
            // The capacitance reaches no router input; `-corner` writes no database value.
            "set_layer_rc" => {
                let units = opts.liberty.as_ref().and_then(|l| l.units).ok_or_else(|| Fail::Refused("set_layer_rc before a liberty library: the timer's default units are not modelled".into()))?;
                let res_ui = step["resistance"].as_f64();
                if let Some(layer) = step["layer"].as_str() {
                    // ⛔ No -resistance is 0.0, and set_dblayer_wire_rc still WRITES it.
                    let r = vyges_grt::pricing::set_dblayer_wire_r(res_ui.unwrap_or(0.0), units.resistance, units.distance, db.layer_get_width(layer) as i32, db.tech_get_db_units_per_micron());
                    db.layer_set_resistance(layer, r).map_err(err)?;
                    // …and the ESTIMATOR's own table, which the parasitics read first: ohm/m and
                    // F/m, the Tcl's `[unit_ui_sta $v] / [distance_ui_sta 1.0]`.
                    let d = f64::from(units.distance);
                    // ⛔ `set_layer_rc_cmd(layer, corner, float res, float cap)` — the Tcl's double
                    // is NARROWED to a float on the way into the table (892900.0022543557 is stored
                    // as 892900.0), which is why the table and the database hold different values.
                    let res_per_m = f64::from(((res_ui.unwrap_or(0.0) * f64::from(units.resistance)) / (1.0 * d)) as f32);
                    let cap_per_m = f64::from(((step["capacitance"].as_f64().unwrap_or(0.0) * f64::from(units.capacitance)) / (1.0 * d)) as f32);
                    opts.layer_rc.insert(db.layer_get_routing_level(layer), (res_per_m, cap_per_m));
                    // set_dblayer_wire_rc also writes the layer's capacitance and ZEROES its edge
                    // capacitance, so a later fallback reads the user's value and nothing else.
                    if let Some(c) = step["capacitance"].as_f64() {
                        let per_square = vyges_grt::pricing::set_dblayer_wire_c(c, units.capacitance, units.distance, db.layer_get_width(layer) as i32, db.tech_get_db_units_per_micron());
                        db.layer_set_capacitance(layer, per_square).map_err(err)?;
                        db.layer_set_edge_capacitance(layer, 0.0).map_err(err)?;
                    }
                } else if let Some(via) = step["via"].as_str() {
                    let res_ui = res_ui.ok_or_else(|| err("set_layer_rc -via needs -resistance"))?;
                    let r = vyges_grt::pricing::set_dbvia_wire_r(res_ui, units.resistance);
                    db.layer_set_resistance(via, r).map_err(err)?;
                    opts.via_rc.insert(via.to_string(), res_ui * f64::from(units.resistance));
                } else {
                    return Err(err("set_layer_rc needs a layer or via"));
                }
            }
            // create_clock on top-level ports. The ports reach the clock network; a period (user
            // units) makes the router's slacks the timer's own, computed at each read.
            "create_clock" => {
                let mut ports = Vec::new();
                for p in step["ports"].as_array().ok_or_else(|| err("ports"))? {
                    ports.push(p.as_str().ok_or_else(|| err("a port name"))?.to_string());
                }
                opts.clock_sources.extend(ports.iter().cloned());
                if let Some(period) = step["period"].as_f64() {
                    let timing = timing_of(&mut opts, &liberty_texts, &corners)?;
                    if timing.constraints.clock.is_some() {
                        return Err(err("a second clock: one clock is timed"));
                    }
                    let name = step["name"].as_str().unwrap_or("clk").to_string();
                    let waveform = match step["waveform"].as_array().map(Vec::as_slice) {
                        Some([r, f]) => Some([r.as_f64().ok_or_else(|| err("waveform"))?, f.as_f64().ok_or_else(|| err("waveform"))?]),
                        Some(_) => return Err(err("waveform: {rise fall}")),
                        None => None,
                    };
                    timing.constraints.clock = Some((name, period, ports, waveform));
                }
            }
            // read_sdc through loom: the mode's constraints for every scene (`path`), read against
            // the netlist as it stands, the design's constant nets with it. The slacks are then the
            // timer's under these constraints; each clock's source port reaches the clock network.
            "read_sdc" => {
                let path = step["path"].as_str().ok_or_else(|| err("path"))?;
                timing_of(&mut opts, &liberty_texts, &corners)?;
                let text = std::fs::read_to_string(path).map_err(at(path))?;
                read_scene_sdc(&db, &mut opts, path, &text)?;
                sdc_read = Some((path.to_string(), text));
            }
            // The estimator's RC commands, raw (`command`: set_layer_rc | set_wire_rc).
            "est_rc" => {
                let args: Vec<String> = step["args"].as_array().map(|a| a.iter().filter_map(Value::as_str).map(String::from).collect()).unwrap_or_default();
                let u = opts.liberty.as_ref().and_then(|l| l.units).ok_or_else(|| Fail::Refused("RC before a liberty library: the timer's default units are not modelled".into()))?;
                let units = vyges_est::rc::Units { resistance: u.resistance, capacitance: u.capacitance, distance: u.distance };
                match step["command"].as_str() {
                    Some("set_layer_rc") => est_rc.set_layer_rc(&mut db, units, &args).map_err(err)?,
                    Some("set_wire_rc") => est_rc.set_wire_rc(&db, units, &args).map_err(err)?,
                    _ => return Err(err("est_rc: command")),
                }
            }
            // estimate_parasitics -placement: the networks a timer read with no estimate of its own
            // sees — estimated NOW, on the design as it stands (the estimator's own rules).
            "estimate_parasitics" => {
                if step["placement"].as_bool() == Some(true) {
                    opts.placement_parasitics = true;
                    opts.placement_networks = placement_networks(&db, &mut est_rc, &opts)?;
                }
            }
            // set_propagated_clock: the timer propagates the clock through its network.
            "propagated_clock" => {
                if let Some(timing) = opts.timing.as_mut() {
                    timing.constraints.propagated = true;
                }
                // after a read_sdc: the same command applied to the constraints it read, in order.
                // `[all_clocks]` is every clock defined so far, written out by name (the timer's
                // reader takes a propagated clock by name).
                if let Some((path, text)) = sdc_read.as_mut() {
                    let names: Vec<String> = opts.scenes.constraints.as_ref().map(|c| c.sdc.clocks.iter().map(|k| k.name.clone()).collect()).unwrap_or_default();
                    text.push_str(&propagated_clock_lines(&names));
                    read_scene_sdc(&db, &mut opts, path, text)?;
                }
            }
            // set_input_delay / set_output_delay relative to the clock's rise edge (user units):
            // `value`, or `period_times` (the clock's period read back, times a factor); `ports`
            // is a list, "inputs_except_clocks" or "outputs".
            cmd @ ("set_input_delay" | "set_output_delay") => {
                let value = match (step["value"].as_f64(), step["period_times"].as_f64()) {
                    (Some(v), None) => vyges_grt::timer::UserValue::Literal(v),
                    (None, Some(f)) => vyges_grt::timer::UserValue::PeriodTimes(f),
                    _ => return Err(err(format!("{cmd} needs one of value / period_times"))),
                };
                let ports = match &step["ports"] {
                    serde_json::Value::String(s) if s == "inputs_except_clocks" => vyges_grt::timer::PortSet::InputsExceptClockSources,
                    serde_json::Value::String(s) if s == "outputs" => vyges_grt::timer::PortSet::Outputs,
                    serde_json::Value::Array(a) => vyges_grt::timer::PortSet::Named(a.iter().map(|p| p.as_str().unwrap_or_default().to_string()).collect()),
                    _ => return Err(err(format!("{cmd}: ports"))),
                };
                let timing = opts.timing.as_mut().ok_or_else(|| err(format!("{cmd} before a clock with a period")))?;
                let list = if cmd == "set_input_delay" { &mut timing.constraints.input_delays } else { &mut timing.constraints.output_delays };
                list.push((value, ports));
            }
            // The parasitics the router's own slacks are read from, in the reference's dump shape:
            // `<net>|node|<node>|<farads>` and `<net>|res|<n1>|<n2>|<ohms>`.
            "write_parasitics" => {
                let path = step["path"].as_str().ok_or_else(|| err("path"))?;
                let parasitics: &BTreeMap<String, vyges_grt::parasitics::Network> = match step["source"].as_str().unwrap_or("partial") {
                    "partial" => &parasitics,
                    "routed" => &routed_parasitics,
                    other => return Err(err(format!("write_parasitics source {other:?}: expected partial or routed"))),
                };
                let mut text = String::new();
                for (net, edges) in &snapshot_edges {
                    for (e, ed) in edges.iter().enumerate() {
                        let g: String = ed.grids.iter().map(|(x, y)| format!("{x},{y};")).collect();
                        text.push_str(&format!("{net}|edge|{e}|n1={}|n2={}|len={}|rl={}|g={g}\n", ed.n1, ed.n2, ed.len, ed.routelen));
                    }
                }
                for (net, route) in &planar_routes {
                    for sg in route {
                        text.push_str(&format!("{net}|seg|{}|{}|{}|{}|{}|{}\n", sg.init_x, sg.init_y, sg.init_layer, sg.final_x, sg.final_y, sg.final_layer));
                    }
                }
                // `"bits": true` — every value as its f32 bits, and each net's pins with what they
                // are (an instance's master and terminal, a port's direction): a timer's input.
                let bits = step["bits"].as_bool().unwrap_or(false);
                // Every instance with its master, every port with its direction, then every net's
                // pins — a net without a network (a local net) still loads its driver.
                if bits {
                    for inst in db.inst_names() {
                        text.push_str(&format!("#inst|{inst}|{}\n", db.inst_master(&inst)));
                    }
                    for bterm in db.bterm_names() {
                        text.push_str(&format!("#port|{bterm}|{}\n", db.bterm_get_io_type(&bterm)));
                    }
                    for net in db.net_names() {
                        if db.net_is_special(&net) {
                            continue;
                        }
                        for iterm in db.net_iterms(&net) {
                            let (inst, term) = iterm.rsplit_once('/').unwrap_or((&iterm, ""));
                            text.push_str(&format!("{net}|pin|{iterm}|{}|{term}\n", db.inst_master(inst)));
                        }
                        for bterm in db.net_bterms(&net) {
                            text.push_str(&format!("{net}|port|{bterm}|{}\n", db.bterm_get_io_type(&bterm)));
                        }
                    }
                }
                for (net, g) in parasitics {
                    let name = |n: &vyges_grt::parasitics::NodeId| match n {
                        vyges_grt::parasitics::NodeId::Pin(p) => p.clone(),
                        // ⚠️ The reference names a net node from ONE: `ensureParasiticNode(…, node_map.size(), …)`
                        // with a size of 0 prints as `<net>:1`.
                        vyges_grt::parasitics::NodeId::Point(i) => format!("{net}:{}", i + 1),
                    };
                    for (node, cap) in &g.nodes {
                        if bits {
                            text.push_str(&format!("{net}|node|{}|{:08x}\n", name(node), cap.to_bits()));
                        } else {
                            text.push_str(&format!("{net}|node|{}|{:.8e}\n", name(node), cap));
                        }
                    }
                    for (n1, n2, res) in &g.resistors {
                        if bits {
                            text.push_str(&format!("{net}|res|{}|{}|{:08x}\n", name(n1), name(n2), res.to_bits()));
                        } else {
                            text.push_str(&format!("{net}|res|{}|{}|{:.8e}\n", name(n1), name(n2), res));
                        }
                    }
                }
                std::fs::write(path, text).map_err(at(path))?;
            }
            // The same networks as SPEF, for a timer that reads one: `SpefWriter`'s file, written
            // by est's writer — header and ports, then each net in the BLOCK's net order. A pin
            // node is keyed as `PinIdLess` keys it, so `*CONN` and `*CAP` walk the pins in the
            // reference's order; a route point `i` is the Steiner node `net:<i+1>`.
            "write_spef" => {
                let path = step["path"].as_str().ok_or_else(|| err("path"))?;
                // "partial" (the default): the planar routes the router's own slacks were read
                // from. "routed": the saved routes, as `estimate_parasitics -global_routing`.
                let parasitics: &BTreeMap<String, vyges_grt::parasitics::Network> = match step["source"].as_str().unwrap_or("partial") {
                    "partial" => &parasitics,
                    "routed" => &routed_parasitics,
                    other => return Err(err(format!("write_spef source {other:?}: expected partial or routed"))),
                };
                let u = opts.liberty.as_ref().and_then(|l| l.units).ok_or_else(|| Fail::Refused("write_spef without a liberty library: the timer's default units are not modelled".into()))?;
                let su = vyges_est::spef::SpefUnits { time: u.time, capacitance: u.capacitance, resistance: u.resistance };
                let mut text = vyges_est::spef::header(&db, su);
                for net in db.block_get_nets() {
                    let Some(g) = parasitics.get(&net) else { continue };
                    let pins = parasitic_pins.get(&net).cloned().unwrap_or_default();
                    let mut p = vyges_est::network::Parasitic::default();
                    let node = |n: &vyges_grt::parasitics::NodeId, p: &mut vyges_est::network::Parasitic| -> Result<vyges_est::network::Node, Fail> {
                        Ok(match n {
                            vyges_grt::parasitics::NodeId::Point(i) => {
                                let id = u32::try_from(*i + 1).map_err(err)?;
                                p.sub_nodes.entry(id).or_insert(0.0);
                                vyges_est::network::Node::Sub(id)
                            }
                            vyges_grt::parasitics::NodeId::Pin(name) => {
                                let is_port = pins.iter().find(|q| q.name == *name).is_some_and(|q| q.is_port);
                                let loc = vyges_est::placement::PinLoc { name: name.clone(), is_port, x: 0, y: 0, placed: false };
                                let key = vyges_est::placement::pin_key(&db, &loc).map_err(err)?;
                                p.pin_nodes.entry(key).or_insert_with(|| {
                                    let (io_type, master) = if is_port {
                                        (db.bterm_get_io_type(name), String::new())
                                    } else {
                                        let (inst, term) = name.rsplit_once('/').unwrap_or((name, ""));
                                        (db.iterm_get_io_type(inst, term), db.inst_get_master(inst))
                                    };
                                    vyges_est::network::PinNode { name: name.clone(), is_port, io_type, master, cap: 0.0 }
                                });
                                vyges_est::network::Node::Pin(key)
                            }
                        })
                    };
                    for (n, c) in &g.nodes {
                        match node(n, &mut p)? {
                            vyges_est::network::Node::Sub(id) => *p.sub_nodes.get_mut(&id).expect("made") += *c,
                            vyges_est::network::Node::Pin(k) => p.pin_nodes.get_mut(&k).expect("made").cap += *c,
                        }
                    }
                    for (a, b, r) in &g.resistors {
                        let (a, b) = (node(a, &mut p)?, node(b, &mut p)?);
                        p.resistors.push((a, b, *r));
                    }
                    text.push_str(&vyges_est::spef::write_net(&net, &p, su));
                }
                std::fs::write(path, text).map_err(at(path))?;
            }
            // ant::WireBuilder::makeNetWiresFromGuides over the block's nets, in block order —
            // `VYGA|wire|<net>|<x1>,<y1>,<l1>|<x2>,<y2>,<l2>` per segment, in creation order.
            // With "encoder": that path gets the encoder calls, `VYGW|<net>|…` as the reference's
            // stage-2 trace prints them (less its pass number).
            "antenna_wires" => {
                if has_access_points {
                    return Err(Fail::Refused("antenna wires from a database whose terminals carry access points: not modelled".into()));
                }
                let path = step["path"].as_str().ok_or_else(|| err("path"))?;
                let (nets, tech, vias) = ant_nets(&db, &db_guides)?;
                let wires = vyges_grt::wire_builder::make_net_wires_from_guides(&nets, db.block_get_g_cell_tile_size(), &tech).map_err(|e| Fail::Refused(format!("{e:?}")))?;
                let mut text = String::new();
                for w in &wires {
                    for sg in &w.route {
                        text.push_str(&format!("VYGA|wire|{}|{},{},{}|{},{},{}\n", w.net, sg.pt1.x, sg.pt1.y, sg.pt1.layer, sg.pt2.x, sg.pt2.y, sg.pt2.layer));
                    }
                }
                std::fs::write(path, text).map_err(at(path))?;
                if let Some(enc) = step["encoder"].as_str() {
                    let name = |l: i32| db_layer_name(&db, l);
                    let mut text = String::new();
                    for w in &wires {
                        let net = nets.iter().find(|n| n.name == w.net).expect("a built net");
                        for (pt, pins) in &w.pt_pins {
                            let it: String = pins.iterms.iter().map(|&i| format!("{},", net.iterms[i].name)).collect();
                            let bt: String = pins.bterms.iter().map(|&b| format!("{},", net.bterms[b].name)).collect();
                            text.push_str(&format!("VYGW|{}|ptpin|{},{},{}|iterms={it}|bterms={bt}\n", w.net, pt.x, pt.y, pt.layer));
                        }
                        for op in &w.ops {
                            text.push_str(&match op {
                                vyges_grt::wire_builder::WireOp::Path(l) => format!("VYGW|{}|path|{}\n", w.net, name(*l)),
                                vyges_grt::wire_builder::WireOp::Point(x, y) => format!("VYGW|{}|point|{x},{y}\n", w.net),
                                vyges_grt::wire_builder::WireOp::Via(l) => format!("VYGW|{}|via|{}\n", w.net, vias.get(l).cloned().unwrap_or_else(|| "(null)".into())),
                            });
                        }
                    }
                    std::fs::write(enc, text).map_err(at(enc))?;
                }
                // With "shapes": what the database decodes from that wire, `VYGC|<net>|shape|…` and
                // `…|vbox|…` as the reference's stage-2 trace prints them.
                if let Some(out) = step["shapes"].as_str() {
                    let codec = DbCodec::read(&db, &vias)?;
                    let mut text = String::new();
                    for w in &wires {
                        let ops = vyges_grt::wire_codec::encode(&w.ops, &codec).map_err(|e| Fail::Refused(format!("net {}: {e}", w.net)))?;
                        for sh in vyges_grt::wire_codec::decode(&ops, &codec) {
                            let r = |r: &vyges_grt::Rect| format!("{},{},{},{}", r.x_min, r.y_min, r.x_max, r.y_max);
                            match sh {
                                vyges_grt::wire_codec::Shape::Segment { level, rect } => text.push_str(&format!("VYGC|{}|shape|{}|{}|via=-\n", w.net, db_layer_name(&db, level), r(&rect))),
                                vyges_grt::wire_codec::Shape::Via { name, rect, boxes } => {
                                    text.push_str(&format!("VYGC|{}|shape|-|{}|via={name}\n", w.net, r(&rect)));
                                    for (t, b) in boxes {
                                        text.push_str(&format!("VYGC|{}|vbox|{}|{}\n", w.net, codec.tech_names[t], r(&b)));
                                    }
                                }
                            }
                        }
                    }
                    std::fs::write(out, text).map_err(at(out))?;
                }
                // With "nodes": the checker's polygons per layer (`buildLayerMaps`), `VYGC|<net>|node|…`.
                if step["nodes"].is_string() || step["checker"].is_string() {
                    let out = step["nodes"].as_str();
                    // With "checker": the ratios and the verdict, `VYGC|<net>|info|…` and `…|viol|…`.
                    // "checker_diode" answers as repair_antennas does (with its diode), otherwise as
                    // check_antennas (none).
                    let diode = if step["checker_diode"].as_bool().unwrap_or(false) { find_diode_mterm(&db)? } else { None };
                    let mut checker = step["checker"].as_str().map(|_| Checker::read(&db, diode.as_ref(), step["ratio_margin"].as_f64().unwrap_or(0.0) as f32)).transpose()?;
                    let codec = DbCodec::read(&db, &vias)?;
                    let tech = tech_layers(&db)?;
                    let mut text = String::new();
                    for w in &wires {
                        let ops = vyges_grt::wire_codec::encode(&w.ops, &codec).map_err(|e| Fail::Refused(format!("net {}: {e}", w.net)))?;
                        let shapes = vyges_grt::wire_codec::decode(&ops, &codec);
                        let pins = net_pin_facts(&db, &w.net, &codec.tech_names)?;
                        let boxes: Vec<(usize, vyges_grt::polygon90::R)> = pins.iter().flat_map(|p| p.boxes.iter().copied()).collect();
                        let mut nodes = vyges_grt::antenna_check::build_layer_maps(&shapes, &boxes, &tech).map_err(Fail::Refused)?;
                        vyges_grt::antenna_check::save_gates(&mut nodes, &pins, &tech);
                        if let Some(c) = checker.as_mut() {
                            c.check(&db, &w.net, &nodes, &tech)?;
                        }
                        for (t, list) in &nodes {
                            for n in list {
                                let pts: String = n.pol.iter().map(|(x, y)| format!("{x},{y};")).collect();
                                let low: String = n.low_adj.iter().map(|l| format!("{l},")).collect();
                                text.push_str(&format!("VYGC|{}|node|{}|{}|{pts}|low={low}\n", w.net, tech.0[*t].name, n.id));
                                let gates: String = n.gates.iter().map(|g| format!("{g};")).collect();
                                text.push_str(&format!("VYGC|{}|gates|{}|{gates}\n", w.net, n.id));
                            }
                        }
                    }
                    if let Some(out) = out {
                        std::fs::write(out, text).map_err(at(out))?;
                    }
                    if let (Some(path), Some(c)) = (step["checker"].as_str(), checker) {
                        std::fs::write(path, c.text).map_err(at(path))?;
                    }
                }
            }
            // FastRoute's whole state where the first run ended, in the instrumented reference's
            // `VYGI|end|…` format (grt-incr-trace.py) — what an incremental re-route starts from.
            "router_state" => {
                if routed_by_cugr {
                    return Err(Fail::Refused("cugr: the router state after a CUGR route is not modelled".into()));
                }
                let (state, _) = after.as_ref().ok_or_else(|| Fail::Refused("router_state without a global_route in this session".into()))?;
                let path = step["path"].as_str().ok_or_else(|| err("path"))?;
                std::fs::write(path, vyges_grt::global_route::router_state_text("end", state).map_err(Fail::Refused)?).map_err(at(path))?;
            }
            // Filler insertion is deliberately NOT a step. It only adds new, unconnected instances in
            // the row gaps and touches nothing already placed, and the router listens for database
            // changes only inside a repair's own re-route — so it dirties no net and changes no
            // route or guide. A job may therefore drop it when nothing after it reads the placement.
            // ⛔ Followed by a route, a repair or a legalization it is NOT inert (the fillers occupy
            // sites the diode placer and the legalizer would avoid): such a job must be refused.
            "create_ndr" => {
                let list = |k: &str| -> Vec<String> { step[k].as_array().map(|v| v.iter().filter_map(Value::as_str).map(String::from).collect()).unwrap_or_default() };
                create_ndr(&mut db, step["name"].as_str().ok_or_else(|| err("name"))?, &list("spacing"), &list("width"), &mut log)?;
            }
            // assign_ndr -net: the BLOCK's rule (`findNonDefaultRule`) onto the net. `sig_type`
            // instead of `net` is the suite's `foreach net [$block getNets] { if sigtype == X }`.
            "assign_ndr" => {
                let ndr = step["ndr"].as_str().ok_or_else(|| err("ndr"))?;
                if !db.block_get_non_default_rules().iter().any(|r| r == ndr) {
                    return Err(Fail::Error(format!("[ERROR ORD-1011] No NDR named {ndr} found.")));
                }
                let nets: Vec<String> = if let Some(n) = step["net"].as_str() {
                    if !db.net_names().iter().any(|m| m == n) {
                        return Err(Fail::Error(format!("[ERROR ORD-1012] No net named {n} found.")));
                    }
                    vec![n.to_string()]
                } else {
                    let sig = step["sig_type"].as_str().ok_or_else(|| err("net or sig_type"))?;
                    db.block_get_nets().into_iter().filter(|n| db.net_sigtype(n) == sig).collect()
                };
                for n in nets {
                    db.net_set_non_default_rule(&n, ndr).map_err(err)?;
                }
            }
            "placement_padding" => {
                padding = (step["left"].as_i64().unwrap_or(0) as i32, step["right"].as_i64().unwrap_or(0) as i32);
            }
            "repair_antennas" => {
                if guide_eco.is_open() {
                    eco_unmodelled.get_or_insert_with(|| "repair_antennas inside an ECO".into());
                }
                // The Tcl resolves `diode_cell` before the router is touched — after GRT-45 only.
                if after.is_none() && !routed_by_cugr && !from_db {
                    return Err(Fail::Error("[ERROR GRT-0045] Run global_route before repair_antennas.".into()));
                }
                let diode = repair_diode_mterm(&db, step)?;
                // No route in this session, over a database a CUGR route was saved to: the engine
                // is the block's `grt_use_cugr` property (`ensureEngineSelected`), and the router is
                // set up around the database's guides (`loadGuidesFromDB`, `initCUGR`, adoption).
                if !routed_by_cugr && after.is_none() && from_db && db.block_bool_property("grt_use_cugr").map_err(err)? == Some(true) {
                    let mut trace = vyges_grt::dbg::cugr_out().ok_or(()).ok().map(|_| Vec::new());
                    let restored = vyges_grt::cugr::route::restore_cugr_for_repair(&mut db, &opts, trace.as_mut());
                    if let (Ok(path), Some(t)) = (vyges_grt::dbg::cugr_out().ok_or(()), &trace) {
                        let mut f = std::fs::OpenOptions::new().create(true).append(true).open(&path).map_err(at(&path))?;
                        std::io::Write::write_all(&mut f, (t.join("\n") + "\n").as_bytes()).map_err(err)?;
                    }
                    cugr_state = Some(restored.map_err(|e| classify(e.to_string()))?);
                    routed_by_cugr = true;
                }
                if routed_by_cugr {
                    let (cugr, cg) = cugr_state.as_mut().ok_or_else(|| Fail::Refused("cugr: no router state".into()))?;
                    let mut saved = false;
                    let repaired = repair_antennas(&mut db, &opts, step, diode.as_ref(), RepairRouter::Cugr(cugr, cg), &db_guides, has_access_points, padding, &mut log, &mut saved)?;
                    if saved {
                        used_cugr = Some(true);
                    }
                    for ng in repaired {
                        let named = ng.guides.iter().map(|g| (g.box_.x_min, g.box_.y_min, g.box_.x_max, g.box_.y_max, db_layer_name(&db, g.layer))).collect();
                        put_guides(&mut db_guides, &mut guides, &mut guide_eco, &ng.net, ng.guides, named);
                    }
                    continue;
                }
                // No route in this session: the routes a database brought with it (`haveRoutes` →
                // `loadGuidesFromDB`), and the router set up around them (`repairAntennas`,
                // `!initialized_`). A design from DEF has none — GRT-45.
                if after.is_none() {
                    if !from_db {
                        return Err(Fail::Error("[ERROR GRT-0045] Run global_route before repair_antennas.".into()));
                    }
                    let restored = vyges_grt::global_route::restore_for_repair(&mut db, &opts).map_err(|e| classify(e.to_string()))?;
                    if let Some(path) = step["restore_trace"].as_str() {
                        std::fs::write(path, vyges_grt::global_route::router_state_text("restore", &restored).map_err(Fail::Refused)?).map_err(at(path))?;
                    }
                    after = Some((restored, 0));
                }
                let (state, total_overflow) = after.as_mut().expect("set above");
                let mut saved = false;
                let repaired = repair_antennas(&mut db, &opts, step, diode.as_ref(), RepairRouter::FastRoute(state, *total_overflow), &db_guides, has_access_points, padding, &mut log, &mut saved)?;
                if saved {
                    used_cugr = Some(false);
                }
                for ng in repaired {
                    let named = ng.guides.iter().map(|g| (g.box_.x_min, g.box_.y_min, g.box_.x_max, g.box_.y_max, db_layer_name(&db, g.layer))).collect();
                    put_guides(&mut db_guides, &mut guides, &mut guide_eco, &ng.net, ng.guides, named);
                }
            }
            "odb" => {
                // A netlist edit through the database API. Inside an incremental bracket GlobalRouter's
                // callbacks see it (GRouteDbCbk): a terminal (dis)connected marks its net dirty
                // (`addDirtyNet`: a net the global router holds, not special), a net created is
                // added (`addNet`), a net destroyed removed (`removeNet`).
                let s = |k: &str| step[k].as_str().ok_or_else(|| err(format!("odb step: {k}")));
                let op = s("op")?;
                let mark = |db: &Db, net: &str, dirty: &mut Option<vyges_grt::callbacks::DirtyNets>, held: &dyn Fn(&str) -> bool| {
                    if let Some(d) = dirty.as_mut() {
                        d.mark(net, !net.is_empty() && db.net_is_special(net), held(net));
                    }
                };
                let held_names: BTreeSet<String> = cugr_state.as_ref().map(|(_, cg)| cg.pins.keys().cloned().collect()).unwrap_or_default();
                let held = |n: &str| held_names.contains(n);
                if guide_eco.is_open() && !matches!(op, "inst_set_location" | "begin_eco" | "undo_eco") {
                    eco_unmodelled.get_or_insert_with(|| format!("odb {op} inside an ECO"));
                }
                match op {
                    // `odb::dbDatabase_beginEco $block`: the database journals what follows.
                    "begin_eco" => {
                        db.eco_begin().map_err(err)?;
                        guide_eco.begin();
                        eco_moves.push(Vec::new());
                    }
                    // `odb::dbDatabase_undoEco $block`: the journal replayed backwards
                    // (`dbJournal::undo`). Each instance moved inside goes back through
                    // `setOrigin`, which reaches the callbacks as any move does
                    // (`inDbPostMoveInst` → `instItermsDirty`); each net that lost a guide gets
                    // it back and fires `inDbNetPostGuideRestore`, which asks the router to
                    // restore the net from its guides. The callbacks reach the router only inside
                    // an incremental bracket.
                    "undo_eco" => {
                        if let Some(why) = eco_unmodelled.take() {
                            return Err(Fail::Refused(format!("undoing an ECO that holds {why} is not modelled")));
                        }
                        let mut moved = eco_moves.pop().ok_or_else(|| err("undo_eco without begin_eco"))?;
                        moved.sort();
                        moved.dedup();
                        let before: Vec<(String, String, (i32, i32))> = moved.iter().map(|i| (i.clone(), db.inst_get_placement_status(i), (db.inst_get_origin_x(i), db.inst_get_origin_y(i)))).collect();
                        db.eco_undo().map_err(err)?;
                        for (inst, status, origin) in &before {
                            let fired = vyges_grt::callbacks::move_reaches_callbacks(status, *origin, (db.inst_get_origin_x(inst), db.inst_get_origin_y(inst)));
                            if incremental.is_some() && fired {
                                let terms: Vec<String> = db.master_mterms(&db.inst_get_master(inst)).map_err(err)?.into_iter().map(|(t, _)| t).collect();
                                for term in &terms {
                                    let net = db.iterm_get_net(inst, term);
                                    mark(&db, &net, &mut incremental, &held);
                                }
                            }
                        }
                        if let Some((restored, fired)) = guide_eco.undo() {
                            for (net, old) in restored {
                                match old {
                                    Some((g, named)) => {
                                        db_guides.insert(net.clone(), g);
                                        guides.insert(net, named);
                                    }
                                    None => {
                                        db_guides.remove(&net);
                                        guides.remove(&net);
                                    }
                                }
                            }
                            if let Some(d) = incremental.as_mut() {
                                for net in &fired {
                                    d.guide_restored(net, held(net));
                                }
                            }
                        }
                    }
                    "net_create" => {
                        let net = s("net")?;
                        db.create_net(net).map_err(err)?;
                        if incremental.is_some() {
                            let sig = db.net_sigtype(net);
                            let routable = vyges_grt::init::is_routable(sig == "POWER" || sig == "GROUND", db.net_is_special(net), db.num_net_get_s_wires(net) > 0, db.net_is_connected_by_abutment(net));
                            if let Some(d) = incremental.as_mut() {
                                d.added(net, routable);
                            }
                            if routable {
                                // addNet → updateNetPins: a net with no terminal has no pins.
                                let (_, cg) = cugr_state.as_mut().expect("the bracket needs a CUGR route");
                                cg.pins.insert(net.to_string(), Vec::new());
                            }
                        }
                    }
                    "inst_create" => db.create_inst(s("master")?, s("inst")?).map_err(err)?,
                    // `dbInst::setPlacementStatus` inside a bracket is not modelled.
                    "inst_set_placement_status" if incremental.is_some() => {
                        return Err(Fail::Refused(format!("odb {op} inside an incremental bracket is not modelled")));
                    }
                    "inst_set_location" => {
                        let inst = s("inst")?;
                        // `lassign [$inst getLocation] x y; $inst setLocation $x [expr {$y + d}]`:
                        // `dx`/`dy` move it from where it stands (`getLocation`, its box's corner).
                        let at = |k: &str, d: &str, here: i32| -> Result<i32, Fail> {
                            match (step[k].as_i64(), step[d].as_i64()) {
                                (Some(v), _) => Ok(v as i32),
                                (None, Some(dv)) => Ok(here + dv as i32),
                                _ => Err(err(k)),
                            }
                        };
                        let (x, y) = (at("x", "dx", db.inst_get_location_x(inst))?, at("y", "dy", db.inst_get_location_y(inst))?);
                        if let Some(level) = eco_moves.last_mut() {
                            level.push(inst.to_string());
                        }
                        let before = (db.inst_get_placement_status(inst), db.inst_get_origin_x(inst), db.inst_get_origin_y(inst));
                        db.inst_set_location(inst, x, y).map_err(err)?;
                        // A move that reaches the callbacks fires `inDbPostMoveInst` →
                        // `instItermsDirty`: each terminal's net, in terminal order, through
                        // `addDirtyNet` (set and not special).
                        let fired = vyges_grt::callbacks::move_reaches_callbacks(&before.0, (before.1, before.2), (db.inst_get_origin_x(inst), db.inst_get_origin_y(inst)));
                        if incremental.is_some() && fired {
                            let terms: Vec<String> = db.master_mterms(&db.inst_get_master(inst)).map_err(err)?.into_iter().map(|(t, _)| t).collect();
                            for term in &terms {
                                let net = db.iterm_get_net(inst, term);
                                mark(&db, &net, &mut incremental, &held);
                            }
                        }
                    }
                    "inst_set_placement_status" => db.inst_set_placement_status(s("inst")?, s("status")?).map_err(err)?,
                    "iterm_disconnect" => {
                        let (inst, pin) = (s("inst")?, s("pin")?);
                        let net = db.iterm_get_net(inst, pin);
                        mark(&db, &net, &mut incremental, &held);
                        // Sta::disconnectPinBefore: the timer's held network turns the pin's node into a subnode.
                        if let Some((c, _)) = cugr_state.as_mut().filter(|_| !net.is_empty()) {
                            c.disconnected_pins.push((net.clone(), format!("{inst}/{pin}")));
                        }
                        db.disconnect(inst, pin).map_err(err)?;
                    }
                    "iterm_connect" => {
                        let (inst, pin, net) = (s("inst")?, s("pin")?, s("net")?);
                        db.connect(inst, pin, net).map_err(err)?;
                        mark(&db, net, &mut incremental, &held);
                    }
                    "inst_destroy" => {
                        // dbInst::destroy disconnects its terminals in REVERSE order, each firing
                        // inDbITermPreDisconnect.
                        let inst = s("inst")?;
                        let terms: Vec<String> = db.master_mterms(&db.inst_get_master(inst)).map_err(err)?.into_iter().map(|(t, _)| t).collect();
                        for term in terms.iter().rev() {
                            let net = db.iterm_get_net(inst, term);
                            mark(&db, &net, &mut incremental, &held);
                            if let Some((c, _)) = cugr_state.as_mut().filter(|_| !net.is_empty()) {
                                c.disconnected_pins.push((net.clone(), format!("{inst}/{term}")));
                            }
                        }
                        db.destroy_inst(inst).map_err(err)?;
                    }
                    "net_destroy" => {
                        // dbNet::destroy disconnects its terminals first (each marking it), then
                        // inDbNetDestroy → removeNet: out of the dirty set, the router's nets and
                        // routes_.
                        let net = s("net")?.to_string();
                        if db.net_get_term_count(&net) > 0 {
                            return Err(Fail::Refused(format!("destroying net {net} with terminals connected is not modelled")));
                        }
                        if let Some(d) = incremental.as_mut() {
                            d.removed(&net);
                            if let Some((c, cg)) = cugr_state.as_mut() {
                                if c.nets.iter().any(|n| n.name == net) {
                                    return Err(Fail::Refused(format!("cugr: removing net {net}, which CUGR holds (CUGR::removeNet), is not modelled")));
                                }
                                cg.pins.remove(&net);
                                cg.routes.remove(&net);
                            }
                        }
                        db.destroy_net(&net).map_err(err)?;
                        guides.remove(&net);
                        db_guides.remove(&net);
                    }
                    "move_first_bterm_pin" => {
                        // The first block terminal (block order) whose first pin's first box is on
                        // `from` gets that box on `to` instead: a new PLACED pin with the box, the old
                        // pin destroyed (`dbBPin_create`, `dbBox_create`, `setPlacementStatus`,
                        // `dbBPin_destroy`). No callback is registered outside a bracket.
                        if incremental.is_some() {
                            return Err(Fail::Refused("a block pin moved inside an incremental bracket is not modelled".into()));
                        }
                        let (from, to) = (s("from")?, s("to")?);
                        let number = db.layer_get_number(from) as i64;
                        for bterm in db.bterm_names() {
                            let Some(&(layer, x0, y0, x1, y1)) = db.bpin_layer_boxes(&bterm, 0).map_err(err)?.first() else { continue };
                            if layer != number {
                                continue;
                            }
                            // The terminal is left with the one new pin either way; the old one is
                            // PLACED (never FIXED) in every design this runs on — asserted.
                            if db.bpin_get_placement_status(&bterm, 0) == "FIRM" || db.bpin_get_placement_status(&bterm, 0) == "LOCKED" || db.bpin_get_placement_status(&bterm, 0) == "FIXED" {
                                return Err(Fail::Refused(format!("moving the fixed pin of {bterm} is not modelled")));
                            }
                            if db.bterm_clear_unfixed_bpins(&bterm).map_err(err)? != 1 {
                                return Err(Fail::Refused(format!("block terminal {bterm} has more than one pin — not modelled")));
                            }
                            let idx = db.create_bterm_pin(&bterm, to, (x0, y0, x1, y1)).map_err(err)?;
                            db.bpin_set_placement_status(&bterm, idx, "PLACED").map_err(err)?;
                            break;
                        }
                    }
                    other => return Err(Fail::Refused(format!("odb {other} is not modelled"))),
                }
                let cb = incremental.as_mut().map(|d| d.take_trace()).unwrap_or_default();
                if let (Ok(path), false) = (vyges_grt::dbg::cugr_out().ok_or(()), cb.is_empty()) {
                    let mut f = std::fs::OpenOptions::new().create(true).append(true).open(&path).map_err(at(&path))?;
                    std::io::Write::write_all(&mut f, (cb.join("\n") + "\n").as_bytes()).map_err(err)?;
                }
            }
            "write_guides" => write_guides(step["path"].as_str().ok_or_else(|| err("path"))?, &guides)?,
            // The database as `global_route` leaves it — what `detailed_route` then reads: every
            // net's guides (`saveGuides`, in segment order), the gcell grid (`updateDbCongestion`)
            // and the `grt_use_cugr` property. The routing layers are already in it
            // (`set_routing_layers` writes them as it runs).
            // ⚠️ Not written: the grid's per-gcell capacity and usage (congestion) — nothing in the
            // suite reads them back; the detailed router reads only the grid's patterns.
            "write_db" => {
                let path = step["path"].as_str().ok_or_else(|| err("path"))?;
                let nets: Vec<vyges_grt::NetGuides> =
                    db_guides.iter().map(|(net, g)| vyges_grt::NetGuides { net: net.clone(), guides: g.clone(), jumper_count: 0 }).collect();
                vyges_grt::apply_guides(&mut db, &nets).map_err(at(path))?;
                if let Some((x, y)) = gcell_grid {
                    db.block_reset_gcell_grid(x, y).map_err(at(path))?;
                }
                if let Some(u) = used_cugr {
                    db.block_set_bool_property("grt_use_cugr", u).map_err(at(path))?;
                }
                db.write(path).map_err(at(path))?;
            }
            other => return Err(Fail::Refused(format!("step {other:?} is not modelled"))),
        }
    }
    Ok(json!({ "status": "routed", "global_route": calls, "log": log.0.lines() }))
}

// On Linux the whole binary (Rust, C and C++) allocates through TCMalloc, as the reference does: naming
// the crate links it in place of `malloc` and `operator new`. See Cargo.toml for the pin.
// Not when this file is built into the library as `cli_main` (feature `suite`): the suite's binaries link
// it themselves.
// Not without feature `tcmalloc` either (`cli-core` alone: the system allocator, for profiling).
#[cfg(all(feature = "tcmalloc", not(feature = "suite")))]
extern crate vyges_tcmalloc_lib;

pub fn main() -> ExitCode {
    // ⛔ First: the old variables onto their debug groups, before any Logger or stage exists.
    vyges_grt::dbg::register_aliases();
    let args: Vec<String> = std::env::args().skip(1).collect();
    // `-o FILE` — the value is consumed here so it never reaches the positional scan.
    let mut out: Option<String> = None;
    let mut positional: Vec<&str> = Vec::new();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "-o" => match args.get(i + 1) {
                Some(v) => {
                    out = Some(v.clone());
                    i += 1;
                }
                None => {
                    eprintln!("vyges-grt: -o needs a FILE");
                    return ExitCode::from(2);
                }
            },
            // ⚠️ Accepted and ignored — the report is JSON either way. The descriptor says
            // `emits_json`, so a registry caller appends `--json`.
            "--json" => {}
            a => positional.push(a),
        }
        i += 1;
    }
    let (report, code) = match positional.as_slice() {
        ["route", path] => {
            // ⛔ Before any database exists: libodb then logs to the events trail (stderr) only, and
            // stdout carries nothing but the JSON report a caller parses.
            vyges_opendb::init_events_logging();
            let job: Value = match std::fs::read_to_string(path).map_err(|e| e.to_string()).and_then(|t| serde_json::from_str(&t).map_err(|e| e.to_string())) {
                Ok(j) => j,
                Err(e) => {
                    eprintln!("vyges-grt: {path}: {e}");
                    return ExitCode::from(2);
                }
            };
            match run(&job) {
                Ok(mut report) => {
                    let calls = report["global_route"].as_array().cloned().unwrap_or_default();
                    let (status, code) = settle(produced_anything(&job), &calls);
                    report["status"] = json!(status);
                    match status {
                        // ⛔ Every step ran and none produced anything, or no global_route found a net
                        // to route: not a pass.
                        "vacuous" if produced_anything(&job) => {
                            report["reason"] = json!("GRT-0007: the design has no routable net (none with at least 2 terms); nothing was routed");
                            // The files were still written (empty of routes): say so.
                            report["files_written"] = json!(files_written(&job, None));
                            report["guides_written"] = json!(files_written(&job, Some("write_guides")));
                        }
                        "vacuous" => report["reason"] = json!("no step produced anything: no global_route and no file written"),
                        _ => {
                            report["files_written"] = json!(files_written(&job, None));
                            report["guides_written"] = json!(files_written(&job, Some("write_guides")));
                        }
                    }
                    (report, code)
                }
                Err(Fail::Refused(why)) => (json!({ "status": "refused", "reason": why }), 3),
                Err(Fail::Error(why)) => (json!({ "status": "error", "reason": why }), 2),
            }
        }
        ["--describe"] => {
            println!("{}", describe());
            return ExitCode::SUCCESS;
        }
        ["--version"] | ["-V"] => {
            println!("vyges-grt {} ({})\nCopyright (c) Vyges. Apache-2.0.", env!("CARGO_PKG_VERSION"), env!("VYGES_GIT_SHA"));
            return ExitCode::SUCCESS;
        }
        ["--help"] | ["-h"] => {
            print!("{USAGE}");
            return ExitCode::SUCCESS;
        }
        _ => {
            eprint!("{USAGE}");
            return ExitCode::from(2);
        }
    };
    let calls = report["global_route"].as_array().map(Vec::len).unwrap_or(0);
    let nets: u64 = report["global_route"].as_array().map(|v| v.iter().filter_map(|c| c["nets"].as_u64()).sum()).unwrap_or(0);
    let files = report["files_written"].as_array().map(Vec::len).unwrap_or(0);
    events::outcome(report["status"].as_str().unwrap_or("error"), "routed", report["reason"].as_str(), &format!("global_route calls={calls} nets={nets} files_written={files}"));
    match out {
        Some(p) => {
            if let Err(e) = std::fs::write(&p, format!("{report}\n")) {
                eprintln!("vyges-grt: {p}: {e}");
                return ExitCode::from(2);
            }
        }
        None => println!("{report}"),
    }
    ExitCode::from(code)
}

/// `read_sdc` (`path`, its `text` and any constraint command applied after it) through loom into
/// `set_propagated_clock [all_clocks]` after a `read_sdc`, as lines appended to the constraints it
/// read: one `[get_clocks <name>]` per clock defined so far, in definition order. Rule (`all_clocks`
/// is the clocks defined when the command runs; `Sdc::setPropagatedClock` marks each): every clock
/// then times propagated, its latency from the clock network rather than ideal.
fn propagated_clock_lines(names: &[String]) -> String {
    names.iter().map(|n| format!("\nset_propagated_clock [get_clocks {{{n}}}]\n")).collect()
}

/// the per-scene timer: the mode's constraints for every scene, read against the netlist as it
/// stands (its queries see every instance; the simulation its linked view) with the design's
/// constant nets. Each clock's source port reaches the clock network.
fn read_scene_sdc(db: &Db, opts: &mut RouteOptions, path: &str, text: &str) -> Result<(), Fail> {
    let timing = opts.timing.as_ref().ok_or_else(|| Fail::Refused("read_sdc before a liberty library".into()))?;
    let netlist = vyges_grt::timer::timer_netlist(db, opts);
    let constant_nets = vyges_grt::timer::constant_nets(db, &netlist).map_err(Fail::Refused)?;
    let read = vyges_loom::sdc::ReadOpts { base_dir: std::path::Path::new(path).parent().map(|p| p.to_path_buf()), ..Default::default() };
    let s = vyges_loom::sdc::Sdc::parse_with_opts(text, &vyges_sta::load::sdc_design(&netlist, &timing.libs), &read).map_err(|e| Fail::Refused(format!("{path}: {}", e.0)))?;
    let slices = opts.scenes.slices(timing);
    let design = vyges_sta::load::Design { netlist: vyges_grt::timer::linked_view(&netlist, &slices), constant_nets };
    let c = vyges_sta::scenes::mode_constraints(&s, vyges_sta::scenes::DesignRef::Design(&design), &slices, opts.scenes.link).map_err(|e| Fail::Refused(format!("read_sdc {path}: {e}")))?;
    for clock in &c.sdc.clocks {
        if !clock.source.is_empty() && !opts.clock_sources.contains(&clock.source) {
            opts.clock_sources.push(clock.source.clone());
        }
    }
    opts.scenes.constraints = Some(c);
    // the router's reads take this netlist while the design is not edited (one network view)
    opts.timer_netlist = Some(netlist);
    Ok(())
}

/// The timer's inputs, made on first use: every liberty file read so far, parsed for timing, and
/// with `corners` (`define_corners`) each scene's libraries (`-corner`), in read order. The link
/// scene is the first library's.
fn timing_of<'a>(opts: &'a mut RouteOptions, texts: &[(String, String, Option<usize>)], corners: &[String]) -> Result<&'a mut vyges_grt::timer::Timing, Fail> {
    if opts.timing.is_none() {
        let mut libs = Vec::new();
        let mut scene_libs: Vec<Vec<vyges_sta::liberty::Library>> = vec![Vec::new(); corners.len()];
        let mut link = None;
        for (path, text, corner) in texts {
            let g = vyges_sta::liberty_parse::parse(text).map_err(|e| Fail::Refused(format!("{path}: {e}")))?;
            let lib = vyges_sta::liberty::Library::read(&g).map_err(|e| Fail::Refused(format!("{path}: {e}")))?;
            if let Some(c) = *corner {
                scene_libs[c].push(lib.clone());
            }
            if link.is_none() {
                link = Some(corner.unwrap_or(0));
            }
            libs.push(lib);
        }
        if libs.is_empty() {
            return Err(Fail::Refused("a clock period with no liberty library to time it".into()));
        }
        if let Some(k) = scene_libs.iter().position(Vec::is_empty) {
            return Err(Fail::Refused(format!("corner {}: no liberty library", corners[k])));
        }
        opts.scenes = vyges_grt::timer::Scenes { libs: scene_libs, link: link.unwrap_or(0), constraints: None };
        // a scene left as read is timed on its own graph: correct, but its edges follow its own
        // libraries' arc order where the reference's follow the link's
        for why in opts.scenes.align_order() {
            eprintln!("vyges-grt: scene graph built on its own: {why}");
        }
        opts.timing = Some(vyges_grt::timer::Timing { libs, constraints: Default::default(), sdc: None });
    }
    Ok(opts.timing.as_mut().expect("just made"))
}

/// `estimate_parasitics -placement` (corner 0) as the timer reads it: each estimated net's network,
/// or `None` where the estimator makes none (EST-0018: a corner with no signal wire capacitance).
fn placement_networks(db: &Db, rc: &mut vyges_est::rc::Rc, opts: &RouteOptions) -> Result<Option<BTreeMap<String, vyges_est::network::Parasitic>>, Fail> {
    use vyges_est::placement::{estimate_wire_parasitics, Decision, Timing};
    let tech = db.tech_get_name();
    let zero = (0..rc.scenes.len()).any(|k| {
        let v = rc.resolved(&tech, k);
        (v[2] + v[3]) / 2.0 == 0.0
    });
    if zero || rc.resolve(&tech, |w| &w.signal_cap).is_empty() {
        return Ok(None);
    }
    rc.sort_clk_and_signal_layers();
    let propagated = opts.timing.as_ref().is_some_and(|t| t.constraints.propagated);
    let timing = Timing { liberty: opts.liberty.as_ref(), clock_sources: opts.clock_sources.clone(), propagated };
    let nets = estimate_wire_parasitics(db, &timing, 0.3, &est_stt).map_err(err)?;
    let mut out = BTreeMap::new();
    for n in &nets {
        let g = match &n.decision {
            Decision::Tree { tree, non_leaf_clock, .. } => {
                let cx = vyges_est::network::NetCtx { db, rc, tech: &tech, corner: 0, is_clk: *non_leaf_clock };
                vyges_est::network::make_steiner_parasitic(&cx, &n.net, tree).map_err(err)?
            }
            Decision::Pad { pins } => vyges_est::network::make_pad_parasitic(db, pins).map_err(err)?,
            _ => continue,
        };
        out.insert(n.net.clone(), g);
    }
    Ok(Some(out))
}

/// `global_route -congestion_only` (OpenROAD #12441, in the b6cfa691 pin). The Tcl refuses it with
/// an incremental bracket (GRT-0344, the conflicting flags joined by `, `); `globalRoute` refuses it
/// with CUGR (GRT-0340). Otherwise the 2D estimate it stops at (FastRoute's run up to the first
/// L-route rip-up, then the 2D overflow and GRT-0341) is NOT modelled here: refused by name.
fn congestion_only_check(step: &Value) -> Result<(), Fail> {
    if step["congestion_only"].as_bool() != Some(true) {
        return Ok(());
    }
    if let Some(which) = step["incremental"].as_str() {
        return Err(Fail::Error(format!("[ERROR GRT-0344] -congestion_only cannot be used with -{which}_incremental.")));
    }
    if step["use_cugr"].as_bool() == Some(true) {
        return Err(Fail::Error("[ERROR GRT-0340] -congestion_only routes with FastRoute, not CUGR.".into()));
    }
    Err(Fail::Refused("global_route -congestion_only (the 2D congestion estimate) is not modelled".into()))
}

/// The Tcl's GRT-0717 (OpenROAD #12450, in the b6cfa691 pin): a call with `-use_cugr` that also
/// gives `-resistance_aware`, `-res_aware_nets_percentage` or `-critical_nets_percentage` is
/// warned that those are FastRoute's — after the flags are set, before `-congestion_only` is read.
fn cugr_ignores_fastroute_flags(step: &Value) -> bool {
    step["use_cugr"].as_bool() == Some(true)
        && (step["resistance_aware"].as_bool() == Some(true) || step["res_aware_nets_percentage"].is_number() || step["critical_nets_percentage"].is_number())
}

/// `GlobalRouter::endIncremental`'s first check: an `-end_incremental` with no `-start_incremental`
/// before it is the reference's error GRT-1255 (OpenROAD #12417, in the b6cfa691 pin; it crashed
/// before), not a refusal.
type NamedGuides = Vec<(i32, i32, i32, i32, String)>;
type GuideEco = vyges_grt::callbacks::GuideEco<(Vec<vyges_grt::Guide>, NamedGuides)>;

/// `saveGuides` on one net: its guides replaced (`clearGuides`, then `dbGuide::create`), journaled
/// when an ECO is open (see [`vyges_grt::callbacks::GuideEco`]).
fn put_guides(db_guides: &mut BTreeMap<String, Vec<vyges_grt::Guide>>, guides: &mut BTreeMap<String, NamedGuides>, eco: &mut GuideEco, net: &str, g: Vec<vyges_grt::Guide>, named: NamedGuides) {
    if eco.is_open() {
        let old = db_guides.get(net).map(|d| (d.clone(), guides.get(net).cloned().unwrap_or_default()));
        let had = db_guides.get(net).is_some_and(|d| !d.is_empty());
        eco.replaced(net, old.as_ref(), had);
    }
    db_guides.insert(net.to_string(), g);
    guides.insert(net.to_string(), named);
}

fn end_incremental_bracket(incremental: &mut Option<vyges_grt::callbacks::DirtyNets>) -> Result<vyges_grt::callbacks::DirtyNets, Fail> {
    incremental.take().ok_or_else(|| Fail::Error("[ERROR GRT-1255] global_route -end_incremental requires a prior global_route -start_incremental.".into()))
}

#[cfg(test)]
mod tests {
    // Upstream rules (OpenROAD #12441): `-congestion_only` with an incremental bracket is the
    // Tcl's GRT-0344, with CUGR `globalRoute`'s GRT-0340; alone it is refused by name (the 2D
    // estimate is not modelled); without it nothing changes.
    // Upstream rule (GlobalRouter.tcl, OpenROAD #12450): GRT-0717 fires only on a `-use_cugr` call
    // that also names a FastRoute-only timing flag; `-resistance_aware` counts only when present.
    #[test]
    fn a_cugr_call_with_a_fastroute_timing_flag_is_warned() {
        use serde_json::json;
        assert!(super::cugr_ignores_fastroute_flags(&json!({"use_cugr": true, "critical_nets_percentage": 0.0})));
        assert!(super::cugr_ignores_fastroute_flags(&json!({"use_cugr": true, "resistance_aware": true})));
        assert!(super::cugr_ignores_fastroute_flags(&json!({"use_cugr": true, "res_aware_nets_percentage": 20.0})));
        assert!(!super::cugr_ignores_fastroute_flags(&json!({"use_cugr": true, "resistance_aware": false})));
        assert!(!super::cugr_ignores_fastroute_flags(&json!({"critical_nets_percentage": 30.0})));
    }

    #[test]
    fn congestion_only_is_checked_then_refused() {
        use serde_json::json;
        assert!(super::congestion_only_check(&json!({"cmd": "global_route"})).is_ok());
        match super::congestion_only_check(&json!({"congestion_only": true, "incremental": "start"})) {
            Err(super::Fail::Error(m)) => assert_eq!(m, "[ERROR GRT-0344] -congestion_only cannot be used with -start_incremental."),
            _ => panic!("GRT-0344"),
        }
        match super::congestion_only_check(&json!({"congestion_only": true, "use_cugr": true})) {
            Err(super::Fail::Error(m)) => assert_eq!(m, "[ERROR GRT-0340] -congestion_only routes with FastRoute, not CUGR."),
            _ => panic!("GRT-0340"),
        }
        assert!(matches!(super::congestion_only_check(&json!({"congestion_only": true})), Err(super::Fail::Refused(_))));
    }

    // Upstream rule (`endIncremental`, OpenROAD #12417): no started bracket is GRT-1255, an error
    // with the reference's text (upstream test incremental_end_without_start).
    #[test]
    fn end_incremental_without_start_is_grt_1255() {
        let mut none = None;
        match super::end_incremental_bracket(&mut none) {
            Err(super::Fail::Error(m)) => assert_eq!(m, "[ERROR GRT-1255] global_route -end_incremental requires a prior global_route -start_incremental."),
            _ => panic!("an error"),
        }
        let mut started = Some(vyges_grt::callbacks::DirtyNets::default());
        assert!(super::end_incremental_bracket(&mut started).is_ok());
        assert!(started.is_none(), "the bracket is closed");
    }

    #[test]
    fn violation_blocks_span_other_tracers_lines() {
        let p = std::env::temp_dir().join(format!("vyg-viol-{}.ant", std::process::id()));
        std::fs::write(
            &p,
            "VYGA|viol|a|level=2|excess=1.1|diodes=1|gates=u1/A,\n\
             VYGC|1|b|shape|x\n\
             VYGA|viol|b|level=2|excess=1.2|diodes=1|gates=u2/B,\n\
             [INFO GRT-0012] Found 2 antenna violations.\n\
             VYGA|viol|a|level=3|excess=1.3|diodes=2|gates=u1/A,\n",
        )
        .unwrap();
        let Ok(b) = read_violation_blocks(p.to_str().unwrap()) else { panic!("read failed") };
        std::fs::remove_file(&p).ok();
        // one checker call's two violations stay one block across the checker's own trace line;
        // an ordinary log line still ends it
        assert_eq!(b.iter().map(Vec::len).collect::<Vec<_>>(), [2, 1]);
        assert_eq!(b[0][1].0, "b");
    }

    use super::*;

    // Rule: a pass word never comes from a run that did nothing; a run that routed nothing because
    // every routable net was already wired is `up_to_date`, with the count that proves the check.
    #[test]
    fn a_run_settles_as_routed_up_to_date_or_vacuous() {
        let call = |nets: u64, wired: u64| json!({ "nets": nets, "already_wired": wired });
        assert_eq!(settle(false, &[]), ("vacuous", 2));
        assert_eq!(settle(true, &[call(12, 0)]), ("routed", 0));
        assert_eq!(settle(true, &[call(0, 14286)]), ("up_to_date", 0));
        // one call routed something: not up to date
        assert_eq!(settle(true, &[call(0, 5), call(3, 0)]), ("routed", 0));
        // nothing routed and nothing already wired: no evidence of a check, so not up_to_date
        assert_eq!(settle(true, &[call(0, 0)]), ("routed", 0));
        // a job that only writes files (no global_route) stays routed
        assert_eq!(settle(true, &[]), ("routed", 0));
        // GRT-0007: no global_route found a routable net — nothing routed, nothing checked
        let none = json!({ "nets": 0, "already_wired": 0, "routable_nets": 0 });
        assert_eq!(settle(true, std::slice::from_ref(&none)), ("vacuous", 2));
        // ...but one call that did route keeps the run routed
        assert_eq!(settle(true, &[none, call(4, 0)]), ("routed", 0));
    }
}

#[cfg(test)]
mod descriptor_args_tests {
    use super::DESCRIBE;
    /// Every advertised input reaches the command line, and every command-line token is
    /// advertised -- for the main operation and each `tools[]` entry. `vyges mcp` builds the
    /// argv from these and refuses an argument the template would drop; 0.1.51 shipped inputs
    /// that never arrived (ifp's die area, ppl's layers, fin's rules).
    #[test]
    fn every_advertised_input_reaches_the_command_line() {
        use std::collections::BTreeSet;
        let d: serde_json::Value = serde_json::from_str(DESCRIBE).expect("descriptor is valid JSON");
        let mut ops = vec![d.clone()];
        ops.extend(d["tools"].as_array().cloned().unwrap_or_default());
        for op in &ops {
            let inv = &op["invocation"];
            let mut used: BTreeSet<String> = inv["args_template"]
                .as_array()
                .expect("an args_template")
                .iter()
                .filter_map(|t| t.as_str())
                .filter(|t| t.starts_with('{') && t.ends_with('}'))
                .map(|t| t[1..t.len() - 1].to_string())
                .collect();
            if let Some(o) = inv.get("optional") {
                let o = o.as_array().expect("invocation.optional is an array of {arg, flag}");
                used.extend(o.iter().map(|x| x["arg"].as_str().expect("an arg").to_string()));
            }
            let props: BTreeSet<String> = op["inputs"]["properties"]
                .as_object()
                .expect("inputs.properties")
                .keys()
                .cloned()
                .collect();
            assert_eq!(used, props, "{}: command line vs advertised inputs", op["name"]);
        }
    }
}

#[cfg(test)]
mod propagated_tests {
    /// Rule (`set_propagated_clock [all_clocks]` marks every clock defined so far propagated): the
    /// lines appended to a read SDC make each clock propagated in the timer's constraints. The probe
    /// that found it: an ideal clock left every slack off by its clock-tree latency.
    #[test]
    fn propagated_clock_lines_mark_every_clock_propagated() {
        let names = vec!["core_clock".to_string(), "aux".to_string()];
        let text = format!("create_clock -name core_clock -period 10 [get_ports clk]\ncreate_clock -name aux -period 20 [get_ports clk2]\n{}", super::propagated_clock_lines(&names));
        let s = vyges_loom::sdc::Sdc::parse(&text).expect("parse");
        let named: Vec<String> = s.propagated.iter().flat_map(|o| o.names.iter().cloned()).collect();
        assert_eq!(named, names);
        assert!(s.propagated.iter().all(|o| o.accessor == "get_clocks"));
    }
}
