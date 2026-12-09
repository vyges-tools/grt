// SPDX-License-Identifier: Apache-2.0
//! The global router's side of `global_route -use_cugr` (`GlobalRouter::initCUGR`), over the
//! database.

use std::collections::BTreeSet;

use vyges_opendb::Db;

use super::pattern_route::SteinerBuilder;
use super::read::read_design_facts;
use super::init_cugr::{init_cugr_sequence, InitCugrStages};
use super::{init, Cugr, StageError};
use crate::driver::get_min_max_layer;
use crate::global_route::RouteOptions;
use crate::init::{is_non_leaf_clock, ITermClockFacts};
use crate::pins::{find_nets, NetCandidate};
use crate::read::{read_nets, read_tech};

type Res<T> = Result<T, Box<dyn std::error::Error>>;

/// The router after `initCUGR`, with what its callers report.
pub struct CugrInit {
    pub cugr: Cugr,
    pub min_routing_layer: i32,
    pub max_routing_layer: i32,
    pub clock_nets: BTreeSet<String>,
    /// `initCUGR`'s lines, in its order: the grid, track, macro/blockage, clock-net and degree
    /// reports (verbose) and the net-discovery messages (GRT-0309 is gone since OpenROAD #12450).
    pub log: Vec<crate::log::Msg>,
}

/// [`InitCugrStages`] on the database.
struct InitCugrDb<'a> {
    db: &'a mut Db,
    opts: &'a RouteOptions,
    tech: crate::read::TechFacts,
    min: i32,
    max: i32,
    block_max: i32,
    log: Vec<crate::log::Msg>,
    db_nets: Vec<crate::read::NetFacts>,
    admitted: Vec<usize>,
    clock_nets: BTreeSet<String>,
    cugr: Option<Cugr>,
}

impl InitCugrStages for InitCugrDb<'_> {
    fn init_routing_grid(&mut self) -> Res<()> {
        // Shared with initFastRoute.
        let setup = crate::global_route::setup_options(&self.tech, self.min, self.max, self.opts);
        crate::global_route::init_routing_grid(self.db, &self.tech, self.min, self.max, self.block_max, &setup, &mut self.log)?;
        Ok(())
    }

    fn compute_user_global_adjustments(&mut self) -> Res<()> {
        if self.opts.adjustment != 0.0 {
            for l in self.min..=self.max {
                let name = self.tech.routing_layers.iter().find(|r| r.routing_level == l).map(|r| r.name.clone()).ok_or("a routing level with no layer")?;
                if self.db.layer_get_layer_adjustment(&name) == 0.0 {
                    self.db.layer_set_layer_adjustment(&name, self.opts.adjustment)?;
                }
            }
        }
        Ok(())
    }

    fn report_macros_and_blockages(&mut self) -> Res<()> {
        report_macros_and_blockages(self.db, self.min, self.max, self.opts.verbose, &mut self.log)
    }

    fn init_nets(&mut self) -> Res<()> {
        let mut found = 0;
        if let Some(lib) = &self.opts.liberty {
            for net in crate::clk_network::find_clk_nets(self.db, lib, &self.opts.clock_sources)? {
                self.db.net_set_sig_type(&net, "CLOCK")?;
                found += 1;
            }
        }
        crate::init::report_clock_nets(self.opts.verbose, found, &mut self.log);
        // findNets: the block's nets, or set_nets_to_route's.
        let all = read_nets(self.db);
        self.db_nets = crate::global_route::find_nets_list(&all, self.opts.nets_to_route.as_deref())?.into_iter().cloned().collect();
        let candidates: Vec<NetCandidate> = self
            .db_nets
            .iter()
            .map(|n| NetCandidate {
                name: n.name.clone(),
                is_supply: n.is_supply(),
                is_special: n.is_special,
                term_count: n.term_count,
                has_special_wires: n.has_special_wires,
                connected_by_abutment: n.connected_by_abutment,
            })
            .collect();
        self.admitted = find_nets(&candidates, self.opts.skip_large_fanout, &mut self.log);
        Ok(())
    }

    fn find_clock_nets(&mut self) {
        let no_liberty = ITermClockFacts { has_liberty_port: false, is_reg_clk: false, cell_is_pad: false };
        for &i in &self.admitted {
            let n = &self.db_nets[i];
            let facts: Vec<ITermClockFacts> = match &self.opts.liberty {
                Some(lib) if n.sig_type == "CLOCK" => n.iterms.iter().map(|(inst, mterm)| lib.iterm_facts(&self.db.inst_master(inst), mterm)).collect(),
                _ => vec![no_liberty; n.iterms.len()],
            };
            if is_non_leaf_clock(n.sig_type == "CLOCK", &facts) {
                self.clock_nets.insert(n.name.clone());
            }
        }
    }

    fn report_net_degree(&mut self) {
        // computeNetDegree's gate — the initNetlist one (stacked vias read as false, as on the
        // FastRoute path).
        let degrees: Vec<(usize, bool)> = self
            .admitted
            .iter()
            .map(|&i| {
                let n = &self.db_nets[i];
                let p = n.term_count.max(0) as usize;
                (p, crate::netlist::makes_fastroute_net(p, n.has_wire, || false))
            })
            .collect();
        crate::netlist::report_net_degree(&degrees, self.opts.verbose, &mut self.log);
    }

    fn cugr_init(&mut self) -> Res<()> {
        let (facts, drivers) = read_design_facts(self.db, &self.clock_nets)?;
        // initCUGR: setSkipLargeFanoutNets(skip_large_fanout_), setSelectedNets(nets_to_route_).
        let selection = super::design::NetSelection {
            selected: self.opts.nets_to_route.iter().flatten().cloned().collect(),
            skip_large_fanout: self.opts.skip_large_fanout,
        };
        let mut cugr = init(&facts, &drivers, self.min, self.max, &selection).map_err(|e| format!("{e:?}"))?;
        // CUGR::init: the grid graph, then initLayerRC.
        init_layer_rc(self.db, self.opts, &mut cugr, &mut self.log)?;
        self.cugr = Some(cugr);
        Ok(())
    }
}

/// `updateCriticality`'s per-terminal reads, for every terminal of the router's nets: an instance
/// terminal's liberty port in the link libraries (the first holding its master) gives its
/// capacitance (`LibertyPort::capacitance()`: the largest over transitions and min/max) and its
/// drive resistance (`driveResistance()`); a port its SDC external pin load (the largest over
/// transitions, max) and, driven by `set_driving_cell`, that cell port's drive resistance. A
/// terminal with no liberty port is left out (it reads 0).
fn pin_loads(db: &Db, opts: &RouteOptions, cugr: &Cugr) -> Res<std::collections::HashMap<String, (f32, f32)>> {
    let mut out = std::collections::HashMap::new();
    let Some(timing) = &opts.timing else { return Ok(out) };
    let slices = opts.scenes.slices(timing);
    let link: &[vyges_sta::liberty::Library] = slices.get(opts.scenes.link).copied().unwrap_or(&[]);
    let cell = |name: &str| link.iter().find_map(|l| l.cells.get(name));
    let env = opts.scenes.constraints.as_ref().and_then(|c| c.envs.first());
    for n in &cugr.nets {
        for iterm in db.net_iterms(&n.name) {
            let Some((inst, term)) = iterm.rsplit_once('/') else { continue };
            let Some(c) = cell(&db.inst_get_master(inst)) else { continue };
            let Some(port) = c.port(term) else { continue };
            let cap = port.capacitance.iter().flatten().fold(0.0f32, |m, &v| m.max(v));
            out.insert(format!("I:{iterm}"), (cap, c.drive_resistance(term)));
        }
        for bterm in db.net_bterms(&n.name) {
            let (mut cap, mut drive) = (0.0f32, 0.0f32);
            if let Some(env) = env {
                if let Some(pc) = env.port_pin_cap.get(&bterm) {
                    cap = pc.iter().filter_map(|rf| rf[1]).fold(0.0f32, f32::max);
                }
                if let Some(d) = env.input_drive.get(&bterm) {
                    drive = cell(&d.cell).map_or(0.0, |c| c.drive_resistance(&d.to_port));
                }
            }
            out.insert(format!("B:{bterm}"), (cap, drive));
        }
    }
    Ok(out)
}

/// `upstreamCriticality(net)` (OpenROAD #12450, in the b6cfa691 pin): a net new to the router
/// takes the criticality of the net it was split from.
///
/// Upstream rules: up to 8 hops, from the net: its first output terminal (`getFirstOutput`: the
/// first instance terminal of type OUTPUT that is not a supply pin; none → 0); that instance's
/// liberty cell must be a buffer or an inverter (else 0); its first input-signal terminal (INPUT
/// or INOUT, not supply, in the master's terminal order) with a net (none → 0); a net the router
/// already holds gives its criticality, otherwise the walk continues from it.
pub fn upstream_criticality(db: &Db, opts: &RouteOptions, cugr: &Cugr, index: &std::collections::HashMap<String, usize>, net: &str, mut trace: Option<&mut Vec<String>>) -> Res<f32> {
    const MAX_UPSTREAM_HOPS: usize = 8;
    let Some(timing) = &opts.timing else { return Ok(0.0) };
    let slices = opts.scenes.slices(timing);
    let link: &[vyges_sta::liberty::Library] = slices.get(opts.scenes.link).copied().unwrap_or(&[]);
    let cell = |name: &str| link.iter().find_map(|l| l.cells.get(name));
    let supply = |master: &str, term: &str| -> Res<bool> {
        Ok(db.master_mterms(master)?.iter().any(|(n, sig)| n == term && (sig == "POWER" || sig == "GROUND")))
    };
    let mut current = net.to_string();
    for hop in 0..MAX_UPSTREAM_HOPS {
        let mut driver = None;
        for iterm in db.net_iterms(&current) {
            let Some((inst, term)) = iterm.rsplit_once('/') else { continue };
            let master = db.inst_get_master(inst);
            let io = db.master_mterm_io(&master)?;
            if io.iter().any(|(n, t)| n == term && t == "OUTPUT") && !supply(&master, term)? {
                driver = Some((inst.to_string(), master));
                break;
            }
        }
        let Some((inst, master)) = driver else { return Ok(0.0) };
        match cell(&master) {
            Some(c) if c.is_buffer() || c.is_inverter() => {}
            _ => return Ok(0.0),
        }
        let mut input_net = None;
        for (term, io) in db.master_mterm_io(&master)? {
            if (io == "INPUT" || io == "INOUT") && !supply(&master, &term)? {
                let n = db.iterm_get_net(&inst, &term);
                if !n.is_empty() {
                    input_net = Some(n);
                    break;
                }
            }
        }
        let Some(input) = input_net else { return Ok(0.0) };
        if let Some(&k) = index.get(&input) {
            let c = cugr.nets[k].criticality;
            if let Some(t) = trace.as_deref_mut() {
                t.push(format!("VYGD|upstream|{net}|{hop}|{:08x}", c.to_bits()));
            }
            return Ok(c);
        }
        current = input;
    }
    Ok(0.0)
}

/// `hasTiming` (OpenROAD #12450, in the b6cfa691 pin): a liberty library AND at least one clock in
/// the constraints — a library alone no longer makes CUGR timing driven.
pub fn has_timing(opts: &RouteOptions) -> bool {
    opts.liberty.is_some() && !opts.clock_sources.is_empty()
}

/// `initLayerRC` (OpenROAD #12450, in the b6cfa691 pin), at the end of `CUGR::init`.
///
/// Upstream rules: per grid layer, the routing layer of level `layer + 1` (none: zeros); its R
/// (ohm/m) and C (F/m) from the estimator's `layerRC(layer)` — the largest over the scenes, each
/// scene falling back to the LEF ([`vyges_est::rc::layer_rc_max_of`]) — times metres per DBU
/// (`1e-6 / dbu_per_micron`); the via resistance from the cut layer just above, when that is a
/// CUT layer. Then `setLayerRC`; with timing but no delay model, GRT-0718.
fn init_layer_rc(db: &Db, opts: &RouteOptions, cugr: &mut Cugr, log: &mut dyn crate::log::Sink) -> Res<()> {
    let default_rc;
    let rc = match &opts.est_rc {
        Some(rc) => &rc.0,
        None => {
            default_rc = vyges_est::rc::Rc::new();
            &default_rc
        }
    };
    let meters_per_dbu = 1e-6 / f64::from(db.tech_get_db_units_per_micron());
    let n = cugr.grid.num_layers;
    let (mut res_per_dbu, mut cap_per_dbu, mut via_res) = (vec![0.0; n], vec![0.0; n], vec![0.0; n]);
    let levels: std::collections::BTreeMap<i32, String> = db.tech_get_layers().into_iter().filter(|l| db.layer_get_routing_level(l) > 0).map(|l| (db.layer_get_routing_level(&l), l)).collect();
    for l in 0..n {
        let Some(layer) = levels.get(&(l as i32 + 1)) else { continue };
        let (res, cap) = vyges_est::rc::layer_rc_max_of(rc, db, layer)?;
        res_per_dbu[l] = res * meters_per_dbu;
        cap_per_dbu[l] = cap * meters_per_dbu;
        let cut = db.layer_get_upper_layer(layer);
        if !cut.is_empty() && db.layer_get_type(&cut).is_ok_and(|t| t == "CUT") {
            via_res[l] = vyges_est::rc::layer_rc_max_of(rc, db, &cut)?.0;
        }
    }
    cugr.grid.set_layer_rc(res_per_dbu, cap_per_dbu, via_res, cugr.constants.delay_weight);
    if !cugr.grid.has_delay_model() && has_timing(opts) {
        log.warn("GRT", 718, "No routing layer has both resistance and capacitance; CUGR routes without wire delay cost.");
    }
    Ok(())
}

/// `initCUGR`, after `globalRoute`'s `getMinMaxLayer` (an unset max routing layer is computed and
/// WRITTEN BACK to the block): [`init_cugr_sequence`] on the database. Its lines are returned in
/// [`CugrInit::log`], in the reference's order.
pub fn init_cugr(db: &mut Db, opts: &RouteOptions) -> Res<CugrInit> {
    let tech = read_tech(db)?;
    let has_track_grid: Vec<bool> = tech.routing_layers.iter().map(|l| l.has_track_grid).collect();
    let (block_max, min, max) = get_min_max_layer(tech.block_max_routing_layer, &has_track_grid, tech.block_min_routing_layer, tech.min_layer_for_clock, tech.max_layer_for_clock)
        .ok_or("GRT-0701: the lowest routing layer has no track grid")?;
    if block_max != tech.block_max_routing_layer {
        db.block_set_max_routing_layer(block_max)?;
    }
    let mut s = InitCugrDb { db, opts, tech, min, max, block_max, log: Vec::new(), db_nets: Vec::new(), admitted: Vec::new(), clock_nets: BTreeSet::new(), cugr: None };
    init_cugr_sequence(&mut s)?;
    let cugr = s.cugr.expect("invariant: init_cugr_sequence ends with cugr_init");
    Ok(CugrInit { cugr, min_routing_layer: min, max_routing_layer: max, clock_nets: s.clock_nets, log: s.log })
}

/// `globalRoute`'s `reportResources` on the CUGR path (after `initCUGR`, before
/// `findRoutingCugr`): one row per grid layer, the original resources taken before the user's
/// adjustment (`getOriginalResources`), the derated ones the capacities as `CUGR::init` leaves them
/// (`getTotalCapacityPerLayer`), the direction the tech layer's.
pub fn report_resources_cugr(grid: &super::grid_graph::GridGraph, log: &mut dyn crate::log::Sink) {
    crate::driver::report_resources_table(&grid.resource_rows(), log);
}

/// `reportMacrosAndBlockages` on the database (verbose only): GRT-0003/0004 from
/// [`crate::init::count_macros_and_blockages`] over the block's obstructions and every instance's
/// master obstructions.
fn report_macros_and_blockages(db: &Db, min: i32, max: i32, verbose: bool, log: &mut dyn crate::log::Sink) -> Res<()> {
    if !verbose {
        return Ok(());
    }
    let level = |n: i64| db.layer_get_routing_level(&db.layer_name_by_number(n));
    let block_obs: Vec<i32> = db.obstruction_boxes()?.into_iter().map(|(n, ..)| level(n)).collect();
    let mut masters: std::collections::HashMap<String, (bool, Vec<i32>)> = std::collections::HashMap::new();
    let mut insts = Vec::new();
    for inst in db.inst_names() {
        let master = db.inst_master(&inst);
        if !masters.contains_key(&master) {
            let m = crate::read::read_master_shapes(db, &master)?;
            masters.insert(master.clone(), (m.is_block, m.obstructions.iter().map(|(l, _)| *l).collect()));
        }
        insts.push(master);
    }
    let (macros, blockages) = crate::init::count_macros_and_blockages(min, max, &block_obs, insts.iter().map(|m| (masters[m].0, masters[m].1.as_slice())));
    crate::init::report_macros_and_blockages(true, macros, blockages, log);
    Ok(())
}

/// `computeNdrCosts(net)`: 1 on every layer without a rule, from the net's non-default rule.
fn net_ndr_costs(db: &Db, net: &str, num_layers: usize) -> Res<Vec<f64>> {
    let ndr = db.net_get_non_default_rule(net);
    if ndr.is_empty() {
        return Ok(vec![1.0; num_layers]);
    }
    let rules: Vec<super::NdrRuleFacts> = db
        .ndr_layer_rules(&ndr)?
        .into_iter()
        .map(|(layer, width, spacing)| super::NdrRuleFacts {
            is_routing: db.layer_get_type(&layer).map(|t| t == "ROUTING").unwrap_or(false),
            routing_level: db.layer_get_routing_level(&layer),
            width,
            spacing,
            default_width: db.layer_get_width(&layer) as i32,
            default_pitch: db.layer_get_pitch(&layer),
        })
        .collect();
    Ok(super::ndr_costs(num_layers, &rules))
}

/// Each net's costs as `CUGR::init` leaves them, whichever command set CUGR up: its rule's
/// factors (`computeNdrCosts`), its Steiner alpha and the slack a fresh net holds. Returns the
/// alphas and that slack.
///
/// Upstream rule (OpenROAD #12450, in the b6cfa691 pin): slacks are set only with timing (a
/// liberty library and a clock, `setInitialNetSlacks` / `updateCriticalNets`); without it every
/// net keeps the 0 a new `GRNet` starts with — no refresh ever runs.
fn init_net_costs(ci: &mut CugrInit, db: &Db, opts: &RouteOptions) -> Res<(Vec<f32>, f32)> {
    let num_layers = ci.cugr.grid.num_layers;
    for n in &mut ci.cugr.nets {
        n.ndr_costs = net_ndr_costs(db, &n.name, num_layers)?;
        n.ndr_widths = net_ndr_widths(db, &n.name, num_layers)?;
        n.is_clock_sig = db.net_sigtype(&n.name) == "CLOCK";
    }
    // initCUGR: `setVerbose(verbose_)` before `init`.
    ci.cugr.verbose = opts.verbose;
    ci.cugr.has_timing = has_timing(opts);
    let constant = 0.0f32;
    let mut alphas = Vec::with_capacity(ci.cugr.nets.len());
    for n in &mut ci.cugr.nets {
        n.slack = constant;
        alphas.push(crate::global_route::net_steiner_alpha(db, opts, &n.name)?);
    }
    Ok((alphas, constant))
}

/// `computeNdrWidths(net)`: the NDR rule's wire width per routing layer (0 where it sets none);
/// EMPTY without a rule.
pub(crate) fn net_ndr_widths(db: &Db, net: &str, num_layers: usize) -> Res<Vec<i32>> {
    let ndr = db.net_get_non_default_rule(net);
    if ndr.is_empty() {
        return Ok(Vec::new());
    }
    let mut widths = vec![0; num_layers];
    for (layer, width, _) in db.ndr_layer_rules(&ndr)? {
        if !db.layer_get_type(&layer).is_ok_and(|t| t == "ROUTING") {
            continue;
        }
        let index = db.layer_get_routing_level(&layer) - 1;
        if index < 0 || index as usize >= num_layers {
            continue;
        }
        widths[index as usize] = width;
    }
    Ok(widths)
}

/// What `route_cugr` leaves.
pub struct CugrRoute {
    pub init: CugrInit,
    /// Each net's Steiner alpha, and the constant stage-1 slack (none where captured).
    pub alphas: Vec<f32>,
    pub slack: f32,
    /// The stages' log lines (GRT-0274, GRT-0277, GRT-0305, GRT-0118).
    pub log: Vec<crate::log::Msg>,
}

/// `CUGR::route(false)`: `initCUGR`, then stage 1, stage 2 (the critical nets, with timing), then
/// — each only while congested nets remain — stage 3 (detours), stage 4 (maze), stage 5 (rip-up
/// and re-route).
pub fn route_cugr(db: &mut Db, opts: &RouteOptions, call: usize, stt: SteinerBuilder<'_>, trace: Option<&mut Vec<String>>) -> Res<CugrRoute> {
    let timed = has_timing(opts);
    let oracle = opts.cugr_slacks.as_ref().map(|calls| calls.get(call));
    // With timing (a liberty library and a clock: `hasTiming`, OpenROAD #12450) CUGR reads the
    // timer at stage 1 (`setInitialNetSlacks`) and at every later refresh (`updateNetSlacks`).
    // With no capture but the timer's inputs, stage 1's read is timed here, on the placement
    // estimate's networks if the script made one, else on none (every net lumped at its pin
    // caps); the later reads ask the timer itself on CUGR's routes ([`timer_slack_source`]).
    let computed_stage1 = match (&opts.timing, oracle.is_none() && timed) {
        // After `estimate_parasitics -placement` stage 1 reads THOSE networks; otherwise none.
        (Some(timing), true) => {
            let nl = crate::timer::timer_netlist(db, opts);
            let par: std::collections::HashMap<String, vyges_sta::graph::NetParasitics> = match &opts.placement_networks {
                Some(nets) if opts.placement_parasitics => nets.iter().map(|(n, g)| (n.clone(), crate::timer::placement_network(n, g))).collect(),
                _ => std::collections::HashMap::new(),
            };
            let pin_ids = crate::timer::pin_ids(db, &nl)?;
            let by_name = crate::timer::net_slacks_on(timing, &opts.scenes, &nl, &pin_ids, &par)?;
            let m: std::collections::BTreeMap<String, f32> = by_name.into_iter().collect();
            if let Some(path) = &opts.timer_trace {
                // `C <call> <sort> <net> <bits>`, as the CUGR capture writes its reads.
                let text: String = m.iter().map(|(n, v)| format!("C {call} 0 {n} {:08x}\n", v.to_bits())).collect();
                std::fs::write(path, text)?;
            }
            Some(m)
        }
        _ => None,
    };
    if timed && oracle.is_none() && computed_stage1.is_none() {
        return Err("cugr: a clock with a liberty library — the critical-net slacks are not modelled".into());
    }
    let mut ci = init_cugr(db, opts)?;
    let (alphas, constant) = init_net_costs(&mut ci, db, opts)?;
    // The timer's slack of every net at each updateNetSlacks — the refresh before stages 2 to 5;
    // the engine sets the criticalities and demotes on them itself.
    if let Some(Some(raw)) = opts.cugr_raw_slacks.as_ref().map(|calls| calls.get(call)) {
        if timed {
            ci.cugr.raw_slacks = Some(raw.clone());
        }
    }
    if timed {
        // updateCriticality's pin caps and drive resistances, read once per critical net.
        ci.cugr.pin_loads = pin_loads(db, opts, &ci.cugr)?;
        match (oracle, computed_stage1) {
            (Some(Some(sorts)), _) => ci.cugr.sort_slacks = Some(sorts.clone()),
            (_, Some(stage1)) => {
                ci.cugr.sort_slacks = Some(vec![stage1]);
                let (source, held) = timer_slack_source(db, opts)?;
                ci.cugr.slack_source = source;
                ci.cugr.held_parasitics = held;
            }
            _ => return Err(format!("cugr: no captured slacks for CUGR call {call} — not modelled").into()),
        }
    }
    // initCUGR's lines first, then (verbose) reportResources, then the stages'.
    let mut log = std::mem::take(&mut ci.log);
    if opts.verbose {
        report_resources_cugr(&ci.cugr.grid, &mut log);
    }
    let mut trace = trace;
    // The model's records are those of `CUGR::init` — before any stage changes a net (RRR's
    // soft-NDR demotion resets its factors).
    if let Some(t) = trace.as_deref_mut() {
        t.extend(super::trace::model(&ci.cugr, ci.min_routing_layer, ci.max_routing_layer, ci.clock_nets.len()));
        // initLayerRC's model, as the reference's VYGD instrumenter prints it.
        let d = &ci.cugr.grid.delay;
        for l in 0..d.res_per_dbu.len() {
            t.push(format!("VYGD|layerrc|{l}|{:016x}|{:016x}|{:016x}", d.res_per_dbu[l].to_bits(), d.cap_per_dbu[l].to_bits(), d.via_res[l].to_bits()));
        }
        t.push(format!("VYGD|delaymodel|{:016x}|{:016x}|{:016x}|{:016x}|{:016x}|{:016x}", d.ref_cap_per_dbu.to_bits(), d.worst_res_per_dbu[0].to_bits(), d.worst_res_per_dbu[1].to_bits(), d.worst_cap_per_dbu[0].to_bits(), d.worst_cap_per_dbu[1].to_bits(), d.delay_norm.to_bits()));
    }
    // A computed stage-1 read has no later sort to give: a sort after `updateNetSlacks` (which
    // re-estimates on CUGR's routes) is refused, not an error.
    let computed = ci.cugr.sort_slacks.as_ref().is_some_and(|v| v.len() == 1) && oracle.is_none();
    let fail = |e: StageError| match e {
        StageError::Slacks(m) if computed => format!("cugr: the timer's read after updateNetSlacks on CUGR's routes is not modelled ({m})"),
        e => format!("cugr: {e:?}"),
    };
    if let Some(t) = trace.as_deref_mut() {
        t.push("VYGC|route|0".into());
    }
    let mut all: Vec<usize> = (0..ci.cugr.nets.len()).collect();
    ci.cugr.pattern_route(&mut all, &alphas, stt, &mut log, trace.as_deref_mut()).map_err(fail)?;
    // Stage 2: the nets with negative slack re-routed with the delay cost (timing and a delay
    // model only; not congestion-gated), in stage 1's sorted order.
    ci.cugr.pattern_route_critical(&all, &alphas, stt, &mut log, trace.as_deref_mut()).map_err(fail)?;
    // updateCongestedNets after stage 2 — the trace tags it stage 2.
    let mut nets = ci.cugr.congested_nets(2, trace.as_deref_mut());
    ci.cugr.pattern_route_with_detours(&mut nets, &alphas, stt, &mut log, trace.as_deref_mut()).map_err(fail)?;
    let mut nets = ci.cugr.congested_nets(3, trace.as_deref_mut());
    let options = super::RerouteOptions::default();
    ci.cugr.maze_route(&mut nets, 4, 0, &options, &mut log, trace.as_deref_mut()).map_err(fail)?;
    let mut nets = ci.cugr.congested_nets(4, trace.as_deref_mut());
    ci.cugr.iterative_rrr(&mut nets, opts.congestion_iterations, &options, &mut log, trace.as_deref_mut()).map_err(fail)?;
    // `route(false)` ends with `printStatistics` (reports only), then `captureOverflowBaseline`.
    ci.cugr.capture_overflow_baseline(trace.as_deref_mut());
    if let Some(t) = trace {
        t.push("VYGC|routed".into());
    }
    Ok(CugrRoute { init: ci, log, alphas, slack: constant })
}

/// What a CUGR `global_route` saves, and the global router's state a later command reads.
pub struct CugrGuides {
    pub guides: Vec<crate::NetGuides>,
    /// Routing level → layer name, as the guide writer names layers.
    pub layer_names: std::collections::BTreeMap<i32, String>,
    /// `routes_`: every net's route after `addRemainingGuides` (what antenna repair edits).
    pub routes: std::collections::BTreeMap<String, Vec<crate::GSegment>>,
    /// Each net as `saveGuides` reads it — its pins AFTER `updatePinAccessPoints`.
    pub net_routes: Vec<crate::NetRoute>,
    pub jumper_grid: crate::repair_antennas::JumperGrid,
    pub max_routing_layer: i32,
    pub save: crate::SaveOptions,
    /// GlobalRouter's pins per net as they stand (names kept: `updatePinAccessPoints` finds each
    /// pin's CUGR access point by terminal).
    pub pins: std::collections::BTreeMap<String, Vec<crate::pins::NetPin>>,
    /// What an incremental route re-reads: the clock nets, the routing range, the RRR budget of
    /// the last `global_route`, each net's Steiner alpha, and the constant stage-1 slack.
    pub clock_nets: BTreeSet<String>,
    pub min_routing_layer: i32,
    pub iterations: i32,
    pub alphas: Vec<f32>,
    pub slack: f32,
    /// Routable nets left out because they already have wiring (`makes_fastroute_net` false for a
    /// net of more than one pin).
    pub already_wired: usize,
}

/// The global router's tail after `CUGR::route`: `findRoutingCugr` (each net's route from CUGR,
/// then `updatePinAccessPoints`), `addRemainingGuides`, then `saveGuides`.
///
/// Upstream rules: the pins are GlobalRouter's own (`initNets(true)`), found with no FastRoute
/// capacities. A pin CUGR chose a cell for moves to the grid position of that cell's LOW corner
/// and — unless it sits above the max routing layer — to the top of its layer interval. A net CUGR
/// exports nothing for (local, or under two pins) is left to `addRemainingGuides`. Unlike
/// FastRoute's tail there is no `connectPadPins` and no `mergeSegments`, and a CUGR guide is never
/// marked congested. `isLocal` is asked of the pins AFTER they moved.
pub fn cugr_guides(db: &mut Db, opts: &RouteOptions, cugr: &Cugr, clock_nets: &BTreeSet<String>, alphas: &[f32], slack: f32) -> Res<CugrGuides> {
    use crate::findrouting::{add_remaining_guides, RemainingNet};
    // initRoutingGrid: layers, tracks and the core grid the guide boxes are cut on.
    let t = crate::global_route::setup_tech(db, opts)?;
    let db: &Db = db;
    let all = read_nets(db);
    let db_nets = crate::global_route::find_nets_list(&all, opts.nets_to_route.as_deref())?; // findNets
    let candidates: Vec<NetCandidate> = db_nets
        .iter()
        .map(|n| NetCandidate {
            name: n.name.clone(),
            is_supply: n.is_supply(),
            is_special: n.is_special,
            term_count: n.term_count,
            has_special_wires: n.has_special_wires,
            connected_by_abutment: n.connected_by_abutment,
        })
        .collect();
    // The nets and pins initNets found before CUGR ran: its lines (GRT-0280/0281 and the pin
    // checks) were written then, once — this rediscovery writes none of them again.
    let mut nets = crate::global_route::discover_net_pins(db, &t, &db_nets, &candidates, opts, None, &mut Vec::<crate::log::Msg>::new())?;
    let pin_grid = crate::pins::PinGrid {
        die: t.core.area,
        tile_size: t.core.tile_size,
        x_grids: t.core.x_grids,
        y_grids: t.core.y_grids,
        directions: t.tech.routing_layers.iter().map(|l| (l.routing_level, l.direction)).collect(),
        tracks: t.tracks.iter().map(|r| (r.layer_index, (r.location, r.track_pitch))).collect(),
        use_cugr: true,
    };
    let by_name: std::collections::HashMap<&str, usize> = cugr.nets.iter().enumerate().map(|(k, n)| (n.name.as_str(), k)).collect();
    // findRoutingCugr
    let mut routes: std::collections::BTreeMap<String, Vec<crate::GSegment>> = std::collections::BTreeMap::new();
    for (n, pins) in &mut nets {
        let Some(&k) = by_name.get(n.name.as_str()) else { continue };
        let net = &cugr.nets[k];
        let route = cugr.net_route(net);
        if !route.is_empty() {
            routes.insert(n.name.clone(), route);
        }
        for (pin, _) in pins.iter_mut() {
            update_pin_access_point(cugr, net, pin, &pin_grid, t.max_routing_layer);
        }
    }
    let grid_pins = |pins: &[(crate::pins::NetPin, bool)]| -> Vec<crate::findrouting::GridPin> { pins.iter().map(|(p, _)| (p.on_grid.0, p.on_grid.1, p.connection_layer)).collect() };
    let mut remaining = Vec::with_capacity(nets.len());
    let mut already_wired = 0usize;
    for (n, pins) in &nets {
        // Net::hasStackedVias — only a net of vias and no wire segments reads the decoded via
        // points (refused: not wired); any other wired net has none.
        let (wire_cnt, via_cnt) = (db.net_get_wire_count_wire_cnt(&n.name), db.net_get_wire_count_via_cnt(&n.name));
        if n.has_wire && wire_cnt == 0 && via_cnt > 0 {
            return Err(format!("net {}: a via-only wire — hasStackedVias' via points are not wired", n.name).into());
        }
        already_wired += usize::from(crate::already_wired(pins.len(), n.has_wire));
        remaining.push(RemainingNet { name: n.name.clone(), made: crate::makes_fastroute_net(pins.len(), n.has_wire, || false), pins: grid_pins(pins) });
    }
    add_remaining_guides(&mut routes, &remaining, t.min_routing_layer, t.max_routing_layer, db.block_get_max_routing_layer()).map_err(|e| format!("{e:?}"))?;
    // saveGuides, over the block's nets in its order.
    let net_routes: Vec<crate::NetRoute> = db
        .net_names()
        .iter()
        .filter_map(|name| {
            let (_, pins) = nets.iter().find(|(n, _)| &n.name == name)?;
            let on_grid: Vec<(i32, i32)> = pins.iter().map(|(p, _)| p.on_grid).collect();
            Some(crate::NetRoute {
                name: name.clone(),
                segments: routes.get(name).cloned().unwrap_or_default(),
                pins: pins.iter().map(|(p, _)| crate::Pin { connection_layer: p.connection_layer, on_grid_x: p.on_grid.0, on_grid_y: p.on_grid.1 }).collect(),
                is_local: on_grid.split_first().is_none_or(|(first, rest)| rest.iter().all(|p| p == first)),
            })
        })
        .collect();
    let grid = crate::Grid { tile_size: t.core.tile_size, area: t.core.area };
    let save = crate::SaveOptions { guide_is_congested: false, origin_x: opts.grid_origin.0, origin_y: opts.grid_origin.1, min_routing_layer: t.min_routing_layer };
    let guides = crate::save_guides(&net_routes, &grid, &save).map_err(|e| format!("{e:?}"))?;
    let layer_names = t.tech.routing_layers.iter().map(|l| (l.routing_level, l.name.clone())).collect();
    let jumper_grid = crate::repair_antennas::JumperGrid { grid, x_grids: t.core.x_grids, y_grids: t.core.y_grids };
    let pins = nets.iter().map(|(n, p)| (n.name.clone(), p.iter().map(|(pin, _)| pin.clone()).collect())).collect();
    Ok(CugrGuides {
        guides,
        layer_names,
        routes,
        net_routes,
        jumper_grid,
        max_routing_layer: t.max_routing_layer,
        save,
        pins,
        clock_nets: clock_nets.clone(),
        min_routing_layer: t.min_routing_layer,
        iterations: opts.congestion_iterations,
        alphas: alphas.to_vec(),
        slack,
        already_wired,
    })
}

/// `repairAntennas` in a session that routed nothing, over a database a CUGR route was saved to
/// (the block's `grt_use_cugr` property selects the engine): the global router's routes and pins
/// come from the guides, then CUGR is set up and adopts each route as the net's demand. In the
/// reference's order:
///
/// 1. `loadGuidesFromDB` (reached through `check_antennas` → `haveRoutes`): GlobalRouter's nets
///    and pins (found with no FastRoute capacities), then per net in block order each guide
///    [`box_to_global_routing`](crate::restore::box_to_global_routing), then `dedupViaSegments`,
///    `addImplicitVias`, `mergeSegments`, and `ensurePinsPositions`;
/// 2. `initCUGR` — the same model a route builds ([`init_cugr`]), each net's rule factors, the
///    constant slack; the rip-up budget is GlobalRouter's (50 unless this session set one);
/// 3. demand adoption: per net in block order that has a route, `restoreNetRoute` — a refusal
///    is counted, not an error.
///
/// Upstream rules: `ensurePinsPositions` moves a pin no restored segment covers only through the
/// database's access points — a covered one (`findCoveredAccessPoint`), or the recomputation
/// `findOnGridPositions(…, true)`, which without access points reads the same shapes `findPins`
/// read. With none in the database (the only case modelled) no pin moves. A saved CUGR guide is
/// never marked congested (`saveGuides`: `&& !use_cugr_`), so a congested guide changes nothing.
///
/// With timing, every net starts at criticality 0 and slack 0 (a fresh router); the next
/// incremental route reads the timer on the parasitics the script left (placement, or none).
///
/// ⛔ Refused rather than guessed: access points in the database, a detail-routed net
/// (`makeRouteFromWires`), a guide on a net the global router does not know (GRT-0127), and a
/// route on a net CUGR does not hold (`restoreNetRoute` re-admits it).
pub fn restore_cugr_for_repair(db: &mut Db, opts: &RouteOptions, mut trace: Option<&mut Vec<String>>) -> Res<(Cugr, CugrGuides)> {
    if db.block_access_point_count()? > 0 {
        return Err("cugr: pin access points in the database — ensurePinsPositions' access-point branch is not modelled".into());
    }
    // 1. loadGuidesFromDB
    let t = crate::global_route::setup_tech(db, opts)?;
    let mut log = Vec::new();
    let (routes, pins, order) = {
        let db: &Db = db;
        let all = read_nets(db);
        let db_nets: Vec<&crate::read::NetFacts> = all.iter().collect();
        let candidates: Vec<NetCandidate> = db_nets
            .iter()
            .map(|n| NetCandidate {
                name: n.name.clone(),
                is_supply: n.is_supply(),
                is_special: n.is_special,
                term_count: n.term_count,
                has_special_wires: n.has_special_wires,
                connected_by_abutment: n.connected_by_abutment,
            })
            .collect();
        let nets = crate::global_route::discover_net_pins(db, &t, &db_nets, &candidates, opts, None, &mut log)?;
        let pins: std::collections::BTreeMap<String, Vec<crate::pins::NetPin>> = nets.iter().map(|(n, p)| (n.name.clone(), p.iter().map(|(pin, _)| pin.clone()).collect())).collect();
        let order = db.net_names();
        let tile = t.core.tile_size;
        let block_min = db.block_get_min_routing_layer();
        let mut routes: std::collections::BTreeMap<String, Vec<crate::GSegment>> = std::collections::BTreeMap::new();
        for name in &order {
            for k in 0..db.num_net_get_guides(name) {
                let bx = (db.guide_get_box_x_min(name, k), db.guide_get_box_y_min(name, k), db.guide_get_box_x_max(name, k), db.guide_get_box_y_max(name, k));
                let layer = db.layer_get_routing_level(&db.guide_get_layer(name, k));
                let via_layer = db.layer_get_routing_level(&db.guide_get_via_layer(name, k));
                crate::restore::box_to_global_routing(bx, layer, via_layer, tile, routes.entry(name.clone()).or_default());
            }
        }
        for (name, route) in routes.iter_mut() {
            let p = pins.get(name).ok_or_else(|| format!("[ERROR GRT-0127] net_id for db_net {name} not found while updating GRT resources usage."))?;
            let grid_pins: Vec<crate::findrouting::GridPin> = p.iter().map(|p| (p.on_grid.0, p.on_grid.1, p.connection_layer)).collect();
            crate::restore::finish_loaded_route(route, &grid_pins, block_min);
        }
        // ensurePinsPositions: no access points in the database (refused above) — no pin moves.
        if let Some(tr) = trace.as_deref_mut() {
            for name in order.iter().filter(|n| routes.contains_key(*n)) {
                tr.push(super::trace::loaded_route(name, &routes[name]));
            }
            for name in order.iter().filter(|n| routes.contains_key(*n)) {
                tr.push(super::trace::loaded_pins(name, &pins[name]));
            }
        }
        (routes, pins, order)
    };
    // 2. initCUGR
    let mut ci = init_cugr(db, opts)?;
    let (alphas, constant) = init_net_costs(&mut ci, db, opts)?;
    if let Some(tr) = trace.as_deref_mut() {
        tr.extend(super::trace::model(&ci.cugr, ci.min_routing_layer, ci.max_routing_layer, ci.clock_nets.len()));
    }
    // 3. Demand adoption, per net in block order.
    let index: std::collections::HashMap<String, usize> = ci.cugr.nets.iter().enumerate().map(|(k, n)| (n.name.clone(), k)).collect();
    let mut commits = Vec::new();
    for name in &order {
        if db.net_get_wire_type(name) == "ROUTED" && !db.net_is_special(name) && db.net_has_wire(name) {
            return Err(format!("cugr: net {name} is detail-routed — makeRouteFromWires is not modelled").into());
        }
        let Some(route) = routes.get(name) else { continue };
        let Some(&k) = index.get(name) else {
            return Err(format!("cugr: net {name} has a route but CUGR does not hold it — restoreNetRoute's re-admission is not modelled").into());
        };
        let r = ci.cugr.restore_net_route(k, route, &mut commits).map_err(|e| format!("cugr: restoring net {name}: {e:?}"))?;
        if let Some(tr) = trace.as_deref_mut() {
            tr.extend(super::trace::carry_restore(name, &r, ci.cugr.nets[k].criticality));
            tr.push(super::trace::restore(name, &r));
        }
    }
    // `initEngineWithExistingRouting`: the relief clears only the overflow above the adopted routing.
    ci.cugr.capture_overflow_baseline(trace);
    let net_routes: Vec<crate::NetRoute> = order
        .iter()
        .filter_map(|name| {
            let p = pins.get(name)?;
            let on_grid: Vec<(i32, i32)> = p.iter().map(|p| p.on_grid).collect();
            Some(crate::NetRoute {
                name: name.clone(),
                segments: routes.get(name).cloned().unwrap_or_default(),
                pins: p.iter().map(|p| crate::Pin { connection_layer: p.connection_layer, on_grid_x: p.on_grid.0, on_grid_y: p.on_grid.1 }).collect(),
                is_local: on_grid.split_first().is_none_or(|(first, rest)| rest.iter().all(|p| p == first)),
            })
        })
        .collect();
    let grid = crate::Grid { tile_size: t.core.tile_size, area: t.core.area };
    let save = crate::SaveOptions { guide_is_congested: false, origin_x: opts.grid_origin.0, origin_y: opts.grid_origin.1, min_routing_layer: t.min_routing_layer };
    let guides = CugrGuides {
        guides: Vec::new(),
        layer_names: t.tech.routing_layers.iter().map(|l| (l.routing_level, l.name.clone())).collect(),
        routes,
        net_routes,
        jumper_grid: crate::repair_antennas::JumperGrid { grid, x_grids: t.core.x_grids, y_grids: t.core.y_grids },
        max_routing_layer: t.max_routing_layer,
        save,
        pins,
        clock_nets: ci.clock_nets.clone(),
        min_routing_layer: t.min_routing_layer,
        iterations: opts.congestion_iterations,
        alphas,
        slack: constant,
        // Session state for a later incremental route, not a routing result: nothing reads it.
        already_wired: 0,
    };
    Ok((ci.cugr, guides))
}

/// `updatePinAccessPoints`, one pin: CUGR's chosen access point replaces the pin's grid position,
/// and its layer too unless the pin sits above the max routing layer.
/// The timer at each `updateNetSlacks`: `estimateAllGlobalRouteParasitics` over CUGR's routes,
/// then every net's slack.
///
/// Rules:
/// - the routes are `getRoutes`: every net of two or more pins that is not local, its
///   `buildNetRoute` segments — all 3D, so each is estimated with its pins attached by their real
///   layers; a net with no route gets no network (it is timed lumped);
/// - the pins are the global router's own (`initNets(true)`), moved to CUGR's access points by
///   `updatePinAccessPoints` at the FIRST estimate (`getPartialRoutes`), and kept moved;
/// - one timer and one set of networks, kept across the reads (`updateNetSlacks`, by
///   [`super::SlackRefresh`]):
///   - `Full` (`estimateAllGlobalRouteParasitics`): every network deleted (`clearParasitics`)
///     and every net estimated again; the timer starts over, a full timing;
///   - `Rerouted` (`updateReroutedParasitics`): only the listed nets estimated again, each then
///     invalidated at every pin it connects (`delaysInvalidFromFanin(net)`); a net skipped
///     (fewer than 2 pins, local) or left with no route keeps its network and invalidates
///     nothing (`updateGlobalRouteParasitics` returns first). The timer then updates
///     INCREMENTALLY: a change no larger than fuzzy equality does not re-time the fanout, so a
///     value it does not reach stays as the last read left it — where a full timing would move
///     it by a few ulps, and decide a later ranking differently.
fn timer_slack_source(db: &mut Db, opts: &RouteOptions) -> Res<(super::SlackSource, super::HeldParasitics)> {
    use crate::parasitics::{estimate_net, NetParasitics, PinAttach, PinGridLocation, Segment};
    let timing = opts.timing.clone().ok_or("cugr: no timer")?;
    let scenes = opts.scenes.clone();
    let t = crate::global_route::setup_tech(db, opts)?;
    let db: &Db = db;
    let all = read_nets(db);
    let db_nets = crate::global_route::find_nets_list(&all, opts.nets_to_route.as_deref())?; // findNets
    let candidates: Vec<NetCandidate> = db_nets
        .iter()
        .map(|n| NetCandidate {
            name: n.name.clone(),
            is_supply: n.is_supply(),
            is_special: n.is_special,
            term_count: n.term_count,
            has_special_wires: n.has_special_wires,
            connected_by_abutment: n.connected_by_abutment,
        })
        .collect();
    let mut log = Vec::new();
    let found = crate::global_route::discover_net_pins(db, &t, &db_nets, &candidates, opts, None, &mut log)?;
    // Each net's pins (with whether each drives) and its NDR widths by routing level.
    let mut nets: std::collections::HashMap<String, (Vec<(crate::pins::NetPin, bool)>, Option<std::collections::BTreeMap<i32, i32>>)> = std::collections::HashMap::new();
    for (n, pins) in found {
        let ndr = db.net_get_non_default_rule(&n.name);
        let widths = if ndr.is_empty() { None } else { Some(db.ndr_layer_rules(&ndr)?.iter().map(|(layer, width, _)| (db.layer_get_routing_level(layer), *width)).collect()) };
        nets.insert(n.name.clone(), (pins, widths));
    }
    let netlist = crate::timer::timer_netlist(db, opts);
    // Each net's pin ids, aligned with its pins: every read folds the loads in that order.
    let pin_ids = crate::timer::pin_ids(db, &netlist)?;
    let rc = crate::global_route::layer_rc_for(db, &t, opts);
    let pin_grid = crate::pins::PinGrid {
        die: t.core.area,
        tile_size: t.core.tile_size,
        x_grids: t.core.x_grids,
        y_grids: t.core.y_grids,
        directions: t.tech.routing_layers.iter().map(|l| (l.routing_level, l.direction)).collect(),
        tracks: t.tracks.iter().map(|r| (r.layer_index, (r.location, r.track_pitch))).collect(),
        use_cugr: true,
    };
    let (max_routing_layer, min_routing_layer) = (t.max_routing_layer, t.min_routing_layer);
    let mut moved = false;
    // Each timing-netlist net's pins: the vertices `delaysInvalidFromFanin(net)` invalidates.
    let net_pins: std::collections::HashMap<String, Vec<String>> = netlist.nets.iter().map(|n| (n.name.clone(), n.pins.iter().map(|c| netlist.pin_name(c)).collect())).collect();
    // The reference's one timer (one per scene) and one parasitics store, kept across the reads.
    let mut timer = crate::timer::HeldTimers::default();
    let held = std::rc::Rc::new(std::cell::RefCell::new(std::collections::BTreeMap::<String, crate::parasitics::Network>::new()));
    let held_out = super::HeldParasitics(Some(held.clone()));
    // `timer_trace`: each read appended as `C <read> 0 <net> <bits>` (stage 1 is read 0).
    let (trace, mut reads) = (opts.timer_trace.clone(), 1usize);
    let read = move |cugr: &Cugr, refresh: &super::SlackRefresh| -> Result<super::TimerRead, String> {
        if !moved {
            for net in &cugr.nets {
                if let Some((pins, _)) = nets.get_mut(&net.name) {
                    for (pin, _) in pins.iter_mut() {
                        update_pin_access_point(cugr, net, pin, &pin_grid, max_routing_layer);
                    }
                }
            }
            moved = true;
        }
        // `getNetRoute` then `estimateGlobalRouteParasitics`: None where the reference makes no
        // network (fewer than 2 pins, local, not a global-router net, an empty route).
        let estimate = |net: &super::grnet::GrNet| -> Option<crate::parasitics::Network> {
            if net.num_pins() < 2 || Cugr::is_local(net) {
                return None;
            }
            let route = cugr.net_route(net);
            let (pins, widths) = nets.get(&net.name)?;
            if route.is_empty() {
                return None;
            }
            let segs: Vec<Segment> = route.iter().map(|g| Segment::new(g.init_x, g.init_y, g.init_layer, g.final_x, g.final_y, g.final_layer)).collect();
            let pins: Vec<PinGridLocation> = pins
                .iter()
                .map(|(p, d)| PinGridLocation { name: p.name.clone(), is_port: p.is_port, is_driver: *d, pt: p.position, grid_pt: p.on_grid, conn_layer: p.connection_layer })
                .collect();
            let np = NetParasitics { name: &net.name, route: &segs, pins: &pins, net_min_layer: min_routing_layer, min_routing_layer, ndr_width: widths.as_ref(), attach: PinAttach::Routed };
            Some(estimate_net(&np, &rc))
        };
        let mut par = held.borrow_mut();
        match refresh {
            super::SlackRefresh::Full | super::SlackRefresh::Incremental => {
                par.clear();
                timer = crate::timer::HeldTimers::default();
                for net in &cugr.nets {
                    if let Some(n) = estimate(net) {
                        par.insert(net.name.clone(), n);
                    }
                }
            }
            super::SlackRefresh::Rerouted(dirty) => {
                for &k in dirty {
                    let net = cugr.nets.get(k).expect("invariant: a dirty net index was collected from this router's own nets");
                    let Some(n) = estimate(net) else { continue };
                    par.insert(net.name.clone(), n);
                    for pin in net_pins.get(&net.name).into_iter().flatten() {
                        timer.delays_invalid_from(pin);
                    }
                }
            }
        }
        let m: std::collections::BTreeMap<String, f32> = crate::timer::net_slacks_incremental(&timing, &scenes, &netlist, &pin_ids, &par, &mut timer)?.into_iter().collect();
        if let Some(path) = &trace {
            use std::io::Write;
            let mut f = std::fs::OpenOptions::new().append(true).create(true).open(path).map_err(|e| e.to_string())?;
            for (n, v) in &m {
                writeln!(f, "C {reads} 0 {n} {:08x}", v.to_bits()).map_err(|e| e.to_string())?;
            }
        }
        reads += 1;
        Ok((m, None))
    };
    Ok((super::SlackSource(Some(std::rc::Rc::new(std::cell::RefCell::new(read)))), held_out))
}

/// The timer an incremental route reads (`refreshNetSlacks`, OpenROAD #12450): no estimate — the
/// parasitic networks the timer holds are those the last full route left (else the placement
/// estimate's, else none), on the netlist as edited since.
///
/// Upstream rules (OpenSTA `ConcreteParasiticNetwork::disconnectPin`, reached from
/// `Sta::disconnectPinBefore`): a pin taken off a net leaves its node in the net's network as a
/// plain subnode, devices and capacitance kept; a pin connected since has no node; a new net has
/// no network. The estimator's own callbacks only mark nets for a later estimate, which no
/// incremental route asks for.
fn incremental_slack_source(db: &Db, opts: &RouteOptions, cugr: &Cugr) -> Res<super::SlackSource> {
    use vyges_sta::graph::NetParasitics;
    let timing = opts.timing.clone().ok_or("cugr: no timer")?;
    let scenes = opts.scenes.clone();
    let netlist = std::sync::Arc::new(crate::timer::netlist(db));
    let pin_ids = crate::timer::pin_ids(db, &netlist)?;
    let mut par: std::collections::HashMap<String, NetParasitics> = match &cugr.held_parasitics.0 {
        Some(h) => h.borrow().iter().map(|(n, net)| (n.clone(), crate::timer::timer_network(n, net))).collect(),
        None => match &opts.placement_networks {
            Some(nets) if opts.placement_parasitics => nets.iter().map(|(n, g)| (n.clone(), crate::timer::placement_network(n, g))).collect(),
            _ => std::collections::HashMap::new(),
        },
    };
    let current: std::collections::HashMap<String, std::collections::HashSet<String>> = netlist.nets.iter().map(|n| (n.name.clone(), n.pins.iter().map(|c| netlist.pin_name(c)).collect())).collect();
    disconnect_pin_nodes(&mut par, &cugr.disconnected_pins, &current);
    let read = move |_: &Cugr, _: &super::SlackRefresh| -> Result<super::TimerRead, String> {
        let (m, worst) = crate::timer::net_slacks_and_worst_on(&timing, &scenes, &netlist, &pin_ids, &par)?;
        Ok((m.into_iter().collect(), Some(worst)))
    };
    Ok(super::SlackSource(Some(std::rc::Rc::new(std::cell::RefCell::new(read)))))
}

/// `ConcreteParasiticNetwork::disconnectPin` on the networks the timer holds, the netlist edited
/// since they were made: each pin node a disconnect took off its net becomes a plain subnode.
///
/// Upstream rules: the node is replaced when the pin is DISCONNECTED (`Sta::disconnectPinBefore`,
/// also for each terminal of a destroyed instance), in the order of the edits; a later connect
/// (`connectPinAfter`) makes no node, so a pin taken off a net and put back on it is a load with
/// no node in that net's network. `disconnected` is the router's ledger of those edits (net,
/// pin), replayed in order; a pin node whose pin is no longer on its net at all (an edit the
/// ledger did not see) is turned the same way. A net no longer in the netlist has no network.
pub fn disconnect_pin_nodes(par: &mut std::collections::HashMap<String, vyges_sta::graph::NetParasitics>, disconnected: &[(String, String)], current: &std::collections::HashMap<String, std::collections::HashSet<String>>) {
    par.retain(|n, _| current.contains_key(n));
    // Each net's next subnode name; a route point is "<net>:<i>", i at most the node count.
    let mut next: std::collections::HashMap<String, usize> = par.iter().map(|(n, np)| (n.clone(), np.node_names.len())).collect();
    let is_point = |net: &str, name: &str| name.strip_prefix(net).is_some_and(|r| r.starts_with(':'));
    for (net, pin) in disconnected {
        let Some(np) = par.get_mut(net) else { continue };
        if let Some(name) = np.node_names.iter_mut().find(|n| !is_point(net, n) && *n == pin) {
            let k = next.get_mut(net).expect("a held net");
            *k += 1;
            *name = format!("{net}:{k}");
        }
    }
    for (net, np) in par.iter_mut() {
        let pins = &current[net];
        let k = next.get_mut(net).expect("a held net");
        for name in np.node_names.iter_mut() {
            // A pin node is named by its pin ("inst/term" or the port); a route point "net:i".
            if !is_point(net, name) && !pins.contains(name) {
                *k += 1;
                *name = format!("{net}:{k}");
            }
        }
    }
}

fn update_pin_access_point(cugr: &Cugr, net: &super::grnet::GrNet, pin: &mut crate::pins::NetPin, pin_grid: &crate::pins::PinGrid, max_routing_layer: i32) {
    if let Some((x, y, z)) = cugr.pin_access_point(net, &pin.name, pin.is_port) {
        if pin.connection_layer <= max_routing_layer {
            pin.connection_layer = z;
        }
        pin.on_grid = pin_grid.position_on_grid((x, y));
    }
}

/// `updateDirtyRoutesCugr`'s pin test: a dirty net moved when the MULTISET of (grid position,
/// connection layer) now read from the database differs from the one last saved — which is the
/// CUGR-updated one (`updatePinAccessPoints`), not the database's.
fn pins_moved(before: &[crate::pins::NetPin], after: &[crate::pins::NetPin]) -> bool {
    let key = |p: &crate::pins::NetPin| (p.on_grid, p.connection_layer);
    let mut before: Vec<_> = before.iter().map(key).collect();
    let mut after: Vec<_> = after.iter().map(key).collect();
    before.sort();
    after.sort();
    before != after
}

/// `GlobalRouter::updateDirtyRoutesCugr` then `findRoutingCugr(dirty, incremental)`, after a
/// command changed the design under a CUGR route (antenna repair's diodes). Returns the NetGuides
/// `saveGuides(nets_to_repair)` writes for every dirty net — a rerouted net left with no route
/// gets none (its guides are cleared).
///
/// Upstream rules, per dirty net in `dirty_nets_` order (a `PtrSet`: the block's net order):
/// its GlobalRouter pins are rebuilt from the database (`updateNetPins`, CUGR's pin rules); it is
/// rerouted when it has no route, or when its pins, as a multiset of (on-grid position,
/// connection layer), differ from those saved when it was dirtied — the ones CUGR's access points
/// had set, so a net can count as moved with nothing moved. A rerouted net is released and
/// rebuilt in CUGR (`CUGR::updateNet`: its pins re-read, its rule's factors, soft-NDR kept), then
/// all are routed incrementally (`route(true)`). The nets the overflow relief moved join the
/// rerouted ones after them (`findRoutingCugr`; their detailed wires would be destroyed first).
/// Each rerouted net's route replaces its old one (empty: removed), its pins take CUGR's access
/// points, and `addRemainingGuides` covers the rerouted nets; `saveGuides(rerouted)` writes the
/// moved nets' guides with the dirty ones'. Also returns the moved nets, in that order, for
/// `repairAntennas`' `add_moved_nets`.
#[allow(clippy::too_many_arguments)]
pub fn update_dirty_routes_cugr(
    db: &mut Db,
    opts: &RouteOptions,
    cugr: &mut Cugr,
    cg: &mut CugrGuides,
    dirty: &[String],
    restore: &dyn Fn(&str) -> Option<Vec<crate::Guide>>,
    stt: SteinerBuilder<'_>,
    log: &mut dyn crate::log::Sink,
    mut trace: Option<&mut Vec<String>>,
) -> Res<(Vec<crate::NetGuides>, Vec<String>)> {
    use crate::findrouting::{add_remaining_guides, RemainingNet};
    // updateDirtyRoutesCugr starts with `cugr_->setVerbose(false)`: no stage report on this path.
    cugr.verbose = false;
    let timed = has_timing(opts);
    let t = crate::global_route::setup_tech(db, opts)?;
    let db: &Db = db;
    let all = read_nets(db);
    let dirty_facts: Vec<&crate::read::NetFacts> = dirty.iter().filter_map(|n| all.iter().find(|f| &f.name == n)).collect();
    let candidates: Vec<NetCandidate> = dirty_facts
        .iter()
        .map(|n| NetCandidate {
            name: n.name.clone(),
            is_supply: n.is_supply(),
            is_special: n.is_special,
            term_count: n.term_count,
            has_special_wires: n.has_special_wires,
            connected_by_abutment: n.connected_by_abutment,
        })
        .collect();
    let discovered = crate::global_route::discover_net_pins(db, &t, &dirty_facts, &candidates, opts, None, log)?;
    let (facts, drivers) = read_design_facts(db, &cg.clock_nets)?;
    let mut index: std::collections::HashMap<String, usize> = cugr.nets.iter().enumerate().map(|(k, n)| (n.name.clone(), k)).collect();
    let mut queued = Vec::new();
    let mut rerouted: Vec<String> = Vec::new();
    let pin_grid = crate::pins::PinGrid {
        die: t.core.area,
        tile_size: t.core.tile_size,
        x_grids: t.core.x_grids,
        y_grids: t.core.y_grids,
        directions: t.tech.routing_layers.iter().map(|l| (l.routing_level, l.direction)).collect(),
        tracks: t.tracks.iter().map(|r| (r.layer_index, (r.location, r.track_pitch))).collect(),
        use_cugr: true,
    };
    // The nets restored from their guides, in dirty order (their pins are synced after the route).
    let mut restored_nets: Vec<String> = Vec::new();
    for name in dirty {
        let Some((_, new_pins)) = discovered.iter().find(|(n, _)| &n.name == name) else {
            return Err(format!("cugr: dirty net {name} is not one the global router holds — not modelled").into());
        };
        let new_pins: Vec<crate::pins::NetPin> = new_pins.iter().map(|(p, _)| p.clone()).collect();
        let moved = pins_moved(cg.pins.get(name).map_or(&[][..], |v| v.as_slice()), &new_pins);
        if let Some(tr) = trace.as_deref_mut() {
            let has_route = cg.routes.get(name).is_some_and(|r| !r.is_empty());
            tr.push(format!("VYGC|dirty|{name}|route={}|moved={}|reroute={}", i32::from(has_route), i32::from(moved), i32::from(!has_route || moved)));
        }
        cg.pins.insert(name.clone(), new_pins);
        // Journal-restored nets get their pre-change routing back from the guides instead of a
        // reroute (`loadRoutingFromDBGuides`); a failed restore forces the reroute.
        let guides = restore(name);
        let restore_requested = guides.is_some();
        let restored = match guides.filter(|g| !g.is_empty()) {
            Some(g) => load_routing_from_db_guides(db, cugr, cg, &facts, &drivers, &index, &pin_grid, t.max_routing_layer, name, &g, log, trace.as_deref_mut())?,
            None => false,
        };
        if restored {
            restored_nets.push(name.clone());
        }
        let has_route = cg.routes.get(name).is_some_and(|r| !r.is_empty());
        let reroute = !restored && (!has_route || restore_requested || moved);
        if let Some(tr) = trace.as_deref_mut() {
            if restore_requested {
                tr.push(format!("VYGC|restore|{name}|restored={}|reroute={}", i32::from(restored), i32::from(reroute)));
            }
        }
        if reroute {
            // CUGR::updateNet: the design re-reads the net (Design::updateNet), then a held net's
            // GRNet is rebuilt in place, and a new one is appended — unless the design never
            // routes it (special, or under two pins), when nothing is queued.
            let fi = facts.nets.iter().position(|f| &f.name == name).ok_or("a dirty net missing from the database")?;
            let ndr = net_ndr_costs(db, name, cugr.grid.num_layers)?;
            let updated = cugr.design.update_net(&facts.nets[fi], fi, cg.min_routing_layer, cg.max_routing_layer, facts.min_layer_for_clock, facts.max_layer_for_clock);
            match index.get(name) {
                Some(&k) => {
                    // The design's answer is not read: a held net is rebuilt from what it holds.
                    let (pins, range) = (cugr.design.nets[k].pins.clone(), cugr.design.nets[k].layer_range);
                    let widths = net_ndr_widths(db, name, cugr.grid.num_layers)?;
                    cugr.update_net(k, pins, range, &drivers[fi], ndr, widths, &mut queued).map_err(|e| format!("cugr: {e:?}"))?;
                    cugr.nets[k].slack = cg.slack;
                    if let Some(tr) = trace.as_deref_mut() {
                        tr.push(format!("VYGD|carry|updateNet|old|{name}|{:08x}", cugr.nets[k].criticality.to_bits()));
                    }
                }
                None => {
                    if let Some(k) = updated {
                        let widths = net_ndr_widths(db, name, cugr.grid.num_layers)?;
                        let criticality = upstream_criticality(db, opts, cugr, &index, name, trace.as_deref_mut())?;
                        let is_clock = db.net_sigtype(name) == "CLOCK";
                        cugr.add_net(k, &drivers[fi], ndr, widths, criticality, is_clock, &mut queued).map_err(|e| format!("cugr: {e:?}"))?;
                        if let Some(tr) = trace.as_deref_mut() {
                            tr.push(format!("VYGD|carry|updateNet|new|{name}|{:08x}", criticality.to_bits()));
                        }
                        cugr.nets[k].slack = cg.slack;
                        cg.alphas.push(crate::global_route::net_steiner_alpha(db, opts, name)?);
                        index.insert(name.clone(), k);
                    }
                }
            }
            rerouted.push(name.clone());
        } else if !restored {
            // `else if (!restored)`: CUGR keeps the net's previous pins, so it must not reroute it.
            cugr.mark_net_stale(index.get(name).copied(), trace.as_deref_mut());
        }
    }
    if timed && !queued.is_empty() {
        // The rerouted nets' pin caps and the timer on the edited netlist (refreshNetSlacks: no
        // estimate, the parasitics as the last route left them).
        cugr.pin_loads = pin_loads(db, opts, cugr)?;
        cugr.slack_source = incremental_slack_source(db, opts, cugr)?;
    }
    let moved = cugr.route_incremental(queued, cg.iterations, &cg.alphas, stt, log, trace).map_err(|e| format!("cugr: {e:?}"))?;
    // findRoutingCugr: each net the relief moved that the router holds (`db_net_map_`) is
    // appended to the rerouted nets, its detailed wire destroyed first (`destroyNetWire`).
    let mut moved_names: Vec<String> = Vec::with_capacity(moved.len());
    for k in moved {
        let name = cugr.nets[k].name.clone();
        let f = all.iter().find(|f| f.name == name).ok_or("a moved net missing from the database")?;
        if f.has_wire {
            return Err(format!("cugr: net {name}, moved by the overflow relief, has detailed wires — destroyNetWire is not modelled").into());
        }
        rerouted.push(name.clone());
        moved_names.push(name);
    }
    // findRoutingCugr over the rerouted nets.
    let grid_pins = |pins: &[crate::pins::NetPin]| -> Vec<crate::findrouting::GridPin> { pins.iter().map(|p| (p.on_grid.0, p.on_grid.1, p.connection_layer)).collect() };
    let mut remaining = Vec::new();
    for name in &rerouted {
        // getNetRoute: nothing for a net CUGR does not hold.
        let route = index.get(name).map(|&k| cugr.net_route(&cugr.nets[k])).unwrap_or_default();
        if route.is_empty() {
            cg.routes.remove(name);
        } else {
            cg.routes.insert(name.clone(), route);
        }
        let pins = cg.pins.get_mut(name).ok_or("a rerouted net without pins")?;
        if let Some(&k) = index.get(name) {
            for pin in pins.iter_mut() {
                update_pin_access_point(cugr, &cugr.nets[k], pin, &pin_grid, t.max_routing_layer);
            }
        }
        let f = all.iter().find(|f| &f.name == name).expect("a dirty net");
        remaining.push(RemainingNet { name: name.clone(), made: crate::makes_fastroute_net(pins.len(), f.has_wire, || false), pins: grid_pins(pins) });
    }
    add_remaining_guides(&mut cg.routes, &remaining, t.min_routing_layer, t.max_routing_layer, db.block_get_max_routing_layer()).map_err(|e| format!("{e:?}"))?;
    // Restored nets keep their guide-derived route; their pins are synced to the access points
    // the restore recorded (`updatePinAccessPoints`), as after a route.
    for name in &restored_nets {
        if let (Some(&k), Some(pins)) = (index.get(name), cg.pins.get_mut(name)) {
            for pin in pins.iter_mut() {
                update_pin_access_point(cugr, &cugr.nets[k], pin, &pin_grid, t.max_routing_layer);
            }
        }
    }
    // saveGuides(rerouted) then saveGuides(nets_to_repair): every dirty or moved net with a
    // route; a rerouted one without is cleared. A moved net is never dirty (the relief skips
    // candidates and stale nets), so none is written twice.
    let mut saved = Vec::new();
    let mut to_save = Vec::new();
    for name in dirty.iter().chain(moved_names.iter()) {
        let pins = &cg.pins[name];
        let on_grid: Vec<(i32, i32)> = pins.iter().map(|p| p.on_grid).collect();
        let nr = crate::NetRoute {
            name: name.clone(),
            segments: cg.routes.get(name).cloned().unwrap_or_default(),
            pins: pins.iter().map(|p| crate::Pin { connection_layer: p.connection_layer, on_grid_x: p.on_grid.0, on_grid_y: p.on_grid.1 }).collect(),
            is_local: on_grid.split_first().is_none_or(|(first, rest)| rest.iter().all(|p| p == first)),
        };
        if cg.routes.contains_key(name) {
            to_save.push(nr);
        } else if rerouted.contains(name) {
            saved.push(crate::NetGuides { net: name.clone(), guides: Vec::new(), jumper_count: 0 });
        }
    }
    saved.extend(crate::save_guides(&to_save, &cg.jumper_grid.grid, &cg.save).map_err(|e| format!("{e:?}"))?);
    refresh_net_routes(db, cg);
    if !rerouted.is_empty() {
        cugr.incremental_congestion_report_pending = true;
    }
    Ok((saved, moved_names))
}

/// `GlobalRouter::loadRoutingFromDBGuides` under CUGR, for a net an undone ECO asked to be restored
/// from its (non-empty) guides. Returns whether it was restored.
///
/// Upstream rules, in order: the route is rebuilt from the guides (`boxToGlobalRouting` per guide,
/// `dedupViaSegments`, `addImplicitVias`) and handed to `CUGR::restoreNetRoute`, which rebuilds
/// the net from the design as it now stands and adopts the route's tree if every pin lands on it.
/// A failed restore clears the route and warns GRT-0304 (no pin list under CUGR). On success the
/// pins move to the access points the restore chose (`updatePinAccessPoints`), and only then is
/// the route merged against them (`mergeSegments`, OpenROAD #12616): a pin's grid point is not
/// merged through.
#[allow(clippy::too_many_arguments)]
fn load_routing_from_db_guides(db: &Db, cugr: &mut Cugr, cg: &mut CugrGuides, facts: &super::design::DesignFacts, drivers: &[String],
                               index: &std::collections::HashMap<String, usize>, pin_grid: &crate::pins::PinGrid, max_routing_layer: i32,
                               name: &str, guides: &[crate::Guide], log: &mut dyn crate::log::Sink, trace: Option<&mut Vec<String>>) -> Res<bool> {
    let tile = cg.jumper_grid.grid.tile_size;
    let mut route = Vec::new();
    for g in guides {
        crate::restore::box_to_global_routing((g.box_.x_min, g.box_.y_min, g.box_.x_max, g.box_.y_max), g.layer, g.via_layer, tile, &mut route);
    }
    crate::restore::dedup_via_segments(&mut route);
    crate::restore::add_implicit_vias(&mut route);
    let Some(&k) = index.get(name) else {
        return Err(format!("cugr: restoring net {name}, which CUGR does not hold (re-admitted by restoreNetRoute), is not modelled").into());
    };
    let fi = facts.nets.iter().position(|f| f.name == name).ok_or("a restored net missing from the database")?;
    cugr.design.update_net(&facts.nets[fi], fi, cg.min_routing_layer, cg.max_routing_layer, facts.min_layer_for_clock, facts.max_layer_for_clock);
    let (pins, range) = (cugr.design.nets[k].pins.clone(), cugr.design.nets[k].layer_range);
    let ndr = net_ndr_costs(db, name, cugr.grid.num_layers)?;
    let widths = net_ndr_widths(db, name, cugr.grid.num_layers)?;
    let mut commits = Vec::new();
    let answer = cugr.restore_net_route_rebuilt(k, &route, pins, range, &drivers[fi], ndr, widths, &mut commits).map_err(|e| format!("cugr: {e:?}"))?;
    if let Some(tr) = trace {
        tr.push(format!("VYGC|restore_net_route|{name}|{}|segments={}", if matches!(answer, super::restore::Restore::Ok(_)) { "ok" } else { "fail" }, route.len()));
    }
    if !matches!(answer, super::restore::Restore::Ok(_)) {
        cg.routes.insert(name.to_string(), Vec::new());
        log.warn("GRT", 304, format!("Fail to restore routing segments from guides for net {name}."));
        return Ok(false);
    }
    let pins = cg.pins.get_mut(name).ok_or("a restored net without pins")?;
    for pin in pins.iter_mut() {
        update_pin_access_point(cugr, &cugr.nets[k], pin, pin_grid, max_routing_layer);
    }
    let grid_pins: Vec<crate::findrouting::GridPin> = pins.iter().map(|p| (p.on_grid.0, p.on_grid.1, p.connection_layer)).collect();
    crate::findrouting::merge_segments(&grid_pins, &mut route, db.block_get_min_routing_layer());
    cg.routes.insert(name.to_string(), route);
    Ok(true)
}

/// The global router's nets as `saveGuides` reads them, in block order: each held net's route and
/// its pins as they stand — after nets were added or removed.
pub fn refresh_net_routes(db: &Db, cg: &mut CugrGuides) {
    cg.net_routes = db
        .net_names()
        .iter()
        .filter_map(|name| {
            let pins = cg.pins.get(name)?;
            let on_grid: Vec<(i32, i32)> = pins.iter().map(|p| p.on_grid).collect();
            Some(crate::NetRoute {
                name: name.clone(),
                segments: cg.routes.get(name).cloned().unwrap_or_default(),
                pins: pins.iter().map(|p| crate::Pin { connection_layer: p.connection_layer, on_grid_x: p.on_grid.0, on_grid_y: p.on_grid.1 }).collect(),
                is_local: on_grid.split_first().is_none_or(|(first, rest)| rest.iter().all(|p| p == first)),
            })
        })
        .collect();
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pins::{NetPin, PinEdge};

    fn pin(on_grid: (i32, i32), layer: i32) -> NetPin {
        NetPin {
            name: "p".into(),
            is_port: false,
            position: on_grid,
            layers: vec![layer],
            boxes: Default::default(),
            edge: PinEdge::None,
            connection_layer: layer,
            connected_to_pad_or_macro: false,
            is_core: true,
            on_grid,
            covering_iterm: None,
        }
    }

    // Upstream rule (`updateDirtyRoutesCugr`): a net moved when the MULTISET of (grid position,
    // connection layer) differs — order ignored, repeats counted. Two pins sharing a cell, one
    // of them now elsewhere, is a move even though the SET of positions is unchanged. The
    // corpus's diodes never land on a cell a pin of the same net already holds.
    #[test]
    fn a_move_is_a_multiset_difference() {
        let (a, b) = (pin((1, 1), 2), pin((2, 1), 2));
        assert!(!pins_moved(&[a.clone(), b.clone()], &[b.clone(), a.clone()]), "order is not a move");
        assert!(pins_moved(&[a.clone(), a.clone(), b.clone()], &[a.clone(), b.clone(), b.clone()]), "same set, other multiset");
        assert!(pins_moved(std::slice::from_ref(&a), &[pin((1, 1), 3)]), "a layer change is a move");
        assert!(pins_moved(std::slice::from_ref(&a), &[a.clone(), b]), "an added pin (a diode) is a move");
    }

    // Upstream rule (OpenSTA, the timer's parasitic store): taking a pin off a net replaces its
    // node in that net's network by a new subnode at the moment of the disconnect; connecting a
    // pin creates no node. So a load disconnected and connected back to the SAME net is left with
    // no node there — only the ledger of edits can tell, its pin set is unchanged.
    #[test]
    fn a_pin_taken_off_and_put_back_loses_its_node() {
        use vyges_sta::graph::NetParasitics;
        let names = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        let held = || {
            let mut par = std::collections::HashMap::new();
            par.insert("n".to_string(), NetParasitics { node_names: names(&["d/Y", "n:1", "a/A", "b/A"]), ..Default::default() });
            par
        };
        let current: std::collections::HashMap<String, std::collections::HashSet<String>> =
            [("n".to_string(), ["d/Y", "a/A", "b/A"].iter().map(|s| s.to_string()).collect()), ("m".to_string(), std::collections::HashSet::new())].into_iter().collect();
        // a/A disconnected from n and connected back: a subnode.
        let mut par = held();
        disconnect_pin_nodes(&mut par, &[("n".into(), "a/A".into())], &current);
        assert_eq!(par["n"].node_names, names(&["d/Y", "n:1", "n:5", "b/A"]));
        // With no edit, every pin node stays.
        let mut par = held();
        disconnect_pin_nodes(&mut par, &[], &current);
        assert_eq!(par["n"].node_names, names(&["d/Y", "n:1", "a/A", "b/A"]));
        // A pin no longer on its net, the edit unrecorded: a subnode too; a disconnect from a net
        // the timer holds no network for changes nothing.
        let mut gone = current.clone();
        gone.get_mut("n").unwrap().remove("b/A");
        let mut par = held();
        disconnect_pin_nodes(&mut par, &[("m".into(), "b/A".into())], &gone);
        assert_eq!(par["n"].node_names, names(&["d/Y", "n:1", "a/A", "n:5"]));
    }
}
