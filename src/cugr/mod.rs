// SPDX-License-Identifier: Apache-2.0
//! The second global router, `global_route -use_cugr`.
//!
//! Reimplemented from the behaviour of CUGR 2.0 (the Chinese University of Hong Kong; the EDGE
//! global router) as an open-source global router embeds it — no source is carried over.
//!
//! Built one stage at a time, earliest first. What exists:
//!
//! | stage | reference | here |
//! | --- | --- | --- |
//! | 0 · the model | `Design`, `GridGraph`, `GRNet` construction | [`init`] |
//! | 1 · pattern routing | `CUGR::patternRoute` | [`Cugr::pattern_route`] |
//! | 3 · detours | `CUGR::patternRouteWithDetours` | [`Cugr::pattern_route_with_detours`] |
//! | 4 · maze | `CUGR::mazeRoute` | [`Cugr::maze_route`] |
//! | 5 · rip-up and re-route | `CUGR::iterativeRRR` | [`Cugr::iterative_rrr`] |
//!
//! [`init`] is `CUGR::init`'s call sequence and does no work of its own; so is each stage.

pub mod design;
pub mod geo;
pub mod grid_graph;
pub mod grnet;
pub mod jumpers;
pub mod layers;
pub mod init_cugr;
pub mod maze_route;
pub mod pattern_route;
pub mod restore;
pub mod trace;
#[cfg(feature = "odb")]
pub mod read;
#[cfg(feature = "odb")]
pub mod route;

use design::{Design, DesignError, DesignFacts};
use grid_graph::{GridError, GridGraph};
use grnet::GrNet;

/// CUGR's tuning constants (`Constants`), at the reference's defaults.
#[derive(Debug, Clone, PartialEq)]
pub struct Constants {
    pub weight_wire_length: f64,
    pub weight_via_number: f64,
    pub weight_short_area: f64,
    /// 0-based; `init` sets it to the min routing layer − 1.
    pub min_routing_layer: i32,
    pub cost_logistic_slope: f64,
    pub max_detour_ratio: f64,
    pub target_detour_count: i32,
    pub via_multiplier: f64,
    pub maze_logistic_slope: f64,
    /// `delay_weight` (OpenROAD #12450): the delay cost of one gcell of reference-layer wire
    /// driving another.
    pub delay_weight: f64,
    pub congestion_gate_penalty: f64,
}

impl Default for Constants {
    fn default() -> Self {
        Constants {
            weight_wire_length: 0.5,
            weight_via_number: 4.0,
            // `Constants::weight_short_area`: 100 since OpenROAD #12296 (f11b4276 pin), 500 before.
            weight_short_area: 100.0,
            min_routing_layer: 1,
            cost_logistic_slope: 1.0,
            max_detour_ratio: 0.25,
            target_detour_count: 20,
            via_multiplier: 2.0,
            maze_logistic_slope: 0.5,
            delay_weight: 3.0,
            congestion_gate_penalty: 4.0,
        }
    }
}

/// One layer rule of a net's non-default rule, as `computeNdrCosts` reads it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NdrRuleFacts {
    /// The rule's layer: whether it is a ROUTING layer, and its routing level.
    pub is_routing: bool,
    pub routing_level: i32,
    /// `dbTechLayerRule::getWidth` / `getSpacing`.
    pub width: i32,
    pub spacing: i32,
    /// The tech layer's own `getWidth()` and `getPitch()`.
    pub default_width: i32,
    pub default_pitch: i32,
}

/// `computeNdrCosts`: per layer, how many tracks one wire of the rule occupies — 1 everywhere a
/// rule does not reach.
///
/// Upstream rule: `(W + 2S + D) / 2P` in DOUBLE from an INTEGER numerator — the rule's width `W`
/// and spacing `S`, the layer's default width `D` and pitch `P` (the tech layer's, not the
/// tracks') — floored at 1. A rule on a non-routing layer, a layer out of range, or a pitch of 0
/// is skipped.
pub fn ndr_costs(num_layers: usize, rules: &[NdrRuleFacts]) -> Vec<f64> {
    let mut factors = vec![1.0; num_layers];
    for r in rules {
        if !r.is_routing {
            continue;
        }
        let layer = r.routing_level - 1;
        if layer < 0 || layer as usize >= num_layers || r.default_pitch <= 0 {
            continue;
        }
        let f = f64::from(r.width + 2 * r.spacing + r.default_width) / f64::from(2 * r.default_pitch);
        factors[layer as usize] = f.max(1.0);
    }
    factors
}

/// The router after `init`: the design, the graph, and the nets it will route.
#[derive(Debug, Clone, PartialEq)]
pub struct Cugr {
    pub constants: Constants,
    pub design: Design,
    pub grid: GridGraph,
    /// Indexed by net index (every design net is valid at `init`).
    pub nets: Vec<GrNet>,
    /// `GridGraph::cost_multiplier_`: RRR's slope multiplier on the logistic costs (1 otherwise).
    pub cost_multiplier: f64,
    /// Captured slacks per net-order sort, where the timer's are needed; the next sort's index.
    pub sort_slacks: Option<Vec<std::collections::BTreeMap<String, f32>>>,
    pub sorts_done: usize,
    /// `incremental_candidates_`: during an incremental route, the nets it re-routes (its
    /// congested-set scans and RRR rounds are scoped to them).
    pub incremental_candidates: Option<Vec<usize>>,
    /// `hasTiming()` (OpenROAD #12450, in the b6cfa691 pin): a liberty library and at least one
    /// clock. It gates stage 1's slacks, stage 2 and every later criticality refresh.
    pub has_timing: bool,
    /// Each terminal's liberty pin capacitance (F) and drive resistance (ohm), keyed `I:inst/term`
    /// or `B:port` as the driver terminal is (a port's from its SDC load and drive); a terminal
    /// with no liberty port is absent. Read once per net, when it first turns critical.
    pub pin_loads: std::collections::HashMap<String, (f32, f32)>,
    /// `verbose_`: `initCUGR` sets it from the command's `-verbose` before `init`;
    /// `updateDirtyRoutesCugr` clears it.
    pub verbose: bool,
    /// The timer's slack of every net at each `updateNetSlacks` (captured), and the calls made.
    /// With them the engine refreshes, marks and demotes itself; without, sorts after the first
    /// take the per-sort capture.
    pub raw_slacks: Option<Vec<std::collections::BTreeMap<String, f32>>>,
    pub raw_done: usize,
    /// The timer itself, asked at each `updateNetSlacks` on the routes as they stand (instead of a
    /// capture).
    pub slack_source: SlackSource,
    /// The parasitic networks the timer holds after this router's last read (the full route's
    /// global-route estimates), for an incremental route's timer on the edited netlist.
    pub held_parasitics: HeldParasitics,
    /// Every terminal disconnected from a net since this router was made, in order (net, pin as
    /// the timer names it): the edits `disconnectPin` replays on the held networks.
    pub disconnected_pins: Vec<(String, String)>,
    /// `incremental_congestion_report_pending_`: an incremental update rerouted nets since the
    /// last [`report_incremental_congestion`].
    pub incremental_congestion_report_pending: bool,
    /// `full_slack_update_done_`: this route's full parasitics estimate has run.
    pub full_slack_update_done: bool,
    /// `parasitics_dirty_nets_`: the nets rerouted since the last refresh, as collected.
    pub parasitics_dirty_nets: Vec<usize>,
    /// During the relief, the nets whose maze reroute was KEPT at least once. The reference tells a
    /// moved net by its tree no longer being the shared tree it had before the relief: only a kept
    /// maze reroute replaces it (a rolled-back one restores the tree of that pass).
    pub relief_kept: Option<std::collections::BTreeSet<usize>>,
    /// `overflow_baseline_`: each overflowed edge and its overflow at the last
    /// [`Cugr::capture_overflow_baseline`], sorted by edge. The incremental relief clears only the
    /// overflow above it. Empty at `init` (`clear`).
    pub overflow_baseline: Vec<((usize, i32, i32), f64)>,
}

/// What one `updateNetSlacks` re-estimates before the timer is read.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SlackRefresh {
    /// `estimateAllGlobalRouteParasitics`: the route's first refresh. `clearParasitics` deleted
    /// every network first, so every net is estimated again and the timer starts over.
    Full,
    /// `updateReroutedParasitics`: only the nets rerouted since the last refresh (sorted,
    /// unique), each estimated again with its pins' delays invalidated
    /// (`delaysInvalidFromFanin`). The timer then updates incrementally from its last state.
    Rerouted(Vec<usize>),
    /// `refreshNetSlacks` in an incremental route: no estimate. Not modelled: the source reads
    /// it as a full refresh, as it did before the refreshes were told apart.
    Incremental,
}

/// Every net's slack, by name, from the timer at one `updateNetSlacks`.
/// A timer read: every net's slack by name, and the timer's own worst slack
/// (`Sta::worstSlack(max)`) where the read computed it.
pub type TimerRead = (std::collections::BTreeMap<String, f32>, Option<f32>);
pub type SlackFn = dyn FnMut(&Cugr, &SlackRefresh) -> Result<TimerRead, String>;

/// The timer's parasitic store as a full route left it, by net: shared with the route's timer, and
/// invisible to the router's own comparisons.
#[derive(Clone, Default)]
pub struct HeldParasitics(pub Option<std::rc::Rc<std::cell::RefCell<std::collections::BTreeMap<String, crate::parasitics::Network>>>>);

impl std::fmt::Debug for HeldParasitics {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "HeldParasitics({})", self.0.as_ref().map_or(0, |p| p.borrow().len()))
    }
}

impl PartialEq for HeldParasitics {
    fn eq(&self, _: &Self) -> bool {
        true
    }
}

/// The timer as the router holds it: shared, and invisible to the router's own comparisons.
#[derive(Clone, Default)]
pub struct SlackSource(pub Option<std::rc::Rc<std::cell::RefCell<SlackFn>>>);

impl std::fmt::Debug for SlackSource {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "SlackSource({})", if self.0.is_some() { "timer" } else { "none" })
    }
}

impl PartialEq for SlackSource {
    fn eq(&self, _: &Self) -> bool {
        true
    }
}

/// `kDemotedSlack`: a non-critical net's slack after demotion.
pub const DEMOTED_SLACK: f32 = f32::MAX;

/// `mazeRoute`'s `kAcceptTolerance`: a reroute that adds more overflow than float noise is rolled
/// back (#11829).
pub const MAZE_ACCEPT_TOLERANCE: f64 = 1e-9;

/// `mazeRoute`'s accept test for a net that is not a relief neighbour: `delta <=
/// kAcceptTolerance` — a reroute that leaves the touched edges' overflow unchanged is kept.
pub fn maze_keeps(delta: f64) -> bool {
    delta <= MAZE_ACCEPT_TOLERANCE
}

/// `RerouteOptions`: how a rip-up and reroute pass treats its nets. The relief alters it.
#[derive(Debug, Clone, PartialEq)]
pub struct RerouteOptions {
    /// Per net index, finite for a relief neighbour: the longest planar route, in gcells, its
    /// reroute may leave (it must also lower overflow). Empty: no net is a neighbour.
    pub relief_max_length: Vec<f64>,
    /// Refresh the slacks and the critical set before a maze pass.
    pub refresh_critical: bool,
}

impl Default for RerouteOptions {
    fn default() -> Self {
        RerouteOptions { relief_max_length: Vec::new(), refresh_critical: true }
    }
}

impl RerouteOptions {
    /// Net `k`'s length limit: infinite unless it is a relief neighbour.
    pub fn max_length(&self, k: usize) -> f64 {
        self.relief_max_length.get(k).copied().unwrap_or(f64::INFINITY)
    }
}

/// `std::tuple<bool, float, int>::operator<`: lexicographic, each element by `a < b` then
/// `b < a`, so an unordered (NaN) pair falls through to the next element.
fn reroute_key_less(a: (bool, f32, i32), b: (bool, f32, i32)) -> bool {
    if a.0 != b.0 {
        return !a.0 & b.0;
    }
    if a.1 < b.1 {
        return true;
    }
    if b.1 < a.1 {
        return false;
    }
    a.2 < b.2
}

/// `mazeRoute`'s accept test: a relief neighbour (a finite length limit) keeps its reroute only if
/// the touched edges' overflow DROPS beyond the tolerance and the new route's planar length is
/// within the limit; any other net keeps it unless it adds overflow beyond the tolerance.
pub fn maze_accepts(delta: f64, max_length: f64, new_length: i32) -> bool {
    if max_length.is_finite() {
        delta < -MAZE_ACCEPT_TOLERANCE && f64::from(new_length) <= max_length
    } else {
        maze_keeps(delta)
    }
}

/// A stage that stopped where the reference would have gone on to something not modelled, or
/// would have raised an error.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum StageError {
    Pattern(pattern_route::PatternError),
    Commit(grid_graph::CommitError),
    Maze(String),
    /// A captured slack the sort needs is missing — not modelled.
    Slacks(String),
}

impl Cugr {
    /// `sortNetIndices(nets)`: a STABLE sort by `(slack, bbox half perimeter)`, from index order
    /// (OpenROAD #12450 dropped the res-aware order). Where captured slacks are set, each listed
    /// net first takes this sort's (the reference refreshes and demotes them before stages 3 and
    /// 4). With the timer's raw slacks captured, only the first sort takes the per-sort capture:
    /// later sorts read the slacks the engine refreshed and demoted itself.
    pub fn sort_net_indices(&mut self, indices: &mut [usize], _stage: i32, _trace: Option<&mut Vec<String>>) -> Result<(), StageError> {
        self.take_sort_slacks(indices)?;
        self.sort_by_slack_then_hp(indices);
        Ok(())
    }

    /// `sortForReroute` (stages 3 and 4, OpenROAD #12090): [`Self::sort_net_indices`] when the
    /// route is incremental, else [`Self::sort_reroute_indices`] (#12450 dropped the res-aware
    /// branch).
    ///
    /// Upstream rule: incremental reroutes follow netlist edits, not congestion, and skip the
    /// demotion, so they keep the slack-then-size order. Either way the sort takes this sort's
    /// captured slacks first, as `sort_net_indices` does.
    pub fn sort_for_reroute(&mut self, indices: &mut [usize], stage: i32, trace: Option<&mut Vec<String>>) -> Result<(), StageError> {
        if self.incremental_candidates.is_some() {
            return self.sort_net_indices(indices, stage, trace);
        }
        self.take_sort_slacks(indices)?;
        self.sort_reroute_indices(indices);
        Ok(())
    }

    /// `sortRerouteIndices` (OpenROAD #12090): a STABLE sort by the tuple
    /// `(slack < kDemotedSlack, -slack, -bbox half perimeter)` under C++'s lexicographic `<`.
    ///
    /// Upstream rule: each reroute sees every other net in place, so non-critical (demoted) nets
    /// go first, largest bounding box first; critical nets go last, worst slack last.
    fn sort_reroute_indices(&self, indices: &mut [usize]) {
        let key = |k: usize| {
            let n = &self.nets[k];
            (n.slack < DEMOTED_SLACK, -n.slack, -n.bounding_box.hp())
        };
        indices.sort_by(|&a, &b| {
            let (ka, kb) = (key(a), key(b));
            if reroute_key_less(ka, kb) {
                std::cmp::Ordering::Less
            } else if reroute_key_less(kb, ka) {
                std::cmp::Ordering::Greater
            } else {
                std::cmp::Ordering::Equal
            }
        });
    }

    /// The slacks a sort reads: where captured slacks are set, each listed net first takes this
    /// sort's; every sort counts.
    fn take_sort_slacks(&mut self, indices: &[usize]) -> Result<(), StageError> {
        if let Some(sorts) = &self.sort_slacks {
            // Later sorts read what the refresh left — captured raw slacks, or the timer's own.
            if (self.raw_slacks.is_none() && self.slack_source.0.is_none()) || self.sorts_done == 0 {
                let m = sorts.get(self.sorts_done).ok_or_else(|| StageError::Slacks(format!("no captured slacks for sort {}", self.sorts_done)))?;
                for &k in indices.iter() {
                    self.nets[k].slack = *m.get(&self.nets[k].name).ok_or_else(|| StageError::Slacks(format!("net {} has no captured slack in sort {}", self.nets[k].name, self.sorts_done)))?;
                }
            }
        }
        self.sorts_done += 1;
        Ok(())
    }

    /// `updateCriticalNets` (OpenROAD #12450, in the b6cfa691 pin): every net's slack refreshed
    /// from the timer (`updateNetSlacks`, the next captured call), the criticalities updated on
    /// those slacks, then — outside an incremental route — every net of criticality 0 demoted.
    pub fn update_critical_nets(&mut self, stage: i32, mut trace: Option<&mut Vec<String>>) -> Result<(), StageError> {
        let worst = self.read_net_slacks(trace.as_deref_mut())?;
        let Some(worst) = worst else { return Ok(()) };
        self.update_criticality(Some(worst), stage, trace.as_deref_mut());
        if self.incremental_candidates.is_none() {
            self.demote_non_critical_nets(stage, trace);
        }
        Ok(())
    }

    /// `updateNetSlacks`: one timer read — the next captured call, or the timer itself — setting
    /// every net's slack; in an incremental route (`refreshNetSlacks`) only the rerouted nets',
    /// the others keeping what the last route left. Returns the timer's worst slack (over every
    /// net it answered), or `None` with no timer to read.
    fn read_net_slacks(&mut self, trace: Option<&mut Vec<String>>) -> Result<Option<f32>, StageError> {
        let refresh = self.take_slack_refresh();
        if let Some(t) = trace {
            trace::slack_refresh(t, self.raw_done, &refresh);
        }
        let (m, timer_worst) = match &self.raw_slacks {
            Some(raw) => (raw.get(self.raw_done).cloned().ok_or_else(|| StageError::Slacks(format!("no captured timer slacks for update {}", self.raw_done)))?, None),
            None => {
                let Some(src) = self.slack_source.0.clone() else { return Ok(None) };
                let mut read = src.borrow_mut();
                read(self, &refresh).map_err(StageError::Slacks)?
            }
        };
        let read: Vec<usize> = match &self.incremental_candidates {
            Some(c) => c.clone(),
            None => (0..self.nets.len()).collect(),
        };
        for k in read {
            let n = &mut self.nets[k];
            n.slack = *m.get(&n.name).ok_or_else(|| StageError::Slacks(format!("net {} has no timer slack in read {}", n.name, self.raw_done)))?;
        }
        self.raw_done += 1;
        Ok(Some(timer_worst.unwrap_or_else(|| m.values().copied().fold(0.0f32, f32::min))))
    }

    /// `updateCriticality` (OpenROAD #12450, in the b6cfa691 pin).
    ///
    /// Upstream rules: the worst slack starts at 0 and is the minimum over every net's slack — in
    /// an incremental route the timer's worst slack instead (only the rerouted nets were
    /// refreshed), passed as `timer_worst`. Then per net, in index order: a net keeps its peak
    /// criticality; a CLOCK-typed net is 1; otherwise a negative slack raises it to
    /// `min(1, slack / worst)` (f32). A net that is critical and has no pin caps yet takes them:
    /// per instance terminal its liberty port's capacitance, the driver's drive resistance instead;
    /// per port its SDC load, the driving port's SDC drive resistance instead (0 where none).
    pub fn update_criticality(&mut self, timer_worst: Option<f32>, stage: i32, mut trace: Option<&mut Vec<String>>) {
        let worst = match (self.incremental_candidates.is_some(), timer_worst) {
            (true, Some(w)) => 0.0f32.min(w),
            _ => self.nets.iter().fold(0.0f32, |w, n| w.min(n.slack)),
        };
        if let Some(t) = trace.as_deref_mut() {
            t.push(format!("VYGD|worst|{stage}|{}|{:08x}", i32::from(self.incremental_candidates.is_some()), worst.to_bits()));
        }
        for n in &mut self.nets {
            let mut criticality = n.criticality;
            if n.is_clock_sig {
                criticality = 1.0;
            } else if n.slack < 0.0 {
                criticality = criticality.max(1.0f32.min(n.slack / worst));
            }
            n.criticality = criticality;
            if criticality > 0.0 && n.pin_caps.is_empty() {
                let mut caps = vec![0.0f32; n.num_pins()];
                for (pin, term) in n.pin_terms.iter().enumerate() {
                    let Some(&(cap, drive)) = self.pin_loads.get(term) else { continue };
                    if pin as i32 == n.driver_pin_index {
                        n.driver_resistance = drive;
                    } else {
                        caps[pin] = cap;
                    }
                }
                n.pin_caps = caps;
            }
            if let Some(t) = trace.as_deref_mut() {
                let caps: String = n.pin_caps.iter().map(|c| format!("{:08x};", c.to_bits())).collect();
                t.push(format!("VYGD|crit|{stage}|{}|{}|{:08x}|{:08x}|{:08x}|{}|{caps}", n.index, n.name, n.slack.to_bits(), n.criticality.to_bits(), n.driver_resistance.to_bits(), n.driver_pin_index));
            }
        }
    }

    /// `demoteNonCriticalNets` (OpenROAD #12450): every net of criticality 0 takes the demoted
    /// slack, so the reroute sorts put it first.
    fn demote_non_critical_nets(&mut self, _stage: i32, mut trace: Option<&mut Vec<String>>) {
        for n in &mut self.nets {
            if n.criticality == 0.0 {
                n.slack = DEMOTED_SLACK;
                if let Some(t) = trace.as_deref_mut() {
                    t.push(format!("VYGD|demote|{}|{}", n.index, n.name));
                }
            }
        }
    }

    /// `setInitialNetSlacks` (stage 1, with timing): every net's slack from the timer's first read
    /// — the per-sort capture's or the computed stage-1 map — then the criticalities on them.
    ///
    /// Upstream rule: in an incremental route only the rerouted nets are read again
    /// (`refreshNetSlacks`), and the worst slack is the timer's.
    pub fn set_initial_net_slacks(&mut self, order: &[usize], mut trace: Option<&mut Vec<String>>) -> Result<(), StageError> {
        if self.incremental_candidates.is_some() {
            let worst = self.read_net_slacks(trace.as_deref_mut())?;
            self.update_criticality(worst, 1, trace);
            return Ok(());
        }
        self.take_sort_slacks(order)?;
        self.update_criticality(None, 1, trace);
        Ok(())
    }

    /// `updateNetSlacks`' choice of what to estimate again: an incremental route estimates
    /// nothing; the route's first refresh is the full estimate (and clears the dirty list); every
    /// later one takes the dirty list, sorted and unique (`refreshDirtyParasitics`), and clears it.
    pub fn take_slack_refresh(&mut self) -> SlackRefresh {
        if self.incremental_candidates.is_some() {
            return SlackRefresh::Incremental;
        }
        if !self.full_slack_update_done {
            self.full_slack_update_done = true;
            self.parasitics_dirty_nets.clear();
            return SlackRefresh::Full;
        }
        let mut dirty = std::mem::take(&mut self.parasitics_dirty_nets);
        dirty.sort_unstable();
        dirty.dedup();
        SlackRefresh::Rerouted(dirty)
    }

    /// `collectReroutedNets`: a stage's rerouted nets join the dirty list for the next refresh
    /// (an incremental route collects nothing: it does not estimate). `stage` tags the trace.
    pub fn collect_rerouted_nets(&mut self, nets: &[usize], stage: i32, trace: Option<&mut Vec<String>>) {
        if let Some(t) = trace {
            trace::collect(t, stage, self.incremental_candidates.is_some(), nets);
        }
        if self.incremental_candidates.is_some() {
            return;
        }
        self.parasitics_dirty_nets.extend_from_slice(nets);
    }

    /// `patternRouteCritical` (stage 2, OpenROAD #12450): with timing and a delay model only. The
    /// first routes are timed (`updateCriticalNets`); the nets of positive criticality, in the
    /// given order, stably re-sorted by slack and size, are each ripped up and pattern-routed again
    /// (no detours) with the delay cost on, then collected for the next refresh.
    pub fn pattern_route_critical(&mut self, order: &[usize], alphas: &[f32], stt: pattern_route::SteinerBuilder<'_>, log: &mut dyn crate::log::Sink, mut trace: Option<&mut Vec<String>>) -> Result<(), StageError> {
        if !self.has_timing || !self.grid.has_delay_model() {
            return Ok(());
        }
        self.update_critical_nets(2, trace.as_deref_mut())?;
        let mut nets: Vec<usize> = order.iter().copied().filter(|&k| self.nets[k].criticality > 0.0).collect();
        self.sort_net_indices(&mut nets, 2, trace.as_deref_mut())?;
        if let Some(t) = trace.as_deref_mut() {
            for (pos, &k) in nets.iter().enumerate() {
                t.push(format!("VYGD|critorder|{pos}|{k}|{}", self.nets[k].name));
            }
        }
        for &k in nets.iter() {
            if self.nets[k].num_pins() < 2 {
                continue;
            }
            let mut ripped = Vec::new();
            self.commit_net(k, true, &mut ripped)?;
            if let Some(t) = trace.as_deref_mut() {
                trace::commits(t, &ripped, 2);
            }
            let cx = pattern_route::CostContext { grid: &self.grid, design: &self.design, constants: &self.constants, cost_multiplier: self.cost_multiplier };
            let route = pattern_route::pattern_route_net(&mut self.nets[k], alphas[k], stt, &cx, None, log).map_err(StageError::Pattern)?;
            let mut commits = Vec::new();
            self.commit_net(k, false, &mut commits)?;
            if let Some(t) = trace.as_deref_mut() {
                trace::net_route(t, &self.nets[k], &route, &commits, 2);
            }
        }
        self.collect_rerouted_nets(&nets, 2, trace);
        Ok(())
    }

    fn sort_by_slack_then_hp(&self, indices: &mut [usize]) {
        indices.sort_by(|&a, &b| {
            let (na, nb) = (&self.nets[a], &self.nets[b]);
            (na.slack, na.bounding_box.hp()).partial_cmp(&(nb.slack, nb.bounding_box.hp())).unwrap_or(std::cmp::Ordering::Equal)
        });
    }

    /// `patternRoute` (stage 1): every net in the neutral order; a net of two or more pins is
    /// pattern-routed and its tree's usage committed before the next is routed.
    ///
    /// `alphas[k]` is net `k`'s Steiner alpha. With `trace`, the stage's records are appended.
    ///
    /// ⚠️ The list is sorted IN PLACE, as upstream's is: an incremental route hands the sorted
    /// list on to stages 3 and 4.
    pub fn pattern_route(&mut self, order: &mut [usize], alphas: &[f32], stt: pattern_route::SteinerBuilder<'_>, log: &mut dyn crate::log::Sink, mut trace: Option<&mut Vec<String>>) -> Result<(), StageError> {
        // setInitialNetSlacks (with timing): the slacks and criticalities stage 1 routes on. The
        // sort below then reads them (its own capture taken already).
        if self.has_timing {
            self.set_initial_net_slacks(order, trace.as_deref_mut())?;
            self.sort_by_slack_then_hp(order);
        } else {
            self.sort_net_indices(order, 1, None)?;
        }
        if let Some(t) = trace.as_deref_mut() {
            trace::order(t, self, order, 1);
        }
        for &k in order.iter() {
            if self.nets[k].num_pins() < 2 {
                continue;
            }
            let cx = pattern_route::CostContext { grid: &self.grid, design: &self.design, constants: &self.constants, cost_multiplier: 1.0 };
            let route = pattern_route::pattern_route_net(&mut self.nets[k], alphas[k], stt, &cx, None, log).map_err(StageError::Pattern)?;
            let mut commits = Vec::new();
            let tree = self.nets[k].routing_tree.clone().expect("set by the route");
            self.grid.commit_tree(&self.design, &tree, false, &self.nets[k].ndr_costs, false, &mut commits).map_err(StageError::Commit)?;
            if let Some(t) = trace.as_deref_mut() {
                trace::net_route(t, &self.nets[k], &route, &commits, 1);
            }
        }
        if let Some(t) = trace {
            trace::demand(t, &self.grid, 1);
        }
        Ok(())
    }

    /// `updateCongestedNets(threshold 1)` over every routed net, in index order: those whose removal
    /// would relieve some overflow (`reliefScore` > 0: wires, wrong-way cells and via-stack pads,
    /// pin-access pads excluded). Empty means stages 3 to 5 have nothing to do. `tag` is the stage
    /// the trace records it under.
    pub fn congested_nets(&self, tag: i32, trace: Option<&mut Vec<String>>) -> Vec<usize> {
        let scope: Vec<usize> = match &self.incremental_candidates {
            Some(c) => c.clone(),
            None => (0..self.nets.len()).collect(),
        };
        let out: Vec<usize> = scope
            .into_iter()
            .filter(|&k| self.nets[k].routing_tree.is_some() && self.grid.relief_score(&self.design, &self.nets[k], 1.0) > 0.0)
            .collect();
        if let Some(t) = trace {
            t.push(format!("VYGC|cong|{tag}|{}|{}", out.len(), trace::list(&out)));
        }
        out
    }

    /// Rip up or restore one net's tree, its commits appended.
    fn commit_net(&mut self, k: usize, rip_up: bool, commits: &mut Vec<grid_graph::Commit>) -> Result<(), StageError> {
        let Some(tree) = self.nets[k].routing_tree.clone() else { return Ok(()) };
        self.grid.commit_tree(&self.design, &tree, rip_up, &self.nets[k].ndr_costs, self.nets[k].adopted, commits).map_err(StageError::Commit)
    }

    /// `patternRouteWithDetours` (stage 3): the overflow view taken ONCE, the congested nets in the
    /// neutral order, each ripped up and pattern-routed again with detours through the view.
    pub fn pattern_route_with_detours(&mut self, nets: &mut [usize], alphas: &[f32], stt: pattern_route::SteinerBuilder<'_>, log: &mut dyn crate::log::Sink, mut trace: Option<&mut Vec<String>>) -> Result<(), StageError> {
        if nets.is_empty() {
            return Ok(());
        }
        if self.has_timing {
            self.update_critical_nets(3, trace.as_deref_mut())?;
        }
        let view = self.grid.extract_congestion_view();
        if let Some(t) = trace.as_deref_mut() {
            trace::congestion_view(t, &view);
        }
        self.sort_for_reroute(nets, 3, trace.as_deref_mut())?;
        if let Some(t) = trace.as_deref_mut() {
            trace::order(t, self, nets, 3);
        }
        for &k in nets.iter() {
            if self.nets[k].num_pins() < 2 {
                continue;
            }
            // The rip-up is recorded before the route, as the reference's trace has it.
            let mut ripped = Vec::new();
            self.commit_net(k, true, &mut ripped)?;
            if let Some(t) = trace.as_deref_mut() {
                trace::commits(t, &ripped, 3);
            }
            let cx = pattern_route::CostContext { grid: &self.grid, design: &self.design, constants: &self.constants, cost_multiplier: self.cost_multiplier };
            let route = pattern_route::pattern_route_net(&mut self.nets[k], alphas[k], stt, &cx, Some(&view), log).map_err(StageError::Pattern)?;
            let mut commits = Vec::new();
            self.commit_net(k, false, &mut commits)?;
            if let Some(t) = trace.as_deref_mut() {
                trace::net_route(t, &self.nets[k], &route, &commits, 3);
            }
        }
        self.collect_rerouted_nets(nets, 3, trace.as_deref_mut());
        if let Some(t) = trace {
            trace::demand(t, &self.grid, 3);
        }
        Ok(())
    }

    /// `mazeRoute(nets, stage, iteration)` (stage 4 at iteration 0, each RRR iteration as stage 5):
    /// the critical-net refresh, the wire-cost view taken with every net in place, the nets
    /// sorted, then ONE NET AT A TIME a transaction (#11829): the net's route and access points
    /// saved, its tree's usage removed and the view re-priced along it, routed on a sparsified
    /// grid whose offset steps after every net, its tree laid onto layers by pattern routing and
    /// committed. The overflow change on the edges the old and new trees touch decides it: above
    /// `MAZE_ACCEPT_TOLERANCE` the new route is ripped up and the saved one restored. Only the
    /// accepted nets are collected for the next slack refresh. Returns the accepted nets' summed
    /// overflow change.
    pub fn maze_route(&mut self, nets: &mut [usize], stage: i32, iteration: i32, options: &RerouteOptions, log: &mut dyn crate::log::Sink, mut trace: Option<&mut Vec<String>>) -> Result<f64, StageError> {
        if nets.is_empty() {
            return Ok(0.0);
        }
        // The relief's passes skip the slack refresh, which would re-time each one.
        if self.has_timing && options.refresh_critical {
            self.update_critical_nets(stage, trace.as_deref_mut())?;
        }
        let mut view: grid_graph::View<f64> = Vec::new();
        self.grid.extract_wire_cost_view(&mut view, &[], &self.constants, self.cost_multiplier);
        self.sort_maze_net_indices(nets, stage, trace.as_deref_mut())?;
        if let Some(t) = trace.as_deref_mut() {
            trace::wire_cost_view(t, &view, stage);
        }
        let mut grid = maze_route::SparseGrid::new(10, 10, 0, 0);
        let mut ndr_view: grid_graph::View<f64> = Vec::new();
        let (mut rejected, mut overflow_change) = (0usize, 0.0f64);
        let mut accepted: Vec<usize> = Vec::with_capacity(nets.len());
        for &k in nets.iter() {
            if self.nets[k].num_pins() < 2 {
                continue;
            }
            let saved = self.nets[k].save_route();
            let mut touched = self.tree_edges(k)?;
            let mut delta = -self.grid.sum_overflow(&touched);
            let mut ripped = Vec::new();
            self.commit_net(k, true, &mut ripped)?;
            delta += self.grid.sum_overflow(&touched);
            self.update_view_along(k, &mut view)?;
            if let Some(t) = trace.as_deref_mut() {
                trace::commits(t, &ripped, stage);
            }
            let selected = pattern_route::select_access_points(&mut self.nets[k], &self.grid, log).map_err(StageError::Pattern)?;
            let has_ndr = self.nets[k].has_ndr();
            if has_ndr {
                self.grid.extract_wire_cost_view(&mut ndr_view, &self.nets[k].ndr_costs, &self.constants, self.cost_multiplier);
            }
            let (sparse, arena, found, steiner) = maze_route::maze_tree(&selected, if has_ndr { &ndr_view } else { &view }, &grid, &self.grid).map_err(StageError::Maze)?;
            let cx = pattern_route::CostContext { grid: &self.grid, design: &self.design, constants: &self.constants, cost_multiplier: self.cost_multiplier };
            let mut route = pattern_route::pattern_route_tree(&mut self.nets[k], steiner, &cx).map_err(StageError::Pattern)?;
            route.maze = Some((sparse, arena, found));
            touched = self.tree_edges(k)?;
            delta -= self.grid.sum_overflow(&touched);
            let mut commits = Vec::new();
            self.commit_net(k, false, &mut commits)?;
            delta += self.grid.sum_overflow(&touched);
            let max_length = options.max_length(k);
            let keep = maze_accepts(delta, max_length, GridGraph::tree_length(self.nets[k].routing_tree.as_ref()));
            if let Some(t) = trace.as_deref_mut() {
                // The reference's order: the access points (chosen by the sparse graph), the maze
                // (graph, paths, tree), then the DAG, the tree and the commits.
                let mut lines = Vec::new();
                trace::net_route(&mut lines, &self.nets[k], &route, &commits, stage);
                let split = lines.iter().position(|l| !(l.starts_with("VYGC|odbap|") || l.starts_with("VYGC|shapeap|"))).unwrap_or(lines.len());
                let mut maze = Vec::new();
                trace::maze(&mut maze, &self.nets[k], &route, &grid);
                lines.splice(split..split, maze);
                t.extend(lines);
                trace::maze_accept(t, stage, iteration, k, delta, keep, max_length.is_finite(), touched.len());
            }
            if keep {
                overflow_change += delta;
                accepted.push(k);
                if let Some(kept) = self.relief_kept.as_mut() {
                    kept.insert(k);
                }
            } else {
                let mut rollback = Vec::new();
                self.commit_net(k, true, &mut rollback)?;
                self.update_view_along(k, &mut view)?;
                self.nets[k].restore_route(saved);
                self.commit_net(k, false, &mut rollback)?;
                rejected += 1;
                if let Some(t) = trace.as_deref_mut() {
                    trace::commits(t, &rollback, stage);
                }
            }
            self.update_view_along(k, &mut view)?;
            grid.step();
        }
        if let Some(t) = trace.as_deref_mut() {
            trace::demand(t, &self.grid, stage);
            trace::maze_return(t, stage, iteration, accepted.len(), rejected, overflow_change);
        }
        self.collect_rerouted_nets(&accepted, stage, trace);
        Ok(overflow_change)
    }

    /// `mazeRoute`'s `sortForReroute` call and its trace (the sorted order, then the `order`
    /// records).
    fn sort_maze_net_indices(&mut self, nets: &mut [usize], stage: i32, trace: Option<&mut Vec<String>>) -> Result<(), StageError> {
        let mut sorted_trace = Vec::new();
        self.sort_for_reroute(nets, stage, Some(&mut sorted_trace))?;
        if let Some(t) = trace {
            t.extend(sorted_trace);
            trace::order(t, self, nets, stage);
        }
        Ok(())
    }

    /// `collectTreeEdges(*net)` for net `k`: the edges its current tree charges.
    fn tree_edges(&self, k: usize) -> Result<Vec<(usize, i32, i32)>, StageError> {
        let n = &self.nets[k];
        self.grid.collect_tree_edges(&self.design, n.routing_tree.as_ref(), n.adopted, &n.ndr_costs).map_err(StageError::Commit)
    }

    /// `updateWireCostView(view, *net)` for net `k`'s current tree (none: nothing to re-price).
    fn update_view_along(&self, k: usize, view: &mut grid_graph::View<f64>) -> Result<(), StageError> {
        self.grid.update_wire_cost_view(view, &self.design, &self.nets[k], &self.constants, self.cost_multiplier).map_err(StageError::Commit)
    }

    /// `iterativeRRR` (stage 5): only with integer overflow left; up to `iterations` rounds, each
    /// taking the congested nets again (stopping when none), demoting an NDR net congested two
    /// rounds running to the default rule, raising the logistic slope by 1 up to 6, and maze-
    /// routing the congested set. A round's overflow change is its demotions' plus its maze
    /// pass's; after `RRR_MAX_STAGNANT_PASSES` rounds in a row that each remove less than
    /// `RRR_MIN_PASS_IMPROVEMENT` track, the loop stops (GRT-0124) — unless a congested NDR net
    /// is still waiting to be demoted. The multiplier is reset after, and with `verbose_` the
    /// demotions are totalled (GRT-0306).
    pub fn iterative_rrr(&mut self, nets: &mut Vec<usize>, iterations: i32, options: &RerouteOptions, log: &mut dyn crate::log::Sink, mut trace: Option<&mut Vec<String>>) -> Result<(), StageError> {
        if self.grid.total_overflow() == 0 {
            return Ok(());
        }
        let mut streak: std::collections::HashMap<usize, i32> = std::collections::HashMap::new();
        let mut stagnant_passes = 0;
        let mut soft_ndr_demotions = 0usize;
        let mut multiplier = 1.0f64;
        for i in 1..=iterations {
            *nets = self.congested_nets(5, trace.as_deref_mut());
            if nets.is_empty() {
                break;
            }
            let current: std::collections::HashSet<usize> = nets.iter().copied().collect();
            let mut demoted = Vec::new();
            let mut commits = Vec::new();
            // A demotion relieves overflow too, so it counts toward the pass's change.
            let mut overflow_change = 0.0f64;
            // A congested NDR net not demoted yet is demoted if it stays congested.
            let mut demotion_pending = false;
            for &k in nets.iter() {
                if !self.nets[k].has_ndr() {
                    continue;
                }
                let s = streak.entry(k).or_insert(0);
                *s += 1;
                if *s >= 2 {
                    let touched = self.tree_edges(k)?;
                    overflow_change -= self.grid.sum_overflow(&touched);
                    self.commit_net(k, true, &mut commits)?;
                    self.nets[k].set_soft_ndr();
                    self.commit_net(k, false, &mut commits)?;
                    overflow_change += self.grid.sum_overflow(&touched);
                    demoted.push(self.nets[k].name.clone());
                } else {
                    demotion_pending = true;
                }
            }
            for (k, s) in streak.iter_mut() {
                if !current.contains(k) {
                    *s = 0;
                }
            }
            if !demoted.is_empty() {
                soft_ndr_demotions += demoted.len();
                log.warn("GRT", 305, format!("Demoted {} NDR net(s) to default rule to reduce congestion (use debug 'softNDR' for net list).", demoted.len()));
            }
            if multiplier < 6.0 {
                multiplier += 1.0;
            }
            self.cost_multiplier = multiplier;
            report_extra_iteration(self.verbose, i, iterations, log);
            if let Some(t) = trace.as_deref_mut() {
                trace::commits(t, &commits, 5);
                t.push(format!("VYGC|rrr|{i}|{multiplier}|{}|{}|demoted={}", nets.len(), trace::list(nets.iter()), demoted.iter().map(|d| format!("{d},")).collect::<String>()));
            }
            // Only the congested nets are re-mazed, incremental or not (aeb3de12040): the
            // incremental scope is in the congested-set scan, which looks only at the candidates.
            overflow_change += self.maze_route(nets, 5, i, options, log, trace.as_deref_mut())?;
            stagnant_passes = rrr_stagnant_passes(stagnant_passes, overflow_change);
            if let Some(t) = trace.as_deref_mut() {
                trace::rrr_stop(t, i, overflow_change, stagnant_passes, demotion_pending, self.grid.total_overflow());
            }
            if rrr_stops(stagnant_passes, demotion_pending) {
                // Reported only with overflow left; an incremental route defers to GRT-0128.
                if rrr_reports_stop(self.verbose, self.incremental_candidates.is_some(), i, iterations, self.grid.total_overflow()) {
                    report_rrr_stopped(i, log);
                }
                break;
            }
        }
        self.cost_multiplier = 1.0;
        if self.verbose && soft_ndr_demotions > 0 {
            log.info("GRT", 306, format!("Iterative RRR soft-demoted {soft_ndr_demotions} NDR net(s) total."));
        }
        let residual = self.grid.total_overflow();
        if residual > 0 && self.incremental_candidates.is_none() {
            log.warn("GRT", 118, format!("Iterative RRR finished with congestion remaining ({residual})."));
        }
        Ok(())
    }
}

/// `iterativeRRR`'s `kMinPassImprovement` and `kMaxStagnantPasses`: stop after this many rounds
/// in a row that each remove less than one track of overflow.
pub const RRR_MIN_PASS_IMPROVEMENT: f64 = 1.0;
pub const RRR_MAX_STAGNANT_PASSES: i32 = 2;

/// `stagnant_passes = -overflow_change < kMinPassImprovement ? stagnant_passes + 1 : 0`.
pub fn rrr_stagnant_passes(stagnant_passes: i32, overflow_change: f64) -> i32 {
    if -overflow_change < RRR_MIN_PASS_IMPROVEMENT { stagnant_passes + 1 } else { 0 }
}

/// `stagnant_passes >= kMaxStagnantPasses && !demotion_pending`.
pub fn rrr_stops(stagnant_passes: i32, demotion_pending: bool) -> bool {
    stagnant_passes >= RRR_MAX_STAGNANT_PASSES && !demotion_pending
}

/// `verbose_ && !incremental_routing_ && i < congestion_iterations_ && totalOverflow() > 0`:
/// GRT-0124 is reported only for a stop before the last round with overflow left; an incremental
/// route defers to GRT-0128.
pub fn rrr_reports_stop(verbose: bool, incremental: bool, i: i32, iterations: i32, total_overflow: i32) -> bool {
    verbose && !incremental && i < iterations && total_overflow > 0
}

/// GRT-0124, `iterativeRRR`'s stagnation stop before its last round: the round, the passes and
/// the improvement (`{:.0f}` of 1.0 prints `1`).
pub fn report_rrr_stopped(i: i32, log: &mut dyn crate::log::Sink) {
    log.info("GRT", 124, format!("Iterative RRR stopped after iteration {i}: the last {RRR_MAX_STAGNANT_PASSES} iterations each removed less than {RRR_MIN_PASS_IMPROVEMENT:.0} track of overflow."));
}

/// One layer's line of the CUGR congestion report (GRT-0130).
#[derive(Debug, Clone, Default)]
struct CongestionRow {
    name: String,
    dir: &'static str,
    resource: f64,
    wire: f64,
    via: f64,
    demand: f64,
    wire_overflow: f64,
    via_overflow: f64,
    max_edge_overflow: f64,
}

impl Cugr {
    /// `CUGR::reportCongestion` (GRT-0130), the verbose congestion table `finishGlobalRouting`
    /// writes for a CUGR route.
    ///
    /// Upstream rules: the via-stub share of each edge's demand is every routed net's via-column
    /// pads (`accumulateViaDemand`: the stack's pad on each flanking edge, times the net's NDR
    /// factor), the wire share the rest. One row per layer in layer order; a layer below the min
    /// routing layer is all zeros. Per edge (an H layer's x below `x_size - 1`, a V layer's y
    /// below `y_size - 1`): resource is the capacity floored at 0, an edge whose demand exceeds
    /// it overflows, the excess split between via and wire by the via share of the demand
    /// (clamped to [0, 1]). The wire column is demand minus via, floored at 0. Usage is
    /// 100 × demand / resource (0 with no resource). The overflow columns appear only when some
    /// edge overflows. Values print with two decimals; the total row sums the rows and keeps the
    /// largest edge overflow.
    pub fn report_congestion(&self, log: &mut dyn crate::log::Sink) {
        let g = &self.grid;
        let (nl, xs, ys) = (g.num_layers, g.x_size, g.y_size);
        let flat = |l: usize, x: usize, y: usize| (l * xs + x) * ys + y;
        let mut via_demand = vec![0.0f64; nl * xs * ys];
        for net in &self.nets {
            let Some(tree) = &net.routing_tree else { continue };
            let Ok(charges) = g.tree_demands(&self.design, tree, net.adopted, &net.ndr_costs) else { continue };
            for c in charges.iter().filter(|c| c.kind == grid_graph::DemandKind::ViaPad) {
                via_demand[flat(c.layer, c.edge.x as usize, c.edge.y as usize)] += c.demand * c.factor;
            }
        }
        let mut rows = Vec::with_capacity(nl);
        let mut overflowed_edges = 0usize;
        for layer in 0..nl {
            let horizontal = g.layer_directions[layer] == layers::H;
            let mut row = CongestionRow { name: g.layer_names.get(layer).cloned().unwrap_or_default(), dir: if horizontal { "H" } else { "V" }, ..Default::default() };
            if layer < g.min_routing_layer {
                rows.push(row);
                continue;
            }
            let (x_max, y_max) = if horizontal { (xs.saturating_sub(1), ys) } else { (xs, ys.saturating_sub(1)) };
            for x in 0..x_max {
                for y in 0..y_max {
                    let edge = &g.graph_edges[layer][x][y];
                    let capacity = edge.capacity.max(0.0);
                    let edge_via = via_demand[flat(layer, x, y)];
                    row.resource += capacity;
                    row.demand += edge.demand;
                    row.via += edge_via;
                    let edge_overflow = edge.demand - capacity;
                    if edge_overflow > 0.0 {
                        let via_fraction = if edge.demand > 0.0 { (edge_via / edge.demand).clamp(0.0, 1.0) } else { 0.0 };
                        row.via_overflow += edge_overflow * via_fraction;
                        row.wire_overflow += edge_overflow * (1.0 - via_fraction);
                        row.max_edge_overflow = row.max_edge_overflow.max(edge_overflow);
                        overflowed_edges += 1;
                    }
                }
            }
            row.wire = (row.demand - row.via).max(0.0);
            rows.push(row);
        }
        let mut total = CongestionRow { name: "Total".into(), ..Default::default() };
        for r in &rows {
            total.resource += r.resource;
            total.wire += r.wire;
            total.via += r.via;
            total.demand += r.demand;
            total.wire_overflow += r.wire_overflow;
            total.via_overflow += r.via_overflow;
            total.max_edge_overflow = total.max_edge_overflow.max(r.max_edge_overflow);
        }
        let has_overflow = overflowed_edges > 0;
        let base = |c: [&str; 7]| format!("{:<7} {:>3} {:>12} {:>12} {:>12} {:>12} {:>10}", c[0], c[1], c[2], c[3], c[4], c[5], c[6]);
        let extra = |c: [&str; 3]| format!(" {:>10} {:>10} {:>13}", c[0], c[1], c[2]);
        let f2 = |v: f64| format!("{v:.2}");
        let line = |r: &CongestionRow| {
            let usage = if r.resource > 0.0 { 100.0 * r.demand / r.resource } else { 0.0 };
            let mut s = base([&r.name, r.dir, &f2(r.resource), &f2(r.wire), &f2(r.via), &f2(r.demand), &f2(usage)]);
            if has_overflow {
                s += &extra([&f2(r.wire_overflow), &f2(r.via_overflow), &f2(r.max_edge_overflow)]);
            }
            s
        };
        log.info("GRT", 130, "CUGR congestion report:");
        let mut header = base(["Layer", "Dir", "Resource", "Wire Dmd", "Via Dmd", "Total Dmd", "Usage (%)"]);
        if has_overflow {
            header += &extra(["Wire Ovf", "Via Ovf", "Max Edge Ovf"]);
        }
        let rule = "-".repeat(header.len());
        log.report(header);
        log.report(rule.clone());
        for r in &rows {
            log.report(line(r));
        }
        log.report(rule);
        log.report(line(&total));
    }
}

/// `reportIncrementalCongestion`, at the end of an incremental scope (`endIncremental`, the
/// antenna repair's `IncrementalGRoute`): GRT-0128 when the route left overflow. Returns whether
/// it warned (the global router is then congested).
///
/// Upstream rules: it reports once per pending update — an incremental CUGR update that rerouted
/// at least one net (the relief's moved nets included) sets the report pending, the report clears
/// it — and only with CUGR's total overflow (`totalOverflow`, summed over the layers) above 0.
pub fn report_incremental_congestion(cugr: &mut Cugr, log: &mut dyn crate::log::Sink) -> bool {
    if !std::mem::take(&mut cugr.incremental_congestion_report_pending) {
        return false;
    }
    let congested = cugr.grid.total_overflow() > 0;
    if congested {
        log.warn("GRT", 128, "Incremental global routing finished with congestion. Check the congestion regions in the DRC Viewer.");
    }
    congested
}

/// `iterativeRRR`, each round after the cost multiplier is raised and before its maze pass: with
/// `verbose_`, GRT-0117 names the round and the round limit (`congestion_iterations_`). Both
/// values are loop counters — nothing a stage computed.
pub fn report_extra_iteration(verbose: bool, i: i32, iterations: i32, log: &mut dyn crate::log::Sink) {
    if verbose {
        log.info("GRT", 117, format!("Start extra iteration {i}/{iterations}"));
    }
}

impl Cugr {
    /// `gridlineCenter(dimension, index)`: a gcell's LOW gridline plus half the NOMINAL gcell —
    /// not the gcell's own centre (the last gcell is wider).
    pub fn gridline_center(&self, dimension: usize, index: i32) -> i32 {
        self.grid.gridlines[dimension][index as usize] + self.design.gridline_spacing / 2
    }

    /// `GRNet::isLocal`: no preferred access point, or every one at the same cell.
    pub fn is_local(net: &grnet::GrNet) -> bool {
        let mut cells = net.preferred_aps.values().map(|&(p, _)| p);
        match cells.next() {
            None => true,
            Some(first) => cells.all(|p| p == first),
        }
    }

    /// `getNetRoute` / `buildNetRoute`: a net of two or more pins that is not local, as DBU
    /// segments at gridline centres, in tree preorder.
    ///
    /// Upstream rule: a same-layer child is one segment from the lower to the higher corner, a
    /// degenerate one (same cell) skipped; a layer change is one via segment per layer crossed, at
    /// the parent's cell, bottom up. Layers are 1-based routing levels.
    pub fn net_route(&self, net: &grnet::GrNet) -> Vec<crate::GSegment> {
        let mut route = Vec::new();
        let Some(tree) = net.routing_tree.as_ref() else { return route };
        if net.num_pins() < 2 || Cugr::is_local(net) {
            return route;
        }
        for n in tree.preorder() {
            let node = &tree.nodes[n];
            for &ch in &node.children {
                let child = &tree.nodes[ch];
                if node.layer == child.layer {
                    if node.p == child.p {
                        continue;
                    }
                    route.push(crate::GSegment {
                        init_x: self.gridline_center(0, node.p.x.min(child.p.x)),
                        init_y: self.gridline_center(1, node.p.y.min(child.p.y)),
                        init_layer: node.layer + 1,
                        final_x: self.gridline_center(0, node.p.x.max(child.p.x)),
                        final_y: self.gridline_center(1, node.p.y.max(child.p.y)),
                        final_layer: child.layer + 1,
                        is_jumper: false,
                    });
                } else {
                    let (x, y) = (self.gridline_center(0, node.p.x), self.gridline_center(1, node.p.y));
                    for l in node.layer.min(child.layer)..node.layer.max(child.layer) {
                        route.push(crate::GSegment { init_x: x, init_y: y, init_layer: l + 1, final_x: x, final_y: y, final_layer: l + 2, is_jumper: false });
                    }
                }
            }
        }
        route
    }

    /// `getITermsAccessPoints` / `getBTermsAccessPoints` for one pin, by terminal name: the chosen
    /// cell's LOW gridlines and the top of the pin's layer interval, as a 1-based layer.
    pub fn pin_access_point(&self, net: &grnet::GrNet, pin_name: &str, is_port: bool) -> Option<(i32, i32, i32)> {
        let design_net = self.design.nets.get(net.index)?;
        let pin = design_net.pins.iter().find(|p| p.name == pin_name && p.is_port == is_port)?;
        let &(p, layers) = net.preferred_aps.get(&pin.index)?;
        Some((self.grid.gridlines[0][p.x as usize], self.grid.gridlines[1][p.y as usize], layers.high + 1))
    }
}

/// `kReliefTolerance`: the added overflow, and a round's gain, below which the relief sees nothing.
pub const RELIEF_TOLERANCE: f64 = 1e-9;
/// `kReliefRounds`: at most this many rounds of neighbours added.
pub const RELIEF_ROUNDS: i32 = 5;
/// `kReliefMargin`: gcells a net's pin box is grown by to reach a congested gcell.
pub const RELIEF_MARGIN: i32 = 5;
/// `kMaxReliefStretch`: a neighbour's reroute may lengthen its route by at most a quarter.
pub const MAX_RELIEF_STRETCH: f64 = 1.25;

impl Cugr {
    /// `addedOverflow(edge)`: the edge's overflow above the baseline (0 where the baseline has none).
    pub fn added_overflow(&self, edge: (usize, i32, i32)) -> f64 {
        let baseline = match self.overflow_baseline.binary_search_by(|(e, _)| e.cmp(&edge)) {
            Ok(i) => self.overflow_baseline[i].1,
            Err(_) => 0.0,
        };
        self.grid.edge_overflow(edge) - baseline
    }

    /// `findCongestedEdges(nets)`: over the routed nets given, every edge of their trees whose added
    /// overflow exceeds the tolerance, sorted and unique.
    pub fn find_congested_edges(&self, nets: &[usize]) -> Result<Vec<(usize, i32, i32)>, StageError> {
        let mut congested = Vec::new();
        for &k in nets {
            if self.nets[k].routing_tree.is_none() {
                continue;
            }
            congested.extend(self.tree_edges(k)?.into_iter().filter(|&e| self.added_overflow(e) > RELIEF_TOLERANCE));
        }
        congested.sort_unstable();
        congested.dedup();
        Ok(congested)
    }

    /// `sumAddedOverflow(edges)`: each edge's added overflow, never below 0, in the list's order.
    pub fn sum_added_overflow(&self, edges: &[(usize, i32, i32)]) -> f64 {
        let mut sum = 0.0;
        for &e in edges {
            sum += self.added_overflow(e).max(0.0);
        }
        sum
    }

    /// `findNetsOnCongestedEdges(edges, is_candidate)`: in net order, every routed net of two or
    /// more pins that is not a candidate and not stale, whose pin box grown by `RELIEF_MARGIN`
    /// reaches a congested gcell (it must meet the gcells' box, then contain one of them), and
    /// whose tree uses one of the (sorted) congested edges.
    pub fn find_nets_on_congested_edges(&self, edges: &[(usize, i32, i32)], is_candidate: &[bool]) -> Result<Vec<usize>, StageError> {
        let mut gcells: Vec<(i32, i32)> = Vec::with_capacity(edges.len());
        let mut window = geo::BoxT::default();
        for &(_, x, y) in edges {
            gcells.push((x, y));
            window.update(geo::Point::new(x, y));
        }
        gcells.sort_unstable();
        gcells.dedup();
        let mut nets = Vec::new();
        for (k, n) in self.nets.iter().enumerate() {
            if is_candidate[k] || n.num_pins() < 2 || n.routing_tree.is_none() || n.stale {
                continue;
            }
            let b = n.bounding_box;
            let grown = geo::BoxT::new(b.lx() - RELIEF_MARGIN, b.ly() - RELIEF_MARGIN, b.hx() + RELIEF_MARGIN, b.hy() + RELIEF_MARGIN);
            if !grown.has_intersect_with(&window) || !gcells.iter().any(|&(x, y)| grown.contains(geo::Point::new(x, y))) {
                continue;
            }
            if self.tree_edges(k)?.iter().any(|e| edges.binary_search(e).is_ok()) {
                nets.push(k);
            }
        }
        Ok(nets)
    }

    /// `relieveIncrementalOverflow`, at the end of an incremental route: the candidates' congested
    /// edges (added overflow only); none, or no overflow left in all (`totalOverflow() == 0`), and
    /// nothing moves. Otherwise up to `RELIEF_ROUNDS` rounds while congested edges remain: the
    /// nets on them join the candidates, each limited to `MAX_RELIEF_STRETCH` of its route's
    /// length as it stands, and `iterativeRRR` runs with those limits and no slack refresh; a
    /// round that gains no more than the tolerance on the edges' added overflow ends it, else the
    /// edges are found again. Returns the added nets whose route a kept reroute replaced, sorted.
    pub fn relieve_incremental_overflow(&mut self, iterations: i32, log: &mut dyn crate::log::Sink, mut trace: Option<&mut Vec<String>>) -> Result<Vec<usize>, StageError> {
        let rerouted = self.incremental_candidates.clone().unwrap_or_default();
        let mut congested = self.find_congested_edges(&rerouted)?;
        let total = self.grid.total_overflow();
        if let Some(t) = trace.as_deref_mut() {
            trace::relief_entry(t, rerouted.len(), &congested, total);
        }
        if congested.is_empty() || total == 0 {
            return Ok(Vec::new());
        }
        let mut is_candidate = vec![false; self.nets.len()];
        for &k in &rerouted {
            is_candidate[k] = true;
        }
        let mut options = RerouteOptions { relief_max_length: vec![f64::INFINITY; self.nets.len()], refresh_critical: false };
        let mut added_nets: Vec<usize> = Vec::new();
        let mut net_indices: Vec<usize> = Vec::new();
        self.relief_kept = Some(std::collections::BTreeSet::new());
        let mut round = 1;
        while round <= RELIEF_ROUNDS && !congested.is_empty() {
            let added = self.find_nets_on_congested_edges(&congested, &is_candidate)?;
            if added.is_empty() {
                break;
            }
            for &k in &added {
                is_candidate[k] = true;
                options.relief_max_length[k] = MAX_RELIEF_STRETCH * f64::from(GridGraph::tree_length(self.nets[k].routing_tree.as_ref()));
                self.incremental_candidates.get_or_insert_with(Vec::new).push(k);
                added_nets.push(k);
            }
            let before = self.sum_added_overflow(&congested);
            self.iterative_rrr(&mut net_indices, iterations, &options, log, trace.as_deref_mut())?;
            let after = self.sum_added_overflow(&congested);
            if let Some(t) = trace.as_deref_mut() {
                trace::relief_round(t, round, &self.nets, &added, congested.len(), before, after);
            }
            if before - after <= RELIEF_TOLERANCE {
                break;
            }
            congested = self.find_congested_edges(&rerouted)?;
            round += 1;
        }
        let kept = self.relief_kept.take().unwrap_or_default();
        let mut moved: Vec<usize> = added_nets.into_iter().filter(|k| kept.contains(k)).collect();
        moved.sort_unstable();
        if let Some(t) = trace {
            trace::relief_moved(t, &self.nets, &moved);
        }
        Ok(moved)
    }

    /// `markNetStale(db_net)`: a net CUGR holds keeps its old pins, so the relief must not move it.
    /// A net CUGR does not hold is left alone (no record).
    pub fn mark_net_stale(&mut self, k: Option<usize>, trace: Option<&mut Vec<String>>) {
        let Some(net) = k.and_then(|k| self.nets.get_mut(k)) else { return };
        net.stale = true;
        if let Some(t) = trace {
            t.push(format!("VYGR|stale|{}", net.name));
        }
    }

    /// `captureOverflowBaseline`: the overflow as it stands becomes the baseline the incremental
    /// relief keeps (`overflowedEdges`). Called at the end of a full route and after
    /// `initEngineWithExistingRouting` adopts the existing routing; never by an incremental route.
    pub fn capture_overflow_baseline(&mut self, trace: Option<&mut Vec<String>>) {
        self.overflow_baseline = self.grid.overflowed_edges();
        if let Some(t) = trace {
            trace::baseline(t, &self.overflow_baseline);
        }
    }

    /// `CUGR::updateNet(net)` for a net the router holds: its tree's demand released (with its
    /// adopted flag), the net rebuilt from `net_facts` as new — no preferred access points, slack
    /// 0 — with its rule's factors, kept at 1 if it was soft-demoted; queued for the next route.
    #[allow(clippy::too_many_arguments)]
    ///
    /// Upstream rule (OpenROAD #12450): the net keeps its peak criticality (an incremental route
    /// has no critical-net stage to win it back); its pin caps are read again for the new pins.
    pub fn update_net(&mut self, k: usize, pins: Vec<design::CugrPin>, layer_range: design::LayerRange, driver_term: &str, ndr_costs: Vec<f64>, ndr_widths: Vec<i32>, queue: &mut Vec<usize>) -> Result<(), StageError> {
        let was_soft = self.nets[k].soft_ndr;
        let (criticality, is_clock) = (self.nets[k].criticality, self.nets[k].is_clock_sig);
        if self.nets[k].routing_tree.is_some() {
            let mut commits = Vec::new();
            self.commit_net(k, true, &mut commits)?;
        }
        self.design.nets[k].pins = pins;
        self.design.nets[k].layer_range = layer_range;
        let mut n = grnet::GrNet::new(&self.design.nets[k], driver_term, &self.grid).map_err(|e| StageError::Maze(format!("{e:?}")))?;
        n.criticality = criticality;
        n.is_clock_sig = is_clock;
        n.ndr_costs = ndr_costs;
        n.ndr_widths = ndr_widths;
        if was_soft {
            n.set_soft_ndr();
        }
        self.nets[k] = n;
        queue.push(k);
        Ok(())
    }

    /// `CUGR::updateNet`'s branch for a net CUGR does not hold: the design appended it at `k`
    /// ([`design::Design::update_net`]); its GRNet is appended too, with its rule's factors, and
    /// queued. It starts at `criticality`: the reference's `upstreamCriticality` (OpenROAD
    /// #12450), the criticality of the net it was split from through buffers.
    #[allow(clippy::too_many_arguments)]
    pub fn add_net(&mut self, k: usize, driver_term: &str, ndr_costs: Vec<f64>, ndr_widths: Vec<i32>, criticality: f32, is_clock: bool, queue: &mut Vec<usize>) -> Result<(), StageError> {
        if k != self.nets.len() {
            return Err(StageError::Maze(format!("cugr: a new net at {k} with {} held — not aligned", self.nets.len())));
        }
        let mut n = grnet::GrNet::new(&self.design.nets[k], driver_term, &self.grid).map_err(|e| StageError::Maze(format!("{e:?}")))?;
        n.criticality = criticality;
        n.is_clock_sig = is_clock;
        n.ndr_costs = ndr_costs;
        n.ndr_widths = ndr_widths;
        self.nets.push(n);
        queue.push(k);
        Ok(())
    }

    /// `CUGR::route(true)`: the queued nets only — stage 1 on them (sorted in place), then stages
    /// 3 and 4 on ALL of them (no congested-set narrowing), then RRR scoped to them; no GRT-0118.
    pub fn route_incremental(&mut self, queued: Vec<usize>, iterations: i32, alphas: &[f32], stt: pattern_route::SteinerBuilder<'_>, log: &mut dyn crate::log::Sink, mut trace: Option<&mut Vec<String>>) -> Result<Vec<usize>, StageError> {
        if let Some(t) = trace.as_deref_mut() {
            t.push("VYGC|route|1".into());
        }
        // Nothing queued (a restore- or remove-only round): no stage runs, and `route` returns
        // before its end.
        if queued.is_empty() {
            return Ok(Vec::new());
        }
        // `route()`: one full estimate per route, the dirty list started empty.
        self.full_slack_update_done = false;
        self.parasitics_dirty_nets.clear();
        self.incremental_candidates = Some(queued.clone());
        if let Some(t) = trace.as_deref_mut() {
            trace::incremental_candidates(t, &self.nets, &queued);
        }
        let mut nets = queued;
        self.pattern_route(&mut nets, alphas, stt, log, trace.as_deref_mut())?;
        self.pattern_route_with_detours(&mut nets, alphas, stt, log, trace.as_deref_mut())?;
        let options = RerouteOptions::default();
        self.maze_route(&mut nets, 4, 0, &options, log, trace.as_deref_mut())?;
        self.iterative_rrr(&mut nets, iterations, &options, log, trace.as_deref_mut())?;
        // The relief's moves need new routes and guides in the global router too.
        let moved = self.relieve_incremental_overflow(iterations, log, trace.as_deref_mut())?;
        self.incremental_candidates = None;
        if let Some(t) = trace {
            t.push("VYGC|routed".into());
        }
        Ok(moved)
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum InitError {
    Design(DesignError),
    Grid(GridError),
}

/// `CUGR::init(min, max, clock_nets)`: `Design`, then `GridGraph`, then one `GRNet` per net.
///
/// `driver_terms[k]` is the first driver terminal of `facts.nets[k]` (see
/// [`grnet::GrNet::new`]). NDR costs are not modelled yet.
pub fn init(facts: &DesignFacts, driver_terms: &[String], min_routing_layer: i32, max_routing_layer: i32, selection: &design::NetSelection) -> Result<Cugr, InitError> {
    let constants = Constants { min_routing_layer: min_routing_layer - 1, ..Constants::default() };
    let design = Design::new(facts, &constants, min_routing_layer, max_routing_layer, selection).map_err(InitError::Design)?;
    let grid = GridGraph::new(&design, constants.min_routing_layer as usize).map_err(InitError::Grid)?;
    let nets = design
        .nets
        .iter()
        .map(|n| GrNet::new(n, &driver_terms[n.facts_index], &grid))
        .collect::<Result<Vec<_>, _>>()
        .map_err(InitError::Grid)?;
    Ok(Cugr { constants, design, grid, nets, cost_multiplier: 1.0, sort_slacks: None, sorts_done: 0, incremental_candidates: None, has_timing: false, pin_loads: std::collections::HashMap::new(), verbose: false, raw_slacks: None, raw_done: 0, slack_source: SlackSource::default(), held_parasitics: HeldParasitics::default(), disconnected_pins: Vec::new(), incremental_congestion_report_pending: false, full_slack_update_done: false, parasitics_dirty_nets: Vec::new(), overflow_baseline: Vec::new(), relief_kept: None })
}

#[cfg(test)]
mod tests {

    /// Upstream rule (CUGR::iterativeRRR at the pin): with verbose_, each RRR round reports
    /// GRT-0117 `Start extra iteration <i>/<congestion_iterations_>`; without it, nothing.
    #[test]
    fn extra_iteration_reports_round_and_limit_only_when_verbose() {
        let mut log: Vec<crate::log::Msg> = Vec::new();
        super::report_extra_iteration(false, 1, 5, &mut log);
        assert!(log.is_empty(), "not verbose: no line");
        super::report_extra_iteration(true, 2, 5, &mut log);
        assert_eq!(log.len(), 1);
        match &log[0] {
            crate::log::Msg::Coded { level, tool, id, text } => {
                assert!(matches!(level, crate::log::Level::Info));
                assert_eq!((*tool, *id, text.as_str()), ("GRT", 117, "Start extra iteration 2/5"));
            }
            m => panic!("expected a coded line, got {m:?}"),
        }
    }

    use super::design::{DesignFacts, TechLayerFacts};
    use super::geo::{Interval, Point};
    use super::grid_graph::GrTree;
    use super::grnet::{GrNet, GrPoint};
    use super::layers::MetalLayerFacts;
    use super::*;

    fn layer(name: &str, level: i32, horizontal: bool) -> TechLayerFacts {
        TechLayerFacts {
            name: name.into(),
            is_routing: true,
            routing_level: level,
            upper_layer: String::new(),
            metal: Some(MetalLayerFacts {
                name: name.into(),
                routing_level: level,
                horizontal,
                width: 100,
                min_width: 100,
                spacing: 100,
                resistance: 0.0,
                via_resistance: 0.0,
                tracks: (200, 100, 30),
                area: 0,
                v55_widths_and_lengths: None,
                v55_table: None,
                adjustment: 0.0,
            }),
        }
    }

    /// Gridlines 0, 1000, …, 4000, 5900: the last gcell is 1900 wide.
    // Upstream rule (CUGR `captureOverflowBaseline`, f72dc020d2 / 7f4e38c449): the baseline is
    // REPLACED by the overflow as it stands — an edge whose overflow cleared leaves it — and the
    // trace gives the count, then each edge in the baseline's order.
    #[test]
    fn capturing_the_overflow_baseline_replaces_it_with_the_current_overflow() {
        let mut c = router();
        let min = c.grid.min_routing_layer;
        let cap = c.grid.graph_edges[min][0][0].capacity;
        c.grid.graph_edges[min][0][0].demand = cap + 1.5;
        c.capture_overflow_baseline(None);
        assert_eq!(c.overflow_baseline, [((min, 0, 0), 1.5)]);
        c.grid.graph_edges[min][0][0].demand = cap;
        let cap2 = c.grid.graph_edges[min][1][0].capacity;
        c.grid.graph_edges[min][1][0].demand = cap2 + 0.5;
        let mut t = Vec::new();
        c.capture_overflow_baseline(Some(&mut t));
        assert_eq!(c.overflow_baseline, [((min, 1, 0), 0.5)]);
        assert_eq!(t, [String::from("VYGR|baseline|1"), format!("VYGR|base|{min},1,0|0.5")]);
    }

    // Upstream rule (CUGR `route(true)`, f72dc020d2): an incremental route with nothing queued
    // returns BEFORE it takes its candidates — no candidates record, none held after — and one with
    // nets takes them in the order queued (`incremental_candidates_ = net_indices`, unsorted).
    #[test]
    fn an_incremental_route_takes_its_candidates_only_when_nets_are_queued() {
        let mut c = router();
        let stt = |_: &[i32], _: &[i32], _: usize, _: f32| Vec::new();
        let mut t = Vec::new();
        c.route_incremental(Vec::new(), 1, &[], &stt, &mut Vec::<crate::log::Msg>::new(), Some(&mut t)).unwrap();
        assert!(!t.iter().any(|r| r.starts_with("VYGR|")), "{t:?}");
        assert!(c.incremental_candidates.is_none());
        let n = congested(&mut c);
        let (mut a, mut b) = (n.clone(), n);
        a.name = "a".into();
        b.name = "b".into();
        let mut out = Vec::new();
        trace::incremental_candidates(&mut out, &[a, b], &[1, 0]);
        assert_eq!(out, ["VYGR|incr|2|b;a;"], "in the order queued");
    }

    // Upstream rule (CUGR `markNetStale`, f72dc020d2): only a net CUGR holds is marked (the trace
    // names it); one it does not hold is left alone.
    #[test]
    fn only_a_held_net_is_marked_stale() {
        let mut c = router();
        let n = congested(&mut c);
        c.nets = vec![n];
        let mut t = Vec::new();
        c.mark_net_stale(None, Some(&mut t));
        assert!(t.is_empty() && !c.nets[0].stale);
        c.mark_net_stale(Some(0), Some(&mut t));
        assert!(c.nets[0].stale);
        assert_eq!(t, [format!("VYGR|stale|{}", c.nets[0].name)]);
        c.mark_net_stale(Some(7), Some(&mut t));
        assert_eq!(t.len(), 1, "an index past the held nets marks nothing");
    }

    // Upstream rule (CUGR `addedOverflow` / `findCongestedEdges`, f72dc020d2): an edge is congested
    // for the relief only by overflow ABOVE its baseline, beyond 1e-9 — an edge already over at
    // the baseline, by as much, is not; the same edge grown past it is.
    #[test]
    fn the_relief_sees_only_overflow_above_the_baseline() {
        let mut c = router();
        let n = congested(&mut c);
        c.nets = vec![n];
        c.capture_overflow_baseline(None);
        assert!(!c.overflow_baseline.is_empty());
        assert_eq!(c.find_congested_edges(&[0]).unwrap(), []);
        let e = &mut c.grid.graph_edges[2][1][1];
        e.demand += 1e-10;
        assert_eq!(c.find_congested_edges(&[0]).unwrap(), [], "within the tolerance");
        let e = &mut c.grid.graph_edges[2][1][1];
        e.demand += 0.5;
        assert_eq!(c.find_congested_edges(&[0]).unwrap(), [(2, 1, 1)]);
        assert!((c.added_overflow((2, 1, 1)) - (0.5 + 1e-10)).abs() < 1e-12);
    }

    // Upstream rule (CUGR `relieveIncrementalOverflow`, f72dc020d2): with no congested edge among
    // the candidates, or no overflow left in all, nothing moves — and the entry is traced first.
    #[test]
    fn the_relief_moves_nothing_without_added_overflow() {
        let mut c = router();
        let n = congested(&mut c);
        c.nets = vec![n];
        c.capture_overflow_baseline(None);
        c.incremental_candidates = Some(vec![0]);
        let mut t = Vec::new();
        let mut log = Vec::<crate::log::Msg>::new();
        assert_eq!(c.relieve_incremental_overflow(1, &mut log, Some(&mut t)).unwrap(), Vec::<usize>::new());
        assert_eq!(t, [format!("VYGR|relief|rerouted=1|congested=0|total={}", c.grid.total_overflow()), "VYGR|cong|".to_string()]);
        c.grid.graph_edges[2][1][1].demand += 2.0;
        let mut t = Vec::new();
        assert_eq!(c.relieve_incremental_overflow(1, &mut log, Some(&mut t)).unwrap(), Vec::<usize>::new(), "no neighbour to add");
        assert_eq!(t.len(), 3, "entry, edges, moved: {t:?}");
        assert_eq!(t[2], "VYGR|moved|");
    }

    // Upstream rule (CUGR `findNetsOnCongestedEdges`, f72dc020d2): a neighbour is a routed net that
    // is neither a candidate nor stale and whose tree USES a congested edge; one near the edges whose
    // tree does not use them is not added.
    #[test]
    fn the_relief_adds_only_fresh_non_candidate_nets_on_the_congested_edges() {
        let mut c = router();
        let mut n = congested(&mut c);
        // As `GrNet::new` builds it: the pins' gcells, here (1,1) and (3,1).
        n.bounding_box = geo::BoxT::new(1, 1, 3, 1);
        c.nets = vec![n.clone(), n.clone(), n];
        c.nets[2].stale = true;
        assert_eq!(c.find_nets_on_congested_edges(&[(2, 1, 1)], &[true, false, false]).unwrap(), [1]);
        assert_eq!(c.find_nets_on_congested_edges(&[(2, 4, 4)], &[false; 3]).unwrap(), Vec::<usize>::new());
    }

    // Upstream rule (CUGR `sumAddedOverflow`): each edge counts its overflow above the baseline,
    // never less than 0 — an edge relieved below its baseline does not offset another.
    #[test]
    fn the_relief_sums_only_positive_added_overflow() {
        let mut c = router();
        let n = congested(&mut c);
        c.nets = vec![n];
        c.capture_overflow_baseline(None);
        c.grid.graph_edges[2][1][1].demand -= 3.0;
        c.grid.graph_edges[2][2][1].demand += 0.5;
        assert!((c.sum_added_overflow(&[(2, 1, 1), (2, 2, 1)]) - 0.5).abs() < 1e-12);
    }

    // Upstream rule (`reportIncrementalCongestion`): GRT-0128 once per incremental update that
    // rerouted nets (the pending flag), and only with CUGR overflow left; the report clears the flag.
    #[test]
    fn grt_0128_reports_a_pending_incremental_route_with_overflow_once() {
        let mut c = router();
        let mut log: Vec<crate::log::Msg> = Vec::new();
        c.incremental_congestion_report_pending = true;
        assert!(!report_incremental_congestion(&mut c, &mut log), "no overflow, no warning");
        assert!(log.is_empty() && !c.incremental_congestion_report_pending, "the report clears the flag");
        let l = c.grid.min_routing_layer;
        let cap = c.grid.graph_edges[l][0][0].capacity;
        c.grid.graph_edges[l][0][0].demand = cap + 2.0;
        assert!(c.grid.total_overflow() > 0);
        assert!(!report_incremental_congestion(&mut c, &mut log), "nothing pending, no warning");
        c.incremental_congestion_report_pending = true;
        assert!(report_incremental_congestion(&mut c, &mut log));
        assert!(!report_incremental_congestion(&mut c, &mut log), "once");
        assert_eq!(log.iter().map(|m| m.line()).collect::<Vec<_>>(), vec!["[WARNING GRT-0128] Incremental global routing finished with congestion. Check the congestion regions in the DRC Viewer.".to_string()]);
    }

    // Upstream rule (`CUGR::reportCongestion`): GRT-0130, a header, a rule, one row per layer
    // (layers below the min routing layer all zero), a rule and the total; the three overflow
    // columns only when some edge overflows, the excess of an edge with no via demand all wire.
    #[test]
    fn grt_0130_reports_every_layer_and_overflow_columns_only_with_overflow() {
        let mut c = router();
        let text = |c: &Cugr| {
            let mut log: Vec<crate::log::Msg> = Vec::new();
            c.report_congestion(&mut log);
            log.iter().map(|m| m.line()).collect::<Vec<_>>()
        };
        let calm = text(&c);
        assert_eq!(calm[0], "[INFO GRT-0130] CUGR congestion report:");
        assert_eq!(calm.len(), 3 + c.grid.num_layers + 2);
        assert!(calm[1].starts_with("Layer   Dir     Resource") && !calm[1].contains("Wire Ovf"), "{}", calm[1]);
        assert_eq!(calm[2], "-".repeat(calm[1].len()));
        assert!(calm[3].contains(" 0.00 ") && calm[3].trim_end().ends_with("0.00"), "the layer below the min routing layer is all zeros: {}", calm[3]);
        let l = c.grid.min_routing_layer;
        let cap = c.grid.graph_edges[l][0][0].capacity.max(0.0);
        c.grid.graph_edges[l][0][0].demand = cap + 2.0;
        let hot = text(&c);
        assert!(hot[1].ends_with("   Wire Ovf    Via Ovf  Max Edge Ovf"), "{}", hot[1]);
        let total = hot.last().unwrap();
        assert!(total.starts_with("Total") && total.ends_with("       2.00       0.00          2.00"), "{total}");
    }

    fn router() -> Cugr {
        let f = DesignFacts {
            dbu_per_micron: 1000,
            die: (0, 0, 5900, 5900),
            gcell_tile_size: 1000,
            layers: vec![layer("m1", 1, true), layer("m2", 2, false), layer("m3", 3, true)],
            vias: Vec::new(),
            nets: Vec::new(),
            instance_shapes: Vec::new(),
            design_obstructions: Vec::new(),
            min_layer_for_clock: 0,
            max_layer_for_clock: 0,
        };
        init(&f, &[], 2, 3, &Default::default()).unwrap()
    }

    fn net_with(tree: GrTree, aps: &[(usize, Point)]) -> GrNet {
        GrNet {
            index: 0,
            name: "n".into(),
            pin_access_points: vec![vec![GrPoint { layer: 0, p: Point::new(0, 0) }]; 2],
            bounding_box: Default::default(),
            driver_pin_index: -1,
            layer_range: design::LayerRange { min_layer: 1, max_layer: 2 },
            slack: 0.0,
            preferred_aps: aps.iter().map(|&(pin, p)| (pin, (p, Interval::point(0)))).collect(),
            ndr_costs: vec![1.0; 3],
            routing_tree: Some(tree),
            shape_ap_choices: Vec::new(),
            soft_ndr: false,
            adopted: false,
            ndr_widths: Vec::new(),
            criticality: 0.0,
            pin_caps: Vec::new(),
            driver_resistance: 0.0,
            pin_terms: Vec::new(),
            is_clock_sig: false,
            odb_aps: Vec::new(),
            odb_ap_choices: Vec::new(),
            pin_edges: Vec::new(),
            covering_pins: Default::default(),
            stale: false,
        }
    }

    // Upstream rule (CUGR `buildNetRoute` / `gridlineCenter`): a cell's DBU point is its LOW
    // gridline plus HALF THE NOMINAL gcell — in the 1900-wide last gcell (4000..5900) that is 4500,
    // not its own centre 4950. A same-layer child at the SAME cell is skipped; a layer change is one
    // via segment per layer crossed, at the parent's cell, bottom up; layers are 1-based.
    #[test]
    fn net_route_segments() {
        let c = router();
        let mut t = GrTree::default();
        let root = t.add(0, Point::new(1, 4));
        let up = t.add(2, Point::new(1, 4));
        let same = t.add(2, Point::new(1, 4));
        let far = t.add(2, Point::new(4, 4));
        t.nodes[root].children.push(up);
        t.nodes[up].children.push(same);
        t.nodes[up].children.push(far);
        let n = net_with(t, &[(0, Point::new(1, 4)), (1, Point::new(4, 4))]);
        let r = c.net_route(&n);
        let seg = |s: &crate::GSegment| (s.init_x, s.init_y, s.init_layer, s.final_x, s.final_y, s.final_layer);
        let got: Vec<_> = r.iter().map(seg).collect();
        assert_eq!(got, vec![(1500, 4500, 1, 1500, 4500, 2), (1500, 4500, 2, 1500, 4500, 3), (1500, 4500, 3, 4500, 4500, 3)]);
    }

    // Upstream rule (CUGR `computeNdrCosts`): (W + 2S + D) / 2P from an integer numerator, floored
    // at 1; a non-routing layer, one out of range, or a zero pitch is skipped. A 1w/3s rule on a
    // 140-wide, 380-pitch layer: (140 + 840 + 140) / 760.
    #[test]
    fn ndr_cost_factors() {
        let r = |is_routing, routing_level, width, spacing, default_pitch| NdrRuleFacts { is_routing, routing_level, width, spacing, default_width: 140, default_pitch };
        let f = ndr_costs(3, &[r(true, 2, 140, 420, 380), r(true, 3, 0, 0, 380), r(false, 1, 999, 999, 380), r(true, 4, 999, 999, 380), r(true, 1, 999, 0, 0)]);
        assert_eq!(f, vec![1.0, 1120.0 / 760.0, 1.0]);
    }

    // Upstream rule (CUGR `getNetRoute`, `GRNet::isLocal`): a net whose pins all chose ONE cell
    // exports nothing — `addRemainingGuides` covers it.
    #[test]
    fn a_local_net_exports_nothing() {
        let c = router();
        let mut t = GrTree::default();
        let a = t.add(1, Point::new(2, 2));
        let b = t.add(2, Point::new(2, 2));
        t.nodes[a].children.push(b);
        assert!(c.net_route(&net_with(t.clone(), &[(0, Point::new(2, 2)), (1, Point::new(2, 2))])).is_empty());
        assert_eq!(c.net_route(&net_with(t, &[(0, Point::new(2, 2)), (1, Point::new(2, 3))])).len(), 1);
    }

    /// A net on m3 (horizontal) from cell (1,1) to (3,1), every edge on its way overfull.
    #[allow(clippy::needless_range_loop)] // index loops walk the grids by the coordinates the traces report
    fn congested(c: &mut Cugr) -> GrNet {
        let mut t = GrTree::default();
        let a = t.add(2, Point::new(1, 1));
        let b = t.add(2, Point::new(3, 1));
        t.nodes[a].children.push(b);
        for x in 1..3 {
            let e = &mut c.grid.graph_edges[2][x][1];
            e.demand = e.capacity + 5.0;
        }
        net_with(t, &[(0, Point::new(1, 1)), (1, Point::new(3, 1))])
    }

    // Upstream rule (CUGR `route(true)` → `getCongestedNets`): an incremental route looks for
    // congestion ONLY among its candidates (`incremental_candidates_`), never over every net. In
    // the corpus the diode reroute has no congested net outside its candidates.
    #[test]
    fn incremental_congestion_is_scoped_to_the_candidates() {
        let mut c = router();
        let n = congested(&mut c);
        c.nets = vec![n.clone(), n];
        assert_eq!(c.congested_nets(0, None), vec![0, 1]);
        c.incremental_candidates = Some(vec![1]);
        assert_eq!(c.congested_nets(0, None), vec![1]);
    }

    /// The congested-net tree: m1 (1,1) up to m3, then m3 to (3,1). Via lengths 100 on each side.
    fn stacked(c: &mut Cugr, ap: Point) -> GrNet {
        c.design.via_demand_length_lower = vec![100.0, 100.0, 0.0];
        c.design.via_demand_length_upper = vec![100.0, 100.0, 0.0];
        let mut t = GrTree::default();
        let a = t.add(0, Point::new(1, 1));
        let b = t.add(2, Point::new(1, 1));
        let e = t.add(2, Point::new(3, 1));
        t.nodes[a].children.push(b);
        t.nodes[b].children.push(e);
        net_with(t, &[(0, ap), (1, Point::new(3, 1))])
    }

    // Upstream rule (CUGR `updateCongestedNets` → `GridGraph::reliefScore`, pre-pin 6a9bb0572d): a
    // net is congested when its removal would relieve overflow ANYWHERE it puts demand — its via
    // pads too, not only its wire edges — each charge capped at the edge's overflow. m3 (0,1) is a
    // flank edge of the stack's top pad that no wire of the net crosses.
    #[test]
    fn a_net_is_congested_by_the_overflow_its_via_pads_relieve() {
        let mut c = router();
        let n = stacked(&mut c, Point::new(1, 1));
        c.nets = vec![n];
        assert!(c.congested_nets(0, None).is_empty(), "nothing overflows");
        let cap = c.grid.graph_edges[2][0][1].capacity;
        c.grid.graph_edges[2][0][1].demand = cap + 5.0;
        let pad = c.grid.pad_flank_edges(&c.design, 2, 0, 2, Point::new(1, 1), &[1.0; 3])[0].1;
        assert!(pad > 0.0);
        assert_eq!(c.congested_nets(0, None), vec![0], "the top pad loads an overfull edge");
        assert!((c.grid.relief_score(&c.design, &c.nets[0], 1.0) - pad).abs() < 1e-12, "capped at the charge");
        c.grid.graph_edges[2][0][1].demand = cap + pad / 4.0;
        assert!((c.grid.relief_score(&c.design, &c.nets[0], 1.0) - pad / 4.0).abs() < 1e-12, "capped at the overflow");
    }

    // Upstream rule (`reliefScore`, `pinAccessTops`): a via pad at a pin's gcell at or below that
    // pin's access top (at least the net's min layer, here m2) relieves nothing — no reroute moves
    // it. The same pad away from every pin gcell counts; layers below the min routing layer never.
    #[test]
    fn pin_access_pads_and_layers_below_min_relieve_nothing() {
        let mut c = router();
        let n = stacked(&mut c, Point::new(1, 1));
        c.nets = vec![n];
        let cap = c.grid.graph_edges[1][1][0].capacity;
        c.grid.graph_edges[1][1][0].demand = cap + 5.0;
        assert!(c.congested_nets(0, None).is_empty(), "the m2 pad sits at the pin's top");
        c.nets[0].preferred_aps.insert(0, (Point::new(5, 5), Interval::point(0)));
        assert_eq!(c.congested_nets(0, None), vec![0], "off the pin gcells the m2 pad counts");
        c.grid.graph_edges[1][1][0].demand = 0.0;
        let cap0 = c.grid.graph_edges[0][0][1].capacity;
        c.grid.graph_edges[0][0][1].demand = cap0 + 5.0;
        assert!(c.congested_nets(0, None).is_empty(), "m1 is below the min routing layer");
    }

    // Upstream rule (CUGR `updateNet`): the net is rebuilt from its new pins with its rule's
    // factors, but a net marked soft-NDR STAYS soft (its factors back to 1), and it is queued.
    // No corpus net is soft-NDR when diodes land.
    // Upstream rules (CUGR::updateNet, OpenROAD #12450): a rebuilt net keeps its peak criticality
    // and reads its pin caps again; a new net starts at the criticality it is given
    // (upstreamCriticality).
    #[test]
    fn a_rebuilt_net_keeps_its_criticality_and_a_new_one_takes_the_upstream() {
        let mut c = router();
        let range = design::LayerRange { min_layer: 1, max_layer: 2 };
        c.design.nets.push(design::CugrNet { index: 0, name: "n".into(), pins: Vec::new(), layer_range: range, facts_index: 0 });
        let mut n = net_with(GrTree::default(), &[]);
        n.routing_tree = None;
        n.criticality = 0.75;
        n.pin_caps = vec![1.0, 2.0];
        n.driver_resistance = 5.0;
        c.nets = vec![n];
        let mut queue = Vec::new();
        c.update_net(0, Vec::new(), range, "", vec![1.0; 3], Vec::new(), &mut queue).unwrap();
        assert_eq!(c.nets[0].criticality, 0.75);
        assert!(c.nets[0].pin_caps.is_empty() && c.nets[0].driver_resistance == 0.0, "caps follow the new pins");
        c.design.nets.push(design::CugrNet { index: 1, name: "m".into(), pins: Vec::new(), layer_range: range, facts_index: 1 });
        c.add_net(1, "", vec![1.0; 3], Vec::new(), 0.5, false, &mut queue).unwrap();
        assert_eq!(c.nets[1].criticality, 0.5);
    }

    // Upstream rules (CUGR::refreshNetSlacks / updateCriticality in an incremental route, OpenROAD
    // #12450): only the rerouted nets read the timer; the worst slack is the timer's own (here
    // -4, an endpoint below every net's), not the least net slack; nothing is demoted.
    #[test]
    fn an_incremental_read_refreshes_only_the_rerouted_nets() {
        let mut c = router();
        c.nets = vec![critical_candidate(-1.0), critical_candidate(-2.0), critical_candidate(3.0)];
        for (k, n) in c.nets.iter_mut().enumerate() {
            n.index = k;
            n.name = format!("n{k}");
            n.pin_access_points = vec![Vec::new(); 2];
        }
        c.incremental_candidates = Some(vec![2]);
        let read = |cu: &Cugr, _: &SlackRefresh| -> Result<TimerRead, String> {
            Ok((cu.nets.iter().zip([-1.0f32, -2.0, -1.0]).map(|(n, s)| (n.name.clone(), s)).collect(), Some(-4.0)))
        };
        c.slack_source = SlackSource(Some(std::rc::Rc::new(std::cell::RefCell::new(read))));
        c.update_critical_nets(3, None).unwrap();
        let got: Vec<(f32, f32)> = c.nets.iter().map(|n| (n.slack, n.criticality)).collect();
        assert_eq!(got, vec![(-1.0, 0.25), (-2.0, 0.5), (-1.0, 0.25)]);
    }

    #[test]
    fn update_net_keeps_soft_ndr() {
        let mut c = router();
        let range = design::LayerRange { min_layer: 1, max_layer: 2 };
        c.design.nets.push(design::CugrNet { index: 0, name: "n".into(), pins: Vec::new(), layer_range: range, facts_index: 0 });
        let mut n = net_with(GrTree::default(), &[]);
        n.routing_tree = None;
        n.set_soft_ndr();
        c.nets = vec![n];
        let mut queue = Vec::new();
        c.update_net(0, Vec::new(), range, "", vec![2.0; 3], Vec::new(), &mut queue).unwrap();
        assert!(c.nets[0].soft_ndr);
        assert_eq!(c.nets[0].ndr_costs, vec![1.0; 3]);
        assert_eq!(queue, vec![0]);
        c.nets[0].soft_ndr = false;
        c.update_net(0, Vec::new(), range, "", vec![2.0; 3], Vec::new(), &mut queue).unwrap();
        assert_eq!(c.nets[0].ndr_costs, vec![2.0; 3], "a hard-NDR net keeps its factors");
    }

    // Upstream rule (`GRNet::setSoftNdr`): a soft-demoted net loses its NDR wire widths with its
    // demand factors, so a res-aware cost reads the layer's width again. No soft-NDR net is
    // resistance-aware in the corpus.
    #[test]
    fn soft_ndr_clears_the_wire_widths() {
        let mut n = net_with(GrTree::default(), &[]);
        n.ndr_costs = vec![1.0, 2.0, 1.0];
        n.ndr_widths = vec![0, 300, 0];
        n.set_soft_ndr();
        assert_eq!(n.ndr_widths, vec![0, 0, 0]);
        assert_eq!(n.ndr_width(1), 0);
        assert_eq!(n.ndr_width(9), 0, "off the end");
    }

    /// Two-pin nets on m3 from (0,0) to (4,0): long enough (4 > 3 gcells) to be eligible.
    fn critical_candidate(slack: f32) -> GrNet {
        let mut t = GrTree::default();
        let a = t.add(2, Point::new(0, 0));
        let b = t.add(2, Point::new(4, 0));
        t.nodes[a].children.push(b);
        let mut n = net_with(t, &[]);
        n.slack = slack;
        n
    }


    // Upstream rules (CUGR `updateNetSlacks`, `collectReroutedNets`, `refreshDirtyParasitics`): a
    // route's FIRST refresh is the full estimate and empties the dirty list; every later one
    // estimates only the nets the stages collected since, sorted and unique, and empties it; an
    // incremental route collects nothing and estimates nothing. In resistance_aware_cugr the
    // stage-3 refresh estimates only the stage-2 res-aware nets, and its slacks are the
    // incremental timer's on them (a full re-time of the reference gives ours to the bit).
    #[test]
    fn a_refresh_estimates_only_the_nets_rerouted_since_the_last() {
        let mut c = router();
        c.collect_rerouted_nets(&[4], 1, None);
        assert_eq!(c.take_slack_refresh(), SlackRefresh::Full);
        assert_eq!(c.take_slack_refresh(), SlackRefresh::Rerouted(vec![]), "the full estimate dropped what came before it");
        c.collect_rerouted_nets(&[3, 1], 2, None);
        c.collect_rerouted_nets(&[3, 0], 3, None);
        assert_eq!(c.take_slack_refresh(), SlackRefresh::Rerouted(vec![0, 1, 3]));
        assert_eq!(c.take_slack_refresh(), SlackRefresh::Rerouted(vec![]), "the list was emptied");
        c.incremental_candidates = Some(vec![1]);
        c.collect_rerouted_nets(&[2], 3, None);
        assert_eq!(c.take_slack_refresh(), SlackRefresh::Incremental);
        c.incremental_candidates = None;
        assert_eq!(c.take_slack_refresh(), SlackRefresh::Rerouted(vec![]), "nothing was collected while incremental");
    }

    // Upstream call sequence (stages 2 to 4: `updateCriticalNets` first, `collectReroutedNets`
    // last): the timer is asked for the full estimate, then for what the stage before rerouted.
    #[test]
    fn the_timer_is_asked_full_then_for_the_rerouted_nets() {
        let mut c = router();
        c.nets = vec![critical_candidate(-1.0), critical_candidate(-2.0)];
        for (k, n) in c.nets.iter_mut().enumerate() {
            n.name = format!("n{k}");
        }
        let asked: std::rc::Rc<std::cell::RefCell<Vec<SlackRefresh>>> = std::rc::Rc::default();
        let seen = asked.clone();
        let read = move |cu: &Cugr, r: &SlackRefresh| -> Result<TimerRead, String> {
            seen.borrow_mut().push(r.clone());
            Ok((cu.nets.iter().map(|n| (n.name.clone(), -1.0)).collect(), None))
        };
        c.slack_source = SlackSource(Some(std::rc::Rc::new(std::cell::RefCell::new(read))));
        c.update_critical_nets(2, None).unwrap();
        c.collect_rerouted_nets(&[1], 2, None);
        c.update_critical_nets(3, None).unwrap();
        assert_eq!(*asked.borrow(), vec![SlackRefresh::Full, SlackRefresh::Rerouted(vec![1])]);
    }

    // Upstream rules (CUGR::updateCriticality and demoteNonCriticalNets, OpenROAD #12450): the worst
    // slack is the minimum over every net's and 0; a negative slack sets min(1, slack / worst),
    // a CLOCK-typed net is 1 whatever its slack, a net never loses its peak; a critical net reads
    // its pin caps once (the driver's drive resistance, the sinks' capacitances; a terminal with
    // no liberty port keeps 0); then every net of criticality 0 is demoted.
    #[test]
    fn criticality_is_the_slack_over_the_worst_and_keeps_its_peak() {
        let mut c = router();
        c.nets = vec![critical_candidate(-1.0), critical_candidate(-4.0), critical_candidate(2.0), critical_candidate(3.0)];
        for (k, n) in c.nets.iter_mut().enumerate() {
            n.index = k;
            n.name = format!("n{k}");
            n.pin_terms = vec![format!("I:u{k}/Z"), format!("I:v{k}/A")];
            n.pin_access_points = vec![Vec::new(); 2];
            n.driver_pin_index = 0;
        }
        c.nets[3].is_clock_sig = true;
        c.pin_loads.insert("I:u0/Z".into(), (9e-15, 120.0));
        c.pin_loads.insert("I:v0/A".into(), (2e-15, 80.0));
        let reads = std::rc::Rc::new(std::cell::RefCell::new(vec![[-1.0f32, -4.0, 2.0, 3.0], [1.0, -2.0, 2.0, 3.0]]));
        let r = reads.clone();
        let read = move |cu: &Cugr, _: &SlackRefresh| -> Result<TimerRead, String> {
            let v = r.borrow_mut().remove(0);
            Ok((cu.nets.iter().zip(v).map(|(n, s)| (n.name.clone(), s)).collect(), None))
        };
        c.slack_source = SlackSource(Some(std::rc::Rc::new(std::cell::RefCell::new(read))));
        c.update_critical_nets(2, None).unwrap();
        let crit: Vec<f32> = c.nets.iter().map(|n| n.criticality).collect();
        assert_eq!(crit, vec![0.25, 1.0, 0.0, 1.0]);
        assert_eq!((c.nets[0].driver_resistance, c.nets[0].pin_caps.clone()), (120.0, vec![0.0, 2e-15]), "the driver gives R, the sink its cap");
        assert_eq!(c.nets[1].pin_caps, vec![0.0, 0.0], "no liberty port: 0, but read");
        assert!(c.nets[2].pin_caps.is_empty(), "a net never critical reads none");
        assert_eq!(c.nets[2].slack, DEMOTED_SLACK, "criticality 0 is demoted");
        assert_eq!(c.nets[0].slack, -1.0);
        // The second read: net 0's slack turned positive and net 1 is now the worst at -2.
        c.update_critical_nets(3, None).unwrap();
        let crit: Vec<f32> = c.nets.iter().map(|n| n.criticality).collect();
        assert_eq!(crit, vec![0.25, 1.0, 0.0, 1.0], "each keeps its peak");
    }

    // Upstream rule (`mazeRoute`, #11829): the accept test is `delta <= kAcceptTolerance` (1e-9)
    // for a net that is not a relief neighbour — no change and float noise are kept, anything
    // above is rolled back.
    #[test]
    fn the_maze_keeps_a_reroute_unless_it_adds_overflow_beyond_noise() {
        assert!(maze_keeps(0.0));
        assert!(maze_keeps(-1.0));
        assert!(maze_keeps(MAZE_ACCEPT_TOLERANCE));
        assert!(!maze_keeps(2e-9));
        assert!(!maze_keeps(0.5));
    }

    // Upstream rule (CUGR `mazeRoute` accept, 7c9cf5f4c37 / e31aba71d7e): a relief neighbour is a net
    // with a FINITE length limit; it keeps a reroute only on a strict overflow drop beyond 1e-9 and
    // a new planar length within the limit. Any other net keeps a sideways move (no change).
    #[test]
    fn a_relief_neighbour_moves_only_to_lower_overflow_within_its_length_limit() {
        let inf = f64::INFINITY;
        assert!(maze_accepts(0.0, inf, 1000), "not a neighbour: sideways is kept");
        assert!(!maze_accepts(0.0, 10.0, 5), "a neighbour must lower overflow");
        assert!(!maze_accepts(-MAZE_ACCEPT_TOLERANCE, 10.0, 5), "by more than the tolerance");
        assert!(maze_accepts(-1.0, 10.0, 10), "at the limit");
        assert!(!maze_accepts(-1.0, 10.0, 11), "past the limit");
        assert!(maze_accepts(-1.0, 12.5, 12));
        let o = RerouteOptions { relief_max_length: vec![inf, 7.5], refresh_critical: false };
        assert_eq!((o.max_length(0), o.max_length(1), o.max_length(2)), (inf, 7.5, inf));
        assert_eq!(RerouteOptions::default().max_length(0), inf);
        assert!(RerouteOptions::default().refresh_critical);
    }

    // Upstream rule (`GRNet::saveRoute` / `restoreRoute`): a rollback restores the tree, its
    // adopted flag and the access points the maze re-selected.
    #[test]
    fn a_rollback_restores_the_tree_the_flag_and_the_access_points() {
        let mut n = critical_candidate(0.0);
        n.adopted = true;
        n.preferred_aps.insert(0, (Point::new(1, 1), Interval::point(0)));
        let before = (n.routing_tree.clone(), n.preferred_aps.clone());
        let saved = n.save_route();
        n.routing_tree = None;
        n.adopted = false;
        n.preferred_aps.insert(0, (Point::new(3, 3), Interval::point(1)));
        n.restore_route(saved);
        assert!(n.adopted);
        assert_eq!((n.routing_tree.clone(), n.preferred_aps.clone()), before);
    }

    // Upstream rules (`collectTreeEdges`, `edgeOverflow`, `sumOverflow`): the edges a tree
    // charges on routable layers, sorted and unique; an edge's overflow is `max(0, demand -
    // capacity)`, so an edge with room adds nothing.
    #[test]
    fn the_touched_edges_are_unique_and_only_overfull_ones_count() {
        let mut c = router();
        let n = critical_candidate(0.0);
        let edges = c.grid.collect_tree_edges(&c.design, n.routing_tree.as_ref(), false, &n.ndr_costs).unwrap();
        assert_eq!(edges, vec![(2, 0, 0), (2, 1, 0), (2, 2, 0), (2, 3, 0)]);
        assert!(edges.windows(2).all(|w| w[0] < w[1]));
        for &(l, x, y) in &edges {
            let e = &mut c.grid.graph_edges[l][x as usize][y as usize];
            e.demand = e.capacity - 0.5;
        }
        assert_eq!(c.grid.sum_overflow(&edges), 0.0);
        let e = &mut c.grid.graph_edges[2][1][0];
        e.demand = e.capacity + 1.25;
        assert_eq!(c.grid.sum_overflow(&edges), 1.25);
    }




    // Upstream rule (`updateWireCostView`, checked by its `verify_view` debug mode): the view is
    // re-priced on every edge the tree CHARGES — wires, wrong-way flanks and via-stack pads — so
    // after a commit the updated view equals a full extraction, including at the via's pad edges.
    #[test]
    fn the_updated_view_equals_a_full_extraction_after_a_commit() {
        let mut c = router();
        for l in 0..c.grid.num_layers {
            for col in c.grid.graph_edges[l].iter_mut() {
                for e in col.iter_mut() {
                    e.capacity = 2.0;
                }
            }
        }
        let mut t = GrTree::default();
        let a = t.add(2, Point::new(0, 1));
        let b = t.add(2, Point::new(3, 1));
        let v = t.add(1, Point::new(3, 1));
        let d = t.add(1, Point::new(3, 4));
        t.nodes[a].children.push(b);
        t.nodes[b].children.push(v);
        t.nodes[v].children.push(d);
        let n = net_with(t, &[]);
        // A via with pad demand on both of its layers.
        let layers = c.design.via_demand_length_upper.len();
        c.design.via_demand_length_upper = vec![0.5; layers];
        c.design.via_demand_length_lower = vec![0.5; layers];
        let mut view: grid_graph::View<f64> = Vec::new();
        c.grid.extract_wire_cost_view(&mut view, &[], &c.constants, 1.0);
        let before = view.clone();
        let tree = n.routing_tree.clone().unwrap();
        c.grid.commit_tree(&c.design, &tree, false, &n.ndr_costs, false, &mut Vec::new()).unwrap();
        c.grid.update_wire_cost_view(&mut view, &c.design, &n, &c.constants, 1.0).unwrap();
        let mut full: grid_graph::View<f64> = Vec::new();
        c.grid.extract_wire_cost_view(&mut full, &[], &c.constants, 1.0);
        assert_eq!(view, full);
        let pads: Vec<_> = c.grid.tree_demands(&c.design, &tree, false, &n.ndr_costs).unwrap().into_iter().filter(|d| d.kind == grid_graph::DemandKind::ViaPad && d.layer >= 1 && d.demand > 0.0).collect();
        assert!(!pads.is_empty(), "the via charges pad edges");
        let p = &pads[0];
        let dir = c.grid.layer_directions[p.layer];
        assert_ne!(view[dir][p.edge.x as usize][p.edge.y as usize], before[dir][p.edge.x as usize][p.edge.y as usize], "a pad edge is re-priced");
    }


    // Upstream rule (`updateWireCostView` walks `forEachTreeDemandImpl`, which for an ADOPTED
    // tree spreads a wrong-way span over its cells' flank edges): those flank edges are re-priced
    // too, so the updated view still equals a full extraction.
    #[test]
    fn the_updated_view_reprices_an_adopted_trees_wrong_way_flanks() {
        let mut c = router();
        for l in 0..c.grid.num_layers {
            for col in c.grid.graph_edges[l].iter_mut() {
                for e in col.iter_mut() {
                    e.capacity = 2.0;
                }
            }
        }
        let layers = c.design.wrong_way_demand_length.len();
        c.design.wrong_way_demand_length = vec![0.75; layers];
        // Layer 2 runs horizontally: a vertical span on it is wrong-way, legal only when adopted.
        let mut t = GrTree::default();
        let a = t.add(2, Point::new(3, 1));
        let b = t.add(2, Point::new(3, 4));
        t.nodes[a].children.push(b);
        let mut n = net_with(t, &[]);
        n.adopted = true;
        let tree = n.routing_tree.clone().unwrap();
        let flanks: Vec<_> = c.grid.tree_demands(&c.design, &tree, true, &n.ndr_costs).unwrap().into_iter().filter(|d| d.kind == grid_graph::DemandKind::WrongWay && d.demand > 0.0).collect();
        assert!(!flanks.is_empty(), "the adopted span charges wrong-way flank edges");
        let mut view: grid_graph::View<f64> = Vec::new();
        c.grid.extract_wire_cost_view(&mut view, &[], &c.constants, 1.0);
        c.grid.commit_tree(&c.design, &tree, false, &n.ndr_costs, true, &mut Vec::new()).unwrap();
        c.grid.update_wire_cost_view(&mut view, &c.design, &n, &c.constants, 1.0).unwrap();
        let mut full: grid_graph::View<f64> = Vec::new();
        c.grid.extract_wire_cost_view(&mut full, &[], &c.constants, 1.0);
        assert_eq!(view, full);
    }


    // Upstream rule (`iterativeRRR`, GRT-0124): a round that removes less than one track of
    // overflow is stagnant, one that removes a track or more resets the count; two stagnant
    // rounds in a row stop the loop unless a congested NDR net is still waiting to be demoted.
    #[test]
    fn rrr_stops_after_two_rounds_that_each_remove_under_a_track() {
        assert_eq!(rrr_stagnant_passes(0, -0.5), 1);
        assert_eq!(rrr_stagnant_passes(1, 0.0), 2);
        assert_eq!(rrr_stagnant_passes(1, -1.0), 0);
        assert_eq!(rrr_stagnant_passes(1, 3.0), 2);
        assert!(!rrr_stops(1, false));
        assert!(rrr_stops(2, false));
        assert!(!rrr_stops(2, true));
        assert!(rrr_reports_stop(true, false, 3, 5, 2));
        assert!(!rrr_reports_stop(true, false, 5, 5, 2), "a stop at the last round is not reported");
        assert!(!rrr_reports_stop(true, false, 3, 5, 0), "nor one with no overflow left");
        assert!(!rrr_reports_stop(true, true, 3, 5, 2), "nor an incremental route's");
        assert!(!rrr_reports_stop(false, false, 3, 5, 2));
        let mut log: Vec<crate::log::Msg> = Vec::new();
        report_rrr_stopped(3, &mut log);
        assert_eq!(crate::log::lines(&log), vec!["[INFO GRT-0124] Iterative RRR stopped after iteration 3: the last 2 iterations each removed less than 1 track of overflow.".to_string()]);
    }

}
