// SPDX-License-Identifier: Apache-2.0
//! One net as the router holds it (`GRNet`): the gcells each pin's shapes touch, the net's
//! bounding box over them, and which pin drives it.

use std::collections::{BTreeMap, HashSet};

use super::design::{CugrNet, LayerRange};
use super::geo::{BoxT, Interval, Point};
use super::grid_graph::{GrTree, GridError, GridGraph};

/// A gcell on a layer (`GRPoint`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GrPoint {
    pub layer: i32,
    pub p: Point,
}

#[derive(Debug, Clone, PartialEq)]
pub struct GrNet {
    pub index: usize,
    pub name: String,
    /// Per pin, the gcells its shapes overlap, in first-seen order.
    pub pin_access_points: Vec<Vec<GrPoint>>,
    pub bounding_box: BoxT,
    /// The pin that is the net's first driver terminal, -1 when none is.
    pub driver_pin_index: i32,
    pub layer_range: LayerRange,
    pub slack: f32,
    /// `preferred_aps_`: per pin, the chosen cell and the pin's own layers (a `std::map`: pin order).
    pub preferred_aps: BTreeMap<usize, (Point, Interval)>,
    /// Per-layer NDR demand factor (`computeNdrCosts`); all 1 for a net without a rule.
    pub ndr_costs: Vec<f64>,
    pub routing_tree: Option<GrTree>,
    /// The last `selectShapeAccessPoint` choices, for the trace: `(pin, index, accessibility,
    /// distance, bbox centre)`.
    pub shape_ap_choices: Vec<(usize, i32, i32, i32, Point)>,
    /// Demoted to the default rule by RRR (`setSoftNdr`).
    pub soft_ndr: bool,
    /// The tree was adopted from a route (`restoreNetRoute`), not routed: its commits skip spans
    /// below the min layer and spread wrong-way spans. Cleared by any new tree.
    pub adopted: bool,
    /// `ndr_widths_`: the NDR rule's wire width per layer (0: the layer's), empty without a rule.
    pub ndr_widths: Vec<i32>,
    /// `criticality_` (OpenROAD #12450): in [0, 1], the weight of the delay term of the routing
    /// cost; 0 routes for length alone. A net keeps its peak.
    pub criticality: f32,
    /// `pin_caps_`: per pin the sink's input capacitance (F), 0 for the driver; empty until the
    /// net first turns critical.
    pub pin_caps: Vec<f32>,
    /// `driver_res_`: the driver pin's drive resistance (ohm); 0 for an unknown cell.
    pub driver_resistance: f32,
    /// Per pin, its terminal as the driver terminal is named (`I:inst/term`, `B:port`): the key
    /// the pin caps are read by.
    pub pin_terms: Vec<String>,
    /// The database net's signal type is CLOCK (`updateCriticality` asks it, leaf clocks included).
    pub is_clock_sig: bool,
    /// Per pin, the detailed router's access points (`x, y, routing level`, absolute DBU).
    pub odb_aps: Vec<Vec<(i32, i32, i32)>>,
    /// Per pin, the cells they mapped to as `findODBAccessPoints` saw them (for the trace).
    pub odb_ap_choices: Vec<Vec<(Point, Interval)>>,
    /// `stale_` (`markNetStale`): the net's pins here are out of date, so the incremental relief
    /// never moves it. Only a rebuild (`updateNet`, a new GRNet) clears it.
    pub stale: bool,
    /// Per pin: an instance terminal of a pad or block master, the edge it faces; its access
    /// points keep only those nearest that edge (`keepAccessPointsClosestToEdge`, #12254).
    pub pin_edges: Vec<Option<crate::pins::PinEdge>>,
    /// `covering_pins_`: each port on a same-net instance terminal's metal, to that terminal's
    /// pin index (OpenROAD #12254, in the b6cfa691 pin). A `std::map`: port order.
    pub covering_pins: BTreeMap<usize, usize>,
}

/// `GRNet::SavedRoute`: what a maze rollback restores — the tree, its adopted flag and the
/// access points the maze re-selects.
#[derive(Debug, Clone)]
pub struct SavedRoute {
    tree: Option<GrTree>,
    adopted: bool,
    access_points: BTreeMap<usize, (Point, Interval)>,
}

impl GrNet {
    /// `saveRoute()`.
    pub fn save_route(&self) -> SavedRoute {
        SavedRoute { tree: self.routing_tree.clone(), adopted: self.adopted, access_points: self.preferred_aps.clone() }
    }

    /// `restoreRoute(route)`.
    pub fn restore_route(&mut self, saved: SavedRoute) {
        self.routing_tree = saved.tree;
        self.adopted = saved.adopted;
        self.preferred_aps = saved.access_points;
    }

    /// The `GRNet` constructor.
    ///
    /// Upstream rule: each pin's shapes are mapped to the gcells they overlap (`rangeSearchCells`)
    /// on the shape's own layer, x outer and y inner, each (layer, x, y) kept once per pin; a shape
    /// mapping to no cell is skipped. The bounding box runs over every pin's cells. The driver is
    /// the pin whose terminal is the net's first driver terminal.
    pub fn new(net: &CugrNet, driver_term: &str, grid: &GridGraph) -> Result<GrNet, GridError> {
        let mut pin_access_points = vec![Vec::new(); net.pins.len()];
        let mut driver_pin_index = -1;
        let mut pin_terms = vec![String::new(); net.pins.len()];
        for pin in &net.pins {
            let mut included = HashSet::new();
            for shape in &pin.shapes {
                let cells = grid.range_search_cells(&shape.b)?;
                if !cells.is_valid() {
                    continue;
                }
                for x in cells.lx()..=cells.hx() {
                    for y in cells.ly()..=cells.hy() {
                        if included.insert((shape.layer, x, y)) {
                            pin_access_points[pin.index].push(GrPoint { layer: shape.layer, p: Point::new(x, y) });
                        }
                    }
                }
            }
            let term = if pin.is_port { format!("B:{}", pin.name) } else { format!("I:{}", pin.name) };
            if term == driver_term {
                driver_pin_index = pin.index as i32;
            }
            pin_terms[pin.index] = term;
        }
        // Upstream rule (GRNet ctor, #12254): each port (in index order) covered by an instance
        // terminal's metal maps to the FIRST pin (index order) that is that terminal.
        let mut covering_pins = BTreeMap::new();
        for port in net.pins.iter().filter(|p| p.is_port) {
            let Some(covering) = &port.covering_iterm else { continue };
            if let Some(pin) = net.pins.iter().find(|p| !p.is_port && &p.name == covering) {
                covering_pins.insert(port.index, pin.index);
            }
        }
        let mut bounding_box = BoxT::default();
        for points in &pin_access_points {
            for g in points {
                bounding_box.update(g.p);
            }
        }
        Ok(GrNet {
            index: net.index,
            name: net.name.clone(),
            pin_access_points,
            bounding_box,
            driver_pin_index,
            layer_range: net.layer_range,
            slack: 0.0,
            preferred_aps: BTreeMap::new(),
            ndr_costs: vec![1.0; grid.num_layers],
            routing_tree: None,
            shape_ap_choices: Vec::new(),
            soft_ndr: false,
            adopted: false,
            ndr_widths: Vec::new(),
            criticality: 0.0,
            pin_caps: Vec::new(),
            driver_resistance: 0.0,
            pin_terms,
            is_clock_sig: false,
            odb_aps: net.pins.iter().map(|p| p.access_points.clone()).collect(),
            odb_ap_choices: Vec::new(),
            stale: false,
            pin_edges: net.pins.iter().map(|p| p.pad_or_block_edge).collect(),
            covering_pins,
        })
    }

    /// `isInsideLayerRange`.
    pub fn is_inside_layer_range(&self, layer: i32) -> bool {
        layer >= self.layer_range.min_layer && layer <= self.layer_range.max_layer
    }

    /// `getNdrCost(layer)`: 1 outside the vector.
    pub fn ndr_cost(&self, layer: usize) -> f64 {
        self.ndr_costs.get(layer).copied().unwrap_or(1.0)
    }

    /// `hasNdr`: some layer's factor strictly above 1.
    pub fn has_ndr(&self) -> bool {
        self.ndr_costs.iter().any(|&c| c > 1.0)
    }

    /// `setSoftNdr`: every factor back to 1.
    pub fn set_soft_ndr(&mut self) {
        self.soft_ndr = true;
        self.ndr_costs.iter_mut().for_each(|c| *c = 1.0);
        // The wire width goes with the demand factor (keeps `ndr_width` in step with `has_ndr`).
        self.ndr_widths.iter_mut().for_each(|w| *w = 0);
    }

    /// `getNdrWidth`: 0 off the vector's end.
    pub fn ndr_width(&self, layer: usize) -> i32 {
        self.ndr_widths.get(layer).copied().unwrap_or(0)
    }

    /// `getDriverAccessPoint`: the driver pin's chosen cell, if it has one.
    pub fn driver_access_point(&self) -> Option<Point> {
        usize::try_from(self.driver_pin_index).ok().and_then(|d| self.preferred_aps.get(&d)).map(|&(p, _)| p)
    }

    /// `shareCoveringPinAccessPoints`: each covered port takes its covering pin's chosen access
    /// point, when that pin has one (OpenROAD #12254, in the b6cfa691 pin).
    pub fn share_covering_pin_access_points(&mut self) {
        for (&port, &pin) in &self.covering_pins {
            if let Some(&ap) = self.preferred_aps.get(&pin) {
                self.preferred_aps.insert(port, ap);
            }
        }
    }

    pub fn num_pins(&self) -> usize {
        self.pin_access_points.len()
    }
}
