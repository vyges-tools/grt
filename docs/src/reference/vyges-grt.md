# vyges-grt — CLI reference

_Generated from `vyges-grt --help` — this page is the tool's own output, verbatim._

```text
vyges-grt — global routing: route guides from a placed design

USAGE:
  vyges-grt route <job.json> [-o REPORT.json]
  vyges-grt --describe
  vyges-grt --help
  vyges-grt --version

JOB (JSON):
  { "lefs": [..], "liberty": [..], "def": ".." | "db": "..", "timer_slacks": "..",
    "steps": [ STEP, .. ] }
  timer_slacks: slacks captured from a reference timer, `<call> <net> <f32 hex bits>` per line.
  With liberty and no clock every net is unconstrained; with a clock and a period the slacks are timed at each
  read (captured timer_slacks, when given, answer instead); with a clock and neither, a pass that reads slacks is refused.
  STEP is one of
    { "cmd": "set_routing_layers", "signal": [lo, hi], "clock": [lo, hi] }
    { "cmd": "layer_adjustment", "layers": [lo, hi], "value": f }      (one layer: lo == hi)
    { "cmd": "global_adjustment", "value": f }                         (the `*` form)
    { "cmd": "region_adjustment", "rect_um": [x0, y0, x1, y1], "layer": l, "value": f }
    { "cmd": "macro_extension", "value": n }                         (set_macro_extension: tiles)
    { "cmd": "routing_alpha", "alpha": f, "nets": [..] | "min_fanout": n | "min_hpwl": um | "clock_nets": true }
    { "cmd": "nets_to_route", "patterns": [..] }                        (Tcl globs)
    { "cmd": "global_route", "verbose": b, "allow_congestion": b, "grid_origin": [x, y],
      "skip_large_fanout": n, "congestion_iterations": n, "critical_nets_percentage": f,
      "resistance_aware": b, "res_aware_nets_percentage": f, "use_cugr": b,
      "congestion_only": b, "congestion_report_file": "..", "route_report_file": ".." }
      (congestion_only: GRT-0344 / GRT-0340 checked, the estimate refused;
       congestion_report_file: the congested places, in the reference's report format;
       route_report_file: JSON, with usage per layer, every congested place and its nets, each net's length)
      (use_cugr: CUGR — its model and every stage written to the file $VYGC_OUT names, or with
       VYGES_DEBUG=grt:vy_cugr_trace=1 to VYGES_DEBUG_DIR/grt/cugr.vygc)
    { "cmd": "create_clock", "ports": [..], "name": s, "period": f, "waveform": [r, f] }  (user units: the slacks are timed)
    { "cmd": "set_input_delay" | "set_output_delay", "value": f | "period_times": f,
      "ports": [..] | "inputs_except_clocks" | "outputs" }      (relative to the clock's rise edge)
    { "cmd": "set_layer_rc", "layer" | "via": name, "resistance": f } (user units)
    { "cmd": "propagated_clock" }
    { "cmd": "estimate_parasitics", "placement": b }            (what a timer read with no estimate of its own sees)
    { "cmd": "write_parasitics", "path": ".." }       (the networks the slacks are read from)
    { "cmd": "write_spef", "path": "..", "source": "partial" | "routed" }
    { "cmd": "write_guides", "path": ".." }
    { "cmd": "write_db", "path": ".." }            (the database as global_route leaves it: guides, gcell grid, what detailed routing reads)
    { "cmd": "antenna_wires", "path": ".." }      (the wires antenna checking synthesises from the guides)
    { "cmd": "repair_antennas", "diode_cell": s, "iterations": n, "ratio_margin": f, "jumper_only": b,
      "diode_only": b, "allow_congestion": b, "violations": "..", "trace": ".." }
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
```
