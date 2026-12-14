# vyges-grt — global routing

A global router decides, for each net, which cells of a coarse routing grid the detailed router
may use. The answer is a set of **route guides**, one rectangle per segment on a layer, and the
guides are what detailed routing (`vyges-drt detailed_route`) consumes.

`vyges-grt` routes a placed design and writes those guides. Two routers sit behind the
`global_route` step: the default negotiation-based router, with pattern and maze routing, 3D layer
assignment and rip-up and reroute, and a second, CUGR-style router selected with `use_cugr`. Both
handle non-default rules, incremental routing and antenna repair, and timing-driven routing is
timed by the engine's own timer.

## Run it

The input is a JSON **job**: the design, and the steps a routing script would run, in order.

```json
{
  "lefs": ["tech.lef", "cells.lef"],
  "def": "placed.def",
  "steps": [
    { "cmd": "set_routing_layers", "signal": ["met1", "met5"] },
    { "cmd": "global_adjustment", "value": 0.5 },
    { "cmd": "global_route" },
    { "cmd": "write_guides", "path": "route.guide" }
  ]
}
```

```sh
vyges-grt route job.json               # the report on stdout
vyges-grt route job.json -o report.json
```

To hand the result straight to detailed routing, add `{ "cmd": "write_db", "path": "routed.odb" }`
after `global_route`: it writes the database as global routing leaves it — every net's guides, the
gcell grid and the routing layers — and `vyges-drt detailed_route --db routed.odb` reads exactly
that:

```sh
vyges-grt route job.json                                   # ... "write_db", "path": "gr.odb"
vyges-drt detailed_route --db gr.odb --out routed.def
```

A design can come from a database (`"db": "placed.odb"`) instead of LEF and DEF. Order matters:
a per-layer adjustment is judged against the maximum routing layer at the time it is given, and a
second `global_route` runs on the design the first one left. The full step list is in the
[CLI reference](./reference/vyges-grt.md).

The report is JSON:

```json
{"status":"routed","global_route":[{"nets":2,"already_wired":0,"total_overflow":0,"congested":false,"clock_nets":[],
  "congestion":{"places":0,"overflow_2d":0,"wirelength_um":58,"layers":[{"layer":"met1","resource":96,"demand":4,"overflow":0,"max_overflow":0}]}}],
 "files_written":["route.guide"],"guides_written":["route.guide"],"log":[]}
```

`congested` says whether any overflow is left, with or without `allow_congestion`. To see where, name a file in the
`global_route` step:

- `"route_report_file": "route.json"`: usage per layer, every congested place (box in microns, capacity, usage and the
  nets crossing it, worst first) and the routed length of every net, clocks marked.
- `"congestion_report_file": "congestion.rpt"`: the same places in the reference router's text format, which stops at
  10,000 per direction. With no congestion the file is empty.

A field `global_route` does not know is an error.

## Status and exit codes

| status | exit | meaning |
| --- | --- | --- |
| `routed` | 0 | every step ran; the report lists each `global_route` and every file written |
| `up_to_date` | 0 | every `global_route` routed no net because every routable net already has wiring; each call's `already_wired` counts them, which is the evidence the check ran |
| `vacuous` | 2 | every step ran but none produced anything (no `global_route` and no file written), or every `global_route` found no routable net (GRT-0007: none with at least 2 terms). **Not a pass** |
| `error` | 2 | usage, unreadable input, a failed write, routing that ends congested without `allow_congestion`, or a design or step the reference rejects too; `reason` then carries the reference's diagnostic code and text (for example GRT-0042, a port with no routing-layer geometry; GRT-0080, ports placed on the same position; STT-0001, a routing alpha outside 0.0 to 1.0) |
| `refused` | 3 | a step needs something this engine does not model; `reason` names it |

Diagnostics go to stderr as `vyges-events` records (`GRT-DONE`, `GRT-REFUSED`, `GRT-ERROR`, and
the design database's own messages), so stdout carries nothing but the report.

## Limits

- **One input is an oracle.** `repair_antennas` takes the antenna violations as a reference
  checker reports them (its `violations` file); the violation check itself is not modelled, and
  diode insertion is refused. `timer_slacks`, when given, also answers the timer from a captured
  file instead of computing the slacks.
- **Refused rather than approximated:** reading pin access points during antenna checking; a
  second antenna-repair iteration; incremental routing with no CUGR route in the session; design
  edits inside an incremental bracket that are not modelled (each named); RC settings before a
  liberty library; a clock period with no liberty library to time it.
- The Steiner trees come from `vyges-stt` and the placement parasitics from `vyges-est`, each
  correlated separately.
