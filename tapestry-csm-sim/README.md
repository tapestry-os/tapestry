# L4 partition simulator

Tests the Collective State Manager (L4) on its own under injected network faults, with no
application running on top. Each element is a Zephyr `native_sim` program; a Python broker routes
gossip between them, splits them into partition islands on a schedule, and records how far each
element's world model drifts from ground truth.

The main use is comparing the two ends of the consistency dial: availability (`bias=0.0`), where
elements keep acting on a diverging world model, and consistency (`bias=1.0`), where an element
in the minority island freezes.

## Build

From the workspace root (`tapestry-workspace/`):

```bash
# Unit tests: gossip, Lamport clocks, staleness, quorum, reconciliation, spatial queries
west build -b native_sim/native/64 --build-dir tapestry/tapestry-csm-sim/build/test-csm \
    tapestry/tapestry-csm-sim/tests
./tapestry/tapestry-csm-sim/build/test-csm/zephyr/zephyr.exe

# The simulated element the broker launches
west build -b native_sim/native/64 --build-dir tapestry/tapestry-csm-sim/build/element \
    tapestry/tapestry-csm-sim/zephyr/element
```

## Run

```bash
cd tapestry-csm-sim/orchestrator
python main.py --elements 5 --scenario default --duration 60 --out ap_run.csv
CONSISTENCY_BIAS=1.0 python main.py --elements 5 --scenario default --duration 60 --out cp_run.csv
python plot.py ap_run.csv cp_run.csv --labels AP CP --out ap_vs_cp.png
```

Scenarios: `default`, `flapping`, `asymmetric`, `sleep`.

In `default`, five elements split into islands of two and three at t = 5 s and heal at t = 15 s.
In AP mode (`bias=0.0`, the default) no element is ever degraded, and fleet-mean position error
peaks at 2.3 units during the partition. In CP mode (`bias=1.0`) the two-element island is
degraded and freezes in place from t ≈ 9.5 s, once the other island's entries go stale, until
t ≈ 12 s, when they expire and drop out of its quorum count; fleet-mean error peaks at 1.9 units.
Both modes are back to zero error by t = 17 s, two seconds after the heal. (Measured 2026-11-09
with the default 3000 ms stale and 5000 ms expiry thresholds.)

### Reproducible runs

Without `--seed`, every element uses `native_sim`'s fixed default seed, so all elements share one
random sequence and repeated runs are identical. `--seed S` gives element *k* the seed
`100·S + k + 1`, so each element walks differently and the same S always reproduces the same run.
The orchestrator logs the seed, and every telemetry row records it in the `seed` column.

### Reproducing the paper's figure

The architecture paper's CP-versus-AP figure uses 10 elements split 5/5, `T_stale` = 1500 ms set
at build time (the default is 3000 ms), and seeds 1–5 in each mode. One script builds the element,
runs all ten simulations, and draws the figure (about six minutes):

```bash
tapestry/tapestry-csm-sim/reproduce_fig.sh            # output in tapestry-csm-sim/build/paper-fig/
```

It prints the numbers the paper quotes: when CP elements degrade and recover, position error
before the heal in each mode, time to zero error after it, and minimum separation.
`orchestrator/plot_paper.py` draws the figure from any directory of `ap_*.csv` and `cp_*.csv`.

## Telemetry columns

| Column | Description |
|---|---|
| `fresh_ratio` | Fraction of active peers with non-stale world model entries |
| `degraded` | 1 when the element is below its quorum threshold |
| `confidence` | Proximity to the quorum threshold [0.0, 1.0] |
| `mean_age_ms` | Average age of active peer entries (ms) |
| `mean_position_error` | Mean distance between believed and actual peer positions (broker ground truth) |
| `min_separation` | Closest peer distance this cycle (safety proxy) |
| `collision_count` | Peers within MIN\_SEPARATION (3.0 units) this cycle |
| `seed` | The run's `--seed`, or empty if none was given |

## Layout

```
tapestry-csm-sim/
├── sim_protocol.h        Sim-only additions over <tapestry/wire.h>: ports, control protocol
├── tests/                ztest unit tests for L4
├── zephyr/element/src/
│   ├── main.c            Element loop: gossip, tick, movement, metrics
│   ├── comms.c/h         UDP transport to the broker over loopback
│   └── movement.c/h      Random walk with peer repulsion
└── orchestrator/
    ├── main.py           Entry point: launches elements, runs a scenario
    ├── broker.py         Routes gossip by partition island; computes ground-truth error
    ├── protocol.py       Python mirror of wire.h and sim_protocol.h
    ├── telemetry.py      Per-cycle CSV writer
    ├── scenarios.py      Timed partition and power-loss scripts
    └── plot.py           Five-panel plot
```

The L5 simulator in [`../tapestry-scr-sim`](../tapestry-scr-sim/README.md) builds on this one.
