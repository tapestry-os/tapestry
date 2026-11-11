# L5 partition simulator

Tests the Swarm Coordination Runtime (L5) on its own under injected network faults: quorum,
leader election, and recovery after a partition heals. It extends the
[L4 simulator](../tapestry-csm-sim/README.md): each simulated element runs L4 gossip plus the L5
tick, and the broker also collects each element's quorum state, role, and leader.

## Build

From the workspace root (`tapestry-workspace/`):

```bash
# Unit tests: quorum classification, leader election, partition and heal,
# re-election on leader loss
west build -b native_sim/native/64 --build-dir tapestry/tapestry-scr-sim/build/tests \
    tapestry/tapestry-scr-sim/tests
./tapestry/tapestry-scr-sim/build/tests/zephyr/zephyr.exe

# The simulated element the broker launches
west build -b native_sim/native/64 --build-dir tapestry/tapestry-scr-sim/build/element \
    tapestry/tapestry-scr-sim/zephyr/element
```

## Run

```bash
cd tapestry-scr-sim/orchestrator
python main.py --elements 5 --scenario leader_loss --duration 30 --out leader_loss.csv
python main.py --elements 5 --scenario cascade --duration 30 --out cascade.csv
python plot.py leader_loss.csv cascade.csv --labels "Leader loss" Cascade --out scr_compare.png
```

Scenarios: `leader_loss`, `cascade`, `default`, `flapping`, `asymmetric`, `sleep`.
`--quorum-min` and `--quorum-target` set peer-count thresholds; `--bias` sets the L4 consistency
dial.

In `leader_loss`, all elements elect element 0. A partition at t = 5 s isolates element 0, and
the other four elect element 1 at t ≈ 9.5 s, once element 0's entry goes stale. Element 0, alone,
has no leader while partitioned. After the heal at t = 15 s, all five return to element 0 by
t ≈ 17 s. (Measured 2026-11-09 with the default 3000 ms stale threshold.)

## Telemetry columns

In addition to the [L4 columns](../tapestry-csm-sim/README.md#telemetry-columns):

| Column | Description |
|---|---|
| `role` | 0=NONE, 1=FOLLOWER, 2=LEADER, 3=RELAY, 4=SENSOR, 5=ACTUATOR |
| `leader_id` | Elected leader element ID; 255 = no leader (quorum LOST) |
| `quorum_state` | 0=LOST, 1=DEGRADED, 2=HEALTHY |
| `fresh_count` | Non-self trusted fresh peers visible this cycle |
| `task_slot` | Ordinal in the sorted fresh peer list (0 = leader); valid when quorum ≥ DEGRADED |
| `election_count` | Cumulative leader changes since element startup |

## Layout

```
tapestry-scr-sim/
├── tests/                ztest unit tests for L5
├── zephyr/element/src/
│   ├── main.c            Element loop: gossip, L4 tick, L5 tick, metrics
│   └── comms_scr.c/h     Sends L5 metrics (extends the L4 simulator's comms)
└── orchestrator/
    ├── main.py           Entry point; --quorum-min, --quorum-target, --bias
    ├── broker.py         Gossip routing and L5 metric collection
    ├── protocol.py       Python mirror of wire.h and the L5 metric structs
    ├── telemetry.py      Combined L4 and L5 CSV writer (one row per element per cycle)
    ├── scenarios.py      L4 scenarios plus leader_loss and cascade
    └── plot.py           Five-panel plot: quorum, agreement, roles
```
