# Tapestry

An open-source operating system for physical collectives: robot swarms, drone fleets, and sensor
networks that coordinate with no central computer.

Write the behavior once. Every element runs it, and the group keeps going when elements fail,
links drop, or the network splits.

Documentation: [tapestry-os.com/docs](https://tapestry-os.com/docs/) ·
Architecture paper: [tapestry-os.com/docs/blog/architecture](https://tapestry-os.com/docs/blog/architecture/) ·
Videos: [youtube.com/@tapestry-os](https://www.youtube.com/@tapestry-os)

## Why

Every multi-robot project rebuilds the same machinery: shared state about where everyone is,
failure detection, membership, leader election, task assignment, and a way to say what the group
should do. Each rebuild is tied to one platform and one radio, so none of it carries over.

Tapestry is that machinery as an operating system, with a hard line between the hardware and
everything above it. Below the line, a platform implements a small hardware contract: move, signal,
sense, power. Above it, the same portable C runs unchanged on quadrotors, ground robots, a
stationary sensor board, and simulation.

What you get:

- **A world model that knows its own age.** Every element keeps a gossip-replicated table of
  everyone's state. Each entry ages from the moment it was received, so stale positions are flagged
  as stale instead of being trusted. No clock synchronization is needed.
- **Coordination without messages.** Leader, roles, task slots, and goal completion are derived
  independently by each element from its own world model. The only traffic is each element
  reporting on itself.
- **Shared facts.** A second replicated table holds facts about the world, such as "leak detected
  here". Facts outlive the element that found them and reach elements that join late.
- **Choreo, a language for the group.** You write what the collective does as time-bounded steps
  (form a ring, hold, move, exchange places), in TOML. Each element checks it can run every step
  before it moves.
- **Honest failure behavior.** An element that loses its quorum suspends its step instead of acting
  on stale data. When a member leaves or rejoins, the group re-forms.

## Quickstart: simulate a Choreo in seconds

No build toolchain needed. From the repository root:

```bash
python3 sdk/tools/choreo_sim.py --simulate \
    --script examples/cf21bl-formation/change-partners.choreo.toml \
    --elements 4 --plot
```

This runs four synthetic elements through `change-partners`, the same station-swap Choreo that flies
on real quadrotors. Swap in `examples/formation/ring.choreo.toml` to see the ground robots'
ring. A Choreo looks like this:

```toml
choreo      = "ring"
max_runtime = "10min"   # the steps form a cycle, so the whole Choreo needs a time bound

[[steps]]
name = "ring"
[steps.form]
shape    = "circle"
target   = [50.0, 50.0, 0.0]
radius   = 30.0
duration = "90s"
requires = ["locomotion", "abs_position"]   # checked on every element before it moves
on       = [ { event = "achieved", goto = "settled" } ]

[[steps]]
name = "settled"
[steps.hold]
duration = "300s"
on = [
  { event = "element_lost",   goto = "ring" },
  { event = "element_joined", goto = "ring" },
]
```

The compiler (`sdk/tools/choreoc.py`) turns it into a C header for firmware; the Python runtime
loads the same file for simulation, and both produce identical step sequences. See
[`sdk/CHOREO_API.md`](sdk/CHOREO_API.md) for the full language.

## What runs today

| Platform | Radio | What it shows | Example |
|---|---|---|---|
| Crazyflie 2.1 Brushless quadrotors | Point-to-point radio, lighthouse positioning | Station swap and landing, flown on hardware | [`cf21bl-formation`](examples/cf21bl-formation/README.md) |
| micro:bit V2 + Cutebot / Cutebot Pro ground robots | BLE | Ring that re-forms when a robot leaves and returns; grid formation | [`element/cutebot`](examples/element/cutebot/README.md) |
| DotBot v3 ground robots (Inria), alone or with Cutebots | Mari, through a host relay; BLE bridge on an nRF54L15 | Leak ring from wheel odometry; DotBots learn the leak as a shared fact | [`element/dotbot`](examples/element/dotbot/README.md), [`ble-bridge`](examples/ble-bridge/README.md) |
| Ambiq Apollo330 EVB as a fixed leak sensor, with the ground robots | BLE | A button press publishes a shared fact; robots ring the leak, then return home when it is cleared | [`leak-sensor`](examples/element/stationary/README.md) |
| Webots simulation | Simulated | The same unmodified L3–L7 stack in a physics simulator: formations, and eight warehouse robots compared against a central coordinator | [`webots-formation`](examples/webots-formation/README.md), [`webots-warehouse`](examples/webots-warehouse/README.md) |
| nRF5340 DK | BLE (listen only) | Passive observer that records every frame from a swarm on one clock | [`ble-observer`](examples/ble-observer/README.md) |

The stack also builds for other microcontrollers (Apollo510, Renesas EK-RA8D1). A new platform needs
an L1 implementation, a controller that tracks a target point, and a transceiver if none of the
existing ones fits. Transceivers exist for BLE extended advertising, UDP broadcast, a wired serial
bus, and the Crazyflie's point-to-point radio.

## Architecture: seven layers

```
  L7  Choreographer                 Choreo language and per-element interpreter: steps, events,
                                    tracks, capability checks
  L6  Behavior Synthesis Engine     Turns the current goal and the world model into a per-element
                                    directive each cycle: shapes, anchors, task assignment
  L5  Swarm Coordination Runtime    Quorum, message-free leader and role election, task slots,
                                    loss and recovery events
  L4  Collective State Manager      World model with staleness and expiry; replicated fact table
  L3  Inter-Element Communication   Periodic gossip over pluggable transceivers; identifier
                                    negotiation; optional relay and authentication
  L2  Element Runtime               Per-element cycle and power management
  L1  Physical Substrate Interface  Hardware contract: motion, signaling, power, sensing
```

Every element runs every layer. L3–L7 are portable C99 with no dynamic allocation and no operating
system types; L2 is currently built on the [Zephyr RTOS](https://docs.zephyrproject.org). L6 can
also take its directives from a planner off the element, such as a more capable element or a
server, through remote directive frames (optionally authenticated); the element falls back to its own planner
the moment that stream goes stale.

### Where this is going

The layer contracts are designed to hold as elements shrink, from centimeter-scale robots today
toward millimeter-scale modules and, eventually, programmable matter. What changes at each scale,
and what has to stay the same, is laid out in the architecture paper.

## Repository layout

```
tapestry/
├── sdk/                     Developer surface: Choreo compiler, simulator, Python runtime,
│                            C header (sdk/include/tapestry/choreo.h), language reference
├── examples/                Worked examples on hardware and in Webots (table above), plus
│                            single-sensor bring-up programs for the Crazyflie
├── tapestry-os/             The operating system
│   ├── include/tapestry/    Public headers, one per layer (wire.h, csm.h, scr.h, bse.h, ...)
│   ├── subsys/              transport/ (L3), csm/ (L4: world model, facts), scr/ (L5),
│   │                        bse/ (L6), choreo/ (L7), runtime/ (L2)
│   ├── boards/              Board support and L1 substrates
│   └── tests/               ztest suites (native_sim)
├── tapestry-csm-sim/        L4 partition simulator (see its README)
├── tapestry-scr-sim/        L5 partition simulator: quorum and leader election (see its README)
├── tapestry-scr-hw/         L4/L5 firmware for a hardware swarm over UDP
└── patches/                 Upstream Zephyr and HAL patches applied by west.yml
```

## Building

The SDK needs only Python. From the repository root:

```bash
pytest sdk/tests                                   # SDK test suite
python3 sdk/tools/choreoc.py examples/formation/ring.choreo.toml   # Choreo -> C header
python3 sdk/tools/choreoc.py --check               # check committed headers are up to date
```

Firmware builds use `west` from the workspace root (`tapestry-workspace/`); each example's README
covers building and flashing it. The C unit tests run on the host under `native_sim`: the
transport suite in `tapestry-os/tests/`, and the L4 and L5 suites as described in the
[L4](tapestry-csm-sim/README.md) and [L5](tapestry-scr-sim/README.md) simulator READMEs.

## License

Tapestry is released under the [Apache 2.0 License](LICENSE).

Copyright 2026 James V Steele.

## Acknowledgments

Tapestry was designed and developed by James V Steele.
[Claude](https://claude.ai) (Anthropic) was used as a development tool during initial implementation phases.
