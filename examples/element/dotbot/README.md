# DotBot element

Tapestry on Inria's DotBot v3: the shared ground-element runtime
([`element/ground`](../ground/ground_element.h)) running a Choreo script, with
the DotBot's LH2 position, Inria's wheel control, and gossip over Mari through a
host relay. Board support, versions and hardware notes:
[`tapestry-os/boards/dotbot_v3`](../../../tapestry-os/boards/dotbot_v3/README.md).

## What you need

- DotBot v3 robots with the SwarmIT 0.12.0 sandbox, all on one swarm id.
- An nRF5340 DK flashed as the Mari gateway (`dotbot device flash mari-gateway --schedule tiny`).
- LH2 base stations and a calibrated site (`dotbot swarm calibrate-lh2`); the
  default field is 2 m × 2 m (`dotbot config init --field 2m`).
- PyDotBot 0.34.0 on the host (`uv tool install 'pydotbot[calibrate]==0.34.0'`).
- The Zephyr SDK's ARM GCC and `west update` run once (fetches `dotbot-libs`).

## Build

```bash
cmake -S tapestry/examples/element/dotbot -B build-dotbot -G Ninja \
      -DCHOREO=leak/leak            # any examples/<CHOREO>.choreo.toml
cmake --build build-dotbot          # build-dotbot/dotbot.bin
```

The script is compiled into `choreo_script.h` at build time. Options:

| Option | Default | Meaning |
|---|---|---|
| `CHOREO` | `leak/leak` | script under `examples/` |
| `DOTBOT_SOLO` | `OFF` | one robot: run alone when auto-ID hears no peer |
| `DOTBOT_DEAD_RECKONING` | `OFF` | no LH2: place by hand, wheel encoders only |
| `DOTBOT_FIELD_MM` | `2000` (`1266.25` dead reckoning) | field side, mm = 100 logical units |
| `DOTBOT_FIELD_X_MM`, `DOTBOT_FIELD_Y_MM` | `1500`, `1500` | the field's top-left corner in the LH2 site frame |
| `DOTBOT_ARENA_W_MM`, `DOTBOT_ARENA_H_MM` | the field | a rectangular arena from that corner; set `DOTBOT_FIELD_MM` to its longer side |
| `DOTBOT_VIRTUAL_LEAK` | `OFF` | pretend leak sensor: a disc at `DOTBOT_LEAK_X/Y/R` (C defines, default 70, 70, radius 120 mm) |
| `DOTBOT_LED_OFF` | `OFF` | keep the status LED dark, for a robot whose LH2 fails when the LED lights |

`hello.bin` is a bring-up image with no Tapestry: it blinks and feeds the
watchdog.

## Run

```bash
dotbot swarm -n /dev/ttyACM0 flash build-dotbot/dotbot.bin -y
dotbot swarm -n /dev/ttyACM0 start
dotbot swarm -n /dev/ttyACM0 monitor      # the robots' event log
```

With more than one robot, run the relay so they hear each other
(`tools/tapestry_relay.py`, using pydotbot's Python for marilib). It needs the
gateway: either alone on the serial port, or shared with the dashboard through
a local MQTT broker:

```bash
PY=~/.local/share/uv/tools/pydotbot/bin/python
$PY tapestry/examples/element/dotbot/tools/tapestry_relay.py --port /dev/ttyACM0
# or
dotbot run gateway -p /dev/ttyACM0 --mqtt-url mqtt://localhost:1883 &
dotbot run controller --conn mqtt://localhost:1883 --swarm-id A001 &
$PY tapestry/examples/element/dotbot/tools/tapestry_relay.py --mqtt mqtt://localhost:1883 --network-id A001
```

## Dead reckoning (no LH2)

With `-DDOTBOT_DEAD_RECKONING=ON` the robot skips the heading spin and starts
from the Cutebots' placement for its id: 10 units (12.7 cm on the default
1.27 m field) out from the centre along its outward heading, ids round the
circle (id 0 faces +x). Place each robot while it blinks its id. From there,
DotBot-libs' estimator integrates the wheel encoders only.

Each robot's encoders need a scale (`src/odom_calibration.h`, by device id):
run `-DCHOREO=element/dotbot/bench` (25 cm ahead, 25 cm left, back home,
holding 10 s at each corner), tape-measure where it really stops, and set
real / estimated travel. The first DotBot measured 1.10, which brought its
heading error from about 20 degrees to 3-6 degrees.

## Telling robots about a leak

A DotBot has no leak sensor: it learns of a leak as a shared fact from a peer.
To stand in for that peer, the relay can announce one:

```bash
$PY tapestry/examples/element/dotbot/tools/tapestry_relay.py --port /dev/ttyACM0 \
    --inject-target 40,40 --after 25
```

After 25 s it broadcasts a TARGET fact at (40, 40) as virtual element 30, and
repeats it every 2 s. The relay also prints the robots' event logs, including
a position trace every 2 s.

## With Cutebots (mixed fleet)

DotBots and BLE robots run one collective through an nRF54L15 running
[`examples/ble-bridge`](../../ble-bridge/README.md), on the relay's
`--ble-bridge` port:

```bash
$PY tapestry/examples/element/dotbot/tools/tapestry_relay.py \
    --port /dev/ttyACM0 --ble-bridge /dev/ttyACM1 \
    --start <DOTBOT_ADDR> --start-on-beacon
```

All robots must negotiate ids in one auto-ID window. With the Cutebots
off and the DotBots in the bootloader, start the relay, then switch the
Cutebots on together: `--start-on-beacon` starts the DotBots when the
bridge hears the first Cutebot's beacon. Each kind's window is 8 s; a
shorter DotBot window lets the Cutebots give its id away.

Both kinds must run the same script, and with dead reckoning they share the
Cutebots' 1.27 m board and placement, so they negotiate one set of ids and
each one's position means the same spot to the others.

## What a robot does

1. With LH2: spins in place (at least one full turn) until the
   estimator tracks, as the DotBot firmware's own `NO_HEADING` turn does.
   Each try spins at most two turns, then rests 4 s. Red LED and a `lh2 not
   acquired` log while it cannot (no calibration, no base station in
   view); after ten tries (about a minute) it stops and stays red. With
   dead reckoning: nothing.
2. Auto-ID (8 s), then the start barrier: waits until every robot is heard.
   With dead reckoning the robot first blinks its id, for placing it.
   Meanwhile it sends no position, so peers already running don't avoid
   it: switch a late robot on outside the arena and let it drive in.
3. Runs the script, starting from its real LH2 position (or, with dead
   reckoning, from the placement for its id).
4. Leak scripts: when a peer's TARGET fact arrives, the robot leaves the
   search, holds for 4 s, and drives to its place on the ring around the
   leak. (With `DOTBOT_VIRTUAL_LEAK` it can also find the leak itself.)
5. With LH2, the wheels stop as soon as LH2 fixes stop (lifted, out of
   view). If tracking is lost for 1 s it acquires its heading again, trying
   until it succeeds, and turns its wheels only while fixes have been
   arriving for half a second, so a robot in the hand stays still. It sends
   no gossip meanwhile, so the others see it leave and share out its place;
   put back on the floor, it rejoins. If the estimate drifts 150-500 mm
   from the LH2 fixes (taken in or near the arena) for half a second while
   still claiming to track, the robot drops it and acquires its heading
   again; a fix further off is a bad fix and is ignored.

The PyDotBot dashboard keeps showing the robots (position, heading, battery):
the element sends Inria's advertisement as the stock app does.

## Tests

- `tests/`: the Mari transceiver on native_sim (bundle format, own echoes,
  overflow, malformed input, uplink framing).
- `tools/test_tapestry_relay.py`: the relay's bundling; shares a golden
  bundle with the C tests.
