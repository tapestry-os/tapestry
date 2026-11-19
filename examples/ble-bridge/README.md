# BLE bridge

Joins Tapestry's BLE robots (Cutebots, the stationary leak sensor) to robots
on another medium through the host relay: today, DotBots on Mari. It runs on
an nRF54L15: the Murata Type 2NR EVK, or a Nordic nRF54L15 DK.

```
Cutebots ─BLE─ bridge ─UART─ tapestry_relay.py ─USB─ Mari gateway ─Mari─ DotBots
```

The bridge is a radio for the host, not an element: it never interprets
frames. It writes every Tapestry gossip and fact advertisement it hears to
the UART, and advertises the frames the host gives it the way a robot does:
one gossip set per DotBot, and a fact set for shared-fact bursts. To a
Cutebot, the DotBots look like more BLE robots; to a DotBot, the Cutebots
look like more Mari robots. Auto-ID works across both: discovery beacons and
claims are ordinary gossip frames, so all robots negotiate one set of ids
and one collective size.

## Build and flash

```sh
west build -b nrf54l15dk/nrf54l15/cpuapp -p always -d build-ble-bridge \
    tapestry/examples/ble-bridge -- -DEXTRA_CONF_FILE=murata_2nr_evk.conf
west flash -d build-ble-bridge -r jlink
```

`murata_2nr_evk.conf` runs the 32 kHz clock from the on-chip RC oscillator,
because the EVK's crystal is optional. A Nordic DK builds without it. The
EVK's on-board J-Link programs it; flash with only that probe attached.

## Run

The relay owns the bridge's serial port (115200 baud) alongside the
gateway:

```sh
PY=~/.local/share/uv/tools/pydotbot/bin/python
$PY tapestry/examples/element/dotbot/tools/tapestry_relay.py \
    --port /dev/ttyACM0 --ble-bridge /dev/ttyACM1
```

It prints the bridge's own lines (`bridge ...`) and adds the bridge's
counts to its stats line: frames sent to the bridge, echoes of them
dropped, and frames refused because all four gossip sets were busy.

## Lines

ASCII, one frame per line:

| Direction | Line |
|---|---|
| bridge → host | `R,<G\|F>,<rssi>,<hex frame>` |
| host → bridge | `A,<slot>,<G\|F>,<hex frame>` |
| bridge → host | `# ...`: banner, errors, stats every 5 s |

`G` is a gossip or discovery frame (48 bytes), `F` a fact frame (53
bytes). `slot` is the gossip set, 0–3, one per DotBot; the relay assigns
them. A set stops advertising when the host has not refreshed it for 3 s.
The bridge forwards one payload again only after 400 ms, so a robot's
re-advertisements (~10 a second) don't flood the port.

## Limits

- Four DotBots (`CONFIG_BT_EXT_ADV_MAX_ADV_SET` minus the fact set).
- A frame crosses once, from the medium it was heard on. The bridge hears
  its own sets too; the relay drops those echoes by content.

## Known problem: the bridge hears too little

Open, not pursued: the bridge was a stopgap until Mari carries
Tapestry peer-to-peer.

- The bridge reports about 4 Tapestry frames a second (`heard=` ~20 per
  5 s stats line) from three Cutebots that each advertise every 100-150 ms.
  With four DotBot slots busy, it was under 1 a second.
- A DotBot ages a peer out after 3 s (`WM_STALE_THRESHOLD_MS`). Its log
  shows `fresh peers 3 -> 2` every few seconds, once down to 0 for ~6 s,
  and up to 40 s at 1 of 3. The ring re-divides on each change, so the
  DotBot keeps leaving and returning to its slot.
- Ruled out: auxiliary-scan contexts. `BT_CTLR_SCAN_AUX_SET` 1 -> 8 (the
  fix that made [the observer](../ble-observer/README.md) hear four robots)
  left the rate unchanged; it is kept as the right setting.
- Next step, if needed: with the relay stopped, read the bridge's port
  directly (`R,<kind>,<rssi>,<hex>` lines) with only Cutebots on. Per-robot
  rate and RSSI say whether one robot is weak (range, antenna) or all are
  uniformly sparse (the bridge's scanning while it advertises). A cheap
  mitigation on the DotBot side is a longer freshness window for peers
  heard through the bridge.
