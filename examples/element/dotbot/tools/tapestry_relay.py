#!/usr/bin/env python3
"""tapestry_relay.py — let DotBots running Tapestry hear each other over Mari.

Mari is a star network: a robot's uplink reaches only the gateway, never
another robot. Tapestry elements gossip peer to peer, so this relay listens
to every uplink carrying a Tapestry frame and broadcasts them back, bundled,
to all robots. Frame formats: tapestry-os/subsys/transport/transceiver_mari.h.

    uplink    [0x54][kind][frame]                       (sender in Mari's header)
    downlink  [0x54]['B']{[kind][len][src:4][frame]}... (broadcast)

The relay is a dumb repeater: it never interprets frames. It keeps only the
newest gossip frame per robot between flushes (older ones are superseded) and
every distinct fact frame. It also prints the robots' event logs (what
`dotbot swarm monitor` shows), since both need the gateway.

--ble-bridge PORT joins BLE robots (Cutebots) through an nRF54L15 running
examples/ble-bridge: frames the bridge hears go into the Mari bundles, and
every DotBot frame goes to the bridge, which advertises it on a gossip set
of its own per DotBot (and fact frames on a fact set) as a BLE robot would.
Each frame crosses once, from the medium it was heard on; frames the bridge
hears back from its own sets are recognised and dropped. Auto-ID crosses
too: discovery beacons and claims are ordinary gossip frames.

--inject-target X,Y makes it speak for a virtual element (id 30): after
--after seconds it broadcasts a shared TARGET fact at (X, Y), logical units,
as a robot that found a leak there would — immutable, top priority — and
repeats it every --repeat seconds so a robot that missed it, or rebooted,
still learns it.

Run it with marilib, e.g. from the pydotbot install:

    ~/.local/share/uv/tools/pydotbot/bin/python tapestry_relay.py --port /dev/ttyACM0

or, sharing the gateway with the PyDotBot dashboard through a local broker
(`dotbot run gateway -p /dev/ttyACM0 --mqtt-url mqtt://localhost:1883`):

    ... tapestry_relay.py --mqtt mqtt://localhost:1883 --network-id A001
"""

from __future__ import annotations

import argparse
import random
import struct
import threading
import time
from dataclasses import dataclass, field

PAYLOAD_TYPE = 0x54  # 'T' — transceiver_mari.h TAPESTRY_MARI_PAYLOAD_TYPE
KIND_GOSSIP = ord("G")
KIND_FACT = ord("F")
KIND_BUNDLE = ord("B")
KINDS = (KIND_GOSSIP, KIND_FACT)

MARI_HEADER = 21  # version, type, network id, dst, src, next_proto
MARI_MAX_PAYLOAD = 255 - MARI_HEADER
SUBFRAME_HEADER = 6  # kind, len, src:4
NEXT_PROTO_PRIVATE = 0xFE  # mari NextProto.EXPERIMENTAL ("private use")
BROADCAST = 0xFFFFFFFFFFFFFFFF

# Shared-fact frame, wire v7 (tapestry-os/include/tapestry/wire.h,
# tapestry_fact_frame_t): sender, count, digest, two 24-byte records, version.
FACT_FRAME = struct.Struct("<BBHBBHBBIfffHBBHBBIfffHB")
WIRE_VERSION = 7
FACT_TYPE_TARGET = 1          # csm.h
FACT_IMMUTABLE = 0x02         # csm.h: first report stands
FACT_PRIO_3 = 3 << 2          # csm.h FACT_PRIO(3): never evicted for a lesser fact
INJECTOR_ID = 30              # a virtual element id, clear of the robots'
SWARMIT_EVENT_LOG = 0x89      # [0x89][timestamp:4][len][text]


def fact_frame(sender: int, x: float, y: float, epoch: int, seq: int = 0,
               stamp: int = 1) -> bytes:
    """A one-record fact frame announcing a TARGET at (x, y), logical units.

    The digest is 0: receivers compare it with their own table's, and a
    mismatch only makes them re-send their facts sooner (Trickle reset)."""
    record = (FACT_TYPE_TARGET, sender, epoch & 0xFFFF, seq, FACT_IMMUTABLE | FACT_PRIO_3,
              stamp, x, y, 0.0, 0)
    empty = (0, 0, 0, 0, 0, 0, 0.0, 0.0, 0.0, 0)
    return FACT_FRAME.pack(sender, 1, 0, *record, *empty, WIRE_VERSION)


# Gossip frame offsets (wire.h tapestry_gossip_frame_t, packed).
GOSSIP_OFF_ID = 0
GOSSIP_OFF_UPDATE_SEQ = 33   # id(1) + 7 floats(28) + logical_clock(4)
ID_INVALID = 0xFF            # discovery beacon: the nonce is in update_seq
GOSSIP_WIRE_SIZE = 48        # no auth tag
BLE_SRC_TAG = 0xB1E0 << 48   # a BLE robot's stand-in address (high bits)
BRIDGE_FORMAT = 1            # examples/ble-bridge LINE_FORMAT_VERSION
BRIDGE_SLOTS = 4             # examples/ble-bridge gossip sets
ECHO_WINDOW_S = 5.0          # how long a frame sent to the bridge stays "ours"


def log_event_text(payload: bytes) -> str | None:
    """The text of a SwarmIT event-log uplink, or None if it is not one."""
    if len(payload) < 6 or payload[0] != SWARMIT_EVENT_LOG:
        return None
    count = payload[5]
    return bytes(payload[6:6 + count]).decode("utf-8", "replace")


@dataclass(frozen=True)
class Frame:
    """One Tapestry frame heard from a robot."""

    src: int  # the robot's 64-bit address
    kind: int
    data: bytes


def parse_uplink(src: int, payload: bytes) -> Frame | None:
    """A robot's Mari payload as a Tapestry frame, or None if it is not one."""
    if len(payload) < 3 or payload[0] != PAYLOAD_TYPE or payload[1] not in KINDS:
        return None
    return Frame(src, payload[1], bytes(payload[2:]))


def ble_src(kind: int, data: bytes) -> int:
    """A stand-in 64-bit address for a frame heard over BLE (BLE frames carry
    none). Its low 32 bits, which a bundle carries and a DotBot compares
    with its own device id, are 0xB1E000<id>, or the nonce for a discovery
    beacon, so one robot's frames share a key while it keeps its id."""
    if kind == KIND_GOSSIP and data[GOSSIP_OFF_ID] == ID_INVALID:
        low = int.from_bytes(data[GOSSIP_OFF_UPDATE_SEQ:GOSSIP_OFF_UPDATE_SEQ + 4], "little")
    else:
        low = 0xB1E00000 | data[0]   # gossip id, or a fact frame's sender id
    return BLE_SRC_TAG | low


def parse_bridge_line(line: str) -> Frame | None:
    """`R,<G|F>,<rssi>,<hex>` from the bridge as a Frame, or None."""
    parts = line.strip().split(",")
    if len(parts) != 4 or parts[0] != "R" or parts[1] not in ("G", "F"):
        return None
    try:
        data = bytes.fromhex(parts[3])
    except ValueError:
        return None
    kind = ord(parts[1])
    want = GOSSIP_WIRE_SIZE if kind == KIND_GOSSIP else FACT_FRAME.size
    if len(data) != want:
        return None
    return Frame(ble_src(kind, data), kind, data)


def bridge_command(slot: int, frame: Frame) -> str:
    """The line telling the bridge to advertise a frame."""
    return f"A,{slot},{chr(frame.kind)},{frame.data.hex()}\n"


@dataclass
class Bridge:
    """The relay's side of examples/ble-bridge: which DotBot advertises on
    which gossip set, and which frames we sent (so their echoes are
    dropped). Pure: the caller does the serial I/O."""

    slots: dict[int, int] = field(default_factory=dict)        # DotBot src -> slot
    slot_used: dict[int, float] = field(default_factory=dict)  # slot -> last send
    sent: dict[bytes, float] = field(default_factory=dict)     # frame data -> when
    frames_out: int = 0
    echoes: int = 0
    no_slot: int = 0

    def command_for(self, frame: Frame, now: float) -> str | None:
        """The line advertising a DotBot's frame, or None if no set is free."""
        slot = 0
        if frame.kind == KIND_GOSSIP:
            slot = self.slots.get(frame.src, -1)
            if slot < 0:
                slot = self._free_slot(now)
                if slot < 0:
                    self.no_slot += 1
                    return None
                self.slots[frame.src] = slot
            self.slot_used[slot] = now
        self.sent[frame.data] = now
        self.frames_out += 1
        return bridge_command(slot, frame)

    def _free_slot(self, now: float) -> int:
        """A set never used, or one whose DotBot has gone quiet."""
        for slot in range(BRIDGE_SLOTS):
            if slot not in self.slot_used:
                return slot
        idle = min(self.slot_used, key=self.slot_used.get)
        if now - self.slot_used[idle] < ECHO_WINDOW_S:
            return -1
        self.slots = {s: v for s, v in self.slots.items() if v != idle}
        return idle

    def is_echo(self, frame: Frame, now: float) -> bool:
        """True for a frame the bridge heard from its own advertising."""
        for data, at in list(self.sent.items()):
            if now - at > ECHO_WINDOW_S:
                del self.sent[data]
        if frame.data in self.sent:
            self.echoes += 1
            return True
        return False


def subframe(frame: Frame) -> bytes:
    if len(frame.data) > 255:
        raise ValueError("frame too long")
    return (
        bytes([frame.kind, len(frame.data)])
        + (frame.src & 0xFFFFFFFF).to_bytes(4, "little")
        + frame.data
    )


def make_bundles(frames: list[Frame], max_payload: int = MARI_MAX_PAYLOAD) -> list[bytes]:
    """Pack frames into as few broadcast payloads as fit, in order."""
    bundles: list[bytes] = []
    current = bytearray([PAYLOAD_TYPE, KIND_BUNDLE])
    for frame in frames:
        sub = subframe(frame)
        if 2 + len(sub) > max_payload:
            raise ValueError(f"frame of {len(frame.data)} B cannot fit a bundle")
        if len(current) + len(sub) > max_payload:
            bundles.append(bytes(current))
            current = bytearray([PAYLOAD_TYPE, KIND_BUNDLE])
        current += sub
    if len(current) > 2:
        bundles.append(bytes(current))
    return bundles


@dataclass
class Relay:
    """Collects frames between flushes; superseded gossip is dropped."""

    gossip: dict[int, Frame] = field(default_factory=dict)  # newest per robot
    facts: list[Frame] = field(default_factory=list)
    heard: dict[int, int] = field(default_factory=dict)  # frames per robot
    frames_in: int = 0
    bundles_out: int = 0
    lock: threading.Lock = field(default_factory=threading.Lock, compare=False, repr=False)

    def hear(self, frame: Frame) -> None:
        with self.lock:
            self._hear(frame)

    def _hear(self, frame: Frame) -> None:
        self.frames_in += 1
        self.heard[frame.src] = self.heard.get(frame.src, 0) + 1
        if frame.kind == KIND_GOSSIP:
            self.gossip[frame.src] = frame
        elif frame not in self.facts:
            self.facts.append(frame)

    def flush(self) -> list[bytes]:
        """The bundles to broadcast now; empties the queue."""
        with self.lock:
            frames = list(self.gossip.values()) + self.facts
            self.gossip.clear()
            self.facts.clear()
        bundles = make_bundles(frames)
        self.bundles_out += len(bundles)
        return bundles


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    conn = ap.add_mutually_exclusive_group(required=True)
    conn.add_argument("--port", help="gateway serial port (exclusive use)")
    conn.add_argument("--mqtt", help="broker URL shared with `dotbot run gateway --mqtt-url`")
    ap.add_argument("--ble-bridge", metavar="PORT",
                    help="serial port of an examples/ble-bridge board: join BLE robots")
    ap.add_argument("--bridge-baud", type=int, default=115200)
    ap.add_argument("--network-id", default="A001", help="swarm id, hex (MQTT mode)")
    ap.add_argument("--interval", type=float, default=0.06,
                    help="seconds between flushes (default 0.06, two tiny slotframes)")
    ap.add_argument("--stats", type=float, default=5.0, help="seconds between stats lines")
    ap.add_argument("--inject-target", metavar="X,Y",
                    help="announce a TARGET fact at X,Y (logical units) as virtual element 30")
    ap.add_argument("--after", type=float, default=20.0,
                    help="seconds before the first announcement (default 20)")
    ap.add_argument("--repeat", type=float, default=2.0,
                    help="seconds between announcements (default 2)")
    ap.add_argument("--start", metavar="ADDR[,ADDR]",
                    help="start these robots' apps (SwarmIT start, like `dotbot swarm start`) "
                         "once the relay is up, so their auto-ID window opens with it bridging")
    ap.add_argument("--start-after", type=float, default=3.0,
                    help="seconds before --start (default 3)")
    ap.add_argument("--start-on-beacon", action="store_true",
                    help="send --start when the bridge first hears a BLE robot's auto-ID "
                         "beacon instead: power the BLE robots on and the DotBots join "
                         "their window")
    ap.add_argument("--no-logs", action="store_true", help="do not print the robots' event logs")
    args = ap.parse_args()

    injected = None
    if args.inject_target:
        tx, ty = (float(v) for v in args.inject_target.split(","))
        injected = Frame(INJECTOR_ID, KIND_FACT,
                         fact_frame(INJECTOR_ID, tx, ty, epoch=random.getrandbits(16)))

    from marilib.model import EdgeEvent  # noqa: PLC0415 — needs marilib only when run

    relay = Relay()
    bridge = Bridge()
    bridge_lock = threading.Lock()
    bridge_port = None

    def to_bridge(frame: Frame) -> None:
        if bridge_port is None:
            return
        with bridge_lock:
            line = bridge.command_for(frame, time.monotonic())
            if line is not None:
                bridge_port.write(line.encode())

    def on_event(event, data) -> None:
        if event != EdgeEvent.NODE_DATA:
            return
        payload = bytes(data.payload)
        frame = parse_uplink(int(data.header.source), payload)
        if frame is not None:
            relay.hear(frame)
            to_bridge(frame)
        elif not args.no_logs and (text := log_event_text(payload)) is not None:
            print(f"{time.strftime('%H:%M:%S')} {int(data.header.source):016X} {text}", flush=True)

    if args.port:
        from marilib.communication_adapter import SerialAdapter  # noqa: PLC0415
        from marilib.marilib_edge import MarilibEdge  # noqa: PLC0415

        mari = MarilibEdge(on_event, serial_interface=SerialAdapter(args.port),
                           metrics_probe_period=0)
    else:
        from marilib.communication_adapter import MQTTAdapter  # noqa: PLC0415
        from marilib.marilib_cloud import MarilibCloud  # noqa: PLC0415

        mari = MarilibCloud(on_event, mqtt_interface=MQTTAdapter.from_url(args.mqtt, is_edge=False),
                            network_id=int(args.network_id, 16))

    if args.ble_bridge:
        import serial  # noqa: PLC0415 — pyserial, a marilib dependency

        bridge_port = serial.Serial(args.ble_bridge, args.bridge_baud, timeout=0.5)

        def read_bridge() -> None:
            while True:
                line = bridge_port.readline().decode("ascii", "replace").strip()
                if not line:
                    continue
                if line.startswith("#"):
                    if "fmt=" in line and f"fmt={BRIDGE_FORMAT} " not in line:
                        print(f"bridge line format mismatch, want {BRIDGE_FORMAT}: {line}")
                    print(f"{time.strftime('%H:%M:%S')} bridge {line[1:].strip()}", flush=True)
                    continue
                frame = parse_bridge_line(line)
                if frame is None:
                    continue
                if frame.kind == KIND_GOSSIP and frame.data[GOSSIP_OFF_ID] == ID_INVALID \
                        and not beacon_heard.is_set():
                    print(f"{time.strftime('%H:%M:%S')} BLE auto-ID beacon heard", flush=True)
                    beacon_heard.set()
                with bridge_lock:
                    echo = bridge.is_echo(frame, time.monotonic())
                if not echo:
                    relay.hear(frame)

        threading.Thread(target=read_bridge, daemon=True).start()

    start_addrs = [int(a, 16) for a in args.start.split(",")] if args.start else []
    start_at = time.monotonic() + args.start_after
    beacon_heard = threading.Event()
    if args.start_on_beacon:
        start_at = float("inf")
    start_sends = 3   # one-shot frames; SwarmIT ignores a start while running

    print(f"tapestry relay: {args.port or args.mqtt}, flush every {args.interval * 1000:.0f} ms"
          + (f", BLE bridge {args.ble_bridge}" if args.ble_bridge else ""))
    started = time.monotonic()
    next_stats = started + args.stats
    next_inject = started + args.after
    try:
        while True:
            mari.update()
            if args.start_on_beacon and beacon_heard.is_set() and start_at == float("inf"):
                start_at = time.monotonic()
            if start_addrs and start_sends > 0 and time.monotonic() >= start_at:
                from dotbot_utils.protocol import Packet  # noqa: PLC0415 — pydotbot
                from marilib.mari_protocol import NextProto  # noqa: PLC0415
                from swarmit.testbed.protocol import PayloadStart  # noqa: PLC0415

                start = Packet.from_payload(PayloadStart()).to_bytes()
                for addr in start_addrs:
                    mari.send_frame(addr, start, next_proto=NextProto.SWARMIT_TESTBED)
                if start_sends == 3:
                    print(f"{time.strftime('%H:%M:%S')} start sent to "
                          + ", ".join(f"{a:016X}" for a in start_addrs), flush=True)
                start_sends -= 1
                start_at = time.monotonic() + 0.7
            if injected is not None and time.monotonic() >= next_inject:
                if next_inject == started + args.after:
                    print(f"{time.strftime('%H:%M:%S')} injecting TARGET at {args.inject_target}",
                          flush=True)
                relay.hear(injected)
                to_bridge(injected)
                next_inject = time.monotonic() + args.repeat
            for bundle in relay.flush():
                mari.send_frame(BROADCAST, bundle, next_proto=NEXT_PROTO_PRIVATE)
            now = time.monotonic()
            if now >= next_stats:
                next_stats = now + args.stats
                robots = " ".join(f"{src:016X}:{n}" for src, n in sorted(relay.heard.items()))
                ble = (f"  bridge out {bridge.frames_out} echoes {bridge.echoes}"
                       f" no-slot {bridge.no_slot}" if bridge_port else "")
                print(f"in {relay.frames_in}  bundles out {relay.bundles_out}{ble}  [{robots}]",
                      flush=True)
            time.sleep(args.interval)
    except KeyboardInterrupt:
        pass
    finally:
        close = getattr(mari, "close", None)
        if close:
            close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
