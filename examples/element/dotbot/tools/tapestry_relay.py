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

    def hear(self, frame: Frame) -> None:
        self.frames_in += 1
        self.heard[frame.src] = self.heard.get(frame.src, 0) + 1
        if frame.kind == KIND_GOSSIP:
            self.gossip[frame.src] = frame
        elif frame not in self.facts:
            self.facts.append(frame)

    def flush(self) -> list[bytes]:
        """The bundles to broadcast now; empties the queue."""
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
    ap.add_argument("--no-logs", action="store_true", help="do not print the robots' event logs")
    args = ap.parse_args()

    injected = None
    if args.inject_target:
        tx, ty = (float(v) for v in args.inject_target.split(","))
        injected = Frame(INJECTOR_ID, KIND_FACT,
                         fact_frame(INJECTOR_ID, tx, ty, epoch=random.getrandbits(16)))

    from marilib.model import EdgeEvent  # noqa: PLC0415 — needs marilib only when run

    relay = Relay()

    def on_event(event, data) -> None:
        if event != EdgeEvent.NODE_DATA:
            return
        payload = bytes(data.payload)
        frame = parse_uplink(int(data.header.source), payload)
        if frame is not None:
            relay.hear(frame)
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

    print(f"tapestry relay: {args.port or args.mqtt}, flush every {args.interval * 1000:.0f} ms")
    started = time.monotonic()
    next_stats = started + args.stats
    next_inject = started + args.after
    try:
        while True:
            mari.update()
            if injected is not None and time.monotonic() >= next_inject:
                if next_inject == started + args.after:
                    print(f"{time.strftime('%H:%M:%S')} injecting TARGET at {args.inject_target}",
                          flush=True)
                relay.facts.append(injected)
                next_inject = time.monotonic() + args.repeat
            for bundle in relay.flush():
                mari.send_frame(BROADCAST, bundle, next_proto=NEXT_PROTO_PRIVATE)
            now = time.monotonic()
            if now >= next_stats:
                next_stats = now + args.stats
                robots = " ".join(f"{src:016X}:{n}" for src, n in sorted(relay.heard.items()))
                print(f"in {relay.frames_in}  bundles out {relay.bundles_out}  [{robots}]",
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
