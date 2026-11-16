"""Tests for tapestry_relay.py (no marilib needed).

GOLDEN is also checked by the C side: examples/element/dotbot/tests parses it
with transceiver_mari.c, so the relay and the robots agree byte for byte.
"""

import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).parent))

import pytest  # noqa: E402
from tapestry_relay import (  # noqa: E402
    FACT_FRAME,
    KIND_FACT,
    KIND_GOSSIP,
    MARI_MAX_PAYLOAD,
    PAYLOAD_TYPE,
    Frame,
    Relay,
    fact_frame,
    log_event_text,
    make_bundles,
    parse_uplink,
)

ROBOT_A = 0xAFAA808B9905E774
ROBOT_B = 0x1122334455667788
GOSSIP_A = Frame(ROBOT_A, KIND_GOSSIP, bytes(range(48)))
FACT_B = Frame(ROBOT_B, KIND_FACT, bytes(range(0xA0, 0xA0 + 53)))

GOLDEN = bytes.fromhex(
    "5442"                                    # 0x54 'B'
    "4730" "74e70599" + bytes(range(48)).hex()     # 'G', 48 B, src low 32 of A
    + "4635" "88776655" + bytes(range(0xA0, 0xA0 + 53)).hex()   # 'F', 53 B, src of B
)


def test_golden_bundle():
    assert make_bundles([GOSSIP_A, FACT_B]) == [GOLDEN]


def test_parse_uplink_takes_tapestry_frames_only():
    assert parse_uplink(ROBOT_A, bytes([PAYLOAD_TYPE, KIND_GOSSIP]) + GOSSIP_A.data) == GOSSIP_A
    assert parse_uplink(ROBOT_A, bytes([0x06]) + bytes(42)) is None          # DotBot advertisement
    assert parse_uplink(ROBOT_A, bytes([PAYLOAD_TYPE, ord("B"), 1])) is None  # a bundle is not an uplink
    assert parse_uplink(ROBOT_A, bytes([PAYLOAD_TYPE, KIND_GOSSIP])) is None  # empty frame


def test_four_robots_gossip_fit_one_bundle():
    frames = [Frame(i, KIND_GOSSIP, bytes(48)) for i in range(4)]
    bundles = make_bundles(frames)
    assert len(bundles) == 1
    assert len(bundles[0]) <= MARI_MAX_PAYLOAD


def test_overflow_starts_a_new_bundle_in_order():
    frames = [Frame(i, KIND_GOSSIP, bytes([i]) * 48) for i in range(6)]
    bundles = make_bundles(frames)
    assert len(bundles) == 2
    assert all(len(b) <= MARI_MAX_PAYLOAD for b in bundles)
    # every frame present once, in order
    seen = []
    for b in bundles:
        pos = 2
        while pos < len(b):
            seen.append(b[pos + 6])   # first data byte = robot index
            pos += 6 + b[pos + 1]
    assert seen == list(range(6))


def test_frame_too_big_for_any_bundle_is_refused():
    with pytest.raises(ValueError):
        make_bundles([Frame(1, KIND_FACT, bytes(MARI_MAX_PAYLOAD))])


def test_relay_keeps_newest_gossip_per_robot_and_every_distinct_fact():
    relay = Relay()
    relay.hear(Frame(ROBOT_A, KIND_GOSSIP, b"old" + bytes(45)))
    relay.hear(Frame(ROBOT_A, KIND_GOSSIP, b"new" + bytes(45)))
    relay.hear(FACT_B)
    relay.hear(FACT_B)                                   # a repeat in the same window
    relay.hear(Frame(ROBOT_B, KIND_FACT, bytes(53)))     # a different fact
    (bundle,) = relay.flush()
    assert b"old" not in bundle and b"new" in bundle
    assert bundle.count(FACT_B.data) == 1
    assert relay.frames_in == 5
    assert relay.flush() == []                            # flushed empty


def test_injected_fact_frame_matches_the_wire_struct():
    f = fact_frame(30, 42.5, 61.0, epoch=0xBEEF)
    assert len(f) == 53 == FACT_FRAME.size          # sizeof(tapestry_fact_frame_t)
    v = FACT_FRAME.unpack(f)
    sender, count, digest = v[0:3]
    r0 = v[3:13]
    assert (sender, count, digest) == (30, 1, 0)
    assert r0[0:5] == (1, 30, 0xBEEF, 0, 0x0E)       # TARGET, origin, epoch, seq, IMMUTABLE|PRIO(3)
    assert r0[6:9] == (42.5, 61.0, 0.0)
    assert v[13:23] == (0, 0, 0, 0, 0, 0, 0.0, 0.0, 0.0, 0)   # second record unused
    assert v[23] == 7                                 # TAPESTRY_WIRE_VERSION


def test_log_event_text():
    payload = bytes([0x89]) + (1234).to_bytes(4, "little") + bytes([5]) + b"hello"
    assert log_event_text(payload) == "hello"
    assert log_event_text(bytes([0x06]) + bytes(42)) is None
