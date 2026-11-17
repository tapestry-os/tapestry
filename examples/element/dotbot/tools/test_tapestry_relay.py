"""Tests for tapestry_relay.py (no marilib needed).

GOLDEN is also checked by the C side: examples/element/dotbot/tests parses it
with transceiver_mari.c, so the relay and the robots agree byte for byte.
"""

import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).parent))

import pytest  # noqa: E402
from tapestry_relay import (  # noqa: E402
    BLE_SRC_TAG,
    BRIDGE_SLOTS,
    ECHO_WINDOW_S,
    FACT_FRAME,
    KIND_FACT,
    KIND_GOSSIP,
    MARI_MAX_PAYLOAD,
    PAYLOAD_TYPE,
    Bridge,
    Frame,
    Relay,
    fact_frame,
    log_event_text,
    make_bundles,
    parse_bridge_line,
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


def gossip(element_id: int, update_seq: int = 0) -> bytes:
    f = bytearray(48)
    f[0] = element_id
    f[33:37] = update_seq.to_bytes(4, "little")
    f[47] = 7
    return bytes(f)


def test_bridge_line_parses_gossip_beacon_and_fact():
    g = parse_bridge_line("R,G,-61," + gossip(2, 99).hex() + "\n")
    assert g == Frame(BLE_SRC_TAG | 0xB1E00002, KIND_GOSSIP, gossip(2, 99))
    beacon = parse_bridge_line("R,G,-70," + gossip(0xFF, 0xCAFEF00D).hex())
    assert beacon.src == BLE_SRC_TAG | 0xCAFEF00D            # keyed by its nonce
    fact = parse_bridge_line("R,F,-50," + fact_frame(3, 1.0, 2.0, epoch=1).hex())
    assert fact.kind == KIND_FACT and fact.src == BLE_SRC_TAG | 0xB1E00003


def test_bridge_line_rejects_noise():
    assert parse_bridge_line("# stats heard=3") is None
    assert parse_bridge_line("R,G,-61," + gossip(2).hex()[:-2]) is None   # short
    assert parse_bridge_line("R,F,-61," + gossip(2).hex()) is None         # wrong size
    assert parse_bridge_line("R,G,-61,zz" + gossip(2).hex()[2:]) is None
    assert parse_bridge_line("R,X,-61," + gossip(2).hex()) is None


def test_bridge_gives_each_dotbot_its_own_set():
    b = Bridge()
    a1 = b.command_for(Frame(ROBOT_A, KIND_GOSSIP, gossip(0, 1)), now=0.0)
    b1 = b.command_for(Frame(ROBOT_B, KIND_GOSSIP, gossip(1, 1)), now=0.0)
    a2 = b.command_for(Frame(ROBOT_A, KIND_GOSSIP, gossip(0, 2)), now=0.5)
    assert a1 == "A,0,G," + gossip(0, 1).hex() + "\n"
    assert b1.startswith("A,1,G,") and a2.startswith("A,0,G,")
    assert b.command_for(FACT_B, now=0.5).startswith("A,0,F,")


def test_bridge_reuses_a_quiet_set_but_never_a_live_one():
    b = Bridge()
    for i in range(BRIDGE_SLOTS):
        assert b.command_for(Frame(i, KIND_GOSSIP, gossip(i)), now=0.0) is not None
    late = Frame(99, KIND_GOSSIP, gossip(9))
    assert b.command_for(late, now=1.0) is None and b.no_slot == 1
    for i in range(1, BRIDGE_SLOTS):                       # all but robot 0 stay live
        b.command_for(Frame(i, KIND_GOSSIP, gossip(i, 2)), now=ECHO_WINDOW_S)
    assert b.command_for(late, now=ECHO_WINDOW_S + 0.5).startswith("A,0,G,")
    assert 0 not in b.slots                                # robot 0 lost its set


def test_bridge_drops_its_own_echoes_only():
    b = Bridge()
    sent = Frame(ROBOT_A, KIND_GOSSIP, gossip(0, 5))
    b.command_for(sent, now=0.0)
    heard_back = parse_bridge_line("R,G,-40," + sent.data.hex())
    assert b.is_echo(heard_back, now=0.2) and b.echoes == 1
    assert not b.is_echo(parse_bridge_line("R,G,-40," + gossip(1, 5).hex()), now=0.2)
    assert not b.is_echo(heard_back, now=ECHO_WINDOW_S + 1)   # forgotten


def test_ble_frames_reach_the_dotbots_in_a_bundle():
    relay = Relay()
    relay.hear(parse_bridge_line("R,G,-61," + gossip(2, 7).hex()))
    (bundle,) = relay.flush()
    assert bundle[2:8] == bytes([KIND_GOSSIP, 48]) + (0xB1E00002).to_bytes(4, "little")
    assert bundle[8:] == gossip(2, 7)
