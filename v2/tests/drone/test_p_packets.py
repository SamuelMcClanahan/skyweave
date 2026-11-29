"""P series: JSON wire v1 (DRONE_CONTRACTS_D0.md §1-§2, FROZEN).

The load-bearing assertions are the golden BYTES, not the round-trip:
encoding and decoding with the same module proves little on its own. Each
golden file in ``golden/`` pins the exact canonical datagram ([C5]) for one
packet kind, so any change to field names, key order, number formatting, or
enum spelling fails here even when a round-trip would still pass.

Regeneration is env-gated, mirroring the repo's golden policy: pinned bytes
change only with a recorded reason (a decision appended to contract §11).
"""

from __future__ import annotations

import json
import os
from pathlib import Path

import pytest

from skyweave2.drone import packets as P

GOLDEN = Path(__file__).resolve().parent / "golden"
REGENERATE = os.environ.get("SKYWEAVE_REGENERATE_DRONE_GOLDEN") == "1"

TRIAL = P.TrialEcho(
    trial_type=P.TrialType.TOUCH,
    v_max=2.5,
    alpha=0.4,
    beta=0.1,
    k=5,
    pass_budget=1,
    search_alt=10.0,
    d_s=5.0,
)

FIXTURES: dict[str, tuple[P.PacketKind, P.Packet]] = {
    "detection": (
        P.PacketKind.DETECTION,
        P.DetectionPacket(
            t_cap=123456,
            frame_seq=7,
            boxes=(
                P.Box(x=940.25, y=580.5, w=40.0, h=38.5, conf=0.91),
                P.Box(x=12.0, y=1100.0, w=6.5, h=6.0, conf=0.33),
            ),
        ),
    ),
    "detection_empty": (
        P.PacketKind.DETECTION,
        P.DetectionPacket(t_cap=123473, frame_seq=8, boxes=()),
    ),
    "track": (
        P.PacketKind.TRACK,
        P.TrackPacket(
            t_cap=123456,
            track_id=1_000_001,
            state=P.TrackState.CONFIRMED,
            u=960.125,
            v_px=599.75,
            du=-12.5,
            dv=3.0,
            w=40.0,
            h=38.5,
            hits=6,
            misses=0,
            age_frames=9,
        ),
    ),
    # [P2] with the additive line-of-sight fields (V-D10, E2a-4): a target up
    # and ahead (NED unit vector), moving right at 0.25 rad/s.
    "track_los": (
        P.PacketKind.TRACK,
        P.TrackPacket(
            t_cap=123456,
            track_id=1_000_001,
            state=P.TrackState.CONFIRMED,
            u=960.125,
            v_px=599.75,
            du=-12.5,
            dv=3.0,
            w=40.0,
            h=38.5,
            hits=6,
            misses=0,
            age_frames=9,
            los_n=0.8,
            los_e=0.0,
            los_d=-0.6,
            dlos_n=0.0,
            dlos_e=0.25,
            dlos_d=0.0,
        ),
    ),
    # [P2] as the companion's tracker sends it since V-D9 (E2a-5): the
    # track_los packet plus the additive width rate. w / dw = 2.5 s ([G2a]).
    "track_dw": (
        P.PacketKind.TRACK,
        P.TrackPacket(
            t_cap=123456,
            track_id=1_000_001,
            state=P.TrackState.CONFIRMED,
            u=960.125,
            v_px=599.75,
            du=-12.5,
            dv=3.0,
            w=40.0,
            h=38.5,
            hits=6,
            misses=0,
            age_frames=9,
            los_n=0.8,
            los_e=0.0,
            los_d=-0.6,
            dlos_n=0.0,
            dlos_e=0.25,
            dlos_d=0.0,
            dw=16.0,
        ),
    ),
    "mission_state": (
        P.PacketKind.MISSION_STATE,
        P.MissionStatePacket(
            t=124000,
            mission_state=P.MissionState.ENGAGED,
            engaged_track_id=1_000_001,
            trial=TRIAL,
            events=(
                P.Event(t=123990, name="cmd:approve_engage:accepted"),
                P.Event(t=123990, name="engaged:1000001"),
                P.Event(t=123990, name="transition:ACQUIRING->ENGAGED"),
            ),
        ),
    ),
    "mission_state_null_track": (
        P.PacketKind.MISSION_STATE,
        P.MissionStatePacket(
            t=100,
            mission_state=P.MissionState.PRIMED,
            engaged_track_id=None,
            trial=TRIAL,
            events=(),
        ),
    ),
    "fc_link_health": (
        P.PacketKind.FC_LINK_HEALTH,
        P.FcLinkHealthPacket(
            t=125000,
            attitude_age_ms=14,
            fc_link_up=True,
            rc_seen=True,
            gate_state=P.GateState.LOCKED,
            last_setpoint_t=None,
        ),
    ),
    "command_prime": (
        P.PacketKind.COMMAND,
        P.CommandPacket(
            cmd_id="ui-0001",
            token="fixture-token-not-a-secret",
            command=P.CommandName.PRIME,
            params=P.PrimeParams(trial_type=P.TrialType.TOUCH).to_obj(),
        ),
    ),
    # [C5]: non-ASCII and a quote on the path that really carries foreign
    # text (an unknown params key), so the ASCII-escape rule is exercised.
    "command_prime_foreign": (
        P.PacketKind.COMMAND,
        P.CommandPacket(
            cmd_id="ui-0003",
            token="fixture-token-not-a-secret",
            command=P.CommandName.PRIME,
            params={**P.PrimeParams().to_obj(), "note": 'caf\u00e9 "x"'},
        ),
    ),
    "command_abort": (
        P.PacketKind.COMMAND,
        P.CommandPacket(
            cmd_id="ui-0002",
            token="fixture-token-not-a-secret",
            command=P.CommandName.ABORT,
        ),
    ),
    # [P5] approve params (E1-D12): the approve names the candidate it means.
    "command_approve": (
        P.PacketKind.COMMAND,
        P.CommandPacket(
            cmd_id="ui-0004",
            token="fixture-token-not-a-secret",
            command=P.CommandName.APPROVE_ENGAGE,
            params={"track_id": 1_000_001},
        ),
    ),
    "ack": (
        P.PacketKind.ACK,
        P.AckPacket(cmd_id="ui-0001", result=P.AckResult.ACCEPTED),
    ),
}


def _golden_bytes(name: str, data: bytes) -> bytes:
    path = GOLDEN / f"{name}.json"
    if REGENERATE:
        GOLDEN.mkdir(exist_ok=True)
        path.write_bytes(data)
    return path.read_bytes()


@pytest.mark.parametrize("name", sorted(FIXTURES))
def test_p_golden_bytes_and_round_trip(name: str) -> None:
    """[C5], [P1]-[P5]: canonical bytes are pinned; decode(golden) is the
    fixture packet; re-encoding the decoded packet reproduces the bytes."""
    kind, packet = FIXTURES[name]
    data = P.encode(packet)
    golden = _golden_bytes(name, data)
    assert data == golden
    decoded = P.decode(kind, golden)
    assert decoded == packet
    assert P.encode(decoded) == golden


def test_p_golden_set_is_complete() -> None:
    """[P1]-[P5], [C5]: every packet kind of contract §2 has at least one
    golden fixture, and no stale golden file lingers without a fixture."""
    kinds = {kind for kind, _ in FIXTURES.values()}
    assert kinds == set(P.PacketKind)
    on_disk = {p.stem for p in GOLDEN.glob("*.json")}
    assert on_disk == set(FIXTURES)


def test_p_canonical_form_is_ascii_sorted_compact() -> None:
    """[C5]: ASCII, sorted keys at every level, no whitespace outside strings
    (checked on the golden bytes); non-ASCII is escaped, not written raw."""

    def keys_sorted(node: object) -> bool:
        if isinstance(node, dict):
            return list(node) == sorted(node) and all(keys_sorted(v) for v in node.values())
        if isinstance(node, list):
            return all(keys_sorted(v) for v in node)
        return True

    for name in FIXTURES:
        raw = (GOLDEN / f"{name}.json").read_bytes()
        raw.decode("ascii")
        assert b"\n" not in raw and b", " not in raw and b": " not in raw
        assert keys_sorted(json.loads(raw))
    foreign = (GOLDEN / "command_prime_foreign.json").read_bytes()
    assert b"\\u00e9" in foreign and b'\\"x\\"' in foreign


def test_p_enum_values_are_contract_tables() -> None:
    """[C6], §2: every enum spelling, pinned against the contract tables."""
    assert {m.value for m in P.TrackState} == {"tentative", "confirmed", "coasting"}
    assert [m.value for m in P.MissionState] == [
        "PRIMED", "LAUNCH", "SEARCH", "ACQUIRING", "ENGAGED", "COASTING", "TOUCH",
        "COMPLETE", "MISS", "LOST", "RETURN", "LAND", "ABORT",
    ]  # fmt: skip
    assert {m.value for m in P.TrialType} == {"standoff", "touch"}
    assert {m.value for m in P.GateState} == {"locked", "enabled"}
    assert {m.value for m in P.CommandName} == {
        "prime", "approve_engage", "mark_complete", "abort",
    }  # fmt: skip
    assert {m.value for m in P.AckResult} == {
        "accepted", "rejected_state", "rejected_auth", "rejected_params",
        "rejected_malformed", "rejected_duplicate_id",
    }  # fmt: skip


def _obj(name: str) -> dict:
    return json.loads((GOLDEN / f"{name}.json").read_bytes())


def _decode_obj(kind: P.PacketKind, obj: dict) -> P.Packet:
    return P.decode(kind, json.dumps(obj).encode())


def test_p_unknown_fields_are_ignored_at_every_level() -> None:
    """[C7]: receivers ignore unknown fields, top level and nested."""
    obj = _obj("detection")
    obj["future_field"] = {"anything": [1, 2]}
    obj["boxes"][0]["class_id"] = 3
    assert _decode_obj(P.PacketKind.DETECTION, obj) == FIXTURES["detection"][1]
    obj = _obj("mission_state")
    obj["trial"]["new_param"] = 1.0
    obj["events"][0]["detail"] = "x"
    assert _decode_obj(P.PacketKind.MISSION_STATE, obj) == FIXTURES["mission_state"][1]


@pytest.mark.parametrize("bad_v", [2, 0, "1", 1.0, True, None])
def test_p_version_other_than_1_is_rejected(bad_v: object) -> None:
    """[C7]: a packet whose v is not the integer 1 is rejected, never coerced."""
    obj = _obj("track")
    obj["v"] = bad_v
    with pytest.raises(P.PacketError):
        _decode_obj(P.PacketKind.TRACK, obj)


def test_p_version_2_raises_unsupported_version() -> None:
    """[C7]: a breaking change bumps v; this receiver names it as such."""
    obj = _obj("ack")
    obj["v"] = 2
    with pytest.raises(P.UnsupportedVersion):
        _decode_obj(P.PacketKind.ACK, obj)


def test_p_missing_v_is_rejected() -> None:
    """[C7]: a packet without its version field is rejected."""
    obj = _obj("ack")
    del obj["v"]
    with pytest.raises(P.PacketError):
        _decode_obj(P.PacketKind.ACK, obj)


@pytest.mark.parametrize(
    ("name", "kind", "path", "value"),
    [
        # [C6] int fields take only JSON integers.
        ("detection", P.PacketKind.DETECTION, ("t_cap",), 123456.0),
        ("detection", P.PacketKind.DETECTION, ("frame_seq",), True),
        ("track", P.PacketKind.TRACK, ("hits",), "6"),
        # [C6] float fields take numbers, never booleans or strings.
        ("track", P.PacketKind.TRACK, ("u",), True),
        ("detection", P.PacketKind.DETECTION, ("boxes", 0, "conf"), "0.9"),
        # [C6] bool fields take only true/false.
        ("fc_link_health", P.PacketKind.FC_LINK_HEALTH, ("fc_link_up",), 1),
        # [C6] enum fields take only the listed values.
        ("track", P.PacketKind.TRACK, ("state",), "deleted"),
        ("mission_state", P.PacketKind.MISSION_STATE, ("mission_state",), "IDLE"),
        ("fc_link_health", P.PacketKind.FC_LINK_HEALTH, ("gate_state",), "open"),
        ("command_abort", P.PacketKind.COMMAND, ("command",), "set_velocity"),
        ("ack", P.PacketKind.ACK, ("result",), "ok"),
        # ranges
        ("detection", P.PacketKind.DETECTION, ("boxes", 0, "conf"), 1.5),
        ("detection", P.PacketKind.DETECTION, ("boxes", 0, "w"), 0.0),
        ("detection", P.PacketKind.DETECTION, ("t_cap",), -1),
        ("track", P.PacketKind.TRACK, ("track_id",), 0),
        ("track", P.PacketKind.TRACK, ("age_frames",), 0),
        ("track", P.PacketKind.TRACK, ("h",), -2.0),
        # [P2] line of sight (V-D10): floats, and a unit vector
        ("track_los", P.PacketKind.TRACK, ("los_n",), True),
        ("track_los", P.PacketKind.TRACK, ("dlos_e",), "0.25"),
        ("track_los", P.PacketKind.TRACK, ("los_d",), None),
        ("track_los", P.PacketKind.TRACK, ("los_n",), 0.9),
        ("track_los", P.PacketKind.TRACK, ("los_d",), 0.0),
        ("mission_state", P.PacketKind.MISSION_STATE, ("trial", "alpha"), 0.0),
        ("mission_state", P.PacketKind.MISSION_STATE, ("trial", "beta"), 0.6),
        ("mission_state", P.PacketKind.MISSION_STATE, ("engaged_track_id",), 0),
        ("mission_state", P.PacketKind.MISSION_STATE, ("events", 0, "name"), ""),
        ("fc_link_health", P.PacketKind.FC_LINK_HEALTH, ("attitude_age_ms",), -5),
        ("command_abort", P.PacketKind.COMMAND, ("cmd_id",), "has space"),
        ("command_abort", P.PacketKind.COMMAND, ("cmd_id",), "x" * 65),
        ("command_abort", P.PacketKind.COMMAND, ("token",), ""),
        # regex anchoring: a trailing newline is outside the charset
        ("command_abort", P.PacketKind.COMMAND, ("cmd_id",), "ui-0001\n"),
        ("command_abort", P.PacketKind.COMMAND, ("cmd_id",), "x" * 64 + "\n"),
        ("ack", P.PacketKind.ACK, ("cmd_id",), "a\n"),
        # [P5] token: printable ASCII only, 1-256 chars
        ("command_abort", P.PacketKind.COMMAND, ("token",), "caf\u00e9"),
        ("command_abort", P.PacketKind.COMMAND, ("token",), "a b"),
        ("command_abort", P.PacketKind.COMMAND, ("token",), "a\n"),
        ("command_abort", P.PacketKind.COMMAND, ("token",), "\ud800"),
        ("command_abort", P.PacketKind.COMMAND, ("token",), "x" * 257),
    ],
)
def test_p_type_and_range_violations_are_rejected(
    name: str, kind: P.PacketKind, path: tuple, value: object
) -> None:
    """[C6], [C7], [P1]-[P5]: wrong type or out-of-range value rejects the packet."""
    obj = _obj(name)
    node = obj
    for key in path[:-1]:
        node = node[key]
    node[path[-1]] = value
    with pytest.raises(P.PacketError):
        _decode_obj(kind, obj)


@pytest.mark.parametrize(
    ("name", "kind", "field"),
    [
        ("detection", P.PacketKind.DETECTION, "boxes"),
        ("track", P.PacketKind.TRACK, "misses"),
        ("track_los", P.PacketKind.TRACK, "los_e"),  # V-D10: all six or none
        ("track_los", P.PacketKind.TRACK, "dlos_d"),
        ("mission_state", P.PacketKind.MISSION_STATE, "engaged_track_id"),
        ("mission_state", P.PacketKind.MISSION_STATE, "trial"),
        ("fc_link_health", P.PacketKind.FC_LINK_HEALTH, "last_setpoint_t"),
        ("command_prime", P.PacketKind.COMMAND, "params"),
        ("ack", P.PacketKind.ACK, "result"),
    ],
)
def test_p_missing_required_field_is_rejected(name: str, kind: P.PacketKind, field: str) -> None:
    """[C7]: required fields (nullable ones included) must be present."""
    obj = _obj(name)
    del obj[field]
    with pytest.raises(P.PacketError):
        _decode_obj(kind, obj)


def test_p_token_charset_boundary() -> None:
    """[P5]: the longest all-printable token decodes."""
    obj = _obj("command_abort")
    obj["token"] = "!" * 128 + "~" * 128
    assert _decode_obj(P.PacketKind.COMMAND, obj).token == obj["token"]


@pytest.mark.parametrize(
    ("label", "raw"),
    [
        ("deep_nesting", b"[" * 100_000 + b"]" * 100_000),
        (
            "int_past_digit_limit",
            b'{"v":1,"cmd_id":"a","result":"accepted","x":' + b"9" * 5000 + b"}",
        ),
        ("float_field_overflow", b'{"v":1,"cmd_id":"a","result":"accepted"}'),
        ("real_overflows_to_inf", b'{"v":1,"cmd_id":"a","result":"accepted","x":1e400}'),
    ],
)
def test_p_decode_leaks_non_packeterror(label: str, raw: bytes) -> None:
    """Finding decode-leaks-non-packeterror, [C7], [P5b]: every undecodable
    datagram leaves decode as PacketError, never RecursionError/ValueError/
    OverflowError, so a receive loop catching PacketError survives it."""
    if label == "float_field_overflow":
        raw = (GOLDEN / "track.json").read_bytes().replace(b'"du":-12.5', b'"du":' + b"9" * 400)
        kind = P.PacketKind.TRACK
    else:
        kind = P.PacketKind.ACK
    with pytest.raises(P.PacketError):
        P.decode(kind, raw)


def test_p_nonfinite_in_params_rejected() -> None:
    """Finding nonfinite-in-params-crashes-recorder, [C5]: a real that
    overflows to infinity anywhere (even an unknown params key) is rejected,
    so nothing undecodable can reach the recorder."""
    raw = (
        (GOLDEN / "command_prime.json")
        .read_bytes()
        .replace(b'"alpha":0.4', b'"alpha":0.4,"zz":1e999')
    )
    with pytest.raises(P.PacketError):
        P.decode(P.PacketKind.COMMAND, raw)
    assert P.salvage_cmd_id(raw) == "ui-0001"


def test_p_float_fields_accept_json_integers() -> None:
    """[C6]: a C sender may write 940 for 940.0; the value is the same."""
    obj = _obj("detection")
    obj["boxes"][0]["w"] = 40
    pkt = _decode_obj(P.PacketKind.DETECTION, obj)
    assert pkt == FIXTURES["detection"][1]
    assert isinstance(pkt.boxes[0].w, float)


def test_p_non_finite_numbers_are_rejected_both_ways() -> None:
    """[C5]: no NaN or Infinity on the wire, in either direction."""
    raw = (GOLDEN / "track.json").read_bytes().replace(b'"du":-12.5', b'"du":NaN')
    with pytest.raises(P.PacketError):
        P.decode(P.PacketKind.TRACK, raw)
    inf_box = P.Box(x=float("inf"), y=0.0, w=1.0, h=1.0, conf=1.0)
    with pytest.raises(P.PacketError):
        P.encode(P.DetectionPacket(t_cap=1, frame_seq=1, boxes=(inf_box,)))


def test_p_datagram_size_ceiling() -> None:
    """[C9]: the encoder refuses, and the decoder rejects, > 65507 B."""
    boxes = tuple(P.Box(x=1.0, y=1.0, w=1.0, h=1.0, conf=0.5) for _ in range(2000))
    with pytest.raises(P.PacketError):
        P.encode(P.DetectionPacket(t_cap=1, frame_seq=1, boxes=boxes))
    with pytest.raises(P.PacketError):
        P.decode(P.PacketKind.ACK, b" " * (P.MAX_DATAGRAM_BYTES + 1))


def test_p_not_json_is_rejected() -> None:
    """[C5], [C7]: bad UTF-8, broken JSON, and a non-object top level are
    rejected as PacketError."""
    for raw in (b"\xff\xfe", b"{", b"[]", b"null"):
        with pytest.raises(P.PacketError):
            P.decode(P.PacketKind.ACK, raw)


def test_p_prime_requires_params_and_other_commands_ignore_them() -> None:
    """[P5]: params is required for prime and ignored for mark_complete and
    abort (approve_engage keeps its optional params since E1-D12; see the
    approve tests below)."""
    obj = _obj("command_abort")
    obj["command"] = "prime"
    with pytest.raises(P.PacketError):
        _decode_obj(P.PacketKind.COMMAND, obj)
    obj = _obj("command_abort")
    obj["params"] = {"v_max": 99}
    assert _decode_obj(P.PacketKind.COMMAND, obj) == FIXTURES["command_abort"][1]
    obj["command"] = "mark_complete"
    assert _decode_obj(P.PacketKind.COMMAND, obj).params is None


def test_p5_approve_params_are_optional_and_old_approves_still_decode() -> None:
    """[P5] approve params, [C7], E1-D12 (additive in wire v1): an approve with
    no params (every v1 sender before E1-D12, and the radio approve [F7])
    decodes with params None and re-encodes to the same bytes without a params
    key; an approve with empty params decodes too; an unknown key beside
    ``track_id`` is kept for the mission to ignore. ``params`` itself is an
    object field: any other JSON type is rejected by the decoder ([C7])."""
    old = _obj("command_approve")
    del old["params"]
    pkt = _decode_obj(P.PacketKind.COMMAND, old)
    assert pkt == P.CommandPacket(
        cmd_id="ui-0004", token="fixture-token-not-a-secret", command=P.CommandName.APPROVE_ENGAGE
    )
    assert json.loads(P.encode(pkt)) == old
    assert P.ApproveParams.from_obj(pkt.params) == P.ApproveParams(track_id=None)

    empty = {**old, "params": {}}
    pkt = _decode_obj(P.PacketKind.COMMAND, empty)
    assert pkt.params == {}
    assert P.ApproveParams.from_obj(pkt.params) == P.ApproveParams(track_id=None)

    extra = {**old, "params": {"track_id": 1_000_001, "seen_at": 123}}
    pkt = _decode_obj(P.PacketKind.COMMAND, extra)
    assert P.ApproveParams.from_obj(pkt.params) == P.ApproveParams(track_id=1_000_001)

    for not_an_object in (None, 7, "7", [7], True):
        with pytest.raises(P.PacketError):
            _decode_obj(P.PacketKind.COMMAND, {**old, "params": not_an_object})


@pytest.mark.parametrize(
    "bad",
    [7.0, 1e3, True, False, "7", None, [7], {"id": 7}, 2**53, -(2**53)],
    ids=repr,
)
def test_p5_approve_track_id_of_the_wrong_type_decodes_then_fails_validation(bad: object) -> None:
    """[P5] approve params, [C6], [M5], E1-D12: a ``track_id`` that is not an
    int (a real, a bool, a string, null, a container, or an integer outside
    the JSON-safe range) still decodes as a command packet, so the mission can
    ack it rejected_params under its cmd_id; the approve-params parser then
    refuses it with InvalidParams and never coerces (7.0 is not 7)."""
    obj = _obj("command_approve")
    obj["params"]["track_id"] = bad
    pkt = _decode_obj(P.PacketKind.COMMAND, obj)
    assert isinstance(pkt, P.CommandPacket) and pkt.command is P.CommandName.APPROVE_ENGAGE
    with pytest.raises(P.InvalidParams):
        P.ApproveParams.from_obj(pkt.params)


def test_p5_approve_track_id_takes_any_json_safe_int() -> None:
    """[P5] approve params, [C6]: the field is an int with no range of its own;
    the largest JSON-safe integer parses, and so does an id no track can have
    (0, negative), which [M8] then refuses as not the candidate."""
    for track_id in (1, P.JSON_SAFE_INT, 0, -3):
        assert P.ApproveParams.from_obj({"track_id": track_id}).track_id == track_id


def test_p_salvage_cmd_id_from_malformed_command() -> None:
    """[P5b]: an undecodable command is acked rejected_malformed when its
    cmd_id is readable, so the sender learns the outcome."""
    obj = _obj("command_abort")
    obj["command"] = "fly_somewhere"
    raw = json.dumps(obj).encode()
    with pytest.raises(P.PacketError):
        P.decode(P.PacketKind.COMMAND, raw)
    assert P.salvage_cmd_id(raw) == "ui-0002"
    assert P.salvage_cmd_id(b"not json") is None
    assert P.salvage_cmd_id(b'{"cmd_id": "bad id"}') is None
    assert P.salvage_cmd_id(b'{"cmd_id": "ui-0002\\n"}') is None
    assert P.salvage_cmd_id(b"[" * 100_000) is None


def test_p_prime_params_defaults_are_contract_section_9() -> None:
    """[P5] with contract §9: the form defaults are the Provisional table."""
    p = P.PrimeParams()
    assert p.to_obj() == {
        "trial_type": "standoff",
        "v_max": 2.5,
        "alpha": 0.4,
        "beta": 0.1,
        "k": 5,
        "pass_budget": 1,
        "search_alt": 10.0,
        "d_s": 5.0,
        "target_width_m": 1.0,
        "engage_preauthorized": False,
        "flight_time_cap_s": 180.0,
        "battery_floor_pct": 30.0,
        "geofence_radius_m": 60.0,
    }
    assert P.PrimeParams.from_obj(p.to_obj()) == p


@pytest.mark.parametrize(
    ("field", "bad"),
    [
        ("trial_type", "chase"),
        ("v_max", 0.0),
        ("alpha", 1.01),
        ("beta", 0.0),
        ("k", 0),
        ("k", 5.0),
        ("pass_budget", 2),
        ("search_alt", 0.0),
        ("search_alt", 120.5),
        ("d_s", -1.0),
        ("target_width_m", 0.0),
        ("engage_preauthorized", 1),
        ("flight_time_cap_s", 0.0),
        ("battery_floor_pct", 100.5),
        ("geofence_radius_m", 0.0),
    ],
)
def test_p_prime_params_out_of_range_rejected(field: str, bad: object) -> None:
    """[P5]: an invalid set raises InvalidParams (acked rejected_params)."""
    obj = P.PrimeParams().to_obj()
    obj[field] = bad
    with pytest.raises(P.InvalidParams):
        P.PrimeParams.from_obj(obj)


def test_p_prime_params_missing_field_rejected() -> None:
    """[P5]: a prime missing any param is rejected_params, never defaulted."""
    obj = P.PrimeParams().to_obj()
    del obj["geofence_radius_m"]
    with pytest.raises(P.InvalidParams):
        P.PrimeParams.from_obj(obj)


def test_p_v_max_hard_limit_discriminates() -> None:
    """[P5] load-bearing constant (doctrine rule 4): exactly v_max_hard passes,
    the next representable value above it fails."""
    import math

    obj = P.PrimeParams().to_obj()
    obj["v_max"] = P.V_MAX_HARD_MPS
    assert P.PrimeParams.from_obj(obj).v_max == 5.0
    obj["v_max"] = math.nextafter(P.V_MAX_HARD_MPS, math.inf)
    with pytest.raises(P.InvalidParams):
        P.PrimeParams.from_obj(obj)


def test_p_trial_echo_matches_prime() -> None:
    """[P3]: the echo carries exactly the eight trial fields of the prime."""
    echo = P.PrimeParams(trial_type=P.TrialType.STANDOFF, d_s=7.0).echo()
    assert echo == P.TrialEcho(
        trial_type=P.TrialType.STANDOFF,
        v_max=2.5,
        alpha=0.4,
        beta=0.1,
        k=5,
        pass_budget=1,
        search_alt=10.0,
        d_s=7.0,
    )


def test_p2_vd10_los_fields_are_additive_all_or_none() -> None:
    """[P2], [C7], V-D10: the line-of-sight fields are additive in wire v1. The
    track golden made before them still decodes, to a packet with no line of
    sight, and re-encodes to the same bytes. The new golden differs from it
    by exactly the six fields. A packet object with five of the six is
    refused by the encoder."""
    old = P.decode(P.PacketKind.TRACK, (GOLDEN / "track.json").read_bytes())
    assert isinstance(old, P.TrackPacket)
    assert old.los is None and old.dlos is None
    assert P.encode(old) == (GOLDEN / "track.json").read_bytes()
    new = _obj("track_los")
    assert set(new) - set(_obj("track")) == set(P.LOS_FIELDS)
    assert {k: v for k, v in new.items() if k not in P.LOS_FIELDS} == _obj("track")
    pkt = P.decode(P.PacketKind.TRACK, (GOLDEN / "track_los.json").read_bytes())
    assert isinstance(pkt, P.TrackPacket)
    assert pkt.los == (0.8, 0.0, -0.6) and pkt.dlos == (0.0, 0.25, 0.0)
    partial = P.TrackPacket(**{**FIXTURES["track_los"][1].__dict__, "dlos_d": None})
    with pytest.raises(ValueError):
        P.encode(partial)


def test_p2c_vd9_dw_is_additive_and_stands_alone() -> None:
    """[P2], [P2c], [C7], V-D9 (finding E2a5-F1): the width rate ``dw`` is one
    additive field in wire v1. Both track goldens made before it still
    decode, to packets with no ``dw``, and re-encode to the same bytes. The
    new golden differs from ``track_los`` by exactly that field. ``dw`` has
    no all-or-none rule: on the oldest golden it decodes without the ``los``
    fields, and that packet encodes to the old bytes plus the field. Its
    value may be negative (a shrinking box) or 0. A ``dw`` that is not a
    finite JSON number rejects the packet."""
    for name in ("track", "track_los"):
        raw = (GOLDEN / f"{name}.json").read_bytes()
        old = P.decode(P.PacketKind.TRACK, raw)
        assert isinstance(old, P.TrackPacket) and old.dw is None
        assert P.encode(old) == raw
    new = _obj("track_dw")
    assert set(new) - set(_obj("track_los")) == {"dw"}
    assert {k: v for k, v in new.items() if k != "dw"} == _obj("track_los")
    pkt = P.decode(P.PacketKind.TRACK, (GOLDEN / "track_dw.json").read_bytes())
    assert isinstance(pkt, P.TrackPacket)
    assert pkt.dw == 16.0 and pkt.los == (0.8, 0.0, -0.6)

    for dw in (-7.5, 0, 16.0):
        alone = _decode_obj(P.PacketKind.TRACK, {**_obj("track"), "dw": dw})
        assert isinstance(alone, P.TrackPacket)
        assert alone.dw == dw and type(alone.dw) is float and alone.los is None
        assert json.loads(P.encode(alone)) == {**_obj("track"), "dw": float(dw)}
    for bad in ("16", True, None, [16.0]):
        with pytest.raises(P.PacketError):
            _decode_obj(P.PacketKind.TRACK, {**_obj("track"), "dw": bad})
    raw_nan = (GOLDEN / "track_dw.json").read_bytes().replace(b'"dw":16.0', b'"dw":NaN')
    with pytest.raises(P.PacketError):
        P.decode(P.PacketKind.TRACK, raw_nan)
