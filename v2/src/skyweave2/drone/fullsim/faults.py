"""Provisional [X15] timed SIM_* writes on the simulation clock."""

from __future__ import annotations

import re
import struct
from dataclasses import dataclass, field

from skyweave2.drone.fullsim.model import known_sim_params
from skyweave2.drone.packets import MissionState

TRIGGER_STATES = {
    "prime": MissionState.PRIMED,
    "search": MissionState.SEARCH,
    "engaged": MissionState.ENGAGED,
    "commit": MissionState.TOUCH,
}
_FAULT_TEXT = re.compile(r"([^+:\s]+)(?:\+(-?[0-9]+))?:([^=:\s]+)=([^=:\s]+)(?::(-?[0-9]+))?")
_FLOAT32 = struct.Struct("<f")
_MAX_FLOAT32 = float.fromhex("0x1.fffffep127")


def wire_value(value: float) -> float:
    """Round to the value carried by a MAVLink parameter message."""
    return _FLOAT32.unpack(_FLOAT32.pack(value))[0]


@dataclass(frozen=True)
class Fault:
    trigger: str
    delay_ms: int
    name: str
    value: float
    hold_ms: int | None = None
    _text: str | None = field(default=None, init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        if not isinstance(self.trigger, str) or self.trigger not in TRIGGER_STATES:
            raise ValueError(
                f"unknown fault trigger {self.trigger!r}; use prime, search, engaged or commit"
            )
        if type(self.delay_ms) is not int or self.delay_ms < 0:
            raise ValueError("fault delay must be a nonnegative integer in milliseconds")
        if self.name == "SIM_RATE_HZ":
            raise ValueError("SIM_RATE_HZ belongs to the bridge (physics_hz)")
        if (
            not isinstance(self.name, str)
            or not self.name.startswith("SIM_")
            or self.name not in known_sim_params()
        ):
            raise ValueError(f"{self.name!r} is not a SIM_* parameter of ArduCopter 4.7.0")
        if type(self.value) not in (int, float) or not abs(self.value) <= _MAX_FLOAT32:
            raise ValueError("fault value must be a finite MAVLink float")
        if self.hold_ms is not None and (type(self.hold_ms) is not int or self.hold_ms <= 0):
            raise ValueError("fault hold must be a positive integer in milliseconds")

    def to_text(self) -> str:
        if self._text is not None:
            return self._text
        delay = f"+{self.delay_ms}" if self.delay_ms else ""
        hold = f":{self.hold_ms}" if self.hold_ms is not None else ""
        return f"{self.trigger}{delay}:{self.name}={self.value}{hold}"


def parse_fault(text: str) -> Fault:
    """Parse trigger[+delay_ms]:NAME=VALUE[:hold_ms]."""
    match = _FAULT_TEXT.fullmatch(text)
    if match is None:
        raise ValueError(f"expected trigger[+delay_ms]:NAME=VALUE[:hold_ms], got {text!r}")
    trigger, delay, name, raw_value, hold = match.groups()
    try:
        value = float(raw_value)
    except ValueError as exc:
        raise ValueError(f"fault value must be a finite number, got {raw_value!r}") from exc
    fault = Fault(trigger, int(delay or "0"), name, value, int(hold) if hold else None)
    object.__setattr__(fault, "_text", text)
    return fault


@dataclass
class FaultWrite:
    fault_index: int
    name: str
    value: float
    trigger_ms: int
    due_ms: int
    restore: bool = False
    sent_ms: int | None = None
    confirmed_ms: int | None = None
    attempts: int = 0
    error: str | None = None


class FaultScheduler:
    """Order writes by simulated deadline, breaking ties by input order."""

    def __init__(self, faults: tuple[Fault, ...]) -> None:
        self.faults = faults
        self._seen: set[MissionState] = set()
        self._pending: list[FaultWrite] = []
        self.writes: list[FaultWrite] = []

    def observe(self, state: MissionState, t_ms: int) -> None:
        if state in self._seen:
            return
        self._seen.add(state)
        for index, fault in enumerate(self.faults):
            if TRIGGER_STATES[fault.trigger] is state:
                self._pending.append(
                    FaultWrite(index, fault.name, fault.value, t_ms, t_ms + fault.delay_ms)
                )

    def due(self, t_ms: int) -> tuple[FaultWrite, ...]:
        return tuple(
            sorted(
                (write for write in self._pending if write.due_ms <= t_ms),
                key=lambda write: (write.due_ms, write.fault_index),
            )
        )

    def sent(self, write: FaultWrite, t_ms: int, launch_value: float) -> None:
        write.attempts += 1
        if write.sent_ms is not None:
            return
        write.sent_ms = t_ms
        self._record(write)
        hold = self.faults[write.fault_index].hold_ms
        if hold is not None and not write.restore:
            self._pending.append(
                FaultWrite(
                    write.fault_index,
                    write.name,
                    launch_value,
                    write.trigger_ms,
                    t_ms + hold,
                    restore=True,
                )
            )

    def confirmed(self, write: FaultWrite, t_ms: int) -> None:
        write.confirmed_ms = t_ms

    def skip(self, write: FaultWrite, reason: str) -> None:
        write.error = reason
        self._record(write)

    def _record(self, write: FaultWrite) -> None:
        self._pending.remove(write)
        self.writes.append(write)
