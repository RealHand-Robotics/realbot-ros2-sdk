"""Bridge the O30 HOP runtime to the RealHand ROS 2 hand topics."""

from __future__ import annotations

from collections.abc import Iterable
from math import isfinite

# O30 protocol joint order, also used by the RealHand Python SDK.
O30_JOINTS = (
    "thumb_rotation",
    "thumb_roll",
    "index_abd",
    "middle_abd",
    "ring_abd",
    "pinky_abd",
    "thumb_root1",
    "index_root1",
    "middle_root1",
    "ring_root1",
    "pinky_root1",
    "index_root2",
    "middle_root2",
    "ring_root2",
    "pinky_root2",
    "thumb_tip",
    "index_tip",
    "middle_tip",
    "ring_tip",
    "pinky_tip",
)

# ROS topic name -> O30 snapshot field, polling rate, active read.
SENSORS = {
    "angle": ("angles", "angles_hz", "get_angles"),
    "speed": ("measured_speeds", "speeds_hz", "get_speeds"),
    "temperature": ("temperatures", "temperature_hz", "get_temperatures"),
    "current": ("currents", "current_hz", "get_currents"),
    "fault": ("fault_statuses", "faults_hz", "get_faults"),
    "force_sensor": ("force", "force_hz", "get_force"),
}


def raw_values(values: Iterable[float]) -> tuple[int, ...]:
    """Convert exact ROS float64 counts to integer O30 command values."""
    vector = tuple(values)
    if len(vector) != len(O30_JOINTS):
        raise ValueError("O30 requires exactly 20 joint values")
    result = []
    for value in vector:
        if (
            type(value) not in (int, float)
            or not 0 <= value <= 255
            or value != int(value)
        ):
            raise ValueError("O30 joint values must be integers in 0..255")
        result.append(int(value))
    return tuple(result)


class O30Bridge:
    def __init__(self, side: str, interface_name: str, interface_type: str) -> None:
        from realhand import O30

        classic = interface_type == "socketcan-classic"
        self.hand = O30(
            side=side,
            interface_name=interface_name,
            interface_type="socketcan" if classic else interface_type,
            can_fd=not classic,
        )
        self.device = self.hand.device
        if self.hand.joint_names != O30_JOINTS:
            raise RuntimeError("O30 Python and ROS 2 joint order disagree")
        self.hand.open()

    def close(self) -> None:
        self.hand.close()

    def start_polling(
        self, intervals: dict[str, float], *, strict: bool
    ) -> dict[str, float]:
        from realhand.hand.o30 import PollingPlan, UnsupportedOperationError

        rates = {}
        normalized = {}
        for name, interval in intervals.items():
            name = "force_sensor" if name == "touch" else name
            if name not in SENSORS:
                if strict:
                    raise ValueError(f"O30 does not support polling {name}")
                continue
            if not isfinite(interval) or interval <= 0:
                raise ValueError(
                    f"poll interval for {name} must be finite and positive"
                )
            rates[SENSORS[name][1]] = 1 / interval
            normalized[name] = interval
        if "force_hz" in rates:
            try:
                connected = any(
                    sensor.fields for sensor in self.device.get_sensor_info().values()
                )
            except UnsupportedOperationError:
                if strict:
                    raise
                connected = False
            if not connected:
                if strict:
                    raise ValueError("O30 reports no supported fingertip sensors")
                rates.pop("force_hz")
                normalized.pop("force_sensor")
        if not rates:
            raise ValueError("O30 polling needs at least one supported sensor")
        self.device.start_polling(PollingPlan(**rates))
        return normalized

    def snapshot(self) -> dict[str, object]:
        source = self.device.get_snapshot()
        return {
            name: sample.to_dict()
            for name, (field, _, _) in SENSORS.items()
            if (sample := getattr(source, field)) is not None
        }

    def read(self, name: str, timeout_ms: float) -> dict[str, object]:
        if name not in SENSORS:
            raise ValueError(f"O30 does not support reading {name}")
        get = getattr(self.device, SENSORS[name][2])
        return get(timeout=timeout_ms / 1000).to_dict()

    def info(self) -> dict[str, object]:
        info = self.device.get_snapshot().device_info
        if info is None:
            info = self.device.get_device_info(timeout=1.0)
        return info.to_dict()

    def set_angles(self, values: Iterable[float]) -> None:
        self._await_ack(self.device.set_angles(raw_values(values)))

    def set_speeds(self, values: Iterable[float]) -> None:
        self._await_ack(self.device.set_speeds(raw_values(values)))

    def clear_faults(self) -> None:
        self._await_ack(self.device.clear_faults())

    @staticmethod
    def _await_ack(handle) -> None:
        from realhand.hand.o30 import CommandStage

        stage = handle.wait(timeout=1.0)
        if stage != CommandStage.ACKNOWLEDGED:
            detail = handle.error.message if handle.error is not None else stage.value
            raise RuntimeError(f"O30 command was not acknowledged: {detail}")
