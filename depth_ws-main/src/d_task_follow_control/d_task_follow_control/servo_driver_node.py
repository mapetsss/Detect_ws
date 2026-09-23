#!/usr/bin/env python3

from pathlib import Path
from typing import Callable, Mapping, Optional

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


def resolve_ch341_i2c_bus(
    preferred_bus: int,
    adapter_names: Optional[Mapping[int, str]] = None,
) -> int:
    """Return the current CH341 bus, allowing for USB re-enumeration."""
    if adapter_names is None:
        discovered = {}
        for device in Path("/sys/class/i2c-dev").glob("i2c-*"):
            try:
                bus = int(device.name.removeprefix("i2c-"))
                discovered[bus] = (device / "name").read_text().strip()
            except (OSError, ValueError):
                continue
        adapter_names = discovered

    if "CH341" in adapter_names.get(preferred_bus, "").upper():
        return preferred_bus

    candidates = sorted(
        bus for bus, name in adapter_names.items()
        if "CH341" in name.upper()
    )
    return candidates[0] if len(candidates) == 1 else preferred_bus


class SingleServoHardware:
    """Small hardware adapter for one PCA9685 servo channel."""

    def __init__(
        self,
        i2c_bus: int,
        channel: int,
        frequency_hz: int,
        min_pulse_us: int,
        max_pulse_us: int,
        i2c_factory: Optional[Callable[[int], object]] = None,
        kit_factory: Optional[Callable[..., object]] = None,
        auto_discover_ch341: bool = False,
        bus_resolver: Callable[[int], int] = resolve_ch341_i2c_bus,
    ) -> None:
        if not 0 <= channel < 16:
            raise ValueError(f"channel must be in [0, 15], got {channel}")
        if min_pulse_us >= max_pulse_us:
            raise ValueError("min_pulse_us must be less than max_pulse_us")

        if i2c_factory is None or kit_factory is None:
            try:
                from adafruit_extended_bus import ExtendedI2C
                from adafruit_servokit import ServoKit
            except ImportError as exc:
                raise RuntimeError(
                    "missing adafruit-circuitpython-servokit or "
                    "adafruit-extended-bus"
                ) from exc
            i2c_factory = i2c_factory or ExtendedI2C
            kit_factory = kit_factory or ServoKit

        self._configured_i2c_bus = i2c_bus
        self._channel = channel
        self._frequency_hz = frequency_hz
        self._min_pulse_us = min_pulse_us
        self._max_pulse_us = max_pulse_us
        self._i2c_factory = i2c_factory
        self._kit_factory = kit_factory
        self._auto_discover_ch341 = auto_discover_ch341
        self._bus_resolver = bus_resolver
        self._i2c = None
        self._kit = None
        self._active_i2c_bus = i2c_bus
        self.reconnect()

    @property
    def active_i2c_bus(self) -> int:
        return self._active_i2c_bus

    def reconnect(self) -> int:
        old_i2c = self._i2c
        self._kit = None
        self._i2c = None
        if old_i2c is not None and hasattr(old_i2c, "deinit"):
            try:
                old_i2c.deinit()
            except Exception:  # noqa: BLE001
                pass

        bus = self._configured_i2c_bus
        if self._auto_discover_ch341:
            bus = self._bus_resolver(bus)
        i2c = self._i2c_factory(bus)
        try:
            kit = self._kit_factory(
                i2c=i2c,
                channels=16,
                frequency=self._frequency_hz,
            )
            kit.servo[self._channel].set_pulse_width_range(
                self._min_pulse_us,
                self._max_pulse_us,
            )
        except Exception:  # noqa: BLE001
            if hasattr(i2c, "deinit"):
                try:
                    i2c.deinit()
                except Exception:  # noqa: BLE001
                    pass
            raise
        self._i2c = i2c
        self._kit = kit
        self._active_i2c_bus = bus
        return bus

    def set_angle(self, angle: float) -> float:
        clamped = max(0.0, min(180.0, float(angle)))
        if self._kit is None:
            raise RuntimeError("servo hardware is not initialized")
        self._kit.servo[self._channel].angle = clamped
        return clamped


class ServoDriverNode(Node):
    def __init__(self) -> None:
        super().__init__("servo_driver_node")

        self.declare_parameter("dry_run", False)
        self.declare_parameter("i2c_bus", 2)
        self.declare_parameter("channel", 15)
        self.declare_parameter("frequency_hz", 50)
        self.declare_parameter("min_pulse_us", 500)
        self.declare_parameter("max_pulse_us", 2500)
        self.declare_parameter("home_angle", 0.0)
        self.declare_parameter("drop_angle", 90.0)
        self.declare_parameter("set_home_on_start", True)
        self.declare_parameter("auto_discover_ch341", True)
        self.declare_parameter("reconnect_on_write_error", True)

        self._dry_run = bool(self.get_parameter("dry_run").value)
        self._home_angle = float(self.get_parameter("home_angle").value)
        self._drop_angle = float(self.get_parameter("drop_angle").value)
        self._reconnect_on_write_error = bool(
            self.get_parameter("reconnect_on_write_error").value
        )
        self._hardware = None

        if self._dry_run:
            self.get_logger().warn("dry_run=true: servo commands are not sent")
        else:
            self._hardware = SingleServoHardware(
                i2c_bus=int(self.get_parameter("i2c_bus").value),
                channel=int(self.get_parameter("channel").value),
                frequency_hz=int(self.get_parameter("frequency_hz").value),
                min_pulse_us=int(self.get_parameter("min_pulse_us").value),
                max_pulse_us=int(self.get_parameter("max_pulse_us").value),
                auto_discover_ch341=bool(
                    self.get_parameter("auto_discover_ch341").value
                ),
            )
            self.get_logger().info(
                "PCA9685 initialized: i2c_bus=%d channel=%d"
                % (
                    self._hardware.active_i2c_bus,
                    int(self.get_parameter("channel").value),
                )
            )

        if bool(self.get_parameter("set_home_on_start").value):
            self._set_angle(self._home_angle)
            self.get_logger().info(
                f"servo initialized at home angle {self._home_angle:.1f} deg"
            )

        self.create_service(Trigger, "/servo/big_90", self._drop_callback)
        self.get_logger().info("servo service ready: /servo/big_90")

    def _set_angle(self, angle: float) -> float:
        clamped = max(0.0, min(180.0, float(angle)))
        if self._dry_run:
            self.get_logger().info(f"[dry_run] servo -> {clamped:.1f} deg")
            return clamped
        if self._hardware is None:
            raise RuntimeError("servo hardware is not initialized")
        try:
            return self._hardware.set_angle(clamped)
        except OSError as first_error:
            if not self._reconnect_on_write_error:
                raise
            self.get_logger().warn(
                "servo I2C write failed (%s); reconnecting CH341/PCA9685"
                % first_error
            )
            try:
                bus = self._hardware.reconnect()
                self.get_logger().info(
                    f"servo I2C reconnected on /dev/i2c-{bus}"
                )
                return self._hardware.set_angle(clamped)
            except Exception as reconnect_error:  # noqa: BLE001
                raise RuntimeError(
                    "servo I2C write failed and reconnect did not recover: "
                    f"first={first_error}; reconnect={reconnect_error}"
                ) from reconnect_error

    def _drop_callback(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        try:
            angle = self._set_angle(self._drop_angle)
            response.success = True
            response.message = f"payload servo moved to {angle:.1f} deg"
            self.get_logger().info(response.message)
        except Exception as exc:  # noqa: BLE001
            response.success = False
            response.message = f"payload servo failed: {exc}"
            self.get_logger().error(response.message)
        return response


def main() -> None:
    rclpy.init()
    node = None
    try:
        node = ServoDriverNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
