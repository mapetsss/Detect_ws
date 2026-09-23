import errno

from d_task_follow_control.servo_driver_node import (
    ServoDriverNode,
    SingleServoHardware,
    resolve_ch341_i2c_bus,
)


class FakeServo:
    def __init__(self, write_error=None):
        self._angle = None
        self.write_error = write_error
        self.pulse_range = None

    def set_pulse_width_range(self, minimum, maximum):
        self.pulse_range = (minimum, maximum)

    @property
    def angle(self):
        return self._angle

    @angle.setter
    def angle(self, value):
        if self.write_error is not None:
            raise self.write_error
        self._angle = value


class FakeKit:
    def __init__(self, write_error=None, **kwargs):
        self.kwargs = kwargs
        self.servo = [FakeServo(write_error) for _ in range(16)]


class FakeI2C:
    def __init__(self, bus):
        self.bus = bus
        self.deinitialized = False

    def deinit(self):
        self.deinitialized = True


class FakeLogger:
    def __init__(self):
        self.messages = []

    def warn(self, message):
        self.messages.append(('warn', message))

    def info(self, message):
        self.messages.append(('info', message))


class ServoNodeHarness:
    def __init__(self, hardware, reconnect=True):
        self._dry_run = False
        self._hardware = hardware
        self._reconnect_on_write_error = reconnect
        self._logger = FakeLogger()

    def get_logger(self):
        return self._logger


def make_hardware(channel=0):
    created = {}

    def i2c_factory(bus):
        created['bus'] = bus
        return f'i2c-{bus}'

    def kit_factory(**kwargs):
        created['kit'] = FakeKit(**kwargs)
        return created['kit']

    hardware = SingleServoHardware(
        i2c_bus=2,
        channel=channel,
        frequency_hz=50,
        min_pulse_us=500,
        max_pulse_us=2500,
        i2c_factory=i2c_factory,
        kit_factory=kit_factory,
    )
    return hardware, created


def test_initializes_selected_channel_and_pulse_range():
    _, created = make_hardware(channel=15)

    assert created['bus'] == 2
    assert created['kit'].kwargs == {
        'i2c': 'i2c-2',
        'channels': 16,
        'frequency': 50,
    }
    assert created['kit'].servo[15].pulse_range == (500, 2500)
    assert created['kit'].servo[0].pulse_range is None


def test_set_angle_clamps_to_servo_range():
    hardware, created = make_hardware()

    assert hardware.set_angle(-20.0) == 0.0
    assert created['kit'].servo[0].angle == 0.0
    assert hardware.set_angle(220.0) == 180.0
    assert created['kit'].servo[0].angle == 180.0


def test_rejects_invalid_configuration():
    try:
        make_hardware(channel=16)
    except ValueError as exc:
        assert 'channel' in str(exc)
    else:
        raise AssertionError('invalid channel was accepted')


def test_resolves_reenumerated_ch341_bus():
    adapters = {
        0: 'SMBus I801 adapter',
        1: 'Synopsys DesignWare I2C adapter',
        3: 'CH341 I2C USB bus 001 device 007',
    }
    assert resolve_ch341_i2c_bus(2, adapters) == 3
    assert resolve_ch341_i2c_bus(3, adapters) == 3


def test_write_error_reconnects_and_retries_on_new_bus():
    created_i2c = []
    kit_errors = [OSError(errno.ENODEV, 'No such device'), None]
    resolved_buses = [2, 3]

    def i2c_factory(bus):
        i2c = FakeI2C(bus)
        created_i2c.append(i2c)
        return i2c

    def kit_factory(**kwargs):
        return FakeKit(write_error=kit_errors.pop(0), **kwargs)

    hardware = SingleServoHardware(
        i2c_bus=2,
        channel=15,
        frequency_hz=50,
        min_pulse_us=500,
        max_pulse_us=2500,
        i2c_factory=i2c_factory,
        kit_factory=kit_factory,
        auto_discover_ch341=True,
        bus_resolver=lambda _preferred: resolved_buses.pop(0),
    )
    node = ServoNodeHarness(hardware)

    angle = ServoDriverNode._set_angle(node, 90.0)

    assert angle == 90.0
    assert hardware.active_i2c_bus == 3
    assert len(created_i2c) == 2
    assert created_i2c[0].deinitialized
    assert any('reconnected' in message for _, message in node._logger.messages)


def test_persistent_write_error_is_not_reported_as_success():
    write_error = OSError(errno.ENODEV, 'No such device')

    hardware = SingleServoHardware(
        i2c_bus=2,
        channel=15,
        frequency_hz=50,
        min_pulse_us=500,
        max_pulse_us=2500,
        i2c_factory=FakeI2C,
        kit_factory=lambda **kwargs: FakeKit(
            write_error=write_error, **kwargs),
    )
    node = ServoNodeHarness(hardware)

    try:
        ServoDriverNode._set_angle(node, 90.0)
    except RuntimeError as exc:
        assert 'reconnect did not recover' in str(exc)
    else:
        raise AssertionError('persistent I2C error was reported as success')
