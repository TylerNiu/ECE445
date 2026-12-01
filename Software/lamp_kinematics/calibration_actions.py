"""Explicit manual-calibration actions; polling never changes torque or goals."""
from .servo_bus import ServoFault


def read_joint(bus, ident):
    feedback = bus.feedback(ident)
    feedback["torque"] = bus.read(ident, 40, 1)[0]
    return feedback


def free_joint(bus, ident):
    bus.write(ident, 40, (0,))
    if bus.read(ident, 40, 1) != b"\x00":
        raise ServoFault(f"ID{ident}: torque-off not confirmed", ident)


def prepare_hold(bus, arm, ident):
    if bus.read(ident, 33, 1) != b"\x00":
        raise ServoFault(f"ID{ident}: not in position mode", ident)
    f = bus.feedback(ident)
    if not arm.raw_in_limits(ident, f['raw']):
        raise ServoFault(f"ID{ident}: outside safe range; support and reposition manually", ident)
    if f["temperature"] >= 55 or f["load"] >= 600 or not 10 <= f["voltage"] <= 13:
        raise ServoFault(f"ID{ident}: temperature/load/voltage fault; hold refused", ident)
    return f["raw"]


def hold_joint(bus, arm, ident):
    raw = prepare_hold(bus, arm, ident)
    # Set current position before torque on: never engage a stale goal.
    bus.position(ident, raw)
    bus.write(ident, 40, (1,))
    if bus.read(ident, 40, 1) != b"\x01":
        raise ServoFault(f"ID{ident}: hold torque not confirmed", ident)
    return raw
