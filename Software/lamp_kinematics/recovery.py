"""Read-only fault recheck and ordinary, collision-checked physical HOME goal."""


def home_plan(bus, arm, safety, monitor):
    rows = monitor.read(bus, arm)
    start = tuple(row['raw'] for row in rows)
    end = tuple(arm.home)
    safety.check_raw(start)
    safety.check_raw(end)
    safety.validate_raw_transition(start, start, end)
    return {'start': start, 'end': end}


def recheck(bus, arm, safety, monitor):
    rows = monitor.read(bus, arm)
    safety.check_raw([row['raw'] for row in rows])
    return rows
