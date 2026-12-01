"""Headless bounded motor execution; independent of Tk and the 3D renderer."""
import json
import math
import time
from dataclasses import dataclass

from .servo_bus import ServoFault
from .safety import SafetyModel


MAX_JOINT_CHANGE_DEG = 3.0
MAX_LOAD = 600  # 60% of reported load scale, not a calibrated contact-force sensor.
MAX_TEMP_C = 55
MAX_LEAD_RAW = 12  # ~1.05 degrees; avoids a 4-count cap starving breakaway effort.
COUNTS_PER_SECOND = 8.0
ACCELERATION_COUNTS_PER_SECOND2 = 8.0
POSITION_TOLERANCE_RAW = 3  # ~0.264 degrees; shared by settling and stall detection.
STALL_LEAD_RAW = 8  # Allow a meaningful bounded lead before timing a moving ramp.
STALL_SECONDS = 1.0


@dataclass(frozen=True)
class MotionSettings:
    speed: float = COUNTS_PER_SECOND
    acceleration: float = ACCELERATION_COUNTS_PER_SECOND2
    servo_speed: int = 10
    max_lead: int = MAX_LEAD_RAW

    def __post_init__(self):
        if not (math.isfinite(self.speed) and 0 < self.speed <= 120
                and math.isfinite(self.acceleration) and 0 < self.acceleration <= 240
                and isinstance(self.servo_speed, int) and 1 <= self.servo_speed <= 160
                and self.servo_speed >= self.speed
                and isinstance(self.max_lead, int) and 1 <= self.max_lead <= 24):
            raise ValueError("Motion speed/acceleration outside the supervised test limits")


SLOW_TEST_MOTION = MotionSettings()
WORKSPACE_MOTION = MotionSettings(speed=60., acceleration=120., servo_speed=80)


class JointTrajectory:
    """Rest-to-rest trapezoidal/triangular travel with fixed speed/acceleration.

    Acceleration does not shrink as a requested move gets longer. Distance is
    measured on the joint with the largest encoder excursion; all other joints
    follow the same fraction of their own planned segment.
    """
    def __init__(self, distance, speed=COUNTS_PER_SECOND,
                 acceleration=ACCELERATION_COUNTS_PER_SECOND2):
        if not all(math.isfinite(v) for v in (distance, speed, acceleration)) or distance < 0 or min(speed, acceleration) <= 0:
            raise ValueError("Invalid trajectory distance/speed/acceleration")
        self.distance = distance
        self.acceleration = acceleration
        self.ramp_seconds = min(speed/acceleration, math.sqrt(distance/acceleration))
        self.peak_speed = acceleration*self.ramp_seconds
        self.cruise_seconds = max(0., distance/self.peak_speed-self.ramp_seconds) if distance else 0.
        self.duration = 2*self.ramp_seconds+self.cruise_seconds

    def fraction(self, elapsed):
        if not self.distance:
            return 1.
        t = max(0., min(self.duration, elapsed))
        if t < self.ramp_seconds:
            travel = .5*self.acceleration*t*t
        elif t < self.ramp_seconds+self.cruise_seconds:
            travel = .5*self.acceleration*self.ramp_seconds**2+self.peak_speed*(t-self.ramp_seconds)
        else:
            travel = self.distance-.5*self.acceleration*(self.duration-t)**2
        return max(0., min(1., travel/self.distance))


class StallWatch:
    """Time actual unserved position error, excluding an idle/slow ramp's lead-in."""
    def __init__(self, raw):
        self.last_raw = list(raw)
        self.since = [None] * len(raw)

    def update(self, index, raw, goal, now, final_goal=None):
        delta = raw - self.last_raw[index]
        moved = abs(delta) >= 2 and delta * (goal - self.last_raw[index]) > 0
        if moved:
            self.last_raw[index] = raw
        error = abs(goal-raw)
        # A long slow ramp can dwell at 4-5 counts of error before the servo
        # breaks away. Do not start a one-second stall timer at that tiny lead.
        # Still time small FINAL goals once commanded, and never wait for a
        # lead larger than the remaining move. Directed two-count progress is
        # required to reset an armed timer; one-count jitter cannot hide a jam.
        threshold = min(STALL_LEAD_RAW, abs(final_goal-raw)) if final_goal is not None else POSITION_TOLERANCE_RAW+1
        if error <= POSITION_TOLERANCE_RAW or error < threshold:
            self.since[index] = None
        elif self.since[index] is None or moved:
            self.since[index] = now
        elif now - self.since[index] > STALL_SECONDS:
            raise ServoFault(f"ID{index+1}: stalled motion (raw={raw}, goal={goal}, "
                             f"error={error} counts; no directed progress for {STALL_SECONDS:g}s)", index+1)


def _health_fault(ident, feedback):
    return ServoFault(f"ID{ident}: temperature/load threshold reached "
                      f"(temperature={feedback['temperature']} C, limit={MAX_TEMP_C} C; "
                      f"load={feedback['load']}/1000, limit={MAX_LOAD}; raw={feedback['raw']}; "
                      f"voltage={feedback['voltage']} V)", ident, inhibit_writes=True,
                      feedback=dict(feedback))


def _check_load_and_voltage(ident, feedback):
    # A short load spike can be real contact. Never filter it, or a bad supply.
    if feedback["load"] >= MAX_LOAD:
        raise _health_fault(ident, feedback)
    if not 10 <= feedback["voltage"] <= 13:
        raise ServoFault(f"ID{ident}: unexpected 12V-supply voltage {feedback['voltage']}",
                         ident, inhibit_writes=True, feedback=dict(feedback))


def checked_feedback(bus, arm, report=None):
    feedback = [bus.feedback(i) for i in range(1, 5)]
    arm.raw_to_angles([f["raw"] for f in feedback])
    for ident, f in enumerate(feedback, 1):
        _check_load_and_voltage(ident, f)
        if f["temperature"] < MAX_TEMP_C:
            continue
        # Actual hardware produced a checksum-valid 82 C sample followed within
        # milliseconds by 36 C, 36 C, 36 C. Freeze command generation in this
        # synchronous check. Accept a spike only when THREE fresh full feedback
        # packets AND THREE independent temperature-register reads are all cool.
        # Any hot confirmation, load/voltage fault, packet error, or servo flag
        # still stops the motion; no threshold is raised and no goal is written.
        confirmations = []
        for _ in range(3):
            fresh = bus.feedback(ident)
            _check_load_and_voltage(ident, fresh)
            raw = [r["raw"] for r in feedback]
            raw[ident-1] = fresh["raw"]
            arm.raw_to_angles(raw)
            if fresh["temperature"] >= MAX_TEMP_C:
                raise _health_fault(ident, fresh)
            direct = bus.read(ident, 63, 1)[0]
            if direct >= MAX_TEMP_C:
                raise _health_fault(ident, {**fresh, "temperature": direct,
                                           "bulk_temperature": fresh["temperature"]})
            confirmations.append({**fresh, "temperature_direct": direct})
        feedback[ident-1] = confirmations[-1]
        if report:
            report("temperature diagnostics " + json.dumps({"id": ident, "rejected": f,
                                                             "confirmation": confirmations}))
            report(f"ID{ident}: unconfirmed {f['temperature']} C temperature sample rejected; "
                   "three fresh feedback and direct temperature reads are below 55 C. Motion checks continue.")
    return feedback


def plan_test(arm, raw, inward_mm):
    if not math.isfinite(inward_mm) or not 0.05 <= inward_mm <= 1:
        raise ValueError("Test distance must be 0.05 to 1 mm inward")
    q = arm.raw_to_angles(raw)
    pose = arm.forward(q)
    yaw = math.radians(q[0])
    target = list(pose["position_mm"])
    target[0] -= inward_mm * math.cos(yaw)
    target[1] -= inward_mm * math.sin(yaw)
    solution = arm.inverse(target, pose["pitch_deg"], seed=q)[0]
    if max(abs(a-b) for a, b in zip(solution["angles_deg"], q)) > MAX_JOINT_CHANGE_DEG:
        raise ValueError("IK requires over 3 degrees on a joint; use a smaller test distance")
    rounded_q = arm.raw_to_angles(solution["raw_preview"])
    if max(abs(a-b) for a, b in zip(rounded_q, q)) > MAX_JOINT_CHANGE_DEG:
        raise ValueError("Rounded servo goal exceeds the 3-degree test cap")
    SafetyModel.load(arm).validate_path(q, rounded_q)
    return {"start": tuple(raw), "end": solution["raw_preview"],
            "target_mm": target, "angles_deg": solution["angles_deg"]}


def hold_healthy(bus, arm, skip_ids=()):
    """Never clear an error flag by writing a new goal to a fault-reporting servo."""
    results = []
    for ident in range(1, 5):
        if ident in skip_ids:
            results.append(f"ID{ident} HOLD UNCONFIRMED: fault latched; no goal rewritten")
            continue
        try:
            f = bus.feedback(ident)
            if not arm.raw_in_limits(ident, f['raw']):
                raise ServoFault("position out of bounds")
            if f["temperature"] >= MAX_TEMP_C or f["load"] >= MAX_LOAD:
                raise ServoFault("temperature/load fault; goal not rewritten")
            if not 10 <= f["voltage"] <= 13:
                raise ServoFault("voltage fault; goal not rewritten")
            bus.position(ident, f["raw"])
            results.append(f"ID{ident} hold acknowledged")
        except Exception as exc:
            results.append(f"ID{ident} HOLD UNCONFIRMED: {exc}")
    return "; ".join(results)


def bounded_goal(start, end, fraction, actual, max_lead=MAX_LEAD_RAW):
    desired = round(start + (end-start) * fraction)
    low = max(min(start, end), actual - max_lead)
    high = min(max(start, end), actual + max_lead)
    if low > high:
        raise ServoFault("Joint moved outside the bounded test segment")
    return max(low, min(high, desired))


def completion_result(arm, raw, end):
    actual = arm.forward(arm.raw_to_angles(raw))
    requested = arm.forward(arm.raw_to_angles(end))
    return {"actual_raw": raw, "requested_raw": end,
            "error_raw": list(arm.raw_deltas(raw, end)),
            "tolerance_raw": POSITION_TOLERANCE_RAW,
            "model_position_mm": actual["position_mm"],
            "model_error_vs_rounded_goal_mm": math.dist(actual["position_mm"], requested["position_mm"])}


def execute(bus, arm, plan, stop, report, telemetry=None, safety=None, settings=SLOW_TEST_MOTION):
    """Small bounded goals limit remaining travel if the laptop or link fails."""
    if stop.is_set():
        return
    from .servo_routes import require_verified_route
    require_verified_route(arm, plan['start'], plan['end'])
    if not isinstance(settings, MotionSettings):
        raise ValueError("Expected validated MotionSettings")
    safety = safety if safety is not None else SafetyModel.load(arm)
    feedback = checked_feedback(bus, arm, report)
    if telemetry:
        telemetry(feedback)
    if max(abs(f["raw"]-r) for f, r in zip(feedback, plan["start"])) > 2:
        raise ServoFault("Arm moved since preview; preview again")
    # Recompute even for externally constructed plans. Never trust a GUI flag.
    start_q = arm.raw_to_angles([f["raw"] for f in feedback])
    end_q = arm.raw_to_angles(plan["end"])
    safety.validate_path(start_q, end_q, cancelled=stop.is_set)
    safety.validate_raw_transition(plan["start"], plan["start"], plan["start"])
    if all(abs(f["raw"]-r) <= POSITION_TOLERANCE_RAW for f, r in zip(feedback, plan["end"])):
        stop.set()
        report("result " + json.dumps(completion_result(arm, [f["raw"] for f in feedback], plan["end"])))
        report("Already at goal within 3 encoder counts per joint; no motor writes needed.")
        return {"status": "already_at_goal"}
    for ident in range(1, 5):
        if bus.read(ident, 33, 1) != b"\x00":
            raise ServoFault(f"ID{ident}: not position mode")
    # A free joint may have moved during preflight/path calculation.
    feedback = checked_feedback(bus, arm, report)
    if max(abs(f["raw"]-r) for f, r in zip(feedback, plan["start"])) > 2:
        raise ServoFault("Arm moved during safety preflight; calculate again")
    safety.validate_raw_transition([f["raw"] for f in feedback],
                                   plan["start"], plan["start"])
    started_motion = False
    inhibited = set()
    motion_error = None
    try:
        # Replace stale goals before enabling torque. Check STOP before every write.
        for ident, f in enumerate(feedback, 1):
            if stop.is_set():
                return
            started_motion = True
            bus.position(ident, f["raw"], speed=settings.servo_speed)
            if stop.is_set():
                return
            bus.write(ident, 40, (1,))
        start, end = plan["start"], plan["end"]
        largest = max(abs(a-b) for a, b in zip(start, end))
        trajectory = JointTrajectory(largest, settings.speed, settings.acceleration)
        elapsed = 0.
        last_tick = time.monotonic()
        deadline = last_tick + trajectory.duration*3+5
        goals = list(start)
        stall = StallWatch(start)
        last_report = last_tick
        settled = 0
        report(f"RUNNING — max command speed {settings.speed*360/arm.counts:.2f} deg/s; "
               f"servo cap {settings.servo_speed*360/arm.counts:.2f} deg/s; "
               f"about {trajectory.duration:.1f}s; "
               "STOP / Space / Escape holds current position")
        while not stop.is_set():
            feedback = checked_feedback(bus, arm, report)
            if telemetry:
                telemetry(feedback)
            now = time.monotonic()
            safety.check_raw([f["raw"] for f in feedback])
            if now > deadline:
                raise ServoFault("Motion timeout")
            dt = min(now - last_tick, 0.1)  # no catch-up jump after a stalled loop
            last_tick = now
            if now - last_report >= 0.25:
                total_squared = sum((e-s)**2 for s, e in zip(start, end))
                measured = sum((f["raw"]-s)*(e-s) for f, s, e in zip(feedback, start, end))/total_squared
                commanded = sum((g-s)*(e-s) for g, s, e in zip(goals, start, end))/total_squared
                report("feedback " + json.dumps({"raw": [f["raw"] for f in feedback],
                       "goals": goals, "load": [f["load"] for f in feedback],
                       "temperature_C": [f["temperature"] for f in feedback],
                       "voltage_V": [f["voltage"] for f in feedback],
                       "target_raw": end,
                       "measured_progress_percent": max(0., min(100., 100*measured)),
                       "commanded_progress_percent": max(0., min(100., 100*commanded)),
                       "remaining_estimate_s": max(0., trajectory.duration-elapsed)}))
                last_report = now
            elapsed = min(trajectory.duration, elapsed+dt)
            fraction = trajectory.fraction(elapsed)
            next_goals = []
            for index, f in enumerate(feedback):
                stall.update(index, f["raw"], goals[index], now, final_goal=end[index])
                desired = bounded_goal(start[index], end[index], fraction, f["raw"], settings.max_lead)
                if not arm.raw_in_limits(index+1, desired):
                    raise ServoFault("Trajectory outside joint limits")
                next_goals.append(desired)
            # Covers every line and intermediate pose while joints move
            # independently, plus three encoder counts of tracking allowance.
            safety.validate_raw_transition([f["raw"] for f in feedback], goals, next_goals)
            for index, desired in enumerate(next_goals):
                if stop.is_set():
                    return
                if desired != goals[index]:
                    bus.goal(index+1, desired)
                    goals[index] = desired
            if fraction >= 1 and all(abs(f["raw"]-r) <= POSITION_TOLERANCE_RAW
                                     for f, r in zip(feedback, end)):
                settled += 1
                if settled >= 5:
                    report("result " + json.dumps(completion_result(arm, [f["raw"] for f in feedback], end)))
                    report("IK move completed within 3 counts per joint; holding. Preview again for another move.")
                    return {"status": "completed"}
            else:
                settled = 0
            stop.wait(0.05)
    except Exception as exc:
        motion_error = exc
        report("Motion fault: " + str(exc))
        if isinstance(exc, ServoFault):
            if exc.ident and exc.inhibit_writes:
                inhibited.add(exc.ident)
            # Preserve the triggering reading before it disappears. Follow-up
            # diagnostics are read-only and never clear the inhibited joint.
            if exc.ident and exc.inhibit_writes:
                diagnostics = {"id": exc.ident, "trigger": exc.feedback, "subsequent": []}
                for _ in range(3):
                    try:
                        diagnostics["subsequent"].append(bus.feedback(exc.ident))
                    except Exception as diagnostic_error:
                        diagnostics["subsequent"].append({"error": str(diagnostic_error)})
                report("fault diagnostics " + json.dumps(diagnostics))
        raise
    finally:
        stop.set()
        if started_motion:
            held = hold_healthy(bus, arm, inhibited)
            report(held)
            if "HOLD UNCONFIRMED" in held:
                cause = f"{motion_error}. " if motion_error else ""
                raise ServoFault(cause+"Hold not confirmed for every joint; keep the arm supported. " + held,
                                 getattr(motion_error, "ident", None),
                                 error_code=getattr(motion_error, "error_code", None),
                                 inhibit_writes=True,
                                 feedback=getattr(motion_error, "feedback", None))


