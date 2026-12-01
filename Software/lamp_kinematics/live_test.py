"""Supervised, small IK test with latched STOP/HOLD. No automatic motion on launch."""
import argparse
import json
import math
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk

from .model import Arm
from .servo_bus import ServoBus, ServoFault
from .arm_view import ArmView
from .safety import SafetyModel


# Re-export for existing diagnostics/tests; actual execution has no GUI dependency.
from .motion import (MAX_JOINT_CHANGE_DEG, MAX_LOAD, MAX_TEMP_C, MAX_LEAD_RAW,
                     COUNTS_PER_SECOND, POSITION_TOLERANCE_RAW, StallWatch,
                     checked_feedback, plan_test, hold_healthy, bounded_goal,
                     completion_result, execute)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    args = parser.parse_args()
    arm = Arm.load()
    commands, updates = queue.Queue(), queue.Queue()
    latest_feedback = queue.Queue(maxsize=1)
    stop, shutdown = threading.Event(), threading.Event()
    stop.set()
    epoch = 0
    log = open("ik-live-test.log", "a", encoding="utf-8", buffering=1)

    def emit(kind, value):
        updates.put((kind, value))
        log.write(json.dumps({"time": time.time(), "event": kind, "value": value}) + "\n")

    def publish_feedback(feedback):
        try:
            latest_feedback.get_nowait()
        except queue.Empty:
            pass
        latest_feedback.put_nowait([f["raw"] for f in feedback])

    def worker():
        bus = None
        plan = None
        idle_fault = None
        try:
            bus = ServoBus(args.port)
            emit("message", "Connected read-only. Preview a small IK test before Start.")
            while not shutdown.is_set():
                try:
                    action, value, token = commands.get(timeout=0.25)
                except queue.Empty:
                    try:
                        publish_feedback(checked_feedback(bus, arm))
                        idle_fault = None
                    except Exception as exc:
                        plan = None
                        stop.set()
                        if str(exc) != idle_fault:
                            emit("fault", str(exc))
                            idle_fault = str(exc)
                    continue
                if token != epoch:
                    if action == "start":
                        emit("done", "Start cancelled by STOP; preview again.")
                    continue
                try:
                    if action == "preview":
                        feedback = checked_feedback(bus, arm)
                        publish_feedback(feedback)
                        plan = plan_test(arm, [f["raw"] for f in feedback], value)
                        emit("plan", {"token": token, "plan": plan})
                    elif action == "diagnostics":
                        # Read only: inspect torque, last goal, speed and deadband.
                        rows = []
                        for ident in range(1, 5):
                            f = bus.feedback(ident)
                            settings = bus.read(ident, 40, 8)
                            deadband = bus.read(ident, 26, 2)
                            rows.append({"id": ident, **f, "torque_enabled": settings[0],
                                         "acceleration": settings[1],
                                         "goal_raw": int.from_bytes(settings[2:4], "little"),
                                         "speed_raw": int.from_bytes(settings[6:8], "little"),
                                         "deadband_raw": list(deadband)})
                        emit("diagnostics", rows)
                    elif action == "start":
                        if plan is None or stop.is_set():
                            raise ValueError("Stopped or no valid preview; preview again")
                        selected, plan = plan, None
                        execute(bus, arm, selected, stop, lambda s: emit("message", s), publish_feedback)
                        emit("done", "Stopped/completed. No automatic restart.")
                except Exception as exc:
                    plan = None
                    stop.set()
                    emit("fault", str(exc))
        except Exception as exc:
            emit("fault", str(exc))
        finally:
            if bus:
                bus.close()
            emit("closed", "Connection closed")

    root = tk.Tk()
    root.title("Lamp IK — supervised slow test")
    root.geometry("1320x820")
    root.minsize(1050, 700)
    status = tk.StringVar(value="Connecting read-only...")
    distance = tk.StringVar(value="0.2")
    closing = False
    busy = False
    body = ttk.Panedwindow(root, orient="horizontal")
    body.pack(fill="both", expand=True)
    controls = ttk.Frame(body)
    model_view = ArmView(body, arm)
    model_view.set_safety(SafetyModel.load(arm))
    body.add(controls, weight=1)
    body.add(model_view, weight=2)

    def halt():
        nonlocal epoch
        epoch += 1
        stop.set()
        model_view.set_goal()
        start_button.config(state="disabled")
        if not busy and not closing:
            preview_button.config(state="normal")
        status.set("STOP latched. If moving, hold acknowledgements will appear below. Keep arm supported.")

    tk.Button(controls, text="STOP / HOLD", command=halt, bg="#c00000", fg="white",
              activebackground="#800000", font=("Arial", 32, "bold"), height=2).pack(fill="x", padx=15, pady=15)
    ttk.Label(controls, text="STOP: Space / Escape / close window.",
              font=("Arial", 12)).pack()
    ttk.Label(controls, text="Keep the arm supported and motor-power cutoff accessible.\n"
              "USB STOP is not an independent emergency stop. Collision geometry is unverified.",
              foreground="#a00000", justify="center", wraplength=430).pack(pady=10)
    row = ttk.Frame(controls)
    row.pack(pady=10)
    ttk.Label(row, text="Move camera reference inward (mm):").pack(side="left")
    ttk.Entry(row, textvariable=distance, width=8).pack(side="left", padx=8)

    def preview():
        nonlocal epoch
        try:
            amount = float(distance.get())
        except ValueError:
            status.set("Enter a numeric distance")
            return
        stop.set()
        epoch += 1
        start_button.config(state="disabled")
        preview_button.config(state="disabled")
        commands.put(("preview", amount, epoch))

    def start():
        nonlocal busy
        busy = True
        stop.clear()
        start_button.config(state="disabled")
        preview_button.config(state="disabled")
        status.set("Starting small slow IK test...")
        commands.put(("start", None, epoch))

    preview_button = ttk.Button(controls, text="1. Read positions + preview IK (no motion)", command=preview)
    preview_button.pack(pady=8)
    start_button = ttk.Button(controls, text="2. START small slow IK movement", command=start, state="disabled")
    start_button.pack(pady=8)
    diagnostic_button = ttk.Button(controls, text="Read diagnostics (no motion)",
                                  command=lambda: commands.put(("diagnostics", None, epoch)))
    diagnostic_button.pack(pady=4)
    ttk.Label(controls, textvariable=status, wraplength=430, justify="left").pack(padx=15, pady=15)
    details = tk.Text(controls, height=9, width=52)
    details.pack(fill="both", expand=True, padx=15, pady=10)
    def stop_key(event):
        halt()
        return "break"

    # Intercept before ttk Button class bindings: releasing Space must never
    # activate a focused Start button after the key press requested STOP.
    root.bind_class("SafetyStopKeys", "<KeyPress-space>", stop_key)
    root.bind_class("SafetyStopKeys", "<KeyRelease-space>", lambda e: "break")
    root.bind_class("SafetyStopKeys", "<KeyPress-Escape>", stop_key)

    def install_stop_keys(widget):
        widget.bindtags(("SafetyStopKeys", *widget.bindtags()))
        for child in widget.winfo_children():
            install_stop_keys(child)

    install_stop_keys(root)

    def close():
        nonlocal closing
        closing = True
        halt()
        shutdown.set()

    root.protocol("WM_DELETE_WINDOW", close)
    thread = threading.Thread(target=worker, daemon=True)
    thread.start()

    def poll():
        nonlocal busy
        try:
            model_view.set_raw(latest_feedback.get_nowait())
        except queue.Empty:
            pass
        while True:
            try:
                kind, value = updates.get_nowait()
            except queue.Empty:
                break
            if kind == "plan":
                if value["token"] != epoch:
                    continue
                value = value["plan"]
                model_view.set_goal(value["end"])
                details.delete("1.0", "end")
                details.insert("end", json.dumps(value, indent=2))
                status.set("Preview ready. Start enables torque and performs only this small movement.")
                start_button.config(state="normal")
                preview_button.config(state="normal")
            else:
                details.insert("end", f"\n{kind}: {value}\n")
                details.see("end")
                status.set(str(value))
                if kind in ("fault", "done"):
                    busy = False
                    start_button.config(state="disabled")
                    preview_button.config(state="normal")
                    model_view.set_goal()
                if kind == "fault":
                    model_view.mark_fault(value)
                if kind == "closed":
                    model_view.mark_fault("Connection closed; last known pose")
                    start_button.config(state="disabled")
                    preview_button.config(state="disabled")
                    diagnostic_button.config(state="disabled")
            if closing:
                start_button.config(state="disabled")
                preview_button.config(state="disabled")
        if closing and not thread.is_alive():
            log.close()
            root.destroy()
            return
        root.after(50, poll)

    root.after(50, poll)
    root.mainloop()


if __name__ == "__main__":
    main()
