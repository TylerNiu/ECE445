"""Encoder-driven 3D calibration monitor; torque changes only on explicit clicks."""
import argparse
import queue
import threading
import tkinter as tk
from tkinter import ttk

from .arm_view import ArmView
from .calibration_actions import free_joint, hold_joint, prepare_hold, read_joint
from .model import Arm
from .servo_bus import ServoBus
from .safety import SafetyModel


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    args = parser.parse_args()
    arm = Arm.load()
    commands, messages = queue.Queue(), queue.Queue()
    frames = queue.Queue(maxsize=1)
    shutdown = threading.Event()
    action_finished = threading.Event()
    action_finished.set()

    def worker():
        bus = None
        try:
            bus = ServoBus(args.port)
            messages.put("Connected. Reading only; existing torque states unchanged.")
            while not shutdown.is_set():
                try:
                    action, ids = commands.get_nowait()
                except queue.Empty:
                    action, ids = None, ()
                if action:
                    # Preflight all requested holds before changing any torque.
                    try:
                        if action == "hold":
                            for ident in ids:
                                prepare_hold(bus, arm, ident)
                        for ident in ids:
                            if shutdown.is_set():
                                break
                            if action == "free":
                                free_joint(bus, ident)
                                messages.put(f"ID{ident}: FREE confirmed. Support this joint.")
                            else:
                                raw = hold_joint(bus, arm, ident)
                                messages.put(f"ID{ident}: HOLD torque confirmed at raw {raw}.")
                    except Exception as exc:
                        messages.put(f"Action stopped: {exc}. Earlier joints may already have changed state.")
                    finally:
                        action_finished.set()
                data = []
                for ident in range(1, 5):
                    if shutdown.is_set():
                        break
                    try:
                        data.append({"id": ident, **read_joint(bus, ident)})
                    except Exception as exc:
                        data.append({"id": ident, "error": str(exc)})
                if len(data) == 4:
                    try:
                        frames.get_nowait()
                    except queue.Empty:
                        pass
                    frames.put_nowait(data)
                shutdown.wait(.1)
        except Exception as exc:
            messages.put(f"Connection error: {exc}")
        finally:
            if bus:
                bus.close()
            messages.put("Connection closed. No automatic hold or release was issued.")

    root = tk.Tk()
    root.title("Lamp manual calibration — live encoders / Hold / Free")
    root.geometry("1320x820")
    root.minsize(1050, 700)
    body = ttk.Panedwindow(root, orient="horizontal")
    body.pack(fill="both", expand=True)
    controls = ttk.Frame(body, padding=12)
    view = ArmView(body, arm)
    view.set_safety(SafetyModel.load(arm))
    body.add(controls, weight=1)
    body.add(view, weight=2)
    ttk.Label(controls, text="MANUAL CALIBRATION", font=("Arial", 17, "bold")).pack(pady=8)
    ttk.Label(controls, text="Reads real motor positions continuously.\nNo IK or movement trajectory runs here.",
              justify="center").pack(pady=8)
    ttk.Label(controls, text="Support the arm BEFORE Free. A freed joint can fall.\n"
              "Startup/exit do not change existing torque states.\nDo not force a joint marked HOLD.",
              foreground="#a00000", wraplength=430, justify="center").pack(pady=10)
    buttons = []
    pending = False

    def send(action, ids):
        nonlocal pending
        if pending or shutdown.is_set():
            return
        pending = True
        action_finished.clear()
        for button in buttons:
            button.config(state="disabled")
        commands.put((action, ids))
        status.set(f"Applying {action.upper()} to {list(ids)}...")

    all_row = ttk.Frame(controls)
    all_row.pack(fill="x", pady=10)
    for label, action in (("HOLD ALL", "hold"), ("FREE ALL", "free")):
        button = tk.Button(all_row, text=label, font=("Arial", 14, "bold"),
                           bg="#e3eee5" if action == "hold" else "#ffd3a3",
                           command=lambda a=action: send(a, (1, 2, 3, 4)))
        button.pack(side="left", expand=True, fill="x", padx=4)
        buttons.append(button)
    readouts = []
    for ident, name in enumerate(("Base", "Shoulder", "Elbow", "Head"), 1):
        box = ttk.LabelFrame(controls, text=f"ID{ident} — {name}", padding=6)
        box.pack(fill="x", pady=5)
        readout = tk.StringVar(value="Waiting for encoder / torque state...")
        readouts.append(readout)
        ttk.Label(box, textvariable=readout, wraplength=410).pack(anchor="w")
        row = ttk.Frame(box)
        row.pack(fill="x", pady=3)
        for label, action in (("Hold here", "hold"), ("Free", "free")):
            button = ttk.Button(row, text=label,
                                command=lambda a=action, i=ident: send(a, (i,)))
            button.pack(side="left", expand=True, fill="x", padx=3)
            buttons.append(button)
    status = tk.StringVar(value="Connecting read-only...")
    ttk.Label(controls, textvariable=status, wraplength=430).pack(pady=10)
    log = tk.Text(controls, width=52, height=7)
    log.pack(fill="both", expand=True)
    thread = threading.Thread(target=worker, daemon=True)
    thread.start()
    closing = False

    def close():
        nonlocal closing
        closing = True
        shutdown.set()
        for button in buttons:
            button.config(state="disabled")
        status.set("Closing connection; leaving torque as it is.")

    root.protocol("WM_DELETE_WINDOW", close)

    def poll():
        nonlocal pending
        while True:
            try:
                message = messages.get_nowait()
            except queue.Empty:
                break
            status.set(message)
            log.insert("end", message + "\n")
            log.see("end")
        try:
            data = frames.get_nowait()
            for row, label in zip(data, readouts):
                if "error" in row:
                    label.set(row["error"])
                else:
                    torque = {0: "FREE", 1: "HOLD"}.get(row["torque"], f"UNKNOWN ({row['torque']})")
                    index = row["id"]-1
                    delta = arm.signs[index] * (row["raw"]-arm.home[index]) * 360/arm.counts
                    angle = arm.home_angles[index] + delta
                    label.set(f"{torque} | raw {row['raw']} | q {angle:+.2f} deg | HOME {delta:+.2f}\n"
                              f"{row['voltage']:.1f} V | {row['temperature']} C | effort {row['load']}")
            if all("raw" in row for row in data):
                try:
                    view.set_raw([row["raw"] for row in data])
                except ValueError as exc:
                    view.mark_fault(str(exc))
            else:
                view.mark_fault("Incomplete encoder feedback; showing last known pose")
        except queue.Empty:
            pass
        if action_finished.is_set():
            pending = False
        if not closing:
            for button in buttons:
                button.config(state="disabled" if pending or not thread.is_alive() else "normal")
        if closing and not thread.is_alive():
            root.destroy()
            return
        root.after(50, poll)

    root.after(50, poll)
    root.mainloop()


if __name__ == "__main__":
    main()
