"""Simple OBD-II dashboard for a 2000 Ford Excursion 7.3L diesel.

Usage:
    python truck_dash.py               # auto-detect the USB adapter
    python truck_dash.py /dev/ttyUSB0  # or name the port yourself
    python truck_dash.py --check       # list what the truck reports, then quit
    python truck_dash.py --probe 221445 221442
                                       # send Ford mode 22 requests and print the raw replies
"""
import csv
import datetime
import json
import os
import sys
import time
import tkinter as tk
from collections import deque
from tkinter import filedialog, messagebox

import obd
from obd.OBDResponse import StatusTest

HERE = os.path.dirname(os.path.abspath(__file__))
SETTINGS_FILE = os.path.join(HERE, "truck_dash.json")  # which gauges are shown
LOG_DIR = os.path.join(HERE, "logs")
REPORT_DIR = os.path.join(HERE, "reports")
REFRESH_MS = 500
GRAPH_SECONDS = 120  # how much history the live graph shows

# Everything we'd like to show: (label, OBD command, unit to convert to, decimals).
# The 7.3L doesn't answer all of these; unsupported ones are left off the screen.
GAUGES = [
    ("RPM",            obd.commands.RPM,            None,   0),
    ("Speed (mph)",    obd.commands.SPEED,          "mph",  0),
    ("Coolant (°F)",   obd.commands.COOLANT_TEMP,   "degF", 0),
    ("Intake (°F)",    obd.commands.INTAKE_TEMP,    "degF", 0),
    ("Load (%)",       obd.commands.ENGINE_LOAD,    None,   0),
    ("Throttle (%)",   obd.commands.THROTTLE_POS,   None,   0),
    ("MAP (psi abs)",  obd.commands.INTAKE_PRESSURE, "psi", 1),
    ("Baro (psi)",     obd.commands.BAROMETRIC_PRESSURE, "psi", 1),
    ("Battery (V)",    obd.commands.ELM_VOLTAGE,    None,   1),
]


# Ford-specific values (what FORScan reads). These use mode 22 requests sent
# straight to the engine computer (header C4 10 F1) instead of standard OBD-II.
# Addresses and formulas come from 7.3L forum posts, not Ford documentation.
def ford_value(unit, formula):
    def decode(messages):
        data = messages[0].data[3:]  # drop the 62 xx xx reply prefix
        return obd.Unit.Quantity(formula(data), unit)
    return decode


def ford_command(name, desc, pid, decoder):
    return obd.OBDCommand(name, desc, pid, 0, decoder, obd.ECU.ALL,
                          False, header=b"C410F1")


def pwm_command(cmd):
    """Copy of a standard command using the normal J1850 PWM header.

    The library defaults to a CAN header (7E0) that this truck's bus rejects,
    which would leave the Ford header stuck on after a Ford request.
    """
    cmd = cmd.clone()
    cmd.header = b"616AF1"
    return cmd


def freeze_frame_command(cmd):
    """Mode 02 (freeze frame 0) version of a mode 01 command.

    The reply has an extra frame-number byte (42 0C 00 AA BB) that the
    library's own mode 02 commands don't expect, so it's dropped before
    handing the data to the normal mode 01 decoder.
    """
    def decode(messages):
        for m in messages:
            m.data = m.data[:2] + m.data[3:]
        return cmd.decode(messages)
    size = cmd.bytes + 1 if cmd.bytes else 0
    return obd.OBDCommand("FF_" + cmd.name, "Freeze frame " + cmd.desc,
                          b"02" + cmd.command[2:] + b"00", size, decode,
                          cmd.ecu, False, header=b"616AF1")


EOT = ford_command("EOT", "Engine oil temp", b"221310",
                   ford_value(obd.Unit.celsius, lambda d: (d[0] * 256 + d[1]) / 100 - 40))
ICP = ford_command("ICP", "Injection control pressure", b"221446",
                   ford_value(obd.Unit.psi, lambda d: (d[0] * 256 + d[1]) * 0.57))
IPR = ford_command("IPR", "IPR valve duty cycle", b"221434",
                   ford_value(obd.Unit.percent, lambda d: d[0] * 0.39063))
# EBP and MGP are both absolute: engine off they read about 14-15 psi (air
# pressure), so boost is the MGP reading minus the engine-off reading.
EBP = ford_command("EBP", "Exhaust back pressure (absolute)", b"221445",
                   ford_value(obd.Unit.psi, lambda d: (d[0] * 256 + d[1]) * 0.03625))
MGP = ford_command("MGP", "Manifold pressure (absolute)", b"221442",
                   ford_value(obd.Unit.psi, lambda d: (d[0] * 256 + d[1]) * 0.03625))

FORD_GAUGES = [
    ("Oil Temp (°F)", EOT, "degF", 0),
    ("ICP (psi)",     ICP, None,   0),
    ("IPR (%)",       IPR, None,   0),
    ("EBP (psi abs)", EBP, None,   1),
    ("MGP (psi abs)", MGP, None,   1),
]

STATUS = pwm_command(obd.commands.STATUS)
GET_DTC = pwm_command(obd.commands.GET_DTC)
CLEAR_DTC = pwm_command(obd.commands.CLEAR_DTC)
VIN = pwm_command(obd.commands.VIN)
FREEZE_DTC = freeze_frame_command(obd.commands.FREEZE_DTC)

args = sys.argv[1:]
probe_pids = []
if "--probe" in args:
    probe_pids = args[args.index("--probe") + 1:]
    args = args[:args.index("--probe")]
check_only = "--check" in args
args = [a for a in args if a != "--check"]
port = args[0] if args else None

# fast=False is more reliable with cheap USB ELM327 adapters on older trucks
# Try the vLinker FS's speed first: the library's speed detection often fails on
# it. Fall back to detection for other adapters.
connection = obd.Async(port, baudrate=115200, fast=False)
if not connection.is_connected():
    connection.close()
    connection = obd.Async(port, fast=False)

if not connection.is_connected():
    print("Could not talk to the truck. Check that:")
    print("  - the cable is plugged in and the key is ON")
    print("  - your user is in the 'uucp' group (then log out/in)")
    print("  - the port is right (try: ls /dev/ttyUSB*)")
    sys.exit(1)


def query_now(cmd):
    """One-off request. Async.query only returns watched values, so call the
    plain OBD version; the live-data loop must be stopped first."""
    return obd.OBD.query(connection, cmd, force=True)


def number(value, unit):
    return (value.to(unit) if unit else value).magnitude


if probe_pids:
    for pid in probe_pids:
        cmd = ford_command("PROBE", "Probe " + pid, pid.encode(),
                           lambda messages: " ".join(f"{b:02X}" for b in messages[0].data))
        response = query_now(cmd)
        print(f"  {pid}  {'no answer' if response.is_null() else response.value}")
    connection.close()
    sys.exit(0)

if check_only:
    print(f"Connected using {connection.protocol_name()}")
    print("The truck reports these values:")
    for cmd in sorted(connection.supported_commands, key=lambda c: c.name):
        print(f"  {cmd.name:25} {cmd.desc}")
    print("Ford-specific values:")
    for name, cmd, unit, _ in FORD_GAUGES:
        response = query_now(cmd)
        if response.is_null():
            print(f"  {name:25} no answer")
        else:
            print(f"  {name:25} {number(response.value, unit):.1f}   (raw reply: {response.messages[0].raw()})")
    connection.close()
    sys.exit(0)

STANDARD_GAUGES = [g for g in GAUGES if connection.supports(g[1])]
AVAILABLE = [(name, pwm_command(cmd), unit, decimals)
             for name, cmd, unit, decimals in STANDARD_GAUGES] + FORD_GAUGES

try:
    with open(SETTINGS_FILE) as f:
        shown_names = json.load(f)["shown"]
except (OSError, ValueError, KeyError):
    shown_names = [g[0] for g in AVAILABLE]
shown = [g for g in AVAILABLE if g[0] in shown_names]

history = {g[0]: deque() for g in AVAILABLE}  # name -> [(time, value)] for the live graph
recording = None  # (file, csv writer, start time) while a log is being written


def watch_shown():
    connection.stop()
    connection.unwatch_all()
    for _, cmd, _, _ in shown:
        connection.watch(cmd, force=True)
    connection.start()


def paused(func):
    """Run one-off requests with the live-data loop stopped."""
    connection.stop()
    try:
        return func()
    finally:
        connection.start()


# ---- One-off reads. Each returns text for the info box and the report. ----

# Ford codes the library has no description for
FORD_CODES = {
    "P1316": "Injector driver module (IDM) has stored codes; read them with a Ford-capable tool",
}


def code_line(code, desc):
    return f"{code}: {desc or FORD_CODES.get(code, 'no description available')}"


def codes_text():
    response = query_now(GET_DTC)
    if response.is_null():
        return "Could not read codes"
    if not response.value:
        return "No trouble codes"
    return "Trouble codes:\n" + "\n".join("  " + code_line(*c) for c in response.value)


def freeze_frame_text():
    response = query_now(FREEZE_DTC)
    if response.is_null() or response.value is None:
        return "No freeze frame stored"
    lines = [f"Freeze frame (set by {code_line(*response.value)}):"]
    for name, cmd, unit, decimals in STANDARD_GAUGES:
        if cmd.mode != 1:  # battery voltage comes from the adapter, not the truck
            continue
        frame = query_now(freeze_frame_command(cmd))
        if not frame.is_null():
            lines.append(f"  {name:18} {number(frame.value, unit):.{decimals}f}")
    return "\n".join(lines)


def readiness_text():
    response = query_now(STATUS)
    if response.is_null():
        return "Could not read readiness monitors"
    status = response.value
    lines = [f"Check engine light: {'ON' if status.MIL else 'off'}    "
             f"Codes stored: {status.DTC_count}",
             "Readiness monitors:"]
    for test in vars(status).values():
        if isinstance(test, StatusTest) and test.name and test.available:
            state = "complete" if test.complete else "NOT READY"
            lines.append(f"  {test.name.replace('_', ' ').title():34} {state}")
    return "\n".join(lines)


def vehicle_text():
    response = query_now(VIN)
    vin = "not reported" if response.is_null() else response.value.decode(errors="replace")
    return (f"VIN: {vin}\n"
            f"Protocol: {connection.protocol_name()}\n"
            f"Adapter port: {connection.port_name()}")


def current_values_text():
    lines = ["Current values:"]
    for (name, _, _, _), label in zip(shown, value_labels):
        lines.append(f"  {name:18} {label.cget('text')}")
    return "\n".join(lines)


# ---- Window ----

root = tk.Tk()
root.title("Excursion Dash")
root.configure(bg="black")

status_label = tk.Label(root, font=("Arial", 14), bg="black", fg="gray")
status_label.pack(pady=5)

gauge_frame = tk.Frame(root, bg="black")
gauge_frame.pack()
value_labels = []


def build_gauges():
    for widget in gauge_frame.winfo_children():
        widget.destroy()
    value_labels.clear()
    for i, (name, _, _, _) in enumerate(shown):
        row, col = divmod(i, 3)
        box = tk.Frame(gauge_frame, bg="#222", padx=20, pady=10)
        box.grid(row=row, column=col, padx=8, pady=8, sticky="nsew")
        tk.Label(box, text=name, font=("Arial", 16), bg="#222", fg="white").pack()
        value = tk.Label(box, text="--", font=("Arial", 40, "bold"), bg="#222", fg="lime")
        value.pack()
        value_labels.append(value)


button_frame = tk.Frame(root, bg="black")
button_frame.pack(pady=10)

info = tk.Text(root, height=12, width=70, font=("Courier", 12), bg="black",
               fg="orange", relief="flat", highlightthickness=0)
info.pack(padx=10, pady=5)


def show(text):
    info.config(state="normal")
    info.delete("1.0", "end")
    info.insert("1.0", text)
    info.config(state="disabled")


def read_codes():
    show(paused(codes_text))


def clear_codes():
    if not messagebox.askyesno(
            "Clear trouble codes?",
            "This erases all trouble codes and the freeze frame, turns off the "
            "check engine light, and resets the readiness monitors (the truck "
            "will fail an emissions test until they finish again).\n\n"
            "Do this with the key ON and the engine OFF.\n\nClear codes now?"):
        return

    def clear():
        response = query_now(CLEAR_DTC)
        if not response.messages:
            return "The truck did not confirm the clear. Is the engine off?"
        return "Codes cleared.\n\n" + codes_text()
    show(paused(clear))


def read_freeze_frame():
    show(paused(freeze_frame_text))


def read_readiness():
    show(paused(readiness_text))


def read_vehicle_info():
    show(paused(vehicle_text))


def save_report():
    body = paused(lambda: "\n\n".join(
        [vehicle_text(), readiness_text(), codes_text(), freeze_frame_text()]))
    now = datetime.datetime.now()
    text = f"Excursion report  {now:%Y-%m-%d %H:%M}\n\n{body}\n\n{current_values_text()}\n"
    os.makedirs(REPORT_DIR, exist_ok=True)
    path = os.path.join(REPORT_DIR, f"report_{now:%Y%m%d_%H%M%S}.txt")
    with open(path, "w") as f:
        f.write(text)
    show(f"Saved {path}\n\n{text}")


def stop_recording():
    global recording
    if recording:
        recording[0].close()
        show(f"Log saved: {recording[0].name}")
        recording = None
    record_button.config(text="Record Log")


def toggle_recording():
    global recording
    if recording:
        stop_recording()
        return
    os.makedirs(LOG_DIR, exist_ok=True)
    path = os.path.join(LOG_DIR, f"log_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv")
    f = open(path, "w", newline="")
    writer = csv.writer(f)
    writer.writerow(["Time (s)"] + [g[0] for g in shown])
    recording = (f, writer, time.time())
    record_button.config(text="Stop Recording")
    show(f"Recording to {path}")


def choose_gauges():
    window = tk.Toplevel(root)
    window.title("Choose Gauges")
    choices = []
    for name, _, _, _ in AVAILABLE:
        var = tk.BooleanVar(value=name in [g[0] for g in shown])
        tk.Checkbutton(window, text=name, variable=var, font=("Arial", 14),
                       anchor="w").pack(fill="x", padx=10)
        choices.append(var)

    def apply():
        global shown
        stop_recording()  # the log's columns would no longer match
        shown = [g for g, var in zip(AVAILABLE, choices) if var.get()]
        with open(SETTINGS_FILE, "w") as f:
            json.dump({"shown": [g[0] for g in shown]}, f)
        build_gauges()
        watch_shown()
        window.destroy()
    tk.Button(window, text="OK", font=("Arial", 14), command=apply).pack(pady=10)


# ---- Graphs ----

def draw_graph(canvas, series):
    """Draw one strip chart per series. series: [(name, [(time, value), ...])]."""
    canvas.delete("all")
    series = [(name, points) for name, points in series if points]
    if not series:
        canvas.create_text(10, 10, anchor="nw", fill="gray", font=("Arial", 14),
                           text="No data yet")
        return
    width, height = canvas.winfo_width(), canvas.winfo_height()
    strip = height / len(series)
    t0 = min(points[0][0] for _, points in series)
    t1 = max(points[-1][0] for _, points in series)
    span = max(t1 - t0, 1)
    for i, (name, points) in enumerate(series):
        top = i * strip
        low = min(v for _, v in points)
        high = max(v for _, v in points)
        if high == low:
            low, high = low - 1, high + 1
        canvas.create_line(0, top + strip, width, top + strip, fill="#333")
        canvas.create_text(5, top + 3, anchor="nw", fill="white", font=("Arial", 11),
                           text=f"{name}   {points[-1][1]:.1f}   (min {low:.1f}  max {high:.1f})")
        coords = []
        for t, v in points:
            coords.append((t - t0) / span * width)
            coords.append(top + strip - 4 - (v - low) / (high - low) * (strip - 24))
        if len(coords) >= 4:
            canvas.create_line(*coords, fill="lime", width=2)
    canvas.create_text(width - 5, height - 3, anchor="se", fill="gray", font=("Arial", 10),
                       text=f"{span:.0f} s")


graph_canvas = None


def open_graph():
    global graph_canvas
    if graph_canvas:
        graph_canvas.winfo_toplevel().lift()
        return
    window = tk.Toplevel(root)
    window.title("Live Graph")
    graph_canvas = tk.Canvas(window, width=800, height=600, bg="black", highlightthickness=0)
    graph_canvas.pack(fill="both", expand=True)

    def on_close():
        global graph_canvas
        graph_canvas = None
        window.destroy()
    window.protocol("WM_DELETE_WINDOW", on_close)


def parse_time(text):
    """Seconds from either our logs (plain seconds) or AutoEnginuity's (HH:MM:SS:ms)."""
    text = text.strip()
    if ":" not in text:
        return float(text)
    h, m, s, ms = (int(p) for p in text.split(":"))
    return h * 3600 + m * 60 + s + ms / 1000


def open_log():
    path = filedialog.askopenfilename(initialdir=LOG_DIR if os.path.isdir(LOG_DIR) else HERE,
                                      filetypes=[("CSV logs", "*.csv")])
    if not path:
        return
    with open(path, newline="", encoding="latin-1") as f:
        rows = [row for row in csv.reader(f) if row]
    header = [h.strip() for h in rows[0]]
    # AutoEnginuity logs have a Time column before every value column;
    # ours have one Time column first.
    series = []
    time_col = 0
    for col, name in enumerate(header):
        if name.startswith("Time"):
            time_col = col
            continue
        if not name:
            continue
        points = []
        for row in rows[1:]:
            try:
                points.append((parse_time(row[time_col]), float(row[col])))
            except (IndexError, ValueError):
                pass
        series.append((name, points))

    window = tk.Toplevel(root)
    window.title(os.path.basename(path))
    canvas = tk.Canvas(window, width=800, height=max(300, 120 * len(series)),
                       bg="black", highlightthickness=0)
    canvas.pack(fill="both", expand=True)
    canvas.bind("<Configure>", lambda e: draw_graph(canvas, series))


buttons = [
    ("Read Codes", read_codes),
    ("Clear Codes", clear_codes),
    ("Freeze Frame", read_freeze_frame),
    ("Readiness", read_readiness),
    ("Vehicle Info", read_vehicle_info),
    ("Save Report", save_report),
    ("Choose Gauges", choose_gauges),
    ("Live Graph", open_graph),
    ("Record Log", toggle_recording),
    ("Open Log", open_log),
]
for i, (text, command) in enumerate(buttons):
    button = tk.Button(button_frame, text=text, font=("Arial", 14), width=13, command=command)
    button.grid(row=i // 5, column=i % 5, padx=4, pady=4)
    if command is toggle_recording:
        record_button = button


def update():
    if connection.is_connected():
        status_label.config(text=f"Connected: {connection.protocol_name()}"
                                 + ("   ● RECORDING" if recording else ""), fg="lime")
    else:
        status_label.config(text="Not connected - check cable and ignition", fg="red")

    now = time.time()
    row = []
    for (name, cmd, unit, decimals), label in zip(shown, value_labels):
        response = connection.query(cmd)  # returns the latest value, doesn't block
        if response.is_null():
            label.config(text="--")
            row.append("")
            continue
        value = number(response.value, unit)
        label.config(text=f"{value:.{decimals}f}")
        row.append(f"{value:.{decimals}f}")
        points = history[name]
        points.append((now, value))
        while points[0][0] < now - GRAPH_SECONDS:
            points.popleft()

    if recording:
        recording[1].writerow([f"{now - recording[2]:.1f}"] + row)
    if graph_canvas:
        draw_graph(graph_canvas, [(g[0], list(history[g[0]])) for g in shown])

    root.after(REFRESH_MS, update)  # refresh twice a second


def on_close():
    stop_recording()
    connection.close()
    root.destroy()


build_gauges()
watch_shown()
root.protocol("WM_DELETE_WINDOW", on_close)
update()
root.mainloop()
