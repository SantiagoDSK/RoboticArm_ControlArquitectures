#!/usr/bin/env python3
# This code was generated with the help of Claude Opus 5.5 (Anthropic).
"""
pid_tool.py - v1.2
PC tool for the robotic arm (sketch brazo_pid_dc).

  Serial capture (Arduino connected)
    step      closed-loop position step -> CSV + metrics + plot
    openloop  open-loop PWM step        -> CSV for 'identify'
    log       record the serial output for N seconds

  Offline analysis (CSV only)
    analyze   metrics (rise, overshoot, settling, error, IAE) + PNG
    compare   overlay several responses and print a comparison table
    identify  fit the motor model from 'openloop' (least squares) and
              propose Kp, Ki, Kd, Kv with the SIMC rule
    zn        closed-loop Ziegler-Nichols table from Ku and Pu

Install:  pip install pyserial numpy matplotlib
Examples:
  python pid_tool.py step --port COM5 --joint 1 --from 60 --to 120 --gains "2 1 0.05" --name hombro_pid_a
  python pid_tool.py openloop --port COM5 --joint 0 --start -60 --pwm 35 --time 0.4
  python pid_tool.py identify openloop_j0.csv --joint 0 --friction 7
  python pid_tool.py compare hombro_pid_a.csv hombro_pid_b.csv --joint 1
  python pid_tool.py zn --ku 3.6 --pu 0.136
"""
import argparse
import csv
import math
import sys
import threading
import time

import numpy as np

COLS = ["t_ms", "sp0", "q0", "u0", "sp1", "q1", "u1"]


# Serial
class Board:
    """Serial link: '#' lines are printed, numeric lines are recorded."""

    def __init__(self, port, baud=115200, verbose=True):
        import serial  # pyserial
        self.ser = serial.serial_for_url(port, baud, timeout=0.05) if "://" in port \
            else serial.Serial(port, baud, timeout=0.05)
        self.verbose = verbose
        self.rows = []
        self.recording = False
        self._stop = False
        self._buf = b""
        self.th = threading.Thread(target=self._reader, daemon=True)
        time.sleep(2.0)  # the board may reset when the port opens
        self.ser.reset_input_buffer()
        self.th.start()

    def _reader(self):
        while not self._stop:
            data = self.ser.read(256)
            if not data:
                continue
            self._buf += data
            while b"\n" in self._buf:
                line, self._buf = self._buf.split(b"\n", 1)
                self._line(line.decode(errors="replace").strip())

    def _line(self, line):
        if not line:
            return
        if line[0].isdigit():
            if self.recording:
                try:
                    vals = [float(x) for x in line.split(",")]
                    if len(vals) == len(COLS):
                        self.rows.append(vals)
                except ValueError:
                    pass
        elif self.verbose and not line.startswith("t_ms"):
            print("  arduino>", line)

    def send(self, cmd, wait=0.05):
        self.ser.write((cmd + "\n").encode())
        self.ser.flush()
        time.sleep(wait)

    def start_log(self, every=1):
        self.rows = []
        self.recording = True
        self.send(f"l {every}")

    def stop_log(self):
        self.send("l 0", 0.2)
        self.recording = False
        return list(self.rows)

    def close(self):
        self._stop = True
        self.th.join(timeout=1)
        self.ser.close()


def save_csv(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(COLS)
        w.writerows(rows)
    print(f"CSV saved: {path}  ({len(rows)} samples)")


def load_csv(path):
    """Reads a CSV from this tool or a raw serial monitor dump."""
    rows = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or not line[0].isdigit():
                continue
            try:
                vals = [float(x) for x in line.split(",")]
            except ValueError:
                continue
            if len(vals) == len(COLS):
                rows.append(vals)
    if not rows:
        sys.exit(f"{path}: no data")
    a = np.array(rows)
    return {c: a[:, i] for i, c in enumerate(COLS)}


def joint_data(d, j):
    t = (d["t_ms"] - d["t_ms"][0]) / 1000.0
    return t, d[f"sp{j}"], d[f"q{j}"], d[f"u{j}"]


# Metrics
def step_metrics(t, sp, q, u, tol=1.0):
    """Step metrics for the first setpoint change in the log."""
    sp0 = sp[0]
    idx = np.where(np.abs(sp - sp0) > 0.5)[0]
    if len(idx) == 0:
        return None
    k = idx[0]
    # End of the ramp and end of this step (next setpoint change)
    still = np.where(np.abs(np.diff(sp[k:])) < 1e-6)[0]
    kr = k + (still[0] if len(still) else len(sp) - 1 - k)
    r = float(sp[kr])
    nxt = np.where(np.abs(sp[kr:] - r) > 0.5)[0]
    end = kr + nxt[0] if len(nxt) else len(sp)
    t, sp, q, u = t[:end], sp[:end], q[:end], u[:end]
    t0 = t[k]
    pre = (t >= t0 - 0.1) & (t < t0)
    y0 = float(np.mean(q[pre])) if pre.any() else float(q[k])
    D = r - y0
    if abs(D) < 1e-6:
        return None
    s = np.sign(D)
    tt, qq = t[k:] - t0, q[k:]
    frac = (qq - y0) / D

    def first_cross(f):
        i = np.where(frac >= f)[0]
        return float(tt[i[0]]) if len(i) else float("nan")

    t10, t90 = first_cross(0.1), first_cross(0.9)
    peak = float(qq[np.argmax(s * qq)])
    over_deg = max(0.0, s * (peak - r))
    band = max(0.02 * abs(D), tol)
    outside = np.where(np.abs(qq - r) > band)[0]
    settled = len(outside) == 0 or outside[-1] < len(qq) - 1
    ts = float(tt[outside[-1] + 1]) if len(outside) and settled else (0.0 if settled else float("nan"))
    tail = tt >= tt[-1] - 0.3
    ess = r - float(np.mean(qq[tail]))
    dt = np.diff(tt, prepend=tt[0])
    # IAE against the actual (ramped) setpoint
    iae = float(np.sum(np.abs(sp[k:] - qq) * dt))

    # Oscillation period (for ZN): mean-crossings with hysteresis
    win = tt > 0.2 * tt[-1]
    e = qq[win] - np.mean(qq[win])
    hyst = max(0.5 * tol, 0.02 * abs(D))
    zc_t, state = [], 0
    for ti, ei in zip(tt[win], e):
        if ei > hyst and state <= 0:
            if state < 0:
                zc_t.append(ti)
            state = 1
        elif ei < -hyst and state >= 0:
            if state > 0:
                zc_t.append(ti)
            state = -1
    pu = float(2 * np.mean(np.diff(zc_t))) if len(zc_t) >= 4 else float("nan")

    return dict(y0=y0, r=r, step=D, t_step=t0, rise=t90 - t10, t10=t10, t90=t90, peak=peak,
                overshoot_pct=100 * over_deg / abs(D), overshoot_deg=over_deg, band=band,
                settling=ts, ess=ess, iae=iae, umax=float(np.max(np.abs(u[k:]))), osc_period=pu)


def fmt_metrics(m):
    return (f"  step {m['y0']:.1f}° -> {m['r']:.1f}°  (Δ = {m['step']:+.1f}°)\n"
            f"  rise time 10-90 %         : {m['rise']*1000:.0f} ms\n"
            f"  overshoot                 : {m['overshoot_pct']:.1f} %  ({m['overshoot_deg']:.2f}°)\n"
            f"  settling time (±{m['band']:.1f}°)     : "
            + ("does NOT settle" if math.isnan(m['settling']) else f"{m['settling']*1000:.0f} ms") + "\n"
            f"  steady-state error        : {m['ess']:+.2f}°\n"
            f"  IAE                       : {m['iae']:.2f} °·s\n"
            f"  max |u|                   : {m['umax']:.0f} %"
            + ("" if math.isnan(m['osc_period']) else f"\n  oscillation period        : {m['osc_period']*1000:.0f} ms  (Pu if sustained)"))


def plot_response(t, sp, q, u, m, title, png):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(9, 6), sharex=True,
                                 gridspec_kw=dict(height_ratios=[3, 1.3]))
    a1.plot(t, sp, "--", color="#888", lw=1.5, label="setpoint")
    a1.plot(t, q, color="#1f6fb4", lw=1.8, label="measured angle")
    if m:
        a1.axhspan(m["r"] - m["band"], m["r"] + m["band"], color="#2ca02c", alpha=0.12,
                   label=f"band ±{m['band']:.1f}°")
        if not math.isnan(m["settling"]):
            a1.axvline(m["t_step"] + m["settling"], color="#2ca02c", lw=1, ls=":")
        txt = (f"rise {m['rise']*1000:.0f} ms · overshoot {m['overshoot_pct']:.1f} % · "
               + ("not settled" if math.isnan(m['settling']) else f"settling {m['settling']*1000:.0f} ms")
               + f" · ess {m['ess']:+.2f}°")
        a1.set_title(f"{title}\n{txt}", fontsize=10)
    else:
        a1.set_title(title, fontsize=10)
    a1.set_ylabel("angle (°)")
    a1.legend(loc="best", fontsize=8)
    a1.grid(alpha=0.3)
    a2.plot(t, u, color="#d62728", lw=1.2)
    a2.set_ylabel("PWM u (%)")
    a2.set_xlabel("time (s)")
    a2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(png, dpi=140)
    plt.close(fig)
    print(f"Plot saved: {png}")


def analyze_file(path, j, tol, title=None, plot=True):
    d = load_csv(path)
    t, sp, q, u = joint_data(d, j)
    m = step_metrics(t, sp, q, u, tol)
    print(f"\n{path}  (J{j})")
    print(fmt_metrics(m) if m else "  no setpoint change in the log")
    if plot:
        plot_response(t, sp, q, u, m, title or f"{path} - J{j}", path.rsplit(".", 1)[0] + ".png")
    return m


# Commands
def cmd_step(a):
    b = Board(a.port)
    j = a.joint
    try:
        if a.gains:
            b.send(f"k {j} {a.gains}")
        if a.kg is not None:
            b.send(f"g {j} {a.kg}")
        b.send(f"r {j} {a.rate}")
        b.send(f"s {j} {getattr(a, 'from')}")
        print(f"Moving J{j} to {getattr(a, 'from')}° ...")
        time.sleep(a.hold)
        b.start_log(1)
        time.sleep(0.3)
        b.send(f"s {j} {a.to}")
        time.sleep(a.hold)
        rows = b.stop_log()
        b.send("p", 0.3)
    finally:
        b.close()
    name = a.name or f"step_j{j}_{getattr(a, 'from'):g}_{a.to:g}"
    save_csv(name + ".csv", rows)
    analyze_file(name + ".csv", j, a.tol, title=f"{name}  (Kp Ki Kd = {a.gains or 'current'})")


def cmd_openloop(a):
    b = Board(a.port)
    j = a.joint
    try:
        b.send(f"r {j} 30")
        b.send(f"s {j} {a.start}")
        print(f"Moving J{j} to {a.start}° ...")
        time.sleep(a.settle)
        b.start_log(1)
        time.sleep(0.3)
        # The step is only valid if the joint is still before it
        pre = [r[2 + 3 * j] for r in b.rows]
        if len(pre) > 10 and (max(pre) - min(pre)) > 1.5:
            b.stop_log()
            print(f"\nERROR: joint J{j} is not still before the step "
                  f"(it moves {max(pre) - min(pre):.1f}° in 0.3 s): the PID is oscillating while holding.")
            print(f"       Lower the friction and widen the dead band in the Serial Monitor (e.g. 'f {j} 25' and "
                  f"'t {j} 1.5'), check that it stays still with 'e {j}' and repeat the test.")
            return
        b.send(f"o {j} {a.pwm}")
        time.sleep(a.time)
        b.send(f"o {j} 0", 0.4)
        rows = b.stop_log()
        b.send(f"s {j} {a.start}", 0.1)  # back to closed loop at the start position
    finally:
        b.close()
    name = a.name or f"openloop_j{j}"
    save_csv(name + ".csv", rows)
    print(f"Next: python pid_tool.py identify {name}.csv --joint {j} --friction <U_FRIC>")


def cmd_log(a):
    b = Board(a.port)
    try:
        for c in a.cmd or []:
            b.send(c)
        b.start_log(a.every)
        time.sleep(a.seconds)
        rows = b.stop_log()
    finally:
        b.close()
    save_csv(a.out, rows)


def cmd_analyze(a):
    analyze_file(a.csv, a.joint, a.tol)


def cmd_compare(a):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(10, 6.5), sharex=True,
                                 gridspec_kw=dict(height_ratios=[3, 1.3]))
    rows = []
    for i, path in enumerate(a.csv):
        d = load_csv(path)
        t, sp, q, u = joint_data(d, a.joint)
        m = step_metrics(t, sp, q, u, a.tol)
        if m:  # align at the step time
            t = t - m["t_step"]
        if i == 0:
            a1.plot(t, sp, "--", color="#888", lw=1.4, label="setpoint")
        label = path.rsplit(".", 1)[0]
        a1.plot(t, q, lw=1.7, label=label)
        a2.plot(t, u, lw=1.1, label=label)
        rows.append((label, m))
    a1.set_ylabel("angle (°)")
    a1.grid(alpha=0.3)
    a1.legend(fontsize=8)
    a1.set_title(f"Step response comparison - J{a.joint}")
    a2.set_ylabel("PWM u (%)")
    a2.set_xlabel("time from the step (s)")
    a2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(a.out, dpi=140)
    print(f"Plot saved: {a.out}\n")
    hdr = f"{'test':<28}{'rise ms':>10}{'overshoot %':>12}{'settle ms':>10}{'ess °':>8}{'IAE':>8}{'|u|max':>8}"
    print(hdr)
    print("-" * len(hdr))
    for label, m in rows:
        if not m:
            print(f"{label:<28}  (no step)")
            continue
        st = "  no" if math.isnan(m["settling"]) else f"{m['settling']*1000:.0f}"
        print(f"{label[:27]:<28}{m['rise']*1000:>10.0f}{m['overshoot_pct']:>12.1f}{st:>10}"
              f"{m['ess']:>8.2f}{m['iae']:>8.2f}{m['umax']:>8.0f}")


def cmd_identify(a):
    """
    Joint model (angle from the potentiometer):
        q(s)/u(s) = K*e^(-theta*s) / (s*(tau*s + 1))
    The speed response to a PWM step is fitted as a FOPDT (K, tau, theta)
    by least squares. SIMC tuning for an integrating process with delay
    (Skogestad, 2003):
        Kc = 1/(K*(tauc + theta)), tauI = 4*(tauc + theta), tauD = tau   (series)
        Kp = Kc*(1 + tauD/tauI), Ki = Kc/tauI, Kd = Kc*tauD              (parallel)
    tauc = desired closed-loop response time (default: theta).
    """
    d = load_csv(a.csv)
    t, sp, q, u = joint_data(d, a.joint)
    ts = float(np.median(np.diff(t)))
    # Open-loop step = PWM held constant for at least 80 ms
    n_hold = max(3, int(round(0.08 / ts)))
    k0 = None
    for i in range(1, len(u) - n_hold):
        if abs(u[i] - u[i - 1]) > 5 and abs(u[i]) > 5 and np.all(np.abs(u[i:i + n_hold] - u[i]) < 0.5):
            k0 = i
            break
    if k0 is None:
        sys.exit("No PWM step found in the log (a constant PWM for at least 80 ms)")
    u_step = float(u[k0])
    on = np.where(np.abs(u[k0:] - u_step) < 0.5)[0]
    k1 = k0 + on[-1] if len(on) else len(u) - 1  # end of the constant-PWM segment
    # Smoothed speed (~25 ms moving average)
    w = max(1, int(round(0.025 / ts)))
    qs = np.convolve(q, np.ones(w) / w, mode="same")
    v = np.gradient(qs, t)
    tt = t[k0:k1] - t[k0]
    pre_v = v[max(0, k0 - int(0.1 / ts)):k0]
    pre_q = q[max(0, k0 - int(0.3 / ts)):k0]
    if len(pre_q) and (np.max(pre_q) - np.min(pre_q) > 1.5 or np.max(np.abs(pre_v)) > 30):
        print(f"\nERROR: the joint was NOT still before the step (it moved {np.ptp(pre_q):.1f}°, "
              f"up to {np.max(np.abs(pre_v)):.0f} °/s). This test cannot be used for identification.")
        print("       Usually the PID is oscillating while holding: lower 'f' (friction) and raise 't'")
        print("       (dead band) until it stays still with 'e', and repeat the test.")
        sys.exit(1)
    vv = v[k0:k1] - np.mean(pre_v) if len(pre_v) else v[k0:k1]
    if tt[-1] < 0.15:
        print("WARNING: the PWM segment is very short; use a longer --time or a --start further from the limit")

    # FOPDT least-squares fit (grid on theta and tau, K in closed form)
    best = None
    for th in np.arange(0.0, min(0.15, 0.6 * tt[-1]), ts):
        x = np.clip(tt - th, 0.0, None)
        for ta in np.geomspace(0.005, 0.5, 80):
            m = 1.0 - np.exp(-x / ta)
            den = float(m @ m)
            if den <= 0:
                continue
            vs = float(m @ vv) / den
            err = float(np.sum((vv - vs * m) ** 2))
            if best is None or err < best[0]:
                best = (err, th, ta, vs)
    err, theta, tau, vss = best
    r2 = 1.0 - err / float(np.sum((vv - np.mean(vv)) ** 2))
    tail = vv[tt >= 0.6 * tt[-1]]
    variation = (float(np.max(tail)) - float(np.min(tail))) / abs(vss)

    u_eff = abs(u_step) - a.friction
    if u_eff <= 0:
        sys.exit("The test PWM does not exceed the given friction; repeat with more PWM")
    K = abs(vss) / u_eff
    K_raw = abs(vss) / abs(u_step)
    sign_ok = np.sign(vss) == np.sign(u_step)

    print(f"\nIdentification J{a.joint}  ({a.csv})")
    print(f"  step PWM                  : {u_step:+.1f} %   (assumed friction {a.friction:.1f} %, useful PWM {u_eff:.1f} %)")
    print(f"  steady-state speed        : {vss:+.1f} °/s")
    print(f"  sign                      : {'OK (PWM + -> angle +)' if sign_ok else 'INVERTED -> change MOTOR_SIGN'}")
    print(f"  K  (on useful PWM)        : {K:.3f} (°/s)/%     [without friction: {K_raw:.3f}]")
    print(f"  τ  (time constant)        : {tau*1000:.1f} ms")
    print(f"  θ  (dead time)            : {theta*1000:.1f} ms")
    print(f"  fit quality (R²)          : {r2:.2f}   variation at the end: {variation*100:.0f} %")
    if r2 < 0.85 or variation > 0.3:
        print("  WARNING: the speed does not settle well (peak, drop or noise). The model is")
        print("         approximate: repeat the test 3 times, compare K, τ and θ, and validate with 'step'.")
    if u_eff < 15:
        print(f"  WARNING: only {u_eff:.0f} % useful PWM above friction; more PWM gives a more reliable test.")

    # SIMC tuning (theta + half a control period)
    theta_eff = theta + 0.0025
    tauc = a.tauc if a.tauc else max(theta_eff, 0.03)
    Kc = 1.0 / (K * (tauc + theta_eff))
    tauI = 4.0 * (tauc + theta_eff)
    tauD = tau
    Kp = Kc * (1.0 + tauD / tauI)
    Ki = Kc / tauI
    Kd = Kc * tauD
    Kv = 1.0 / K
    print(f"\nSIMC tuning  (τc = {tauc*1000:.0f} ms; larger --tauc = softer, smaller = faster)")
    print(f"  Kc = {Kc:.3f}   τI = {tauI*1000:.0f} ms   τD = {tauD*1000:.0f} ms   (series form)")
    print(f"  Kp = {Kp:.3f} %/°")
    print(f"  Ki = {Ki:.3f} %/(°·s)")
    print(f"  Kd = {Kd:.4f} %·s/°")
    print(f"  Kv = {Kv:.4f} %/(°/s)   (speed feed-forward, command v)")
    print(f"  expected response: time constant ≈ {(tauc + theta_eff)*1000:.0f} ms")
    print(f"\n  On the Arduino:  k {a.joint} {Kp:.3f} {Ki:.3f} {Kd:.4f}   and   v {a.joint} {Kv:.4f}")
    print("  Validate it with 'step'. If it overshoots or vibrates, repeat with twice the --tauc.")

    # Fit plot
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    model = np.where(tt < theta, 0.0, vss * (1 - np.exp(-(tt - theta) / tau)))
    fig, ax = plt.subplots(figsize=(8, 4))
    ax.plot(tt * 1000, vv, label="measured speed (derivative of the pot)")
    ax.plot(tt * 1000, model, "--", label=f"model (least squares): K={K:.2f}, τ={tau*1000:.0f} ms, θ={theta*1000:.0f} ms, R²={r2:.2f}")
    ax.set_xlabel("time from the PWM step (ms)")
    ax.set_ylabel("speed (°/s)")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    ax.set_title(f"Identification J{a.joint} - {u_step:+.0f} % PWM step")
    fig.tight_layout()
    png = a.csv.rsplit(".", 1)[0] + "_ident.png"
    fig.savefig(png, dpi=140)
    print(f"\nPlot saved: {png}")


def cmd_zn(a):
    ku, pu = a.ku, a.pu
    print(f"Closed-loop Ziegler-Nichols  (Ku = {ku}, Pu = {pu*1000:.0f} ms)")
    print(f"{'':6}{'Kp':>9}{'Ti (s)':>10}{'Td (s)':>10}{'Ki':>10}{'Kd':>10}")
    for name, kp, ti, td in (("P", 0.5 * ku, None, None),
                             ("PI", 0.45 * ku, pu / 1.2, None),
                             ("PID", 0.6 * ku, pu / 2, pu / 8)):
        ki = kp / ti if ti else 0.0
        kd = kp * td if td else 0.0
        print(f"{name:6}{kp:9.3f}{(ti or 0):10.4f}{(td or 0):10.4f}{ki:10.3f}{kd:10.4f}")
    print("Parallel form for the k command:  Ki = Kp/Ti,  Kd = Kp·Td")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("step", help="closed-loop step")
    s.add_argument("--port", required=True)
    s.add_argument("--joint", type=int, required=True)
    s.add_argument("--from", type=float, required=True)
    s.add_argument("--to", type=float, required=True)
    s.add_argument("--gains", help='"kp ki kd" (default: current gains)')
    s.add_argument("--kg", type=float, help="gravity feed-forward")
    s.add_argument("--rate", type=float, default=0, help="ramp in °/s (0 = pure step)")
    s.add_argument("--hold", type=float, default=3.0, help="seconds at each position")
    s.add_argument("--tol", type=float, default=1.0)
    s.add_argument("--name")
    s.set_defaults(f=cmd_step)

    s = sub.add_parser("openloop", help="open-loop PWM step (identification)")
    s.add_argument("--port", required=True)
    s.add_argument("--joint", type=int, required=True)
    s.add_argument("--start", type=float, required=True, help="start position (°)")
    s.add_argument("--pwm", type=float, required=True, help="step PWM in % (signed)")
    s.add_argument("--time", type=float, default=0.35, help="seconds with the PWM applied")
    s.add_argument("--settle", type=float, default=2.5)
    s.add_argument("--name")
    s.set_defaults(f=cmd_openloop)

    s = sub.add_parser("log", help="record the log for N seconds")
    s.add_argument("--port", required=True)
    s.add_argument("--seconds", type=float, default=10)
    s.add_argument("--every", type=int, default=1)
    s.add_argument("--cmd", action="append", help="command to send first (repeatable)")
    s.add_argument("--out", default="log.csv")
    s.set_defaults(f=cmd_log)

    s = sub.add_parser("analyze", help="metrics and plot of a CSV")
    s.add_argument("csv")
    s.add_argument("--joint", type=int, required=True)
    s.add_argument("--tol", type=float, default=1.0)
    s.set_defaults(f=cmd_analyze)

    s = sub.add_parser("compare", help="compare several responses")
    s.add_argument("csv", nargs="+")
    s.add_argument("--joint", type=int, required=True)
    s.add_argument("--tol", type=float, default=1.0)
    s.add_argument("--out", default="comparison.png")
    s.set_defaults(f=cmd_compare)

    s = sub.add_parser("identify", help="identify the motor and propose gains")
    s.add_argument("csv")
    s.add_argument("--joint", type=int, required=True)
    s.add_argument("--friction", type=float, default=0.0, help="motor U_FRIC (%)")
    s.add_argument("--tauc", type=float, help="desired response time in s (default = θ, minimum 0.03)")
    s.set_defaults(f=cmd_identify)

    s = sub.add_parser("zn", help="closed-loop Ziegler-Nichols table")
    s.add_argument("--ku", type=float, required=True)
    s.add_argument("--pu", type=float, required=True, help="ultimate period in SECONDS")
    s.set_defaults(f=cmd_zn)

    a = p.parse_args()
    a.f(a)


if __name__ == "__main__":
    main()