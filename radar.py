r"""
B210 Proximity Radar - a short-range motion and distance radar at 2.45 GHz.

    python radar.py              live: B210 with two 2.4 GHz antennas, TX on RF A TX/RX, RX on RF B RX2
    python radar.py --sim        simulated room with a person walking towards / away from the radar
    python radar.py --sim --selftest    render the screen to PNG, print accuracy, and exit

It TRANSMITS only while the RADAR ON button is active, in short bursts (about 2 ms every ~35 ms) at a low,
capped power in the 2.4 GHz licence-free band. Every burst is a repeated chirp; TX and RX start on the same
tick of the board's clock, so the echo delay is distance. The static room is learnt and removed, so the
screen shows what MOVES: its distance, whether it approaches or moves away, and a proximity alarm.
"""
import os
import sys
import json
import time
import threading
import argparse
import collections
import numpy as np

import radar_dsp as rd

HERE = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser()
ap.add_argument("--sim", action="store_true")
ap.add_argument("--selftest", action="store_true")
ARGS = ap.parse_args()
SIM, SELFTEST = ARGS.sim, ARGS.selftest

import matplotlib
if SELFTEST:
    matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.widgets import Button, Slider
from matplotlib.patches import Rectangle, FancyBboxPatch

# ---------------------------------------------------------------- settings
CFG_PATH = os.path.join(HERE, "config.json")
CFG = {"fc_mhz": 2450.0, "fs_msps": 30.72, "tx_gain": 60.0, "rx_gain": 45.0, "alarm_m": 1.5,
       "sensitivity_db": 14.0, "max_range_m": 10.0}
TX_GAIN_CAP = 70.0          # B210 at TX gain 70 gives roughly -10 dBm (0.1 mW) peak; ~6 % duty cycle
try:
    with open(CFG_PATH, encoding="utf-8") as f:
        CFG.update({k: v for k, v in json.load(f).items() if k in CFG})
except Exception:
    pass
CFG["tx_gain"] = min(CFG["tx_gain"], TX_GAIN_CAP)


def save_cfg():
    try:
        with open(CFG_PATH, "w", encoding="utf-8") as f:
            json.dump(CFG, f, indent=1)
    except Exception:
        pass


RCFG = rd.RadarConfig(fs=CFG["fs_msps"] * 1e6, fc=CFG["fc_mhz"] * 1e6, max_range=CFG["max_range_m"])
CHIRP = rd.make_chirp(RCFG)
BURST = rd.make_burst(RCFG, CHIRP)


def tx_dbm(gain):
    """Rough peak output estimate of the B210 (about +10 dBm at full gain, 1 dB per dB of gain)."""
    return 10.0 - (89.75 - gain)


# ---------------------------------------------------------------- radio: timed TX/RX bursts
class Radio:
    """TX on RF A (TX/RX port), RX on RF B (RX2 port). Each frame: schedule an RX capture and a TX burst at
    the same device time, so the echo delay is fixed by the hardware, not by USB or Python timing."""

    def __init__(self):
        import uhd
        self.uhd = uhd
        self.usrp = uhd.usrp.MultiUSRP("type=b200")
        self.usrp.set_master_clock_rate(RCFG.fs)
        fs = RCFG.fs
        self.usrp.set_tx_rate(fs, 0)
        self.usrp.set_rx_rate(fs, 1)
        self.usrp.set_tx_antenna("TX/RX", 0)
        self.usrp.set_rx_antenna("RX2", 1)
        for fn, ch in (("set_tx_bandwidth", 0), ("set_rx_bandwidth", 1)):
            try:
                getattr(self.usrp, fn)(fs, ch)
            except Exception:
                pass
        for fn in ("set_rx_dc_offset", "set_rx_iq_balance"):
            try:
                getattr(self.usrp, fn)(True, 1)
            except Exception:
                pass
        # same LO frequency on both, no digital frequency shift (keeps TX and RX phase-locked)
        tr = uhd.types.TuneRequest(RCFG.fc)
        try:
            pol = uhd.types.TuneRequestPolicy
            tr.rf_freq_policy, tr.rf_freq = pol.manual, RCFG.fc
            tr.dsp_freq_policy, tr.dsp_freq = pol.manual, 0.0
        except Exception:
            pass
        self.usrp.set_tx_freq(tr, 0)
        self.usrp.set_rx_freq(tr, 1)
        self.set_gains(CFG["tx_gain"], CFG["rx_gain"])
        st = uhd.usrp.StreamArgs("fc32", "sc16"); st.channels = [0]
        self.tx = self.usrp.get_tx_stream(st)
        sr = uhd.usrp.StreamArgs("fc32", "sc16"); sr.channels = [1]
        self.rx = self.usrp.get_rx_stream(sr)
        self.usrp.set_time_now(uhd.types.TimeSpec(0.0))
        self.lead = 0.03
        self.errors = collections.Counter()
        self.buf = np.zeros((1, RCFG.burst_len), np.complex64)
        self.got = 0

    def set_gains(self, txg, rxg):
        self.usrp.set_tx_gain(min(float(txg), TX_GAIN_CAP), 0)
        self.usrp.set_rx_gain(float(rxg), 1)

    def frame(self):
        uhd = self.uhd
        t = self.usrp.get_time_now().get_real_secs() + self.lead
        cmd = uhd.types.StreamCMD(uhd.types.StreamMode.num_done)
        cmd.num_samps = RCFG.burst_len
        cmd.stream_now = False
        cmd.time_spec = uhd.types.TimeSpec(t)
        self.rx.issue_stream_cmd(cmd)
        md = uhd.types.TXMetadata()
        md.start_of_burst, md.end_of_burst, md.has_time_spec = True, True, True
        md.time_spec = uhd.types.TimeSpec(t)
        self.tx.send(BURST.reshape(1, -1), md)
        got, rmd = 0, uhd.types.RXMetadata()
        while got < RCFG.burst_len:
            k = self.rx.recv(self.buf[:, got:], rmd, self.lead + 0.5)
            if rmd.error_code != uhd.types.RXMetadataErrorCode.none:
                self.errors[str(rmd.error_code).split(".")[-1]] += 1
                if rmd.error_code == uhd.types.RXMetadataErrorCode.late:
                    self.lead = min(0.1, self.lead + 0.01)
                break
            if k == 0:
                break
            got += k
        amd = uhd.types.TXAsyncMetadata()
        while self.tx.recv_async_msg(amd, 0.0):
            ev = str(amd.event_code).split(".")[-1]
            if ev not in ("burst_ack",):
                self.errors["tx_" + ev] += 1
        self.got = got
        return self.buf[0, :got].copy() if got >= 8 * RCFG.P else None     # partial bursts are still used


# ---------------------------------------------------------------- engine
class Engine:
    HIST_S = 12.0

    def __init__(self):
        self.radio = None if SIM else Radio()
        self.room = rd.SimRoom(RCFG, CHIRP, seed=2, jitter_deg=0.5) if SIM else None
        self.proc = rd.RangeProcessor(RCFG, CHIRP)
        self.det = rd.Detector(RCFG, threshold_db=CFG["sensitivity_db"], alarm_m=CFG["alarm_m"])
        self.lock = threading.Lock()
        self.on = SIM                          # live: OFF until the user presses RADAR ON
        self.running = True
        self.out = {}
        self.rows = collections.deque()        # (t, moving dB row)
        self.track = collections.deque()       # (t, r)
        self.vbuf = collections.deque(maxlen=9)
        self.rbuf = collections.deque(maxlen=11)       # ~0.4 s of track ranges: median = steady readout
        self.fps = 0.0
        self.t0 = time.time()
        self.true_r = None
        if not SELFTEST:
            threading.Thread(target=self._loop, daemon=True).start()

    def now(self):
        return self.room.t if SIM else time.time() - self.t0

    def step(self):
        if SIM:
            x, self.true_r = self.room.burst(0.035)
        else:
            x = self.radio.frame()
        if x is None:
            return
        prof = self.proc.profile(x)
        if prof is None:
            return
        t = self.now()
        with self.lock:
            out = self.det.update(prof, t)
            self.out = out
            if out.get("state") == "running":
                row = 10 * np.log10(out["moving"] + 1e-3)
                self.rows.append((t, row))
                if out.get("r") is not None:
                    self.rbuf.append(out["r"])
                    out["r_show"] = float(np.median(self.rbuf))
                    out["alarm"] = out["r_show"] <= self.det.alarm_m
                    self.track.append((t, out["r_show"]))
                    self.vbuf.append(out["v"])
                else:
                    self.rbuf.clear()
                while self.rows and t - self.rows[0][0] > self.HIST_S:
                    self.rows.popleft()
                while self.track and t - self.track[0][0] > self.HIST_S:
                    self.track.popleft()

    def _loop(self):
        n, t_last = 0, time.time()
        while self.running:
            if not self.on:
                time.sleep(0.05); continue
            try:
                self.step()
            except Exception as ex:
                print("radar error:", repr(ex)); time.sleep(0.3)
            if SIM:
                time.sleep(0.03)
            n += 1
            if time.time() - t_last > 1.0:
                self.fps = n / (time.time() - t_last); n, t_last = 0, time.time()

    def speed(self):
        """Displayed speed: median of the last few track speeds (steady readout)."""
        return float(np.median(self.vbuf)) if self.vbuf else None

    def stop(self):
        self.on = False
        self.running = False


# ---------------------------------------------------------------- GUI
FIG_BG, PANEL, PANEL_E = "#04070c", "#0a1119", "#1c2d3f"
INK, SUBINK = "#dbe7f3", "#8097ad"
HEAD_BG, ACCENT, ACCENT2, LOGO = "#071320", "#1fb6ff", "#ffb027", "#7fe3ff"
OK_C, WARN_C, ALARM_C, GRID = "#1ed47f", "#ffb027", "#ff4d4d", "#13202c"

plt.rcParams.update({"figure.facecolor": FIG_BG, "savefig.facecolor": FIG_BG, "text.color": INK,
                     "axes.edgecolor": PANEL_E, "font.size": 9})
fig = plt.figure(figsize=(15, 8.2))
fig.canvas.manager.set_window_title("B210 Proximity Radar" + (" - SIMULATION" if SIM else ""))
eng = Engine()


def dark(ax):
    ax.set_facecolor(PANEL)
    ax.tick_params(colors=SUBINK, labelsize=7.5)
    for s in ax.spines.values():
        s.set_color(PANEL_E)


axh = fig.add_axes([0, 0.945, 1, 0.055]); axh.axis("off"); axh.set_xlim(0, 100); axh.set_ylim(0, 1)
axh.add_patch(Rectangle((0, 0), 100, 1, fc=HEAD_BG, ec="none"))
axh.add_patch(Rectangle((0, 0), 100, 0.04, fc=ACCENT, ec="none"))
axh.text(1.1, 0.62, "B210", color=LOGO, fontsize=16, weight="bold", va="center")
axh.text(6.2, 0.64, "Proximity Radar", color="white", fontsize=14, weight="bold", va="center")
axh.text(6.2, 0.24, f"{RCFG.fc / 1e9:.2f} GHz chirp, {RCFG.bw / 1e6:.0f} MHz  ·  TX RF A TX/RX → RX RF B RX2  ·  "
         + ("SIMULATION: a person walking towards / away from the radar" if SIM else "live"),
         color=ACCENT, fontsize=8.5, va="center")
pill = axh.add_patch(FancyBboxPatch((82, 0.2), 16.5, 0.6, boxstyle="round,pad=0.02", fc="#2a3644", ec="none"))
pill_t = axh.text(90.25, 0.5, "", color="white", fontsize=10, weight="bold", ha="center", va="center")

ax_rt = fig.add_axes([0.045, 0.43, 0.58, 0.475]); dark(ax_rt)
ax_pr = fig.add_axes([0.045, 0.07, 0.58, 0.29]); dark(ax_pr)
ax_g = fig.add_axes([0.66, 0.43, 0.32, 0.475]); ax_g.axis("off"); ax_g.set_xlim(0, 1); ax_g.set_ylim(0, 1)

# controls
ax_on = fig.add_axes([0.66, 0.335, 0.155, 0.06]); b_on = Button(ax_on, "")
ax_rl = fig.add_axes([0.825, 0.335, 0.155, 0.06]); b_rl = Button(ax_rl, "Re-learn room")
for b in (b_on, b_rl):
    b.label.set_fontsize(9.5); b.label.set_weight("bold")
b_rl.ax.set_facecolor("#101d2a"); b_rl.color, b_rl.hovercolor = "#101d2a", "#15344a"; b_rl.label.set_color(INK)
sl = {}
for i, (key, label, lo, hi, step) in enumerate((("tx_gain", "TX gain (capped)", 30, TX_GAIN_CAP, 1),
                                                ("rx_gain", "RX gain", 0, 70, 1),
                                                ("alarm_m", "Alarm within (m)", 0.5, 5.0, 0.1),
                                                ("sensitivity_db", "Threshold (dB)", 6, 25, 0.5))):
    a = fig.add_axes([0.745, 0.27 - i * 0.045, 0.2, 0.022])
    s = Slider(a, label, lo, hi, valinit=CFG[key], valstep=step)
    s.label.set_color(INK); s.label.set_fontsize(7.8); s.valtext.set_color(INK); s.valtext.set_fontsize(7.8)
    s.poly.set_color(ACCENT); a.set_facecolor(PANEL_E)
    sl[key] = s


def on_slider(key):
    def f(v):
        CFG[key] = float(v); save_cfg()
        if key in ("tx_gain", "rx_gain") and eng.radio:
            eng.radio.set_gains(CFG["tx_gain"], CFG["rx_gain"])
        eng.det.alarm_m = CFG["alarm_m"]
        eng.det.threshold_db = CFG["sensitivity_db"]
    return f


for k, s in sl.items():
    s.on_changed(on_slider(k))


def on_toggle(_):
    eng.on = not eng.on
    if eng.on:
        with eng.lock:
            eng.det.recalibrate()      # fresh range-zero and room each time the radar starts


b_on.on_clicked(on_toggle)
b_rl.on_clicked(lambda e: eng.det.relearn())

diag = fig.text(0.66, 0.06, "", color=SUBINK, fontsize=7.4, family="monospace", va="bottom")


def top_pr(out):
    return max(30.0, float(np.max(10 * np.log10(out["moving"] + 1e-3))) + 5)


def draw():
    with eng.lock:
        out = dict(eng.out)
        rows = list(eng.rows)
        track = list(eng.track)
        v = eng.speed()
    R = RCFG.max_range
    t_now = eng.now()
    on = eng.on
    # header pill and ON button
    pill.set_facecolor(ALARM_C if (on and not SIM) else ("#1d6b49" if SIM else "#2a3644"))
    pill_t.set_text("TRANSMITTING" if (on and not SIM) else ("SIMULATION" if SIM else "RADAR OFF"))
    b_on.label.set_text("RADAR OFF" if on else "RADAR ON")
    b_on.ax.set_facecolor(ALARM_C if on else "#1d6b49"); b_on.color = b_on.hovercolor = b_on.ax.get_facecolor()
    b_on.label.set_color("white")

    # range-time map
    ax_rt.clear(); dark(ax_rt)
    if rows:
        img = np.array([r for _, r in rows]).T
        # each moment scaled to its own strongest echo and only the top 8 dB shown: the echo of one person is
        # several metres wide at this bandwidth, its peak is what locates them. Quiet moments stay dark.
        lin = 10 ** (img / 10)                                   # smooth over ~0.2 s for display only
        k = 6
        if lin.shape[1] > k:
            cs = np.cumsum(np.pad(lin, ((0, 0), (k - 1, 0)), mode="edge"), axis=1)
            lin = (cs[:, k - 1:] - np.pad(cs, ((0, 0), (1, 0)))[:, :-k]) / k
        img = 10 * np.log10(lin)
        top = np.maximum(img.max(axis=0, keepdims=True), CFG["sensitivity_db"] + 8)
        img = img - top
        ax_rt.imshow(img, aspect="auto", origin="lower", cmap="magma", vmin=-7, vmax=0,
                     extent=[rows[0][0] - t_now, 0, 0, R], interpolation="bilinear")
    if track:
        tt = np.array([a for a, _ in track]) - t_now; rr = np.array([b for _, b in track])
        ax_rt.plot(tt, rr, ".", color="#39e6ff", ms=3, alpha=0.95, label="tracked distance")
    if SIM and eng.true_r is not None and rows and len(rows) > 2:
        tt = np.linspace(rows[0][0], t_now, 200)
        ax_rt.plot(tt - t_now, eng.room.person_range(tt), color="white", lw=1.2, ls=":", alpha=0.9,
                   label="true path (simulation)")
        ax_rt.legend(loc="upper left", fontsize=7, facecolor=PANEL, edgecolor=PANEL_E, labelcolor=INK)
    ax_rt.axhline(CFG["alarm_m"], color=ALARM_C, lw=1.0, ls="--")
    ax_rt.text(-Engine.HIST_S + 0.15, CFG["alarm_m"] + 0.12, "alarm", color=ALARM_C, fontsize=7)
    ax_rt.set_xlim(-Engine.HIST_S, 0); ax_rt.set_ylim(0, R)
    ax_rt.set_xlabel("seconds ago", color=SUBINK, fontsize=8); ax_rt.set_ylabel("distance (m)", color=SUBINK, fontsize=8)
    ttl = "What moves, and how far  (bright = strongest movement echo; dots = tracked distance)"
    if SIM:
        ttl += "   ·   dotted = true path of the simulated person"
    ax_rt.set_title(ttl, color=LOGO, fontsize=9, loc="left", weight="bold")

    # current profile
    ax_pr.clear(); dark(ax_pr)
    rng = eng.det.ranges
    if "moving" in out:
        mv = out["moving"]
        pk = max(float(mv.max()), 10 ** (CFG["sensitivity_db"] / 10) * 3)
        ax_pr.fill_between(rng, mv / pk, color=ACCENT, alpha=0.35)
        ax_pr.plot(rng, mv / pk, color=ACCENT, lw=1.4, label="movement echo (power)")
        st = out["static"] ** 2
        ax_pr.plot(rng, st / st.max(), color="#53657a", lw=1.0, label="static room (learnt, removed)")
        ax_pr.axhline(10 ** (CFG["sensitivity_db"] / 10) / pk, color=ACCENT2, lw=0.9, ls="--", label="threshold")
        if out.get("det_r") is not None:
            ax_pr.axvline(out["det_r"], color=OK_C, lw=1.6, alpha=0.9, label=f"detected {out['det_r']:.1f} m")
        ax_pr.legend(loc="upper right", fontsize=7, facecolor=PANEL, edgecolor=PANEL_E, labelcolor=INK)
    elif out.get("state"):
        ax_pr.text(0.5, 0.5, out["state"].upper() + "...", color=ACCENT2, ha="center", va="center",
                   transform=ax_pr.transAxes, fontsize=12, weight="bold")
    else:
        ax_pr.text(0.5, 0.5, "Press RADAR ON to start (it transmits only while on)", color=SUBINK,
                   ha="center", va="center", transform=ax_pr.transAxes, fontsize=11)
    ax_pr.set_xlim(0, R); ax_pr.set_ylim(0, 1.08)
    ax_pr.grid(color=GRID, lw=0.6)
    ax_pr.set_xlabel("distance (m)", color=SUBINK, fontsize=8); ax_pr.set_ylabel("relative power", color=SUBINK, fontsize=8)
    ax_pr.set_title("Now", color=LOGO, fontsize=9, loc="left", weight="bold")

    # gauge / readout
    ax_g.clear(); ax_g.axis("off"); ax_g.set_xlim(0, 1); ax_g.set_ylim(0, 1)
    r = out.get("r_show")
    alarm = bool(out.get("alarm")) and on
    col = ALARM_C if alarm else (OK_C if r is not None else SUBINK)
    ax_g.add_patch(FancyBboxPatch((0.0, 0.0), 1.0, 1.0, boxstyle="round,pad=0.0,rounding_size=0.03",
                                  fc="#3a0d12" if alarm else PANEL, ec=col, lw=2))
    ax_g.text(0.5, 0.9, "NEAREST MOVEMENT", color=SUBINK, ha="center", fontsize=10, weight="bold")
    ax_g.text(0.5, 0.66, f"{r:.1f} m" if r is not None else "—", color=col, ha="center", va="center",
              fontsize=44, weight="bold")
    if r is not None and v is not None:
        if v < -0.15:
            s, c2 = f"▼ approaching  {abs(v):.1f} m/s", ACCENT2
        elif v > 0.15:
            s, c2 = f"▲ moving away  {v:.1f} m/s", ACCENT
        else:
            s, c2 = "● about still", SUBINK
        ax_g.text(0.5, 0.45, s, color=c2, ha="center", fontsize=13, weight="bold")
    elif on:
        ax_g.text(0.5, 0.45, "nothing moving in range", color=SUBINK, ha="center", fontsize=12)
    # proximity bar
    ax_g.add_patch(Rectangle((0.08, 0.2), 0.84, 0.07, fc="#14202c", ec="none"))
    ax_g.add_patch(Rectangle((0.08, 0.2), 0.84 * min(1, CFG["alarm_m"] / R), 0.07, fc="#4a1a20", ec="none"))
    if r is not None:
        ax_g.add_patch(Rectangle((0.08 + 0.84 * min(1, r / R) - 0.008, 0.17), 0.016, 0.13, fc=col, ec="none"))
    ax_g.text(0.08, 0.13, "0 m", color=SUBINK, fontsize=7.5); ax_g.text(0.92, 0.13, f"{R:.0f} m", color=SUBINK,
                                                                       fontsize=7.5, ha="right")
    if alarm:
        ax_g.text(0.5, 0.05, f"⚠  TOO CLOSE  (< {CFG['alarm_m']:.1f} m)", color=ALARM_C, ha="center",
                  fontsize=13, weight="bold")

    # diagnostics
    err = eng.radio.errors if eng.radio else {}
    errs = ", ".join(f"{k} {n}" for k, n in err.items()) or "none"
    diag.set_text(
        f"range resolution {RCFG.res:.1f} m (two objects closer than this merge); one mover ±0.3 m\n"
        f"frames/s {eng.fps:4.1f}   direct path {out.get('direct_db', float('nan')):6.1f} dB   "
        f"oscillator jitter {out.get('jitter_deg', float('nan')):.2f}°\n"
        f"TX ≈ {tx_dbm(CFG['tx_gain']):.0f} dBm peak (estimate), ~{100 * RCFG.burst_len / RCFG.fs / 0.035:.0f}% duty"
        f"   ·   errors: {errs}")


if SELFTEST:
    errs, sign_ok, n_walk, shots = [], 0, 0, {}
    for k in range(620):
        eng.step()
        o = eng.out
        if o.get("r_show") is not None and eng.true_r is not None:
            errs.append(o["r_show"] - eng.true_r)
            tv = (eng.room.person_range(eng.room.t + 0.005) - eng.room.person_range(eng.room.t - 0.005)) / 0.01
            vv = eng.speed()
            if abs(tv) > 0.3 and vv is not None:
                n_walk += 1; sign_ok += np.sign(vv) == np.sign(tv)
        for name, cond in (("approach", lambda: o.get("r") and 2.0 < o["r"] < 4.5 and (eng.speed() or 0) < -0.2),
                           ("alarm", lambda: o.get("alarm"))):
            if name not in shots and k > 350 and cond():
                draw(); shots[name] = os.path.join(HERE, f"selftest_radar_{name}.png"); fig.savefig(shots[name], dpi=92)
    e = np.array(errs)
    print(f"tracked {len(e)} frames: range error mean {e.mean():+.2f} m, rms {np.sqrt((e ** 2).mean()):.2f} m, "
          f"within 0.75 m {100 * np.mean(np.abs(e) < 0.75):.0f}%; direction right {100 * sign_ok / max(1, n_walk):.0f}% while walking")
    for k, v in shots.items():
        print("wrote", v)
    sys.exit(0)

plt.ion(); plt.show()
try:
    fig.canvas.manager.window.showMaximized()
except Exception:
    pass
while plt.fignum_exists(fig.number):
    try:
        draw()
    except Exception as ex:
        print("draw error:", repr(ex))
    fig.canvas.draw_idle()
    plt.pause(0.12)
eng.stop()                    # window closed: stop transmitting
