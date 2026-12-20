"""
Proximity radar signal processing (no radio code; the same functions run on live and simulated data).

Waveform: a linear chirp (LFM) of P samples, repeated N times in one short burst. TX and RX start
on the same device-clock tick, so every echo is a delayed, phase-rotated copy of the chirp.

  burst ─► average the N periods (noise down by N) ─► matched filter (FFT x conj(chirp) x window)
        ─► zero-padded inverse FFT = complex range profile (interpolated)
        ─► divide by the direct path (TX antenna → RX antenna leakage): sets range zero AND removes any
           LO phase / gain drift between TX and RX, frame by frame
        ─► background = slow average of the profiles (walls, furniture); moving = profile - background
        ─► detection (threshold over the noise floor), nearest target, alpha-beta tracker → range and speed
"""
import numpy as np

C = 299_792_458.0


class RadarConfig:
    def __init__(self, fs=32e6, fc=2.45e9, period=1024, n_periods=64, frac_bw=0.85, upsample=16,
                 max_range=15.0):
        self.fs, self.fc, self.P, self.N = float(fs), float(fc), int(period), int(n_periods)
        self.bw = frac_bw * self.fs
        self.up = int(upsample)
        self.max_range = float(max_range)
        self.lam = C / self.fc
        self.res = C / (2 * self.bw)                       # range resolution (two targets apart)
        self.dr = C / (2 * self.fs) / self.up              # range per interpolated bin
        self.burst_len = (self.N + 2) * self.P             # +1 period of lead-in, +1 of tail


def make_chirp(cfg, amp=0.7):
    """One period of the chirp: frequency sweeps -B/2 .. +B/2 linearly over P samples."""
    n = np.arange(cfg.P)
    k = cfg.bw / cfg.fs / cfg.P                            # sweep rate in cycles/sample^2
    phase = 2 * np.pi * (-cfg.bw / cfg.fs / 2 * n + 0.5 * k * n ** 2)
    return (amp * np.exp(1j * phase)).astype(np.complex64)


def make_burst(cfg, chirp):
    return np.tile(chirp, cfg.N + 2).astype(np.complex64)


class RangeProcessor:
    def __init__(self, cfg, chirp):
        self.cfg = cfg
        S = np.fft.fft(chirp)
        f = np.fft.fftfreq(cfg.P, 1 / cfg.fs)
        inband = np.abs(f) <= cfg.bw / 2
        w = np.zeros(cfg.P)
        w[inband] = 0.8 + 0.2 * np.cos(np.pi * f[inband] / (cfg.bw / 2))      # mild taper: narrow echoes
        self.H = np.conj(S) / (np.abs(S) ** 2 + 1e-12) * w   # matched/inverse filter, low sidelobes
        self.npad = cfg.P * cfg.up

    def profile(self, burst_rx):
        """Complex range profile (interpolated, circular) from one received burst."""
        cfg = self.cfg
        x = np.asarray(burst_rx[cfg.P:cfg.P * (cfg.N + 1)], np.complex64)
        k = len(x) // cfg.P                                 # a burst cut short (USB) still counts
        if k < max(4, cfg.N // 4):
            return None
        avg = x[:k * cfg.P].reshape(k, cfg.P).mean(axis=0)
        Y = np.fft.fft(avg) * self.H
        h = cfg.P // 2
        Yp = np.concatenate([Y[:h], np.zeros(self.npad - cfg.P, complex), Y[h:]])
        return np.fft.ifft(Yp) * cfg.up


class Detector:
    """Direct-path calibration, oscillator-drift correction, clutter removal, detection and tracking."""

    def __init__(self, cfg, alpha_bg=0.02, threshold_db=14.0, alarm_m=1.5):
        self.cfg = cfg
        self.alpha_bg = alpha_bg
        self.threshold_db = threshold_db
        self.alarm_m = alarm_m
        self.alpha_r = 0.25
        nb = int(cfg.max_range / cfg.dr) + 1
        self.nb = nb
        self.ranges = np.arange(nb) * cfg.dr
        # noise reference: 300-1500 m (nothing reflects strongly from there indoors)
        self.noise_idx = np.arange(int(300 / cfg.dr), min(int(1500 / cfg.dr), cfg.P * cfg.up // 2))
        # drift reference: the direct path, +/-1 m around it
        self.dp_idx = np.arange(-int(1.0 / cfg.dr), int(1.0 / cfg.dr) + 1)
        self.recalibrate()

    def relearn(self):
        """Forget the background (walls, furniture) and the track; keeps the range-zero calibration."""
        self.bg = self.bgn = self.bgd = None
        self.trk = None
        self.noise = None
        self.g_ph = self.g_rate = self.g_amp = None
        self.last = {}
        self._prev = None
        self._hist = []

    def recalibrate(self):
        self.d0, self._d0_acc, self._n_cal = None, None, 0
        self.relearn()

    def update(self, prof, t):
        """prof: complex interpolated range profile; t: time in s. Returns a result dict."""
        cfg = self.cfg
        n = len(prof)
        if self.d0 is None:                               # 1. find the direct path (range zero), 10 frames
            mag = np.abs(prof)
            self._d0_acc = mag if self._d0_acc is None else self._d0_acc + mag
            self._n_cal += 1
            if self._n_cal < 10:
                return dict(state="calibrating", t=t)
            self.d0 = int(np.argmax(self._d0_acc))
        p = prof[(self.d0 + np.arange(self.nb)) % n]       # 0 .. max_range
        pn = prof[(self.d0 + self.noise_idx) % n]          # noise region
        pd = prof[(self.d0 + self.dp_idx) % n]             # direct path region
        direct_db = float(20 * np.log10(abs(prof[self.d0]) + 1e-20))
        if self.bg is None:
            self.bg, self.bgn, self.bgd = p.copy(), pn.copy(), pd.copy()
            return dict(state="learning", t=t, static=np.abs(p), direct_db=direct_db)
        # 2. oscillator drift: TX and RX oscillators drift slowly against each other, which multiplies the
        #    whole picture by one complex number g. Measure g on the direct path and follow its phase with an
        #    alpha-beta filter: it follows a steady drift without lag, but ignores fast changes such as a
        #    person's echo (whose phase spins ~100x faster).
        gi = np.vdot(self.bgd, pd) / (np.vdot(self.bgd, self.bgd) + 1e-30)
        ph, amp = float(np.angle(gi)), float(abs(gi))
        if self.g_ph is None:
            self.g_ph, self.g_rate, self.g_amp = ph, 0.0, amp
        else:
            pred = self.g_ph + self.g_rate
            res = (ph - pred + np.pi) % (2 * np.pi) - np.pi
            self.g_ph = pred + 0.15 * res
            self.g_rate += 0.01 * res
            self.g_amp = 0.9 * self.g_amp + 0.1 * amp
        jit = (ph - self.g_ph + np.pi) % (2 * np.pi) - np.pi  # this frame's fast phase jitter
        if self.trk is None or self.trk["r"] > 3.0:          # only when nobody is close (else their echo
            self.jitter_deg = (0.98 * getattr(self, "jitter_deg", abs(np.degrees(jit)))   # disturbs it)
                               + 0.02 * abs(np.degrees(jit)))
        # (measured for the screen; not removed frame by frame: a person's echo would disturb that)
        g = self.g_amp * np.exp(1j * self.g_ph)
        p, pn, pd = p / g, pn / g, pd / g
        # 3. clutter removal: moving = picture - learnt background
        m, mn = p - self.bg, pn - self.bgn
        a = self.alpha_bg
        self.bg = (1 - a) * self.bg + a * p
        self.bgn = (1 - a) * self.bgn + a * pn
        self.bgd = (1 - a) * self.bgd + a * pd
        e = np.abs(m) ** 2
        nz = float(np.median(np.abs(mn) ** 2) / np.log(2)) + 1e-20
        self.noise = nz if self.noise is None else 0.9 * self.noise + 0.1 * nz
        snr = 10 * np.log10(e / self.noise + 1e-12)
        # 4. detection: the strongest moving echo above the threshold, outside the antenna blind zone
        blind = int(0.4 / cfg.dr)
        cand = [i for i in range(max(1, blind), self.nb - 1)
                if snr[i] > self.threshold_db and e[i] >= e[i - 1] and e[i] >= e[i + 1]]
        det_r = det_snr = None
        if cand:
            i = max(cand, key=lambda k: e[k])
            a1, b1, c1 = e[i - 1], e[i], e[i + 1]
            den = a1 - 2 * b1 + c1
            frac = 0.5 * (a1 - c1) / den if den != 0 else 0.0
            det_r = (i + float(np.clip(frac, -0.5, 0.5))) * cfg.dr
            det_snr = float(snr[i])
        # Doppler from the echo's phase: moving lambda/2 (6 cm) turns it one full circle
        v_ph = None
        if det_r is not None and self._prev is not None and abs(self._prev[0] - i) <= 3 and t > self._prev[2]:
            dphi = float(np.angle(m[i] * np.conj(self._prev[1])))
            v_ph = -cfg.lam * dphi / (4 * np.pi * (t - self._prev[2]))
        self._prev = (i, m[i], t) if det_r is not None else None
        self._track(det_r, t, v_ph)
        out = dict(state="running", t=t, static=np.abs(p), moving=e / self.noise, snr=snr,
                   det_r=det_r, det_snr=det_snr, direct_db=direct_db,
                   jitter_deg=float(getattr(self, "jitter_deg", float("nan")) * 1.25))      # mean |x| -> rms
        if self.trk and self.trk["hits"] >= 3:
            out.update(r=self.trk["r"], v=self.trk["v"], alarm=self.trk["r"] <= self.alarm_m)
        else:
            out.update(r=None, v=None, alarm=False)
        self.last = out
        return out

    def _track(self, z, t, v_ph=None):
        """Range: smoothed track with gating. Speed (positive = moving away): the phase Doppler, unwrapped
        with the range trend of the last 0.8 s (phase alone is ambiguous beyond ~0.9 m/s at 28 frames/s)."""
        tr = self.trk
        if z is not None:
            self._hist.append((t, z))
        self._hist = [(tt, zz) for tt, zz in self._hist if t - tt < 0.8]
        if tr is None:
            if z is not None:
                self.trk = dict(r=z, v=0.0, t=t, hits=1, miss_t=t)
            return
        dt = max(1e-3, t - tr["t"])
        rp = tr["r"] + tr["v"] * dt
        if z is not None and abs(z - rp) < 1.5 + 2.0 * dt:
            tr["r"] = rp + self.alpha_r * (z - rp)            # 0.25: steady, still quick
            tr["hits"] += 1
            tr["miss_t"] = t
            v_tr = tr["v"]
            if len(self._hist) >= 8:                       # range trend: least-squares slope
                tt = np.array([h[0] for h in self._hist]); zz = np.array([h[1] for h in self._hist])
                v_tr = float(np.polyfit(tt - tt.mean(), zz, 1)[0])
            v = v_tr
            if v_ph is not None:
                amb = self.cfg.lam / (2 * dt)              # phase-Doppler ambiguity step
                # speed changes smoothly: unwrap against the previous speed; if that disagrees with the
                # range trend for > 0.5 s, re-anchor on the trend
                ref = tr["v"] if tr.get("anch", 0) < 0.5 else v_tr
                v = v_ph + round((ref - v_ph) / amb) * amb
                tr["anch"] = (tr.get("anch", 0) + dt) if abs(v - v_tr) > 0.45 * amb else 0.0
                if ref is v_tr:
                    tr["anch"] = 0.0
            tr["v"] = float(np.clip(0.5 * tr["v"] + 0.5 * v, -4, 4))
        else:
            tr["r"] = rp
            tr["v"] *= 0.9
            if z is not None and t - tr["miss_t"] > 0.4:  # jump to a new target
                self.trk = dict(r=z, v=0.0, t=t, hits=1, miss_t=t)
                return
        tr["t"] = t
        if t - tr["miss_t"] > 1.0:
            self.trk = None


# ------------------------------------------------------------------ simulated room
class SimRoom:
    """Direct path, static furniture and walls, one person walking towards / away from the radar,
    an unknown system delay, LO phase drift between TX and RX, and receiver noise."""

    def __init__(self, cfg, chirp, seed=0, direct=0.08, jitter_deg=1.0, drift_rad_s=0.02):
        self.cfg, self.chirp = cfg, chirp
        self.jitter = np.deg2rad(jitter_deg)
        self.drift = drift_rad_s
        self.rng = np.random.default_rng(seed)
        self.S = np.fft.fft(chirp)
        self.f = np.fft.fftfreq(cfg.P, 1 / cfg.fs)
        self.lag = 137.3                                   # system delay in samples (unknown to the radar)
        self.lo_phase = 0.0
        # direct path (antennas ~0.5 m apart: about 20 dB weaker than side by side), furniture, walls
        self.static = [(0.25, direct), (2.2, 0.01), (4.0, 0.02), (7.5, 0.015), (11.0, 0.01)]
        self.t = 0.0
        self.noise = 1.5e-3

    def person_range(self, t):
        return 3.8 + 2.7 * np.sin(2 * np.pi * t / 16.0)    # walks 1.1 m <-> 6.5 m

    def burst(self, dt=0.035):
        cfg = self.cfg
        self.t += dt
        self.lo_phase += self.drift * dt                    # slow TX/RX oscillator drift ...
        ph = self.lo_phase + self.rng.normal(0, self.jitter) # ... plus ~1 deg frame-to-frame jitter
        tg = list(self.static)
        rp = self.person_range(self.t)
        tg.append((rp, 0.012 * (2.0 / rp) ** 2 * (1 + 0.2 * self.rng.standard_normal())))
        Y = np.zeros(cfg.P, complex)
        for r, a in tg:
            tau = 2 * r / C * cfg.fs + self.lag
            Y += a * np.exp(-4j * np.pi * r / cfg.lam) * np.exp(-2j * np.pi * self.f * tau / cfg.fs)
        per = np.fft.ifft(self.S * Y) * np.exp(1j * ph)
        x = np.tile(per, cfg.N + 2)
        x = x + self.noise / np.sqrt(2) * (self.rng.standard_normal(len(x)) + 1j * self.rng.standard_normal(len(x)))
        return x.astype(np.complex64), rp
