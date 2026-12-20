# Architecture: how the B210 Proximity Radar works

## 1. The idea in one picture

```
   TX antenna (RF A TX/RX) ──── chirp burst ────►  room: walls, furniture, YOU
                                                        │
   RX antenna (RF B RX2)  ◄──── all echoes come back ───┘   (+ direct leakage TX → RX)
          │
   B210 ──┴── USB 3 ── PC (Python): range profile → remove the static room → what's left = what moved
```

- The **TX antenna is the torch**: it only sends. It senses nothing.
- The **RX antenna is the eye with a stopwatch**: it receives everything that comes back, and the time of
  each echo gives its distance (light travels 1 m and back in 6.7 ns).
- The software **compares bursts**: everything that stays the same is the room; whatever changes is
  something moving, which is you.

## 2. Hardware chain

| Block | Setting | Why |
|---|---|---|
| Frequency | 2.45 GHz (licence-free band) | antennas you already have; 12 cm wavelength |
| TX | RF A, TX/RX port, gain ≤ 70 (≈ −10 dBm peak, estimate) | low, capped power |
| RX | RF B, RX2 port, gain ~45 | separate chain → physically separate antennas |
| Sample rate | 30.72 MS/s on both | the B210's maximum with both chains active |
| Chirp bandwidth | 26 MHz (85 % of the rate) | sets the range resolution: c / 2B ≈ 5.7 m |
| Timing | TX burst and RX capture scheduled on the **same device-clock tick** | echo delay fixed by hardware, not by USB or Python |
| Tuning | same LO frequency on TX and RX, no digital (DSP) shift | keeps TX and RX phase-locked to each other |

**Bursts, not continuous transmission.** Each frame the PC schedules, ~30 ms ahead, a 2.2 ms burst
(a 1024-sample chirp repeated 66 times) and an RX capture at the same instant. Then it reads the samples,
processes them, and schedules the next. About 28 frames per second, ~6 % transmit duty cycle. Bursts keep
USB and CPU load low. (Longer bursts, 4.3 ms, overflowed USB on the test PC.)

## 3. Signal processing (`radar_dsp.py`)

```
burst ─► average the 64 middle repeats ─► FFT × conj(chirp) × window ─► zero-padded IFFT ×16
      ─► complex range profile (one value per 0.3 m)
      ─► range zero = the direct-path peak (found automatically over the first 10 frames)
      ─► drift correction ─► minus the learnt room ─► movement profile
      ─► detection (threshold over the noise) ─► tracking ─► distance, speed, alarm
```

1. **Averaging.** The 64 repeats are averaged sample by sample: the echo adds up, noise drops by 18 dB.
2. **Matched filter (pulse compression).** Correlating with the known chirp turns each reflector into a peak
   at its delay. A mild frequency-domain taper keeps the peaks narrow; 16× zero-padding interpolates the
   profile so a peak can be located to a fraction of the 5.7 m resolution.
3. **Range zero.** The strongest peak at start-up is the direct leakage from TX to RX; its position
   absorbs all fixed hardware delays (DAC, ADC, filters, cables), so no manual calibration is needed.
4. **Oscillator drift.** TX and RX run from separate synthesizers that drift slowly against each other, which
   multiplies the whole profile by one complex number. It's measured on the direct path every frame and
   followed with an alpha-beta filter: that tracks a steady drift without lag, but ignores a moving
   person's echo, whose phase changes about 100× faster. (Two approaches that cancelled the drift harder,
   frame by frame, were tried and rejected: a nearby person's echo disturbed them and created ghosts.)
5. **Room removal (MTI).** A slow average of the profiles (about 2 s) is the room; each new profile minus
   the room leaves what moved. Someone who stands perfectly still therefore fades out after a few seconds.
6. **Noise floor.** Measured at 300–1500 m on the same profile, where nothing reflects indoors.
7. **Detection.** Local maxima above the threshold (default 14 dB) beyond a 0.4 m blind zone; the strongest
   is taken and refined with a parabola to a fraction of a bin.
8. **Tracking.** Gated tracker on range (smoothing factor 0.25), plus the median of the last 0.4 s for the
   readout (steady to ~5 cm frame to frame).
9. **Speed.** From the echo's **phase**: moving 6 cm (half a wavelength) turns it one full circle, so
   frame-to-frame phase change gives speed to about 3 cm/s. It's ambiguous beyond ~0.9 m/s, so it's
   unwrapped continuously against the previous speed and re-anchored on the range trend when needed.

## 4. Why fixed antennas matter

The direct leakage TX → RX is about 1000× stronger than a person's echo. If an antenna or its cable moves by
a few millimetres (a vibrating table, a touched cable), the leakage changes, and since the radar reports
*any* change, the whole picture "moves". The radar can't tell an antenna movement from a movement in the
room. So both antennas must be mounted firmly, away from the table you type on.

## 5. Tested performance

**Simulation** (`python radar.py --sim --selftest`): a person walking between 1.1 and 6.5 m, oscillator drift
and 0.5° jitter, receiver noise:

| | |
|---|---|
| Range error | about 0.3 m rms, 92–97 % of readings within 0.5–0.75 m |
| Readout steadiness | ~5 cm frame to frame |
| Direction (approaching / away) | right about 90 % of the time while walking |

**Live (first tests, Dec 2026, omnidirectional 2.4 GHz antennas a few cm apart):** walking movement detected
reliably; range readout shaky before the smoothing was added; very sensitive to antenna vibration.

## 6. Code map

| File | Contents |
|---|---|
| `radar_dsp.py` | `RadarConfig`, `make_chirp`, `RangeProcessor` (averaging + matched filter), `Detector` (range zero, drift, room removal, detection, tracking, speed), `SimRoom` (simulated room for tests) |
| `radar.py` | `Radio` (B210 set-up, timed TX/RX bursts, error counters), `Engine` (frame loop, history), screen and controls, self-test |
