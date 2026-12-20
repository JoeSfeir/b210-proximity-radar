# B210 Proximity Radar

A short-range **motion and distance radar** at 2.45 GHz built with an Ettus/NI **USRP B210** and Python.
It shows what moves in front of it, **how far** it is, whether it is **approaching or moving away**, and
raises a **proximity alarm** when something comes closer than a set distance.

![Simulation: a person walks from 6 m towards the radar; the alarm fires below 1.5 m](docs/images/radar_sim.png)

> 📡 **It transmits**, but only while **RADAR ON** is active: short bursts (≈2 ms every ≈35 ms, ~6 % duty)
> at a low, capped power (TX gain ≤ 70, roughly −10 dBm peak) in the 2.4 GHz licence-free band.
> Closing the window stops it. Never connect TX straight to RX without an attenuator.

## How it works (short version)

```
TX antenna ──► chirp burst ──► room (walls, furniture, you) ──► RX antenna ──► B210 ──► PC
```

- **TX sends, RX listens.** The TX antenna only lights up the room with a short 26 MHz chirp. The RX antenna
  receives every echo, and the B210 starts recording on the same clock tick as it transmits, so an echo's
  delay is its distance (6.7 ns per metre).
- **Range profile.** The 64 repeats of the chirp in a burst are averaged and correlated with the chirp:
  every reflector becomes a peak at its distance. The first and strongest peak is the TX → RX leakage,
  which sets 0 m automatically.
- **What moved = this burst minus the room.** Walls and furniture give the same echo every time; over ~2 s
  the radar learns that "empty room" and subtracts it. What's left is what changed: you.
- **Speed from phase.** Your echo's phase turns a full circle every 6 cm you move, which gives speed and
  direction precisely.
- **Drift correction, tracking, alarm.** Slow drift between the TX and RX oscillators is followed on the
  direct path; the strongest moving echo is tracked and smoothed; the alarm fires inside a set distance.

Full details: **[docs/architecture.md](docs/architecture.md)** (hardware chain, every processing step, design
choices, test results, code map).

## Limitations

| Limit | Why | What it means |
|---|---|---|
| **Range resolution ≈ 5.7 m** | chirp bandwidth 26 MHz (the B210 runs 30.72 MS/s max with TX and RX on separate chains) | two movers closer than ~5–6 m merge into one; a **single** mover is located to about ±0.3 m |
| **Movement only** | the static room is learnt and removed | someone standing perfectly still fades out after a few seconds (like a motion sensor) |
| **Distance, not direction** | one RX antenna | it can't tell left from right |
| **About 0.5–10 m indoors** | low power; 0.4 m blind zone next to the antennas | a hand very close to the antennas is mostly invisible; a whole person walking is the target |
| **Antennas must not move** | the TX → RX leakage is ~1000× a person's echo; millimetres of antenna movement change it | a shaking table or a touched cable looks like movement everywhere |
| **Not real-time to the millisecond** | Python, ~28 frames/s | fine for people walking; not for fast objects |
| **Not a certified sensor** | uncalibrated SDR, simple tracking | a demo / learning tool, not a safety device |

## Setup

### Hardware
- USRP B210 on **USB 3**, UHD 4.x with Python bindings (conda environment `uhd`, see `requirements.txt`).
- Two 2.4 GHz antennas: **TX on RF A TX/RX**, **RX on RF B RX2**. The other two ports stay empty.
  Remove any loopback cable or attenuator.

### Antennas: the part that matters most
1. **Fix them firmly.** Take them off the board with SMA cables and mount them on something heavy and still
   (a shelf, a wall, a tripod), taped down. Keep the B210 and the laptop on another table, so typing doesn't
   shake them, and don't touch the cables while it runs.
2. **Space them 30–50 cm apart**, both pointing at the area to watch. Less leakage between them means
   better sensitivity at every distance and less trouble from vibration.
3. **Stay to the side of them, not behind**, when using omnidirectional antennas: they see all around,
   including you at the laptop.
4. **Directional antennas work best.** Two 2.4 GHz **patch / panel** antennas (8–14 dBi) side by side, facing
   the same way: about 12 dB more echo (roughly twice the range), far less leakage, and they only watch the
   front.
5. **Connector check:** the B210 has **SMA**. Many Wi-Fi antennas are **RP-SMA** (looks the same, but no
   centre pin where SMA has one, so it doesn't connect properly): buy SMA, or use RP-SMA → SMA adapters.

### Software
```bash
conda activate uhd
pip install -r requirements.txt
python radar.py --sim          # try it without the board (simulated person walking)
python radar.py                # live
```
On Windows: `launchers\radar_SIMULATION.bat` and `launchers\radar_run.bat`.

### First test
1. Press **RADAR ON**, step to the side and stay still for ~5 s: the picture goes dark, "nothing moving".
2. Walk slowly from 4–5 m **straight towards** the antennas to ~1 m, then back, 2–3 times.
3. Expect a bright line going down / up in the range–time picture, "approaching" / "moving away", and
   **TOO CLOSE** within the alarm distance (default 1.5 m).
4. If nothing shows: TX gain 70, RX gain 55–60, **Re-learn room**. If an empty room shows movement: raise
   the threshold and check that nothing (fan, curtain, antenna) is moving.

The [manual](docs/manual.md) describes the screen, every control and troubleshooting.

## Files

```
radar.py              App: B210 set-up and timed TX/RX bursts, screen, controls, self-test
radar_dsp.py          Chirp, range profiles, drift correction, room removal, detection, tracking, simulated room
docs/architecture.md  How it works in detail
docs/manual.md        Screen, controls, tips, troubleshooting, safety
launchers/            Windows launchers (live + simulation)
```

MIT licence, see [LICENSE](LICENSE).
