# Manual: B210 Proximity Radar

## The screen

- **What moves, and how far** (big picture): distance (up) against time (the last 12 s, now at the right).
  Bright = the strongest movement echo at that moment; blue dots = the tracked distance; red dashed line =
  the alarm distance. Someone walking towards the radar draws a line going down.
- **Now** (below): this moment. Blue = movement echo (its peak is the person), grey = the learnt static room
  (removed), green line = detected distance, dashed = threshold.
- **Nearest movement** (right): distance in big digits, *approaching* / *moving away* with speed, a bar from
  0 m to the maximum range, and **TOO CLOSE** in red when inside the alarm distance.
- **Diagnostics** (bottom right): range resolution, frames per second (aim: 25–30), direct-path level,
  measured oscillator jitter, estimated TX power and duty cycle, and any timing or USB errors.

## Controls

| Control | What it does |
|---------|--------------|
| **RADAR ON / OFF** | starts / stops transmitting. Each start recalibrates range zero and relearns the room. |
| **Re-learn room** | forget the static room (after moving antennas or furniture). Stay out of the area 2–3 s. |
| **TX gain (capped)** | transmit level, max 70 (≈ −10 dBm peak). Raise it for more range. |
| **RX gain** | receiver gain. Lower it if the direct-path level is very high (near 0 dB) or errors appear. |
| **Alarm within (m)** | proximity alarm distance. |
| **Threshold (dB)** | how far above the noise a movement must be. Raise it if empty rooms show detections. |

Settings are saved in `config.json`. The centre frequency (`fc_mhz`, default 2450) and maximum displayed range
(`max_range_m`) can be changed there.

See also [architecture.md](architecture.md) for how it works.

## Getting good results

- **Fix the antennas.** They must not move at all: a vibrating table or a touched cable changes the TX → RX
  leakage, which looks like movement everywhere. Mount them on something heavy, away from the laptop table.
- **Separate the antennas.** The leakage from TX straight into RX is the biggest "echo"; everything else has to
  be seen next to it. 30–50 cm apart (or more, with cables) makes the radar clearly better at every distance.
- **Point both antennas the same way**, at the area to watch, and keep the B210 and laptop behind them.
- **Wi-Fi nearby** adds noise; if it's bad, try `fc_mhz` 2420 or 2470 in `config.json`.
- **Metal and mirrors** make strong echoes and can create ghost reflections.

## Troubleshooting

| You see | Likely cause | Try |
|---------|--------------|-----|
| Nothing detected when walking | TX gain low, antennas far from the area | TX gain up to 70; RX gain 50–60; walk in front of the antennas |
| Detections in an empty room | threshold too low, or fans / curtains moving | raise the threshold; Re-learn room |
| Distance jumps around | two movers, or strong ghost reflection | one person at a time; move away from metal surfaces |
| Errors: `late` / `tx_underflow` | the PC is busy | close other programs; the radar adapts its timing |
| Frames/s far below 25 | USB / CPU load | close other programs; use a USB 3 port directly on the PC |

## Safety and rules

- It transmits only while RADAR ON is active, in short bursts, with the TX gain capped in the code at 70
  (roughly −10 dBm peak, about 100× below a Wi-Fi router) and ~6 % duty cycle.
- The 2.4 GHz band is licence-free with power limits; this stays far below them. Don't remove the cap.
- Never connect TX straight into RX without an attenuator.
