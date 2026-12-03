# Test logs

CSV downloads from the pole node's laptop page (http://192.168.4.1, "Download
data (CSV)"). One row every 3 s. The `#` lines at the top record the tare and
the temperature correction in use when the log was downloaded.

Columns: `time_s` (since pole boot), `t_tragus_c`, `t_evd_c`, `p_tragus_pa`,
`p_evd_pa`, `dp_raw_pa` (tragus - EVD, averaged over the 3 s), `err_cm`
(corrected height error), `pole_mm`, then status flags `tared`, `auto`,
`moving`, `link`, `calibrating`, `state`, `flags` (EvdMeasFlags).

All of them were recorded with nothing moving (pole at 0 mm, auto off), so any
change in `dp_raw_pa` is drift, not a real height change. 0.1176 Pa = 1 cm.

| File | Setup | What it showed |
|---|---|---|
| `2026-12-02_1_no-temp-correction.csv` | Tragus in its pouch, original (hot) tragus firmware, no temperature correction. Tared at 300 s, temperature calibration running from 363 s. 16 min. | Tragus warmed 26.97 -> 28.92 C; dP fell 3.5 Pa (~30 cm of false error). dP follows the tragus temperature: **-1.71 Pa/C**, R^2 0.99. EVD temperature barely moved. |
| `2026-12-02_2a_tragus-correction-9min.csv` | Cooler tragus firmware, correction tragus -1.71 Pa/C only. Tared at 303 s. 9 min. | Same run as 2b (an earlier download of it). |
| `2026-12-02_2b_tragus-correction-19min.csv` | As 2a, 19 min. | Tragus warmed half as fast. Correction removed most drift, but -2.9 cm remained over 13.8 min after tare. The leftover follows the EVD temperature (21.24 -> 21.12 C, corr 0.88): EVD about -1.78 Pa/C, *later shown wrong by 3b*. |
| `2026-12-03_3a_tragus-and-evd-correction-4min.csv` | Correction tragus -1.71 + EVD -1.78 Pa/C. Tragus already warm and steady (30.4 C). Tared at 96 s. 4 min. | Same run as 3b (an earlier download of it). |
| `2026-12-03_3b_tragus-and-evd-correction-9min.csv` | As 3a, 9 min. | **The EVD value -1.78 is wrong.** Tragus moved only 0.04 C, EVD 0.15 C, yet the raw reading moved opposite to what -1.78 predicts in both halves (EVD warming: -0.39 cm vs +1.76 predicted; cooling: +0.73 vs -1.03). Worst error after tare: no correction +0.82 cm, -1.71/-1.78 -1.75 cm, -1.71 only +1.35 cm. With temperatures this steady, what remains is the slow non-temperature wander (about +-1 cm over minutes, changing direction). |

Side-by-side test (both sensors together, not logged here): little drift. So
the remaining slow wander comes from the sensors being in different places or
conditions (airflow, pouch, physical setup), not from the sensors themselves.

**Current values:** tragus -1.71 Pa/C, no EVD correction (`cal set -1.71`). The
EVD estimate from 2b came from a run where EVD temperature, tragus temperature
and time all changed together, so the slow wander was wrongly blamed on the EVD
temperature (see 3b). An EVD value must be measured by warming the EVD sensor alone.
