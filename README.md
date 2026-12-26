# WindWay: Highway Wake Vertical-Axis Turbine

A bench-top prototype and test platform for comparing rotor shapes (Banki, Bach, Helical) with a quick-swap hub. Built by Team ECO, STEM Professional Diploma Program, Faculty of Education, Minia University.

**Live Dashboard:** https://3b00d-0.github.io/windway/dashboard/

![Poster](docs/poster.png)

## Results (fan test, 200 Ω load)
| Rotor | Low | Medium | High |
|---|---|---|---|
| Banki | 26.8 mW | 36.3 mW | 59.4 mW |
| Bach | 36.3 mW | 74.9 mW | 107.8 mW |
| Helical | 81.6 mW | 99.2 mW | **139.4 mW** |

Power = V² / 200 Ω. Some RPM values are estimated from back-EMF; see the notes in the data file.

## Contents
- `code/` Arduino Uno firmware (v2.1, needs the Adafruit INA219 library)
- `dashboard/` web dashboard ([open live](https://3b00d-0.github.io/windway/dashboard/) or open `index.html` locally)
- `data/` calibrated results (CSV)
- `docs/` poster (`poster.pdf`, `poster.png`) and v2.1 wiring diagram (`wiring_v2.1.png`)

## Hardware versions
The results above were recorded with a 200 Ω load. The current firmware and wiring (v2.1) use an INA219 sensor and a 100 Ω test load, so readings from it are not directly comparable.

## Status and next steps
Tested with a fan only, not yet on a highway. Planned: a low-cost roadside unit and a website that suggests a rotor shape for a given road.

## Team
Abdelrahman Mohamed, Mohamed Adel, Nourhan Mekhemar, Mohrael Hany, Fatma Amer, Ahmed Mohamed, Ahmed Wael

Supervisors: Prof. Ahmed Abd El-Munaem, Prof. Amal Amin
