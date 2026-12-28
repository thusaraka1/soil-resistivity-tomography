# Soil Resistivity Tomography & 3-Level Moisture Monitoring System

An Arduino Mega 2560 and Web Serial–based **10-Electrode Wenner Array Soil Resistivity Tomography (ERT)** and **3-Depth Soil Moisture Monitoring** system. It automates multi-depth apparent resistivity ($\rho_a$) surveys using a 32-channel relay switching matrix, a flying-capacitor isolation stage, an ADS1115 16-bit ADC, an INA226 micro-current monitor, and browser-based control dashboards.

---

## Project Idea & How It Works

Understanding subsurface soil moisture and composition requires measuring electrical resistivity across multiple lateral positions and depths without disturbing the soil column.

1. **10-Electrode Wenner Array (12-Point Pseudosection):**
   Ten evenly spaced electrodes (`E1`–`E10`, default unit spacing `a = 0.05 m` in `full/` or `0.50 m` in `Calibration/` / `4/` / `5/`) are switched into four-terminal Wenner configurations (**A** current inject, **M** & **N** potential sense, **B** current return) across 3 depth levels:
   - **Level 1 (`n = 1`, spacing `1a`):** 7 lateral steps (`1-2-3-4` through `7-8-9-10`)
   - **Level 2 (`n = 2`, spacing `2a`):** 4 lateral steps (`1-3-5-7` through `4-6-8-10`)
   - **Level 3 (`n = 3`, spacing `3a`):** 1 deep step (`1-4-7-10`)

2. **Flying Capacitor Isolation & Anti-Polarization:**
   - Rather than connecting the microcontroller ADC directly to the ground loop, potential across electrodes `M` and `N` charges a flying capacitor, which is then isolated and switched via transfer relays (`D52`, `D53`) to the **ADS1115** (`0x48`, channel `A1`).
   - In the full firmware (`full/full.ino`), the controller first zeros the capacitor (`D39`, `D45`), measures the spontaneous potential (SP) baseline, then executes **forward (`A -> B`)** and **reverse (`B -> A`)** polarity pulses to cancel electrode polarization and compute the true differential voltage:
     $$V_{\text{true}} = \left|\frac{V_{\text{fwd}} - V_{\text{rev}}}{2}\right|$$
   - Trimmed-mean sampling (discarding upper/lower quartiles) filters out switching noise.

3. **Micro-Current Injection & Sensing:**
   - Uses a calibrated ~97.5–97.6 µA constant-current source (`FIXED` mode) or live shunt current measurement via an **INA226** I2C sensor (`0x40`) with an external precision shunt resistor (`444 Ω` / `477 Ω`) in `LIVE` mode.

4. **Resistivity & 3-Depth Moisture Correlation:**
   - Calculates resistance $R = V_{\text{true}} / I$ and apparent resistivity:
     $$\rho_a = 2\pi (n \cdot a) R$$
   - Reads 3 analog soil moisture sensors at 5 cm (`A8`), 10 cm (`A9`), and 15 cm (`A10`) depths while excitation relays are de-energized.

5. **Zero-Install Web Serial Dashboard:**
   - Browser UIs built with HTML/CSS/JS connect directly to the Arduino Mega over the **Web Serial API** (`115200` baud), stream live JSON telemetry, trigger single steps or full 12-point sweeps, and export timestamped survey tables to CSV.

---

## Hardware Architecture

| Component | Interface / Pins | Purpose |
|---|---|---|
| **Arduino Mega 2560** | USB Serial (`115200` baud) | Main controller & JSON telemetry bridge |
| **32-Channel Relay Matrix** | Digital `D22` – `D53` (Active-LOW) | Electrode routing (`A`, `B`, `M`, `N`), range select (`D37`), flying-cap transfer (`D52`, `D53`), and zeroing (`D39`, `D45`) |
| **ADS1115 (16-bit ADC)** | I2C (`0x48`), Single-ended `A1` | Measures flying-capacitor potential difference |
| **INA226 Current Sensor** | I2C (`0x40`), External Shunt (`444 Ω` / `477 Ω`) | Micro-ampere current monitoring |
| **3x Soil Moisture Sensors** | Analog `A8` (5 cm), `A9` (10 cm), `A10` (15 cm) | Multi-depth moisture profiling |

---

## Repository Structure

Each folder represents an iterative stage of firmware and dashboard development:

- **`full/`** (`full.ino`, `full.html`) — Complete 12-point Wenner ERT + 3-level moisture system with bipolar forward/reverse switching, SP baseline subtraction, capacitor zeroing, trimmed-mean ADC sampling, dual-mode current (`FIXED` / `LIVE`), and CSV export.
- **`final/`** (`final.html`) — Updated Web Serial dashboard for the 12-point resistivity & 3-depth moisture survey with CSV export.
- **`Calibration/`** (`cal.ino`, `cal.html`, `cal/cal.ino`) — Dual-mode (`FIXED` / `LIVE` INA226) 12-point calibration firmware and dashboard with CSV export.
- **`1/`**, **`2/`**, **`3/`** — Early 7-step shallow profiling (`n = 1`) iterations progressing from fixed current (`1/`, `2/`) to live INA226 integration (`3/`).
- **`4/`**, **`5/`** — Expansion to the full 12-point, 3-depth (`n = 1, 2, 3`) Wenner pseudosection sequence (`4/` fixed current, `5/` live INA226).
- **`all/`** (`code.html`, `code/code.ino`) — Combined 7-step flying-capacitor + INA226 implementation.
- **`middle/`** (`fir.ino`, `fir/fir.ino`, `fir/test.html`) — Intermediate 7-step flying-capacitor test firmware and UI.
- **`ina226_current_measure/`** (`ina226_current_measure.ino`) — Standalone I2C scanner and INA226 micro-current diagnostic sketch.
- **`test/`**, **`test.ino`**, **`index.html`** — Manual 12-step relay matrix bench-test sketch and controller UI.

---

## Getting Started

### 1. Flash the Firmware
1. Install the **Adafruit ADS1X15** library in the Arduino IDE.
2. Open the desired sketch (for full functionality, use `full/full.ino`) and select **Arduino Mega or Mega 2560**.
3. Upload the sketch to the board.

### 2. Launch the Web Dashboard
1. Open the matching `.html` file (e.g., `full/full.html` or `final/final.html`) in a Chromium-based browser (**Chrome** or **Edge**, required for Web Serial API support).
2. Click **Connect (115200)** and select the Arduino Mega COM port.
3. Configure spacing `a` (in meters), current mode (`FIXED` or `LIVE`), and run individual steps or **Run All 12 Steps**.
4. Export recorded measurements using **Export CSV**.

---

## Serial Command Protocol (`full/full.ino`)

| Command | Description |
|---|---|
| `1` – `12` | Execute a single Wenner survey step |
| `A` | Run the full 12-point automated survey |
| `R` | Emergency reset (de-energize all relays) |
| `M0` / `M1` | Switch between `FIXED` current (`M0`) and `LIVE` INA226 (`M1`) |
| `I:<val>` | Set fixed baseline current in µA (e.g., `I:97.5`) |
| `A:<val>` | Set base electrode spacing `a` in meters (e.g., `A:0.05`) |
