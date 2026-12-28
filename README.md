# DuoScope32
An ESP32 function generator, sampling oscilloscope and stepped-sine magnitude analyser for low-voltage experiments.

![Two OLEDs showing the square-wave setting and the voltage across a capacitor](assets/bench.jpg)

**Bench result.** A manual sweep of a 4.9 kΩ / 10 µF low-pass circuit gave a cutoff near 3.0 Hz. The nominal model predicts 3.25 Hz. The readings are from an uncalibrated single-board prototype.

[Build log](docs/Build-log.md) · [Theory and results](docs/Engineering-notes.md) · [Bench data](data/measurements.csv) · [Derived data](data/response.csv)

## Build and connect
Use a classic ESP32 with DAC1 on GPIO25. The firmware targets the original dual-core ESP32, not the C3 or S3. Use USB power and disconnect it before rewiring.

| Part | Connections |
|---|---|
| SSD1306 128×64, generator | SDA 21, SCL 22, address 0x3C |
| SH1106G 128×64, scope | SDA 32, SCL 33, checks 0x3C then tries 0x3D |
| HW-040 encoder | CLK 18, DT 19, SW 23 |
| Two normally open switches | GPIO27 to GND and GPIO14 to GND, internal pull-ups |
| Module power | OLEDs and encoder share 3V3 and GND. Check split rails. |
| Loopback | GPIO25 through a series resistor to ADC GPIO34 |
| RC test | Use 4.9 kΩ in series. Connect 10 µF positive to GPIO34 and negative to GND. |

**Safety.** Use this unprotected input only with the internal low-voltage source. No mains, external powered circuits, negative inputs or 5 V logic. A series resistor alone does not protect the ADC. Output OFF writes DAC code zero and leaves the pin connected.

1. Open this folder in PlatformIO. The included configuration is reconstructed from the project settings. Package versions were not recorded.
2. Run `pio run`. Close other serial monitors. Check `pio device list` and run `pio run -t upload` for a normal complete installation. Open `pio device monitor -b 115200` for diagnostics.
3. If flashing stalls, see the recovery notes in the log. The original board required a no-stub workaround. An application-only flash depends on a compatible existing bootloader and partition layout.
4. Start without the capacitor. Enable the output with GPIO27. Check the 20 Hz sine at 2.0 Vpp and 1.65 V centre. Power down to add the capacitor.

## Controls
| Action | Effect |
|---|---|
| Rotate / click / double-click encoder | Edit / next field / switch focus |
| Hold encoder 0.8 s | Toggle generator or freeze scope according to focus |
| GPIO27 / short GPIO14 | Output on or off / freeze or resume |
| Hold GPIO14 1.2 s and release | Enter the sweep menu with output off |
| Rotate in Ready / press GPIO27 | Set sweep amplitude / start or cancel |
| Rotate after completion / press GPIO14 | Inspect points / exit with output off |

The sweep uses a 1.65 V centre. Capture serial output before starting for CSV rows. Results live in RAM. The graph estimates relative magnitude using a scaled baseline. It does not measure phase.

## Reproduce the analysis
Run `python tools/analyse.py` with Python 3. It reads the manual measurements and writes data/response.csv. The checked-in plot uses those data.

![Measured and modelled response](assets/response.png)

A used 974 Ω. B was initially labelled 4.7 kΩ and later reported near 1.55 kΩ. Both 5 Hz RMS readings in A are retained. C uses the reported 4.9 kΩ value. The bypass reference comes from the earlier resistor trial. Blank fields were not recorded.

## Release status
V4 fixed-level plotting was observed on hardware. The included V4.1 adjustable sweep was tested with simulated inputs. Its hardware validation, independent calibration, protected analogue front end and bandwidth characterization remain open. The source is a snapshot of the supplied firmware. No open-source licence has been selected.
