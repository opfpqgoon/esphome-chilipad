# Chilipad Dock Pro interposer

This PCB sits between the stock button panel and the dock mainboard. A Seeed Studio XIAO ESP32-C6 reads the display bus, forwards the panel button waveform to the dock, and can receive telemetry from the dock's PROG header.

## KiCad project

Open [esphome-chilipad.kicad_pro](kicad/esphome-chilipad.kicad_pro) from KiCad. The [schematic](kicad/esphome-chilipad.kicad_sch) and [PCB layout](kicad/esphome-chilipad.kicad_pcb) are in the same directory. Project libraries under [resources](kicad/resources/) contain the XIAO symbol, footprints, and STEP model.

| Ref | Part | Purpose |
| --- | --- | --- |
| U1 | XIAO ESP32-C6, SMD | ESPHome controller |
| J1 | JST B8B-XH-A | Vertical 8-pin, 2.50 mm header for the stock panel harness |
| J2 | JST 08JQ-BT | Intended underside receptacle for plugging directly onto the dock mainboard |
| J3 | 2×3, 2.54 mm header | Dock PROG connections |

## Signal wiring

| Connection | XIAO pin in the schematic | ESPHome setting |
| --- | --- | --- |
| J1 pin 2, panel button signal | D4 / GPIO22 | `panel_button_input_pin` |
| J2 pin 2, dock button input | D3 / GPIO21 | `button_pin` |
| J1/J2 pin 6, display STB | D2 / GPIO2 | `display_stb_pin` |
| J1/J2 pin 7, display CLK | D1 / GPIO1 | `display_clk_pin` |
| J1/J2 pin 8, display DIO | D0 / GPIO0 | `display_dio_pin` |
| J3 pin 3, dock PROG pin 2 (UART TX) | D5 / GPIO23 | `uart_rx_pin` |

J1 and J2 share ground on pin 1 with J3 pin 4 (dock PROG pin 5). Panel pins 3–8 pass through. The two pin 2 connections are separate so the XIAO can forward the waveform. The deployed prototype uses an internal pull-up on the panel button input, and the component enables it automatically. Keep all three display taps input-only with pull-up and pull-down disabled. Dock UART telemetry is optional and receive-only at 115200 baud, 8N1.

See the [project wiring notes](../README.md#wiring) for connector orientation and signal-level checks. The [example ESPHome YAML](../example.yaml) uses the prototype's pin assignments, so use the PCB's GPIO mapping when configuring the XIAO.

## Before fabrication

- **Dock fit.** JST lists the 08JQ-BT as a mate for the vertical B8B-XH-A, with 11.8 mm between the facing PCB surfaces. Confirm the dock's actual header, test-fit the socket, and check pin 1 and component clearance. J2 currently uses the male header's footprint as a placeholder. Use the receptacle drawing for the final footprint and verify it on the back of the board. [JST JQ datasheet](https://www.jst.com/wp-content/uploads/2025/06/eJQ.pdf)
- **Power.** J3 pin 2 (dock PROG pin 6) routes to the XIAO’s 3V3 pin. The PROG 3.3 V rail powered the prototype ESP32, and Seeed specifies the XIAO’s 3V3 pin as a regulator output. Verify the XIAO power arrangement before connecting this rail. [Seeed XIAO ESP32-C6 power guidance](https://wiki.seeedstudio.com/xiao_pin_multiplexing_esp32c6/)

## Exports

From the repository root, use `make cricut` for the cardstock SVG, `make gerbers` for the PCBWay ZIP with drill files, or `make` for both. The targets use `kicad-cli` and Python 3. Run `make clean` to remove both exports.
