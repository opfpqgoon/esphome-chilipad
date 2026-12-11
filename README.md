# Chilipad Dock Pro for ESPHome

This external component connects an ESP32 to the front-panel interface and mainboard UART of a Chilipad Dock Pro DP999NA Rev 3. Home Assistant gets one climate entity with power (`Off` / `Heat/Cool`), target temperature, and circulating-water temperature as a proxy for bed temperature.

## Install

Use ESPHome 2026.11.0 or later with an ESP32 and the ESP-IDF framework. Set the dock panel to Fahrenheit before connecting the bridge. Home Assistant can display the temperatures in its configured unit.

Copy [example.yaml](example.yaml), set `wifi_ssid` and `wifi_password` in your ESPHome `secrets.yaml`, and adjust the six GPIOs for your board. The example loads the component over GitHub through [ESPHome external components](https://esphome.io/components/external_components/). With an existing ESPHome device, copy the `external_components` and `climate` entries and enable the native `api`. The optional `uart_rx_pin` creates a receive-only UART automatically. If you already have a dock UART configured in ESPHome at 115200 baud, 8N1, use its `uart_id` in place of `uart_rx_pin`.

## Wiring

Panel connector numbers below run left to right looking into the dock's female connector with the notches up. Check orientation and signal levels on your dock before applying power. Use 3.3 V-compatible signals or appropriate level shifting, and share ground between the ESP32 and dock.

| Dock connector pin | ESPHome option | Example ESP32 GPIO | Connection |
| --- | --- | --- | --- |
| 1 | | GND | Shared ground |
| 2, dock side | `button_pin` | GPIO23 | ESP32 output to the dock button input |
| 2, panel side | `panel_button_input_pin` | GPIO22 | Stock panel button output to ESP32 input |
| 6 | `display_stb_pin` | GPIO27 | Display strobe input |
| 7 | `display_clk_pin` | GPIO26 | Display clock input |
| 8 | `display_dio_pin` | GPIO25 | Display data input |

| Mainboard PROG header | ESPHome option | Example ESP32 connection |
| --- | --- | --- |
| Dock UART TX | `uart_rx_pin` | GPIO21, receive only at 115200 baud, 8N1 |
| GND | | GND |
| 3.3 V | | `3V3` if the ESP32 board accepts direct regulated power |

The PROG header's 3.3 V rail powered the tested ESP32 bridge. Panel connector pin 3 could not supply enough current to keep it running. An independent ESP32 supply with shared ground also works. Disconnect dock-supplied ESP32 power before connecting USB power. Leave dock UART RX, EN, and BOOT disconnected.

Tap STB, CLK, and DIO with the panel still connected. Split **only** the button conductor in an interposer or breakout, then wire its two ends to the separate ESP32 pins in the table. Leave the other conductors in the stock harness connected. The deployed ESP32 uses an internal pull-up on the panel button input. The component now enables that pull-up automatically to hold the line high when the panel releases it. Specify the GPIO number for `panel_button_input_pin`.

The ESP32 forwards the panel waveform during normal use. For a Home Assistant tap, it takes over the dock-side line during the panel's long high interval, sends the tap and release frames, then resumes forwarding. Physical buttons need the ESP32 powered and running, or a separate hardware bypass. Existing four-GPIO installations can omit `panel_button_input_pin` and keep the panel button conductor disconnected from the dock.

## Control behavior

- Home Assistant's `Heat/Cool` mode requests dock power on. `Off` requests power off. The bridge compares the request with the last known power state before issuing a toggle.
- At startup, the bridge listens for live UART or an active setpoint display for two seconds. If power is still unknown, it taps Plus once to wake a sleeping panel. If neither source establishes power within 2.5 seconds of the tap, the bridge assumes Off. Fresh readback can correct that assumption.
- A target received while the dock is off is kept in memory and applied when the dock turns on. The ESP32 waits for UART or display confirmation after each press. If a fresh reading shows the setpoint stayed unchanged, it can retry once with a single tap. The bridge holds the button for about 2.4 seconds at 14 °F from the requested numeric setpoint, 3.4 seconds at 20 °F, and 4.1 seconds at 30 °F. The bridge releases the button, checks the resulting setpoint, and uses single taps near the target or if the hold overshoots or makes little progress. Home Assistant shows the requested setpoint immediately and hides intermediate steps. If the adjustment is interrupted or fails, it shows the last dock-reported setpoint. With `panel_button_input_pin` connected, a physical button press cancels an HA setpoint adjustment and the bridge returns the line to the panel at the next preamble.
- Home Assistant gets a target step of 1. The dock's setpoints are whole degrees from 55–115 °F, plus the `LO` and `HI` settings at 45 °F and 120 °F. Requests are rounded to the nearest whole degree, with values below 55 °F mapped to `LO` and values above 115 °F mapped to `HI`.
- UART power reports update Home Assistant immediately. The dock’s local power-change log can also confirm a bridge-issued power tap when the starting state was known. A freshly blank, enabled display can also confirm a requested power-off after 60 ms.
- The climate action estimates heating or cooling by comparing circulating-water temperature to the target. It reports idle if the values match or a reading is missing, and off when the dock is off. Home Assistant cards can use this action for heating and cooling colors.
- UART reports supply confirmed power and water temperature. The bridge also reads setpoint changes from the control-task log. Each field can fall back to the display once its UART reading is no longer recent.
- The last known power and temperatures stay in memory when the display sleeps or UART goes quiet. A newly blank, enabled display can confirm a bridge-issued power-off tap. Silence alone leaves the cached state intact. If the dock stops emitting both signals, the bridge retains the last reading and stops sending taps that lack confirmation.

The protocol comes from DP999NA Rev 3 logic captures and firmware analysis. The available display capture contains a water-only screen. The mapping of normal setpoint screens and the off-state rule are inferred from the firmware. Verify power detection, physical taps and holds, and the return to panel control after a Home Assistant tap on your dock before relying on unattended control.

## UART debugging

Set `uart_debug: true` under the Chilipad climate entry and leave the ESPHome logger at `DEBUG` (the default) or more verbose. After reflashing, open **Show logs** for the ESPHome device in Home Assistant. The `chilipad.uart` tag shows dock UART lines and reports received bytes and complete lines every 10 seconds, including when the input is silent. The `chilipad` tag shows power requests, transmitted power taps, and changes in decoded power and water temperature, including whether they came from UART or the panel.

To diagnose a shutdown, capture the log from before selecting **Off** until after the dock responds. To diagnose a stale water temperature, keep capturing while the display sleeps and through the next wake-up.

Debug output uses the existing UART line buffer and caps output at 24 chunks of up to 192 bytes per second. Long lines are split and excess lines are skipped from the debug log during bursts. The component still parses those lines. The ESPHome logger and live log connection can also drop output under load. Start with the default logger buffer and disable `uart_debug` once you have the capture.
