# Chilipad Dock Pro for ESPHome

This external component connects an ESP32 to the front-panel interface of a Chilipad Dock Pro DP999NA Rev 3. Home Assistant gets one climate entity with power (`Off` / `Heat/Cool`), target temperature, and current temperature. The current reading is the dock's displayed circulating-water temperature, which is a proxy for bed temperature.

## Install

Use ESPHome 2026.11.0 or later with an ESP32 and the ESP-IDF framework. Set the dock panel to Fahrenheit before connecting the bridge. Home Assistant can display the temperatures in its configured unit.

Copy [example.yaml](example.yaml), set `wifi_ssid` and `wifi_password` in your ESPHome `secrets.yaml`, and adjust the five GPIOs for your board. The example loads the component over GitHub through [ESPHome external components](https://esphome.io/components/external_components/). With an existing ESPHome device, copy the `external_components` and `climate` entries and enable the native `api`.

## Wiring

Connector numbers below run left to right looking into the dock's female connector with the notches up. Check orientation and confirm signal levels on your dock before applying power. Use 3.3 V-compatible signals or appropriate level shifting. Use a separate supply for the ESP32 and share ground with the dock.

| Dock connector pin | ESPHome option | Example ESP32 GPIO | Connection |
| --- | --- | --- | --- |
| 1 | | GND | Shared ground |
| 2, dock side | `button_pin` | GPIO23 | ESP32 output to the dock button input |
| 2, panel side | `panel_button_input_pin` | GPIO22 | Stock panel button output to ESP32 input |
| 6 | `display_stb_pin` | GPIO27 | Display strobe input |
| 7 | `display_clk_pin` | GPIO26 | Display clock input |
| 8 | `display_dio_pin` | GPIO25 | Display data input |

Tap STB, CLK, and DIO with the panel still connected. Split **only** the button conductor in an interposer or breakout, then wire its two ends to the separate ESP32 pins in the table. Leave the other conductors in the stock harness connected. The example enables a pull-up on the panel input to provide an idle high level if the panel uses an open-drain output.

The ESP32 forwards the panel waveform during normal use. For a Home Assistant tap, it takes over the dock-side line during the panel's long high interval, sends the tap and release frames, then resumes forwarding. Physical buttons need the ESP32 powered and running, or a separate hardware bypass. Existing four-GPIO installations can omit `panel_button_input_pin` and keep the panel button conductor disconnected from the dock.

## Control behavior

- Home Assistant's `Heat/Cool` mode requests dock power on. `Off` requests power off. The bridge compares the request with the display before issuing a toggle.
- A target received while the dock is off is kept in memory and applied when the dock turns on. For each adjustment, the ESP32 sends one tap and waits for the displayed setpoint to move in the expected direction. Home Assistant reports the dock's confirmed target as it changes.
- The dock's setpoints are whole degrees from 55–115 °F, plus the `LO` and `HI` settings at 45 °F and 120 °F. Requests are rounded to the nearest whole degree, with values below 55 °F mapped to `LO` and values above 115 °F mapped to `HI`.
- An enabled display with steadily blank temperature fields is interpreted as off. Loss of display traffic, fault screens, and a water-only screen leave power unconfirmed. The bridge stops an adjustment if the screen fails to confirm a tap. During unknown power state, Home Assistant retains the last mode because ESPHome climate has no unknown mode.

The protocol comes from DP999NA Rev 3 logic captures and firmware analysis. The available display capture contains a water-only screen. The mapping of normal setpoint screens and the off-state rule are inferred from the firmware. Verify power detection, physical taps and holds, and the return to panel control after a Home Assistant tap on your dock before relying on unattended control.
