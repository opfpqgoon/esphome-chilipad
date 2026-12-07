#pragma once

#include "protocol.h"
#include "esphome/components/climate/climate.h"
#include "esphome/components/uart/uart.h"
#include "esphome/core/component.h"
#include "esphome/core/gpio.h"

#include <atomic>
#include <optional>
#include <string_view>
#include <driver/rmt_tx.h>
#include <freertos/FreeRTOS.h>

namespace esphome::chilipad {

class ChilipadClimate final : public climate::Climate, public Component, public uart::UARTDevice {
 public:
  void set_button_pin(InternalGPIOPin *pin) { button_pin_ = pin; }
  void set_panel_button_input_pin(InternalGPIOPin *pin) { panel_button_pin_ = pin; }
  void set_display_stb_pin(InternalGPIOPin *pin) { stb_pin_ = pin; }
  void set_display_clk_pin(InternalGPIOPin *pin) { clk_pin_ = pin; }
  void set_display_dio_pin(InternalGPIOPin *pin) { dio_pin_ = pin; }

  void set_uart_debug(bool enabled) { uart_debug_ = enabled; }

  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }

 protected:
  climate::ClimateTraits traits() override;
  void control(const climate::ClimateCall &call) override;

 private:
  static void clock_interrupt_(ChilipadClimate *self);
  static void strobe_interrupt_(ChilipadClimate *self);
  static void panel_button_interrupt_(ChilipadClimate *self);
  static bool tap_finished_(rmt_channel_handle_t channel, const rmt_tx_done_event_data_t *event, void *arg);
  void process_display_(const DisplayReading &reading, uint32_t now);
  void read_uart_(uint32_t now);
  void log_uart_line_(std::string_view line, uint32_t now);
  void process_uart_line_(std::string_view line, uint32_t now);
  void apply_reading_(const DisplayReading &reading, uint32_t now, bool from_uart);
  void update_controls_(uint32_t now);
  bool send_tap_(Button button, size_t active_frames);
  bool select_button_source_(bool inject, bool force = false, bool interruptible = false);
  void cancel_request_(const char *reason);

  InternalGPIOPin *button_pin_{nullptr};
  InternalGPIOPin *panel_button_pin_{nullptr};
  ISRInternalGPIOPin panel_button_isr_;
  ISRInternalGPIOPin dock_button_isr_;
  portMUX_TYPE button_lock_ = portMUX_INITIALIZER_UNLOCKED;
  uint32_t panel_edge_us_{0};
  uint32_t panel_word_{0};
  uint8_t panel_bits_{0};
  bool panel_pressed_{false};
  bool panel_press_pending_{false};
  bool panel_can_interrupt_{false};
  bool panel_interrupted_tx_{false};
  uint32_t dock_button_gpio_{0};
  uint32_t rmt_output_signal_{0};
  bool button_override_{false};
  std::optional<uint32_t> takeover_started_;
  InternalGPIOPin *stb_pin_{nullptr};
  InternalGPIOPin *clk_pin_{nullptr};
  InternalGPIOPin *dio_pin_{nullptr};
  ISRInternalGPIOPin stb_isr_;
  ISRInternalGPIOPin dio_isr_;
  bool receiving_{false};
  uint8_t frame_bits_{0};
  uint8_t frame_[RAM_BYTES + 1]{};
  uint8_t refresh_part_{0};
  uint32_t refresh_started_us_{0};
  DisplayRam pending_ram_{};
  portMUX_TYPE display_lock_ = portMUX_INITIALIZER_UNLOCKED;
  DisplayRam display_ram_{};
  bool display_enabled_{false};
  bool display_pending_{false};
  uint32_t display_received_ms_{0};

  DisplayReading candidate_;
  uint32_t candidate_since_{0};
  uint32_t last_display_ms_{0};
  int display_water_candidate_f_{UNKNOWN_TEMPERATURE};
  uint32_t display_water_candidate_since_{0};
  template<typename T> struct CachedField {
    T value;
    uint32_t updated_ms{0};
    bool from_uart{false};
  };
  CachedField<Screen> power_{Screen::UNKNOWN};
  CachedField<int> target_{UNKNOWN_TEMPERATURE};
  CachedField<int> water_{UNKNOWN_TEMPERATURE};
  bool state_changed_{false};
  std::array<char, 1024> uart_line_{};
  size_t uart_line_size_{0};
  bool discard_uart_line_{false};
  bool uart_debug_{false};
  uint32_t uart_debug_window_ms_{0};
  unsigned uart_debug_chunks_{0};
  unsigned uart_debug_skipped_{0};
  uint32_t uart_debug_stats_ms_{0};
  unsigned uart_debug_bytes_{0};
  unsigned uart_debug_lines_{0};
  int desired_target_f_{UNKNOWN_TEMPERATURE};
  Screen desired_power_{Screen::UNKNOWN};

  static constexpr size_t TAP_FRAMES = 5;
  static constexpr size_t SHORT_HOLD_FRAMES = 80;
  static constexpr size_t HOLD_FRAMES = 112;
  static constexpr size_t LONG_HOLD_FRAMES = 134;
  static constexpr size_t RELEASE_FRAMES = 2;
  static constexpr size_t SYMBOLS_PER_FRAME = 10;
  rmt_channel_handle_t tx_channel_{nullptr};
  rmt_encoder_handle_t tx_encoder_{nullptr};
  std::array<rmt_symbol_word_t, (LONG_HOLD_FRAMES + RELEASE_FRAMES) * SYMBOLS_PER_FRAME> symbols_{};
  std::atomic<bool> transmitting_{false};
  uint32_t startup_started_{0};
  enum class Startup { LISTENING, WAKE_SENT, DONE };
  Startup startup_{Startup::LISTENING};
  bool waiting_{false};
  uint32_t press_interval_ms_{350};
  bool use_holds_{true};
  bool retried_unchanged_target_{false};
  Button last_button_{Button::IDLE};
  Screen starting_screen_{Screen::UNKNOWN};
  int starting_target_f_{UNKNOWN_TEMPERATURE};
  uint32_t tap_started_{0};
  unsigned taps_sent_{0};
};

}  // namespace esphome::chilipad
