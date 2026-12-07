#include "chilipad.h"

#include "esphome/components/json/json_util.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <driver/gpio.h>
#include <esp_rom_gpio.h>
#include <esp_timer.h>
#include <soc/gpio_sig_map.h>
#include <soc/soc_caps.h>

namespace esphome::chilipad {

static constexpr char TAG[] = "chilipad";
static constexpr uint32_t MAX_REFRESH_US = 5000;
static constexpr uint32_t DISPLAY_FRAME_GAP_MS = 250;
static constexpr uint32_t CONFIRM_ON_MS = 60;
static constexpr uint32_t CONFIRM_OFF_MS = 750;
static constexpr uint32_t UART_PRIORITY_MS = 1000;
static constexpr size_t UART_READ_BUDGET = 4096;
static constexpr uint32_t TAP_INTERVAL_MS = 350;
// Allow a 40-frame hold and release (~1.28 s) plus time for readback to settle.
static constexpr uint32_t HOLD_INTERVAL_MS = 1500;
static constexpr int HOLD_MIN_DISTANCE_F = 12;
static constexpr uint32_t STARTUP_READBACK_MS = 2000;
static constexpr uint32_t TAP_TIMEOUT_MS = 2500;
// The panel sync high is about 4.1 ms. Only change sources in the longer preamble.
static constexpr uint32_t PANEL_PREAMBLE_US = 5000;
// Crossing the entire range takes at most 62 setpoint taps plus power.
static constexpr unsigned MAX_TAPS = 64;

static uint32_t display_settle_ms(Screen screen) {
  if (screen == Screen::UNKNOWN)
    return 0;
  return screen == Screen::OFF ? CONFIRM_OFF_MS : CONFIRM_ON_MS;
}

static float to_celsius(int fahrenheit) {
  return fahrenheit == UNKNOWN_TEMPERATURE ? NAN : (fahrenheit - 32) * (5.0f / 9.0f);
}

static int dock_setpoint_f(float fahrenheit) {
  const int rounded = std::lround(
      std::clamp(fahrenheit, static_cast<float>(LOW_SETPOINT_F), static_cast<float>(HIGH_SETPOINT_F)));
  if (rounded < MIN_NUMERIC_SETPOINT_F)
    return LOW_SETPOINT_F;
  if (rounded > MAX_NUMERIC_SETPOINT_F)
    return HIGH_SETPOINT_F;
  return rounded;
}

void ChilipadClimate::setup() {
  rmt_tx_channel_config_t channel{};
  channel.gpio_num = static_cast<gpio_num_t>(this->button_pin_->get_pin());
  channel.clk_src = RMT_CLK_SRC_DEFAULT;
  channel.resolution_hz = 1000000;
  channel.mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL;
  channel.trans_queue_depth = 1;
  channel.flags.init_level = 1;
  esp_err_t error = rmt_new_tx_channel(&channel, &this->tx_channel_);
  if (error == ESP_OK && this->panel_button_pin_ != nullptr) {
    gpio_io_config_t output{};
    error = gpio_get_io_config(channel.gpio_num, &output);
    this->rmt_output_signal_ = output.sig_out;
  }
  if (error == ESP_OK) {
    rmt_copy_encoder_config_t encoder{};
    error = rmt_new_copy_encoder(&encoder, &this->tx_encoder_);
  }
  if (error == ESP_OK) {
    rmt_tx_event_callbacks_t callbacks{};
    callbacks.on_trans_done = tap_finished_;
    error = rmt_tx_register_event_callbacks(this->tx_channel_, &callbacks, this);
  }
  if (error == ESP_OK)
    error = rmt_enable(this->tx_channel_);
  if (error != ESP_OK) {
    ESP_LOGE(TAG, "Button transmitter setup failed: %s", esp_err_to_name(error));
    if (this->tx_encoder_ != nullptr)
      rmt_del_encoder(this->tx_encoder_);
    if (this->tx_channel_ != nullptr)
      rmt_del_channel(this->tx_channel_);
    this->mark_failed();
    return;
  }

  if (this->panel_button_pin_ != nullptr) {
    this->panel_button_pin_->setup();
    this->panel_button_isr_ = this->panel_button_pin_->to_isr();
    this->dock_button_isr_ = this->button_pin_->to_isr();
    this->panel_edge_us_ = esp_timer_get_time();
    this->panel_button_pin_->attach_interrupt(panel_button_interrupt_, this, gpio::INTERRUPT_ANY_EDGE);
    this->select_button_source_(false, true);
  } else {
    // Release any latched dock button in installations without a panel input.
    this->tap_started_ = millis();
    if (!this->send_tap_(Button::IDLE)) {
      ESP_LOGE(TAG, "Could not send the initial idle button frames");
      this->mark_failed();
      return;
    }
  }
  this->startup_started_ = millis();
  this->stb_pin_->setup();
  this->clk_pin_->setup();
  this->dio_pin_->setup();
  this->stb_isr_ = this->stb_pin_->to_isr();
  this->dio_isr_ = this->dio_pin_->to_isr();
  this->stb_pin_->attach_interrupt(strobe_interrupt_, this, gpio::INTERRUPT_ANY_EDGE);
  this->clk_pin_->attach_interrupt(clock_interrupt_, this, gpio::INTERRUPT_RISING_EDGE);
}

void ChilipadClimate::dump_config() {
  LOG_CLIMATE("", "Chilipad Dock Pro", this);
  LOG_PIN("  Dock button output: ", this->button_pin_);
  LOG_PIN("  Panel button input: ", this->panel_button_pin_);
  LOG_PIN("  Display STB: ", this->stb_pin_);
  LOG_PIN("  Display CLK: ", this->clk_pin_);
  LOG_PIN("  Display DIO: ", this->dio_pin_);
  ESP_LOGCONFIG(TAG, "  Dock UART readback: %s", this->parent_ != nullptr ? "enabled" : "disabled");
}

void IRAM_ATTR ChilipadClimate::panel_button_interrupt_(ChilipadClimate *self) {
  portENTER_CRITICAL_ISR(&self->button_lock_);
  self->panel_edge_us_ = esp_timer_get_time();
  // The GPIO latch follows the panel even while RMT owns the output pad.
  self->dock_button_isr_.digital_write(self->panel_button_isr_.digital_read());
  portEXIT_CRITICAL_ISR(&self->button_lock_);
}

bool ChilipadClimate::select_button_source_(bool inject, bool force) {
  if (this->panel_button_pin_ == nullptr)
    return true;

  portENTER_CRITICAL(&this->button_lock_);
  const bool high = this->panel_button_isr_.digital_read();
  const uint32_t elapsed = static_cast<uint32_t>(esp_timer_get_time()) - this->panel_edge_us_;
  const bool can_switch = force || (high && elapsed >= PANEL_PREAMBLE_US);
  if (can_switch) {
    this->dock_button_isr_.digital_write(high);
    const uint32_t signal = inject ? this->rmt_output_signal_ : SIG_GPIO_OUT_IDX;
    esp_rom_gpio_connect_out_signal(this->button_pin_->get_pin(), signal, false, false);
    this->button_override_ = inject;
  }
  portEXIT_CRITICAL(&this->button_lock_);
  return can_switch;
}

void IRAM_ATTR ChilipadClimate::clock_interrupt_(ChilipadClimate *self) {
  if (!self->receiving_ || self->stb_isr_.digital_read())
    return;
  const uint8_t bit = self->frame_bits_;
  if (bit >= sizeof(self->frame_) * 8) {
    self->frame_bits_ = sizeof(self->frame_) * 8 + 1;
    return;
  }
  const uint8_t shift = bit & 7;
  if (shift == 0)
    self->frame_[bit >> 3] = 0;
  if (self->dio_isr_.digital_read())
    self->frame_[bit >> 3] |= 1U << shift;
  self->frame_bits_++;
}

void IRAM_ATTR ChilipadClimate::strobe_interrupt_(ChilipadClimate *self) {
  if (!self->stb_isr_.digital_read()) {
    self->frame_bits_ = 0;
    self->receiving_ = true;
    return;
  }
  if (!self->receiving_)
    return;
  self->receiving_ = false;
  const uint64_t now_us = esp_timer_get_time();
  const uint8_t command = self->frame_[0];
  const uint8_t bits = self->frame_bits_;
  if (bits == 8 && command == 0x40) {
    self->refresh_part_ = 1;
    self->refresh_started_us_ = now_us;
    return;
  }
  if (static_cast<uint32_t>(now_us) - self->refresh_started_us_ > MAX_REFRESH_US) {
    self->refresh_part_ = 0;
    return;
  }

  if (self->refresh_part_ == 1 && bits == sizeof(self->frame_) * 8 && command == 0xC0) {
    for (size_t i = 0; i < RAM_BYTES; i++)
      self->pending_ram_[i] = self->frame_[i + 1];
    self->refresh_part_ = 2;
    return;
  }
  if (self->refresh_part_ == 2 && bits == 8 && (command & 0xF0) == 0x80) {
    portENTER_CRITICAL_ISR(&self->display_lock_);
    self->display_ram_ = self->pending_ram_;
    self->display_enabled_ = (command & 0x08) != 0;
    self->display_received_ms_ = now_us / 1000;
    self->display_pending_ = true;
    portEXIT_CRITICAL_ISR(&self->display_lock_);
  }
  self->refresh_part_ = 0;
}

climate::ClimateTraits ChilipadClimate::traits() {
  climate::ClimateTraits traits;
  traits.set_supported_modes({climate::CLIMATE_MODE_OFF, climate::CLIMATE_MODE_HEAT_COOL});
  traits.add_feature_flags(climate::CLIMATE_SUPPORTS_CURRENT_TEMPERATURE | climate::CLIMATE_SUPPORTS_ACTION);
  traits.set_visual_min_temperature(to_celsius(LOW_SETPOINT_F));
  traits.set_visual_max_temperature(to_celsius(HIGH_SETPOINT_F));
  traits.set_visual_target_temperature_step(1.0f);
  traits.set_visual_current_temperature_step(5.0f / 9.0f);
  return traits;
}

void ChilipadClimate::control(const climate::ClimateCall &call) {
  if (call.get_mode().has_value()) {
    this->desired_power_ = *call.get_mode() == climate::CLIMATE_MODE_OFF ? Screen::OFF : Screen::ON;
    if (this->desired_power_ == Screen::OFF) {
      this->state_changed_ |= this->desired_target_f_ != UNKNOWN_TEMPERATURE;
      this->desired_target_f_ = UNKNOWN_TEMPERATURE;
    }
  }
  if (call.get_target_temperature().has_value() && std::isfinite(*call.get_target_temperature())) {
    const int target = dock_setpoint_f(*call.get_target_temperature() * 1.8f + 32.0f);
    if (target != this->desired_target_f_)
      this->use_holds_ = true;
    this->desired_target_f_ = target;
  }
  this->taps_sent_ = 0;
}

void ChilipadClimate::loop() {
  DisplayRam ram;
  bool enabled;
  uint32_t received_ms;
  portENTER_CRITICAL(&this->display_lock_);
  const bool pending = this->display_pending_;
  if (pending) {
    ram = this->display_ram_;
    enabled = this->display_enabled_;
    received_ms = this->display_received_ms_;
    this->display_pending_ = false;
  }
  portEXIT_CRITICAL(&this->display_lock_);

  const uint32_t now = millis();
  if (pending && now - received_ms < DISPLAY_FRAME_GAP_MS) {
    if (received_ms - this->last_display_ms_ >= DISPLAY_FRAME_GAP_MS)
      this->candidate_ = {};
    this->last_display_ms_ = received_ms;
    this->process_display_(decode_display(ram, enabled), received_ms);
  }
  if (this->parent_ != nullptr)
    this->read_uart_(now);
  this->update_controls_(now);
  if (this->state_changed_ && this->startup_taps_remaining_ != 1 && this->power_.value != Screen::UNKNOWN) {
    this->mode = this->power_.value == Screen::ON ? climate::CLIMATE_MODE_HEAT_COOL : climate::CLIMATE_MODE_OFF;
    // Keep the displayed setpoint steady while the dock confirms each tap.
    if (this->desired_target_f_ == UNKNOWN_TEMPERATURE)
      this->target_temperature = to_celsius(this->target_.value);
    this->current_temperature = to_celsius(this->water_.value);
    this->action = climate::CLIMATE_ACTION_OFF;
    if (this->power_.value == Screen::ON) {
      this->action = climate::CLIMATE_ACTION_IDLE;
      if (this->target_.value != UNKNOWN_TEMPERATURE && this->water_.value != UNKNOWN_TEMPERATURE) {
        if (this->water_.value < this->target_.value)
          this->action = climate::CLIMATE_ACTION_HEATING;
        else if (this->water_.value > this->target_.value)
          this->action = climate::CLIMATE_ACTION_COOLING;
      }
    }
    this->state_changed_ = false;
    this->publish_state();
  }
}

void ChilipadClimate::process_display_(const DisplayReading &reading, uint32_t now) {
  if (reading.screen != this->candidate_.screen || reading.target_f != this->candidate_.target_f) {
    this->candidate_since_ = now;
    this->candidate_ = reading;
  }

  // A newly blank display after a requested power-off can confirm the tap
  // without waiting for the previous UART ON report to expire.
  const bool confirming_off = reading.screen == Screen::OFF && this->waiting_ &&
                              this->last_button_ == Button::POWER && this->starting_screen_ == Screen::ON &&
                              static_cast<int32_t>(this->candidate_since_ - this->tap_started_) >= 0;
  if (now - this->candidate_since_ < (confirming_off ? CONFIRM_ON_MS : display_settle_ms(reading.screen)))
    return;
  if (confirming_off && this->power_.value == Screen::ON)
    this->power_.from_uart = false;
  this->apply_reading_(reading, now, false);
}

void ChilipadClimate::read_uart_(uint32_t now) {
  uint8_t bytes[128];
  size_t remaining = std::min(UART_READ_BUDGET, this->available());
  while (remaining != 0) {
    const size_t count = std::min(remaining, sizeof(bytes));
    if (!this->read_array(bytes, count))
      return;
    remaining -= count;
    for (size_t i = 0; i < count; i++) {
      const uint8_t byte = bytes[i];
      if (byte == '\r' || byte == '\n') {
        if (!this->discard_uart_line_ && this->uart_line_size_ != 0) {
          this->uart_line_[this->uart_line_size_] = '\0';
          this->process_uart_line_({this->uart_line_.data(), this->uart_line_size_}, now);
        }
        this->uart_line_size_ = 0;
        this->discard_uart_line_ = false;
      } else if (!this->discard_uart_line_) {
        if (this->uart_line_size_ == this->uart_line_.size() - 1 || byte == 0)
          this->discard_uart_line_ = true;
        else
          this->uart_line_[this->uart_line_size_++] = byte;
      }
    }
  }
}

void ChilipadClimate::process_uart_line_(std::string_view line, uint32_t now) {
  const size_t start = line.find('{');
  const size_t end = line.rfind('}');
  if (start != std::string_view::npos && end != std::string_view::npos && end > start &&
      line.find("\"reported\"", start) < end) {
    json::parse_json(reinterpret_cast<const uint8_t *>(line.data() + start), end - start + 1, [&](JsonObject root) {
      // AWS replies can echo older state with service metadata. Use dock-originated reports.
      if (!root["version"].isNull() || !root["timestamp"].isNull())
        return false;
      const JsonVariantConst reported = root["state"]["reported"];
      DisplayReading reading;
      const JsonVariantConst power = reported["c"]["pwr"];
      if (power.is<bool>())
        reading.screen = power.as<bool>() ? Screen::ON : Screen::OFF;
      else if (power.is<int>() && (power.as<int>() == 0 || power.as<int>() == 1))
        reading.screen = power.as<int>() == 1 ? Screen::ON : Screen::OFF;
      const JsonVariantConst target = reported["c"]["setf"];
      if (target.is<float>()) {
        const float value = target.as<float>();
        if (value >= LOW_SETPOINT_F && value <= HIGH_SETPOINT_F)
          reading.target_f = dock_setpoint_f(value);
      }
      const JsonVariantConst water = reported["s"]["wtf"];
      if (water.is<uint8_t>())
        reading.water_f = water.as<uint8_t>();
      this->apply_reading_(reading, now, true);
      return true;
    });
    return;
  }

  if (line.find("button: Power state changed") != std::string_view::npos) {
    // This local log can arrive before MQTT connects. It confirms a toggle,
    // so it only gives us a direction when we know the tap's starting state.
    if (this->waiting_ && this->last_button_ == Button::POWER && this->starting_screen_ != Screen::UNKNOWN) {
      const Screen result = this->starting_screen_ == Screen::ON ? Screen::OFF : Screen::ON;
      this->apply_reading_({result}, now, true);
      ESP_LOGD(TAG, "Dock acknowledged power tap: %s", result == Screen::OFF ? "off" : "on");
    }
    return;
  }

  constexpr std::string_view marker = "control_task_manager: crr=";
  const size_t change = line.find(marker);
  if (change == std::string_view::npos)
    return;
  // The control task logs the new request as crr and the previous applied value as pn.
  const char *value = line.data() + change + marker.size();
  char *parsed_end;
  const float target = std::strtof(value, &parsed_end);
  if (parsed_end != value && std::isfinite(target) && std::string_view(parsed_end).starts_with("- pn="))
    this->apply_reading_({Screen::UNKNOWN, dock_setpoint_f(target)}, now, true);
}

void ChilipadClimate::apply_reading_(const DisplayReading &reading, uint32_t now, bool from_uart) {
  auto merge = [this, now, from_uart](auto &field, auto value, auto unknown, bool publish = true) {
    if (value == unknown)
      return;
    if (!from_uart && field.from_uart) {
      // A display frame from the mailbox can predate the last processed UART report.
      const auto age = static_cast<int32_t>(now - field.updated_ms);
      if (age < static_cast<int32_t>(UART_PRIORITY_MS))
        return;
    }
    this->state_changed_ |= publish && field.value != value;
    field = {value, now, from_uart};
  };
  merge(this->power_, reading.screen, Screen::UNKNOWN);
  merge(this->target_, reading.target_f, UNKNOWN_TEMPERATURE,
        this->desired_target_f_ == UNKNOWN_TEMPERATURE);
  merge(this->water_, reading.water_f, UNKNOWN_TEMPERATURE);
}

void ChilipadClimate::update_controls_(uint32_t now) {
  if (this->transmitting_.load(std::memory_order_acquire)) {
    if (now - this->tap_started_ >= TAP_TIMEOUT_MS) {
      if (this->button_override_)
        this->select_button_source_(false, true);
      this->cancel_request_("the button transmitter did not finish");
      this->mark_failed();
    }
    return;
  }
  if (this->button_override_ && !this->select_button_source_(false, now - this->tap_started_ >= TAP_TIMEOUT_MS))
    return;

  if (now - this->tap_started_ < (this->last_was_hold_ ? HOLD_INTERVAL_MS : TAP_INTERVAL_MS))
    return;

  if (this->startup_taps_remaining_ == 2) {
    if (this->power_.value != Screen::UNKNOWN || this->parent_ == nullptr)
      this->startup_taps_remaining_ = 0;
    else if (now - this->startup_started_ < STARTUP_READBACK_MS)
      return;
  }
  if (this->startup_taps_remaining_ == 1 && this->power_.value == Screen::UNKNOWN &&
      now - this->tap_started_ < TAP_TIMEOUT_MS)
    return;
  const bool probing = this->startup_taps_remaining_ != 0;

  const Screen power = this->power_.value;
  const int target = this->target_.value;
  if (this->waiting_) {
    const uint32_t elapsed = now - this->tap_started_;
    bool confirmed = false;
    if (this->last_button_ == Button::POWER) {
      confirmed = now - this->power_.updated_ms <= elapsed && power != this->starting_screen_;
    } else if (power == Screen::ON && now - this->target_.updated_ms <= elapsed) {
      confirmed = this->last_button_ == Button::PLUS ? target > this->starting_target_f_
                                                      : target < this->starting_target_f_;
    }
    if (!confirmed) {
      if (elapsed >= TAP_TIMEOUT_MS)
        this->cancel_request_("UART and display did not confirm the tap");
      return;
    }
    if (this->last_was_hold_) {
      const bool overshot = (this->last_button_ == Button::PLUS && target > this->desired_target_f_) ||
                            (this->last_button_ == Button::MINUS && target < this->desired_target_f_);
      if (overshot || std::abs(target - this->starting_target_f_) <= 1)
        this->use_holds_ = false;
    }
    this->waiting_ = false;
  }

  if (!probing && power == Screen::UNKNOWN)
    return;

  Button button;
  bool hold = false;
  if (probing) {
    button = Button::POWER;
  } else if (this->desired_power_ != Screen::UNKNOWN && this->desired_power_ != power) {
    button = Button::POWER;
  } else {
    this->desired_power_ = Screen::UNKNOWN;
    if (power == Screen::OFF || target == UNKNOWN_TEMPERATURE || this->desired_target_f_ == UNKNOWN_TEMPERATURE) {
      this->takeover_started_.reset();
      return;
    }
    if (this->desired_target_f_ == target) {
      this->state_changed_ |= this->target_temperature != to_celsius(target);
      this->desired_target_f_ = UNKNOWN_TEMPERATURE;
      this->takeover_started_.reset();
      return;
    }
    button = this->desired_target_f_ > target ? Button::PLUS : Button::MINUS;
    const int numeric_goal = std::clamp(this->desired_target_f_, MIN_NUMERIC_SETPOINT_F, MAX_NUMERIC_SETPOINT_F);
    hold = this->use_holds_ && target >= MIN_NUMERIC_SETPOINT_F && target <= MAX_NUMERIC_SETPOINT_F &&
           std::abs(numeric_goal - target) >= HOLD_MIN_DISTANCE_F;
  }

  if (this->taps_sent_ >= MAX_TAPS) {
    this->cancel_request_("tap limit reached");
    return;
  }
  if (!this->select_button_source_(true)) {
    if (!this->takeover_started_.has_value())
      this->takeover_started_ = now;
    else if (now - *this->takeover_started_ >= TAP_TIMEOUT_MS)
      this->cancel_request_("no panel button preamble to start the tap");
    return;
  }
  this->takeover_started_.reset();
  this->tap_started_ = now;
  if (!this->send_tap_(button, hold ? HOLD_FRAMES : TAP_FRAMES)) {
    if (this->button_override_)
      this->select_button_source_(false, true);
    this->cancel_request_("transmitter error");
    return;
  }
  this->last_was_hold_ = hold;
  if (probing) {
    if (--this->startup_taps_remaining_ == 0) {
      // The first tap's readback describes the temporary state.
      this->power_ = {Screen::UNKNOWN};
      this->candidate_ = {};
    }
    return;
  }
  this->taps_sent_++;
  this->last_button_ = button;
  this->starting_screen_ = power;
  this->starting_target_f_ = target;
  this->waiting_ = true;
}

bool IRAM_ATTR ChilipadClimate::tap_finished_(rmt_channel_handle_t, const rmt_tx_done_event_data_t *, void *arg) {
  static_cast<ChilipadClimate *>(arg)->transmitting_.store(false, std::memory_order_release);
  return false;
}

bool ChilipadClimate::send_tap_(Button button, size_t active_frames) {
  // A frame is 30.5 ms: preamble, sync, sixteen data widths, and parity.
  if (button == Button::IDLE)
    active_frames = 0;
  const size_t frames = active_frames + RELEASE_FRAMES;
  for (size_t frame = 0; frame < frames; frame++) {
    auto *symbols = this->symbols_.data() + frame * SYMBOLS_PER_FRAME;
    const uint32_t word = button_word(frame < active_frames ? button : Button::IDLE);
    symbols[0] = {.duration0 = 8100, .level0 = 1, .duration1 = 510, .level1 = 0};
    for (size_t i = 0; i < 9; i++) {
      const int bit = 17 - 2 * i;
      const auto duration = [word](int index) -> uint16_t {
        return (word & (1UL << index)) != 0 ? 1530 : 510;
      };
      const uint16_t high = i == 0 ? 4100 : duration(bit);
      symbols[i + 1] = {.duration0 = high, .level0 = 1, .duration1 = duration(bit - 1), .level1 = 0};
    }
  }

  rmt_transmit_config_t cfg{};
  cfg.flags.eot_level = 1;
  cfg.flags.queue_nonblocking = 1;
  const size_t bytes = frames * SYMBOLS_PER_FRAME * sizeof(rmt_symbol_word_t);
  this->transmitting_.store(true, std::memory_order_relaxed);
  const esp_err_t error = rmt_transmit(this->tx_channel_, this->tx_encoder_, this->symbols_.data(), bytes, &cfg);
  if (error != ESP_OK) {
    this->transmitting_.store(false, std::memory_order_relaxed);
    ESP_LOGE(TAG, "Failed to transmit button frames: %s", esp_err_to_name(error));
    return false;
  }
  return true;
}

void ChilipadClimate::cancel_request_(const char *reason) {
  ESP_LOGW(TAG, "Stopping Chilipad adjustment: %s", reason);
  this->desired_power_ = Screen::UNKNOWN;
  this->state_changed_ |= this->desired_target_f_ != UNKNOWN_TEMPERATURE;
  this->desired_target_f_ = UNKNOWN_TEMPERATURE;
  this->takeover_started_.reset();
  this->waiting_ = false;
  this->startup_taps_remaining_ = 0;
}

}  // namespace esphome::chilipad
