#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace esphome::chilipad {

constexpr size_t RAM_BYTES = 14;
using DisplayRam = std::array<uint8_t, RAM_BYTES>;
constexpr int UNKNOWN_TEMPERATURE = -1;
constexpr int LOW_SETPOINT_F = 45;
constexpr int HIGH_SETPOINT_F = 120;
constexpr int MIN_NUMERIC_SETPOINT_F = 55;
constexpr int MAX_NUMERIC_SETPOINT_F = 115;

enum class Screen { UNKNOWN, OFF, ON };
enum class Button : uint8_t { IDLE = 0, POWER = 1, PLUS = 2, MINUS = 4 };

struct DisplayReading {
  Screen screen{Screen::UNKNOWN};
  int target_f{UNKNOWN_TEMPERATURE};
  int water_f{UNKNOWN_TEMPERATURE};
};

inline int digit(uint8_t glyph) {
  constexpr uint8_t GLYPHS[] = {0xEB, 0x48, 0xD3, 0xDA, 0x78, 0xBA, 0xBB, 0xC8, 0xFB, 0xFA};
  for (int i = 0; i < 10; i++) {
    if (glyph == GLYPHS[i])
      return i;
  }
  return UNKNOWN_TEMPERATURE;
}

inline int number(uint8_t hundreds, uint8_t tens, uint8_t ones) {
  const int h = hundreds == 0 ? 0 : digit(hundreds);
  const int t = digit(tens);
  const int o = digit(ones);
  return h < 0 || t < 0 || o < 0 ? UNKNOWN_TEMPERATURE : h * 100 + t * 10 + o;
}

inline DisplayReading decode_display(const DisplayRam &ram, bool enabled) {
  if (!enabled)
    return {};

  DisplayRam glyphs = ram;
  for (size_t i = 0; i < RAM_BYTES; i += 2) {
    if (ram[i + 1] != 0)
      return {};
    glyphs[i] &= 0xFB;  // Bit 2 carries an indicator alongside each glyph.
  }
  if (glyphs == DisplayRam{})
    return {Screen::OFF};
  if (glyphs[12] != 0 || (ram[4] & 0x04) != 0)
    return {};

  const int water = number(glyphs[6], glyphs[8], glyphs[10]);
  // The bench capture shows water temperature with the setpoint digits blank.
  // This screen does not establish a power state or a usable setpoint.
  if (glyphs[0] == 0 && glyphs[2] == 0 && glyphs[4] == 0 && (ram[10] & 0x04) == 0)
    return {Screen::UNKNOWN, UNKNOWN_TEMPERATURE, water};

  int target = number(glyphs[2], glyphs[0], glyphs[4]);
  if (glyphs[2] == 0 && glyphs[0] == 0x23 && glyphs[4] == 0x1B)  // LO
    target = LOW_SETPOINT_F;
  else if (glyphs[2] == 0 && glyphs[0] == 0x79 && glyphs[4] == 0x21)  // HI
    target = HIGH_SETPOINT_F;
  else if (target < MIN_NUMERIC_SETPOINT_F || target > MAX_NUMERIC_SETPOINT_F)
    return {};

  return {Screen::ON, target, water};
}

inline uint32_t button_word(Button button) {
  const uint8_t mask = static_cast<uint8_t>(button);
  // Each supported press has one set bit and needs an even-parity bit of one.
  return (static_cast<uint32_t>((mask << 8) | (mask ^ 0xFF)) << 1) | (mask != 0);
}

}  // namespace esphome::chilipad
