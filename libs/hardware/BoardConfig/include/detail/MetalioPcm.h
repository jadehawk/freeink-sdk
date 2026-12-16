#pragma once

#include <cstdint>
#include <cstddef>

namespace freeink { namespace metalio {
// Match the vendor's squared software volume and 32-bit I2S slots without
// shifting a negative signed value (undefined behavior in C++).
inline int32_t outputSample(int16_t sample, uint8_t volume) {
  const uint32_t v = volume > 100 ? 100 : volume;
  const int32_t gain = v * v * 65536u / 10000u;
  return static_cast<int32_t>(static_cast<int64_t>(sample) * gain);
}

// Metalio Plus audiobook volume uses the vendor's squared curve with a
// fixed +6 dB full-scale gain. Peak-limit one block with linked stereo gain.
// Instant attack and gradual release; no heap or lookahead queue.
class AudiobookLimiter {
 public:
  static constexpr uint32_t GainQ16=130762;
  void apply(int32_t* samples, size_t count) {
    constexpr uint32_t Unity = 65536;
    constexpr uint32_t requested = GainQ16;
    uint32_t peak = 0;
    for (size_t i = 0; i < count; ++i) {
      const auto s = int64_t(samples[i]);
      const uint32_t abs = static_cast<uint32_t>(s < 0 ? -s : s);
      if (abs > peak) peak = abs;
    }
    // 0.98 full scale leaves headroom for conversion in the module.
    constexpr uint32_t ceiling = 2104533974u;
    uint32_t allowed = requested;
    if (peak) {
      const uint64_t limit = (uint64_t(ceiling) * Unity) / peak;
      if (limit < allowed) allowed = static_cast<uint32_t>(limit);
    }
    if (gain_ > allowed) gain_ = allowed;
    else if (gain_ < allowed) gain_ += (allowed - gain_ + 24) / 25;
    for (size_t i = 0; i < count; ++i)
      samples[i] = static_cast<int32_t>(int64_t(samples[i]) * gain_ / Unity);
  }
 private:
  uint32_t gain_ = GainQ16;
};

inline int16_t inputSample(int32_t sample) {
  // The vendor takes the left slot, shifted by 12, with saturation.
  const int32_t value = sample >> 12;
  return value > INT16_MAX ? INT16_MAX : value < INT16_MIN ? INT16_MIN : static_cast<int16_t>(value);
}
} }  // namespace freeink::metalio
