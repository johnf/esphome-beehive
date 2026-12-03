#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace esphome {
namespace bee_audio {

// Rhythm of one kind of queen piping, in seconds and Hz
struct PipingPattern {
  float low_hz;
  float high_hz;
  float min_pulse;
  float max_pulse;
  float max_gap;
  uint8_t min_pulses;
  float long_pulse; // at least one pulse this long, 0 to not require one
  float max_jitter; // largest relative change between intervals, 0 for any
};

// A long note then shorter ones, from an emerged virgin queen
inline constexpr PipingPattern TOOTING = {360.0f, 550.0f, 0.12f, 2.0f,
                                          0.6f,   4,      0.4f,  0.0f};
// An even run of short notes, from queens still in their cells. Starts above
// the workers' own 250 Hz hum.
inline constexpr PipingPattern QUACKING = {275.0f, 360.0f, 0.07f, 0.35f,
                                           0.45f,  6,      0.0f,  0.35f};

// Finds a series of steady, similar-pitch pulses in successive spectra
class PipingTracker {
public:
  explicit PipingTracker(const PipingPattern &pattern) : pattern_(pattern) {}

  void reset() { *this = PipingTracker(this->pattern_); }
  bool detected() const { return this->detected_; }

  void add_hop(const float *power, float bin_hz, float floor, float threshold,
               float hop_s) {
    const int low = static_cast<int>(this->pattern_.low_hz / bin_hz);
    const int high = static_cast<int>(this->pattern_.high_hz / bin_hz);
    int peak = low;
    for (int k = low; k <= high; k++) {
      if (power[k] > power[peak]) {
        peak = k;
      }
    }

    // A peak on the band edge belongs to a sound outside the band
    const bool tonal =
        peak > low && peak < high && power[peak] > floor * threshold;
    const float hz = static_cast<float>(peak) * bin_hz;
    const float level = power[peak];

    this->now_++;
    if (this->tonal_hops_ > 0) {
      if (tonal && std::fabs(hz - this->last_hz_) <= 20.0f) {
        this->extend_(hz, level);

        return;
      }
      this->quietest_after_ = std::min(this->quietest_after_, level);
      // Brief dropouts don't split a note
      if (this->now_ - this->end_ <= MAX_DROPOUT_HOPS) {

        return;
      }
      this->end_pulse_(hop_s);
    }
    if (tonal) {
      this->start_ = this->now_;
      this->loudest_ = 0.0f;
      this->extend_(hz, level);
    } else {
      this->quietest_ = std::min(this->quietest_, level);
    }
  }

  void finish(float hop_s) { this->end_pulse_(hop_s); }

private:
  static constexpr uint32_t MAX_DROPOUT_HOPS = 3;

  // Notes are separated by near silence (10 dB); a hum only wavers
  static constexpr float MIN_CONTRAST = 10.0f;

  void extend_(float hz, float level) {
    this->loudest_ = std::max(this->loudest_, level);
    this->quietest_after_ = level;
    this->tonal_hops_++;
    this->end_ = this->now_;
    this->last_hz_ = hz;
    this->sum_hz_ += hz;
  }

  void end_pulse_(float hop_s) {
    if (this->tonal_hops_ == 0) {

      return;
    }
    const float duration =
        static_cast<float>(this->end_ - this->start_ + 1) * hop_s;
    const float hz = this->sum_hz_ / static_cast<float>(this->tonal_hops_);
    const float quietest = this->quietest_;
    this->tonal_hops_ = 0;
    this->sum_hz_ = 0.0f;

    if (duration < this->pattern_.min_pulse) {
      this->quietest_ = std::min(quietest, this->quietest_after_);

      return;
    }
    this->quietest_ = this->quietest_after_;
    if (duration > this->pattern_.max_pulse) {
      this->pulses_ = 0;

      return;
    }

    const float gap =
        static_cast<float>(this->start_ - this->previous_end_) * hop_s;
    const float interval =
        static_cast<float>(this->start_ - this->previous_start_) * hop_s;
    if (this->pulses_ > 0 && (gap > this->pattern_.max_gap ||
                              std::fabs(hz - this->series_hz_) > 40.0f ||
                              quietest * MIN_CONTRAST > this->loudest_)) {
      this->pulses_ = 0;
    }
    if (this->pulses_ > 1 && this->pattern_.max_jitter > 0.0f &&
        std::fabs(interval - this->interval_) >
            this->pattern_.max_jitter * this->interval_) {
      this->pulses_ = 1;
    }
    if (this->pulses_ == 0) {
      this->has_long_ = false;
    }

    this->pulses_++;
    this->series_hz_ = hz;
    this->interval_ = interval;
    this->previous_start_ = this->start_;
    this->previous_end_ = this->end_;
    this->has_long_ |= duration >= this->pattern_.long_pulse;
    if (this->pulses_ >= this->pattern_.min_pulses && this->has_long_) {
      this->detected_ = true;
    }
  }

  PipingPattern pattern_;
  uint32_t now_{0};
  uint32_t start_{0};
  uint32_t end_{0};
  uint32_t previous_start_{0};
  uint32_t previous_end_{0};
  uint32_t tonal_hops_{0};
  float last_hz_{0.0f};
  float sum_hz_{0.0f};
  float series_hz_{0.0f};
  float interval_{0.0f};
  float loudest_{0.0f};
  float quietest_{0.0f};       // since the previous note
  float quietest_after_{0.0f}; // since the current note's last tonal hop
  uint8_t pulses_{0};
  bool has_long_{false};
  bool detected_{false};
};

// Median power of the piping range, so a few loud tones don't raise it
inline float piping_floor(const float *power, float bin_hz) {
  float sorted[80];
  const size_t last = static_cast<size_t>(TOOTING.high_hz / bin_hz);
  size_t n = 0;
  for (size_t k = static_cast<size_t>(200.0f / bin_hz); k <= last && n < 80; k++) {
    sorted[n++] = power[k];
  }
  std::nth_element(sorted, sorted + n / 2, sorted + n);

  return sorted[n / 2];
}

} // namespace bee_audio
} // namespace esphome
