// COPY of esphome/components/rate_of_change/slope.h from our ESPHome fork (branch rate-of-change).
// Used only by the host tests here. If you change the fork's copy, copy it here too.
#pragma once
// Windowed least-squares slope estimator.
//
// Pure C++ with no ESPHome dependencies, so the exact same code is compiled into
// the firmware and into the host unit test (test/test_slope.cpp).
//
// Fits x = a + m*t through the last N (time, value) samples and returns m.
// Real timestamps are used, so uneven sample spacing is handled correctly.
// Times are stored as uint32_t milliseconds; differences are taken as unsigned,
// which makes millis() rollover (every ~49.7 days) harmless.

#include <cstddef>
#include <cstdint>
#include <cmath>
#include <vector>

namespace esphome {
namespace rate_of_change {

class SlopeEstimator {
 public:
  void configure(size_t window_size, size_t min_samples) {
    this->window_size_ = window_size < 2 ? 2 : window_size;
    this->min_samples_ = min_samples < 2 ? 2 : min_samples;
    if (this->min_samples_ > this->window_size_) this->min_samples_ = this->window_size_;
    this->buf_.assign(this->window_size_, Sample{0, 0.0f});
    this->head_ = 0;
    this->count_ = 0;
  }

  void reset() {
    this->head_ = 0;
    this->count_ = 0;
  }

  size_t count() const { return this->count_; }

  // Add a sample. Returns the slope in value-units per SECOND, or NAN when there
  // are too few samples or the samples span no time.
  float add(uint32_t t_ms, float x) {
    if (std::isnan(x)) return NAN;
    this->buf_[this->head_] = Sample{t_ms, x};
    this->head_ = (this->head_ + 1) % this->window_size_;
    if (this->count_ < this->window_size_) this->count_++;
    if (this->count_ < this->min_samples_) return NAN;

    const size_t oldest = (this->head_ + this->window_size_ - this->count_) % this->window_size_;
    const uint32_t t0 = this->buf_[oldest].ms;

    // Pass 1: means. Times are seconds since the oldest sample (keeps floats small).
    float mean_t = 0.0f, mean_x = 0.0f;
    for (size_t k = 0; k < this->count_; k++) {
      const Sample &s = this->buf_[(oldest + k) % this->window_size_];
      mean_t += static_cast<uint32_t>(s.ms - t0) / 1000.0f;
      mean_x += s.x;
    }
    const float n = static_cast<float>(this->count_);
    mean_t /= n;
    mean_x /= n;

    // Pass 2: centred sums. This is numerically steadier than the
    // (n*Sxt - St*Sx) / (n*Stt - St^2) form, which subtracts two large numbers.
    float sxx = 0.0f, sxy = 0.0f;
    for (size_t k = 0; k < this->count_; k++) {
      const Sample &s = this->buf_[(oldest + k) % this->window_size_];
      const float dt = static_cast<uint32_t>(s.ms - t0) / 1000.0f - mean_t;
      sxx += dt * dt;
      sxy += dt * (s.x - mean_x);
    }
    if (sxx < 1e-9f) return NAN;  // all samples at the same instant
    return sxy / sxx;
  }

 private:
  struct Sample {
    uint32_t ms;
    float x;
  };
  std::vector<Sample> buf_;
  size_t head_{0};
  size_t count_{0};
  size_t window_size_{2};
  size_t min_samples_{2};
};

}  // namespace rate_of_change
}  // namespace esphome
