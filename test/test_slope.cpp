// Host unit test for the slope estimator (no ESPHome needed).
// Build:  g++ -std=c++17 -O1 -Ithird_party test_slope.cpp -o test_slope && ./test_slope
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include "slope.h"

using esphome::rate_of_change::SlopeEstimator;

static int fails = 0;
#define CHECK(cond, ...)                         \
  do {                                           \
    if (!(cond)) {                               \
      fails++;                                   \
      std::printf("FAIL: " __VA_ARGS__);         \
      std::printf("\n");                         \
    }                                            \
  } while (0)

static bool near(float a, float b, float tol) { return std::fabs(a - b) <= tol; }

int main() {
  // 1. Perfect line, even spacing: 0.5 %/min = 0.008333 /s
  {
    SlopeEstimator e;
    e.configure(8, 4);
    float last = NAN;
    for (int i = 0; i < 20; i++) last = e.add(1000 + i * 10000u, 50.0f + 0.5f * (i * 10.0f / 60.0f));
    CHECK(near(last * 60.0f, 0.5f, 1e-3f), "even line: got %.5f /min", last * 60.0f);
  }
  // 2. Perfect line, UNEVEN spacing (a fixed-dt formula would get this wrong)
  {
    SlopeEstimator e;
    e.configure(6, 3);
    const uint32_t gaps[] = {10000, 3000, 25000, 7000, 12000, 1000, 40000, 5000};
    uint32_t t = 500;
    float last = NAN;
    for (uint32_t g : gaps) {
      t += g;
      last = e.add(t, 40.0f + 2.0f * (t / 60000.0f));  // 2 per minute
    }
    CHECK(near(last * 60.0f, 2.0f, 2e-3f), "uneven line: got %.5f /min", last * 60.0f);
  }
  // 3. Flat signal is zero, not noise
  {
    SlopeEstimator e;
    e.configure(8, 4);
    float last = NAN;
    for (int i = 0; i < 12; i++) last = e.add(i * 10000u, 55.5f);
    CHECK(near(last, 0.0f, 1e-6f), "flat: got %.8f", last);
  }
  // 4. Warm-up: NaN until min_samples
  {
    SlopeEstimator e;
    e.configure(8, 4);
    CHECK(std::isnan(e.add(0, 1.0f)), "sample 1 should be NaN");
    CHECK(std::isnan(e.add(10000, 2.0f)), "sample 2 should be NaN");
    CHECK(std::isnan(e.add(20000, 3.0f)), "sample 3 should be NaN");
    CHECK(!std::isnan(e.add(30000, 4.0f)), "sample 4 should be a number");
  }
  // 5. NaN readings are ignored and do not disturb the window
  {
    SlopeEstimator e;
    e.configure(6, 3);
    for (int i = 0; i < 6; i++) e.add(i * 10000u, 10.0f + i);
    size_t before = e.count();
    CHECK(std::isnan(e.add(70000, NAN)), "NaN input should return NaN");
    CHECK(e.count() == before, "NaN input should not be stored");
  }
  // 6. millis() rollover in the middle of the window
  {
    SlopeEstimator e;
    e.configure(6, 3);
    uint32_t t = 0xFFFFFFFFu - 25000u;  // wraps after ~2.5 samples
    float last = NAN;
    for (int i = 0; i < 8; i++) {
      last = e.add(t, 30.0f + 1.0f * (i * 10.0f / 60.0f));  // 1 per minute
      t += 10000u;
    }
    CHECK(near(last * 60.0f, 1.0f, 1e-3f), "rollover: got %.5f /min", last * 60.0f);
  }
  // 7. All samples at the same instant -> NaN, no divide by zero
  {
    SlopeEstimator e;
    e.configure(4, 2);
    e.add(5000, 1.0f);
    CHECK(std::isnan(e.add(5000, 2.0f)), "zero time span should be NaN");
  }
  // 8. Noise: windowed slope beats the two-point difference. Truth = 0.4 /min,
  //    noise sigma = 0.1, 10 s sampling, window of 12.
  {
    std::mt19937 rng(42);
    std::normal_distribution<float> noise(0.0f, 0.1f);
    SlopeEstimator e;
    e.configure(12, 4);
    double se_win = 0, se_two = 0;
    int n = 0;
    float prev = 0;
    for (int i = 0; i < 600; i++) {
      float x = 50.0f + 0.4f * (i * 10.0f / 60.0f) + noise(rng);
      float s = e.add(i * 10000u, x);
      if (i > 0 && !std::isnan(s)) {
        float two = (x - prev) / 10.0f;
        se_win += std::pow(s * 60.0f - 0.4f, 2);
        se_two += std::pow(two * 60.0f - 0.4f, 2);
        n++;
      }
      prev = x;
    }
    double rmse_win = std::sqrt(se_win / n), rmse_two = std::sqrt(se_two / n);
    std::printf("noise test: RMSE windowed = %.3f /min, two-point = %.3f /min (%.1fx better)\n", rmse_win, rmse_two,
                rmse_two / rmse_win);
    CHECK(rmse_win < rmse_two / 3.0, "windowed slope should be at least 3x better than two-point");
  }

  std::printf(fails ? "\n%d check(s) FAILED\n" : "\nall checks passed\n", fails);
  return fails ? 1 : 0;
}
