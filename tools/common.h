// Helpers for the tests and ss-render: noise, measurements, rendering a
// sound at a place, WAV files.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "spatialsound.h"

namespace sst {

constexpr float kRate = 48000;
constexpr uint32_t kChunk = 1024;

// White or pink noise, deterministic.
struct Noise {
  uint32_t seed;
  bool pink;
  float b[7] = {};
  explicit Noise(uint32_t s, bool p = false) : seed(s), pink(p) {}
  float White() {
    seed = seed * 1664525u + 1013904223u;
    return float(int32_t(seed) >> 8) / float(1 << 23);
  }
  float Next() {
    float w = White();
    if (!pink) return 0.5f * w;
    // Paul Kellet's filter.
    b[0] = 0.99886f * b[0] + w * 0.0555179f;
    b[1] = 0.99332f * b[1] + w * 0.0750759f;
    b[2] = 0.96900f * b[2] + w * 0.1538520f;
    b[3] = 0.86650f * b[3] + w * 0.3104856f;
    b[4] = 0.55000f * b[4] + w * 0.5329522f;
    b[5] = -0.7616f * b[5] - w * 0.0168980f;
    float p = b[0] + b[1] + b[2] + b[3] + b[4] + b[5] + b[6] + w * 0.5362f;
    b[6] = w * 0.115926f;
    return p * 0.11f;
  }
};

inline double Power(const std::vector<float>& v, size_t from = 0) {
  double s = 0;
  for (size_t i = from; i < v.size(); i++) s += double(v[i]) * v[i];
  return v.size() > from ? s / double(v.size() - from) : 0;
}
inline double Db(double power_ratio) { return 10 * std::log10(std::max(power_ratio, 1e-30)); }

// The lag k (samples) maximising sum l[i] r[i + k]: negative when the right
// channel leads (the sound reaches the right ear first).
inline int Lag(const std::vector<float>& l, const std::vector<float>& r, int max_lag) {
  double best = -1e300;
  int at = 0;
  for (int k = -max_lag; k <= max_lag; k++) {
    double s = 0;
    for (size_t i = size_t(max_lag); i + size_t(max_lag) < l.size(); i++) s += double(l[i]) * r[size_t(int(i) + k)];
    if (s > best) best = s, at = k;
  }
  return at;
}

// A band-pass (RBJ, constant peak gain) over a signal: its power in the
// band around `hz`.
inline double BandPower(const std::vector<float>& v, double hz, double q, size_t from = 0) {
  double w = 2 * M_PI * hz / kRate, a = std::sin(w) / (2 * q), c = std::cos(w);
  double b0 = a, b2 = -a, a0 = 1 + a, a1 = -2 * c, a2 = 1 - a;
  double x1 = 0, x2 = 0, y1 = 0, y2 = 0, s = 0;
  for (size_t i = 0; i < v.size(); i++) {
    double y = (b0 * v[i] + b2 * x2 - a1 * y1 - a2 * y2) / a0;
    x2 = x1, x1 = v[i], y2 = y1, y1 = y;
    if (i >= from) s += y * y;
  }
  return v.size() > from ? s / double(v.size() - from) : 0;
}

struct Take {
  std::vector<float> in, l, r;
};

// Renders `seconds` of noise from a sound at `pos` (the listener at the
// origin facing +y, z up), one ss_mix per kChunk frames.
inline Take Render(ss_engine* e, ss_vec3 pos, float seconds, float gain = 1, uint32_t seed = 7, bool pink = false) {
  ss_listener(e, {0, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0, 0, 0});
  Take t;
  Noise n(seed, pink);
  std::vector<float> in(kChunk), out(2 * kChunk);
  const uint32_t id = 1;
  const float* inputs[1] = {in.data()};
  for (uint32_t done = 0; done < uint32_t(seconds * kRate); done += kChunk) {
    for (float& x : in) x = n.Next();
    std::fill(out.begin(), out.end(), 0.0f);
    ss_voice(e, id, pos, {0, 0, 0}, gain);
    ss_mix(e, &id, inputs, 1, out.data(), kChunk);
    t.in.insert(t.in.end(), in.begin(), in.end());
    for (uint32_t i = 0; i < kChunk; i++) {
      t.l.push_back(out[2 * i]);
      t.r.push_back(out[2 * i + 1]);
    }
  }
  ss_voice_end(e, id);
  return t;
}

// A stereo 32-bit float WAV.
inline bool WriteWav(const char* path, const std::vector<float>& interleaved, uint32_t rate) {
  FILE* f = std::fopen(path, "wb");
  if (!f) return false;
  auto u32 = [&](uint32_t v) { std::fwrite(&v, 4, 1, f); };
  auto u16 = [&](uint16_t v) { std::fwrite(&v, 2, 1, f); };
  uint32_t data = uint32_t(interleaved.size() * 4);
  std::fwrite("RIFF", 1, 4, f);
  u32(36 + data);
  std::fwrite("WAVEfmt ", 1, 8, f);
  u32(16);
  u16(3);
  u16(2);
  u32(rate);
  u32(rate * 8);
  u16(8);
  u16(32);
  std::fwrite("data", 1, 4, f);
  u32(data);
  std::fwrite(interleaved.data(), 4, interleaved.size(), f);
  return std::fclose(f) == 0;
}

}  // namespace sst
