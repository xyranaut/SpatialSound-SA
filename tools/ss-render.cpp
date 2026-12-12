// ss-render: renders pink noise going round the head, to listen to with
// headphones, and measures it; or the benchmark.
//
//   ss-render [--algorithm auto|hrtfhq|hrtf] [--speakers] [--yaw DEG] [out.wav]
//       one second at each of eight directions round the head (ahead, then
//       45 degrees at a time to the right), then above and below ahead;
//       each step's ear levels and interaural delay printed
//   ss-render --bench [--algorithm ...] [--voices N] [--seconds S]
//       N sounds (47) moving round for S seconds (30) of 1024-frame calls:
//       milliseconds per call, on average and at most

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <string>
#include <vector>

#include "common.h"
#include "spatialsound.h"

namespace {

void Log(void*, const char* line) { std::fprintf(stderr, "spatialsound: %s\n", line); }

ss_vec3 At(float azimuth, float elevation, float dist) {
  float a = azimuth * float(M_PI) / 180, el = elevation * float(M_PI) / 180;
  return {dist * std::sin(a) * std::cos(el), dist * std::cos(a) * std::cos(el), dist * std::sin(el)};
}

double Seconds() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return double(ts.tv_sec) + ts.tv_nsec * 1e-9;
}

int Usage() {
  std::fprintf(stderr,
               "usage: ss-render [--algorithm auto|hrtfhq|hrtf] [--speakers] [--yaw DEG] [out.wav]\n"
               "       ss-render --bench [--algorithm auto|hrtfhq|hrtf] [--voices N] [--seconds S]\n");
  return 2;
}

}  // namespace

int main(int argc, char** argv) {
  ss_config c = {};
  c.sample_rate = sst::kRate;
  c.output = SS_OUTPUT_HEADPHONES;
  c.log = Log;
  bool bench = false;
  int voices = 47;
  float seconds = 30, yaw = 0;
  const char* out_path = nullptr;
  for (int i = 1; i < argc; i++) {
    std::string a = argv[i];
    if (a == "--bench") {
      bench = true;
    } else if (a == "--algorithm" && i + 1 < argc) {
      std::string v = argv[++i];
      c.algorithm = v == "hrtfhq" ? SS_ALGORITHM_HRTFHQ : v == "hrtf" ? SS_ALGORITHM_HRTF : SS_ALGORITHM_AUTO;
    } else if (a == "--speakers") {
      c.output = SS_OUTPUT_SPEAKERS;
      c.flags |= SS_SPEAKERS;
    } else if (a == "--yaw" && i + 1 < argc) {
      yaw = float(std::atof(argv[++i]));
    } else if (a == "--voices" && i + 1 < argc) {
      voices = std::max(1, std::atoi(argv[++i]));
    } else if (a == "--seconds" && i + 1 < argc) {
      seconds = float(std::atof(argv[++i]));
    } else if (a[0] != '-' && !out_path) {
      out_path = argv[i];
    } else {
      return Usage();
    }
  }
  c.max_voices = uint32_t(std::max(voices, 64));
  ss_engine* e = ss_create(&c);
  if (!e) {
    std::fprintf(stderr, "ss-render: SpatialSound didn't start\n");
    return 1;
  }
  ss_listener(e, {0, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0, 0, 0});
  if (yaw) ss_head_override(e, yaw, 0, 0);

  if (bench) {
    std::vector<std::vector<float>> in(static_cast<size_t>(voices), std::vector<float>(sst::kChunk));
    std::vector<const float*> inputs(static_cast<size_t>(voices));
    std::vector<uint32_t> ids(static_cast<size_t>(voices));
    sst::Noise n(11);
    for (int v = 0; v < voices; v++) {
      for (float& x : in[size_t(v)]) x = 0.05f * n.Next();
      inputs[size_t(v)] = in[size_t(v)].data();
      ids[size_t(v)] = uint32_t(v + 1);
    }
    std::vector<float> out(2 * sst::kChunk);
    const int calls = int(seconds * sst::kRate / sst::kChunk);
    double total = 0, most = 0;
    for (int k = 0; k < calls; k++) {
      for (int v = 0; v < voices; v++)
        ss_voice(e, ids[size_t(v)], At(float(v * 360 / voices + k), float(v % 5 * 10 - 20), 3 + float(v % 7)),
                 {0, 0, 0}, 1);
      double t0 = Seconds();
      ss_mix(e, ids.data(), inputs.data(), uint32_t(voices), out.data(), sst::kChunk);
      double ms = (Seconds() - t0) * 1000;
      total += ms;
      most = std::max(most, ms);
    }
    std::printf("%d sounds, %d calls of 1024 frames (%.1f ms each): %.3f ms on average, %.3f ms at most\n", voices,
                calls, 1000.0 * sst::kChunk / sst::kRate, total / calls, most);
    ss_destroy(e);
    return 0;
  }

  struct Step {
    float az, el;
  };
  std::vector<Step> steps;
  for (int k = 0; k < 8; k++) steps.push_back({float(k * 45), 0});
  steps.push_back({0, 45});
  steps.push_back({0, -45});
  std::vector<float> all;
  std::printf("  azimuth elevation   left dB  right dB   ITD ms\n");
  for (const Step& s : steps) {
    sst::Take t = sst::Render(e, At(s.az, s.el, 5), 1.0f, 1, 21, true);
    double pin = sst::Power(t.in, 4096);
    int lag = sst::Lag(t.l, t.r, 60);
    std::printf("  %7.0f %9.0f  %8.2f  %8.2f  %+7.3f\n", s.az > 180 ? s.az - 360 : s.az, s.el,
                sst::Db(sst::Power(t.l, 4096) / pin), sst::Db(sst::Power(t.r, 4096) / pin),
                -lag / double(sst::kRate) * 1000);
    for (size_t i = 0; i < t.l.size(); i++) {
      all.push_back(t.l[i]);
      all.push_back(t.r[i]);
    }
  }
  if (out_path) {
    if (!sst::WriteWav(out_path, all, uint32_t(sst::kRate))) {
      std::fprintf(stderr, "ss-render: can't write %s\n", out_path);
      return 1;
    }
    std::printf("wrote %s\n", out_path);
  }
  ss_destroy(e);
  return 0;
}
