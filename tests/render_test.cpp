// render_test: sounds at known places rendered offline through the library
// (AUSpatialMixer, no audio device), checked by ear-level measurements:
//  - to the right: the right ear louder by more than 6 dB and first by
//    0.3-0.8 ms; to the left the other way;
//  - ahead and behind: the ears equal, behind duller (4-8 kHz lower);
//  - above and below: different spectra;
//  - the head turned right 30 degrees (overridden, or as a tracked pose)
//    hears a sound ahead as a sound 30 degrees to the left;
//  - no distance attenuation (1 m and 50 m alike), ahead at equal power,
//    the gain applied;
//  - a sound jumping across glides through the call;
//  - Doppler's pitch ratio (and a host resampling by it hears it);
//  - the voice pool; speakers;
//  - the cost of 47 sounds.

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <vector>

#include "common.h"
#include "spatialsound.h"

namespace {

int g_failures = 0;

#define CHECK(cond)                                                                   \
  do {                                                                                \
    if (!(cond)) {                                                                    \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      g_failures++;                                                                   \
    }                                                                                 \
  } while (0)

void Log(void*, const char* line) { std::printf("  [spatialsound] %s\n", line); }

ss_engine* Make(uint32_t flags = 0, ss_output output = SS_OUTPUT_HEADPHONES, ss_algorithm algo = SS_ALGORITHM_AUTO,
                uint32_t max_voices = 0) {
  ss_config c = {};
  c.sample_rate = sst::kRate;
  c.max_frames = sst::kChunk;
  c.max_voices = max_voices;
  c.flags = flags;
  c.output = output;
  c.algorithm = algo;
  c.doppler_factor = 1;
  c.log = Log;
  ss_engine* e = ss_create(&c);
  CHECK(e != nullptr);
  if (!e) {
    std::fprintf(stderr, "render_test: no engine\n");
    std::exit(1);
  }
  return e;
}

constexpr size_t kSkip = 4096;  // (filters filling)

struct Ears {
  double l, r, in;  // dB, l and r relative to the input
  double ild;       // r - l, dB
  int lag;          // samples, < 0: right first
  double band_l, band_r;  // 4-8 kHz, dB relative to the input's band
};

Ears Measure(ss_engine* e, ss_vec3 pos, float gain = 1) {
  sst::Take t = sst::Render(e, pos, 1.0f, gain);
  Ears m;
  double pin = sst::Power(t.in, kSkip);
  m.l = sst::Db(sst::Power(t.l, kSkip) / pin);
  m.r = sst::Db(sst::Power(t.r, kSkip) / pin);
  m.in = sst::Db(pin);
  m.ild = m.r - m.l;
  m.lag = sst::Lag(t.l, t.r, 60);
  double bin = sst::BandPower(t.in, 5700, 1.4, kSkip);
  m.band_l = sst::Db(sst::BandPower(t.l, 5700, 1.4, kSkip) / bin);
  m.band_r = sst::Db(sst::BandPower(t.r, 5700, 1.4, kSkip) / bin);
  return m;
}

void Print(const char* what, const Ears& m) {
  std::printf("%-28s L %6.2f dB  R %6.2f dB  ILD %6.2f dB  ITD %+.3f ms  4-8 kHz L %6.2f R %6.2f dB\n", what, m.l,
              m.r, m.ild, -m.lag / double(sst::kRate) * 1000, m.band_l, m.band_r);
}

ss_vec3 At(float azimuth, float elevation, float dist) {  // degrees; > 0 right, up
  float a = azimuth * float(M_PI) / 180, el = elevation * float(M_PI) / 180;
  return {dist * std::sin(a) * std::cos(el), dist * std::cos(a) * std::cos(el), dist * std::sin(el)};
}

double Seconds() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return double(ts.tv_sec) + ts.tv_nsec * 1e-9;
}

}  // namespace

int main() {
  ss_engine* e = Make();
  ss_statistics st;
  ss_stats(e, &st);
  std::printf("level trim %+.2f dB, personalised HRTF %s\n", st.trim_db, st.personalized_hrtf ? "yes" : "no");
  CHECK(ss_spatialising(e));

  // Left and right.
  Ears right = Measure(e, At(90, 0, 5)), left = Measure(e, At(-90, 0, 5));
  Print("right (90)", right);
  Print("left (-90)", left);
  CHECK(right.ild > 6 && left.ild < -6);
  CHECK(right.lag < 0 && left.lag > 0);  // the near ear first
  for (int lag : {right.lag, left.lag}) {
    double ms = std::abs(lag) / double(sst::kRate) * 1000;
    CHECK(ms >= 0.3 && ms <= 0.8);
  }
  Ears r30 = Measure(e, At(30, 0, 5)), l30 = Measure(e, At(-30, 0, 5));
  Print("right (30)", r30);
  Print("left (-30)", l30);
  CHECK(r30.ild > 3 && l30.ild < -3 && r30.lag < 0 && l30.lag > 0);

  // Ahead and behind: the ears alike; behind duller.
  Ears ahead = Measure(e, At(0, 0, 5)), behind = Measure(e, At(180, 0, 5));
  Print("ahead (0)", ahead);
  Print("behind (180)", behind);
  CHECK(std::fabs(ahead.ild) < 1 && std::fabs(behind.ild) < 1);
  CHECK(std::abs(ahead.lag) <= 1 && std::abs(behind.lag) <= 1);
  // (The band relative to the whole: behind loses more of 4-8 kHz.)
  double tilt_ahead = (ahead.band_l + ahead.band_r) / 2 - (ahead.l + ahead.r) / 2;
  double tilt_behind = (behind.band_l + behind.band_r) / 2 - (behind.l + behind.r) / 2;
  double band_drop = (ahead.band_l + ahead.band_r) / 2 - (behind.band_l + behind.band_r) / 2;
  std::printf("4-8 kHz behind: %.2f dB lower than ahead (%.2f dB relative to the whole)\n", band_drop,
              tilt_ahead - tilt_behind);
  CHECK(band_drop >= 2);

  // Ahead at equal power: the ears' power the sound's.
  double front_power = sst::Db(std::pow(10.0, ahead.l / 10) + std::pow(10.0, ahead.r / 10));
  std::printf("ahead: %.2f dB of the sound's power\n", front_power);
  CHECK(std::fabs(front_power) < 0.5);

  // Above and below: different spectra (the ears' 4-8 kHz band).
  Ears up = Measure(e, At(0, 45, 5)), down = Measure(e, At(0, -45, 5));
  Print("above (0, 45)", up);
  Print("below (0, -45)", down);
  double spectral = std::fabs((up.band_l - up.l) - (down.band_l - down.l));
  for (double hz : {2000.0, 9000.0, 12000.0}) {
    sst::Take tu = sst::Render(e, At(0, 45, 5), 0.5f), td = sst::Render(e, At(0, -45, 5), 0.5f);
    double du = sst::Db(sst::BandPower(tu.l, hz, 2, kSkip) / sst::Power(tu.l, kSkip));
    double dd = sst::Db(sst::BandPower(td.l, hz, 2, kSkip) / sst::Power(td.l, kSkip));
    std::printf("  %5.0f Hz band, above vs below: %+.2f dB\n", hz, du - dd);
    spectral = std::max(spectral, std::fabs(du - dd));
  }
  CHECK(spectral > 1);

  // No distance attenuation; the gain applied.
  Ears near = Measure(e, At(0, 0, 1)), far = Measure(e, At(0, 0, 50)), half = Measure(e, At(0, 0, 5), 0.5f);
  std::printf("1 m vs 50 m: %+.2f dB; gain 0.5: %+.2f dB\n", (far.l + far.r - near.l - near.r) / 2,
              (half.l + half.r - ahead.l - ahead.r) / 2);
  CHECK(std::fabs((far.l + far.r - near.l - near.r) / 2) < 0.5);
  CHECK(std::fabs((half.l + half.r - ahead.l - ahead.r) / 2 + 6.02) < 0.1);

  // The head turned right 30 degrees hears ahead as 30 to the left:
  // overridden, then as a tracked pose (straight at first, then turned).
  ss_head_override(e, 30, 0, 0);
  Ears turned = Measure(e, At(0, 0, 5));
  Print("ahead, head right 30", turned);
  CHECK(std::fabs(turned.ild - l30.ild) < 1 && std::abs(turned.lag - l30.lag) <= 2);
  ss_stats(e, &st);
  CHECK(st.head == SS_HEAD_STATE_OVERRIDDEN && std::fabs(st.head_yaw - 30) < 0.1f);
  ss_head_override(e, NAN, 0, 0);
  ss_head_pose(e, 1, 0, 0, 0, 0.0);  // the reference
  // Turned right: -30 degrees about z (up).
  float h = -30 * float(M_PI) / 180 / 2;
  ss_head_pose(e, std::cos(h), 0, 0, std::sin(h), 0.02);
  Ears tracked = Measure(e, At(0, 0, 5));
  Print("ahead, tracked head right 30", tracked);
  CHECK(std::fabs(tracked.ild - l30.ild) < 1 && std::abs(tracked.lag - l30.lag) <= 2);
  ss_stats(e, &st);
  CHECK(st.head == SS_HEAD_STATE_TRACKING && std::fabs(st.head_yaw - 30) < 0.5f);
  // Recentred: the turned head is ahead now.
  ss_head_recenter(e);
  ss_head_pose(e, std::cos(h), 0, 0, std::sin(h), 0.04);
  Ears recentred = Measure(e, At(0, 0, 5));
  CHECK(std::fabs(recentred.ild) < 1);
  ss_destroy(e);

  // Yaw only: a nod is ignored.
  {
    ss_engine* y = Make(SS_HEAD_YAW_ONLY);
    ss_head_pose(y, 1, 0, 0, 0, 0);
    float p = 25 * float(M_PI) / 180 / 2;  // looking up 25
    ss_head_pose(y, std::cos(p), std::sin(p), 0, 0, 0.02);
    sst::Render(y, At(0, 0, 5), 0.05f);
    ss_stats(y, &st);
    CHECK(std::fabs(st.head_pitch) < 0.01f);
    ss_destroy(y);
  }

  // A sound jumping from the left to the right between calls glides (the
  // AU's own smoothing): its first samples still on the left, the end of
  // the call on the right.
  {
    ss_engine* g = Make();
    ss_listener(g, {0, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0, 0, 0});
    sst::Noise n(3);
    std::vector<float> in(sst::kChunk), out(2 * sst::kChunk);
    const float* inputs[1] = {in.data()};
    uint32_t id = 9;
    for (int k = 0; k < 3; k++) {
      for (float& x : in) x = n.Next();
      std::fill(out.begin(), out.end(), 0.0f);
      ss_voice(g, id, k < 2 ? At(-90, 0, 5) : At(90, 0, 5), {0, 0, 0}, 1);
      ss_mix(g, &id, inputs, 1, out.data(), sst::kChunk);
    }
    double first[2] = {}, last[2] = {};
    for (uint32_t i = 0; i < 48; i++) first[0] += out[2 * i] * out[2 * i], first[1] += out[2 * i + 1] * out[2 * i + 1];
    for (uint32_t j = sst::kChunk - 256; j < sst::kChunk; j++)
      last[0] += out[2 * j] * out[2 * j], last[1] += out[2 * j + 1] * out[2 * j + 1];
    std::printf("jump left to right: first 1 ms ILD %+.1f dB, last 5 ms %+.1f dB\n", sst::Db(first[1] / first[0]),
                sst::Db(last[1] / last[0]));
    CHECK(first[0] > first[1] && last[1] > last[0]);
    ss_destroy(g);
  }

  // Doppler: the pitch ratio, and a host resampling a tone by it.
  {
    ss_engine* d = Make(SS_DOPPLER);
    ss_listener(d, {0, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0, 0, 0});
    ss_voice(d, 1, {0, 10, 0}, {0, 20, 0}, 1);  // going away at 20 m/s
    float away = ss_voice_pitch(d, 1);
    ss_voice(d, 1, {0, 10, 0}, {0, -20, 0}, 1);  // coming at 20 m/s
    float coming = ss_voice_pitch(d, 1);
    ss_listener(d, {0, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0, 15, 0});  // the listener going to it
    ss_voice(d, 1, {0, 10, 0}, {0, 0, 0}, 1);
    float listener = ss_voice_pitch(d, 1);
    std::printf("Doppler: away %.5f (343/363 = %.5f), coming %.5f (343/323 = %.5f), listener %.5f (358/343 = %.5f)\n",
                away, 343.0 / 363, coming, 343.0 / 323, listener, 358.0 / 343);
    CHECK(std::fabs(away - 343.0 / 363) < 1e-4 && std::fabs(coming - 343.0 / 323) < 1e-4 &&
          std::fabs(listener - 358.0 / 343) < 1e-4);
    // A 1 kHz tone resampled by the host at the ratio, through the mix.
    ss_listener(d, {0, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0, 0, 0});
    std::vector<float> in(sst::kChunk), out(2 * sst::kChunk), l;
    const float* inputs[1] = {in.data()};
    uint32_t id = 1;
    double phase = 0;
    for (int k = 0; k < 47; k++) {
      ss_voice(d, id, {0, 10, 0}, {0, 20, 0}, 1);
      double step = 1000.0 / sst::kRate * ss_voice_pitch(d, id);
      for (float& x : in) x = float(0.5 * std::sin(2 * M_PI * (phase += step)));
      std::fill(out.begin(), out.end(), 0.0f);
      ss_mix(d, &id, inputs, 1, out.data(), sst::kChunk);
      for (uint32_t i = 0; i < sst::kChunk; i++) l.push_back(out[2 * i]);
    }
    int crossings = 0, first = -1, last = -1;
    for (size_t i = kSkip + 1; i < l.size(); i++)
      if (l[i - 1] < 0 && l[i] >= 0) {
        if (first < 0) first = int(i);
        last = int(i);
        crossings++;
      }
    double hz = (crossings - 1) / ((last - first) / double(sst::kRate));
    std::printf("Doppler through the mix: %.2f Hz (1 kHz going away at 20 m/s: %.2f Hz)\n", hz, 1000 * 343.0 / 363);
    CHECK(std::fabs(hz / (1000 * 343.0 / 363) - 1) < 0.01);
    ss_destroy(d);
    // Without SS_DOPPLER, 1.
    ss_engine* n = Make();
    ss_voice(n, 1, {0, 10, 0}, {0, 20, 0}, 1);
    CHECK(ss_voice_pitch(n, 1) == 1.0f);
    ss_destroy(n);
  }

  // The voice pool: room for 4; a sound not given to ss_mix is silent.
  {
    ss_engine* p = Make(0, SS_OUTPUT_HEADPHONES, SS_ALGORITHM_AUTO, 4);
    for (uint32_t id = 1; id <= 4; id++) CHECK(ss_voice(p, id, {0, 1, 0}, {0, 0, 0}, 1));
    CHECK(!ss_voice(p, 5, {0, 1, 0}, {0, 0, 0}, 1));
    CHECK(ss_voice(p, 2, {1, 1, 0}, {0, 0, 0}, 1));  // (already has room)
    ss_voice_end(p, 3);
    CHECK(ss_voice(p, 5, {0, 1, 0}, {0, 0, 0}, 1));
    ss_stats(p, &st);
    CHECK(st.refused == 1);
    std::vector<float> in(sst::kChunk, 0.25f), out(2 * sst::kChunk, 0.0f);
    const float* inputs[1] = {in.data()};
    uint32_t id = 4;
    ss_mix(p, &id, inputs, 1, out.data(), sst::kChunk);
    double some = sst::Power(out);
    std::fill(out.begin(), out.end(), 0.0f);
    ss_mix(p, &id, inputs, 0, out.data(), sst::kChunk);
    CHECK(some > 1e-4 && sst::Power(out) == 0);
    ss_destroy(p);
  }

  // Speakers: not spatialised unless asked; with SS_SPEAKERS, at the same
  // level ahead.
  {
    ss_engine* s = Make(0, SS_OUTPUT_SPEAKERS);
    CHECK(!ss_spatialising(s));
    ss_destroy(s);
    s = Make(SS_SPEAKERS, SS_OUTPUT_SPEAKERS);
    CHECK(ss_spatialising(s));
    Ears m = Measure(s, At(0, 0, 5));
    Print("built-in speakers, ahead", m);
    CHECK(std::fabs(sst::Db(std::pow(10.0, m.l / 10) + std::pow(10.0, m.r / 10))) < 0.5);
    ss_destroy(s);
  }

  // The cost: 47 sounds moving round, 30 s of 1024-frame calls.
  for (ss_algorithm a : {SS_ALGORITHM_AUTO, SS_ALGORITHM_HRTFHQ, SS_ALGORITHM_HRTF}) {
    ss_engine* b = Make(0, SS_OUTPUT_HEADPHONES, a);
    const int voices = 47;
    std::vector<std::vector<float>> in(voices, std::vector<float>(sst::kChunk));
    std::vector<const float*> inputs(voices);
    std::vector<uint32_t> ids(voices);
    sst::Noise n(11);
    for (int v = 0; v < voices; v++) {
      for (float& x : in[size_t(v)]) x = 0.05f * n.Next();
      inputs[size_t(v)] = in[size_t(v)].data();
      ids[size_t(v)] = uint32_t(v + 1);
    }
    std::vector<float> out(2 * sst::kChunk);
    ss_listener(b, {0, 0, 0}, {0, 1, 0}, {0, 0, 1}, {0, 0, 0});
    const int calls = int(30 * sst::kRate / sst::kChunk);
    double t0 = Seconds();
    float worst = 0;
    for (int k = 0; k < calls; k++) {
      for (int v = 0; v < voices; v++)
        ss_voice(b, ids[size_t(v)], At(float(v * 360 / voices + k), float(v % 5 * 10 - 20), 3 + float(v % 7)),
                 {0, 0, 0}, 1);
      ss_mix(b, ids.data(), inputs.data(), voices, out.data(), sst::kChunk);
      if (k % 47 == 46) {
        ss_stats(b, &st);
        worst = std::max(worst, st.mix_ms_max);
      }
    }
    double avg = (Seconds() - t0) * 1000 / calls;
    std::printf("cost, %s: %d sounds, %.3f ms per 1024 frames on average (most %.3f ms); budget 2 ms\n",
                a == SS_ALGORITHM_AUTO ? "spatial audio" : a == SS_ALGORITHM_HRTFHQ ? "HRTFHQ" : "HRTF", voices,
                avg, double(worst));
    if (a == SS_ALGORITHM_AUTO) CHECK(avg < 2.0);
    ss_destroy(b);
  }

  if (g_failures) {
    std::fprintf(stderr, "render_test: %d failure(s)\n", g_failures);
    return 1;
  }
  std::printf("render_test: ok\n");
  return 0;
}
