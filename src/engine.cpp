// The engine: one AUSpatialMixer with a bus per sound, pulled by the host's
// mixer through ss_mix (no audio device of its own).
//
// Each bus is mono float at the host's rate, fed by a render callback from
// the samples ss_mix was given, with the sound's gain ramped across the
// call. Its direction (azimuth, elevation) is where the sound is relative
// to the listener, turned by the head's pose; the AU's distance
// attenuation and reverb are off (the host's level is the sound's level).
//
// Measured on an M1 (spike, 12 Dec 2026), 47 sounds per 1024 frames:
//  - the AU glides an azimuth change itself (a jump from one side to the
//    other takes about 128 frames), so a call is one render, the direction
//    set once (four 256-frame slices with the direction moving between
//    them cost 1.7 times as much for nothing heard);
//  - Distance: 0 renders in the head (no direction at all); a change of it
//    costs about four times a render and gave renders of up to 120 ms, so
//    every bus stays at kDistance (with attenuation off it only nudges the
//    level between ears by about 1 dB);
//  - Apple's spatial audio for headphones (SS_ALGORITHM_AUTO) about
//    0.1-0.4 ms (the Mac idle or busy), HRTFHQ about three times that,
//    HRTF more and lopsided (2.6 dB louder on the right ahead).

#include <AudioToolbox/AudioToolbox.h>
#include <mach/mach_time.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "internal.h"
#include "pose.h"
#include "spatialsound.h"

namespace {

constexpr uint32_t kSlice = 1024;  // frames per AudioUnitRender
constexpr float kDistance = 2.0f;  // metres, every sound's (above)

ss::Vec V(const ss_vec3& v) { return {v.x, v.y, v.z}; }
ss::Vec Sub(const ss::Vec& a, const ss::Vec& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
float Dot(const ss::Vec& a, const ss::Vec& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
ss::Vec Cross(const ss::Vec& a, const ss::Vec& b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
ss::Vec Unit(const ss::Vec& v, const ss::Vec& fallback) {
  float l = std::sqrt(Dot(v, v));
  if (!(l > 1e-6f) || !std::isfinite(l)) return fallback;
  return {v.x / l, v.y / l, v.z / l};
}

// Degrees a to b, the short way round, at t.
float AngleLerp(float a, float b, float t) {
  float d = std::remainder(b - a, 360.0f);
  float r = a + d * t;
  return std::remainder(r, 360.0f);
}

UInt32 OutputType(ss_output o) {
  switch (o) {
    case SS_OUTPUT_SPEAKERS:
      return kSpatialMixerOutputType_BuiltInSpeakers;
    case SS_OUTPUT_EXTERNAL:
      return kSpatialMixerOutputType_ExternalSpeakers;
    default:
      return kSpatialMixerOutputType_Headphones;
  }
}

struct Bus {
  ss_engine* engine = nullptr;
  uint32_t index = 0;
  uint32_t id = 0;
  bool used = false;
  bool enabled = false;  // the AU's Enable
  bool aimed = false;    // has a direction (az, el)
  ss::Vec pos, vel;
  float gain = 1, gain_applied = 1;
  float az = 0, el = 0;        // where the last ss_mix left it
  float to_az = 0, to_el = 0;  // where this one takes it
  float set_az = NAN, set_el = NAN;  // last given to the AU
  // This slice's samples (null: silence) and gain: in[i] * (g0 + dg * (i + 1)).
  const float* in = nullptr;
  const float* src = nullptr;  // this ss_mix's samples
  float g0 = 0, dg = 0;
  std::vector<float> own;  // for a callback given no buffer
};

double Ms(uint64_t ticks) {
  static const double scale = [] {
    mach_timebase_info_data_t tb;
    mach_timebase_info(&tb);
    return double(tb.numer) / tb.denom / 1e6;
  }();
  return double(ticks) * scale;
}

}  // namespace

struct ss_engine {
  ss_config cfg{};
  uint32_t max_voices = 64, max_frames = 1024;
  float speed = 343.0f;
  ss::Log log;
  AudioUnit au = nullptr;
  std::unique_ptr<ss::Route> route;
  std::unique_ptr<ss::Head> head;
  std::vector<Bus> buses;  // max_voices, then the one for calibrating
  std::vector<float> left, right;
  std::vector<const float*> piece;  // inputs offset into a long ss_mix
  Float64 sample_time = 0;
  // The listener.
  ss::Vec lpos, lfwd{0, 1, 0}, lup{0, 0, 1}, lright{1, 0, 0}, lvel;
  // Output: the type the AU renders for, and the level matching per type.
  ss_algorithm algorithm = SS_ALGORITHM_AUTO;
  int au_output = -1;
  float trims[4] = {1, 1, 1, 1};
  bool personalized = false;
  // ss_state (version 0.3).
  float health = 1, blast_distance = -1, blast_damage = 0;
  bool underwater = false;
  // Statistics.
  std::atomic<uint32_t> st_voices{0}, st_refused{0}, st_mixes{0};
  std::atomic<float> st_avg{0}, st_max{0}, st_yaw{0}, st_pitch{0}, st_roll{0};
  std::atomic<int> st_output{SS_OUTPUT_HEADPHONES};

  ~ss_engine();
  bool Init(const ss_config& c);
  ss_output Output() const {
    return cfg.output != SS_OUTPUT_AUTO ? cfg.output : route ? route->Current() : SS_OUTPUT_HEADPHONES;
  }
  bool Spatialising() const { return (cfg.flags & SS_SPEAKERS) || Output() == SS_OUTPUT_HEADPHONES; }
  Bus* Find(uint32_t id) {
    for (uint32_t i = 0; i < max_voices; i++)
      if (buses[i].used && buses[i].id == id) return &buses[i];
    return nullptr;
  }
  void Enable(Bus& b, bool on) {
    if (b.enabled == on) return;
    AudioUnitSetParameter(au, kSpatialMixerParam_Enable, kAudioUnitScope_Input, b.index, on ? 1 : 0, 0);
    b.enabled = on;
  }
  void Aim(Bus& b, float az, float el) {
    if (!(std::fabs(az - b.set_az) < 0.01f)) {
      AudioUnitSetParameter(au, kSpatialMixerParam_Azimuth, kAudioUnitScope_Input, b.index, az, 0);
      b.set_az = az;
    }
    if (!(std::fabs(el - b.set_el) < 0.01f)) {
      AudioUnitSetParameter(au, kSpatialMixerParam_Elevation, kAudioUnitScope_Input, b.index, el, 0);
      b.set_el = el;
    }
  }
  bool Render(uint32_t frames) {
    AudioBufferList* abl = reinterpret_cast<AudioBufferList*>(abl_storage);
    abl->mNumberBuffers = 2;
    abl->mBuffers[0] = {1, frames * 4, left.data()};
    abl->mBuffers[1] = {1, frames * 4, right.data()};
    AudioUnitRenderActionFlags flags = 0;
    AudioTimeStamp ts{};
    ts.mFlags = kAudioTimeStampSampleTimeValid;
    ts.mSampleTime = sample_time;
    sample_time += frames;
    return AudioUnitRender(au, &flags, &ts, 0, frames, abl) == noErr;
  }
  void SetOutputType(ss_output o);
  float Calibrate();
  void MixPiece(const uint32_t* ids, const float* const* inputs, uint32_t n, float* out, uint32_t frames);
  void Logf(const char* fmt, ...) __attribute__((format(printf, 2, 3)));

  alignas(16) uint8_t abl_storage[sizeof(AudioBufferList) + sizeof(AudioBuffer)];
};

namespace {

OSStatus Input(void* ref, AudioUnitRenderActionFlags*, const AudioTimeStamp*, UInt32, UInt32 frames,
               AudioBufferList* io) {
  Bus* b = static_cast<Bus*>(ref);
  if (!io || io->mNumberBuffers < 1) return noErr;
  if (!io->mBuffers[0].mData) {
    if (b->own.size() < frames) return kAudioUnitErr_TooManyFramesToProcess;
    io->mBuffers[0].mData = b->own.data();
  }
  float* d = static_cast<float*>(io->mBuffers[0].mData);
  io->mBuffers[0].mDataByteSize = frames * 4;
  if (!b->in) {
    std::memset(d, 0, frames * 4);
    return noErr;
  }
  for (UInt32 i = 0; i < frames; i++) d[i] = b->in[i] * (b->g0 + b->dg * float(i + 1));
  return noErr;
}

}  // namespace

void ss_engine::Logf(const char* fmt, ...) {
  if (!log) return;
  char buf[512];
  va_list ap;
  va_start(ap, fmt);
  std::vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  log(buf);
}

ss_engine::~ss_engine() {
  head.reset();
  route.reset();
  if (au) {
    AudioUnitUninitialize(au);
    AudioComponentInstanceDispose(au);
  }
}

bool ss_engine::Init(const ss_config& c) {
  cfg = c;
  if (!(c.sample_rate >= 8000 && c.sample_rate <= 384000)) return false;
  max_voices = c.max_voices ? c.max_voices : 64;
  max_frames = c.max_frames ? c.max_frames : 1024;
  if (max_voices > 512 || max_frames > 16384) return false;
  speed = c.speed_of_sound > 0 ? c.speed_of_sound : 343.0f;
  algorithm = c.algorithm;
  if (c.log) {
    ss_log_fn fn = c.log;
    void* user = c.user;
    log = [fn, user](const std::string& line) { fn(user, line.c_str()); };
  }

  AudioComponentDescription d = {kAudioUnitType_Mixer, kAudioUnitSubType_SpatialMixer, kAudioUnitManufacturer_Apple,
                                 0, 0};
  AudioComponent comp = AudioComponentFindNext(nullptr, &d);
  if (!comp || AudioComponentInstanceNew(comp, &au) != noErr) {
    au = nullptr;
    Logf("no AUSpatialMixer");
    return false;
  }
  const UInt32 bus_count = max_voices + 1;
  buses.resize(bus_count);
  left.resize(kSlice);
  right.resize(kSlice);
  piece.resize(max_voices);
  auto set = [&](AudioUnitPropertyID id, AudioUnitScope scope, AudioUnitElement el, const void* v, UInt32 size,
                 const char* what) {
    OSStatus e = AudioUnitSetProperty(au, id, scope, el, v, size);
    if (e != noErr) Logf("AUSpatialMixer: %s refused (%d)", what, int(e));
    return e == noErr;
  };
  bool ok = set(kAudioUnitProperty_ElementCount, kAudioUnitScope_Input, 0, &bus_count, 4, "bus count");
  UInt32 max_slice = kSlice;
  ok &= set(kAudioUnitProperty_MaximumFramesPerSlice, kAudioUnitScope_Global, 0, &max_slice, 4, "slice size");
  AudioStreamBasicDescription mono = {};
  mono.mSampleRate = c.sample_rate;
  mono.mFormatID = kAudioFormatLinearPCM;
  mono.mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked | kAudioFormatFlagIsNonInterleaved;
  mono.mBytesPerPacket = mono.mBytesPerFrame = 4;
  mono.mFramesPerPacket = 1;
  mono.mChannelsPerFrame = 1;
  mono.mBitsPerChannel = 32;
  AudioStreamBasicDescription stereo = mono;
  stereo.mChannelsPerFrame = 2;
  ok &= set(kAudioUnitProperty_StreamFormat, kAudioUnitScope_Output, 0, &stereo, sizeof stereo, "output format");
  UInt32 zero = 0;
  set(kAudioUnitProperty_UsesInternalReverb, kAudioUnitScope_Global, 0, &zero, 4, "no reverb");
  UInt32 personal = kSpatialMixerPersonalizedHRTFMode_Auto;
  set(kAudioUnitProperty_SpatialMixerPersonalizedHRTFMode, kAudioUnitScope_Global, 0, &personal, 4,
      "personalised HRTF");
  UInt32 algo = algorithm == SS_ALGORITHM_HRTFHQ ? kSpatializationAlgorithm_HRTFHQ
                : algorithm == SS_ALGORITHM_HRTF ? kSpatializationAlgorithm_HRTF
                                                 : kSpatializationAlgorithm_UseOutputType;
  UInt32 mode = kSpatialMixerSourceMode_PointSource;
  UInt32 render = kSpatialMixerRenderingFlags_InterAuralDelay;  // not DistanceAttenuation
  for (UInt32 i = 0; i < bus_count && ok; i++) {
    Bus& b = buses[i];
    b.engine = this;
    b.index = i;
    b.own.resize(kSlice);
    ok &= set(kAudioUnitProperty_StreamFormat, kAudioUnitScope_Input, i, &mono, sizeof mono, "input format");
    AURenderCallbackStruct cb = {Input, &b};
    ok &= set(kAudioUnitProperty_SetRenderCallback, kAudioUnitScope_Input, i, &cb, sizeof cb, "input");
    ok &= set(kAudioUnitProperty_SpatializationAlgorithm, kAudioUnitScope_Input, i, &algo, 4, "algorithm");
    set(kAudioUnitProperty_SpatialMixerSourceMode, kAudioUnitScope_Input, i, &mode, 4, "point source");
    set(kAudioUnitProperty_SpatialMixerRenderingFlags, kAudioUnitScope_Input, i, &render, 4, "rendering flags");
    // (Its default is 30 % of its own reverb.)
    AudioUnitSetParameter(au, kSpatialMixerParam_ReverbBlend, kAudioUnitScope_Input, i, 0, 0);
    AudioUnitSetParameter(au, kSpatialMixerParam_Distance, kAudioUnitScope_Input, i, kDistance, 0);
    AudioUnitSetParameter(au, kSpatialMixerParam_Enable, kAudioUnitScope_Input, i, 0, 0);
  }
  UInt32 type = OutputType(SS_OUTPUT_HEADPHONES);
  ok &= set(kAudioUnitProperty_SpatialMixerOutputType, kAudioUnitScope_Global, 0, &type, 4, "output type");
  au_output = SS_OUTPUT_HEADPHONES;
  if (!ok || AudioUnitInitialize(au) != noErr) {
    Logf("AUSpatialMixer would not start");
    return false;
  }
  UInt32 using_personal = 0, size = 4;
  if (AudioUnitGetProperty(au, kAudioUnitProperty_SpatialMixerAnyInputIsUsingPersonalizedHRTF,
                           kAudioUnitScope_Global, 0, &using_personal, &size) == noErr)
    personalized = using_personal != 0;

  // The level of each output type's rendering, matched.
  for (ss_output o : {SS_OUTPUT_SPEAKERS, SS_OUTPUT_EXTERNAL, SS_OUTPUT_HEADPHONES}) {
    if (algorithm != SS_ALGORITHM_AUTO && o != SS_OUTPUT_HEADPHONES) continue;
    SetOutputType(o);
    trims[o] = Calibrate();
  }
  if (algorithm != SS_ALGORITHM_AUTO) trims[SS_OUTPUT_SPEAKERS] = trims[SS_OUTPUT_EXTERNAL] = trims[SS_OUTPUT_HEADPHONES];
  if (!(trims[SS_OUTPUT_HEADPHONES] > 0)) {
    Logf("AUSpatialMixer renders nothing");
    return false;
  }

  if (c.output == SS_OUTPUT_AUTO) route = std::make_unique<ss::Route>(log);
  head = std::make_unique<ss::Head>((c.flags & SS_HEAD_TRACKING) != 0, (c.flags & SS_HEAD_YAW_ONLY) != 0, log);
  SetOutputType(Output());
  Logf("SpatialSound %s: %s, %u sounds, %.0f Hz, level %+.1f dB%s", SS_VERSION,
       algorithm == SS_ALGORITHM_HRTFHQ ? "HRTFHQ" : algorithm == SS_ALGORITHM_HRTF ? "HRTF" : "spatial audio",
       max_voices, double(c.sample_rate), 20 * std::log10(double(trims[au_output])),
       personalized ? ", personalised" : "");
  return true;
}

void ss_engine::SetOutputType(ss_output o) {
  if (int(o) == au_output) return;
  UInt32 type = OutputType(o);
  if (AudioUnitSetProperty(au, kAudioUnitProperty_SpatialMixerOutputType, kAudioUnitScope_Global, 0, &type, 4) !=
      noErr) {
    AudioUnitUninitialize(au);
    AudioUnitSetProperty(au, kAudioUnitProperty_SpatialMixerOutputType, kAudioUnitScope_Global, 0, &type, 4);
    AudioUnitInitialize(au);
  }
  au_output = int(o);
  st_output = int(o);
}

// The trim that brings a sound straight ahead to equal power (the two
// ears' power the sound's), from a burst of noise on the spare bus.
float ss_engine::Calibrate() {
  Bus& b = buses[max_voices];
  std::vector<float> noise(kSlice);
  uint32_t seed = 12345;
  double pin = 0, pout = 0;
  Enable(b, true);
  b.set_az = b.set_el = NAN;
  Aim(b, 0, 0);
  b.g0 = 1;
  b.dg = 0;
  b.in = noise.data();
  for (int k = 0; k < 48; k++) {
    for (float& x : noise) {
      seed = seed * 1664525u + 1013904223u;
      x = float(int32_t(seed) >> 8) / float(1 << 23) * 0.5f;
    }
    if (!Render(kSlice)) {
      pout = 0;
      break;
    }
    if (k < 8) continue;  // (the filters filling)
    for (uint32_t i = 0; i < kSlice; i++) {
      pin += double(noise[i]) * noise[i];
      pout += double(left[i]) * left[i] + double(right[i]) * right[i];
    }
  }
  b.in = nullptr;
  Enable(b, false);
  AudioUnitReset(au, kAudioUnitScope_Input, b.index);
  return pout > 0 ? float(std::sqrt(pin / pout)) : 0.0f;
}

void ss_engine::MixPiece(const uint32_t* ids, const float* const* inputs, uint32_t n, float* out, uint32_t frames) {
  ss::Quat pose = head->Current();
  for (uint32_t i = 0; i < max_voices; i++) buses[i].src = nullptr;
  uint32_t active = 0;
  for (uint32_t i = 0; i < n; i++) {
    Bus* b = Find(ids[i]);
    if (!b || !inputs[i]) continue;
    b->src = inputs[i];
    active++;
    ss::Vec rel = Sub(b->pos, lpos);
    ss::Vec v = {Dot(rel, lright), Dot(rel, lfwd), Dot(rel, lup)};
    float az, el, dist;
    if (ss::Direction(pose, v, &az, &el, &dist)) {
      b->to_az = az;
      b->to_el = el;
    } else if (!b->aimed) {  // at the listener before it was anywhere: ahead
      b->to_az = b->to_el = 0;
    }  // (else where it was)
    if (!b->aimed) {
      b->az = b->to_az;
      b->el = b->to_el;
      b->gain_applied = b->gain;
      b->aimed = true;
    }
  }
  for (uint32_t i = 0; i < max_voices; i++) Enable(buses[i], buses[i].src != nullptr);
  st_voices.store(active, std::memory_order_relaxed);
  if (!active) return;
  const float trim = trims[au_output];
  const uint32_t slices = (frames + kSlice - 1) / kSlice;
  uint32_t off = 0;
  for (uint32_t s = 0; s < slices; s++) {
    const uint32_t len = (frames - off) / (slices - s);
    const float t = float(s + 1) / float(slices);
    for (uint32_t i = 0; i < max_voices; i++) {
      Bus& b = buses[i];
      if (!b.src) continue;
      Aim(b, AngleLerp(b.az, b.to_az, t), b.el + (b.to_el - b.el) * t);
      b.dg = (b.gain - b.gain_applied) / float(frames);
      b.g0 = b.gain_applied + b.dg * float(off);
      b.in = b.src + off;
    }
    if (!Render(len)) break;
    for (uint32_t i = 0; i < len; i++) {
      out[2 * (off + i)] += left[i] * trim;
      out[2 * (off + i) + 1] += right[i] * trim;
    }
    off += len;
  }
  for (uint32_t i = 0; i < max_voices; i++) {
    Bus& b = buses[i];
    if (!b.src) continue;
    b.az = b.to_az;
    b.el = b.to_el;
    b.gain_applied = b.gain;
    b.in = b.src = nullptr;
  }
}

extern "C" {

ss_engine* ss_create(const ss_config* config) {
  if (!config) return nullptr;
  auto e = std::make_unique<ss_engine>();
  if (!e->Init(*config)) return nullptr;
  return e.release();
}

void ss_destroy(ss_engine* engine) { delete engine; }

void ss_listener(ss_engine* e, ss_vec3 position, ss_vec3 forward, ss_vec3 up, ss_vec3 velocity) {
  e->lpos = V(position);
  e->lvel = V(velocity);
  ss::Vec f = Unit(V(forward), {0, 1, 0});
  ss::Vec u = Unit(V(up), {0, 0, 1});
  ss::Vec r = Unit(Cross(f, u), {1, 0, 0});
  e->lfwd = f;
  e->lright = r;
  e->lup = Cross(r, f);  // (square to forward)
}

void ss_state(ss_engine* e, float health, bool underwater, float blast_distance, float blast_damage) {
  e->health = health;
  e->underwater = underwater;
  e->blast_distance = blast_distance;
  e->blast_damage = blast_damage;
}

bool ss_voice(ss_engine* e, uint32_t id, ss_vec3 position, ss_vec3 velocity, float gain) {
  Bus* b = e->Find(id);
  if (!b) {
    for (uint32_t i = 0; i < e->max_voices && !b; i++)
      if (!e->buses[i].used) b = &e->buses[i];
    if (!b) {
      e->st_refused.fetch_add(1, std::memory_order_relaxed);
      return false;
    }
    b->used = true;
    b->id = id;
    b->aimed = false;
    AudioUnitReset(e->au, kAudioUnitScope_Input, b->index);  // (the last sound's tail)
  }
  b->pos = V(position);
  b->vel = V(velocity);
  b->gain = std::isfinite(gain) ? std::max(gain, 0.0f) : 0.0f;
  return true;
}

float ss_voice_pitch(ss_engine* e, uint32_t id) {
  if (!(e->cfg.flags & SS_DOPPLER) || !(e->cfg.doppler_factor > 0)) return 1.0f;
  Bus* b = e->Find(id);
  if (!b) return 1.0f;
  ss::Vec rel = Sub(b->pos, e->lpos);
  float d = std::sqrt(Dot(rel, rel));
  if (!(d > 1e-4f)) return 1.0f;
  ss::Vec u = {rel.x / d, rel.y / d, rel.z / d};  // listener to sound
  const float c = e->speed, f = e->cfg.doppler_factor, lim = 0.5f * c;
  // The sound moving away and the listener moving towards it, along u.
  float away = std::clamp(Dot(b->vel, u) * f, -lim, lim);
  float towards = std::clamp(Dot(e->lvel, u) * f, -lim, lim);
  return std::clamp((c + towards) / (c + away), 0.5f, 2.0f);
}

void ss_voice_end(ss_engine* e, uint32_t id) {
  Bus* b = e->Find(id);
  if (!b) return;
  e->Enable(*b, false);
  b->used = false;
  b->aimed = false;
  b->src = b->in = nullptr;
}

void ss_mix(ss_engine* e, const uint32_t* ids, const float* const* inputs, uint32_t voices, float* out,
            uint32_t frames) {
  const uint64_t t0 = mach_absolute_time();
  e->SetOutputType(e->Output());
  voices = std::min(voices, e->max_voices);
  for (uint32_t off = 0; off < frames;) {
    const uint32_t n = std::min(frames - off, e->max_frames);
    for (uint32_t i = 0; i < voices; i++) e->piece[i] = inputs[i] ? inputs[i] + off : nullptr;
    e->MixPiece(ids, e->piece.data(), voices, out + 2 * off, n);
    off += n;
  }
  float yaw, pitch, roll;
  ss::ToAngles(e->head->Current(), &yaw, &pitch, &roll);
  e->st_yaw.store(yaw, std::memory_order_relaxed);
  e->st_pitch.store(pitch, std::memory_order_relaxed);
  e->st_roll.store(roll, std::memory_order_relaxed);
  const float ms = float(Ms(mach_absolute_time() - t0));
  const uint32_t mixes = e->st_mixes.fetch_add(1, std::memory_order_relaxed) + 1;
  // Smoothed over about a second of 1024-frame calls.
  const float k = mixes < 47 ? 1.0f / float(mixes) : 1.0f / 47.0f;
  e->st_avg.store(e->st_avg.load(std::memory_order_relaxed) * (1 - k) + ms * k, std::memory_order_relaxed);
  if (ms > e->st_max.load(std::memory_order_relaxed)) e->st_max.store(ms, std::memory_order_relaxed);
}

bool ss_spatialising(const ss_engine* e) { return e && e->Spatialising(); }

void ss_head_override(ss_engine* e, float yaw, float pitch, float roll) { e->head->Override(yaw, pitch, roll); }

void ss_head_pose(ss_engine* e, float w, float x, float y, float z, double time) {
  e->head->Feed({w, x, y, z}, time);
}

void ss_head_recenter(ss_engine* e) { e->head->Recenter(); }

void ss_stats(ss_engine* e, ss_statistics* s) {
  *s = {};
  s->voices = e->st_voices.load(std::memory_order_relaxed);
  s->refused = e->st_refused.load(std::memory_order_relaxed);
  s->mixes = e->st_mixes.load(std::memory_order_relaxed);
  s->mix_ms_avg = e->st_avg.load(std::memory_order_relaxed);
  s->mix_ms_max = e->st_max.exchange(0, std::memory_order_relaxed);
  s->head = e->head->state();
  s->head_yaw = e->st_yaw.load(std::memory_order_relaxed);
  s->head_pitch = e->st_pitch.load(std::memory_order_relaxed);
  s->head_roll = e->st_roll.load(std::memory_order_relaxed);
  s->output = ss_output(e->st_output.load(std::memory_order_relaxed));
  s->spatialising = e->Spatialising();
  s->algorithm = e->algorithm;
  s->personalized_hrtf = e->personalized;
  s->trim_db = 20 * std::log10(e->trims[s->output]);
}

const char* ss_head_state_name(ss_head_state s) {
  switch (s) {
    case SS_HEAD_STATE_OFF:
      return "off";
    case SS_HEAD_STATE_UNAVAILABLE:
      return "unavailable";
    case SS_HEAD_STATE_DENIED:
      return "denied";
    case SS_HEAD_STATE_WAITING:
      return "waiting";
    case SS_HEAD_STATE_TRACKING:
      return "tracking";
    case SS_HEAD_STATE_OVERRIDDEN:
      return "overridden";
  }
  return "?";
}

const char* ss_output_name(ss_output o) {
  switch (o) {
    case SS_OUTPUT_AUTO:
      return "auto";
    case SS_OUTPUT_HEADPHONES:
      return "headphones";
    case SS_OUTPUT_SPEAKERS:
      return "built-in speakers";
    case SS_OUTPUT_EXTERNAL:
      return "speakers";
  }
  return "?";
}

}  // extern "C"
