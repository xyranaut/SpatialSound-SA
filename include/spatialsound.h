// SpatialSound: the interface between MacAndreas's audio mixer and the
// spatial audio library (a first draft; see README.md, Plan).
//
// Units: metres and seconds, the game's axes (x east, y north, z up).
// Samples: 32-bit float, interleaved stereo out, mono in.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ss_engine ss_engine;

typedef struct {
  float x, y, z;
} ss_vec3;

// The game's collision, for the space around the listener and the way from
// a sound to it: true if the segment from `from` to `to` hits something,
// with where (`hit`), the surface's normal and how hard it is (0 soft
// grass .. 1 concrete or metal).
typedef bool (*ss_raycast_fn)(void* user, ss_vec3 from, ss_vec3 to, ss_vec3* hit, ss_vec3* normal,
                              float* hardness);

typedef struct {
  float sample_rate;      // the mixer's
  ss_raycast_fn raycast;  // MacAndreas's (the game's CWorld line-of-sight)
  void* user;
} ss_config;

ss_engine* ss_create(const ss_config* config);
void ss_destroy(ss_engine* engine);

// The listener (the camera) this frame.
void ss_listener(ss_engine* engine, ss_vec3 position, ss_vec3 forward, ss_vec3 up, ss_vec3 velocity);

// The game's state this frame: health 0..1, the camera underwater, and an
// explosion's distance (metres; negative: none) and the damage it did 0..1.
void ss_state(ss_engine* engine, float health, bool underwater, float blast_distance, float blast_damage);

// A positional sound (by the mixer's voice id) this frame: where it is, how
// fast it moves, its level (the game's distance attenuation already in it).
void ss_voice(ss_engine* engine, uint32_t id, ss_vec3 position, ss_vec3 velocity, float gain);
void ss_voice_end(ss_engine* engine, uint32_t id);

// Mixes `frames` frames: each voice's mono samples in (`inputs[i]` for
// `ids[i]`), the stereo result added to `out`.
void ss_mix(ss_engine* engine, const uint32_t* ids, const float* const* inputs, uint32_t voices, float* out,
            uint32_t frames);

#ifdef __cplusplus
}
#endif
